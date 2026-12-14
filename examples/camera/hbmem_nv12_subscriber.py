#!/usr/bin/env python3
"""Subscribe to humanoid_camera_v2's hb_mem zero-copy NV12 Unix SOCK_SEQPACKET stream.

Receives HbMemFrameMessage datagrams carrying hb_mem_graphic_buf_t sharing metadata
(share_id, dimensions, stride, size, offset, phys_addr) and the raw VIN hardware
Frame Start CLOCK_MONOTONIC timestamp (vin_fs_monotonic_ns).

Optionally imports buffers on S100 via libhbmem.so.1 (--import-hbmem) to obtain
process-local virtual/physical addresses (ready for BPU zero-copy) and dump the
first frame (--dump), then frees the imported handle and returns HbMemReleaseAck.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import ctypes
from dataclasses import dataclass
import math
from pathlib import Path
import socket
import struct
import time

HBMEM_IPC_MAGIC = 0x5648424D  # 'VHBM'
HBMEM_IPC_VERSION = 1
HBMEM_MAX_PLANES = 3

# Mirrors HbMemFrameMessage (152 bytes) in humanoid_camera_v2/ipc/hbmem_ipc_protocol.h.
FRAME_STRUCT = struct.Struct("<IIQQII7i3iq3Q3Q3Q")
# Mirrors HbMemReleaseAck (16 bytes).
ACK_STRUCT = struct.Struct("<IIQ")

assert FRAME_STRUCT.size == 152, f"unexpected frame struct size: {FRAME_STRUCT.size}"
assert ACK_STRUCT.size == 16, f"unexpected ack struct size: {ACK_STRUCT.size}"

DEFAULT_SOCKET_PATH = "/tmp/vita_humanoid_camera_front_nv12_960_768.sock"


@dataclass(frozen=True)
class HbMemFrame:
    lease_id: int
    vin_fs_monotonic_ns: int
    frame_id: int
    plane_cnt: int
    format: int
    width: int
    height: int
    stride: int
    vstride: int
    is_contig: int
    share_id: tuple[int, int, int]
    flags: int
    size: tuple[int, int, int]
    offset: tuple[int, int, int]
    phys_addr: tuple[int, int, int]


def decode_frame_message(data: bytes) -> HbMemFrame:
    """Validate and unpack a 152-byte HbMemFrameMessage datagram."""
    if len(data) != FRAME_STRUCT.size:
        raise ValueError(
            f"unexpected frame message size: got {len(data)}, expected {FRAME_STRUCT.size}"
        )
    unpacked = FRAME_STRUCT.unpack(data)
    magic, version, lease_id, vin_fs_monotonic_ns, frame_id, _reserved = unpacked[:6]
    if magic != HBMEM_IPC_MAGIC:
        raise ValueError(f"invalid hb_mem IPC magic: 0x{magic:08x}")
    if version != HBMEM_IPC_VERSION:
        raise ValueError(f"unsupported hb_mem IPC version: {version}")

    plane_cnt, fmt, width, height, stride, vstride, is_contig = unpacked[6:13]
    if plane_cnt <= 0 or plane_cnt > HBMEM_MAX_PLANES:
        raise ValueError(f"invalid plane_cnt: {plane_cnt}")
    if width <= 0 or height <= 0 or (width % 2) != 0 or (height % 2) != 0:
        raise ValueError(f"invalid NV12 dimensions: {width}x{height}")
    if stride < width or vstride < height:
        raise ValueError(f"invalid stride/vstride: {stride}x{vstride} for {width}x{height}")

    share_id = (unpacked[13], unpacked[14], unpacked[15])
    flags = unpacked[16]
    size = (unpacked[17], unpacked[18], unpacked[19])
    offset = (unpacked[20], unpacked[21], unpacked[22])
    phys_addr = (unpacked[23], unpacked[24], unpacked[25])

    return HbMemFrame(
        lease_id=lease_id,
        vin_fs_monotonic_ns=vin_fs_monotonic_ns,
        frame_id=frame_id,
        plane_cnt=plane_cnt,
        format=fmt,
        width=width,
        height=height,
        stride=stride,
        vstride=vstride,
        is_contig=is_contig,
        share_id=share_id,
        flags=flags,
        size=size,
        offset=offset,
        phys_addr=phys_addr,
    )


def encode_frame_message(frame: HbMemFrame) -> bytes:
    """Pack an HbMemFrame into the 152-byte HbMemFrameMessage wire format."""
    if len(frame.share_id) != HBMEM_MAX_PLANES:
        raise ValueError("share_id must have 3 elements")
    if len(frame.size) != HBMEM_MAX_PLANES:
        raise ValueError("size must have 3 elements")
    if len(frame.offset) != HBMEM_MAX_PLANES:
        raise ValueError("offset must have 3 elements")
    if len(frame.phys_addr) != HBMEM_MAX_PLANES:
        raise ValueError("phys_addr must have 3 elements")
    return FRAME_STRUCT.pack(
        HBMEM_IPC_MAGIC,
        HBMEM_IPC_VERSION,
        frame.lease_id,
        frame.vin_fs_monotonic_ns,
        frame.frame_id,
        0,
        frame.plane_cnt,
        frame.format,
        frame.width,
        frame.height,
        frame.stride,
        frame.vstride,
        frame.is_contig,
        *frame.share_id,
        frame.flags,
        *frame.size,
        *frame.offset,
        *frame.phys_addr,
    )


def encode_release_ack(lease_id: int) -> bytes:
    """Pack a 16-byte HbMemReleaseAck datagram."""
    return ACK_STRUCT.pack(HBMEM_IPC_MAGIC, HBMEM_IPC_VERSION, lease_id)


def decode_release_ack(data: bytes) -> int:
    """Validate and unpack a 16-byte HbMemReleaseAck datagram, returning lease_id."""
    if len(data) != ACK_STRUCT.size:
        raise ValueError(
            f"unexpected ack size: got {len(data)}, expected {ACK_STRUCT.size}"
        )
    magic, version, lease_id = ACK_STRUCT.unpack(data)
    if magic != HBMEM_IPC_MAGIC:
        raise ValueError(f"invalid hb_mem ACK magic: 0x{magic:08x}")
    if version != HBMEM_IPC_VERSION:
        raise ValueError(f"unsupported hb_mem ACK version: {version}")
    return lease_id


class _HbMemGraphicBufC(ctypes.Structure):
    """ctypes mirror of S100 hb_mem_graphic_buf_t from hb_mem_mgr.h."""

    _fields_ = [
        ("fd", ctypes.c_int32 * HBMEM_MAX_PLANES),
        ("plane_cnt", ctypes.c_int32),
        ("format", ctypes.c_int32),
        ("width", ctypes.c_int32),
        ("height", ctypes.c_int32),
        ("stride", ctypes.c_int32),
        ("vstride", ctypes.c_int32),
        ("is_contig", ctypes.c_int32),
        ("share_id", ctypes.c_int32 * HBMEM_MAX_PLANES),
        ("flags", ctypes.c_int64),
        ("size", ctypes.c_uint64 * HBMEM_MAX_PLANES),
        ("virt_addr", ctypes.c_uint64 * HBMEM_MAX_PLANES),
        ("phys_addr", ctypes.c_uint64 * HBMEM_MAX_PLANES),
        ("offset", ctypes.c_uint64 * HBMEM_MAX_PLANES),
    ]


class HbMemClient:
    """Minimal S100 libhbmem.so.1 ctypes wrapper for zero-copy import/invalidate/free."""

    def __init__(self, lib_name: str = "libhbmem.so.1") -> None:
        self._lib = ctypes.CDLL(lib_name)
        self._lib.hb_mem_module_open.argtypes = []
        self._lib.hb_mem_module_open.restype = ctypes.c_int32
        self._lib.hb_mem_module_close.argtypes = []
        self._lib.hb_mem_module_close.restype = ctypes.c_int32
        self._lib.hb_mem_import_graph_buf.argtypes = [
            ctypes.POINTER(_HbMemGraphicBufC),
            ctypes.POINTER(_HbMemGraphicBufC),
        ]
        self._lib.hb_mem_import_graph_buf.restype = ctypes.c_int32
        self._lib.hb_mem_invalidate_buf.argtypes = [
            ctypes.c_int32,
            ctypes.c_uint64,
            ctypes.c_uint64,
        ]
        self._lib.hb_mem_invalidate_buf.restype = ctypes.c_int32
        self._lib.hb_mem_free_buf.argtypes = [ctypes.c_int32]
        self._lib.hb_mem_free_buf.restype = ctypes.c_int32

        ret = self._lib.hb_mem_module_open()
        if ret != 0:
            raise RuntimeError(f"hb_mem_module_open failed: {ret}")
        self._opened = True

    def close(self) -> None:
        if getattr(self, "_opened", False):
            self._lib.hb_mem_module_close()
            self._opened = False

    def import_graphic_buf(self, frame: HbMemFrame) -> _HbMemGraphicBufC:
        in_buf = _HbMemGraphicBufC()
        out_buf = _HbMemGraphicBufC()
        for p in range(HBMEM_MAX_PLANES):
            in_buf.fd[p] = -1
            out_buf.fd[p] = -1
            in_buf.share_id[p] = frame.share_id[p]
            in_buf.size[p] = frame.size[p]
            in_buf.offset[p] = frame.offset[p]
            in_buf.phys_addr[p] = frame.phys_addr[p]
        in_buf.plane_cnt = frame.plane_cnt
        in_buf.format = frame.format
        in_buf.width = frame.width
        in_buf.height = frame.height
        in_buf.stride = frame.stride
        in_buf.vstride = frame.vstride
        in_buf.is_contig = frame.is_contig
        in_buf.flags = frame.flags

        ret = self._lib.hb_mem_import_graph_buf(
            ctypes.byref(in_buf), ctypes.byref(out_buf)
        )
        if ret != 0:
            raise RuntimeError(f"hb_mem_import_graph_buf failed: {ret}")
        return out_buf

    def invalidate_and_dump_nv12(self, out_buf: _HbMemGraphicBufC, path: Path) -> None:
        planes = min(max(out_buf.plane_cnt, 0), HBMEM_MAX_PLANES)
        if out_buf.is_contig and out_buf.fd[0] >= 0:
            total = sum(out_buf.size[p] for p in range(planes))
            if total > 0:
                self._lib.hb_mem_invalidate_buf(out_buf.fd[0], 0, total)
        else:
            for p in range(planes):
                if out_buf.fd[p] >= 0 and out_buf.size[p] > 0:
                    self._lib.hb_mem_invalidate_buf(out_buf.fd[p], 0, out_buf.size[p])

        if planes < 2 or not out_buf.virt_addr[0] or not out_buf.virt_addr[1]:
            raise RuntimeError("imported hb_mem buffer has null plane virtual addresses")
        width = out_buf.width
        height = out_buf.height
        stride = out_buf.stride
        y_view = (ctypes.c_uint8 * (stride * height)).from_address(out_buf.virt_addr[0])
        uv_view = (ctypes.c_uint8 * (stride * (height // 2))).from_address(
            out_buf.virt_addr[1]
        )
        with path.open("xb") as f:
            y_bytes = bytes(y_view)
            uv_bytes = bytes(uv_view)
            if stride == width:
                f.write(y_bytes[: width * height])
                f.write(uv_bytes[: width * (height // 2)])
            else:
                for row in range(height):
                    f.write(y_bytes[row * stride : row * stride + width])
                for row in range(height // 2):
                    f.write(uv_bytes[row * stride : row * stride + width])

    def free_graphic_buf(self, out_buf: _HbMemGraphicBufC) -> None:
        planes = min(max(out_buf.plane_cnt, 0), HBMEM_MAX_PLANES)
        if out_buf.is_contig:
            if out_buf.fd[0] >= 0:
                self._lib.hb_mem_free_buf(out_buf.fd[0])
        else:
            for p in range(planes):
                if out_buf.fd[p] >= 0:
                    self._lib.hb_mem_free_buf(out_buf.fd[p])


def subscribe(args) -> None:
    if args.dump is not None and (args.dump.exists() or args.dump.is_symlink()):
        raise FileExistsError(f"dump output already exists: {args.dump}")
    if args.dump is not None and not args.dump.parent.is_dir():
        raise NotADirectoryError(f"dump parent is not a directory: {args.dump.parent}")
    if args.dump is not None and not args.import_hbmem:
        raise ValueError("--dump requires --import-hbmem")

    total_frames = 0
    window_frames = 0
    ages_ms: list[float] = []
    started = None
    dumped = False
    last_received = time.monotonic()
    last_report = last_received

    with ExitStack() as stack:
        hbmem = HbMemClient() if args.import_hbmem else None
        if hbmem is not None:
            stack.callback(hbmem.close)

        sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        stack.callback(sock.close)
        sock.settimeout(min(0.1, args.timeout))
        sock.connect(str(args.socket))
        print(
            f"Connected: socket={args.socket}, import_hbmem={args.import_hbmem}",
            flush=True,
        )

        try:
            while True:
                now = time.monotonic()
                if (
                    started is not None
                    and args.duration is not None
                    and now - started >= args.duration
                ):
                    break
                if args.max_frames is not None and total_frames >= args.max_frames:
                    break
                if now - last_received >= args.timeout:
                    raise TimeoutError(
                        f"no hb_mem frame received for {args.timeout:g}s on {args.socket}"
                    )

                try:
                    payload = sock.recv(FRAME_STRUCT.size + 64)
                except socket.timeout:
                    continue

                if not payload:
                    break

                frame = decode_frame_message(payload)
                recv_mono = time.monotonic()
                recv_mono_ns = time.monotonic_ns()
                if started is None:
                    started = recv_mono
                    print(
                        f"hb_mem NV12: {frame.width}x{frame.height} stride={frame.stride} "
                        f"share_id={frame.share_id[0]} physY=0x{frame.phys_addr[0]:x} "
                        f"vin_fs_mono_ns={frame.vin_fs_monotonic_ns}",
                        flush=True,
                    )

                if hbmem is not None:
                    imported = hbmem.import_graphic_buf(frame)
                    try:
                        if args.dump is not None and not dumped:
                            hbmem.invalidate_and_dump_nv12(imported, args.dump)
                            print(f"Dumped first imported NV12 frame to {args.dump}", flush=True)
                            dumped = True
                    finally:
                        hbmem.free_graphic_buf(imported)

                # Always ACK after consumer finishes with the shared buffer.
                sock.sendall(encode_release_ack(frame.lease_id))

                if frame.vin_fs_monotonic_ns > 0 and recv_mono_ns >= frame.vin_fs_monotonic_ns:
                    ages_ms.append((recv_mono_ns - frame.vin_fs_monotonic_ns) / 1_000_000.0)

                total_frames += 1
                window_frames += 1
                last_received = recv_mono

                elapsed_report = recv_mono - last_report
                if elapsed_report >= 1.0:
                    fps = window_frames / elapsed_report
                    age_str = f"{sum(ages_ms) / len(ages_ms):.2f}ms" if ages_ms else "n/a"
                    print(
                        f"frames={total_frames} fps={fps:.1f} "
                        f"last_frame_id={frame.frame_id} share_id={frame.share_id[0]} "
                        f"vin_fs_age_avg={age_str}",
                        flush=True,
                    )
                    window_frames = 0
                    ages_ms.clear()
                    last_report = recv_mono
        except KeyboardInterrupt:
            pass
        finally:
            if started is not None:
                total_sec = max(time.monotonic() - started, 1e-6)
                print(
                    f"Received {total_frames} hb_mem frames in {total_sec:.2f}s "
                    f"(avg {total_frames / total_sec:.1f} fps)",
                    flush=True,
                )

    if total_frames == 0:
        raise RuntimeError("no hb_mem frames captured")


def positive_seconds(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return number


def positive_int(value: str) -> int:
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return number


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--socket",
        type=Path,
        default=Path(DEFAULT_SOCKET_PATH),
        help=f"Unix SOCK_SEQPACKET path (default: {DEFAULT_SOCKET_PATH})",
    )
    parser.add_argument(
        "--duration",
        type=positive_seconds,
        default=10.0,
        help="wall-clock seconds to run after first frame (default: 10)",
    )
    parser.add_argument(
        "--max-frames",
        type=positive_int,
        help="optional stop limit after receiving N frames",
    )
    parser.add_argument(
        "--timeout",
        type=positive_seconds,
        default=5.0,
        help="initial / idle receive timeout in seconds (default: 5)",
    )
    parser.add_argument(
        "--import-hbmem",
        action="store_true",
        help="import shared buffer via S100 libhbmem.so.1 and free before ACK",
    )
    parser.add_argument(
        "--dump",
        type=Path,
        help="optional path to save first imported NV12 frame (requires --import-hbmem)",
    )
    args = parser.parse_args()
    try:
        subscribe(args)
    except (ImportError, OSError, ValueError, RuntimeError, TimeoutError) as error:
        parser.exit(1, f"error: {error}\n")


if __name__ == "__main__":
    main()
