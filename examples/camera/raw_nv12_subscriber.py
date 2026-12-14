#!/usr/bin/env python3
"""Subscribe to a foxglove.RawImage NV12 topic (default: /image_front_raw/nv12_960_768).

Extracts the NV12 payload via a zero-copy memoryview into the FlatBuffers
buffer (no NumPy required), reports live FPS / frame-interval / timestamp-age
statistics, and optionally saves received frames to a packed .nv12 file.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import math
import os
from pathlib import Path
import time

# FlatBuffers vtable offset of foxglove.RawImage.data (field index 6 -> 4 + 6*2).
_RAW_IMAGE_VT_DATA = 16


@dataclass(frozen=True)
class Nv12Frame:
    width: int
    height: int
    step: int
    stamp_ns: int
    frame_id: str
    data: memoryview


def decode_nv12(payload) -> Nv12Frame:
    """Decode foxglove.RawImage payload into an Nv12Frame with zero-copy data view."""
    from foxglove.RawImage import RawImage

    message = RawImage.GetRootAs(payload, 0)
    encoding = message.Encoding()
    if encoding != b"nv12":
        raise ValueError(f"unsupported image encoding: {encoding!r} (expected b'nv12')")

    width = message.Width()
    height = message.Height()
    step = message.Step()
    size = message.DataLength()
    if not width or not height or (width % 2) != 0 or (height % 2) != 0:
        raise ValueError(f"invalid NV12 dimensions: {width}x{height}")
    if step < width:
        raise ValueError(f"invalid NV12 step={step} < width={width}")
    expected_min = step * height * 3 // 2
    if size < expected_min:
        raise ValueError(
            f"truncated NV12 payload: got {size} bytes, expected >= {expected_min}"
        )

    table = message._tab
    data_offset = table.Offset(_RAW_IMAGE_VT_DATA)
    if data_offset == 0:
        raise ValueError("missing RawImage.data vector")
    start = table.Vector(data_offset)
    view = memoryview(table.Bytes)[start : start + size]
    if len(view) != size:
        raise ValueError("truncated NV12 buffer view")

    ts = message.Timestamp()
    stamp_ns = (ts.Sec() * 1_000_000_000 + ts.Nsec()) if ts is not None else 0
    raw_frame_id = message.FrameId()
    frame_id = raw_frame_id.decode("utf-8", errors="replace") if raw_frame_id else ""
    return Nv12Frame(
        width=width,
        height=height,
        step=step,
        stamp_ns=stamp_ns,
        frame_id=frame_id,
        data=view,
    )


def write_packed_nv12(stream, frame: Nv12Frame) -> None:
    """Write tightly packed NV12 bytes (stripping row padding if step > width)."""
    y_rows = frame.height
    uv_rows = frame.height // 2
    if frame.step == frame.width:
        stream.write(frame.data[: frame.width * (y_rows + uv_rows)])
        return
    for row in range(y_rows + uv_rows):
        row_start = row * frame.step
        stream.write(frame.data[row_start : row_start + frame.width])


def subscribe(args) -> None:
    if args.output is not None and (args.output.exists() or args.output.is_symlink()):
        raise FileExistsError(f"output already exists: {args.output}")
    if args.output is not None and not args.output.parent.is_dir():
        raise NotADirectoryError(f"output parent is not a directory: {args.output.parent}")

    group = args.group if args.group is not None else (os.environ.get("AORTA_GROUP") or "default")
    if not group:
        raise ValueError("--group must not be empty")
    os.environ["AORTA_GROUP"] = group
    if args.config:
        os.environ["ZENOH_SESSION_CONFIG_URI"] = str(args.config.resolve())

    import aorta

    total_frames = 0
    window_frames = 0
    intervals_ms: list[float] = []
    ages_ms: list[float] = []
    geometry = None
    writer = None
    started = None
    prev_recv = None
    last_received = time.monotonic()
    last_report = last_received

    with ExitStack() as stack:
        node = aorta.Node("raw_nv12_python", group=group)
        stack.callback(node.close)
        subscriber = node.create_subscriber_pull(
            args.topic, depth=args.depth, qos=aorta.QoS.sensor_data()
        )
        stack.callback(subscriber.close)
        out_desc = str(args.output) if args.output is not None else "none"
        print(
            f"Listening: topic={args.topic}, group={group}, depth={args.depth}, output={out_desc}",
            flush=True,
        )
        try:
            while True:
                now = time.monotonic()
                if started is not None and args.duration is not None and now - started >= args.duration:
                    break
                if args.max_frames is not None and total_frames >= args.max_frames:
                    break
                if now - last_received >= args.timeout:
                    raise TimeoutError(f"no NV12 frame received for {args.timeout:g}s on {args.topic}")

                sample = subscriber.recv(timeout=0.1)
                if sample is None:
                    continue

                recv_mono = time.monotonic()
                recv_wall_ns = time.time_ns()
                frame = decode_nv12(sample.payload)

                if geometry is None:
                    geometry = (frame.width, frame.height, frame.step)
                    started = recv_mono
                    if args.output is not None:
                        writer = stack.enter_context(args.output.open("xb"))
                    print(
                        f"nv12: {frame.width}x{frame.height} step={frame.step} "
                        f"bytes={len(frame.data)} frame_id={frame.frame_id!r}",
                        flush=True,
                    )
                elif geometry != (frame.width, frame.height, frame.step):
                    raise ValueError(
                        f"NV12 geometry changed from {geometry} to "
                        f"{(frame.width, frame.height, frame.step)}"
                    )

                if writer is not None:
                    write_packed_nv12(writer, frame)

                if prev_recv is not None:
                    intervals_ms.append((recv_mono - prev_recv) * 1000.0)
                prev_recv = recv_mono
                if frame.stamp_ns > 0:
                    ages_ms.append((recv_wall_ns - frame.stamp_ns) / 1_000_000.0)

                total_frames += 1
                window_frames += 1
                last_received = recv_mono

                elapsed_report = recv_mono - last_report
                if elapsed_report >= 1.0:
                    fps = window_frames / elapsed_report
                    age_str = (
                        f"{sum(ages_ms) / len(ages_ms):.2f}ms" if ages_ms else "n/a"
                    )
                    dt_str = (
                        f"avg={sum(intervals_ms) / len(intervals_ms):.2f}ms "
                        f"max={max(intervals_ms):.2f}ms"
                        if intervals_ms
                        else "n/a"
                    )
                    print(
                        f"frames={total_frames} fps={fps:.1f} dt=({dt_str}) "
                        f"wall_age_avg={age_str}",
                        flush=True,
                    )
                    window_frames = 0
                    intervals_ms.clear()
                    ages_ms.clear()
                    last_report = recv_mono
        except KeyboardInterrupt:
            pass
        finally:
            if started is not None:
                total_sec = max(time.monotonic() - started, 1e-6)
                avg_fps = total_frames / total_sec
                summary = f"Received {total_frames} frames in {total_sec:.2f}s (avg {avg_fps:.1f} fps)"
                if args.output is not None and writer is not None:
                    summary += f", saved to {args.output}"
                print(summary, flush=True)

    if total_frames == 0:
        raise RuntimeError("no NV12 frames captured")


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
        "--topic",
        default="/image_front_raw/nv12_960_768",
        help="Aorta foxglove.RawImage topic (default: /image_front_raw/nv12_960_768)",
    )
    parser.add_argument(
        "--group",
        help="explicit group overrides AORTA_GROUP; fallback: default",
    )
    parser.add_argument(
        "--config",
        type=Path,
        help="deployment-provided local session profile (ZENOH_SESSION_CONFIG_URI)",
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
        "--depth",
        type=positive_int,
        default=8,
        help="local pull subscriber queue depth (default: 8)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="optional path to save tightly packed NV12 frames (.nv12)",
    )
    args = parser.parse_args()
    try:
        subscribe(args)
    except (ImportError, OSError, ValueError, RuntimeError, TimeoutError) as error:
        parser.exit(1, f"error: {error}\n")


if __name__ == "__main__":
    main()
