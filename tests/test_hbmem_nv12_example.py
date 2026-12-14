"""Unit tests for examples/camera/hbmem_nv12_subscriber.py using a real AF_UNIX SOCK_SEQPACKET server."""

import argparse
from contextlib import redirect_stdout
import io
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest

from examples.camera import hbmem_nv12_subscriber as example


def _sample_frame(lease_id: int = 1, frame_id: int = 10, ts_ns: int = 0) -> example.HbMemFrame:
    if ts_ns == 0:
        ts_ns = time.monotonic_ns() - 2_000_000
    return example.HbMemFrame(
        lease_id=lease_id,
        vin_fs_monotonic_ns=ts_ns,
        frame_id=frame_id,
        plane_cnt=2,
        format=9,
        width=960,
        height=768,
        stride=960,
        vstride=768,
        is_contig=1,
        share_id=(100 + lease_id, 100 + lease_id, 0),
        flags=0x04000011,
        size=(960 * 768, 960 * 384, 0),
        offset=(0, 960 * 768, 0),
        phys_addr=(0x81000000 + lease_id * 0x100000, 0x810b4000 + lease_id * 0x100000, 0),
    )


class HbMemNv12ExampleTest(unittest.TestCase):
    def test_wire_sizes_and_roundtrip(self):
        self.assertEqual(example.FRAME_STRUCT.size, 152)
        self.assertEqual(example.ACK_STRUCT.size, 16)

        frame = _sample_frame(lease_id=7, frame_id=42, ts_ns=987654321000)
        encoded = example.encode_frame_message(frame)
        self.assertEqual(len(encoded), 152)
        self.assertEqual(example.decode_frame_message(encoded), frame)

        ack = example.encode_release_ack(7)
        self.assertEqual(len(ack), 16)
        self.assertEqual(example.decode_release_ack(ack), 7)

    def test_invalid_messages_rejected(self):
        valid = example.encode_frame_message(_sample_frame())
        with self.assertRaises(ValueError):
            example.decode_frame_message(valid[:-1])

        bad_magic = b"\x00\x00\x00\x00" + valid[4:]
        with self.assertRaises(ValueError):
            example.decode_frame_message(bad_magic)

        bad_version = valid[:4] + b"\x02\x00\x00\x00" + valid[8:]
        with self.assertRaises(ValueError):
            example.decode_frame_message(bad_version)

        bad_planes = example.FRAME_STRUCT.pack(
            example.HBMEM_IPC_MAGIC,
            example.HBMEM_IPC_VERSION,
            1,
            1000,
            1,
            0,
            0,  # plane_cnt = 0 (invalid)
            9,
            960,
            768,
            960,
            768,
            1,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            0,
            0,
            0,
            0,
        )
        with self.assertRaises(ValueError):
            example.decode_frame_message(bad_planes)

        bad_ack = example.encode_release_ack(1)
        with self.assertRaises(ValueError):
            example.decode_release_ack(bad_ack[:-1])
        with self.assertRaises(ValueError):
            example.decode_release_ack(b"\x00\x00\x00\x00" + bad_ack[4:])

    def test_subscribe_seqpacket_receives_and_acks_all_leases(self):
        frames = [
            _sample_frame(lease_id=1, frame_id=101, ts_ns=time.monotonic_ns() - 3_000_000),
            _sample_frame(lease_id=2, frame_id=102, ts_ns=time.monotonic_ns() - 2_000_000),
            _sample_frame(lease_id=3, frame_id=103, ts_ns=time.monotonic_ns() - 1_000_000),
        ]
        acked_leases: list[int] = []
        server_errors: list[Exception] = []

        with tempfile.TemporaryDirectory() as directory:
            sock_path = Path(directory) / "hbmem.sock"
            srv = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            srv.bind(str(sock_path))
            srv.listen(1)

            def serve() -> None:
                try:
                    conn, _ = srv.accept()
                    with conn:
                        conn.settimeout(2.0)
                        for frame in frames:
                            conn.sendall(example.encode_frame_message(frame))
                            ack_bytes = conn.recv(64)
                            acked_leases.append(example.decode_release_ack(ack_bytes))
                except Exception as exc:  # pragma: no cover - surfaced in assertion below
                    server_errors.append(exc)
                finally:
                    srv.close()

            thread = threading.Thread(target=serve, daemon=True)
            thread.start()

            args = argparse.Namespace(
                socket=sock_path,
                duration=5.0,
                max_frames=len(frames),
                timeout=2.0,
                import_hbmem=False,
                dump=None,
            )
            stdout_buf = io.StringIO()
            with redirect_stdout(stdout_buf):
                example.subscribe(args)
            thread.join(timeout=2.0)

        self.assertEqual(server_errors, [])
        self.assertEqual(acked_leases, [1, 2, 3])
        output = stdout_buf.getvalue()
        self.assertIn("share_id=101", output)
        self.assertIn("Received 3 hb_mem frames", output)

    def test_subscribe_timeout_raises(self):
        with tempfile.TemporaryDirectory() as directory:
            sock_path = Path(directory) / "idle.sock"
            srv = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            srv.bind(str(sock_path))
            srv.listen(1)
            stop_event = threading.Event()

            def serve() -> None:
                try:
                    conn, _ = srv.accept()
                    with conn:
                        stop_event.wait(timeout=2.0)
                finally:
                    srv.close()

            thread = threading.Thread(target=serve, daemon=True)
            thread.start()

            args = argparse.Namespace(
                socket=sock_path,
                duration=5.0,
                max_frames=1,
                timeout=0.25,
                import_hbmem=False,
                dump=None,
            )
            try:
                with redirect_stdout(io.StringIO()), self.assertRaises(TimeoutError):
                    example.subscribe(args)
            finally:
                stop_event.set()
                thread.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
