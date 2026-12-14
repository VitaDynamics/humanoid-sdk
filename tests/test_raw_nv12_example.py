"""Unit tests for examples/camera/raw_nv12_subscriber.py (no network required)."""

import argparse
from contextlib import redirect_stdout
import importlib.util
import io
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from examples.camera import raw_nv12_subscriber as example


@unittest.skipUnless(
    importlib.util.find_spec("foxglove"), "requires real aorta-msgs wheel"
)
class RawNv12ExampleTest(unittest.TestCase):
    def make_payload(
        self,
        data: bytes,
        *,
        width: int = 16,
        height: int = 8,
        step: int = 16,
        encoding: str = "nv12",
        frame_id: str = "front_camera",
        sec: int = 1700000000,
        nsec: int = 123456789,
    ) -> bytes:
        import flatbuffers
        import foxglove.RawImage as schema
        import foxglove.Time as time_schema

        builder = flatbuffers.Builder(0)
        fid = builder.CreateString(frame_id)
        enc = builder.CreateString(encoding)
        vec = builder.CreateByteVector(data)
        schema.RawImageStart(builder)
        schema.RawImageAddTimestamp(
            builder, time_schema.CreateTime(builder, sec, nsec)
        )
        schema.RawImageAddFrameId(builder, fid)
        schema.RawImageAddWidth(builder, width)
        schema.RawImageAddHeight(builder, height)
        schema.RawImageAddEncoding(builder, enc)
        schema.RawImageAddStep(builder, step)
        schema.RawImageAddData(builder, vec)
        builder.Finish(schema.RawImageEnd(builder))
        return bytes(builder.Output())

    def test_decode_nv12_zero_copy_view(self):
        raw = bytes(range(16 * 8 * 3 // 2))
        payload = self.make_payload(raw)
        frame = example.decode_nv12(payload)
        self.assertEqual(frame.width, 16)
        self.assertEqual(frame.height, 8)
        self.assertEqual(frame.step, 16)
        self.assertEqual(frame.frame_id, "front_camera")
        self.assertEqual(frame.stamp_ns, 1700000000 * 1_000_000_000 + 123456789)
        self.assertIsInstance(frame.data, memoryview)
        self.assertEqual(bytes(frame.data), raw)

    def test_invalid_nv12_rejected(self):
        valid = b"\x00" * (16 * 8 * 3 // 2)
        for kwargs, data in [
            ({"encoding": "rgb8"}, valid),
            ({"width": 15}, valid),
            ({"height": 7}, valid),
            ({"step": 8}, valid),
            ({}, valid[:-1]),
        ]:
            with self.subTest(kwargs=kwargs, size=len(data)):
                with self.assertRaises(ValueError):
                    example.decode_nv12(self.make_payload(data, **kwargs))

    def test_subscribe_saves_packed_nv12_and_inherits_group(self):
        # Stride 20 with width 16 -> write_packed_nv12 strips 4 padding bytes/row.
        rows = [bytes([r]) * 16 + b"\xff\xff\xff\xff" for r in range(8 + 4)]
        padded = b"".join(rows)
        expected_packed = b"".join(bytes([r]) * 16 for r in range(8 + 4))
        payload = self.make_payload(padded, width=16, height=8, step=20)

        sub = Mock()
        sub.recv.side_effect = [SimpleNamespace(payload=payload), KeyboardInterrupt]
        node = Mock()
        node.create_subscriber_pull.return_value = sub
        aorta = SimpleNamespace(Node=Mock(return_value=node), QoS=Mock())

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "front.nv12"
            args = argparse.Namespace(
                topic="/image_front_raw/nv12_960_768",
                group=None,
                config=None,
                duration=10.0,
                max_frames=None,
                timeout=5.0,
                depth=8,
                output=output,
            )
            with patch.dict(sys.modules, {"aorta": aorta}), patch.dict(
                os.environ, {"AORTA_GROUP": "deployment_group"}
            ), redirect_stdout(io.StringIO()):
                example.subscribe(args)
            aorta.Node.assert_called_once_with(
                "raw_nv12_python", group="deployment_group"
            )
            self.assertEqual(output.read_bytes(), expected_packed)
            sub.close.assert_called_once_with()
            node.close.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
