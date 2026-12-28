import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from tools import package_release


ROOT = Path(__file__).resolve().parents[1]


class ReleaseTest(unittest.TestCase):
    def test_compatibility_contains_only_consumer_inputs(self):
        manifest = json.loads((ROOT / "compatibility.json").read_text())
        self.assertEqual(set(manifest), {
            "manifest_version", "sdk_version", "aorta_version", "flatbuffers_version",
            "humanoid_msgs_version", "python_requires", "platforms", "external_version", "control_request_version",
            "command_slots", "state_slots", "session_mode", "pc_session_profile", "body_protocol_version",
            "body_cmd_protocol_version", "robot_info_protocol_version",
            "wheel_sha256", "dependency_release_tag", "dependency_release_repository",
            "aorta_abi_version", "schema_sha256", "aorta_native_header_sha256",
            "native_input_provenance", "trace_wheel_sha256", "trace_wheel_urls",
        })
        self.assertEqual(manifest["python_requires"], "==3.10.*")
        self.assertEqual(manifest["platforms"], ["manylinux_2_35_x86_64", "manylinux_2_35_aarch64"])
        self.assertEqual(manifest["body_protocol_version"], 4)
        self.assertEqual(manifest["body_cmd_protocol_version"], 6)
        self.assertEqual(manifest["robot_info_protocol_version"], 3)
        self.assertEqual(manifest["control_request_version"], 5)
        self.assertIn(f'version = "{manifest["sdk_version"]}"',
                      (ROOT / "pyproject.toml").read_text())
        self.assertEqual(manifest["sdk_version"], "2.0.0rc1")
        self.assertEqual(manifest["humanoid_msgs_version"], "0.2.0+pr156")
        self.assertEqual(manifest["dependency_release_tag"], "deps-aorta-2026.11.23-schema-0.2.0+pr156")
        self.assertEqual(manifest["wheel_sha256"]["vbot_humanoid_msgs-0.2.0+pr156-py3-none-any.whl"],
                         "2f6c463ffefa1328ddb2d81730446cf08df3e6bb28b6d39ab1a61f2f4136a651")
        self.assertEqual(manifest["native_input_provenance"]["schema_release_tag"],
                         "humanoid-msgs-0.2.0+pr156")
        self.assertEqual(set(manifest["schema_sha256"]), {
            "body_cmd", "body_state", "control_ack", "control_request", "control_status",
            "end_effector_cmd", "end_effector_info", "end_effector_set_touch",
            "end_effector_state", "end_effector_touch", "get_robot_info",
            "humanoid_low_state", "joy", "low_cmd", "robot_info",
        })
        version = manifest["humanoid_msgs_version"]
        self.assertIn(f'"vbot-humanoid-msgs=={version}"', (ROOT / "pyproject.toml").read_text())
        self.assertIn(f"vbot_humanoid_msgs-{version}-py3-none-any.whl", manifest["wheel_sha256"])
        self.assertEqual(sorted(n.split("-")[0] for n in manifest["wheel_sha256"]),
                         ["aorta_msgs", "aorta_sdk", "aorta_sdk", "flatbuffers", "vbot_humanoid_msgs"])
        self.assertEqual(sorted(n.split("-")[0] for n in manifest["trace_wheel_sha256"]),
                         ["lz4", "lz4", "mcap", "zstandard", "zstandard"])
        self.assertFalse(set(manifest["trace_wheel_sha256"]) & set(manifest["wheel_sha256"]))

    def test_pc_profile_is_peer_and_contains_only_deployment_placeholders(self):
        profile = json.loads((ROOT / "config/pc_session_peer.json5").read_text())
        self.assertEqual(profile["mode"], "peer")
        self.assertEqual(profile["namespace"], "REPLACE_WITH_ROBOT_NAMESPACE")
        self.assertEqual(profile["transport"]["auth"]["usrpwd"], {
            "user": "REPLACE_WITH_DEPLOYMENT_USER",
            "password": "REPLACE_WITH_DEPLOYMENT_PASSWORD",
            "dictionary_file": "/REPLACE_WITH_ABSOLUTE_PATH/peer-auth.txt",
        })
        self.assertTrue(profile["scouting"]["gossip"]["enabled"])
        self.assertFalse(profile["scouting"]["multicast"]["enabled"])
        self.assertEqual(profile["scouting"]["gossip"]["autoconnect"]["peer"], ["peer"])
        self.assertEqual(profile["connect"]["endpoints"], ["tcp/192.168.125.2:7447"])
        self.assertEqual(profile["listen"]["endpoints"], ["tcp/192.168.125.3:0"])
        self.assertNotIn("region_name", profile)
        self.assertNotIn("gateway", profile)

    def test_bundle_includes_only_public_profile_with_manifest_digest(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / "sdk"
            root.mkdir()
            for name in ("README.md", "AGENTS.md", "compatibility.json"):
                shutil.copyfile(ROOT / name, root / name)
            (root / "CLAUDE.md").symlink_to("AGENTS.md")
            for name in ("examples", "python/locomotion_aorta", "config", "dist", "wheels", "trace"):
                (root / name).mkdir(parents=True)
            shutil.copyfile(ROOT / "trace/README.md", root / "trace/README.md")
            examples = (
                'body_state_subscriber/README.md',
                'body_state_subscriber/body_state_subscriber.py',
                'brainco_hand/README.md',
                'brainco_hand/brainco_capture.py',
                'camera/README.md',
                'camera/hbmem_nv12_subscriber.py',
                'camera/raw_nv12_subscriber.py',
                'end_effector/README.md',
                'end_effector/end_effector_external.py',
                'end_effector/brainco_revo2.py',
                'end_effector/agx_gripper.py',
                'end_effector/linker_l6.py',
                'end_effector_state_subscriber/end_effector_state_subscriber.py',
                'external_control/README.md',
                'external_control/external_control.py',
                'fixed_stand_pose/README.md',
                'fixed_stand_pose/fixed_stand_pose.py',
                'fixed_stand_pose/fixed_stand_profile.json',
                'teleop_policy/README.md',
                'teleop_policy/action17_contract.json',
                'teleop_policy/teleop_policy.py',
                'velocity_mode/README.md',
                'velocity_mode/velocity_mode.py',
                'policy_support.py',
                'velocity_mode/velocity_mode_policy.py',
                'wbc_tracking_mode/README.md',
                'wbc_tracking_mode/wbc_tracking_asample.json',
                'wbc_tracking_mode/wbc_tracking_mode.py',
            )
            for name in examples:
                target = root / "examples" / name
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(ROOT / "examples" / name, target)
            source = ROOT / "config/pc_session_peer.json5"
            if source.exists():
                shutil.copyfile(source, root / "config/pc_session_peer.json5")
            (root / "config/private-auth.txt").write_text("private fixture, must not ship")
            compatibility = json.loads((root / "compatibility.json").read_text())
            for field in ("wheel_sha256", "trace_wheel_sha256"):
                for name in compatibility[field]:
                    payload = name.encode()
                    (root / "wheels" / name).write_bytes(payload)
                    compatibility[field][name] = hashlib.sha256(payload).hexdigest()
            (root / "compatibility.json").write_text(json.dumps(compatibility))
            for platform in compatibility["platforms"]:
                sdk_wheel = root / "dist" / f"locomotion_aorta-{compatibility['sdk_version']}-cp310-cp310-{platform}.whl"
                sdk_wheel.write_bytes(platform.encode())
            output = Path(temporary) / "bundle"
            with mock.patch.object(package_release, "ROOT", root), mock.patch.object(
                package_release.subprocess, "check_output", side_effect=["fixture-head\n", ""]
            ):
                package_release.package([root / "wheels"], output)
            bundled = output / "config/pc_session_peer.json5"
            self.assertTrue(bundled.is_file())
            self.assertEqual([p.name for p in (output / "config").iterdir()], [source.name])
            manifest = json.loads((output / "MANIFEST.json").read_text())
            for relative in ("config/pc_session_peer.json5", "trace/README.md",
                             *("examples/" + name for name in examples)):
                expected = (ROOT / relative).read_bytes()
                with self.subTest(relative=relative):
                    self.assertEqual((output / relative).read_bytes(), expected)
                    self.assertEqual(manifest["files"][relative], hashlib.sha256(expected).hexdigest())
            for name, digest in compatibility["trace_wheel_sha256"].items():
                self.assertEqual(hashlib.sha256((output / "wheelhouse" / name).read_bytes()).hexdigest(), digest)
                self.assertEqual(manifest["files"]["wheelhouse/" + name], digest)
            trace_wheel = root / "wheels" / next(iter(compatibility["trace_wheel_sha256"]))
            saved = trace_wheel.read_bytes()
            trace_wheel.unlink()
            with mock.patch.object(package_release, "ROOT", root):
                missing_trace = Path(temporary) / "missing-trace"
                with self.assertRaisesRegex(ValueError, "missing wheel"):
                    package_release.package([root / "wheels"], missing_trace)
                self.assertFalse(missing_trace.exists())
                trace_wheel.write_bytes(b"corrupt trace wheel")
                corrupt_trace = Path(temporary) / "corrupt-trace"
                with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                    package_release.package([root / "wheels"], corrupt_trace)
                self.assertFalse(corrupt_trace.exists())
            trace_wheel.write_bytes(saved)
            for retired in ("brainco_hand_control.py", "gripper_external_lifecycle.py", "lowstate_subscriber.py",
                            "brainco_hand/brainco_hand_external.py", "gripper/gripper_external.py"):
                self.assertFalse((output / "examples" / retired).exists())
                self.assertNotIn("examples/" + retired, manifest["files"])
            self.assertEqual(sorted(p.name for p in (output / "wheelhouse").glob("locomotion_aorta-*.whl")),
                             [f"locomotion_aorta-{compatibility['sdk_version']}-cp310-cp310-{platform}.whl"
                              for platform in sorted(compatibility["platforms"])])
            # A single architecture or a pure/raw wheel must not masquerade as the release pair.
            arm = root / "dist" / f"locomotion_aorta-{compatibility['sdk_version']}-cp310-cp310-manylinux_2_35_aarch64.whl"
            arm.unlink()
            (root / "dist" / f"locomotion_aorta-{compatibility['sdk_version']}-py3-none-any.whl").write_bytes(b"retired pure wheel")
            missing = Path(temporary) / "missing-arm"
            with mock.patch.object(package_release, "ROOT", root):
                with self.assertRaisesRegex(ValueError, "missing audited SDK wheel"):
                    package_release.package([root / "wheels"], missing)
            self.assertFalse(missing.exists())
            self.assertEqual(manifest["pc_session_profile"], "config/pc_session_peer.json5")
            private_profile = json.loads(source.read_text())
            private_profile["transport"]["auth"]["usrpwd"]["password"] = "test-only-value"
            (root / "config/pc_session_peer.json5").write_text(json.dumps(private_profile))
            refused = Path(temporary) / "private-bundle"
            with mock.patch.object(package_release, "ROOT", root):
                with self.assertRaisesRegex(ValueError, "deployment placeholders"):
                    package_release.package([root / "wheels"], refused)
            self.assertFalse(refused.exists())

    def test_missing_wheels_fail_before_output_is_created(self):
        script = ROOT / "tools/package_release.py"
        self.assertTrue(script.is_file(), "offline release builder is missing")
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "release"
            result = subprocess.run(
                [sys.executable, str(script), "--wheelhouse", temporary,
                 "--output", str(output)],
                capture_output=True, text=True,
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("missing wheel", result.stderr)
            self.assertFalse(output.exists())

    def test_corrupted_dependency_is_rejected_before_output(self):
        script = ROOT / "tools/package_release.py"
        self.assertTrue(script.is_file(), "offline release builder is missing")
        manifest = json.loads((ROOT / "compatibility.json").read_text())
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            for name in manifest["wheel_sha256"]:
                (directory / name).write_bytes(b"corrupt")
            result = subprocess.run(
                [sys.executable, str(script), "--wheelhouse", temporary,
                 "--output", str(directory / "release")],
                capture_output=True, text=True,
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("SHA-256 mismatch", result.stderr)
            self.assertFalse((directory / "release").exists())
