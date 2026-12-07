"""Unit tests for examples/bsample_ab_pr/bsample_ab_pr.py safety gates and receipt checks."""
from dataclasses import replace
import importlib.util
from pathlib import Path
import unittest

from locomotion_aorta import (
    AnkleControlState,
    AnkleRequestedMode,
    BodyJointState,
    BodyState,
    ParallelCapability,
    ParallelDualSpaceState,
)
from body_fixtures import robot_info_reply
from test_controller import ASAMPLE_BODY_JOINT_NAMES, ControllerHarness

EXAMPLE_PATH = Path(__file__).resolve().parents[1] / 'examples/bsample_ab_pr/bsample_ab_pr.py'


def _load_example():
    spec = importlib.util.spec_from_file_location('bsample_ab_pr_example', EXAMPLE_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _bsample_names():
    names = list(ASAMPLE_BODY_JOINT_NAMES)
    names[13] = 'waist_roll_joint'
    names[14] = 'waist_pitch_joint'
    names[19:22] = ['left_wrist_yaw_joint', 'left_wrist_pitch_joint', 'left_wrist_roll_joint']
    names[26:29] = ['right_wrist_yaw_joint', 'right_wrist_pitch_joint', 'right_wrist_roll_joint']
    return tuple(names)


def _valid_ankle_cap():
    return ParallelCapability(
        active=True,
        supports_ab=True,
        supports_pr_damping=True,
        supports_pr_position=True,
        ab_kp_max=100.0,
        ab_kd_max=10.0,
    )


def _valid_waist_cap():
    return ParallelCapability(
        active=True,
        supports_ab=True,
        supports_pr_damping=True,
        supports_pr_position=True,
        motor_a_min=-0.9964,
        motor_a_max=0.8849,
        motor_b_min=-0.8849,
        motor_b_max=0.9964,
        pitch_min=-0.43625,
        pitch_max=0.43625,
        roll_min=-0.5235,
        roll_max=0.5235,
        ab_kp_max=200.0,
        ab_kd_max=10.0,
        motor_tau_max=30.0,
        pr_kp_pitch_max=120.0,
        pr_kd_pitch_min=0.5,
        pr_kd_pitch_max=10.0,
        pr_kp_roll_max=100.0,
        pr_kd_roll_max=10.0,
        joint_torque_enforce_motor_tau_cap=True,
        pr_box_radially_projected=True,
    )


def _make_info_reply(*, ankle_caps=None, waist_cap=None, supported_fields_override=None):
    reply = robot_info_reply()
    body = reply.info.body
    names = _bsample_names()
    overrides = supported_fields_override or {}
    body = replace(
        body,
        joint_names=names,
        joints=tuple(
            replace(
                j,
                is_mock=False,
                supported_fields=overrides.get(names[i], 31),
                valid_limits=31,
            )
            for i, j in enumerate(body.joints)
        ),
        motor_identities=tuple(replace(m, present=True) for m in body.motor_identities),
        layout_fingerprint=0xB5A11E,
        ankle_capabilities=(_valid_ankle_cap(), _valid_ankle_cap()) if ankle_caps is None else ankle_caps,
        waist_capability=_valid_waist_cap() if waist_cap is None else waist_cap,
    )
    return replace(reply, runtime_id=11, info=replace(reply.info, body=body))


class FakeExampleController:
    def __init__(self, info_reply, state_provider=None, baseline_state=None):
        self._info_reply = info_reply
        self._state_provider = state_provider
        self._baseline_state = baseline_state or BodyState(
            state_id=100,
            joints=tuple(BodyJointState() for _ in range(31)),
            runtime_id=11,
        )
        self.enter_calls = 0
        self.exit_calls = 0
        self.published = []
        self._seq = 0

    def get_robot_info(self, timeout):
        return self._info_reply

    def enter_external(self, timeout):
        self.enter_calls += 1

    def exit_external(self, timeout):
        self.exit_calls += 1

    def publish(self, command, *, target_names, required_fields):
        self._seq += 1
        sent = replace(command, session_id=701, sequence=self._seq)
        self.published.append((sent, target_names, required_fields))
        return sent

    def wait_body_state(self, timeout):
        if not self.published:
            return self._baseline_state
        assert self._state_provider is not None
        return self._state_provider(self.published[-1][0])


def _state_with_receipts(sent, *, waist_mode, state_id=None, left_seq=None, right_seq=None,
                         waist_seq=None, waist_key_valid=True, waist_fault=False,
                         waist_clamped=False, include_waist=True):
    def dual(mode, seq, *, key_valid=True, fault=False, clamped=False):
        return ParallelDualSpaceState(
            requested_mode=mode,
            effective_state=AnkleControlState.MOTOR_PD if mode == AnkleRequestedMode.AB else AnkleControlState.VIRTUAL_PD,
            applied_key_valid=key_valid,
            applied_session_id=sent.session_id if key_valid else 0,
            applied_sequence=(sent.sequence if seq is None else seq) if key_valid else 0,
            execution_fault=fault,
            total_tau_clamped=clamped,
        )
    return BodyState(
        state_id=(100 + sent.sequence * 10) if state_id is None else state_id,
        joints=tuple(BodyJointState() for _ in range(31)),
        runtime_id=11,
        ankles=(
            dual(AnkleRequestedMode.AB, left_seq),
            dual(AnkleRequestedMode.AB, right_seq),
        ),
        waist=dual(
            waist_mode,
            waist_seq,
            key_valid=waist_key_valid,
            fault=waist_fault,
            clamped=waist_clamped,
        ) if include_waist else None,
    )


class BSampleAbPrExampleTest(unittest.TestCase):
    def test_defaults_to_read_only_without_confirm_motion(self):
        ex = _load_example()
        args = ex.parse_args([])
        self.assertFalse(args.confirm_motion)
        ctrl = FakeExampleController(_make_info_reply())
        lines = []
        rc = ex.run(ctrl, confirm_motion=False, emit=lines.append)
        self.assertEqual(rc, 0)
        self.assertEqual(ctrl.enter_calls, 0)
        self.assertEqual(ctrl.published, [])
        self.assertTrue(any('--confirm-motion' in line for line in lines))
        self.assertTrue(any('e-stop' in line for line in lines))

    def test_preflight_rejects_incomplete_capabilities_before_enter_external(self):
        ex = _load_example()
        cases = [
            ('ab_only_waist', None, replace(_valid_waist_cap(), supports_pr_position=False), None),
            ('left_ankle_no_ab', (replace(_valid_ankle_cap(), supports_ab=False), _valid_ankle_cap()), None, None),
            ('symmetric_waist_travel', None, replace(_valid_waist_cap(), motor_a_min=-0.9, motor_a_max=0.9,
                                                     motor_b_min=-0.9, motor_b_max=0.9), None),
            ('missing_30nm_cap_flag', None, replace(_valid_waist_cap(), joint_torque_enforce_motor_tau_cap=False), None),
            ('missing_radial_projection', None, replace(_valid_waist_cap(), pr_box_radially_projected=False), None),
            ('missing_required_field_on_waist', None, None, {'waist_pitch_joint': 0x01}),
            ('missing_required_field_on_ankle', None, None, {'right_ankle_roll_joint': 0x09}),
        ]
        for label, ankle_caps, waist_cap, field_override in cases:
            with self.subTest(label=label):
                ctrl = FakeExampleController(_make_info_reply(
                    ankle_caps=ankle_caps,
                    waist_cap=waist_cap,
                    supported_fields_override=field_override,
                ))
                with self.assertRaises(RuntimeError):
                    ex.run(ctrl, confirm_motion=True, cycles=2, emit=lambda _: None)
                self.assertEqual(ctrl.enter_calls, 0)
                self.assertEqual(ctrl.exit_calls, 0)
                self.assertEqual(ctrl.published, [])

    def test_motion_verifies_all_three_receipts_and_declares_explicit_targets(self):
        ex = _load_example()
        calls = {'n': 0}

        def provide_state(sent):
            calls['n'] += 1
            mode = AnkleRequestedMode.AB if sent.sequence % 2 == 1 else AnkleRequestedMode.PR
            # First poll returns stale sequence (seq - 1); second poll returns matching receipts.
            if calls['n'] % 2 == 1:
                return _state_with_receipts(sent, waist_mode=mode,
                                            state_id=100 + sent.sequence * 10 - 1,
                                            left_seq=sent.sequence - 1,
                                            right_seq=sent.sequence - 1,
                                            waist_seq=sent.sequence - 1)
            return _state_with_receipts(sent, waist_mode=mode)

        now = [0.0]
        def fake_monotonic():
            now[0] += 0.01
            return now[0]

        ctrl = FakeExampleController(_make_info_reply(), state_provider=provide_state)
        rc = ex.run(
            ctrl,
            confirm_motion=True,
            cycles=2,
            receipt_timeout=0.5,
            emit=lambda _: None,
            monotonic=fake_monotonic,
            sleep=lambda _: None,
        )
        self.assertEqual(rc, 0)
        self.assertEqual(ctrl.enter_calls, 1)
        self.assertEqual(ctrl.exit_calls, 1)
        self.assertEqual(len(ctrl.published), 2)
        for _, target_names, required_fields in ctrl.published:
            self.assertEqual(target_names, ex.TARGET_JOINTS)
            self.assertEqual(required_fields, ex.REQUIRED_FIELDS)

    def test_unkeyed_post_publish_fault_aborts_immediately_even_if_later_healthy(self):
        """Hardware omits applied key on execution_fault; post-publish fault must abort BEFORE key filtering."""
        ex = _load_example()
        baseline = BodyState(
            state_id=500,
            joints=tuple(BodyJointState() for _ in range(31)),
            runtime_id=11,
            ankles=(ParallelDualSpaceState(execution_fault=True), ParallelDualSpaceState()),
            waist=ParallelDualSpaceState(execution_fault=True),
        )
        polls = {'n': 0}

        def provide_state(sent):
            polls['n'] += 1
            if polls['n'] == 1:
                # Cached pre-publish state (same state_id as baseline) must be ignored.
                return baseline
            if polls['n'] == 2:
                # Fresh post-publish state with execution_fault=True and applied_key_valid=False!
                return _state_with_receipts(
                    sent,
                    waist_mode=AnkleRequestedMode.AB,
                    state_id=501,
                    waist_key_valid=False,
                    waist_fault=True,
                )
            # Even if a later state looks healthy, the loop must NEVER reach it.
            return _state_with_receipts(sent, waist_mode=AnkleRequestedMode.AB, state_id=502)

        now = [0.0]
        def fake_monotonic():
            now[0] += 0.01
            return now[0]

        ctrl = FakeExampleController(_make_info_reply(), state_provider=provide_state, baseline_state=baseline)
        with self.assertRaisesRegex(RuntimeError, 'execution_fault=True'):
            ex.run(
                ctrl,
                confirm_motion=True,
                cycles=4,
                receipt_timeout=0.5,
                emit=lambda _: None,
                monotonic=fake_monotonic,
                sleep=lambda _: None,
            )
        self.assertEqual(polls['n'], 2)
        self.assertEqual(ctrl.enter_calls, 1)
        self.assertEqual(ctrl.exit_calls, 1)
        self.assertEqual(len(ctrl.published), 1)

    def test_partial_post_publish_state_with_left_ankle_fault_aborts_before_healthy_frame(self):
        """Missing waist + faulted left_ankle on a post-publish state must abort immediately, not be masked by a later healthy frame."""
        ex = _load_example()
        baseline = BodyState(
            state_id=600,
            joints=tuple(BodyJointState() for _ in range(31)),
            runtime_id=11,
        )
        polls = {'n': 0}

        def provide_state(sent):
            polls['n'] += 1
            if polls['n'] == 1:
                return baseline
            if polls['n'] == 2:
                # Missing waist, left_ankle faulted (and unkeyed).
                return BodyState(
                    state_id=601,
                    joints=tuple(BodyJointState() for _ in range(31)),
                    runtime_id=11,
                    ankles=(
                        ParallelDualSpaceState(execution_fault=True, applied_key_valid=False),
                        ParallelDualSpaceState(execution_fault=False, applied_key_valid=False),
                    ),
                    waist=None,
                )
            # Subsequent healthy matching state must never be reached.
            return _state_with_receipts(sent, waist_mode=AnkleRequestedMode.AB, state_id=602)

        now = [0.0]
        def fake_monotonic():
            now[0] += 0.01
            return now[0]

        ctrl = FakeExampleController(_make_info_reply(), state_provider=provide_state, baseline_state=baseline)
        with self.assertRaisesRegex(RuntimeError, 'left_ankle reported execution_fault=True'):
            ex.run(
                ctrl,
                confirm_motion=True,
                cycles=4,
                receipt_timeout=0.5,
                emit=lambda _: None,
                monotonic=fake_monotonic,
                sleep=lambda _: None,
            )
        self.assertEqual(polls['n'], 2)
        self.assertEqual(ctrl.enter_calls, 1)
        self.assertEqual(ctrl.exit_calls, 1)
        self.assertEqual(len(ctrl.published), 1)

    def test_receipt_fault_clamp_or_timeout_stops_and_exits_external(self):
        ex = _load_example()
        for label, provider in (
            ('waist_fault', lambda sent: _state_with_receipts(
                sent, waist_mode=AnkleRequestedMode.AB, waist_fault=True)),
            ('waist_clamped', lambda sent: _state_with_receipts(
                sent, waist_mode=AnkleRequestedMode.AB, waist_clamped=True)),
            ('mode_mismatch', lambda sent: _state_with_receipts(
                sent, waist_mode=AnkleRequestedMode.PR)),
            ('stale_timeout', lambda sent: _state_with_receipts(
                sent, waist_mode=AnkleRequestedMode.AB, waist_seq=0)),
            ('missing_waist_state', lambda sent: _state_with_receipts(
                sent, waist_mode=AnkleRequestedMode.AB, include_waist=False)),
        ):
            with self.subTest(label=label):
                now = [0.0]
                def fake_monotonic():
                    now[0] += 0.2
                    return now[0]
                ctrl = FakeExampleController(_make_info_reply(), state_provider=provider)
                with self.assertRaises(RuntimeError):
                    ex.run(
                        ctrl,
                        confirm_motion=True,
                        cycles=4,
                        receipt_timeout=0.3,
                        emit=lambda _: None,
                        monotonic=fake_monotonic,
                        sleep=lambda _: None,
                    )
                self.assertEqual(ctrl.enter_calls, 1)
                self.assertEqual(ctrl.exit_calls, 1)
                self.assertEqual(len(ctrl.published), 1)


if __name__ == '__main__':
    unittest.main()
