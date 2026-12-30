from body_fixtures import joint_with_limits, named_roster
from body_fixtures import body_array_frame, sample_motor, robot_info_reply, sample_state
from dataclasses import replace
import math
import unittest
from types import SimpleNamespace
from unittest import mock

from examples.external_control import external_control
from examples.body_state_subscriber import body_state_subscriber
from locomotion_aorta import (
    CONTROL_ACK_TOPIC,
    CONTROL_REQUEST_TOPIC,
    CONTROL_STATUS_TOPIC,
    BODY_CMD_TOPIC,
    BODY_STATE_TOPIC,
    ControlAck,
    ControlOperation,
    ControlStatus,
    ExternalController,
    ExternalPhase,
    BodyState,
)
from fake_transport import FakeTransport
from locomotion_aorta._policy_state import ASAMPLE_BODY_JOINT_NAMES, body_joint_order


def example_robot_info_reply(compact=False):
    reply = robot_info_reply(compact=False)
    body = named_roster(reply.info.body, ASAMPLE_BODY_JOINT_NAMES)
    return replace(reply, info=replace(reply.info, body=body))


class InfoDisplayTest(unittest.TestCase):
    def test_endpoint_axis_table_uses_same_runtime_and_valid_zero(self):
        from locomotion_aorta import EndEffectorCapability, EndEffectorInfo
        from locomotion_aorta.end_effector_types import Field, PositionDomain, TorqueDomain
        from locomotion_aorta._policy_state import format_robot_info
        reply = example_robot_info_reply(compact=False)
        info = EndEffectorInfo(runtime_id=reply.runtime_id, layout_id=7, side=1,
            axis_names=('finger',), position_domain=(PositionDomain.TOTAL_OPENING,),
            torque_domain=(TorqueDomain.VENDOR_UNCONFIRMED,), supported_modes=(2,),
            supported_command_fields=(Field.POS | Field.VEL,), supported_state_fields=(Field.POS,),
            valid_limits=(Field.POS,), pos_min=(0.,), pos_max=(0.,),
            vel_min=(0.,), vel_max=(0.,), is_mock=(False,))
        left = EndEffectorCapability(1, False, info, True, 0, '')
        reply = replace(reply, info=replace(reply.info, end_effectors=(left, reply.info.end_effectors[1])))
        text = format_robot_info(reply)
        self.assertIn('LEFT 0 finger is_mock=False pos=[0.0, 0.0] m vel=unknown', text)
        self.assertIn('tau=unsupported', text)
        with self.assertRaisesRegex(ValueError, 'runtime_id/side'):
            format_robot_info(replace(reply, runtime_id=reply.runtime_id + 1))
        with self.assertRaisesRegex(ValueError, 'runtime_id must be nonzero'):
            format_robot_info(replace(reply, info=replace(reply.info, end_effectors=(
                replace(left, info=replace(info, runtime_id=0)), reply.info.end_effectors[1]))))

    def test_selected_observation_keeps_its_own_runtime_and_identity(self):
        from locomotion_aorta._end_effector_codec import validate_observations
        from locomotion_aorta.end_effector_types import SampleRef, SampleStream
        selected = SampleRef(100, SampleStream.EE_STATE, 1, 100, 20, 3)
        validate_observations(100, (selected,), sources=((SampleStream.EE_STATE, 1),))
        self.assertEqual((selected.runtime_id, selected.sample_id, selected.source_time_us), (100, 100, 20))
        for sample in (replace(selected, runtime_id=101), replace(selected, runtime_id=0)):
            with self.assertRaises(ValueError):
                validate_observations(100, (sample,), sources=((SampleStream.EE_STATE, 1),))

    def test_mock_endpoint_axis_cannot_be_a_motion_target(self):
        from locomotion_aorta import EndEffectorInfo, EndEffectorTarget
        from locomotion_aorta._end_effector_codec import prepare_target
        from locomotion_aorta.end_effector_types import Field, PositionDomain, TorqueDomain, ControlMode
        info = EndEffectorInfo(runtime_id=100, layout_id=7, side=1, axis_names=('finger',),
            position_domain=(PositionDomain.TOTAL_OPENING,), torque_domain=(TorqueDomain.MOTOR_SHAFT,),
            supported_modes=(2,), supported_command_fields=(Field.POS,), supported_state_fields=(Field.POS,),
            valid_limits=(Field.POS,), pos_min=(0.,), pos_max=(1.,), is_mock=(True,))
        target = EndEffectorTarget(mode=(ControlMode.POSITION,), command_fields=(Field.POS,), pos=(0.,))
        with self.assertRaisesRegex(ValueError, 'no physical device'):
            prepare_target(info, target)

    def test_real_info_reports_valid_zero_unknown_and_failure_separately(self):
        from locomotion_aorta._policy_state import format_robot_info
        reply = example_robot_info_reply(compact=False)
        joints = list(reply.info.body.virtual_joints)
        joints[0] = joint_with_limits(joints[0], q_min=0.0, q_max=0.0)
        joints[1] = joint_with_limits(joints[1], valid_limits=joints[1].limits.valid_limits & ~1)
        body = replace(reply.info.body, virtual_joints=tuple(joints))
        endpoints = list(reply.info.end_effectors)
        endpoints[0] = replace(endpoints[0], is_mock=False, reason='initialization failed')
        text = format_robot_info(replace(reply, info=replace(reply.info, body=body,
                                      end_effectors=tuple(endpoints))))
        self.assertIn('0 left_hip_pitch_joint is_mock=False q=[0.0, 0.0] rad', text)
        self.assertIn('1 left_hip_roll_joint is_mock=False q=unknown', text)
        self.assertIn('LEFT: is_mock=False ready=False', text)
        self.assertIn('initialization failed', text)
        self.assertIn('RIGHT: is_mock=True ready=False', text)

    def test_invalid_roster_is_rejected_before_any_table_is_emitted(self):
        reply = example_robot_info_reply(compact=False)
        bad = replace(reply.info.body, virtual_joints=reply.info.body.virtual_joints[:-1])
        controller = mock.Mock()
        controller.get_robot_info.return_value = replace(reply, info=replace(reply.info, body=bad))
        emit = mock.Mock()
        with self.assertRaises(RuntimeError):
            external_control.require_body_info(controller, 1.0, emit_info=emit)
        emit.assert_not_called()
        controller.get_robot_info.assert_called_once_with(1.0)


class RecordingController:
    def __init__(
        self,
        clock: "FakeClock",
        *,
        advance_lowstate: bool = True,
        cancel_action: str = "PASSIVE",
        fail_phase_after_commands: int | None = None,
        reject_after_commands: int | None = None,
        stale_after_commands: int | None = None,
        drift_command_range: tuple[int, int] | None = None,
        drift_position_rad: float = 0.2,
        follow_commands: bool = True,
        trace_output=None,
    ) -> None:
        self.clock = clock
        self.advance_lowstate = advance_lowstate
        self.cancel_action = cancel_action
        self.fail_phase_after_commands = fail_phase_after_commands
        self.reject_after_commands = reject_after_commands
        self.stale_after_commands = stale_after_commands
        self.drift_command_range = drift_command_range
        self.drift_position_rad = drift_position_rad
        self.follow_commands = follow_commands
        self.transport = FakeTransport()
        self.transport.get_robot_info = lambda timeout: replace(
            example_robot_info_reply(compact=False), runtime_id=100)
        self.controller = ExternalController(
            client_id=7, _transport=self.transport, trace_output=trace_output
        )
        self.calls: list[str] = []
        self.status_sequence = 0
        self.state_id = 6
        self.measured_q = [0.1] * 31
        self.measured_dq = [0.0] * 31
        self.attitude_valid = True
        self.command_count = 0
        self.command_times: list[float] = []
        self.transport.on_publish = self._on_publish
        self._emit_body_state()

    @property
    def status(self):
        return self.controller.status

    def emit_status_change(self, **changes):
        status = self.status
        self.transport.emit(CONTROL_STATUS_TOPIC, replace(
            status, status_seq=status.status_seq + 1, **changes))

    def wait_body_state(self, timeout: float):
        self.calls.append("wait_body_state")
        self._emit_body_state()
        return self.controller.wait_body_state(timeout)
    def wait_state(self, timeout):
        return body_array_frame(self.wait_body_state(timeout))

    def get_robot_info(self, timeout: float):
        return self.controller.get_robot_info(timeout)

    def enter_external(self, timeout: float):
        self.calls.append("enter_external")
        return self.controller.enter_external(timeout)

    def publish(self, command, *, target_names=None, required_fields=None):
        self.calls.append("publish")
        published = self.controller.publish(command, target_names=target_names,
                                            required_fields=required_fields)
        if self.follow_commands:
            self.measured_q = [motor.q for motor in command.joints]
        return published

    def exit_external(self, timeout: float):
        self.calls.append("exit_external")
        return self.controller.exit_external(timeout)

    def close(self) -> None:
        self.controller.close()

    def _emit_body_state(self) -> None:
        if self.advance_lowstate and not (
            self.stale_after_commands is not None
            and self.command_count >= self.stale_after_commands
        ):
            self.state_id += 1
        emitted_q = self.measured_q
        if (
            self.drift_command_range is not None
            and self.drift_command_range[0]
            <= self.command_count
            < self.drift_command_range[1]
        ):
            emitted_q = [q + self.drift_position_rad for q in emitted_q]
        self.transport.emit(
            BODY_STATE_TOPIC,
            sample_state(
                state_id=self.state_id,
                runtime_id=100,
                ts_state_real_us=int(self.clock.monotonic() * 1_000_000),
                joints=tuple(
                    sample_motor(q=q, dq=dq)
                    for i, (q, dq) in enumerate(zip(emitted_q, self.measured_dq))
                ),
                attitude_valid=self.attitude_valid,
            ),
        )

    def _on_publish(self, topic, message) -> None:
        if topic == BODY_CMD_TOPIC:
            self.command_count += 1
            self.command_times.append(self.clock.monotonic())
            phase = ExternalPhase.RUNNING
            reject_count = 0
            if (
                self.fail_phase_after_commands is not None
                and self.command_count >= self.fail_phase_after_commands
            ):
                phase = ExternalPhase.TIMEOUT_HOLD
            if (
                self.reject_after_commands is not None
                and self.command_count >= self.reject_after_commands
            ):
                reject_count = 1
            if phase != ExternalPhase.RUNNING or reject_count:
                self.status_sequence += 1
                self.transport.emit(
                    CONTROL_STATUS_TOPIC,
                    ControlStatus(
                        status_seq=self.status_sequence,
                        current_action="EXTERNAL",
                        phase=phase,
                        client_id=9,
                        control_id=13,
                        runtime_id=100,
                        generation=17,
                        reject_count=reject_count,
                        stamp_monotonic_ns=(
                            1_000_000_000 + self.command_count
                        ), active_joint_space=1
                    ),
                )
            return
        if topic != CONTROL_REQUEST_TOPIC:
            return
        if message.operation == ControlOperation.PREPARE:
            self.transport.emit(
                CONTROL_ACK_TOPIC,
                ControlAck(
                    request_id=message.request_id,
                    operation=message.operation,
                    accepted=True,
                    client_id=9,
                    control_id=13,
                    runtime_id=100,
                ),
            )
        elif message.operation == ControlOperation.COMMIT:
            self.transport.emit(
                CONTROL_ACK_TOPIC,
                ControlAck(
                    request_id=message.request_id,
                    operation=message.operation,
                    accepted=True,
                    client_id=9,
                    control_id=13,
                    runtime_id=100,
                ),
            )
            self.status_sequence += 1
            self.transport.emit(
                CONTROL_STATUS_TOPIC,
                ControlStatus(
                    status_seq=self.status_sequence,
                    current_action="EXTERNAL",
                    phase=ExternalPhase.RUNNING,
                    client_id=9,
                    control_id=13,
                    runtime_id=100,
                    generation=17,
                    stamp_monotonic_ns=1_000_000_000, active_joint_space=1
                ),
            )
        elif message.operation == ControlOperation.CANCEL:
            self.transport.emit(
                CONTROL_ACK_TOPIC,
                ControlAck(
                    request_id=message.request_id,
                    operation=message.operation,
                    accepted=True,
                    client_id=9,
                    control_id=13,
                    runtime_id=100,
                ),
            )
            self.status_sequence += 1
            self.transport.emit(
                CONTROL_STATUS_TOPIC,
                ControlStatus(
                    status_seq=self.status_sequence,
                    current_action=self.cancel_action,
                    phase=ExternalPhase.IDLE,
                    client_id=9,
                    control_id=13,
                    runtime_id=100,
                    stamp_monotonic_ns=2_000_000_000, active_joint_space=1
                ),
            )


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def monotonic(self) -> float:
        return self.now

    def sleep(self, duration: float) -> None:
        self.now += duration


class ExamplesSmokeTest(unittest.TestCase):
    def test_body_state_example_prints_snapshot_without_entering_external(self):
        state = sample_state(state_id=8, ts_state_real_us=0, attitude_valid=True,
                          joints=tuple(sample_motor(q=0.1, dq=0.0)
                                       for i in range(31)))
        source = SimpleNamespace(wait_state=mock.Mock(return_value=body_array_frame(state)))
        output: list[str] = []
        body_state_subscriber.run_once(source, timeout=0.1, emit=output.append)
        source.wait_state.assert_called_once_with(0.1)
        self.assertEqual(
            output,
            ["state_id=8 ts_state_real_us=0"]
            + [
                f"joint[{index}] error_code=0 q=0.100000 dq=0.000000"
                for index in range(31)
            ],
        )

    def test_subscriber_uses_fixed_position_domain_units(self):
        from examples.end_effector_state_subscriber import end_effector_state_subscriber as subscriber
        from locomotion_aorta.end_effector_types import Field, PositionDomain, _POSITION_DOMAIN_UNITS

        state = SimpleNamespace(runtime_id=100, layout_id=7, side=1, state_id=4,
                                sample_status=0, pos=(.25, .5, .75),
                                valid_fields=(Field.POS,) * 3, error_code=(0,) * 3)
        info = SimpleNamespace(runtime_id=100, layout_id=7, side=1,
                               axis_names=('angle', 'opening', 'unknown'),
                               position_domain=(PositionDomain.JOINT_ANGLE,
                                                PositionDomain.TOTAL_OPENING, 255),
                               is_mock=(False,) * 3)
        client = SimpleNamespace(side='left', wait_info=mock.Mock(return_value=info),
                                 wait_state=mock.Mock(return_value=state))
        with mock.patch('locomotion_aorta.end_effector_types._POSITION_DOMAIN_UNITS',
                        wraps=_POSITION_DOMAIN_UNITS) as units:
            lines = []
            subscriber.run_once(client, timeout=.1, emit=lines.append)
        self.assertEqual(units.get.call_args_list,
                         [mock.call(domain, 'unknown') for domain in info.position_domain])
        self.assertIn('pos=0.250000 rad', lines[-3])
        self.assertIn('pos=0.500000 m', lines[-2])
        self.assertIn('pos=0.750000 unknown', lines[-1])

    def test_body_info_masks_absent_slots_and_installed_errors_are_rejected(self):
        from dataclasses import replace
        motors = [sample_motor() for _ in range(31)]
        motors[14] = sample_motor(q=math.nan, dq=math.inf)
        state = sample_state(1, tuple(motors), attitude_valid=True)
        info = example_robot_info_reply(compact=False).info.body
        external_control._validate_body_state(body_array_frame(state), body_info=info, require_stationary=True)
        for error in (3, 20, 255):
            motors[0] = replace(motors[0], error_code=error)
            with self.subTest(error=error), self.assertRaisesRegex(RuntimeError, f'error_code={error}'):
                external_control._validate_body_state(body_array_frame(replace(state, motor_joints=tuple(motors))),
                                                      body_info=info, require_stationary=False)

    def test_profile_rejects_mock_target_and_keeps_non_target_readonly(self):
        info = example_robot_info_reply(compact=False).info.body
        slots = external_control._body_target_slots(info)
        self.assertEqual(len(slots), 30)
        self.assertNotIn(14, slots)
        self.assertTrue(info.virtual_joints[14].is_mock)
        joints = list(info.virtual_joints)
        joints[0] = replace(joints[0], is_mock=True)
        self.assertNotEqual(joints[0].limits.supported_fields, 0)
        with self.assertRaisesRegex(ValueError, 'policy joints are unavailable'):
            external_control._body_target_slots(replace(info, virtual_joints=tuple(joints)))
        with mock.patch('locomotion_aorta._policy_state.body_joint_order',
                        wraps=body_joint_order) as shared_order:
            self.assertEqual(slots, external_control._body_target_slots(info))
        self.assertEqual(1, shared_order.call_count)
        required = shared_order.call_args.kwargs['required_names']
        self.assertEqual(30, len(required))
        self.assertEqual({info.virtual_joint_names[i] for i in slots}, set(required))
        missing = named_roster(info, tuple('missing_joint' if i == 0 else name
                                                 for i, name in enumerate(info.virtual_joint_names)))
        with self.assertRaisesRegex(ValueError, 'full 30-joint'):
            external_control._body_target_slots(missing)
        unavailable = list(info.virtual_joints)
        unavailable[0] = joint_with_limits(unavailable[0], supported_fields=0)
        with self.assertRaisesRegex(ValueError, 'position capability unavailable'):
            external_control._body_target_slots(replace(info, virtual_joints=tuple(unavailable)))
        bad_zero = list(info.virtual_joints)
        bad_zero[0] = joint_with_limits(bad_zero[0], q_min=1.0, q_max=2.0)
        with self.assertRaisesRegex(ValueError, 'zero outside position limit'):
            external_control._body_target_slots(replace(info, virtual_joints=tuple(bad_zero)), require_zero=True)
        self.assertEqual(slots, external_control._body_target_slots(
            replace(info, virtual_joints=tuple(bad_zero))))
        state = sample_state(1, tuple(sample_motor() for _ in range(31)), attitude_valid=True)
        with self.assertRaisesRegex(ValueError, 'no target slots'):
            external_control._validate_body_state(body_array_frame(state), body_info=info,
                                                  require_stationary=True, target_slots=())

    def test_body_joint_order_does_not_require_position_limits(self):
        info = example_robot_info_reply(compact=False).info.body
        joint = joint_with_limits(info.virtual_joints[0], valid_limits=info.virtual_joints[0].limits.valid_limits & ~1,
                        q_min=math.nan, q_max=math.nan)
        info = replace(info, virtual_joints=(joint,) + info.virtual_joints[1:])
        self.assertEqual(body_joint_order(info, required_names=(info.virtual_joint_names[0],)),
                         info.virtual_joint_names)

    def test_external_example_runs_full_body_round_trip_and_enters_passive(self):
        clock = FakeClock()
        harness = RecordingController(clock)
        self.addCleanup(harness.close)
        output: list[str] = []

        external_control.run(
            harness,
            timeout=1.0,
            sleep=clock.sleep,
            monotonic=clock.monotonic,
            emit=output.append,
        )
        self.assertEqual(sum(text.startswith('Body Info:') for text in output), 1)

        self.assertEqual(harness.calls[0], "wait_body_state")
        self.assertIn("enter_external", harness.calls)
        self.assertEqual(harness.calls[-1], "exit_external")
        commands = [
            message
            for topic, message in harness.transport.published
            if topic == BODY_CMD_TOPIC
        ]
        self.assertEqual(len(commands), 301)
        self.assertEqual(
            [command.sequence for command in commands],
            list(range(1, 302)),
        )
        self.assertEqual(len(commands[0].joints), 31)
        self.assertTrue(
            all(motor.q == (0.0 if i == 14 else 0.1) for i, motor in enumerate(commands[0].joints))
        )
        self.assertTrue(
            all(motor.q == 0.0 for motor in commands[100].joints)
        )
        for slot, motor in enumerate(commands[250].joints):
            self.assertEqual(motor.q, 0.0 if slot in (14, 18, 25) else 0.1)
        max_step = max(
            abs(current.joints[0].q - previous.joints[0].q)
            for previous, current in zip(commands, commands[1:])
        )
        self.assertLessEqual(max_step, 0.002)
        self.assertEqual(commands[0].joints[0].kp, 100.0)
        self.assertEqual(commands[0].joints[14].kp, 0.0)
        self.assertEqual(commands[0].joints[14].kd, 0.0)
        for command in commands:
            for slot in (15, 18, 22, 25):
                self.assertEqual(command.joints[slot].kp, 80.0)
                self.assertEqual(
                    command.joints[slot].kd,
                    2.0,
                )
            self.assertEqual(command.joints[29].kp, 50.0)
            self.assertEqual(command.joints[29].kd, 2.0)
            self.assertEqual(command.joints[30].kd, 2.0)
            for slot in (16, 17, 23, 24):
                self.assertEqual(command.joints[slot].kp, 40.0)
        self.assertEqual(output[-1], "CANCEL confirmed PASSIVE")

    def test_return_offsets_only_elbows_toward_zero_without_crossing_zero(self):
        for left, right, expected_left, expected_right in (
            (0.3, -0.3, 0.125467074800567, -0.125467074800567),
            (-0.3, 0.3, -0.125467074800567, 0.125467074800567),
            (0.17453292519943295, -0.17453292519943295, 0.0, 0.0),
            (0.1, -0.1, 0.0, 0.0),
            (0.0, 0.0, 0.0, 0.0),
        ):
            with self.subTest(left=left, right=right):
                clock = FakeClock()
                harness = RecordingController(clock)
                self.addCleanup(harness.close)
                harness.measured_q[18] = left
                harness.measured_q[25] = right
                external_control.run(
                    harness, timeout=1.0, sleep=clock.sleep,
                    monotonic=clock.monotonic, emit=lambda _: None,
                )
                commands = [
                    message for topic, message in harness.transport.published
                    if topic == BODY_CMD_TOPIC
                ]
                for slot, motor in enumerate(commands[-1].joints):
                    expected = {14: 0.0, 18: expected_left, 25: expected_right}.get(
                        slot, 0.1
                    )
                    self.assertAlmostEqual(motor.q, expected)
                for slot, start in ((18, left), (25, right)):
                    positions = [
                        command.joints[slot].q for command in commands
                    ]
                    self.assertGreaterEqual(min(positions), min(start, 0.0))
                    self.assertLessEqual(max(positions), max(start, 0.0))
                    self.assertLessEqual(
                        max(abs(b - a) for a, b in zip(positions, positions[1:])),
                        0.002,
                    )
                self.assertEqual(harness.status.current_action, "PASSIVE")

    def test_zero_and_return_have_distinct_position_tolerances(self):
        for phase, window, error, accepted in (
            ("zero", (101, 151), 0.06, True),
            ("zero", (101, 151), 0.08, True),
            ("zero", (101, 151), 0.081, False),
            ("return", (251, 301), 0.049, True),
            ("return", (251, 301), 0.051, False),
            ("return", (251, 301), 0.06, False),
        ):
            with self.subTest(phase=phase, error=error):
                clock = FakeClock()
                harness = RecordingController(
                    clock, drift_command_range=window, drift_position_rad=error
                )
                self.addCleanup(harness.close)
                output: list[str] = []
                if accepted:
                    external_control.run(
                        harness, timeout=1.0, sleep=clock.sleep,
                        monotonic=clock.monotonic, emit=output.append,
                    )
                    self.assertIn("return endpoint settled", output)
                else:
                    with self.assertRaisesRegex(
                        RuntimeError, f"{phase} endpoint did not settle"
                    ):
                        external_control.run(
                            harness, timeout=1.0, sleep=clock.sleep,
                            monotonic=clock.monotonic, emit=output.append,
                        )
                    self.assertNotIn("return endpoint settled", output)
                self.assertEqual(harness.status.current_action, "PASSIVE")

    def test_zero_tolerance_does_not_relax_endpoint_velocity_limit(self):
        clock = FakeClock()
        harness = RecordingController(clock)
        self.addCleanup(harness.close)

        def sleep_with_motion(duration: float) -> None:
            clock.sleep(duration)
            if harness.command_count >= 100:
                harness.measured_dq[17] = 0.051

        with self.assertRaisesRegex(RuntimeError, "zero endpoint did not settle"):
            external_control.run(
                harness, timeout=1.0, sleep=sleep_with_motion,
                monotonic=clock.monotonic, emit=lambda _: None,
            )
        self.assertEqual(harness.status.current_action, "PASSIVE")

    def test_external_example_does_not_burst_after_scheduler_stall(self):
        clock = FakeClock()
        harness = RecordingController(clock)
        self.addCleanup(harness.close)
        stalled = False

        def sleep_with_stall(duration: float) -> None:
            nonlocal stalled
            clock.sleep(duration)
            if harness.command_count == 10 and not stalled:
                clock.now += 0.3
                stalled = True

        external_control.run(
            harness,
            timeout=1.0,
            sleep=sleep_with_stall,
            monotonic=clock.monotonic,
            emit=lambda _: None,
        )

        self.assertTrue(stalled)
        self.assertGreater(len(harness.command_times), 1)
        self.assertGreaterEqual(
            min(
                current - previous
                for previous, current in zip(
                    harness.command_times, harness.command_times[1:]
                )
            )
            + 1e-12,
            external_control.PERIOD_S,
        )

    def test_external_example_runs_large_pose_with_zero_deadline(self):
        clock = FakeClock()
        harness = RecordingController(clock)
        self.addCleanup(harness.close)
        harness.measured_q[26] = -1.95
        external_control.run(
            harness, timeout=1.0, sleep=clock.sleep,
            monotonic=clock.monotonic, emit=lambda _: None,
        )
        requests = [
            message for topic, message in harness.transport.published
            if topic == CONTROL_REQUEST_TOPIC
        ]
        self.assertFalse(hasattr(requests[0], "requested_lease_ms"))
        commands = [
            message for topic, message in harness.transport.published
            if topic == BODY_CMD_TOPIC
        ]
        positions = [command.joints[26].q for command in commands]
        self.assertEqual(positions[0], -1.95)
        self.assertIn(0.0, positions)
        self.assertEqual(positions[-1], -1.95)
        max_step = max(abs(b - a) for a, b in zip(positions, positions[1:]))
        self.assertLessEqual(max_step, 0.002)
        duration = harness.command_times[-1] - harness.command_times[0]
        self.assertGreater(duration, 60.0)
        self.assertLess(duration, 61.0)
        self.assertEqual(harness.status.current_action, "PASSIVE")

    def test_external_example_runs_beyond_old_duration_and_cancels(self):
        clock = FakeClock()
        harness = RecordingController(clock)
        self.addCleanup(harness.close)
        harness.measured_q = [3.0] * 31

        external_control.run(
            harness,
            timeout=1.0,
            sleep=clock.sleep,
            monotonic=clock.monotonic,
            emit=lambda _: None,
        )

        self.assertGreater(harness.command_times[-1] - harness.command_times[0], 90.0)
        self.assertIn("enter_external", harness.calls)
        self.assertEqual(harness.calls[-1], "exit_external")
        requests = [
            message for topic, message in harness.transport.published
            if topic == CONTROL_REQUEST_TOPIC
        ]
        self.assertEqual(
            [request.operation for request in requests],
            [ControlOperation.PREPARE, ControlOperation.COMMIT, ControlOperation.CANCEL],
        )
        self.assertTrue(all(not hasattr(request, "requested_lease_ms") for request in requests))
        self.assertEqual(harness.status.current_action, "PASSIVE")

    def test_external_example_rejects_stale_preflight_lowstate(self):
        clock = FakeClock()
        harness = RecordingController(clock, advance_lowstate=False)
        self.addCleanup(harness.close)

        with self.assertRaisesRegex(RuntimeError, "body state.*stale"):
            external_control.run(
                harness,
                timeout=1.0,
                sleep=clock.sleep,
                monotonic=clock.monotonic,
                emit=lambda _: None,
            )

        self.assertNotIn("enter_external", harness.calls)

    def test_external_example_requires_passive_after_cancel(self):
        clock = FakeClock()
        harness = RecordingController(clock, cancel_action="EMERGENCY")
        self.addCleanup(harness.close)

        with self.assertRaisesRegex(RuntimeError, "expected PASSIVE"):
            external_control.run(
                harness,
                timeout=1.0,
                sleep=clock.sleep,
                monotonic=clock.monotonic,
                emit=lambda _: None,
            )

    def test_external_example_cancels_on_timeout_hold(self):
        clock = FakeClock()
        harness = RecordingController(clock, fail_phase_after_commands=1)
        self.addCleanup(harness.close)

        with self.assertRaisesRegex(RuntimeError, "no longer.*RUNNING"):
            external_control.run(
                harness,
                timeout=1.0,
                sleep=clock.sleep,
                monotonic=clock.monotonic,
                emit=lambda _: None,
            )

        self.assertEqual(harness.calls[-1], "exit_external")

    def test_external_example_cancels_on_owner_identity_change(self):
        for field, value in (('generation', 84), ('client_id', 17), ('control_id', 19)):
            with self.subTest(field=field):
                clock = FakeClock()
                harness = RecordingController(clock)
                self.addCleanup(harness.close)
                original = harness.transport.on_publish
                def publish(topic, message):
                    original(topic, message)
                    if topic == BODY_CMD_TOPIC and harness.command_count == 1:
                        harness.emit_status_change(**{field: value})
                harness.transport.on_publish = publish
                with self.assertRaisesRegex(RuntimeError, 'ownership is no longer'):
                    external_control.run(harness, timeout=1.0, sleep=clock.sleep,
                                         monotonic=clock.monotonic, emit=lambda _: None)
                self.assertEqual(harness.command_count, 1)
                self.assertEqual(harness.calls.count('exit_external'), 1)

    def test_external_example_cancels_when_reject_count_increases(self):
        clock = FakeClock()
        harness = RecordingController(clock, reject_after_commands=1)
        self.addCleanup(harness.close)

        with self.assertRaisesRegex(RuntimeError, "reject_count changed"):
            external_control.run(
                harness,
                timeout=1.0,
                sleep=clock.sleep,
                monotonic=clock.monotonic,
                emit=lambda _: None,
            )

        self.assertEqual(harness.calls[-1], "exit_external")

    def test_external_example_cancels_on_stale_running_lowstate(self):
        clock = FakeClock()
        harness = RecordingController(clock, stale_after_commands=1)
        self.addCleanup(harness.close)

        with self.assertRaisesRegex(RuntimeError, "body state became stale"):
            external_control.run(
                harness,
                timeout=1.0,
                sleep=clock.sleep,
                monotonic=clock.monotonic,
                emit=lambda _: None,
            )

        self.assertEqual(harness.calls[-1], "exit_external")

    def test_external_example_requires_endpoint_settle(self):
        clock = FakeClock()
        harness = RecordingController(clock, follow_commands=False)
        self.addCleanup(harness.close)

        with self.assertRaisesRegex(RuntimeError, "zero endpoint did not settle"):
            external_control.run(
                harness,
                timeout=1.0,
                sleep=clock.sleep,
                monotonic=clock.monotonic,
                emit=lambda _: None,
            )

        self.assertEqual(harness.calls[-1], "exit_external")

    def test_external_example_rejects_drift_after_initial_endpoint_settle(self):
        clock = FakeClock()
        harness = RecordingController(
            clock, drift_command_range=(130, 151)
        )
        self.addCleanup(harness.close)

        with self.assertRaisesRegex(RuntimeError, "zero endpoint did not settle"):
            external_control.run(
                harness,
                timeout=1.0,
                sleep=clock.sleep,
                monotonic=clock.monotonic,
                emit=lambda _: None,
            )

        self.assertEqual(harness.calls[-1], "exit_external")

    def test_preflight_waits_for_a_new_continuous_stationary_window(self):
        for spike_start, spike_end, earliest_finish in (
            (0.0, 0.04, 0.24),
            (0.18, 0.24, 0.44),
        ):
            with self.subTest(spike_start=spike_start):
                clock = FakeClock()
                harness = RecordingController(clock)
                self.addCleanup(harness.close)

                def sleep_with_feedback(duration):
                    clock.sleep(duration)
                    harness.measured_dq[26] = (
                        -0.07326 if spike_start <= clock.now < spike_end else 0.0
                    )

                sleep_with_feedback(0)
                harness.get_robot_info(.1)
                state = external_control._wait_for_stationary_body_state(
                    harness, body_info=example_robot_info_reply(compact=False).info.body, timeout=5.0, sleep=sleep_with_feedback,
                    monotonic=clock.monotonic,
                )
                self.assertEqual(state.virtual_joints[26].dq, 0.0)
                self.assertGreaterEqual(clock.now + 1e-12, earliest_finish)
                self.assertLess(clock.now, earliest_finish + 0.06)
                self.assertNotIn("enter_external", harness.calls)

    def test_preflight_continuous_motion_times_out_without_entering(self):
        clock = FakeClock()
        harness = RecordingController(clock)
        self.addCleanup(harness.close)
        harness.measured_dq[26] = 0.051
        with self.assertRaisesRegex(RuntimeError, "timed out"):
            external_control.run(
                harness, timeout=5.0, sleep=clock.sleep,
                monotonic=clock.monotonic, emit=lambda _: None,
            )
        self.assertAlmostEqual(clock.now, 5.0)
        self.assertNotIn("enter_external", harness.calls)
        self.assertEqual(harness.transport.published, [])

    def test_external_example_rejects_moving_or_invalid_preflight(self):
        for invalid_setup, error in (
            (lambda h: setattr(h, "measured_dq", [0.051] * 31), "timed out"),
            (lambda h: setattr(h, "attitude_valid", False), "attitude"),
            (lambda h: setattr(h, "measured_q", [0.0] * 30), "requires 31"),
            (lambda h: setattr(h, "measured_q", [float("nan")] * 31), "finite"),
            (lambda h: setattr(h, "measured_dq", [float("nan")] * 31), "finite"),
        ):
            with self.subTest(error=error):
                clock = FakeClock()
                harness = RecordingController(clock)
                self.addCleanup(harness.close)
                invalid_setup(harness)
                if len(harness.measured_q) != 31:
                    # Exercise the preflight's own malformed-array defense;
                    # the actual controller correctly drops bad wire shapes.
                    harness.wait_state = mock.Mock(return_value=SimpleNamespace(
                        hip_attitude_valid=True, virtual_q=tuple(harness.measured_q),
                        virtual_dq=tuple(harness.measured_dq), motor_error_code=(0,) * 31))

                with self.assertRaisesRegex(RuntimeError, error):
                    external_control.run(
                        harness,
                        timeout=1.0,
                        sleep=clock.sleep,
                        monotonic=clock.monotonic,
                        emit=lambda _: None,
                    )

                self.assertNotIn("enter_external", harness.calls)
                if error != "timed out":
                    self.assertEqual(clock.now, 0.0)

    def test_preflight_does_not_wait_out_stale_moving_feedback(self):
        clock = FakeClock()
        harness = RecordingController(clock, advance_lowstate=False)
        self.addCleanup(harness.close)
        harness.measured_dq[26] = -0.07326
        with self.assertRaisesRegex(RuntimeError, "stale"):
            external_control.run(
                harness, timeout=5.0, sleep=clock.sleep,
                monotonic=clock.monotonic, emit=lambda _: None,
            )
        self.assertLess(clock.now, 0.3)
        self.assertNotIn("enter_external", harness.calls)


if __name__ == "__main__":
    unittest.main()
