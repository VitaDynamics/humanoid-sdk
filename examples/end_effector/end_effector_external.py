#!/usr/bin/env python3
"""One shared EXTERNAL owner for Body and generic end effectors; read-only by default."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, replace
import importlib.util
import math
import signal
import struct
from pathlib import Path
import time

from locomotion_aorta import PullController, PullStateSource, ServiceStatus
from locomotion_aorta.body_types import _BODY_FIELD_KD, _BODY_FIELD_KP, _BODY_FIELD_Q
from locomotion_aorta.end_effector import EndEffectorClient
from locomotion_aorta import _end_effector_codec as codec
from locomotion_aorta.trace.cli import add_trace_arguments, resolve_trace_output
from locomotion_aorta.end_effector_types import (
    ControlMode, DeviceModel, EndEffectorSide, EndEffectorTarget, Field, InhibitReason,
    PositionDomain, SampleStatus, SampleStream,
    _STATE_INHIBIT_REASON_VALID, _STATE_OUTPUT_ALLOWED_VALID, _STATE_READY_VALID,
    _STATE_TOUCH_ENABLED_VALID, _TOUCH_REGION_PAYLOAD_VALID, _TOUCH_REGION_STALE,
)

BODY_HOLD_POSITION_TOLERANCE_RAD = 0.1
BODY_MEASURED_LIMIT_TOLERANCE_RAD = math.radians(3.0)
EE_POSITION_FRESHNESS_WINDOW_S = 1.0

def _load_sibling_module(name, relative_path):
    spec = importlib.util.spec_from_file_location(
        name, Path(__file__).resolve().parents[1] / relative_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# The existing SDK body example remains the authority for its unchanged guards.
body = _load_sibling_module('ee_body_hold_baseline', 'external_control/external_control.py')
_external_status_problem = body._external_status_problem
_body_sample_progress = body._body_sample_progress


def _bind_runtime(connection, timeout):
    reply = connection.get_robot_info(timeout)
    if (reply.status not in (ServiceStatus.SUCCESS, ServiceStatus.PARTIAL_SUCCESS)
            or reply.info is None or reply.info.body is None
            or type(reply.runtime_id) is not int
            or not 0 < reply.runtime_id < 2**64):
        raise RuntimeError('get_robot_info did not confirm a robot startup identity')
    return reply


def _next_deadline(deadline, period, now):
    """Advance the scheduled tick; after an overrun wait a full period."""
    if now < deadline:
        raise RuntimeError('source monotonic clock moved backwards')
    planned = deadline + period
    return planned if planned > now else now + period


@contextmanager
def stop_signals():
    """Same signal policy as the hand demo: interrupt once and allow CANCEL."""
    stopped = False
    previous = {}

    def stop(signum, _frame):
        nonlocal stopped
        if not stopped:
            stopped = True
            raise KeyboardInterrupt(f'received {signal.Signals(signum).name}')

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous[signum] = signal.signal(signum, stop)
        yield
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


def _observe_zero_dwell(frame, target, *, body, body_info, monotonic, emit):
    """Record the existing example dwell without a feedback-arrival gate."""
    target_slots = body._body_target_slots(body_info)
    began = monotonic()
    peak_error = 0.0
    peak_speed = 0.0
    samples = math.ceil(body.DWELL_S / body.PERIOD_S)
    if samples <= 0:
        raise ValueError('zero dwell requires at least one feedback sample')
    for sample in range(samples):
        state = frame(target)  # Retains the lifecycle's safety/protocol checks.
        error = max(abs(state.virtual_q[i] - target[i]) for i in target_slots)
        speed = max(abs(state.virtual_dq[i]) for i in target_slots)
        peak_error = max(peak_error, error)
        peak_speed = max(peak_speed, speed)
        emit(f'ZERO_DWELL observation_only=true sample={sample + 1} '
             f'elapsed_s={monotonic() - began:.6f} '
             f'max_abs_q_error_rad={error:.6f} max_abs_dq_rad_s={speed:.6f}')
    emit(f'ZERO_DWELL complete observation_only=true samples={samples} '
         f'requested_dwell_s={body.DWELL_S} elapsed_s={monotonic() - began:.6f} '
         f'peak_abs_q_error_rad={peak_error:.6f} peak_abs_dq_rad_s={peak_speed:.6f}')


@stop_signals()
def run_external(controller, command_loop, options, *, body,
                 sleep=time.sleep, monotonic=time.monotonic, emit=print):
    timeout, body_gains = options.timeout, options.body_gains
    body_pose, body_enabled = options.body_pose, options.body_enabled
    if isinstance(timeout, bool) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout must be finite and positive')
    if body_gains not in ('hold', 'zero'):
        raise ValueError('body_gains must be hold or zero')
    if body_pose not in ('measured', 'zero'):
        raise ValueError('body_pose must be measured or zero')
    if body_pose == 'zero' and body_gains != 'hold':
        raise ValueError('zero pose requires frozen FIXED_STAND gains; do not select zero gains')
    if not body_enabled and body_pose != 'measured':
        raise ValueError('EE-only cannot select a Body zero trajectory')
    info = plan = initial = hold = None
    pose = ()
    if body_enabled:
        info = body.require_body_info(controller, timeout)
        hold_slots = body._body_target_slots(info, require_zero=body_pose == 'zero')
        hold_names = tuple(info.virtual_joint_names[i] for i in hold_slots)
        plan = None
        if body_pose == 'zero':
            module = _load_sibling_module('ee_fixed_stand_pose', 'fixed_stand_pose/fixed_stand_pose.py')
            plan = module.FixedStandPose(info)  # Reject all bad/missing zero limits before PREPARE.
        initial = body._wait_for_stationary_body_state(
            controller, body_info=info, timeout=timeout, sleep=sleep, monotonic=monotonic,
            target_slots=hold_slots, position_limit_tolerance_rad=BODY_MEASURED_LIMIT_TOLERANCE_RAD)
        if plan is None:
            pose = tuple(min(max(float(q), info.virtual_joints[i].limits.q_min), info.virtual_joints[i].limits.q_max)
                         if i in hold_slots else 0.0 for i, q in enumerate(initial.virtual_q))
            for i in hold_slots:
                if pose[i] != float(initial.virtual_q[i]):
                    emit(f'body hold target clamped: {info.virtual_joint_names[i]} '
                         f'measured={float(initial.virtual_q[i]):.6f} target={pose[i]:.6f} rad')
        else:
            pose = plan.measured(initial, position_limit_tolerance_rad=BODY_MEASURED_LIMIT_TOLERANCE_RAD)
        hold = body._position_command(pose)
        if body_gains == 'zero':
            hold = replace(hold, joints=tuple(replace(j, kp=0.0, kd=0.0, dq=0.0, tau=0.0)
                                              for j in hold.joints))
    else:
        # Even EE-only control must bind the startup runtime before PREPARE.
        _bind_runtime(controller, timeout)
        hold_slots = ()
    attempted = False
    active = False
    traces = []
    hold_samples = 0
    hold_peak_abs_error = [0.0] * len(pose)
    try:
        if plan is not None:
            from locomotion_aorta import CONTROL_ACK_TOPIC, CONTROL_STATUS_TOPIC
            for topic in (CONTROL_ACK_TOPIC, CONTROL_STATUS_TOPIC):
                traces.append(controller.transport.subscribe(
                    topic, lambda message, topic=topic: emit(f'{topic}: {message!r}')))
        attempted = True
        entered = controller.enter_external(timeout)
        active = True
        if plan is not None:
            # Use the latest real sample after the owned RUNNING transition,
            # never the model pose or a pre-entry commanded pose.
            initial = controller.wait_state(timeout)
            body._validate_body_state(initial, body_info=info, require_stationary=False, target_slots=hold_slots,
                                      position_limit_tolerance_rad=BODY_MEASURED_LIMIT_TOLERANCE_RAD)
            pose = plan.measured(initial, position_limit_tolerance_rad=BODY_MEASURED_LIMIT_TOLERANCE_RAD)
            for i in hold_slots:
                if pose[i] != float(initial.virtual_q[i]):
                    emit(f'body zero start clamped: {info.virtual_joint_names[i]} '
                         f'measured={float(initial.virtual_q[i]):.6f} target={pose[i]:.6f} rad')
        last_id = initial.state_id if initial is not None else None
        last_change = monotonic()
        next_publish = monotonic()
        check_hold = plan is None
        stage = 'hold'

        def frame(target=None, *, wait=True):
            nonlocal last_id, last_change, next_publish, hold_samples
            if not active:
                raise RuntimeError('EXTERNAL frame callback is no longer active')
            delay = next_publish - monotonic()
            if wait and delay > 0:
                sleep(delay)
            status = controller.status
            problem = _external_status_problem(
                status, (body.ExternalPhase.RUNNING,) if body_enabled else
                        (body.ExternalPhase.RUNNING, body.ExternalPhase.TIMEOUT_HOLD),
                entered)
            if problem is not None:
                raise RuntimeError(f'body EXTERNAL ownership/phase/reject_count changed: {status!r}')
            if not body_enabled:
                if monotonic() >= next_publish:
                    next_publish = _next_deadline(next_publish, body.PERIOD_S, monotonic())
                return None
            state = controller.wait_state(timeout)
            body._validate_body_state(
                state, body_info=info, require_stationary=False, target_slots=hold_slots,
                position_limit_tolerance_rad=BODY_MEASURED_LIMIT_TOLERANCE_RAD)
            now = monotonic()
            last_id, last_change, stale = _body_sample_progress(
                state.state_id, last_id, last_change, now, body.LOWSTATE_WINDOW_S)
            if stale:
                raise RuntimeError('body lowstate became stale')
            if check_hold:
                errors = tuple(float(state.virtual_q[i]) - pose[i] for i in hold_slots)
                for i, error in zip(hold_slots, errors):
                    hold_peak_abs_error[i] = max(hold_peak_abs_error[i], abs(error))
                if any(abs(e) > BODY_HOLD_POSITION_TOLERANCE_RAD for e in errors):
                    details = [
                        f'{info.virtual_joint_names[i]}[{i}] target={pose[i]:.6f} '
                        f'actual={state.virtual_q[i]:.6f} error={error:.6f} '
                        f'dq={state.virtual_dq[i]:.6f}'
                        for i, error in zip(hold_slots, errors)
                    ]
                    raise RuntimeError(
                        f'body departed from its held pose; state_id={state.state_id}; '
                        'radians and radians/s: ' + '; '.join(details))
                hold_samples += 1
                emit(f'BODY_HOLD observation_only=true sample={hold_samples} '
                     f'slots={hold_slots!r} q_error_rad={errors!r} '
                     f'max_abs_q_error_rad={max(map(abs, errors), default=0.0):.6f}')
            if not wait and now < next_publish:
                return state
            if plan is None:
                command = replace(hold, input_state_id=state.state_id,
                                  input_state_ts_us=state.ts_state_real_us)
            else:
                plan.measured(state, position_limit_tolerance_rad=BODY_MEASURED_LIMIT_TOLERANCE_RAD)
                q = pose if target is None else target(now) if callable(target) else target
                command = plan.command(q, state)
            published = controller.publish(command, target_names=hold_names,
                required_fields=_BODY_FIELD_Q | _BODY_FIELD_KP | _BODY_FIELD_KD)
            if plan is not None:
                emit(f'BODY stage={stage} session_id={published.session_id} sequence={published.sequence} input_state={state.state_id} '
                     f'q_cmd={tuple(j.q for j in command.joints)!r} '
                     f'control={status!r} applied={state.applied_session_id}/{state.applied_sequence}@{state.ts_first_output_us}')
            next_publish = _next_deadline(next_publish, body.PERIOD_S, monotonic())
            return state

        # Read the existing Body deadline; the EE loop must not restart it on
        # each endpoint wakeup. Existing single-callback callers stay unchanged.
        frame.next_deadline = lambda: next_publish
        if plan is not None:
            start = pose
            duration = plan.duration(start)
            emit(f'FIXED_STAND source={plan.profile["robot_source_head"]} '
                 f'zero range preflight passed; linear duration={duration}s; '
                 f'PC publish period={body.PERIOD_S}s, real-time interpolation; no hard realtime guarantee')
            stage = 'ramp'
            frame(start)
            began = monotonic()
            while monotonic() - began < duration:
                frame(lambda now: plan.position(start, now - began, duration))
            pose = (0.0,) * len(start)
            frame(pose)
            stage = 'settle-zero'
            _observe_zero_dwell(frame, pose, body=body, body_info=info, monotonic=monotonic, emit=emit)
            check_hold = True
            stage = 'hold-zero'
            emit('zero endpoint settled check disabled (observation only); '
                 'holding EXTERNAL in the same session before end-effector commands')
        command_loop(frame)
    finally:
        active = False
        try:
            if hold_samples:
                emit(f'BODY_HOLD summary observation_only=true samples={hold_samples} '
                     f'slots={hold_slots!r} '
                     f'peak_abs_q_error_rad={tuple(hold_peak_abs_error[i] for i in hold_slots)!r} '
                     f'max_abs_q_error_rad={max(hold_peak_abs_error[i] for i in hold_slots):.6f}')
        finally:
            try:
                if attempted:
                    for signum in (signal.SIGINT, signal.SIGTERM):
                        signal.signal(signum, signal.SIG_IGN)
                    try:
                        status = controller.exit_external(timeout)
                        if status.current_action != 'PASSIVE':
                            raise RuntimeError(f'CANCEL returned {status.current_action}, expected PASSIVE')
                    except BaseException as error:
                        emit(f'CANCEL UNCONFIRMED: {error}; use the on-site emergency procedure')
                        raise
                    emit('CANCEL confirmed PASSIVE; no further end-effector targets; body may fall without support')
            finally:
                for trace in traces:
                    trace.close()


def _validate_position(info, state):
    if info.device_model not in (DeviceModel.AGX, DeviceModel.LINKER_L6,
                                 DeviceModel.BRAINCO_REVO2, DeviceModel.AGILINK_OP3):
        raise ValueError('this demo requires actual AGX/Linker/BrainCo/OP3 capability')
    if state is None:
        raise ValueError('end-effector feedback is absent')
    codec.validate_state(info, state)
    if state.sample_status != SampleStatus.OK or any(
            not mask & Field.POS or not math.isfinite(pos) or not lo <= pos <= hi
            for mask, pos, lo, hi in zip(state.valid_fields, state.pos, info.pos_min, info.pos_max)):
        raise ValueError('end-effector measured position is unavailable or outside proven limits')
    if not all(mask & Field.POS for mask in info.valid_limits):
        raise ValueError('position limits are unavailable')


def _output_permission_error(state):
    failed = []
    for name, bit, expected in (
            ('ready', _STATE_READY_VALID, True),
            ('output_allowed', _STATE_OUTPUT_ALLOWED_VALID, True),
            ('inhibit_reason', _STATE_INHIBIT_REASON_VALID, InhibitReason.NONE)):
        if not state.status_valid_mask & bit:
            failed.append(name + '_unavailable')
        elif getattr(state, name) != expected:
            failed.append(f'{name}={getattr(state, name)!r}')
    side = {EndEffectorSide.LEFT: 'left', EndEffectorSide.RIGHT: 'right'}[state.side]
    return (
        'end-effector output was inhibited or permission is unavailable: '
        f'side={side} failed_checks={",".join(failed)} '
        f'trigger_state={state!r}')


def validate_status(info, state, *, require_output=False):
    if state is None:
        raise ValueError('end-effector feedback is absent')
    codec.validate_state(info, state)
    if state.status_valid_mask & _STATE_INHIBIT_REASON_VALID and state.inhibit_reason in (
            InhibitReason.EMERGENCY, InhibitReason.DOMAIN_FAULT, InhibitReason.NOT_READY):
        raise RuntimeError(f'end-effector inhibited: {state.inhibit_reason}')
    if any(mask & Field.ERROR_CODE and code for mask, code in zip(state.valid_fields, state.error_code)):
        raise RuntimeError('end-effector reports a valid nonzero error code')
    if require_output and not output_ready(state):
        raise RuntimeError(_output_permission_error(state))


def _motion_feedback(client, info, moving, monotonic):
    latest, position, fault, received_at = client.motion_feedback()
    if latest is not None:
        validate_status(info, latest, require_output=moving)
    if fault is not None:
        codec.validate_state(info, fault)
        if any(mask & Field.ERROR_CODE and code for mask, code in zip(fault.valid_fields, fault.error_code)):
            raise RuntimeError('end-effector reports a valid nonzero error code')
    if position is not None:
        # Status/admission belong to latest; these checks use only this original
        # position sample's measurement and source validity.
        _validate_position(info, position)
        age = None if received_at is None else monotonic() - received_at
        if age is None or not 0 <= age < EE_POSITION_FRESHNESS_WINDOW_S:
            age_ms = 'unknown' if age is None else f'{age * 1000:.3f}'
            raise RuntimeError(
                f'end-effector position became stale: side={client.side} '
                f'sample={position.state_id} age_ms={age_ms} '
                f'limit_ms={EE_POSITION_FRESHNESS_WINDOW_S * 1000:.0f} '
                f'published_us={position.ts_state_pub_us} '
                f'ingested_us={position.ts_ingested_us}')
    return latest, position


def wait_position(client, info, timeout, *, sleep, monotonic):
    deadline = monotonic() + timeout
    codec.validate_info(info)
    while True:
        _, position = _motion_feedback(client, info, False, monotonic)
        if position is not None:
            return position
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError('end-effector measured position was not observed')
        sleep(min(.01, remaining))


def _current_info(client, timeout):
    # The property rechecks close/retirement; only wait for the first Info.
    info = client.info
    return client.wait_info(timeout) if info is None else info


def output_ready(state):
    required = _STATE_READY_VALID | _STATE_OUTPUT_ALLOWED_VALID | _STATE_INHIBIT_REASON_VALID
    return (state.status_valid_mask & required == required and state.ready and
            state.output_allowed and state.inhibit_reason == InhibitReason.NONE)


def _current_only_target(info, current):
    n = len(info.axis_names)
    if current is None or len(current) != n:
        raise ValueError('current-only target requires a per-axis current sequence of length N')
    modes, fields, values = [], [], []
    for item in current:
        if item is None:
            modes.append(ControlMode.POSITION)
            fields.append(0)
            values.append(0.0)
        else:
            modes.append(ControlMode.CURRENT)
            fields.append(Field.CURRENT)
            values.append(item)
    return codec.prepare_target(
        info, EndEffectorTarget(tuple(modes), tuple(fields), current=tuple(values)), strict_limits=True)


def _select_position_mode(support, *, needs_force):
    if needs_force:
        if support & (1 << ControlMode.POSITION_TORQUE):
            return ControlMode.POSITION_TORQUE
        return ControlMode.POSITION
    if support & (1 << ControlMode.POSITION):
        return ControlMode.POSITION
    return ControlMode.POSITION_TORQUE


def position_target(info, positions, *, unit=None, vel_limit=None, torque=None, current=None):
    """Use declared SI domains and capability columns; never clip or guess force."""
    codec.validate_info(info)
    if positions is None:
        if torque is not None or vel_limit is not None:
            raise ValueError('ControlMode.CURRENT target forbids torque and vel_limit')
        return _current_only_target(info, current)
    expected = PositionDomain.TOTAL_OPENING if unit == 'm' else PositionDomain.JOINT_ANGLE if unit == 'rad' else None
    if expected is None or any(domain != expected for domain in info.position_domain):
        raise ValueError('explicit position unit differs from actual capability domain')
    n = len(info.axis_names)
    if (vel_limit is None and info.device_model != DeviceModel.AGILINK_OP3 and
            any(mask & Field.VEL_LIMIT for mask in info.supported_command_fields)):
        # Keep the old angular demo's documented20deg/s default as float32.
        speed = 0.0 if unit == 'm' else _float32(math.radians(20.0))
        vel_limit = (speed,) * n
    needs_force = torque is not None or current is not None
    modes = tuple(_select_position_mode(support, needs_force=needs_force)
                  for support in info.supported_modes)
    fields = (Field.POS | (Field.VEL_LIMIT if vel_limit is not None else 0) |
              (Field.TAU if torque is not None else 0) |
              (Field.CURRENT if current is not None else 0),) * n
    return codec.prepare_target(info, EndEffectorTarget(modes, fields, pos=tuple(positions),
        vel_limit=None if vel_limit is None else tuple(vel_limit),
        tau=None if torque is None else tuple(torque),
        current=None if current is None else tuple(current)),
        strict_limits=True)


def print_feedback(client, emit=print):
    state = client.state
    if state is None:
        emit(f'{client.side}: no EndEffectorState')
        return
    display = getattr(emit, 'observe_state', None)
    if display is not None:
        display(client.side, client.info, state)
    emit(f'{client.side}: ref={state.runtime_id} sample={state.state_id} '
         f'pos={state.pos} vel={state.vel} tau={state.tau} current_A={state.current} '
         f'valid={state.valid_fields} status_valid={state.status_valid_mask} '
         f'output={state.output_allowed} inhibit={state.inhibit_reason} '
         f'error_code={state.error_code} sample_status={state.sample_status}')


def observe(clients, *, timeout, emit=print):
    for client in clients:
        info = client.wait_info(timeout)
        state = client.wait_state(timeout)
        if state.runtime_id != info.runtime_id:
            raise ValueError('State belongs to another descriptor')
        emit(f'{client.side}: Info={info}; read-only, no lease/cmd/set_touch')
        print_feedback(client, emit)
        if client.touch is not None:
            emit(f'{client.side}: Touch={client.touch}')


def set_touch_and_observe(client, enabled, timeout, *, monotonic=time.monotonic, sleep=time.sleep):
    """Confirm via new State/Touch within the remaining observation budget.

    The existing synchronous set_touch API separately bounds matching and RPC;
    it may exceed this observation deadline. No strict total-call deadline or
    hard thread cancellation is promised here.
    """
    before_state, before_touch = client.state, client.touch
    if before_state is None:
        raise ValueError('touch change requires an actual State snapshot')
    deadline = monotonic() + timeout
    if not before_state.ts_state_pub_us:
        raise ValueError('touch confirmation requires a valid State publication time')
    client.set_touch(enabled, timeout=timeout)
    while True:
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError('touch switch not confirmed by a new State')
        state = client.state
        if state is None:
            raise ValueError('State disappeared while confirming touch switch')
        if state.runtime_id != before_state.runtime_id:
            raise ValueError('descriptor changed while confirming touch switch')
        if (state.ts_state_pub_us > before_state.ts_state_pub_us
                and state.status_valid_mask & _STATE_TOUCH_ENABLED_VALID and state.touch_enabled == enabled):
            break
        sleep(min(.01, remaining))
    if not enabled:
        return state, None  # Disabling cannot require a sample that must stop arriving.
    previous = None if before_touch is None else before_touch.sample_ref
    while True:
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError('touch enabled but no new valid Touch was observed')
        touch = client.wait_touch(remaining, after_sample=previous)
        if touch.runtime_id != state.runtime_id:
            raise ValueError('Touch belongs to another descriptor')
        previous = touch.sample_ref
        if touch.touch_state_id and touch.region_stamps and all(
                region.validity & _TOUCH_REGION_PAYLOAD_VALID and not region.validity & _TOUCH_REGION_STALE
                for region in touch.region_stamps):
            return state, touch


class _EndpointGuard:
    def __init__(self, client, info, timeout, monotonic):
        self.client, self.info = client, info
        self.timeout, self.monotonic = timeout, monotonic
        self.latest = client.motion_feedback()[0]
        codec.validate_info(info)

    def feedback(self, moving):
        state, position = _motion_feedback(self.client, self.info, moving, self.monotonic)
        if state is None or position is None:
            raise ValueError('end-effector measured position is unavailable')
        self.latest = state
        return position

    def publish(self, target, state):
        return self.client.publish(target, input_observations=(state.sample_ref,))


def _transition_duration(start, target, rate, minimum=0.0):
    delta = abs(target-start)
    if delta == 0:
        return minimum
    if rate <= 0:
        raise ValueError('explicit positive speed is required for a finite transition duration')
    return max(minimum, delta/rate)


def _transition_seconds(start, end, limits, minimum=0.0):
    return max([minimum, *(_transition_duration(a, b, rate)
        for side in end for a, b, rate in zip(start[side], end[side], limits[side][2]))])


def _single_axis_high(low, high, side, index):
    end = dict(low)
    values = list(end[side])
    values[index] = high[side][index]
    end[side] = tuple(values)
    return end


def _float32(value):
    return struct.unpack('<f', struct.pack('<f', value))[0]


def _agx_source_step(previous, desired, rate, elapsed, native_hz):
    """Limit one source step; this does not establish native admission."""
    if elapsed < 0:
        raise RuntimeError('source monotonic clock moved backwards')
    previous, desired, rate = _float32(previous), _float32(desired), _float32(rate)
    budget = rate * min(elapsed, 1.0 / native_hz)
    bounded = max(previous - budget, min(previous + budget, desired))
    value = _float32(bounded)
    # The AGX opening is nonnegative. If float32 rounding crosses the budget,
    # choose the adjacent representable float towards the previous value.
    if abs(_float32(value - previous)) > budget:
        bits = struct.unpack('<I', struct.pack('<f', value))[0]
        bits += -1 if value > previous else 1
        value = struct.unpack('<f', struct.pack('<I', bits))[0]
    if abs(_float32(value - previous)) > budget:
        raise RuntimeError('AGX float32 source step exceeds native budget')
    return value


@dataclass(frozen=True)
class _MotionOptions:
    timeout: float = 5.0
    duration: float = 1.0
    rates: object = None
    native_hz: object = None
    native_config: object = None
    body_enabled: bool = True
    body_gains: str = 'hold'
    body_pose: str = 'measured'
    return_to_start: bool = False
    touch: str = 'keep'
    feedback_interval: float = 1.0
    pattern: str = 'target'
    period: float = 10.0
    sine_min: float = .01
    sine_max: float = .08
    low_frac: float = .25
    high_frac: float = .75
    loop: bool = False

    def __post_init__(self):
        _validate_motion_parameters(pattern=self.pattern, loop=self.loop, period=self.period,
            sine_min=self.sine_min, sine_max=self.sine_max,
            low_frac=self.low_frac, high_frac=self.high_frac, touch=self.touch,
            timeout=self.timeout, duration=self.duration,
            feedback_interval=self.feedback_interval)


def _iter_phases(options, guards, infos, prepared, returns, limits, positions):
    """Generate each next trajectory phase only after the previous one ends."""
    def transition(end, minimum=0.0):
        start = dict(positions)
        seconds = _transition_seconds(start, end, limits, minimum)

        def targets_at(elapsed):
            alpha = 1.0 if seconds == 0 else min(1.0, elapsed/seconds)
            return {side: codec.prepare_target(infos[side], replace(prepared[side],
                pos=tuple(a*(1-alpha)+b*alpha for a,b in zip(start[side], end[side]))),
                strict_limits=True) for side in end}

        positions.update(end)
        return targets_at, seconds

    if options.pattern == 'target':
        for selected in ((prepared, returns) if options.return_to_start else (prepared,)):
            # Zero/default speed is explicit intent; duration is not arrival.
            yield 'target', lambda _elapsed, values=selected: values, options.duration
        return
    if options.pattern == 'sine':
        middle = {side: ((options.sine_min+options.sine_max)/2,) for side in guards}
        target_at, seconds = transition(middle)
        yield 'entry', target_at, seconds

        def sinusoid(elapsed):
            weight = (1+math.sin(2*math.pi*elapsed/options.period))/2
            pos = (options.sine_min*(1-weight)+options.sine_max*weight,)
            return {side: codec.prepare_target(infos[side], replace(prepared[side],pos=pos), strict_limits=True) for side in guards}

        yield 'sine', sinusoid, options.duration
        positions.update({side: sinusoid(options.duration)[side].pos for side in guards})
        target_at, seconds = transition({side: value.pos for side,value in returns.items()})
        yield 'return', target_at, seconds
        return
    low = {side: limits[side][0] for side in guards}
    high = {side: limits[side][1] for side in guards}
    target_at, seconds = transition(low)
    yield 'low', target_at, seconds+body.DWELL_S
    while True:
        if options.pattern == 'simultaneous':
            for label,end in (('high',high),('low',low)):
                target_at, seconds = transition(end)
                yield label, target_at, seconds+body.DWELL_S
        else:
            for side in guards:
                for index in range(len(infos[side].axis_names)):
                    end = _single_axis_high(low, high, side, index)
                    target_at, seconds = transition(end)
                    yield side+'/'+infos[side].axis_names[index], target_at, seconds+body.DWELL_S
                    target_at, seconds = transition(low)
                    yield 'low', target_at, seconds+body.DWELL_S
        if not options.loop:
            return


def _validate_motion_parameters(*, pattern, loop, period, sine_min, sine_max,
                                low_frac, high_frac, touch, timeout, duration,
                                feedback_interval):
    if pattern not in ('target', 'sine', 'simultaneous', 'sequential'):
        raise ValueError('unknown motion pattern')
    if loop and pattern not in ('simultaneous', 'sequential'):
        raise ValueError('loop applies only to fraction patterns')
    if (not math.isfinite(period) or period <= 0 or not math.isfinite(sine_min)
            or not math.isfinite(sine_max) or sine_min >= sine_max
            or not math.isfinite(low_frac) or not math.isfinite(high_frac)
            or not 0 <= low_frac < high_frac <= 1):
        raise ValueError('invalid period, sine bounds or fractions')
    if touch not in ('keep', 'on', 'off'):
        raise ValueError('touch must be keep/on/off')
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
           for v in (timeout, duration, feedback_interval)):
        raise ValueError('timeout/duration/feedback interval/rates must be finite and positive')


def _validate_rates(rates):
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in rates):
        raise ValueError('timeout/duration/feedback interval/rates must be finite and positive')


def _prepare_motion(controller, clients, targets, options, *, sleep, monotonic, emit):
    """Validate every selected endpoint before requesting ownership."""
    timeout = options.timeout
    rates, native_hz, native_config = options.rates, options.native_hz, options.native_config
    body_enabled, touch, feedback_interval = options.body_enabled, options.touch, options.feedback_interval
    pattern, period = options.pattern, options.period
    sine_min, sine_max = options.sine_min, options.sine_max
    low_frac, high_frac = options.low_frac, options.high_frac
    rates = {c.side: 50.0 for c in clients} if rates is None else rates
    if set(rates) != {c.side for c in clients}:
        raise ValueError('one finite positive command rate per endpoint required')
    _validate_rates(rates.values())
    if pattern == 'sine' and tuple(c.side for c in clients) != ('left', 'right'):
        raise ValueError('sine requires left and right opening endpoints')
    if pattern != 'target' and not clients:
        raise ValueError('pattern requires end effectors')
    if not clients and not body_enabled:
        raise ValueError('none requires Body; EE-only requires a selected endpoint')
    if len({c.side for c in clients}) != len(clients) or set(targets) != {c.side for c in clients}:
        raise ValueError('exactly one target and client per selected endpoint required')
    if any(c.connection is not controller for c in clients):
        raise ValueError('all end effectors must borrow this one controller')
    infos, prepared, returns, limits = {}, {}, {}, {}
    native_hz = {} if native_hz is None else native_hz
    for client in clients:
        info = _current_info(client, timeout)
        codec.validate_info(info)
        if info.device_model not in (DeviceModel.AGX, DeviceModel.LINKER_L6,
                                     DeviceModel.BRAINCO_REVO2, DeviceModel.AGILINK_OP3):
            raise ValueError('this demo requires actual AGX/Linker/BrainCo/OP3 capability')
        if info.device_model == DeviceModel.AGX:
            frequency = native_hz.get(client.side)
            if (type(frequency) is not int or not 0 < frequency < 1 << 32
                    or not isinstance(native_config, str) or not native_config.strip()):
                raise ValueError('AGX motion requires its explicit native frequency and deployed config reference')
            if not all(mask & Field.VEL_LIMIT for mask in info.valid_limits):
                raise ValueError('AGX source trajectory requires a proven velocity limit')
            emit(f'{client.side}: native_hz={frequency} config={native_config}; operator supplied, not auto-verified')
        state = wait_position(client, info, timeout, sleep=sleep, monotonic=monotonic)
        if client.observation_sources != ((SampleStream.EE_STATE, info.side),):
            raise ValueError('demo requires its actual endpoint State as fixed K=1 input')
        if touch == 'on' and not info.touch_available:
            raise ValueError('selected endpoint has no touch capability')
        infos[client.side] = info
        prepared[client.side] = codec.prepare_target(info, targets[client.side], strict_limits=True)
        if info.device_model == DeviceModel.AGILINK_OP3 and any(
                mask & Field.VEL_LIMIT and _float32(value) <= 0
                for mask, value in zip(prepared[client.side].command_fields,
                                       prepared[client.side].vel_limit)):
            raise ValueError('OP3 selected velocity limit must stay positive after float32 encoding')
        returns[client.side] = codec.prepare_target(info, replace(targets[client.side], pos=state.pos), strict_limits=True)
        if pattern == 'sine' and (info.device_model not in (DeviceModel.AGX, DeviceModel.AGILINK_OP3)
                                 or len(info.axis_names) != 1
                                 or info.position_domain != (PositionDomain.TOTAL_OPENING,)
                                 or not all(mask & Field.VEL_LIMIT for mask in info.valid_limits)):
            raise ValueError('sine requires a one-axis opening endpoint with a proven speed limit')
        if pattern in ('simultaneous', 'sequential') and (
                not ((info.device_model in (DeviceModel.BRAINCO_REVO2, DeviceModel.LINKER_L6)
                      and len(info.axis_names) == 6
                      and all(d == PositionDomain.JOINT_ANGLE for d in info.position_domain))
                     or (info.device_model == DeviceModel.AGILINK_OP3
                         and len(info.axis_names) == 1
                         and info.position_domain == (PositionDomain.TOTAL_OPENING,)
                         and all(mask & Field.VEL_LIMIT for mask in info.valid_limits)))):
            raise ValueError('fraction patterns require a six-axis hand or one-axis OP3 with a proven speed limit')
        lows = (sine_min,) if pattern == 'sine' else tuple(a+low_frac*(b-a) for a,b in zip(info.pos_min,info.pos_max))
        highs = (sine_max,) if pattern == 'sine' else tuple(a+high_frac*(b-a) for a,b in zip(info.pos_min,info.pos_max))
        if pattern != 'target':
            for points in (lows, highs):
                codec.prepare_target(info, replace(prepared[client.side], pos=points), strict_limits=True)
        # These are declared command slope limits, not a measured backend default
        # or evidence of physical arrival. Explicit zero intent remains zero.
        speed = tuple(v if v > 0 else maximum for v,maximum in
                      zip(prepared[client.side].vel_limit or (0.0,)*len(info.axis_names), info.vel_limit_max))
        if info.device_model == DeviceModel.AGX:
            # Native sees float32 on the wire; a positive Python value may
            # encode as zero, for which native uses its configured maximum.
            speed = tuple(_float32(value) or _float32(maximum)
                          for value, maximum in zip(
                              prepared[client.side].vel_limit or (0.0,)*len(info.axis_names),
                              info.vel_limit_max))
        elif info.device_model == DeviceModel.AGILINK_OP3 and pattern != 'target':
            if not all(mask & Field.VEL_LIMIT for mask in prepared[client.side].command_fields):
                raise ValueError('OP3 trajectories require an explicit positive velocity limit')
            speed = tuple(_float32(value) for value in prepared[client.side].vel_limit)
        if (pattern != 'target' or info.device_model == DeviceModel.AGX) and (len(speed) != len(info.axis_names) or any(v <= 0 for v in speed)):
            raise ValueError('a proven positive speed limit is required for a trajectory')
        limits[client.side] = (lows, highs, speed)
        if info.device_model == DeviceModel.AGILINK_OP3:
            selected = any(mask & Field.VEL_LIMIT for mask in prepared[client.side].command_fields)
            intent = prepared[client.side].vel_limit if selected else 'omitted (native retained/configured rate)'
            emit(f'{client.side}: OP3 requested velocity limit={intent}; not measured')
        else:
            emit(f'{client.side}: trajectory slope limits={speed}; configured zero-speed default is not measured')
        if pattern == 'sine' and math.pi*(sine_max-sine_min)/period > speed[0]:
            raise ValueError('sine peak command slope exceeds the declared velocity limit')
    has_hand_endpoint = any(i.device_model in (DeviceModel.BRAINCO_REVO2, DeviceModel.LINKER_L6) for i in infos.values())
    if has_hand_endpoint and feedback_interval < 1.0:
        raise ValueError('hand feedback interval must be at least 1 second')
    for client in clients:
        client.wait_output_ready(timeout)
    return infos, prepared, returns, limits, rates, native_hz


def _prepare_stream(frame, clients, infos, options, touch_worker, *, sleep, monotonic, emit):
    """Wait for ready outputs and touch RPCs before choosing trajectory starts."""
    timeout, touch = options.timeout, options.touch
    guards = {c.side: _EndpointGuard(c, infos[c.side], timeout, monotonic) for c in clients}

    def change_touch(enabled, *, check_position):
        for client in clients:
            if not enabled and not infos[client.side].touch_available:
                emit(f'{client.side}: touch unavailable; --touch off sends no RPC')
                continue
            emit(f'{client.side}: requesting touch_enabled={enabled}')
            result = touch_worker.submit(set_touch_and_observe, client, enabled,
                                         timeout, monotonic=monotonic)
            while not result.done():
                frame(wait=False)  # Keep owner/body checks active during the RPC.
                if check_position:
                    for guard in guards.values():
                        guard.feedback(True)
                sleep(max(0.0, frame.next_deadline()-monotonic()))
            state, sample = result.result()
            emit(f'{client.side}: touch_enabled={state.touch_enabled} confirmed '
                 f'touch_state={state.sample_ref} '
                 f'touch_sample={None if sample is None else sample.sample_ref}')

    # Disabling touch needs control authority, but does not issue an EE target.
    # Confirm it before evaluating positions; all motion guards still run below.
    if touch == 'off':
        change_touch(False, check_position=False)
    deadline = monotonic() + timeout
    while True:
        frame(wait=False)
        for guard in guards.values():
            guard.feedback(False)
        if all(output_ready(g.latest) for g in guards.values()):
            break
        if monotonic() >= deadline:
            raise TimeoutError('end-effector output did not become ready after EXTERNAL entry')
        sleep(max(0.0, min(frame.next_deadline(), deadline)-monotonic()))
    if touch == 'on':
        change_touch(True, check_position=True)
    initial_state = {side: guard.feedback(True) for side, guard in guards.items()}
    return guards, initial_state


def _motion_tick(frame, guards, monotonic, last_now):
    frame(wait=False)
    now = monotonic()
    if now < last_now:
        raise RuntimeError('source monotonic clock moved backwards')
    return now, {side: guard.feedback(True) for side, guard in guards.items()}


def _stream_motion(frame, clients, prepared_motion, options, touch_worker, *, sleep, monotonic, emit):
    """Drive the existing single owner using independently paced endpoints."""
    infos, prepared, returns, limits, rates, native_hz = prepared_motion
    timeout, feedback_interval = options.timeout, options.feedback_interval
    guards, initial_state = _prepare_stream(
        frame, clients, infos, options, touch_worker, sleep=sleep, monotonic=monotonic, emit=emit)
    # Preparation and RPC may outlive the preflight measurement. Keep the
    # saved return target, but enter interpolation from current guarded data.
    initial_position = {side: state.pos for side, state in initial_state.items()}
    positions = dict(initial_position)
    cursor = {side: _float32(state.pos[0]) for side, state in initial_state.items()
              if infos[side].device_model == DeviceModel.AGX}
    last_now = monotonic()
    cursor_time = {side: last_now for side in cursor}
    requested_motion = {side: [0.0, 0.0] for side in cursor}
    observed_motion = {side: [0.0, 0.0] for side in cursor}
    motion_start_id = {side: None for side in cursor}
    motion_start_position = {side: None for side in cursor}

    def check_motion(states):
        for side in cursor:
            state = states[side]
            if motion_start_id[side] is not None and state.state_id > motion_start_id[side]:
                delta = state.pos[0] - motion_start_position[side]
                observed_motion[side][0] = max(observed_motion[side][0], delta)
                observed_motion[side][1] = max(observed_motion[side][1], -delta)

    def motion_unobserved(side):
        return (any(requested_motion[side]) and not any(
            requested > 0 and observed >= min(1e-6, requested / 2)
            for requested, observed in zip(requested_motion[side], observed_motion[side])))

    next_due = {side: monotonic() for side in guards}
    for leg, target_at, seconds in _iter_phases(
            options=options, guards=guards, infos=infos, prepared=prepared,
            returns=returns, limits=limits, positions=positions):
        began = monotonic()
        if began < last_now:
            raise RuntimeError('source monotonic clock moved backwards')
        deadline, next_print = began+seconds, began
        hard_deadline = deadline + timeout
        final_sent = set()
        while len(final_sent) != len(guards) or monotonic() < deadline:
            now, states = _motion_tick(frame, guards, monotonic, last_now)
            display = getattr(emit, 'observe_state', None)
            if display is not None:
                for side, state in states.items():
                    display(side, infos[side], state)
            last_now = now
            check_motion(states)
            if now >= hard_deadline:
                raise TimeoutError('final source point not submitted within the observation budget')
            selected = target_at(min(seconds, now-began))
            for side, guard in guards.items():
                if now >= next_due[side]:
                    target = selected[side]
                    if side in cursor:
                        desired = _float32(target.pos[0])
                        value = _agx_source_step(cursor[side], desired, limits[side][2][0],
                                                 now - cursor_time[side], native_hz[side])
                        target = codec.prepare_target(infos[side], replace(target, pos=(value,)), strict_limits=True)
                    command = guard.publish(target, states[side])
                    display_target = getattr(emit, 'submitted', None)
                    if display_target is not None:
                        display_target(side, target, command.key)
                    if side in cursor:
                        if motion_start_id[side] is None and target.pos[0] != cursor[side]:
                            motion_start_id[side] = states[side].state_id
                            motion_start_position[side] = states[side].pos[0]
                        cursor[side], cursor_time[side] = target.pos[0], now
                        if motion_start_id[side] is not None:
                            delta = target.pos[0] - motion_start_position[side]
                            requested_motion[side][0] = max(requested_motion[side][0], delta)
                            requested_motion[side][1] = max(requested_motion[side][1], -delta)
                    emit(f'EE leg={leg} side={side} submitted={command.key} observations={command.input_observations}; admission/arrival not inferred')
                    if now >= deadline and (side not in cursor or cursor[side] == _float32(selected[side].pos[0])):
                        final_sent.add(side)
                    finished = monotonic()
                    if finished < last_now:
                        raise RuntimeError('source monotonic clock moved backwards')
                    last_now = finished
                    next_due[side] = _next_deadline(next_due[side], 1.0/rates[side], finished)
            if now >= next_print:
                for client in clients:
                    print_feedback(client, emit)
                next_print = now+feedback_interval
            if len(final_sent) != len(guards) or monotonic() < deadline:
                sleep(max(0.0, min([frame.next_deadline(), hard_deadline, *next_due.values(),
                    *([deadline] if now < deadline else [])])-monotonic()))
    observation_deadline = monotonic() + timeout
    while any(motion_unobserved(s) for s in cursor):
        now, states = _motion_tick(frame, guards, monotonic, last_now)
        last_now = now
        check_motion(states)
        if all(not motion_unobserved(s) for s in cursor):
            break
        if now >= observation_deadline:
            raise TimeoutError('AGX movement not observed; local submissions are unconfirmed')
        sleep(max(0.0, min(frame.next_deadline(), observation_deadline)-now))
    for side in cursor:
        if any(requested_motion[side]):
            emit(f'{side}: fresh feedback observed movement; command admission/output/arrival remain unconfirmed')


def run(controller, clients, targets, options, *, sleep=time.sleep, monotonic=time.monotonic, emit=print):
    """Independent member deadlines; targets are intent, never arrival evidence."""
    emit(f'EE position freshness window={EE_POSITION_FRESHNESS_WINDOW_S:.3f}s')
    prepared_motion = _prepare_motion(
        controller, clients, targets, options, sleep=sleep, monotonic=monotonic, emit=emit)
    touch_worker = ThreadPoolExecutor(max_workers=1) if options.touch != 'keep' else None

    def command_loop(frame):
        _stream_motion(frame, clients, prepared_motion, options, touch_worker,
                       sleep=sleep, monotonic=monotonic, emit=emit)

    try:
        run_external(controller, command_loop, options, body=body,
                     sleep=sleep, monotonic=monotonic, emit=emit)
    finally:
        # run_external attempts CANCEL before waiting for a failed/inflight RPC.
        # The worker only performs one bounded RPC and observes samples; no motion
        # writer, second lease, retry or autonomous heartbeat exists here.
        if touch_worker is not None:
            touch_worker.shutdown(wait=True, cancel_futures=True)
    emit('Target streaming ended; physical completion and hold remain NOT_MEASURED')


def _require_vendor_info(info, side, expected_model):
    codec.validate_info(info)
    expected_side = EndEffectorSide.LEFT if side == 'left' else EndEffectorSide.RIGHT
    if info.side != expected_side or info.device_model != expected_model:
        raise ValueError('selected endpoint side/model differs from this vendor example')
    count, domain = ((1, PositionDomain.TOTAL_OPENING) if expected_model in (DeviceModel.AGX, DeviceModel.AGILINK_OP3)
                     else (6, PositionDomain.JOINT_ANGLE))
    if len(info.axis_names) != count or info.position_domain != (domain,) * count:
        raise ValueError('selected endpoint axis count/position domain differs from this vendor example')


def main(argv=None, *, _client_factory=None, _controller_factory=None, _state_source_factory=None,
         _expected_device_model=None):
    patterns = ('target', 'sine', 'simultaneous', 'sequential')
    if _expected_device_model == DeviceModel.BRAINCO_REVO2:
        patterns = ('target', 'simultaneous', 'sequential')
    elif _expected_device_model == DeviceModel.AGX:
        patterns = ('target', 'sine')
    elif _expected_device_model == DeviceModel.AGILINK_OP3:
        patterns = ('target', 'sine', 'simultaneous', 'sequential')
    elif _expected_device_model == DeviceModel.LINKER_L6:
        patterns = ('target',)
    elif _expected_device_model is not None:
        raise ValueError('vendor example requires BrainCo Revo2, AGX, Linker L6 or OP3')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=('none', 'left', 'right', 'both'), default='both')
    parser.add_argument('--pattern', choices=patterns, default='target')
    parser.add_argument('--period-s', type=float, default=10.0)
    parser.add_argument('--sine-min-m', type=float, default=.01)
    parser.add_argument('--sine-max-m', type=float, default=.08)
    parser.add_argument('--low-frac', type=float, default=.25)
    parser.add_argument('--high-frac', type=float, default=.75)
    parser.add_argument('--loop', action='store_true')
    parser.add_argument('--group', default='default')
    parser.add_argument('--timeout', type=float, default=5.0)
    parser.add_argument('--duration', type=float, default=1.0, help='streaming duration, not physical arrival')
    parser.add_argument('--feedback-interval', type=float, default=1.0)
    parser.add_argument('--display', choices=('table', 'log'),
                        default='table' if _expected_device_model == DeviceModel.BRAINCO_REVO2 else 'log')
    parser.add_argument('--display-hz', type=float, default=5.0, help='table refresh only; does not change command rates')
    parser.add_argument('--ee-only', action='store_true', help='no implicit Body command or Body preflight')
    parser.add_argument('--body-gains', choices=('hold', 'zero'), default='hold')
    parser.add_argument('--body-pose', choices=('measured', 'zero'), default='measured')
    parser.add_argument('--return-to-start', action='store_true')
    parser.add_argument('--touch', choices=('keep', 'on', 'off'), default='keep')
    add_trace_arguments(parser)
    parser.add_argument('--trace-compression', choices=('raw', 'zstd'), default='zstd')
    parser.add_argument('--dry-run', action='store_true', help='read-only; no lease, target or touch switch')
    parser.add_argument('--confirm-motion', action='store_true', help='requires separate current on-site authorization')
    parser.add_argument('--native-config', help='reference to deployed effective arm-group configuration, including overrides')
    for side in ('left', 'right'):
        parser.add_argument('--'+side+'-pos', type=float, nargs='+', help='all axes in declared fixed Info order')
        parser.add_argument('--'+side+'-unit', choices=('m', 'rad'))
        parser.add_argument('--'+side+'-vel-limit', type=float, nargs='+', help='nonnegative magnitude in m/s or rad/s; zero retains robot default')
        parser.add_argument('--'+side+'-torque-nm', type=float, nargs='+', help='declared torque domain; omit means no intent, explicit zero remains zero')
        parser.add_argument('--'+side+'-current-a', type=float, nargs='+', help='current in A within actual Info limits; omit means no intent, never inferred torque')
        parser.add_argument('--'+side+'-hz', type=float, default=50.0)
        parser.add_argument('--'+side+'-native-hz', type=int, help='AGX arm-group native send_frequency from the effective configuration')
    args = parser.parse_args(argv)
    resolve_trace_output(parser, args)
    if not math.isfinite(args.display_hz) or args.display_hz <= 0:
        parser.error('--display-hz must be finite and positive')
    if _expected_device_model is not None and args.side == 'none':
        parser.error('vendor example requires a selected endpoint')
    readonly = args.dry_run or not args.confirm_motion
    sides = () if args.side == 'none' else ('left', 'right') if args.side == 'both' else (args.side,)
    if args.pattern != 'target' and not sides:
        parser.error('pattern requires a selected endpoint')
    if args.pattern == 'sine' and args.side != 'both':
        parser.error('sine requires --side both')
    if args.loop and args.pattern not in ('simultaneous', 'sequential'):
        parser.error('--loop requires a fraction pattern')
    if args.dry_run and args.confirm_motion:
        parser.error('--dry-run and --confirm-motion are mutually exclusive')
    if args.ee_only and not sides:
        parser.error('--ee-only requires a selected endpoint')
    if args.ee_only and args.body_pose != 'measured':
        parser.error('--ee-only cannot request a Body zero trajectory')
    if args.body_pose == 'zero' and args.body_gains != 'hold':
        parser.error('--body-pose zero requires --body-gains hold')
    if args.touch != 'keep' and (readonly or not sides):
        parser.error('--touch on/off requires a selected endpoint and --confirm-motion')
    try:
        options = _MotionOptions(timeout=args.timeout, duration=args.duration,
            rates={side: getattr(args, side+'_hz') for side in sides},
            native_hz={side: getattr(args, side+'_native_hz') for side in sides}, native_config=args.native_config,
            body_enabled=not args.ee_only,
            body_gains=args.body_gains, body_pose=args.body_pose, return_to_start=args.return_to_start,
            touch=args.touch, feedback_interval=args.feedback_interval,
            pattern=args.pattern, period=args.period_s, sine_min=args.sine_min_m, sine_max=args.sine_max_m,
            low_frac=args.low_frac, high_frac=args.high_frac, loop=args.loop)
        _validate_rates((args.left_hz, args.right_hz))
    except ValueError as exc:
        parser.error(str(exc))
    for side in ('left', 'right'):
        pos, unit = getattr(args, side+'_pos'), getattr(args, side+'_unit')
        for name in ('pos', 'vel_limit', 'torque_nm', 'current_a'):
            values = getattr(args, side+'_'+name)
            if values is not None and (side not in sides or not all(math.isfinite(v) for v in values)):
                parser.error('targets must be finite and belong to a selected endpoint')
        if not readonly and side in sides and (unit is None or (args.pattern == 'target' and pos is None)):
            parser.error('motion requires explicit --'+side+'-pos and --'+side+'-unit')
        speeds = getattr(args, side+'_vel_limit')
        if speeds is not None and any(v < 0 for v in speeds):
            parser.error('vel-limit is a nonnegative magnitude, not signed velocity')
    client_factory = EndEffectorClient if _client_factory is None else _client_factory
    controller_factory = PullController if _controller_factory is None else _controller_factory
    state_factory = PullStateSource if _state_source_factory is None else _state_source_factory
    if args.trace:
        print(f'Trace output: {args.trace_output}')
    trace_options = {} if not args.trace else dict(
        trace_output=args.trace_output, trace_compression=args.trace_compression)
    with ExitStack() as stack:
        connection = stack.enter_context((state_factory if readonly else controller_factory)(
            group=args.group, **trace_options))
        reply = _bind_runtime(connection, args.timeout)
        from locomotion_aorta._policy_state import format_robot_info
        clients = [stack.enter_context(client_factory(side, connection=connection, read_only=readonly,
            observation_sources=() if readonly else ((SampleStream.EE_STATE, 1 if side == 'left' else 2),))) for side in sides]
        if _expected_device_model is not None:
            for client in clients:
                _require_vendor_info(_current_info(client, args.timeout), client.side, _expected_device_model)
        emit = print
        if args.display == 'table':
            table = _load_sibling_module('ee_live_table', 'end_effector/live_table.py')
            emit = stack.enter_context(table.LiveTable(refresh_hz=args.display_hz))
            emit(f'Robot runtime {reply.runtime_id}; {"read-only" if readonly else "EXTERNAL motion"}')
        else:
            print(format_robot_info(reply))
        if readonly:
            if clients:
                observe(clients, timeout=args.timeout, emit=emit)
            else:
                emit(f'none: BodyState={connection.wait_state(args.timeout)}; no EE wait/lease/write')
            return
        targets = {}
        for client in clients:
            info = _current_info(client, args.timeout)
            positions = getattr(args, client.side+'_pos')
            if positions is None:
                positions = ((args.sine_min_m+args.sine_max_m)/2,) if args.pattern == 'sine' else tuple(
                    a+args.low_frac*(b-a) for a,b in zip(info.pos_min,info.pos_max))
            targets[client.side] = position_target(info, positions,
                unit=getattr(args, client.side+'_unit'), vel_limit=getattr(args, client.side+'_vel_limit'),
                torque=getattr(args, client.side+'_torque_nm'),
                current=getattr(args, client.side+'_current_a'))
        try:
            run(connection, clients, targets, options, emit=emit)
        except KeyboardInterrupt:
            emit('interrupted; CANCEL attempted once, no neutral end-effector target sent')


if __name__ == '__main__':
    main()
