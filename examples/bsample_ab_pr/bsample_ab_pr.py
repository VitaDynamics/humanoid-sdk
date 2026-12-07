#!/usr/bin/env python3
"""B-sample suspended safe AB/PR example for BodyCmd v5 (ankles + parallel waist).

Defaults to READ-ONLY capability inspection. Passing ``--confirm-motion``
explicitly acknowledges on-site safety prerequisites (suspended hoist support,
full limb/torso clearance, human attendant, and immediately reachable e-stop),
runs full capability preflight BEFORE ``enter_external()``, streams
small-amplitude AB/PR commands while verifying all three ``BodyState`` receipts
(``ankles[0]``, ``ankles[1]``, ``waist``) against each published command's
``(session_id, sequence)``, and always exits via ``exit_external()``.
"""
from __future__ import annotations

import argparse
from collections.abc import Callable
import math
import time

from locomotion_aorta import (
    AnkleRequestedMode,
    BODY_CMD_PER_FOOT_AB_PR_PROTOCOL_VERSION,
    BodyCmd,
    BodyInfo,
    BodyJointCmd,
    BodyState,
    ExternalController,
    ParallelAbCmd,
    ParallelAxisCmd,
    ParallelPrCmd,
)

# Explicit target joints owned by the three parallel v5 mechanisms.
TARGET_JOINTS: tuple[str, ...] = (
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
)
# q (1<<0) | kp (1<<3) | kd (1<<4) — matches the nonzero fields commanded below.
REQUIRED_FIELDS: int = 0x19

ANKLE_HOLD_KP = 20.0
ANKLE_HOLD_KD = 1.0
WAIST_AB_AMP_RAD = 0.02
WAIST_AB_KP = 20.0
WAIST_AB_KD = 1.0
WAIST_PR_PITCH_RAD = 0.02
WAIST_PR_PITCH_KP = 60.0
WAIST_PR_PITCH_KD = 2.5
WAIST_PR_ROLL_RAD = 0.0
WAIST_PR_ROLL_KP = 40.0
WAIST_PR_ROLL_KD = 2.0

SAFETY_PREREQUISITES = (
    "On-site safety prerequisites required before --confirm-motion: "
    "(1) robot securely suspended on hoist with feet clear of ground, "
    "(2) full clearance around both ankles and waist, "
    "(3) human attendant actively monitoring, "
    "(4) hardware e-stop verified and within immediate reach."
)


def preflight_capabilities(body: BodyInfo) -> None:
    """Validate every capability required by this motion BEFORE enter_external()."""
    roster = {name: i for i, name in enumerate(body.joint_names)}
    missing_joints = [name for name in TARGET_JOINTS if name not in roster]
    if missing_joints:
        raise RuntimeError(
            "Required ankle/waist joints missing from BodyInfo roster: "
            + ", ".join(missing_joints)
        )
    mock_joints = [name for name in TARGET_JOINTS if body.joints[roster[name]].is_mock]
    if mock_joints:
        raise RuntimeError(
            "Required ankle/waist joints are mock/unavailable: " + ", ".join(mock_joints)
        )
    unsupported_fields = [
        name
        for name in TARGET_JOINTS
        if (body.joints[roster[name]].supported_fields & REQUIRED_FIELDS) != REQUIRED_FIELDS
    ]
    if unsupported_fields:
        raise RuntimeError(
            f"Required ankle/waist joints lack REQUIRED_FIELDS (0x{REQUIRED_FIELDS:x}): "
            + ", ".join(unsupported_fields)
        )
    if len(body.ankle_capabilities) != 2:
        raise RuntimeError(
            f"Expected 2 ankle_capabilities (LEFT, RIGHT); got {len(body.ankle_capabilities)}"
        )
    for side, cap in zip(("left_ankle", "right_ankle"), body.ankle_capabilities):
        if not cap.active or not cap.supports_ab:
            raise RuntimeError(
                f"{side} must advertise active=True and supports_ab=True before entering EXTERNAL"
            )
        if not (
            math.isfinite(cap.ab_kp_max)
            and math.isfinite(cap.ab_kd_max)
            and ANKLE_HOLD_KP <= cap.ab_kp_max
            and ANKLE_HOLD_KD <= cap.ab_kd_max
        ):
            raise RuntimeError(f"{side} motor gain limits do not cover demo hold gains")
    waist = body.waist_capability
    if waist is None or not waist.active:
        raise RuntimeError("BodyInfo.waist_capability is missing or inactive")
    if not waist.supports_ab or not waist.supports_pr_position:
        raise RuntimeError(
            "Waist must advertise BOTH supports_ab=True and supports_pr_position=True "
            "before entering EXTERNAL"
        )
    travel = (
        waist.motor_a_min,
        waist.motor_a_max,
        waist.motor_b_min,
        waist.motor_b_max,
        waist.pitch_min,
        waist.pitch_max,
        waist.roll_min,
        waist.roll_max,
    )
    if not all(math.isfinite(v) for v in travel):
        raise RuntimeError("Waist travel bounds must be finite")
    if not (waist.motor_a_min < waist.motor_a_max and waist.motor_b_min < waist.motor_b_max):
        raise RuntimeError("Waist motor travel bounds are empty/inverted")
    if waist.motor_a_min == waist.motor_b_min and waist.motor_a_max == waist.motor_b_max:
        raise RuntimeError(
            "Expected B-sample asymmetric waist motor travel bounds "
            f"(got A=[{waist.motor_a_min}, {waist.motor_a_max}], "
            f"B=[{waist.motor_b_min}, {waist.motor_b_max}])"
        )
    if not waist.joint_torque_enforce_motor_tau_cap:
        raise RuntimeError(
            "Waist capability must advertise joint_torque_enforce_motor_tau_cap=True"
        )
    if not math.isfinite(waist.motor_tau_max) or waist.motor_tau_max <= 0.0:
        raise RuntimeError(
            f"Waist capability must advertise positive finite motor_tau_max (got {waist.motor_tau_max})"
        )
    if not waist.pr_box_radially_projected:
        raise RuntimeError("Waist capability must advertise pr_box_radially_projected=True")
    if not (
        waist.motor_a_min <= WAIST_AB_AMP_RAD <= waist.motor_a_max
        and waist.motor_b_min <= -WAIST_AB_AMP_RAD <= waist.motor_b_max
        and waist.pitch_min <= WAIST_PR_PITCH_RAD <= waist.pitch_max
        and waist.roll_min <= WAIST_PR_ROLL_RAD <= waist.roll_max
    ):
        raise RuntimeError("Demo waist command targets exceed advertised waist travel bounds")
    if not (
        WAIST_AB_KP <= waist.ab_kp_max
        and WAIST_AB_KD <= waist.ab_kd_max
        and WAIST_PR_PITCH_KP <= waist.pr_kp_pitch_max
        and waist.pr_kd_pitch_min <= WAIST_PR_PITCH_KD <= waist.pr_kd_pitch_max
        and WAIST_PR_ROLL_KP <= waist.pr_kp_roll_max
        and WAIST_PR_ROLL_KD <= waist.pr_kd_roll_max
    ):
        raise RuntimeError("Demo waist gains exceed advertised waist capability limits")


def verify_receipts(
    controller: ExternalController,
    sent: BodyCmd,
    *,
    expected_waist_mode: int,
    timeout: float,
    previous_state_id: int | None = None,
    poll_interval: float = 0.01,
    monotonic: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> BodyState:
    """Wait up to ``timeout`` seconds for left ankle, right ankle, and waist receipts.

    Distinguishes pre-publish cached state (``state.state_id == previous_state_id``)
    from newly observed post-publish states, and aborts immediately on ANY
    post-publish ``execution_fault`` even when ``applied_key_valid`` is False or
    ``applied_sequence`` did not advance (matching hardware ``ApplyPerFootCommand``
    fault semantics).
    """
    deadline = monotonic() + max(timeout, 0.0)
    last_summary = "no post-publish BodyState received"
    while True:
        remaining = deadline - monotonic()
        if remaining <= 0.0:
            raise RuntimeError(
                f"Timed out waiting for all 3 applied receipts for "
                f"session={sent.session_id} seq={sent.sequence} ({last_summary})"
            )
        state = controller.wait_body_state(remaining)
        if previous_state_id is not None and state.state_id == previous_state_id:
            last_summary = f"only pre-publish cached state_id={state.state_id} observed"
        else:
            # Inspect execution_fault on EVERY returned mechanism BEFORE
            # checking completeness or applied_key: a partial post-publish
            # state with a faulted ankle must abort immediately and never be
            # masked by a subsequent healthy frame.
            observed = [
                (
                    ("left_ankle", "right_ankle")[idx] if idx < 2 else f"ankle[{idx}]",
                    dual,
                )
                for idx, dual in enumerate(state.ankles)
            ]
            if state.waist is not None:
                observed.append(("waist", state.waist))
            for name, dual in observed:
                if dual.execution_fault:
                    raise RuntimeError(
                        f"{name} reported execution_fault=True on post-publish "
                        f"state_id={state.state_id} (applied_key_valid={dual.applied_key_valid}, "
                        f"key=({dual.applied_session_id},{dual.applied_sequence}))"
                    )
            if len(state.ankles) != 2 or state.waist is None:
                last_summary = (
                    f"incomplete dual-space state: ankles={len(state.ankles)} "
                    f"waist={'present' if state.waist is not None else 'missing'}"
                )
            else:
                checks = (
                    ("left_ankle", state.ankles[0], AnkleRequestedMode.AB),
                    ("right_ankle", state.ankles[1], AnkleRequestedMode.AB),
                    ("waist", state.waist, expected_waist_mode),
                )
                matched = 0
                status_parts = []
                for name, dual, expected_mode in checks:
                    key_matches = (
                        dual.applied_key_valid
                        and dual.applied_session_id == sent.session_id
                        and dual.applied_sequence == sent.sequence
                    )
                    status_parts.append(
                        f"{name}:valid={dual.applied_key_valid},key=({dual.applied_session_id},{dual.applied_sequence})"
                    )
                    if not key_matches:
                        continue
                    if dual.requested_mode != expected_mode:
                        raise RuntimeError(
                            f"{name} receipt requested_mode={dual.requested_mode} "
                            f"differs from expected={expected_mode}"
                        )
                    if dual.total_tau_clamped:
                        raise RuntimeError(
                            f"{name} unexpectedly saturated motor torque cap "
                            f"(total_tau_clamped=True) on small-amplitude step seq={sent.sequence}"
                        )
                    matched += 1
                if matched == 3:
                    return state
                last_summary = "; ".join(status_parts)
        remaining = deadline - monotonic()
        if remaining <= 0.0:
            raise RuntimeError(
                f"Timed out waiting for all 3 applied receipts for "
                f"session={sent.session_id} seq={sent.sequence} ({last_summary})"
            )
        sleep(min(poll_interval, remaining))


def run(
    controller: ExternalController,
    *,
    info_timeout: float = 5.0,
    enter_timeout: float = 5.0,
    receipt_timeout: float = 0.5,
    cycles: int = 20,
    rate_hz: float = 50.0,
    confirm_motion: bool = False,
    emit: Callable[[str], None] = print,
    monotonic: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> int:
    reply = controller.get_robot_info(info_timeout)
    body = reply.info.body if reply.info else None
    if body is None:
        raise RuntimeError(f"GetRobotInfo returned no BodyInfo: {reply.error_message}")
    emit(f"runtime_id={reply.runtime_id} layout_fingerprint=0x{body.layout_fingerprint:016x}")
    emit(f"ankle_capabilities={len(body.ankle_capabilities)} waist_capability={body.waist_capability}")

    if not confirm_motion:
        try:
            preflight_capabilities(body)
            emit("preflight: PASS (read-only mode; pass --confirm-motion to authorize EXTERNAL motion)")
        except RuntimeError as exc:
            emit(f"preflight: FAIL ({exc})")
        emit(SAFETY_PREREQUISITES)
        return 0

    # Motion requested: verify ALL required capabilities BEFORE taking EXTERNAL control.
    preflight_capabilities(body)
    emit(SAFETY_PREREQUISITES)

    entered = False
    try:
        controller.enter_external(enter_timeout)
        entered = True
        baseline_state = controller.wait_body_state(receipt_timeout)
        last_state_id: int | None = baseline_state.state_id
        period = 1.0 / max(rate_hz, 1.0)
        neutral_joints = tuple(BodyJointCmd() for _ in range(body.slot_count))
        ankle_hold = ParallelAbCmd(
            a=ParallelAxisCmd(q=0.0, kp=ANKLE_HOLD_KP, kd=ANKLE_HOLD_KD),
            b=ParallelAxisCmd(q=0.0, kp=ANKLE_HOLD_KP, kd=ANKLE_HOLD_KD),
        )
        for step in range(cycles):
            if step % 2 == 0:
                waist_cmd: ParallelAbCmd | ParallelPrCmd = ParallelAbCmd(
                    a=ParallelAxisCmd(q=WAIST_AB_AMP_RAD, kp=WAIST_AB_KP, kd=WAIST_AB_KD),
                    b=ParallelAxisCmd(q=-WAIST_AB_AMP_RAD, kp=WAIST_AB_KP, kd=WAIST_AB_KD),
                )
                expected_waist_mode = AnkleRequestedMode.AB
            else:
                waist_cmd = ParallelPrCmd(
                    pitch=ParallelAxisCmd(
                        q=WAIST_PR_PITCH_RAD, kp=WAIST_PR_PITCH_KP, kd=WAIST_PR_PITCH_KD
                    ),
                    roll=ParallelAxisCmd(
                        q=WAIST_PR_ROLL_RAD, kp=WAIST_PR_ROLL_KP, kd=WAIST_PR_ROLL_KD
                    ),
                )
                expected_waist_mode = AnkleRequestedMode.PR
            cmd = BodyCmd(
                joints=neutral_joints,
                protocol_version=BODY_CMD_PER_FOOT_AB_PR_PROTOCOL_VERSION,
                left_ankle=ankle_hold,
                right_ankle=ankle_hold,
                waist=waist_cmd,
            )
            sent = controller.publish(
                cmd, target_names=TARGET_JOINTS, required_fields=REQUIRED_FIELDS
            )
            state = verify_receipts(
                controller,
                sent,
                expected_waist_mode=expected_waist_mode,
                timeout=receipt_timeout,
                previous_state_id=last_state_id,
                monotonic=monotonic,
                sleep=sleep,
            )
            last_state_id = state.state_id
            assert state.waist is not None
            emit(
                f"step={step} session={sent.session_id} seq={sent.sequence} "
                f"waist_mode={state.waist.requested_mode} "
                f"waist_state={state.waist.effective_state} "
                f"clamped={state.waist.total_tau_clamped}"
            )
            sleep(period)
        return 0
    finally:
        if entered:
            controller.exit_external(enter_timeout)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "B-sample suspended safe BodyCmd v5 (ankle + waist AB/PR) demo. "
            "Read-only by default; requires --confirm-motion to enter EXTERNAL."
        )
    )
    parser.add_argument("--group", default="default", help="Aorta communication group.")
    parser.add_argument("--info-timeout", type=float, default=5.0, help="GetRobotInfo timeout (s).")
    parser.add_argument("--enter-timeout", type=float, default=5.0, help="EXTERNAL entry/exit timeout (s).")
    parser.add_argument("--receipt-timeout", type=float, default=0.5, help="Per-step receipt verification timeout (s).")
    parser.add_argument("--cycles", type=int, default=20, help="Number of small-amplitude cycles.")
    parser.add_argument("--rate-hz", type=float, default=50.0, help="Publish rate (Hz).")
    parser.add_argument(
        "--confirm-motion",
        action="store_true",
        help=(
            "Explicitly confirm robot is suspended on hoist with full clearance, "
            "attendant present, and e-stop reachable, and authorize EXTERNAL motion."
        ),
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    controller = ExternalController(group=args.group)
    try:
        return run(
            controller,
            info_timeout=args.info_timeout,
            enter_timeout=args.enter_timeout,
            receipt_timeout=args.receipt_timeout,
            cycles=args.cycles,
            rate_hz=args.rate_hz,
            confirm_motion=args.confirm_motion,
        )
    finally:
        controller.close()


if __name__ == "__main__":
    raise SystemExit(main())
