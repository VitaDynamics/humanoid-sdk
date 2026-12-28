"""Owned NumPy body feedback. Importing this module does not import NumPy."""
from dataclasses import dataclass, fields
from functools import cached_property
from typing import Any
from ._trace_context import current_sink, copy_reference

from .body_types import (
    BodyImuLocation, BodyImuState, BodySampleStatus, BodyState, MotorJointState, VirtualJointState,
)


@dataclass(frozen=True, eq=False)
class BodyStateArrays:
    """Read-only, independently owned motor, virtual and IMU feedback columns.

    IMU stamps are sampled, acquired, ingested and assembled. IMU values are
    quaternion WXYZ, gyro, low-G acceleration, RPY, high-G acceleration and
    temperature, in wire order. Use the status columns to interpret validity.
    """

    state_id: int
    motor_q: Any
    motor_dq: Any
    motor_tau_est: Any
    motor_error_code: Any
    motor_dt_acquired_hw_us: Any
    motor_dt_ingested_us: Any
    motor_dt_assembled_us: Any
    motor_temperature_deg_c: Any
    motor_mos_temperature_deg_c: Any
    motor_voltage_10mv: Any
    motor_sample_status: Any
    virtual_q: Any
    virtual_dq: Any
    virtual_tau_est: Any
    virtual_joint_valid_mask: int
    imu_values: Any
    imu_stamps_us: Any
    imu_location: Any
    imu_status: Any
    imu_high_g_status: Any
    protocol_version: int
    ts_state_real_us: int
    ts_state_pub_us: int
    ts_consumed_us: int
    applied_session_id: int
    applied_sequence: int
    ts_first_output_us: int
    runtime_id: int
    ts_hw_base_us: int
    applied_policy_id: int
    applied_input_state_id: int
    applied_input_state_ts_us: int
    applied_policy_stage_dt_us: int
    applied_infer_duration_us: int
    received_monotonic_ns: int = 0
    received_realtime_ns: int = 0
    pull_context_receive_stamp_ns: int = 0

    @property
    def stamp_ns(self):
        return self.ts_state_real_us * 1000

    @property
    def q(self):
        return self.virtual_q

    @property
    def dq(self):
        return self.virtual_dq

    @property
    def hip_attitude_valid(self) -> bool:
        return any(location == BodyImuLocation.HIP and status == BodySampleStatus.OK
                   for location, status in zip(self.imu_location, self.imu_status))

    @cached_property
    def motor_joints(self):
        return tuple(MotorJointState(
            int(self.motor_dt_acquired_hw_us[i]), int(self.motor_dt_ingested_us[i]),
            int(self.motor_dt_assembled_us[i]), float(q), float(self.motor_dq[i]),
            float(self.motor_tau_est[i]), int(self.motor_error_code[i]),
            int(self.motor_temperature_deg_c[i]), int(self.motor_mos_temperature_deg_c[i]),
            int(self.motor_voltage_10mv[i]), int(self.motor_sample_status[i]),
        ) for i, q in enumerate(self.motor_q))

    @cached_property
    def virtual_joints(self):
        return tuple(VirtualJointState(float(q), float(dq), float(tau))
                     for q, dq, tau in zip(self.virtual_q, self.virtual_dq, self.virtual_tau_est))

    @cached_property
    def imu_states(self):
        return tuple(BodyImuState(
            *(int(v) for v in self.imu_stamps_us[i]),
            *(tuple(float(v) for v in values[a:b])
              for a, b in ((0, 4), (4, 7), (7, 10), (10, 13), (13, 16))),
            float(values[16]), int(self.imu_location[i]), int(self.imu_status[i]),
            int(self.imu_high_g_status[i]),
        ) for i, values in enumerate(self.imu_values))

    def body_state(self):
        return copy_reference(self, BodyState(
            **{field.name: getattr(self, field.name) for field in fields(BodyState)}))


def decode_body_state_arrays(payload):
    """Decode pinned BodyState v4 bytes while preserving unknown values."""
    from ._native_body_codec import _state_decoder
    from . import _body_cmd_native
    _state_decoder()  # Shared BFBS identity guard; no silent Python fallback.
    sink = current_sink()
    decoded = (_body_cmd_native.decode_state_arrays(payload, 0, sink) if sink is not None
               else _body_cmd_native.decode_state_arrays(payload))
    reference = decoded.pop('_trace_ref', None)
    result = BodyStateArrays(**decoded)
    if reference is not None:
        object.__setattr__(result, '_trace_ref', reference)
    return result
