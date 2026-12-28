"""Public body DTOs. Angles rad; robot/client clocks are explicitly microseconds."""
from __future__ import annotations

from ._trace_context import _TraceMetadata
from .types import JointSpace, JOINT_SPACE_BIT_VIRTUAL, JOINT_SPACE_BIT_MOTOR
from dataclasses import dataclass
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .end_effector_types import EndEffectorInfo
from lowlevel.BodyCmdAction import BodyCmdAction
from lowlevel.BodySampleStatus import BodySampleStatus
from lowlevel.JointError import JointError
from lowlevel.BodyImuLocation import BodyImuLocation
from aorta.services.common.ServiceStatus import ServiceStatus

BODY_SLOTS = 31  # Virtual roster used by the bundled fixed-size policies.
MAX_BODY_JOINTS = 64
MAX_BODY_IMUS = 8
BODY_CMD_PROTOCOL_VERSION = 6
BODY_STATE_PROTOCOL_VERSION = 4
ROBOT_INFO_PROTOCOL_VERSION = 3
UNOBSERVED_DELTA_US = -(1 << 31)

_BODY_FIELD_Q = 1 << 0
_BODY_FIELD_DQ = 1 << 1
_BODY_FIELD_TAU = 1 << 2
_BODY_FIELD_KP = 1 << 3
_BODY_FIELD_KD = 1 << 4
_BODY_FIELD_ALL = 0x1f


@dataclass(frozen=True, slots=True)
class JointCmd:
    q: float = 0.0
    dq: float = 0.0
    tau: float = 0.0
    kp: float = 0.0
    kd: float = 0.0

@dataclass(frozen=True, slots=True)
class BodyCmd:
    """Joint targets in the space negotiated at control entry."""

    joints: tuple[JointCmd, ...]
    action: int = BodyCmdAction.EXTERNAL
    protocol_version: int = BODY_CMD_PROTOCOL_VERSION
    session_id: int = 0
    sequence: int = 0
    input_state_id: int = 0
    input_state_ts_us: int = 0
    ts_client_created_us: int = 0
    ts_client_send_us: int = 0
    root_quat: tuple[float, float, float, float] | None = None
    runtime_id: int | None = None
    control_id: int = 0

    layout_fingerprint: int = 0
    infer_duration_us: int = 0
    joint_space: int = JointSpace.VIRTUAL


@dataclass(frozen=True, slots=True)
class MotorJointState:
    dt_acquired_hw_us: int = UNOBSERVED_DELTA_US
    dt_ingested_us: int = UNOBSERVED_DELTA_US
    dt_assembled_us: int = UNOBSERVED_DELTA_US
    q: float = 0.0
    dq: float = 0.0
    tau_est: float = 0.0
    error_code: int = JointError.NONE
    temperature_deg_c: int = -(1 << 15)
    mos_temperature_deg_c: int = -(1 << 15)
    voltage_10mv: int = (1 << 16) - 1
    sample_status: int = BodySampleStatus.UNCONFIGURED

    def ts_acquired_hw_us(self, hw_base_us: int) -> int:
        return _absolute_timestamp(hw_base_us, self.dt_acquired_hw_us)

    def ts_ingested_us(self, state_real_us: int) -> int:
        return _absolute_timestamp(state_real_us, self.dt_ingested_us)

    def ts_assembled_us(self, state_real_us: int) -> int:
        return _absolute_timestamp(state_real_us, self.dt_assembled_us)


def _absolute_timestamp(base: int, delta: int) -> int:
    return base + delta if base and delta != UNOBSERVED_DELTA_US else 0


@dataclass(frozen=True, slots=True)
class VirtualJointState:
    q: float = 0.0
    dq: float = 0.0
    tau_est: float = 0.0


@dataclass(frozen=True, slots=True)
class BodyImuState:
    ts_sampled_us: int
    ts_acquired_hw_us: int
    ts_ingested_us: int
    ts_assembled_us: int
    quaternion: tuple[float, ...]
    gyroscope: tuple[float, ...]
    accelerometer: tuple[float, ...]
    rpy: tuple[float, ...]
    high_g_accelerometer: tuple[float, ...]
    temperature_deg_c: float
    location: int
    status: int
    high_g_status: int


@dataclass(frozen=True, slots=True)
class BodyState(_TraceMetadata):
    state_id: int
    motor_joints: tuple[MotorJointState, ...]
    virtual_joints: tuple[VirtualJointState, ...]
    protocol_version: int = BODY_STATE_PROTOCOL_VERSION
    ts_state_real_us: int = 0
    ts_state_pub_us: int = 0
    ts_consumed_us: int = 0
    imu_states: tuple[BodyImuState, ...] = ()
    applied_session_id: int = 0
    applied_sequence: int = 0
    ts_first_output_us: int = 0
    runtime_id: int = 0
    ts_hw_base_us: int = 0
    applied_policy_id: int = 0
    virtual_joint_valid_mask: int = 0
    applied_input_state_id: int = 0
    applied_input_state_ts_us: int = 0
    applied_policy_stage_dt_us: int = UNOBSERVED_DELTA_US
    applied_infer_duration_us: int = 0

    @property
    def hip_attitude_valid(self) -> bool:
        return any(imu.location == BodyImuLocation.HIP and imu.status == BodySampleStatus.OK
                   for imu in self.imu_states)


@dataclass(frozen=True, slots=True)
class JointLimitsSpec:
    supported_fields: int
    valid_limits: int
    q_min: float
    q_max: float
    dq_min: float
    dq_max: float
    tau_min: float
    tau_max: float
    kp_min: float
    kp_max: float
    kd_min: float
    kd_max: float

    def __post_init__(self) -> None:
        for name in ('supported_fields', 'valid_limits'):
            value = getattr(self, name)
            if type(value) is not int or not 0 <= value < 2**16:
                raise ValueError(name + ' must be uint16')
        for bit, name in enumerate(('q', 'dq', 'tau', 'kp', 'kd')):
            if not self.valid_limits & (1 << bit):
                continue
            low, high = getattr(self, name + '_min'), getattr(self, name + '_max')
            if (isinstance(low, bool) or isinstance(high, bool)
                    or not isinstance(low, (int, float)) or not isinstance(high, (int, float))
                    or not math.isfinite(low) or not math.isfinite(high) or low > high):
                raise ValueError('invalid valid limit: ' + name)

@dataclass(frozen=True, slots=True)
class MotorJointInfo:
    index: int
    name: str
    is_mock: bool
    bus: str
    node_id: int
    limits: JointLimitsSpec | None


@dataclass(frozen=True, slots=True)
class VirtualJointInfo:
    index: int
    name: str
    is_mock: bool
    limits: JointLimitsSpec | None


@dataclass(frozen=True, slots=True)
class ParallelMechanismInfo:
    name: str
    motor_indices: tuple[int, ...]
    virtual_indices: tuple[int, ...]


@dataclass(frozen=True, slots=True)
class BodyInfo:
    layout_fingerprint: int
    supported_joint_spaces: int
    motor_joints: tuple[MotorJointInfo, ...]
    virtual_joints: tuple[VirtualJointInfo, ...]
    parallel_mechanisms: tuple[ParallelMechanismInfo, ...] = ()
    policies: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if type(self.layout_fingerprint) is not int or not 0 <= self.layout_fingerprint < 2**64:
            raise ValueError('layout_fingerprint must be uint64')

    @property
    def virtual_joint_names(self) -> tuple[str, ...]:
        return tuple(joint.name for joint in self.virtual_joints)

    @property
    def motor_joint_names(self) -> tuple[str, ...]:
        return tuple(joint.name for joint in self.motor_joints)

    def supports_joint_space(self, space: int) -> bool:
        if space == JointSpace.VIRTUAL:
            return bool(self.supported_joint_spaces & JOINT_SPACE_BIT_VIRTUAL)
        if space == JointSpace.MOTOR:
            return bool(self.supported_joint_spaces & JOINT_SPACE_BIT_MOTOR)
        return False


@dataclass(frozen=True, slots=True)
class EndEffectorCapability:
    side: int
    is_mock: bool
    info: EndEffectorInfo | None
    ready: bool
    status: int
    reason: str

    def __post_init__(self) -> None:
        if type(self.side) is not int or self.side not in (1, 2):
            raise ValueError('endpoint side must be LEFT or RIGHT')
        if type(self.is_mock) is not bool or type(self.ready) is not bool:
            raise ValueError('endpoint is_mock and ready must be boolean')
        if type(self.status) is not int or not -128 <= self.status <= 127:
            raise ValueError('endpoint status must fit the service status byte')
        if not isinstance(self.reason, str):
            raise ValueError('endpoint reason must be text')
        if self.info is not None:
            from .end_effector_types import EndEffectorInfo
            if not isinstance(self.info, EndEffectorInfo) or self.info.side != self.side:
                raise ValueError('endpoint Info must match its side')

@dataclass(frozen=True, slots=True)
class RobotInfo:
    protocol_version: int
    ts_info_us: int
    body: BodyInfo | None
    end_effectors: tuple[EndEffectorCapability, ...]

    def __post_init__(self) -> None:
        if (not isinstance(self.end_effectors, tuple) or len(self.end_effectors) != 2 or
                tuple(endpoint.side for endpoint in self.end_effectors) != (1, 2)):
            raise ValueError('RobotInfo requires ordered LEFT and RIGHT endpoint slots')

@dataclass(frozen=True, slots=True)
class GetRobotInfoResponse:
    status: int
    info: RobotInfo | None
    error_message: str
    runtime_id: int = 0
