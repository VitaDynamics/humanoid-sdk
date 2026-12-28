import math as _math
from dataclasses import dataclass
from enum import Enum, IntEnum


def _positive_timeout(value, message="timeout must be a finite positive number"):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not _math.isfinite(value) or value <= 0):
        raise ValueError(message)
    return value


def _ceil_ms(value):
    return _math.ceil(value * 1000)


PROTOCOL_VERSION = 5
CONTROL_REQUEST_VERSION = 5
CONTROL_ERROR_UNSUPPORTED_VERSION = 1001
CONTROL_ERROR_LAYOUT_MISMATCH = 1010
CONTROL_ERROR_UNSUPPORTED_JOINT_SPACE = 1011


class JointSpace(IntEnum):
    UNKNOWN = 0
    VIRTUAL = 1
    MOTOR = 2


JOINT_SPACE_BIT_VIRTUAL = 0x1
JOINT_SPACE_BIT_MOTOR = 0x2


class ControlOperation(str, Enum):
    PREPARE = "PREPARE"
    COMMIT = "COMMIT"
    CANCEL = "CANCEL"


class ExternalPhase(str, Enum):
    IDLE = "IDLE"
    PREPARING = "PREPARING"
    ARMED = "ARMED"
    TRANSITIONING = "TRANSITIONING"
    RUNNING = "RUNNING"
    TIMEOUT_HOLD = "TIMEOUT_HOLD"
    CANCELLED = "CANCELLED"
    EMERGENCY = "EMERGENCY"


@dataclass(frozen=True, slots=True)
class MotorCommand:
    mode: int = 0
    q: float = 0.0
    dq: float = 0.0
    tau: float = 0.0
    kp: float = 0.0
    kd: float = 0.0


@dataclass(frozen=True, slots=True)
class LowCmd:
    cmd_id: int
    motor_cmds: tuple[MotorCommand, ...]
    external_version: int = 0
    external_session_id: int = 0
    external_sequence: int = 0


@dataclass(frozen=True, slots=True)
class MotorState:
    q: float = 0.0
    dq: float = 0.0
    tau_est: float = 0.0
    temperature: float = 0.0


@dataclass(frozen=True, slots=True)
class HumanoidLowState:
    state_id: int
    stamp_ns: int
    motor_states: tuple[MotorState, ...]
    attitude_valid: bool = True


@dataclass(frozen=True, slots=True)
class ControlRequest:
    """Numeric control ownership, expected robot process identity, and body layout."""

    request_id: str
    client_id: int
    operation: ControlOperation
    action_name: str = "EXTERNAL"
    control_id: int = 0
    protocol_version: int = CONTROL_REQUEST_VERSION
    runtime_id: int = 0
    layout_fingerprint: int = 0
    joint_space: int = JointSpace.VIRTUAL


@dataclass(frozen=True, slots=True)
class ControlAck:
    request_id: str
    operation: ControlOperation
    accepted: bool
    error_code: int = 0
    reason: str = ""
    control_id: int = 0
    protocol_version: int = PROTOCOL_VERSION
    runtime_id: int = 0
    client_id: int = 0
    joint_space: int = JointSpace.VIRTUAL


@dataclass(frozen=True, slots=True)
class ControlStatus:
    status_seq: int
    current_action: str
    phase: ExternalPhase
    client_id: int = 0
    control_id: int = 0
    generation: int = 0
    last_accepted_cmd_id: int = 0
    last_valid_age_ms: int = 0
    estimated_input_period_us: int = 0
    timeout_hold: bool = False
    last_reject_code: int = 0
    reject_count: int = 0
    ingress_drop_count: int = 0
    stamp_monotonic_ns: int = 0
    protocol_version: int = PROTOCOL_VERSION
    runtime_id: int = 0
    active_joint_space: int = JointSpace.UNKNOWN
