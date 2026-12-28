"""Body v4/v6 vector codec and RobotInfo v3 DTO conversion."""
import math
import struct
from dataclasses import fields, replace
from typing import Any

from .body_types import (
    BODY_CMD_PROTOCOL_VERSION, BODY_STATE_PROTOCOL_VERSION, ROBOT_INFO_PROTOCOL_VERSION,
    MAX_BODY_IMUS, MAX_BODY_JOINTS, BodyImuState, BodyInfo, BodyState,
    EndEffectorCapability, GetRobotInfoResponse, JointCmd, JointLimitsSpec,
    MotorJointInfo, MotorJointState, ParallelMechanismInfo, RobotInfo, ServiceStatus,
    VirtualJointInfo, VirtualJointState,
)

_JOINT_CMD = struct.Struct("<fffff")
_MOTOR_STATE = struct.Struct("<iiifffIhhHBx")
_VIRTUAL_STATE = struct.Struct("<fff")
_IMU_STATE = struct.Struct("<QQQQ17fBBBx")
_STATE_IMUS_SLOT = 16
_STATE_MOTOR_JOINTS_SLOT = 18
_STATE_VIRTUAL_JOINTS_SLOT = 32
_COMMAND_JOINTS_SLOT = 20


def create_body_cmd(builder: Any, joints: tuple[JointCmd, ...]) -> int:
    if not 1 <= len(joints) <= MAX_BODY_JOINTS:
        raise ValueError("BodyCmd joint count outside supported range")
    builder.StartVector(_JOINT_CMD.size, len(joints), 4)
    end = builder.Head()
    builder.head = end - len(joints) * _JOINT_CMD.size
    for i, joint in enumerate(joints):
        _JOINT_CMD.pack_into(builder.Bytes, builder.Head() + i * _JOINT_CMD.size,
                             joint.q, joint.dq, joint.tau, joint.kp, joint.kd)
    return builder.EndVector()


def _vector_field_data(view: Any, slot: int, stride: int, alignment: int, max_count: int) -> memoryview | None:
    data = memoryview(view._tab.Bytes).cast("B")
    pos, size = view._tab.Pos, len(data)
    def bounds(start: int, length: int) -> None:
        if start < 0 or start + length > size:
            raise ValueError("body vector outside buffer")
    bounds(pos, 4)
    vtable = pos - struct.unpack_from('<i', data, pos)[0]
    bounds(vtable, 4)
    length, object_size = struct.unpack_from('<HH', data, vtable)
    if length < 4 or length % 2 or object_size < 4:
        raise ValueError("invalid body vtable")
    bounds(vtable, length)
    bounds(pos, object_size)
    offset = struct.unpack_from('<H', data, vtable + slot)[0] if slot < length else 0
    if not offset:
        return None
    field = pos + offset
    if offset < 4 or offset + 4 > object_size or field % 4:
        raise ValueError("body vector field outside table or misaligned")
    relative = struct.unpack_from('<I', data, field)[0]
    if relative < 4:
        raise ValueError("invalid body vector offset")
    vector = field + relative
    bounds(vector, 4)
    count = struct.unpack_from('<I', data, vector)[0]
    if count > max_count:
        raise ValueError("body vector count outside supported range")
    payload = vector + 4
    if payload % alignment:
        raise ValueError("body vector payload misaligned")
    bounds(payload, count * stride)
    return data[payload:payload + count * stride]


def _unpack_joints(view, slot, layout, dto_type):
    data = _vector_field_data(view, slot, layout.size, 4, MAX_BODY_JOINTS)
    return () if data is None else tuple(dto_type(*values) for values in layout.iter_unpack(data))


def unpack_body_cmd(view: Any, *, slot: int = _COMMAND_JOINTS_SLOT) -> tuple[JointCmd, ...]:
    if view is None:
        return ()
    if view.ProtocolVersion() != BODY_CMD_PROTOCOL_VERSION:
        raise ValueError("incompatible BodyCmd protocol_version; expected BodyCmd 6")
    return _unpack_joints(view, slot, _JOINT_CMD, JointCmd)


def _getter(name: str) -> str:
    return ''.join(part.capitalize() for part in name.split('_'))


def _dto(view: Any, cls: Any, **overrides: Any) -> Any:
    return cls(**{f.name: overrides[f.name] if f.name in overrides
                  else getattr(view, _getter(f.name))() for f in fields(cls)})


def _text(value: bytes | str | None) -> str:
    return value.decode('utf-8') if isinstance(value, bytes) else value or ''


def _unpack_imus(view) -> tuple[BodyImuState, ...]:
    data = _vector_field_data(view, _STATE_IMUS_SLOT, _IMU_STATE.size, 8, MAX_BODY_IMUS)
    if data is None:
        return ()
    return tuple(BodyImuState(*v[:4], v[4:8], v[8:11], v[11:14], v[14:17], v[17:20],
                             *v[20:]) for v in _IMU_STATE.iter_unpack(data))


def _body_joint_vectors(view):
    motor = _vector_field_data(view, _STATE_MOTOR_JOINTS_SLOT, _MOTOR_STATE.size, 4, MAX_BODY_JOINTS)
    virtual = _vector_field_data(view, _STATE_VIRTUAL_JOINTS_SLOT, _VIRTUAL_STATE.size, 4, MAX_BODY_JOINTS)
    if not motor or not virtual:
        raise ValueError("BodyState requires motor and virtual joint vectors")
    return motor, virtual


def _decode_body_state_python(view: Any) -> BodyState:
    """Reference decoder for native parity tests."""
    if view.ProtocolVersion() != BODY_STATE_PROTOCOL_VERSION:
        raise ValueError("incompatible BodyState protocol_version; expected BodyState 4")
    if not view.RuntimeId():
        raise ValueError("BodyState requires nonzero runtime_id")
    motor, virtual = _body_joint_vectors(view)
    return _dto(view, BodyState,
                motor_joints=tuple(MotorJointState(*v) for v in _MOTOR_STATE.iter_unpack(motor)),
                virtual_joints=tuple(VirtualJointState(*v) for v in _VIRTUAL_STATE.iter_unpack(virtual)),
                imu_states=_unpack_imus(view))


def decode_body_state(view: Any) -> BodyState:
    from ._native_body_codec import decode_body_state_native
    return decode_body_state_native(view)


def _same_limits(left: JointLimitsSpec | None, right: JointLimitsSpec | None) -> bool:
    if left is None or right is None:
        return left is right
    for field in fields(JointLimitsSpec):
        x, y = getattr(left, field.name), getattr(right, field.name)
        if x != y and not (math.isnan(x) and math.isnan(y)):
            return False
    return True


def _same_body_description(left: BodyInfo, right: BodyInfo) -> bool:
    # Invalid ranges may carry NaN without changing the frozen description.
    if replace(left, motor_joints=(), virtual_joints=()) != replace(
            right, motor_joints=(), virtual_joints=()):
        return False
    for previous, current in ((left.motor_joints, right.motor_joints),
                              (left.virtual_joints, right.virtual_joints)):
        if len(previous) != len(current):
            return False
        for a, b in zip(previous, current):
            if (replace(a, limits=None) != replace(b, limits=None)
                    or not _same_limits(a.limits, b.limits)):
                return False
    return True


def _decode_joint_info(view, dto_type, **extra):
    limits = view.Limits()
    return _dto(view, dto_type, name=_text(view.Name()),
                limits=None if limits is None else _dto(limits, JointLimitsSpec), **extra)


def _decode_body_info(body) -> BodyInfo:
    if (body.MotorJointsLength() > MAX_BODY_JOINTS
            or body.VirtualJointsLength() > MAX_BODY_JOINTS):
        raise ValueError('BodyInfo joint count outside supported range')
    motors = tuple(_decode_joint_info(joint, MotorJointInfo, bus=_text(joint.Bus()))
                   for joint in (body.MotorJoints(i) for i in range(body.MotorJointsLength())))
    virtual = tuple(_decode_joint_info(body.VirtualJoints(i), VirtualJointInfo)
                    for i in range(body.VirtualJointsLength()))
    mechanisms = tuple(ParallelMechanismInfo(
        _text(mechanism.Name()),
        tuple(mechanism.MotorIndices(i) for i in range(mechanism.MotorIndicesLength())),
        tuple(mechanism.VirtualIndices(i) for i in range(mechanism.VirtualIndicesLength())),
    ) for mechanism in (body.ParallelMechanisms(i) for i in range(body.ParallelMechanismsLength())))
    return _dto(body, BodyInfo, motor_joints=motors, virtual_joints=virtual,
                parallel_mechanisms=mechanisms,
                policies=tuple(_text(body.Policies(i)) for i in range(body.PoliciesLength())))


def decode_robot_info(view: Any) -> RobotInfo:
    if view.ProtocolVersion() != ROBOT_INFO_PROTOCOL_VERSION:
        raise ValueError('incompatible RobotInfo protocol_version; expected RobotInfo 3')
    body = view.Body()
    body_info = None if body is None else _decode_body_info(body)
    if view.EndEffectorsLength() != 2:
        raise ValueError('RobotInfo requires LEFT and RIGHT endpoint slots')
    from ._end_effector_codec import decode_info, validate_info
    endpoints = []
    for i in range(view.EndEffectorsLength()):
        slot = view.EndEffectors(i)
        info_view = slot.Info()
        if info_view is None:
            info = None
        else:
            # Every present Info is validated unconditionally: the original
            # validate_info enforces N>0, vector lengths, identity masks and
            # proven limits. An empty-axis Info is an invalid description,
            # not a skippable one.
            info = decode_info(info_view)
            validate_info(info)
            if info.side != slot.Side():
                raise ValueError('endpoint Info side differs from its slot')
        # Schema73 consistency contract: a valid N>0-axis Info's per-axis
        # is_mock vector must all agree with the slot copy. A conflicting copy
        # is an inconsistent description, not a valid mock identity.
        if info is not None:
            if len(info.is_mock) != len(info.axis_names):
                raise ValueError('endpoint Info is_mock length differs from axes')
            if any(type(value) is not bool for value in info.is_mock):
                raise ValueError('endpoint Info is_mock must be boolean')
            if slot.IsMock() != all(info.is_mock):
                raise ValueError(
                    'endpoint capability is_mock conflicts with its Info axes')
        endpoints.append(_dto(slot, EndEffectorCapability, info=info,
                              reason=_text(slot.Reason())))
    return _dto(view, RobotInfo, body=body_info, end_effectors=tuple(endpoints))


def decode_robot_info_response(view: Any) -> GetRobotInfoResponse:
    info = view.Info()
    outer_runtime = view.RuntimeId()
    if info is None:
        # Failure diagnostics stay decodable with a zero runtime: the caller
        # must be able to read the ServiceStatus and reason. A zero/missing R
        # cannot bind control, but it is not forbidden as a returned diagnosis.
        return GetRobotInfoResponse(status=view.Status(), info=None,
                                    error_message=_text(view.ErrorMessage()),
                                    runtime_id=outer_runtime)
    nested = decode_robot_info(info)
    bindable_body = (view.Status() in (ServiceStatus.SUCCESS, ServiceStatus.PARTIAL_SUCCESS)
                     and nested.body is not None)
    if outer_runtime == 0 and (bindable_body or any(endpoint.info is not None for endpoint in nested.end_effectors)):
        raise ValueError(
            'GetRobotInfoResponse with a bindable description requires nonzero runtime_id')
    for endpoint in nested.end_effectors:
        if endpoint.info is not None and endpoint.info.runtime_id != outer_runtime:
            raise ValueError(
                'endpoint Info runtime_id differs from the response runtime_id')
    return GetRobotInfoResponse(status=view.Status(), info=nested,
                                error_message=_text(view.ErrorMessage()),
                                runtime_id=outer_runtime)
