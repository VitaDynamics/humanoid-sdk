"""RobotInfo DTO conversion and native body codec adapters."""
import math
from dataclasses import fields, replace
from typing import Any

from .body_types import (
    ROBOT_INFO_PROTOCOL_VERSION,
    MAX_BODY_JOINTS, BodyInfo, BodyState,
    EndEffectorCapability, GetRobotInfoResponse, JointCmd, JointLimitsSpec,
    MotorJointInfo, ParallelMechanismInfo, RobotInfo, ServiceStatus,
    VirtualJointInfo,
)
from .types import JointSpace

def _getter(name: str) -> str:
    return ''.join(part.capitalize() for part in name.split('_'))


def _dto(view: Any, cls: Any, **overrides: Any) -> Any:
    return cls(**{f.name: overrides[f.name] if f.name in overrides
                  else getattr(view, _getter(f.name))() for f in fields(cls)})


def _text(value: bytes | str | None) -> str:
    return value.decode('utf-8') if isinstance(value, bytes) else value or ''


def unpack_body_cmd(view: Any) -> tuple[JointCmd, ...]:
    from ._body_cmd_native import read_command_joints

    rows = read_command_joints(view._tab.Bytes, view._tab.Pos)
    return tuple(JointCmd(*row) for row in rows)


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
    motor_count = body.MotorJointsLength()
    virtual_count = body.VirtualJointsLength()
    if motor_count > MAX_BODY_JOINTS or virtual_count > MAX_BODY_JOINTS:
        raise ValueError('BodyInfo joint count outside supported range')
    motors = tuple(_decode_joint_info(joint, MotorJointInfo, bus=_text(joint.Bus()))
                   for joint in (body.MotorJoints(i) for i in range(motor_count)))
    virtual = tuple(_decode_joint_info(body.VirtualJoints(i), VirtualJointInfo)
                    for i in range(virtual_count))
    mechanisms = tuple(ParallelMechanismInfo(
        _text(mechanism.Name()),
        tuple(mechanism.MotorIndices(i) for i in range(mechanism.MotorIndicesLength())),
        tuple(mechanism.VirtualIndices(i) for i in range(mechanism.VirtualIndicesLength())),
    ) for mechanism in (body.ParallelMechanisms(i) for i in range(body.ParallelMechanismsLength())))
    info = _dto(body, BodyInfo, motor_joints=motors, virtual_joints=virtual,
                parallel_mechanisms=mechanisms,
                policies=tuple(_text(body.Policies(i)) for i in range(body.PoliciesLength())))
    for space, roster in ((JointSpace.MOTOR, motors), (JointSpace.VIRTUAL, virtual)):
        if info.supports_joint_space(space) and not roster:
            raise ValueError('BodyInfo supported joint space requires a roster')
        if any(joint.index != index for index, joint in enumerate(roster)):
            raise ValueError('BodyInfo roster indices must match vector order')
        names = {joint.name for joint in roster}
        if '' in names or len(names) != len(roster):
            raise ValueError('BodyInfo roster names must be nonempty and unique')
    return info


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
