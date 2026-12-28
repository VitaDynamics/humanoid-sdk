"""Synthetic typed fixtures using the public body and control contracts."""
from dataclasses import fields, replace
from types import SimpleNamespace

from locomotion_aorta import (
    BodyImuState, BodyInfo, BodySampleStatus, BodyState, EndEffectorCapability,
    GetRobotInfoResponse, JointLimitsSpec, MotorJointInfo, MotorJointState,
    RobotInfo, ServiceStatus, VirtualJointInfo, VirtualJointState,
)


def sample_motor(*, q=0.0, dq=0.0, body_index=0, populated=True):
    return MotorJointState(q=q, dq=dq)


def sample_imu(*, location=0, status=BodySampleStatus.OK):
    zero = (0., 0., 0.)
    return BodyImuState(0, 0, 0, 0, (1., 0., 0., 0.), zero, (0., 0., 9.81),
                        zero, zero, 0., location, status, BodySampleStatus.UNCONFIGURED)


def sample_state(state_id, motor_joints=None, *, joints=None, attitude_valid=False, **fields):
    motors = motor_joints if motor_joints is not None else joints
    assert motors is not None
    virtual = tuple(VirtualJointState(j.q, j.dq, j.tau_est) for j in motors)
    if attitude_valid and 'imu_states' not in fields:
        fields['imu_states'] = (sample_imu(),)
    fields.setdefault('virtual_joint_valid_mask', (1 << len(virtual)) - 1)
    return BodyState(state_id, tuple(motors), virtual, **fields)


def robot_info_reply(*, compact=False):
    limits = JointLimitsSpec(31, 31, -3., 3., -10., 10., -20., 20., 0., 200., 0., 10.)
    absent_limits = replace(limits, supported_fields=0, valid_limits=0)
    virtual = tuple(VirtualJointInfo(i, f'fake_joint_{i}', i == 14, absent_limits if i == 14 else limits)
                    for i in range(31))
    selected = (j for j in virtual if not compact or not j.is_mock)
    motors = tuple(MotorJointInfo(i, j.name, j.is_mock, 'fake-can', j.index + 1, j.limits)
                   for i, j in enumerate(selected))
    body = BodyInfo(1, 3, motors, virtual, policies=('', 'EXTERNAL'))
    endpoints = tuple(EndEffectorCapability(side, True, None, False,
                       ServiceStatus.UNAVAILABLE, 'no device') for side in (1, 2))
    return GetRobotInfoResponse(ServiceStatus.SUCCESS, RobotInfo(3, 0, body, endpoints), '', 11)



def named_roster(body, names, *, virtual_joints=None):
    virtual = body.virtual_joints if virtual_joints is None else virtual_joints
    assert len(names) == len(virtual)
    name_map = dict(zip(body.virtual_joint_names, names))
    return replace(body, virtual_joints=tuple(replace(j, name=n) for j, n in zip(virtual, names)),
                   motor_joints=tuple(replace(j, name=name_map[j.name]) for j in body.motor_joints))


def joint_with_limits(joint, **changes):
    return replace(joint, limits=replace(joint.limits, **changes))


def body_array_frame(state):
    """Array-shaped feedback for pull-based example tests."""
    return SimpleNamespace(**{field.name: getattr(state, field.name) for field in fields(state)},
                           motor_q=tuple(j.q for j in state.motor_joints),
                           motor_dq=tuple(j.dq for j in state.motor_joints),
                           q=tuple(j.q for j in state.virtual_joints),
                           dq=tuple(j.dq for j in state.virtual_joints),
                           virtual_q=tuple(j.q for j in state.virtual_joints),
                           virtual_dq=tuple(j.dq for j in state.virtual_joints),
                           hip_attitude_valid=state.hip_attitude_valid,
                           motor_error_code=tuple(j.error_code for j in state.motor_joints))
