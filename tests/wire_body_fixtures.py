"""Body wire fixtures constructed with generated schema bindings."""
import dataclasses
import importlib
import math

import flatbuffers
from locomotion_aorta import BodyCmd, BodyCmdAction, BodyImuLocation, BodySampleStatus, JointCmd


BODY_RUNTIME_ID = 11


def module(name):
    namespace = 'lowlevel.ee.' if name == 'EndEffectorCapability' else 'lowlevel.'
    return importlib.import_module(namespace + name)


def make_command(seed=0):
    return BodyCmd(tuple(JointCmd(i + seed + .125, -i - .25, i * .5, i + 1., .75)
                            for i in range(31)), action=BodyCmdAction.EXTERNAL,
                  session_id=42, sequence=7, input_state_id=123, input_state_ts_us=456,
                  ts_client_created_us=789, ts_client_send_us=901,
                  runtime_id=11, control_id=13)


def encode(command):
    builder = flatbuffers.Builder(1)
    builder.Finish(pack_command(command, builder))
    return bytes(builder.Output())


def pack_command(command, builder, header=0):
    m = module('BodyCmd')
    joint = module('JointCmd')
    m.BodyCmdStartJointsVector(builder, len(command.joints))
    for value in reversed(command.joints):
        joint.CreateJointCmd(builder, value.q, value.dq, value.tau, value.kp, value.kd)
    vector = builder.EndVector()
    m.BodyCmdStart(builder)
    m.BodyCmdAddAortaHeader(builder, header)
    m.BodyCmdAddJoints(builder, vector)
    previous = builder.forceDefaults
    builder.ForceDefaults(True)
    try:
        m.BodyCmdAddProtocolVersion(builder, command.protocol_version)
        m.BodyCmdAddSessionId(builder, command.session_id)
        m.BodyCmdAddSequence(builder, command.sequence)
        m.BodyCmdAddInputStateId(builder, command.input_state_id)
        m.BodyCmdAddInputStateTsUs(builder, command.input_state_ts_us)
        m.BodyCmdAddTsClientCreatedUs(builder, command.ts_client_created_us)
        m.BodyCmdAddTsClientSendUs(builder, command.ts_client_send_us)
        m.BodyCmdAddLayoutFingerprint(builder, command.layout_fingerprint)
        m.BodyCmdAddInferDurationUs(builder, command.infer_duration_us)
        m.BodyCmdAddJointSpace(builder, command.joint_space)
        m.BodyCmdAddAction(builder, command.action)
        quat = command.root_quat or (1., 0., 0., 0.)
        m.BodyCmdAddRootQuat(builder, module('RootQuatWxyz').CreateRootQuatWxyz(builder, *quat))
        m.BodyCmdAddRuntimeId(builder, command.runtime_id)
        m.BodyCmdAddControlId(builder, command.control_id)
        return m.BodyCmdEnd(builder)
    finally:
        builder.ForceDefaults(previous)


def reference_body_state(view):
    """Independent oracle using the generated FlatBuffers object API."""
    from locomotion_aorta import BodyImuState, BodyState, MotorJointState, VirtualJointState

    def values(obj, cls):
        return {field.name: getattr(obj, field.name.split('_')[0] + ''.join(
            part.capitalize() for part in field.name.split('_')[1:]))
                for field in dataclasses.fields(cls)}

    wire = module('BodyState').BodyStateT.InitFromObj(view)
    imus = []
    for imu in wire.imuStates or ():
        data = values(imu, BodyImuState)
        for name in ('quaternion', 'gyroscope', 'accelerometer', 'rpy', 'high_g_accelerometer'):
            data[name] = tuple(map(float, data[name]))
        imus.append(BodyImuState(**data))
    return BodyState(**{
        field.name: getattr(wire, field.name.split('_')[0] + ''.join(
            part.capitalize() for part in field.name.split('_')[1:]))
        for field in dataclasses.fields(BodyState)
        if field.name not in ('motor_joints', 'virtual_joints', 'imu_states')
    }, motor_joints=tuple(MotorJointState(**values(j, MotorJointState)) for j in wire.motorJoints),
       virtual_joints=tuple(VirtualJointState(**values(j, VirtualJointState)) for j in wire.virtualJoints),
       imu_states=tuple(imus))


def make_state(*, error_codes=None, runtime_id=None):
    m = module('BodyState')
    motor = module('MotorJointState').MotorJointStateT
    virtual = module('VirtualJointState').VirtualJointStateT
    imu = module('BodyImuState').BodyImuStateT
    errors = (0, 3, 8, 255, *range(4, 14), 0, 0, *range(16, 30), 0xfffffff9)
    if error_codes is not None:
        errors = error_codes
    motors = [motor(i, i + 1000, i + 2000, math.nan if i == 14 else i + .125,
                    -.25, -.75, code, 27, 39, 4800, BodySampleStatus.OK)
              for i, code in enumerate(errors)]
    zero = (0., 0., 0.)
    imus = [imu(101, 102, 103, 104, (1., 0., 0., 0.), (.1, .2, .3), (0., 0., 9.81),
                (-1., 2., 3.), zero, 28., location, BodySampleStatus.OK,
                BodySampleStatus.UNCONFIGURED)
            for location in (BodyImuLocation.HEAD, BodyImuLocation.TRUNK, BodyImuLocation.HIP)]
    state = m.BodyStateT(
        protocolVersion=4, stateId=91, tsStateRealUs=1_234_567, tsStatePubUs=1_234_890,
        runtimeId=BODY_RUNTIME_ID if runtime_id is None else runtime_id, tsHwBaseUs=1_200_000,
        imuStates=imus, motorJoints=motors,
        virtualJoints=[virtual(q=i + .125, dq=-.25, tauEst=-.75) for i in range(31)],
        virtualJointValidMask=((1 << 31) - 1) ^ (1 << 14),
    )
    builder = flatbuffers.Builder(1)
    builder.Finish(state.Pack(builder))
    data = bytes(builder.Output())
    return data, m.BodyState.GetRootAs(data)


def wire_body_info(fingerprint=1):
    body = module('BodyInfo').BodyInfoT(layoutFingerprint=fingerprint, supportedJointSpaces=3)
    limits = module('JointLimitsSpec').JointLimitsSpecT(
        supportedFields=31, validLimits=1, qMin=-.5, qMax=1.5)
    body.virtualJoints = [module('VirtualJointInfo').VirtualJointInfoT(
        index=i, name=f'j{i}', isMock=i == 14, limits=None if i == 14 else limits)
        for i in range(31)]
    body.motorJoints = [module('MotorJointInfo').MotorJointInfoT(
        index=idx, name=j.name, bus='can5', nodeId=j.index + 1, limits=limits)
        for idx, j in enumerate(j for j in body.virtualJoints if not j.isMock)]
    mechanism = module('ParallelMechanismInfo').ParallelMechanismInfoT(
        name='ankle', motorIndices=[4, 5], virtualIndices=[4, 5])
    body.parallelMechanisms = [mechanism]
    body.policies = ['', 'EXTERNAL']
    return body
