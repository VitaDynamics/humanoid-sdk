"""Public 0.1.4 actual wire tests; no transport construction or robot connection."""
from dataclasses import replace
import unittest

from locomotion_aorta import (
    BodyCmd, JointCmd,
    BodyImuState, JointError, InvalidCommandError,
)
from locomotion_aorta._body_codec import decode_body_state
from locomotion_aorta.transport import _fill_body_cmd
from types import SimpleNamespace
import importlib
from locomotion_aorta.controller import _validate_command
from lowlevel.BodyState import BodyState as WireBodyState, BodyStateT
from lowlevel.MotorJointState import MotorJointState as WireJoint, MotorJointStateT
from lowlevel.VirtualJointState import VirtualJointStateT
from lowlevel.BodyImuState import BodyImuStateT
from lowlevel.BodyCmd import BodyCmd as WireBodyCmd
import flatbuffers


def encode_state(state):
    builder = flatbuffers.Builder(2048)
    builder.Finish(state.Pack(builder))
    return decode_body_state(WireBodyState.GetRootAs(builder.Output()))


class WbcTrackingBindingTest(unittest.TestCase):
    def test_disabled_trunk_without_state_does_not_discard_feedback(self):
        result = encode_state(BodyStateT(protocolVersion=4, runtimeId=11, motorJoints=[MotorJointStateT() for _ in range(30)],
                              virtualJoints=[VirtualJointStateT() for _ in range(31)],
                              imuStates=[BodyImuStateT(location=1, status=6, quaternion=(0.,)*4,
                                  gyroscope=(0.,)*3, accelerometer=(0.,)*3,
                                  rpy=(0.,)*3, highGAccelerometer=(0.,)*3)], stateId=2**63))
        self.assertEqual(result.state_id, 2**63)
        self.assertEqual((result.imu_states[0].location, result.imu_states[0].status), (1, 6))
        self.assertFalse(result.hip_attitude_valid)

    def test_real_binding_decodes_31_joints_clocks_error_and_applied(self):
        imus = [BodyImuStateT(location=location, status=1,
                    tsSampledUs=100+location, tsAcquiredHwUs=101+location,
                    tsIngestedUs=102+location, tsAssembledUs=103+location,
                    quaternion=[1.,0.,0.,0.], gyroscope=[1.,2.,3.],
                    accelerometer=[0.,0.,9.8], rpy=[0.,0.,0.], highGAccelerometer=[0.,0.,0.])
                for location in (1,0,2)]
        raw = BodyStateT(protocolVersion=4, runtimeId=11, stateId=2**64-1,
                tsStateRealUs=1234567890123456, tsStatePubUs=1234567890123500,
                tsConsumedUs=1234567890123490, imuStates=imus,
                tsHwBaseUs=100, virtualJoints=[VirtualJointStateT(q=i/4, dq=-i/2) for i in range(31)],
                motorJoints=[MotorJointStateT(dtAcquiredHwUs=10+i, dtIngestedUs=20+i,
                          dtAssembledUs=30+i, q=i/4, dq=-i/2, tauEst=i,
                          errorCode=JointError.TIMEOUT if i==7 else JointError.NONE) for i in range(31)],
                appliedSessionId=2**63, appliedSequence=2**64-1, tsFirstOutputUs=987654)
        result = encode_state(raw)
        self.assertEqual(WireJoint.SizeOf(), 36)
        self.assertEqual((result.state_id, result.applied_session_id, result.applied_sequence),
                         (2**64-1, 2**63, 2**64-1))
        self.assertEqual(result.ts_first_output_us, 987654)
        self.assertEqual(len(result.motor_joints), 31)
        self.assertEqual((result.motor_joints[30].q, result.motor_joints[30].dq), (7.5,-15.))
        self.assertEqual(result.motor_joints[7].error_code, JointError.TIMEOUT)
        self.assertEqual((result.motor_joints[7].dt_acquired_hw_us, result.motor_joints[7].dt_ingested_us,
                          result.motor_joints[7].dt_assembled_us), (17,27,37))
        self.assertEqual([i.location for i in result.imu_states], [1,0,2])
        self.assertEqual(result.imu_states[1].quaternion, (1.,0.,0.,0.))

    def test_real_binding_encodes_uint64_keys_and_input_reference(self):
        command = BodyCmd((JointCmd(q=.25),)*31, runtime_id=11, control_id=13, session_id=2**63, sequence=2**64-1,
                          input_state_id=2**64-1, input_state_ts_us=1234567890123456)
        _validate_command(command)
        builder = flatbuffers.Builder(1024)
        builder.Finish(_fill_body_cmd(SimpleNamespace(body_cmd_module=importlib.import_module('lowlevel.BodyCmd')), command, builder, 0))
        view = WireBodyCmd.GetRootAs(builder.Output())
        self.assertEqual((view.SessionId(), view.Sequence(), view.InputStateId()),
                         (2**63, 2**64-1, 2**64-1))
        self.assertEqual(view.InputStateTsUs(), command.input_state_ts_us)
        self.assertEqual(view.JointsLength(), 31)
        self.assertEqual(view.Joints(30).Q(), .25)
        self.assertFalse(hasattr(view, 'CmdId'))

    def test_invalid_command_rejected_before_transport(self):
        command = BodyCmd((JointCmd(),)*31, runtime_id=11, control_id=13)
        for bad in (replace(command, joints=()),
                    replace(command, joints=(JointCmd(q=float('nan')),)*31),
                    replace(command, action=255)):
            with self.subTest(bad=bad), self.assertRaises(InvalidCommandError):
                _validate_command(bad)
        # The generated encoder, rather than a new demo guard, bounds uint64.
        for value in (-1, 2**64):
            with self.subTest(value=value), self.assertRaises((ValueError, TypeError)):
                builder = flatbuffers.Builder(1024)
                _fill_body_cmd(SimpleNamespace(body_cmd_module=importlib.import_module('lowlevel.BodyCmd')),
                               replace(command, input_state_id=value), builder, 0)


if __name__ == '__main__':
    unittest.main()
