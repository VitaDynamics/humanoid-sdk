import importlib
import itertools
import unittest

import locomotion_aorta.transport as transport_module
from locomotion_aorta import (
    ControlOperation,
    ControlRequest,
)


_HIGH_BIT_LAYOUT_FINGERPRINT = (1 << 63) + 17
_MAX_UINT64 = (1 << 64) - 1
_TEST_CLIENT_ID = 9
_TEST_CONTROL_ID = 13
_TEST_RUNTIME_ID = 11


class AortaBindingContractTest(unittest.TestCase):
    def test_real_control_codec_preserves_high_bit_layout_fingerprint(self):
        import flatbuffers

        bindings = transport_module._load_aorta_bindings()
        fingerprints = (0, 1, _HIGH_BIT_LAYOUT_FINGERPRINT, _MAX_UINT64)
        cases = itertools.product(('EXTERNAL', 'HUMANOID_TELEOP'), ControlOperation, fingerprints)
        for action, operation, fingerprint in cases:
            control_id = 0 if operation == ControlOperation.PREPARE else _TEST_CONTROL_ID
            with self.subTest(action=action, operation=operation, fingerprint=fingerprint):
                request = ControlRequest(
                    request_id='layout-fp-request',
                    client_id=_TEST_CLIENT_ID,
                    operation=operation,
                    action_name=action,
                    control_id=control_id,
                    runtime_id=_TEST_RUNTIME_ID,
                    layout_fingerprint=fingerprint,
                )
                builder = flatbuffers.Builder(256)
                builder.Finish(transport_module._fill_control_request(bindings, request, builder, 0))
                view = bindings.control_request_module.ControlRequest.GetRootAs(builder.Output())
                self.assertEqual(view.ActionName(), action.encode())
                self.assertEqual(view.LayoutFingerprint(), fingerprint)
                self.assertEqual(view.RuntimeId(), _TEST_RUNTIME_ID)

    def test_real_control_codec_preserves_both_bound_actions_for_every_operation(self):
        import flatbuffers

        bindings = transport_module._load_aorta_bindings()
        for action in ('EXTERNAL', 'HUMANOID_TELEOP'):
            for operation in ControlOperation:
                with self.subTest(action=action, operation=operation):
                    request = ControlRequest(request_id='bound-request', client_id=9,
                                             operation=operation, action_name=action, control_id=13,
                                             runtime_id=11)
                    builder = flatbuffers.Builder(256)
                    builder.Finish(transport_module._fill_control_request(bindings, request, builder, 0))
                    view = bindings.control_request_module.ControlRequest.GetRootAs(builder.Output())
                    self.assertEqual(view.ActionName(), action.encode())
                    self.assertEqual(view.RequestId(), b'bound-request')
                    self.assertEqual(view.ClientId(), 9)
                    self.assertEqual(view.ControlId(), 13)
                    self.assertEqual(view.RuntimeId(), 11)
                    self.assertEqual(view.ProtocolVersion(), 5)
                    self.assertEqual(view.Operation(), list(ControlOperation).index(operation) + 1)

    def test_incompatible_control_frames_fail_at_decode(self):
        import flatbuffers
        from locomotion_aorta.types import PROTOCOL_VERSION

        for kind, decode in (('ControlAck', transport_module._decode_control_ack),
                             ('ControlStatus', transport_module._decode_control_status)):
            wire = importlib.import_module('locomotion_sdk.' + kind)
            message = getattr(wire, kind + 'T')(protocolVersion=PROTOCOL_VERSION - 1)
            builder = flatbuffers.Builder(1)
            builder.Finish(message.Pack(builder))
            view = getattr(wire, kind).GetRootAs(builder.Output())
            with self.subTest(kind=kind), self.assertRaisesRegex(ValueError, 'protocol_version'):
                decode(view)

    def test_control_encoder_uses_the_generated_message_contract(self) -> None:
        import flatbuffers

        bindings = transport_module._load_aorta_bindings()
        self.assertTrue(hasattr(bindings.aorta, "Node"))
        self.assertTrue(hasattr(bindings.aorta, "QoS"))

        request = ControlRequest(
            request_id="request-1",
            client_id=9,
            operation=ControlOperation.COMMIT,
            control_id=13,
            runtime_id=11,
        )
        builder = flatbuffers.Builder(256)
        root = transport_module._fill_control_request(
            bindings, request, builder, 0
        )
        builder.Finish(root)
        request_view = bindings.control_request_module.ControlRequest.GetRootAs(
            builder.Output()
        )
        self.assertEqual(request_view.ProtocolVersion(), 5)
        self.assertEqual(request_view.Operation(), 2)
        self.assertEqual(request_view.RequestId(), b"request-1")
        self.assertEqual(request_view.ClientId(), 9)
        self.assertEqual(request_view.ControlId(), 13)
        self.assertEqual(request_view.RuntimeId(), 11)

    def test_prepare_encodes_zero_duration_with_real_bindings(self) -> None:
        import flatbuffers

        bindings = transport_module._load_aorta_bindings()
        request = ControlRequest(
            request_id="request-unlimited",
            client_id=7,
            operation=ControlOperation.PREPARE,
            runtime_id=11,
        )
        builder = flatbuffers.Builder(256)
        root = transport_module._fill_control_request(bindings, request, builder, 0)
        builder.Finish(root)
        view = bindings.control_request_module.ControlRequest.GetRootAs(builder.Output())
        self.assertEqual(view.Operation(), 1)
        self.assertEqual(view.RequestId(), b"request-unlimited")
        self.assertEqual(view.ClientId(), 7)
        self.assertEqual(view.ControlId(), 0)
        self.assertEqual(view.RuntimeId(), 11)

    def test_body_timestamp_preserves_the_robot_microsecond_clock(self) -> None:
        import lowlevel.BodyState as module
        from wire_body_fixtures import make_state
        payload, _ = make_state()
        state = transport_module.decode_body_state(module.BodyState.GetRootAs(payload))
        self.assertEqual(state.ts_state_real_us, 1_234_567)
        self.assertEqual(len(state.motor_joints), 31)

class R3ControlIdentityBindingTest(unittest.TestCase):
    def test_actual_control_fill_rejects_invalid_numeric_and_runtime_before_encoding(self):
        import flatbuffers
        from dataclasses import replace
        bindings = transport_module._load_aorta_bindings()
        valid = ControlRequest(request_id='one', client_id=9,
                               operation=ControlOperation.COMMIT, control_id=13,
                               runtime_id=11)
        for changes in ({'client_id': True}, {'client_id': 0}, {'client_id': -1},
                        {'client_id': 1 << 64}, {'control_id': True},
                        {'control_id': 0}, {'control_id': 1 << 64},
                        {'runtime_id': None}, {'runtime_id': 0},
                        {'layout_fingerprint': True}, {'layout_fingerprint': False},
                        {'layout_fingerprint': -1}, {'layout_fingerprint': 1 << 64},
                        {'layout_fingerprint': None}, {'layout_fingerprint': '1'},
                        {'layout_fingerprint': 1.5}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                transport_module._fill_control_request(
                    bindings, replace(valid, **changes), flatbuffers.Builder(256), 0)
