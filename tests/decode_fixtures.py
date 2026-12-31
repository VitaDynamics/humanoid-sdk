"""Public generated BodyState v4 fixtures, independent of selected decoding internals."""
import flatbuffers
from wire_body_fixtures import make_state, module


def state_object(*, applied=False):
    obj = module('BodyState').BodyStateT.InitFromObj(make_state()[1])
    obj.tsConsumedUs = 991
    if applied:
        obj.appliedPolicyId = 1
        obj.appliedSessionId = 781
        obj.appliedSequence = 992
        obj.tsFirstOutputUs = 131313
    return obj


def pack_state(obj):
    builder = flatbuffers.Builder(1)
    builder.Finish(obj.Pack(builder))
    return bytes(builder.Output())
