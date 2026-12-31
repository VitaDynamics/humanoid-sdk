#!/usr/bin/env python3
"""Capture-only host comparison; no Aorta nodes, publishers, models or devices.

Use the same script/input with baseline and candidate installed/staged packages.
This is a benchmark, not a unit-test or a real-time acceptance result.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import platform
import time

import flatbuffers
from lowlevel.BodyImuState import BodyImuStateT
from lowlevel.BodyState import BodyStateT
from lowlevel.MotorJointState import MotorJointStateT
from lowlevel.VirtualJointState import VirtualJointStateT

from locomotion_aorta import (
    BODY_STATE_PROTOCOL_VERSION, BodyCmd, BodyImuLocation, BodySampleStatus, JointCmd,
    decode_body_state_arrays,
)
from locomotion_aorta.trace import Trace, _sdk, _trace_native
from locomotion_aorta.trace.reader import Reader


def measure(function, cycles):
    samples = []
    for index in range(cycles):
        # Give the single writer drain time outside the measured call. Queue
        # loss remains a failure, never an explanation for an apparently fast run.
        if index % 16 == 0:
            time.sleep(.01)
        began = time.perf_counter_ns()
        function()
        elapsed = time.perf_counter_ns() - began
        samples.append((elapsed + 999) // 1000)
    ordered = sorted(samples)
    def percentile(p):
        return ordered[math.ceil(len(ordered)*p/100)-1]
    return dict(samples_us=samples, p50_us=percentile(50), p95_us=percentile(95),
                p99_us=percentile(99), max_us=max(samples))


def inputs():
    motor_count = 30
    virtual_count = 31
    runtime_id = 11
    zero = (0., 0., 0.)
    imu = BodyImuStateT(
        quaternion=(1., 0., 0., 0.), gyroscope=zero,
        accelerometer=(0., 0., 9.81), rpy=zero, highGAccelerometer=zero,
        location=BodyImuLocation.HIP, status=BodySampleStatus.OK,
        highGStatus=BodySampleStatus.UNCONFIGURED,
    )
    wire_state = BodyStateT(
        protocolVersion=BODY_STATE_PROTOCOL_VERSION, stateId=17, runtimeId=runtime_id,
        motorJoints=[MotorJointStateT(q=.1, dq=.2, tauEst=.3,
                                     sampleStatus=BodySampleStatus.OK)] * motor_count,
        virtualJoints=[VirtualJointStateT(q=.1, dq=.2, tauEst=.3)] * virtual_count,
        virtualJointValidMask=(1 << virtual_count) - 1, imuStates=[imu],
    )
    builder = flatbuffers.Builder(1)
    builder.Finish(wire_state.Pack(builder))
    arrays = decode_body_state_arrays(bytes(builder.Output()))
    command = BodyCmd(tuple(JointCmd(.1, 0., 0., 20., 1.) for _ in range(virtual_count)),
                      runtime_id=runtime_id, control_id=13, session_id=2, sequence=3)
    return command, arrays.body_state(), arrays


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--label', required=True)
    parser.add_argument('--cycles', type=int, default=1024)
    args = parser.parse_args()
    if not 32 <= args.cycles <= 100000:
        parser.error('--cycles must be in [32, 100000]')
    args.output.mkdir(parents=True, exist_ok=False)
    command, state, arrays = inputs()
    results = {}
    for case in ('model_span', 'body_command', 'body_state', 'body_arrays'):
        path = args.output/(case+'.ftrace')
        with Trace(path, stages=('actor',)) as trace:
            if case == 'model_span':
                def call():
                    with trace.span('actor'):
                        pass
            elif case == 'body_command':
                def call():
                    trace.call('body_publish', lambda command: command, command)
            else:
                selected = state if case == 'body_state' else arrays
                def call():
                    trace.call('body_read', lambda: selected)
            for _ in range(32):
                call()
            results[case] = measure(call, args.cycles)
        reader = Reader(path)
        for _ in reader:
            pass
        results[case].update(capture_complete=reader.integrity.complete,
                             issues=reader.integrity.issues,
                             ledger=reader.integrity.run_end)
    report = dict(label=args.label, cycles=args.cycles, host=platform.platform(),
        python=platform.python_version(),
        source_sha256=hashlib.sha256(Path(_sdk.__file__).read_bytes()).hexdigest(),
        native_sha256=hashlib.sha256(Path(_trace_native.__file__).read_bytes()).hexdigest(),
        clock_quantization='elapsed endpoints rounded up to integer us',
        scope='Synthetic capture-only calls on a shared host; no hardware, control-loop or ARM acceptance. '
              'Reported percentiles are individual call durations, not differences of percentiles.',
        results=results)
    (args.output/'result.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({name: {k:v for k,v in data.items() if k not in ('samples_us', 'ledger')}
                      for name,data in results.items()}, indent=2))
    return 0 if all(r['capture_complete'] for r in results.values()) else 2


if __name__ == '__main__':
    raise SystemExit(main())
