"""Opt-in keep-last feedback: no Python BodyState/ControlStatus RX callbacks."""
import struct
import math
import threading
import time
import uuid
from dataclasses import replace

from .controller import (ExternalController, ExternalControlTimeoutError,
                         ControllerClosedError, _close_handles, _deadline, _RuntimeBinding, _nonempty_text,
                         _uint64_nonzero, _valid_generation, _body_state_matches_roster)
from .controller import _retire_ee_handles, _close_ee_handles, _detach_ee_handles, _NO_TRACE_SPAN
from .body_types import BODY_STATE_PROTOCOL_VERSION
from .types import ControlStatus, PROTOCOL_VERSION
from .transport import _AortaTransport, BODY_STATE_TOPIC, CONTROL_STATUS_TOPIC
from .state_arrays import decode_body_state_arrays
from ._trace_context import copy_reference
from ._native_body_codec import decode_body_state_native, prepare_native_body_pull


def _matches_pull_candidate(candidate, runtime_id):
    version = PROTOCOL_VERSION if isinstance(candidate, ControlStatus) else BODY_STATE_PROTOCOL_VERSION
    return (candidate.protocol_version == version and _valid_generation(candidate.runtime_id)
            and candidate.runtime_id == runtime_id)


class PullTransport(_AortaTransport):
    """Use the pinned Aorta pull ring, preserving the callback transport API.

    Callbacks explicitly registered on this opt-in transport run on the polling
    caller. The original default transport retains asynchronous callbacks.

    native_body_rx is an optional cold mapping with slot_count (at least 2),
    whole-wire max_payload_bytes, max_slices and an explicit poll_interval_s.
    It selects the original Body ring only, not a new subscription. Contiguous
    borrowed input is supported; output allocation, multi-slice decoding and
    complete controller/callback strict shutdown remain separate obligations.
    """

    def __init__(self, *, node_name, group, publishers=True, native_body_rx=None):
        _nonempty_text(group, 'group')
        _nonempty_text(node_name, 'node_name')
        rx_limits = None
        if native_body_rx is not None:
            rx_limits = dict(native_body_rx)
            if set(rx_limits) != {'slot_count', 'max_payload_bytes',
                                  'max_slices', 'poll_interval_s'}:
                raise ValueError('native Body RX requires explicit slot_count/max_payload_bytes/max_slices/poll_interval_s')
            poll_s = rx_limits.pop('poll_interval_s')
            if (type(poll_s) not in (int, float) or not math.isfinite(poll_s)
                    or poll_s <= 0):
                raise ValueError('native Body RX requires an explicit positive finite poll_interval_s')
        super().__init__(node_name=node_name, group=group, _publishers=publishers)
        self._native_body_rx = None
        self._body_rx_closing = threading.Event()
        self._body_rx_poll_s = poll_s if rx_limits is not None else None
        self._pulls = {}
        self._callbacks = {CONTROL_STATUS_TOPIC: []}
        self._status = None
        self.status_decode_errors = 0
        self._latest_sample = None
        self._latest_state = None
        self._latest_body_state = None
        self._state_lock = threading.Lock()
        self._status_lock = threading.RLock()
        self._candidate_gate = None
        try:
            from aorta.options import SubscriberOptions
            for topic, qos in ((BODY_STATE_TOPIC, self._bindings.aorta.QoS.sensor_data()),
                               (CONTROL_STATUS_TOPIC, self._bindings.aorta.QoS.state_update())):
                sub = self.node.create_subscriber_pull(topic, depth=1, qos=qos,
                    options=SubscriberOptions(include_receive_timestamp=True))
                self._pulls[topic] = sub
                self.subscriptions.append(sub)
            if rx_limits is not None:
                self._native_body_rx = prepare_native_body_pull(
                    self._pulls[BODY_STATE_TOPIC], **rx_limits)
        except BaseException:
            self.close()
            raise

    def subscribe(self, topic, callback):
        if self._closed:
            raise RuntimeError('Aorta transport is closed')
        if topic == BODY_STATE_TOPIC:
            raise ValueError('use wait_state() for pull BodyState reception')
        if topic not in self._pulls:
            return super().subscribe(topic, callback)
        self._callbacks[topic].append(callback)
        return _PullRegistration(self, topic, callback)

    def poll_control_status(self, timeout=0):
        with self._status_lock:
            self._ensure_open()
            sub = self._pulls[CONTROL_STATUS_TOPIC]
            sample = sub.recv(timeout) if timeout else sub.try_recv()
            self._ensure_open()
            if sample is not None:
                _, convert, _ = self._subscriber_spec(CONTROL_STATUS_TOPIC)
                try:
                    status = convert(self._bindings.control_status_decoder(sample.payload))
                except (ValueError, TypeError, IndexError, AttributeError, struct.error):
                    # Match typed callbacks: retain the last good snapshot. Do
                    # not turn one incompatible phase/frame into CANCEL/PASSIVE.
                    self.status_decode_errors += 1
                    return self._status
                if self._accept_candidate(status, lambda: setattr(self, '_status', status)):
                    for callback in tuple(self._callbacks[CONTROL_STATUS_TOPIC]):
                        callback(status)
            return self._status

    @property
    def control_status(self):
        return self.poll_control_status()

    def wait_state(self, timeout=5.0):
        """Read the latest frame; wait only if no frame has ever been received.

        depth=1 collapses pending samples to the newest. With no pending sample,
        return the previous immutable snapshot with its original receipt clocks.
        timeout=0 is nonblocking. This API does not pace a control/policy loop:
        callers must maintain their configured rate and check state freshness.
        Core receive_stamp_ns is dequeue/assembly time, not network arrival.
        """
        with self._state_lock:
            return self._accept_state(self._receive_state(timeout), arrays=True)

    def _wait_body_state(self, timeout):
        with self._state_lock:
            return self._accept_state(self._receive_state(timeout), arrays=False)

    def _accept_candidate(self, candidate, commit):
        self._ensure_open()
        if self._candidate_gate is None:
            raise ValueError('Pull transport has no bound connection identity')
        return self._candidate_gate(candidate, commit)

    def _accept_state(self, received, *, arrays):
        """Commit only under the owning connection's existing identity gate."""
        candidate = received[0]
        provisional = (self._native_body_rx is not None
            and (self._latest_sample is None
                 or candidate is not self._latest_sample[0]))
        retired_raw = None
        try:
            # At most the new candidate and the previously accepted sample.
            for _ in range(2):
                cached = self._latest_state if arrays else self._latest_body_state
                if received is self._latest_sample and cached is not None:
                    state = cached
                else:
                    sample, wall, mono = received
                    native = self._native_body_rx is not None
                    payload = sample if native else sample.payload
                    if arrays:
                        decoded = (self._trace_recorder.decode(decode_body_state_arrays, payload, _stream=1)
                                   if self._trace_recorder is not None else decode_body_state_arrays(payload))
                        state = copy_reference(decoded, replace(decoded,
                            received_monotonic_ns=mono, received_realtime_ns=wall,
                            pull_context_receive_stamp_ns=(sample.receive_stamp_ns
                                if native else sample.context.receive_stamp_ns)))
                    else:
                        state = (self._trace_recorder.decode(decode_body_state_native, payload, _stream=1)
                                 if self._trace_recorder is not None else decode_body_state_native(payload))

                def commit():
                    nonlocal provisional, retired_raw
                    if received is not self._latest_sample:
                        retired_raw = self._latest_sample
                        self._latest_state = self._latest_body_state = None
                    self._latest_sample = received
                    if arrays:
                        self._latest_state = state
                    else:
                        self._latest_body_state = state
                    if self._native_body_rx is not None:
                        received[0]._mark_accepted()
                    if received[0] is candidate:
                        provisional = False

                cached_sample = received is self._latest_sample
                accepted = (self._trace_recorder.decode(self._accept_candidate, state, commit,
                            _stage='body_admission_gate', _stream=1) if self._trace_recorder is not None
                            else self._accept_candidate(state, commit))
                if accepted:
                    if self._trace_recorder is not None and not cached_sample:
                        self._trace_recorder.received('body', state)
                    return state
                if self._trace_recorder is not None:
                    self._trace_recorder.rejected("body", state)
                # Keep the true accepted raw and both original representations.
                if self._latest_sample is None or received is self._latest_sample:
                    raise ValueError('BodyState does not belong to the discovered runtime')
                received = self._latest_sample
            raise ValueError('BodyState does not belong to the discovered runtime')
        except BaseException as primary:
            if provisional:
                self._discard_native_candidate(candidate, primary)
            raise
        finally:
            # Drop replaced raw only AFTER the owning connection's gate exits.
            retired_raw = None

    def _discard_native_candidate(self, sample, primary=None):
        if self._native_body_rx is None or sample is None:
            return
        if self._latest_sample is not None and sample is self._latest_sample[0]:
            return
        try:
            rc = sample._discard()
            if rc:
                from aorta.errors import exception_for_code
                raise exception_for_code(rc, 'failed to release rejected Body candidate')
        except BaseException as cleanup:
            if primary is not None:
                raise primary from cleanup
            raise

    def _probe_native_body(self, deadline, *, nonblocking=False):
        self._ensure_open()
        if not nonblocking and time.monotonic() > deadline:
            raise TimeoutError('waiting for first body state')
        sample = None
        try:
            sample = self._native_body_rx.try_recv()
            self._ensure_open()
            if not nonblocking and time.monotonic() > deadline:
                raise TimeoutError('waiting for first body state')
        except BaseException as primary:
            self._discard_native_candidate(sample, primary)
            raise
        return sample

    def _receive_state(self, timeout):
        if self._trace_recorder is not None:
            return self._trace_recorder.decode(self._receive_state_observed, timeout,
                                               _stage='body_take', _stream=1)
        return self._receive_state_observed(timeout)

    def _receive_state_observed(self, timeout):
        nonblocking = type(timeout) in (int, float) and timeout == 0
        if nonblocking:
            deadline = time.monotonic()
        else:
            deadline = _deadline(timeout)
        self._ensure_open()
        native = self._native_body_rx is not None
        sub = self._native_body_rx if native else self._pulls[BODY_STATE_TOPIC]
        if native:
            sample = self._probe_native_body(deadline, nonblocking=nonblocking)
        else:
            sample = sub.try_recv()
            self._ensure_open()
        if sample is None:
            if self._latest_sample is not None:
                return self._latest_sample
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('waiting for first body state')
            if native:
                # No new worker/wake API: caller supplies the probe interval.
                # The same deadline covers ALL probes and waits; close wakes
                # the wait, and every probe remains outside the control lock.
                while sample is None:
                    self._ensure_open()
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('waiting for first body state')
                    self._body_rx_closing.wait(min(remaining, self._body_rx_poll_s))
                    self._ensure_open()
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('waiting for first body state')
                    sample = self._probe_native_body(deadline)
            else:
                sample = sub.recv(remaining)
        try:
            wall, mono = time.time_ns(), time.monotonic_ns()
            self._ensure_open()
        except BaseException as primary:
            self._discard_native_candidate(sample, primary)
            raise
        if sample is None:
            raise TimeoutError('waiting for body state')
        return sample, wall, mono

    def _ensure_open(self):
        if self._closed or self._body_rx_closing.is_set():
            raise ControllerClosedError('Aorta transport is closed')

    def close(self):
        reader = getattr(self, '_native_body_rx', None)
        if reader is not None:
            self._body_rx_closing.set()
            reader.stop()
            self._latest_sample = self._latest_state = self._latest_body_state = None
            from aorta.errors import exception_for_code
            rc = reader.close()
            if rc:
                # Keep this reader/Core/node alive for the outstanding sample.
                raise exception_for_code(rc, 'native Body pull is not drained')
        super().close()


class _PullRegistration:
    def __init__(self, transport, topic, callback):
        self.transport, self.topic, self.callback = transport, topic, callback
        self.closed = False

    def close(self):
        if not self.closed:
            self.closed = True
            self.transport._callbacks[self.topic].remove(self.callback)


class PullStateSource:
    """Read-only native-array feedback and ControlStatus snapshots; no publishers."""

    def __init__(self, *, group='default', node_name=None, _transport=None,
                 native_body_rx=None, trace_output=None, trace_compression="zstd", trace_stages=(), trace_recorder=None):
        if trace_recorder is not None:
            from .trace._sdk import _validate_options
            _validate_options(trace_output, trace_recorder, trace_stages)
        self._group = _nonempty_text(group, 'group')
        if node_name is not None:
            _nonempty_text(node_name, 'node_name')
        if _transport is not None and native_body_rx is not None:
            raise ValueError('native_body_rx config belongs to the constructed transport')
        self.transport = _transport if _transport is not None else PullTransport(
            node_name=node_name or 'body-pull-'+uuid.uuid4().hex,
            group=group, publishers=False, native_body_rx=native_body_rx)
        if isinstance(self.transport, PullTransport) and self.transport._candidate_gate is not None:
            raise ValueError('Pull transport already has a connection')
        self._trace = trace_recorder
        self._owns_trace = trace_recorder is None
        try:
            if trace_output is not None:
                from .trace import Trace
                self._trace = Trace(trace_output, compression=trace_compression, stages=trace_stages)
            if self._trace is not None and hasattr(self.transport, "_set_trace"):
                self.transport._set_trace(self._trace)
        except BaseException:
            for resource in (self.transport, self._trace if self._owns_trace else None):
                if resource is not None:
                    try:
                        resource.close()
                    except BaseException:
                        pass
            raise
        self._runtime_binding = _RuntimeBinding()
        self._end_effector_runtime_lock = threading.Lock()
        self._closed = False
        self._end_effector_clients = set()
        if isinstance(self.transport, PullTransport):
            self.transport._candidate_gate = self._commit_pull_candidate

    def _commit_pull_candidate(self, candidate, commit):
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
            if not _matches_pull_candidate(candidate, self._runtime_binding.runtime_id):
                return False
            commit()
            return True

    @property
    def group(self):
        return self._group

    @property
    def trace_health(self):
        return None if self._trace is None else self._trace.health()

    def trace_span(self, name, *, iteration_id=0, inference_id=0):
        if self._trace is None:
            return _NO_TRACE_SPAN
        return self._trace.span(name, iteration_id=iteration_id, inference_id=inference_id)

    def wait_state(self, timeout=5.0):
        if self._trace is not None:
            return self._trace.call('body_read', self._wait_state_observed, timeout)
        return self._wait_state_observed(timeout)

    def _wait_state_observed(self, timeout):
        state = self.transport.wait_state(timeout)
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
            if not _valid_generation(state.runtime_id) or state.runtime_id != self._runtime_binding.runtime_id:
                raise ValueError('BodyState does not belong to the discovered runtime')
            return state

    def get_robot_info(self, timeout=5.0):
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
            observed_runtime = self._runtime_binding.runtime_id
        reply = self.transport.get_robot_info(timeout)
        handles = []
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
            if (not self._runtime_binding.accept_discovery(reply, observed_runtime)
                    and self._runtime_binding.poisoned):
                handles = _retire_ee_handles(
                    self._end_effector_clients,
                    ValueError('robot runtime changed; create a new connection'))
        _close_handles(handles)
        if self._runtime_binding.poisoned:
            raise ValueError('robot runtime changed; create a new connection')
        if self._trace is not None:
            self._trace.discovery(reply)
        return reply

    def _ensure_runtime_locked(self):
        if self._closed:
            raise ControllerClosedError('body state source is closed')
        self.transport._ensure_open()
        if self._runtime_binding.poisoned:
            raise ValueError('robot runtime changed; create a new connection')

    @property
    def control_status(self):
        status = self.transport.control_status
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
            if status is None or not _valid_generation(status.runtime_id):
                return None
            return status if status.runtime_id == self._runtime_binding.runtime_id else None

    def _register_end_effector_client(self, client) -> None:
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
            self._end_effector_clients.add(client)

    def _close_end_effector_client(self, client):
        with self._end_effector_runtime_lock:
            return _detach_ee_handles(self._end_effector_clients, client)

    def _bind_end_effector_runtime(self, client, robot_runtime_id: int) -> bool:
        _uint64_nonzero(robot_runtime_id, 'robot_runtime_id')
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
            with client._condition:
                client._ensure_open()
                return self._runtime_binding.runtime_id == robot_runtime_id

    def close(self):
        with self._end_effector_runtime_lock:
            if self._closed:
                if getattr(self.transport, '_native_body_rx', None) is None:
                    return
                handles = []  # Explicit retry drains only; no repeated lifecycle.
            else:
                self._closed = True
                handles = _close_ee_handles(self._end_effector_clients)
        _close_handles(handles)
        try:
            self.transport.close()
        finally:
            if self._trace is not None and self._owns_trace:
                self._trace.close()

    def __enter__(self):
        with self._end_effector_runtime_lock:
            self._ensure_runtime_locked()
        return self

    def __exit__(self, *_exc):
        self.close()


class PullController(ExternalController):
    """Original session protocol with pull status pumping on the caller thread."""

    def __init__(self, *, group='default', node_name=None, client_id=None, _transport=None,
                 trace_output=None, trace_compression="zstd", trace_stages=(), trace_recorder=None):
        if trace_recorder is not None:
            from .trace._sdk import _validate_options
            _validate_options(trace_output, trace_recorder, trace_stages)
        _nonempty_text(group, 'group')
        node_name = node_name or 'locomotion-pull-'+uuid.uuid4().hex
        _nonempty_text(node_name, 'node_name')
        if client_id is not None:
            _uint64_nonzero(client_id, 'client_id')
        transport = _transport if _transport is not None else PullTransport(
            node_name=node_name, group=group)
        if isinstance(transport, PullTransport) and transport._candidate_gate is not None:
            raise ValueError('Pull transport already has a connection')
        super().__init__(group=group, node_name=node_name, client_id=client_id,
                         _transport=transport, _subscribe_body_state=False,
                         trace_output=trace_output, trace_compression=trace_compression,
                         trace_stages=trace_stages, trace_recorder=trace_recorder)
        if isinstance(transport, PullTransport):
            transport._candidate_gate = self._commit_pull_candidate

    def _commit_pull_candidate(self, candidate, commit):
        with self._condition:
            self._ensure_open()
            self.transport._ensure_open()
            if not _matches_pull_candidate(candidate, self._runtime_binding.runtime_id):
                return False
            if not isinstance(candidate, ControlStatus) and not _body_state_matches_roster(candidate, self._body_info):
                raise ValueError('BodyState joint counts differ from BodyInfo')
            commit()
            return True

    def wait_state(self, timeout=5.0):
        if self._trace is not None:
            return self._trace.call('body_read', self._wait_state_observed, timeout)
        return self._wait_state_observed(timeout)

    def _wait_state_observed(self, timeout):
        with self._condition:
            self._ensure_open()
        return self._read_pull_state('wait_state', timeout)

    def _read_pull_state(self, reader, timeout):
        state = getattr(self.transport, reader)(timeout)
        with self._condition:
            self._ensure_open()
            self.transport._ensure_open()
            if not _valid_generation(state.runtime_id) or state.runtime_id != self._runtime_binding.runtime_id:
                raise ValueError('BodyState does not belong to the discovered runtime')
            if not _body_state_matches_roster(state, self._body_info):
                raise ValueError('BodyState joint counts differ from BodyInfo')
            return state

    def wait_body_state(self, timeout=5.0):
        if self._trace is not None:
            return self._trace.call('body_read', self._wait_body_state_observed, timeout)
        return self._wait_body_state_observed(timeout)

    def _wait_body_state_observed(self, timeout):
        with self._condition:
            self._ensure_open()
        try:
            return self._read_pull_state('_wait_body_state', timeout)
        except TimeoutError as error:
            raise ExternalControlTimeoutError(str(error)) from error

    @property
    def status(self):
        # The original status property remains readable after close.
        if not self._closed:
            self.transport.poll_control_status()
        return super().status

    def _poll_status_if_open(self):
        with self._condition:
            self._ensure_open()
        self.transport.poll_control_status()

    def _reserve_command(self, *, for_body=False, expected_runtime_id=None):
        self._poll_status_if_open()
        return super()._reserve_command(for_body=for_body, expected_runtime_id=expected_runtime_id)

    def _reserve_end_effector_command(self, client, robot_runtime_id, prepare):
        self._poll_status_if_open()
        return super()._reserve_end_effector_command(
            client, robot_runtime_id, prepare
        )

    def _control_context(self):
        self._poll_status_if_open()
        return super()._control_context()

    def _end_effector_control_context(self, client, robot_runtime_id, operation):
        self._poll_status_if_open()
        return super()._end_effector_control_context(
            client, robot_runtime_id, operation
        )

    def _wait_for(self, value, deadline, timeout_message):
        while True:
            with self._condition:
                self._ensure_open()
            self.transport.poll_control_status()
            with self._condition:
                self._ensure_open()
                result = value()
                if result is not None:
                    return result
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ExternalControlTimeoutError(timeout_message)
                # The previous example's 50Hz polling cadence; protocol deadlines
                # and ACK notification remain the original controller's.
                self._condition.wait(min(remaining, .02))
