#include "protocol.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <memory>
#include <stdexcept>

// BFBS --gen-all headers flatten shared types. Compile each codec separately,
// rather than including conflicting generated definitions in one translation
// unit.
#if defined(PRODUCTION_MOCK_REQUEST_CODEC)
#include "control_request_generated.h"
namespace production_mock {
const uint8_t kVirtualSpace = lowlevel::JointSpace_VIRTUAL;
const uint8_t kMotorSpace = lowlevel::JointSpace_MOTOR;

Request DecodeRequest(const std::vector<uint8_t>& bytes) {
  flatbuffers::Verifier verifier(bytes.data(), bytes.size());
  if (!locomotion_sdk::VerifyControlRequestBuffer(verifier))
    throw std::runtime_error("invalid ControlRequest FlatBuffer");
  const auto* r = locomotion_sdk::GetControlRequest(bytes.data());
  auto str = [](const flatbuffers::String* s) {
    // Structural errors belong to the verifier. Identity errors must reach
    // RequestControl's1002 reply, including absent/overlong identifiers.
    return s ? s->str() : std::string{};
  };
  return {r->protocol_version(),
          static_cast<int>(r->operation()),
          str(r->request_id()),
          str(r->action_name()), r->client_id(), r->control_id(),
          r->runtime_id(), r->layout_fingerprint(), static_cast<uint8_t>(r->joint_space())};
}
}  // namespace production_mock
#elif defined(PRODUCTION_MOCK_ACK_CODEC)
#include "control_ack_generated.h"
#include "wire_helpers.h"
namespace production_mock {
std::vector<uint8_t> EncodeAck(const Ack& r, uint64_t wall_ns,
                               uint64_t publication_id) {
  locomotion_sdk::ControlAckT ack;
  ack.protocol_version = kControlVersion;
  ack.joint_space = static_cast<decltype(ack.joint_space)>(r.joint_space);
  ack.operation = static_cast<decltype(ack.operation)>(r.operation);
  ack.request_id = r.request_id;
  ack.client_id = r.client_id;
  ack.control_id = r.control_id;
  ack.runtime_id = r.runtime;
  ack.accepted = r.accepted;
  ack.error_code = static_cast<decltype(ack.error_code)>(r.error);
  ack.reason = r.reason;
  ack.aorta_header = detail::MakeHeader<aorta::sys::AortaHeaderT>(
      publication_id, wall_ns, "production_topic_mock");
  return detail::Pack<locomotion_sdk::ControlAck>(ack);
}
}  // namespace production_mock
#elif defined(PRODUCTION_MOCK_STATUS_CODEC)
#include "control_status_generated.h"
#include "wire_helpers.h"
namespace production_mock {
std::vector<uint8_t> EncodeStatus(const Status& s, uint64_t now_ns,
                                  uint64_t wall_ns, uint64_t publication_id) {
  locomotion_sdk::ControlStatusT status;
  status.protocol_version = kControlVersion;
  status.active_joint_space = static_cast<decltype(status.active_joint_space)>(s.joint_space);
  status.status_seq = s.status_seq;
  status.current_action =
      (s.phase == 4 || s.phase == 5) ? "EXTERNAL" : "PASSIVE";
  status.action_phase = static_cast<decltype(status.action_phase)>(s.phase);
  status.client_id = s.client_id;
  status.control_id = s.control_id;
  status.runtime_id = s.runtime;
  status.generation = s.generation;
  status.last_accepted_cmd_id =
      s.accepted_sequence;
  status.reject_count = s.reject_count;
  status.last_reject_code =
      static_cast<decltype(status.last_reject_code)>(s.reject_code);
  status.last_valid_age_ms = s.last_valid_ns && now_ns >= s.last_valid_ns
                                 ? (now_ns - s.last_valid_ns) / 1000000
                                 : 0;
  status.timeout_hold = s.phase == 5;
  status.stamp_monotonic_ns = now_ns;
  status.aorta_header = detail::MakeHeader<aorta::sys::AortaHeaderT>(
      publication_id, wall_ns, "production_topic_mock");
  return detail::Pack<locomotion_sdk::ControlStatus>(status);
}
}  // namespace production_mock
#elif defined(PRODUCTION_MOCK_INFO_CODEC)
#include "get_robot_info_generated.h"
#include "wire_helpers.h"
namespace production_mock {
bool ValidInfoRequest(const std::vector<uint8_t>& bytes) {
  flatbuffers::Verifier verifier(bytes.data(), bytes.size());
  return aorta::services::humanoid_locomotion::VerifyGetRobotInfoRequestBuffer(
      verifier);
}
std::vector<uint8_t> EncodeInfo(uint64_t runtime,
                                const std::vector<uint8_t>& left_info,
                                const std::vector<uint8_t>& right_info) {
  static const std::array<const char*, kSlots> names{
      "left_hip_pitch_joint",
      "left_hip_roll_joint",
      "left_hip_yaw_joint",
      "left_knee_joint",
      "left_ankle_pitch_joint",
      "left_ankle_roll_joint",
      "right_hip_pitch_joint",
      "right_hip_roll_joint",
      "right_hip_yaw_joint",
      "right_knee_joint",
      "right_ankle_pitch_joint",
      "right_ankle_roll_joint",
      "waist_yaw_joint",
      "waist_pitch_joint",
      "waist_roll_joint",
      "left_shoulder_pitch_joint",
      "left_shoulder_roll_joint",
      "left_shoulder_yaw_joint",
      "left_elbow_joint",
      "left_wrist_roll_joint",
      "left_wrist_yaw_joint",
      "left_wrist_pitch_joint",
      "right_shoulder_pitch_joint",
      "right_shoulder_roll_joint",
      "right_shoulder_yaw_joint",
      "right_elbow_joint",
      "right_wrist_roll_joint",
      "right_wrist_yaw_joint",
      "right_wrist_pitch_joint",
      "neck_pitch_joint",
      "neck_yaw_joint"};
  lowlevel::RobotInfoT info;
  info.protocol_version = kRobotInfoVersion;
  info.body = std::make_unique<lowlevel::BodyInfoT>();
  info.body->layout_fingerprint = kMockLayoutFingerprint;
  info.body->supported_joint_spaces = kVirtualSpace | kMotorSpace;
  info.body->policies = {"", "EXTERNAL"};
  for (size_t j = 0; j < kSlots; ++j) {
    const bool present = j != kUninstalledSlot;
    auto joint = std::make_unique<lowlevel::VirtualJointInfoT>();
    joint->index = j;
    joint->name = names[j];
    joint->is_mock = !present;
    const auto fields = present ? kJointFields : 0;
    const lowlevel::JointLimitsSpec limits(
        fields, fields, kJointLimits.q_min, kJointLimits.q_max, kJointLimits.dq_min,
        kJointLimits.dq_max, kJointLimits.tau_min, kJointLimits.tau_max,
        kJointLimits.kp_min, kJointLimits.kp_max, kJointLimits.kd_min, kJointLimits.kd_max);
    joint->limits = std::make_unique<lowlevel::JointLimitsSpec>(limits);
    info.body->virtual_joints.push_back(std::move(joint));
    if (!present) continue;
    auto motor = std::make_unique<lowlevel::MotorJointInfoT>();
    motor->index = info.body->motor_joints.size();
    motor->name = names[j];
    motor->bus = "SYNTHETIC_NO_CAN";
    motor->node_id = j + 1;
    motor->limits = std::make_unique<lowlevel::JointLimitsSpec>(limits);
    info.body->motor_joints.push_back(std::move(motor));
  }
  const std::vector<uint8_t>* ee_info_bytes[2] = {&left_info, &right_info};
  for (int side = 1; side <= 2; ++side) {
    auto ee = std::make_unique<lowlevel::ee::EndEffectorCapabilityT>();
    ee->side = static_cast<lowlevel::ee::EndEffectorSide>(side);
    const auto& fixture = *ee_info_bytes[side - 1];
    if (fixture.empty()) {
      // No configured endpoint: honest absence — not ready, no Info, the
      // validated startup configuration marks it mock. Real failures keep
      // their reason instead of being relabeled as devices.
      ee->is_mock = true;
      ee->ready = false;
      ee->status = aorta::services::common::ServiceStatus_UNAVAILABLE;
      ee->reason = "synthetic endpoint not configured";
    } else {
      // Same startup fixture as the Info topic; later publication timestamps
      // may differ, while runtime/side/capabilities remain fixed.
      const auto checked = DecodeEEInfo(fixture);
      const auto* wire = flatbuffers::GetRoot<lowlevel::ee::EndEffectorInfo>(fixture.data());
      ee->info.reset(wire->UnPack());
      if (!ee->info || ee->info->runtime_id != runtime || checked.side != side ||
          ee->info->is_mock.size() != ee->info->axis_names.size())
        throw std::runtime_error("startup EE Info runtime/side/mock mismatch");
      ee->is_mock = [&] {
        for (const bool flag : ee->info->is_mock)
          if (!flag) return false;
        return true;
      }();
      ee->ready = !ee->is_mock;
      ee->status = ee->is_mock ? aorta::services::common::ServiceStatus_UNAVAILABLE
                               : aorta::services::common::ServiceStatus_SUCCESS;
      if (ee->is_mock) ee->reason = "synthetic mock endpoint unavailable";
    }
    info.end_effectors.push_back(std::move(ee));
  }
  aorta::services::humanoid_locomotion::GetRobotInfoResponseT reply;
  reply.status = aorta::services::common::ServiceStatus_SUCCESS;
  reply.runtime_id = runtime;
  reply.info = std::make_unique<lowlevel::RobotInfoT>(std::move(info));
  return detail::Pack<aorta::services::humanoid_locomotion::GetRobotInfoResponse>(reply);
}
}  // namespace production_mock
#else
namespace production_mock {
uint64_t NextApplyTick(uint64_t accepted_wall_ns, uint64_t period_ns) {
  if (!period_ns) throw std::invalid_argument("nonzero apply period required");
  const auto remainder = accepted_wall_ns % period_ns;
  const auto delta = remainder ? period_ns - remainder : 0;
  if (accepted_wall_ns > std::numeric_limits<uint64_t>::max() - delta)
    throw std::overflow_error("synthetic apply tick overflow");
  return accepted_wall_ns + delta;
}
Protocol::Protocol(uint64_t seed, uint64_t stream_timeout,
                   uint64_t prepare_timeout, int reject_operation,
                   uint64_t expected_layout_fingerprint)
    : runtime_id_(seed), generation_(seed),
      command_timeout_ns_(stream_timeout),
      prepare_timeout_ns_(prepare_timeout),
      reject_operation_(reject_operation),
      expected_layout_fingerprint_(expected_layout_fingerprint) {
  if (!seed || !stream_timeout || !prepare_timeout)
    throw std::invalid_argument("nonzero generation/timeouts required");
  output_.runtime = runtime_id_;
  status_.runtime = runtime_id_;
}
Ack Protocol::Reply(const Request& r, int error,
                    const std::string& reason) const {
  return {r.request_id, reason, r.operation, error, error == 0,
          error ? r.client_id : status_.client_id,
          error ? r.control_id : status_.control_id, runtime_id_,
          error ? r.joint_space : status_.joint_space};
}
void Protocol::Clear() {
  const auto seq = status_.status_seq + 1;
  const auto rejects = status_.reject_count;
  status_ = Status{};
  status_.runtime = runtime_id_;
  status_.status_seq = seq;
  status_.reject_count = rejects;
  has_pending_ = false;
  prepared_ns_ = 0;
  InvalidateApplied();
  InvalidateEE();
}
void Protocol::InvalidateApplied() {
  // Hold the last synthetic positions, while invalidating evidence of a
  // current command. Cancelling does not teleport the simulated joints.
  output_.session = output_.sequence = output_.first_output_us = 0;
  output_.applied_policy_id = 0;
  output_.applied_input_state_id = output_.applied_input_state_ts_us = 0;
  output_.applied_infer_duration_us = 0;
}
void Protocol::Watchdog(uint64_t now) {
  if (status_.phase == 2 && now - prepared_ns_ >= prepare_timeout_ns_) Clear();
  if (status_.phase == 4 &&
      now - status_.last_valid_ns >= command_timeout_ns_) {
    status_.phase = 5;
    ++status_.status_seq;
    has_pending_ = false;
    InvalidateApplied();
  }
}
Ack Protocol::RequestControl(const Request& r, uint64_t now) {
  Watchdog(now);
  if (r.version != kControlVersion) return Reply(r, 1001, "unsupported request version");
  if (r.runtime != runtime_id_) return Reply(r, 1005, "runtime mismatch");
  if (r.request_id.empty() || !r.client_id ||
      r.request_id.size() > 256 ||
      r.operation < 1 || r.operation > 3)
    return Reply(r, 1002, "invalid request identity/operation");
  if (r.action != "EXTERNAL")
    return Reply(r, 1003, "only EXTERNAL is simulated");
  if (expected_layout_fingerprint_ != 0 &&
      r.operation != kControlOpCancel &&
      r.layout_fingerprint != expected_layout_fingerprint_) {
    return Reply(r, kControlErrorLayoutMismatch,
                 "body layout fingerprint missing or different from startup");
  }
  if (r.operation == 1 && r.joint_space != kVirtualSpace &&
      r.joint_space != kMotorSpace)
    return Reply(r, kControlErrorUnsupportedJointSpace, "unsupported joint space");
  if (r.operation != kControlOpCancel && status_.client_id && r.joint_space != status_.joint_space)
    return Reply(r, kControlErrorUnsupportedJointSpace, "joint space differs from prepared session");
  if (r.operation == reject_operation_)
    return Reply(r, 1003, "scripted rejection");
  if (r.operation == 1) {
    if (status_.client_id) {
      if (r.client_id != status_.client_id) return Reply(r, 1008, "mock busy");
      if (r.request_id != status_.request_id)
        return Reply(r, 1004, "request conflict");
      return Reply(r, 0, "idempotent PREPARE");
    }
    if (r.control_id) return Reply(r, 1006, "PREPARE has existing control ID");
    if (generation_ == std::numeric_limits<uint64_t>::max())
      return Reply(r, 1009, "generation exhausted");
    status_.request_id = r.request_id;
    status_.client_id = r.client_id;
    status_.control_id = ++generation_;
    status_.phase = 2;
    status_.joint_space = r.joint_space;
    ++status_.status_seq;
    prepared_ns_ = now;
    return Reply(r, 0, "armed; no automatic running lease expiry");
  }
  if (r.operation == 3 && !status_.client_id)
    return Reply(r, 0, "already idle");
  if (status_.client_id != r.client_id)
    return Reply(r, 1005, "identity mismatch");
  if (status_.request_id != r.request_id)
    return Reply(r, 1004, "request conflict");
  if (!r.control_id || r.control_id != status_.control_id) return Reply(r, 1006, "control mismatch");
  if (r.operation == 3) {
    Ack ack = Reply(r, 0, "cancelled to PASSIVE");
    Clear();
    return ack;
  }
  if (status_.phase == 4 || status_.phase == 5)
    return Reply(r, 0, "idempotent COMMIT");
  if (status_.phase != 2) return Reply(r, 1007, "not armed");
  if (generation_ == std::numeric_limits<uint64_t>::max())
    return Reply(r, 1009, "generation exhausted");
  status_.generation = ++generation_;
  status_.phase = 4;
  status_.last_valid_ns = now;
  ++status_.status_seq;
  return Reply(r, 0, "EXTERNAL RUNNING");
}
bool Protocol::Accept(const Command& cmd, uint64_t now) {
  Watchdog(now);
  bool valid = (status_.phase == 4 || status_.phase == 5) &&
               cmd.runtime == runtime_id_ && cmd.control_id != 0 &&
               cmd.control_id == status_.control_id &&
               cmd.session == status_.generation &&
               cmd.sequence > status_.accepted_sequence && cmd.sequence &&
               cmd.input_state_ts_us && cmd.version == kBodyCmdVersion &&
               cmd.layout_fingerprint == expected_layout_fingerprint_ &&
               cmd.joint_space == status_.joint_space;
  for (size_t j = 0; j < kSlots && valid; ++j) {
    if (j == kUninstalledSlot) continue;
    valid = std::isfinite(cmd.q[j]) && std::isfinite(cmd.dq[j]) &&
            std::isfinite(cmd.tau[j]) && std::isfinite(cmd.kp[j]) &&
            std::isfinite(cmd.kd[j]) &&
            cmd.q[j] >= kJointLimits.q_min && cmd.q[j] <= kJointLimits.q_max &&
            cmd.dq[j] >= kJointLimits.dq_min && cmd.dq[j] <= kJointLimits.dq_max &&
            cmd.tau[j] >= kJointLimits.tau_min && cmd.tau[j] <= kJointLimits.tau_max &&
            cmd.kp[j] >= kJointLimits.kp_min && cmd.kp[j] <= kJointLimits.kp_max &&
            cmd.kd[j] >= kJointLimits.kd_min && cmd.kd[j] <= kJointLimits.kd_max;
  }
  if (!valid) {
    ++status_.reject_count;
    status_.reject_code =
        1;  // Synthetic body admission diagnostic, not ControlErrorCode.
    ++status_.status_seq;
    return false;
  }
  if (has_pending_) ++overwritten_;
  pending_ = cmd;
  has_pending_ = true;
  status_.accepted_sequence = cmd.sequence;
  status_.last_valid_ns = now;
  status_.phase = 4;
  status_.reject_code = 0;
  ++status_.status_seq;
  return true;
}
bool Protocol::Tick(uint64_t now, uint64_t wall_us) {
  Watchdog(now);
  if (!has_pending_ || status_.phase != 4) return false;
  output_.session = pending_.session;
  output_.sequence = pending_.sequence;
  output_.q = pending_.q;
  output_.first_output_us = wall_us;
  output_.applied_policy_id = kExternalPolicyId;
  output_.applied_input_state_id = pending_.input_state_id;
  output_.applied_input_state_ts_us = pending_.input_state_ts_us;
  output_.applied_infer_duration_us = pending_.infer_duration_us;
  has_pending_ = false;
  return true;
}

void Protocol::ConfigureEE(const EEInfo& info, const std::vector<float>& initial) {
  if (status_.phase != 0 || status_.client_id || info.side < 1 || info.side > 2 ||
      info.axes.empty() || info.axes.size() > 64 || initial.size() != info.axes.size() ||
      info.device_model < 1 || info.device_model > 3 || !info.layout_id)
    throw std::invalid_argument("invalid synthetic EE fixture or active owner");
  auto& endpoint = endpoints_[info.side - 1];
  if (endpoint.configured) throw std::invalid_argument("EE fixture is fixed at startup");
  for (size_t i = 0; i < initial.size(); ++i) {
    const auto& a = info.axes[i];
    if (!(a.valid_limits & 1) || !(a.state_fields & 1) || !std::isfinite(initial[i]) ||
        !std::isfinite(a.pos_min) || !std::isfinite(a.pos_max) ||
        initial[i] < a.pos_min || initial[i] > a.pos_max)
      throw std::invalid_argument("invalid synthetic measured position");
  }
  std::vector<std::pair<uint8_t, uint8_t>> seen;
  for (const auto& source : info.observation_sources) {
    const auto [stream, side] = source;
    if (!((stream == 1 && side == 0) || ((stream == 2 || stream == 3) && (side == 1 || side == 2))) ||
        std::find(seen.begin(), seen.end(), source) != seen.end())
      throw std::invalid_argument("invalid or duplicate synthetic observation source");
    seen.push_back(source);
  }
  endpoint.configured = true;
  endpoint.current_mode_axis_mask = 0;
  endpoint.last_current_cmd_ns = 0;
  endpoint.snapshot.info = info;
  endpoint.snapshot.position = initial;
  endpoint.snapshot.motor_state.assign(initial.size(), kEEAxisMotorStateIdle);
  endpoint.snapshot.motor_state_valid = true;
  endpoint.snapshot.association_source_type = 0;
  endpoint.snapshot.output_keys.resize(initial.size());
  endpoint.snapshot.output_key_valid.assign(initial.size(), false);
  endpoint.snapshot.runtime = runtime_id_;
}

bool Protocol::OwnedEE(uint64_t control_id) const {
  return (status_.phase == 4 || status_.phase == 5) && control_id &&
         control_id == status_.control_id;
}

void Protocol::InvalidateEE() {
  for (auto& endpoint : endpoints_) {
    endpoint.has_pending = false;
    endpoint.last_valid_ns = 0;
    endpoint.timed_out = false;
    endpoint.current_mode_axis_mask = 0;
    endpoint.last_current_cmd_ns = 0;
    auto& s = endpoint.snapshot;
    s.received_valid = s.accepted_valid = s.applied_valid = false;
    s.association_source_type = 0;
    std::fill(s.motor_state.begin(), s.motor_state.end(), kEEAxisMotorStateIdle);
    std::fill(s.output_key_valid.begin(), s.output_key_valid.end(), false);
    s.output_allowed = false;
    s.inhibit_reason = 1;
    s.received = s.accepted = s.applied = {};
    s.received_us = s.accepted_us = s.output_us = 0;
  }
}

bool Protocol::AcceptEE(const EECommand& cmd, uint64_t now, uint64_t wall_us) {
  Watchdog(now);  // EE traffic never refreshes Body's original watchdog.
  if (cmd.side < 1 || cmd.side > 2 || !endpoints_[cmd.side - 1].configured) return false;
  auto& e = endpoints_[cmd.side - 1];
  auto& s = e.snapshot;
  s.received = cmd.key;
  s.received_valid = true;
  s.received_us = wall_us;
  auto reject = [&](uint16_t reason) { ++s.reject_count; s.reject_code = reason; return false; };
  if (cmd.version != 2) return reject(8);
  if (cmd.runtime != runtime_id_) return reject(9);
  if (cmd.layout_id != s.info.layout_id) return reject(10);
  if (!OwnedEE(cmd.control_id) || cmd.key.session != status_.generation || !cmd.key.sequence)
    return reject(11);
  // Sequence spaces are per endpoint on receive, since independent topics may
  // arrive out of order. There is no endpoint session table or second owner.
  if (s.accepted_valid && cmd.key.sequence <= s.accepted.sequence) return false;
  const auto n = s.info.axes.size();
  if (cmd.command_flags & ~kEEControlled6AxisCurrent) return reject(12);
  const bool controlled = cmd.command_flags == kEEControlled6AxisCurrent;
  if (controlled && (s.info.device_model != kEEModelBrainCoRevo2 ||
                     !(s.info.capability_flags & kEEControlled6AxisCurrent) ||
                     n != kEERevo2AxisCount)) return reject(5);
  if (cmd.modes.size() != n || cmd.fields.size() != n ||
      cmd.observations.size() != s.info.observation_sources.size()) return reject(2);
  for (size_t i = 0; i < cmd.observations.size(); ++i) {
    const auto& o = cmd.observations[i];
    if (o.runtime != runtime_id_ || (o.validity & ~15) ||
        std::make_pair(o.stream, o.side) != s.info.observation_sources[i]) return reject(9);
    // Actual IDs/time/validity are preserved, not regenerated or made into a
    // time/permission gate. Reusing one actual sample is legal.
  }
  constexpr std::array<uint32_t, 5> bits{
      kEEFieldPos, kEEFieldVel, kEEFieldVelLimit, kEEFieldTau, kEEFieldCurrent};
  bool requested = false;
  bool has_current_axis = false;
  for (size_t i = 0; i < n; ++i) {
    const auto& a = s.info.axes[i];
    const auto mode = cmd.modes[i];
    const auto fields = cmd.fields[i];
    if (controlled && (mode != kEEModeCurrent || fields != kEEFieldCurrent))
      return reject(12);
    if (controlled && i == kEERevo2AuxAxis) {
      has_current_axis = requested = true;
      continue;
    }
    const bool valid_mode =
        mode == kEEModePosition || mode == kEEModePositionTorque ||
        mode == kEEModeCurrent;
    if (!valid_mode || !(a.modes & (1u << mode))) return reject(5);
    if ((fields & ~kEEKnownCommandFields) || (fields & ~a.command_fields))
      return reject(12);
    if (mode == kEEModeCurrent &&
        (!(fields & kEEFieldCurrent) || (fields & kEECurrentForbiddenFields)))
      return reject(12);
    if (mode == kEEModePosition && (fields & kEEPositionForbiddenFields))
      return reject(12);
    has_current_axis |= (mode == kEEModeCurrent);
    requested |= fields != 0;
  }
  if (!requested) return reject(12);
  for (size_t col = 0; col < bits.size(); ++col) {
    const auto bit = bits[col];
    if (cmd.columns[col].size() != n) return reject(2);
    for (size_t i = 0; i < cmd.columns[col].size(); ++i) {
      const auto v = cmd.columns[col][i];
      if (!std::isfinite(v)) return reject(3);
      if (!(cmd.fields[i] & bit)) continue;
      const auto& a = s.info.axes[i];
      if (!(a.valid_limits & bit)) return reject(4);
      const std::array<float, 5> minimum{a.pos_min,a.vel_min,0.f,a.tau_min,a.current_min};
      const std::array<float, 5> maximum{a.pos_max,a.vel_max,a.vel_limit_max,a.tau_max,a.current_max};
      if (!std::isfinite(minimum[col]) || !std::isfinite(maximum[col]) ||
          minimum[col] > maximum[col] ||
          (!controlled && (v < minimum[col] || v > maximum[col]))) return reject(4);
    }
  }
  if (e.has_pending) ++s.overwritten;
  e.pending = cmd;
  e.has_pending = true;
  e.last_valid_ns = now;
  if (has_current_axis) e.last_current_cmd_ns = now;
  e.timed_out = false;
  s.accepted = cmd.key;
  s.accepted_valid = true;
  s.accepted_us = wall_us;
  s.reject_code = 0;
  return true;
}

EESnapshot Protocol::SnapshotEE(uint8_t side, uint64_t now) {
  Watchdog(now);
  if (side < 1 || side > 2 || !endpoints_[side - 1].configured)
    throw std::invalid_argument("unconfigured synthetic endpoint");
  auto& e = endpoints_[side - 1];
  const bool current_active = e.current_mode_axis_mask != 0;
  const bool current_expired =
      current_active &&
      (!e.last_current_cmd_ns ||
       now - e.last_current_cmd_ns >= kEECurrentKeepaliveTimeoutNs);
  const bool position_expired =
      !current_active && e.last_valid_ns &&
      now - e.last_valid_ns >= command_timeout_ns_;
  if ((current_expired || position_expired) && !e.timed_out) {
    e.timed_out = true;
    e.has_pending = false;
    e.current_mode_axis_mask = 0;
    e.last_current_cmd_ns = 0;
    e.snapshot.applied_valid = false;
    e.snapshot.applied = {};
    e.snapshot.output_us = 0;
    e.snapshot.association_source_type = 0;
    std::fill(e.snapshot.motor_state.begin(), e.snapshot.motor_state.end(),
              kEEAxisMotorStateIdle);
    std::fill(e.snapshot.output_key_valid.begin(), e.snapshot.output_key_valid.end(), false);
    ++e.snapshot.timeouts;
  }
  auto result = e.snapshot;
  // Synthetic configured fixtures are ready; this is not hardware discovery.
  result.output_allowed = status_.phase == 4 || status_.phase == 5;
  result.inhibit_reason = result.output_allowed ? 0 : 1;
  return result;
}

size_t Protocol::TickEE(uint64_t now, uint64_t wall_us) {
  Watchdog(now);
  size_t applied = 0;
  for (size_t side = 1; side <= 2; ++side) {
    auto& e = endpoints_[side - 1];
    if (!e.configured) continue;
    const auto snapshot = SnapshotEE(static_cast<uint8_t>(side), now);
    if (!snapshot.output_allowed || !e.has_pending) continue;
    for (size_t i = 0; i < e.snapshot.position.size(); ++i) {
      const uint32_t fields = e.pending.fields[i];
      if (fields & kEEFieldPos) e.snapshot.position[i] = e.pending.columns[0][i];
      if (fields) {
        e.snapshot.output_keys[i] = e.pending.key;
        e.snapshot.output_key_valid[i] = true;
        if (e.pending.modes[i] == kEEModeCurrent) {
          e.current_mode_axis_mask |= (uint64_t{1} << i);
          e.snapshot.motor_state[i] = kEEAxisMotorStateRunning;
        } else {
          e.current_mode_axis_mask &= ~(uint64_t{1} << i);
          e.snapshot.motor_state[i] = kEEAxisMotorStateIdle;
        }
      }
    }
    if (e.current_mode_axis_mask == 0) e.last_current_cmd_ns = 0;
    e.snapshot.applied = e.pending.key;
    e.snapshot.applied_valid = true;
    e.snapshot.output_us = wall_us;
    e.snapshot.association_source_type = kEEAssociationSourceExternal;
    e.has_pending = false;
    ++applied;
  }
  return applied;
}

TouchReply Protocol::SetTouch(const TouchRequest& request, uint64_t now) {
  Watchdog(now);
  TouchReply reply;
  reply.runtime = request.runtime;  // Reply binding echoes even a rejected request.
  reply.side = request.side;
  if (request.side < 1 || request.side > 2 || !endpoints_[request.side - 1].configured) {
    reply.reason = 3;
    return reply;
  }
  auto& s = endpoints_[request.side - 1].snapshot;
  if (request.version != 2 || request.runtime != runtime_id_ ||
      request.layout_id != s.info.layout_id) reply.reason = 3;
  else if (!OwnedEE(request.control_id)) reply.reason = 2;
  else if (!s.info.touch_available) reply.reason = 1;
  else {
    s.touch_enabled = request.enabled;
    reply.success = true;
    reply.enabled = s.touch_enabled;
    reply.enabled_valid = true;
  }
  // No motion sequence reservation, pending output or heartbeat update.
  return reply;
}
}  // namespace production_mock
#endif
