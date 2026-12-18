#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "aorta/array_view.h"
#include "aorta/typed_subscribe.h"
// IWYU pragma: begin_exports
#include "body_state_generated.h"
#include "body_state_schema_meta.h"
// IWYU pragma: end_exports

namespace aorta {
template <typename T>
struct TypedPublishTraits;
}  // namespace aorta

namespace lowlevel {

struct AortaHeaderMsg;
struct AnkleAbCmdMsg;
struct AnkleDualSpaceStateMsg;
struct AnklePrCmdMsg;
struct BodyImuSampleMsg;
struct BodyStateMsg;

#ifndef AORTA_TYPED_WRAPPER_UNION_MSG_LOWLEVEL_ANKLEFOOTCMDPAYLOADMSG_DEFINED
#define AORTA_TYPED_WRAPPER_UNION_MSG_LOWLEVEL_ANKLEFOOTCMDPAYLOADMSG_DEFINED 1
using AnkleFootCmdPayloadMsg = std::variant<
    std::monostate,
    std::shared_ptr<AnkleAbCmdMsg>,
    std::shared_ptr<AnklePrCmdMsg>>;
#endif  // AORTA_TYPED_WRAPPER_UNION_MSG_LOWLEVEL_ANKLEFOOTCMDPAYLOADMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_AORTAHEADERMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_AORTAHEADERMSG_DEFINED 1
struct AortaHeaderMsg {
  std::optional<std::uint64_t> publish_stamp_ns;
  std::optional<std::string> publisher_node;
  std::optional<std::uint64_t> sequence;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_AORTAHEADERMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEABCMDMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEABCMDMSG_DEFINED 1
struct AnkleAbCmdMsg {
  std::optional<::lowlevel::AnkleAxisCmd> a;
  std::optional<::lowlevel::AnkleAxisCmd> b;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEABCMDMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEDUALSPACESTATEMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEDUALSPACESTATEMSG_DEFINED 1
struct AnkleDualSpaceStateMsg {
  std::optional<float> theta_a;
  std::optional<float> theta_b;
  std::optional<float> dtheta_a;
  std::optional<float> dtheta_b;
  std::optional<float> tau_a;
  std::optional<float> tau_b;
  std::optional<bool> tau_a_valid;
  std::optional<bool> tau_b_valid;
  std::optional<std::uint64_t> ab_timestamp_us;
  std::optional<bool> ab_valid;
  std::optional<bool> ab_fresh;
  std::optional<float> pitch_q;
  std::optional<float> roll_q;
  std::optional<float> pitch_dq;
  std::optional<float> roll_dq;
  std::optional<float> pitch_tau;
  std::optional<float> roll_tau;
  std::optional<bool> tau_pr_valid;
  std::optional<std::uint64_t> pr_timestamp_us;
  std::optional<bool> pr_valid;
  std::optional<bool> pr_fresh;
  std::optional<::lowlevel::AnkleRequestedMode> requested_mode;
  std::optional<::lowlevel::AnkleControlState> effective_state;
  std::optional<float> u_des_a;
  std::optional<float> u_des_b;
  std::optional<float> du_des_a;
  std::optional<float> du_des_b;
  std::optional<float> kp_sent_a;
  std::optional<float> kp_sent_b;
  std::optional<float> kd_sent_a;
  std::optional<float> kd_sent_b;
  std::optional<float> tau_ff_sent_a;
  std::optional<float> tau_ff_sent_b;
  std::optional<float> reconstructed_cmd_tau_a;
  std::optional<float> reconstructed_cmd_tau_b;
  std::optional<bool> reconstructed_cmd_tau_valid;
  std::optional<bool> q_oob;
  std::optional<bool> velocity_guarded;
  std::optional<bool> torque_stop_guarded;
  std::optional<bool> residual_saturated;
  std::optional<bool> feedforward_saturated;
  std::optional<bool> total_tau_clamped;
  std::optional<bool> handover_continuity_unavailable;
  std::optional<bool> handover_truncated;
  std::optional<bool> execution_fault;
  std::optional<std::uint64_t> applied_session_id;
  std::optional<std::uint64_t> applied_sequence;
  std::optional<std::uint64_t> ts_first_output_us;
  std::optional<bool> applied_key_valid;
  std::optional<std::uint8_t> association_source_type;
  std::optional<double> dpitch_exec;
  std::optional<double> droll_exec;
  std::optional<double> handover_torque_delta_a;
  std::optional<double> handover_torque_delta_b;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEDUALSPACESTATEMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEPRCMDMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEPRCMDMSG_DEFINED 1
struct AnklePrCmdMsg {
  std::optional<::lowlevel::AnkleAxisCmd> pitch;
  std::optional<::lowlevel::AnkleAxisCmd> roll;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEPRCMDMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYIMUSAMPLEMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYIMUSAMPLEMSG_DEFINED 1
struct BodyImuSampleMsg {
  std::optional<std::uint64_t> ts_sampled_us;
  std::optional<std::uint64_t> ts_acquired_hw_us;
  std::optional<std::uint64_t> ts_ingested_us;
  std::optional<std::uint64_t> ts_assembled_us;
  std::optional<::lowlevel::BodyImuLocation> location;
  std::optional<::lowlevel::BodyImuState> state;
  std::optional<::lowlevel::BodySampleStatus> status;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYIMUSAMPLEMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYSTATEMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYSTATEMSG_DEFINED 1
struct BodyStateMsg {
  std::optional<std::uint32_t> protocol_version;
  std::optional<std::uint32_t> roster_version;
  std::optional<std::uint64_t> state_id;
  std::optional<std::uint64_t> ts_state_real_us;
  std::optional<std::uint64_t> ts_state_pub_us;
  std::optional<std::uint64_t> ts_consumed_us;
  std::optional<bool> attitude_valid;
  std::optional<std::vector<std::shared_ptr<BodyImuSampleMsg>>> imu_states;
  std::optional<std::vector<::lowlevel::BodyJointState>> joints;
  std::optional<std::uint64_t> applied_session_id;
  std::optional<std::uint64_t> applied_sequence;
  std::optional<std::uint64_t> ts_first_output_us;
  std::optional<std::uint64_t> runtime_id;
  std::optional<std::uint64_t> ts_control_us;
  std::optional<bool> applied_key_valid;
  std::optional<std::uint8_t> association_source_type;
  std::optional<std::vector<std::shared_ptr<AnkleDualSpaceStateMsg>>> ankles;
  std::optional<std::shared_ptr<AnkleDualSpaceStateMsg>> waist;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYSTATEMSG_DEFINED

}  // namespace lowlevel

namespace aorta {
namespace detail {

#ifndef AORTA_DETAIL_SCRATCH_VECTOR_DEFINED
#define AORTA_DETAIL_SCRATCH_VECTOR_DEFINED 1
template <typename T>
class ScratchVector {
 public:
  ScratchVector() : data_(Take()) { data_.clear(); }
  ~ScratchVector() { Pool().push_back(std::move(data_)); }
  std::vector<T>& get() { return data_; }

 private:
  static std::vector<T> Take() {
    auto& pool = Pool();
    if (pool.empty()) {
      return {};
    }
    auto out = std::move(pool.back());
    pool.pop_back();
    return out;
  }

  static std::vector<std::vector<T>>& Pool() {
    thread_local std::vector<std::vector<T>> pool;
    return pool;
  }

  std::vector<T> data_;
};
#endif  // AORTA_DETAIL_SCRATCH_VECTOR_DEFINED

namespace typed_lowlevel_body_state {

inline flatbuffers::Offset<aorta::sys::AortaHeader> BuildAortaHeaderTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AortaHeaderMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::AnkleAbCmd> BuildAnkleAbCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnkleAbCmdMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::AnkleDualSpaceState> BuildAnkleDualSpaceStateTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnkleDualSpaceStateMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::AnklePrCmd> BuildAnklePrCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnklePrCmdMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::BodyImuSample> BuildBodyImuSampleTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::BodyImuSampleMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::BodyState> BuildBodyStateTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::BodyStateMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);

inline std::pair<::lowlevel::AnkleFootCmdPayload, flatbuffers::Offset<void>> BuildAnkleFootCmdPayloadUnionTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnkleFootCmdPayloadMsg& msg);

inline std::pair<::lowlevel::AnkleFootCmdPayload, flatbuffers::Offset<void>> BuildAnkleFootCmdPayloadUnionTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnkleFootCmdPayloadMsg& msg) {
  if (std::holds_alternative<std::shared_ptr<::lowlevel::AnkleAbCmdMsg>>(msg)) {
    const auto& value = std::get<std::shared_ptr<::lowlevel::AnkleAbCmdMsg>>(msg);
    if (!value) {
      return std::make_pair(::lowlevel::AnkleFootCmdPayload_NONE, flatbuffers::Offset<void>());
    }
    auto offset = BuildAnkleAbCmdTyped(builder, *value, {});
    return std::make_pair(::lowlevel::AnkleFootCmdPayload_AnkleAbCmd, offset.Union());
  }
  if (std::holds_alternative<std::shared_ptr<::lowlevel::AnklePrCmdMsg>>(msg)) {
    const auto& value = std::get<std::shared_ptr<::lowlevel::AnklePrCmdMsg>>(msg);
    if (!value) {
      return std::make_pair(::lowlevel::AnkleFootCmdPayload_NONE, flatbuffers::Offset<void>());
    }
    auto offset = BuildAnklePrCmdTyped(builder, *value, {});
    return std::make_pair(::lowlevel::AnkleFootCmdPayload_AnklePrCmd, offset.Union());
  }
  return std::make_pair(::lowlevel::AnkleFootCmdPayload_NONE, flatbuffers::Offset<void>());
}

inline flatbuffers::Offset<aorta::sys::AortaHeader> BuildAortaHeaderTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AortaHeaderMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  flatbuffers::Offset<flatbuffers::String> publisher_node_offset;
  if (msg.publisher_node.has_value()) {
    publisher_node_offset = builder.CreateString(msg.publisher_node.value());
  }
  ::aorta::sys::AortaHeaderBuilder root_builder(builder);
  (void)header;
  if (msg.publish_stamp_ns.has_value()) {
    root_builder.add_publish_stamp_ns(msg.publish_stamp_ns.value());
  }
  if (publisher_node_offset.o != 0) {
    root_builder.add_publisher_node(publisher_node_offset);
  }
  if (msg.sequence.has_value()) {
    root_builder.add_sequence(msg.sequence.value());
  }
  return root_builder.Finish();
}

inline flatbuffers::Offset<lowlevel::AnkleAbCmd> BuildAnkleAbCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnkleAbCmdMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  ::lowlevel::AnkleAbCmdBuilder root_builder(builder);
  (void)header;
  if (msg.a.has_value()) {
    root_builder.add_a(&msg.a.value());
  }
  if (msg.b.has_value()) {
    root_builder.add_b(&msg.b.value());
  }
  return root_builder.Finish();
}

inline flatbuffers::Offset<lowlevel::AnkleDualSpaceState> BuildAnkleDualSpaceStateTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnkleDualSpaceStateMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  ::lowlevel::AnkleDualSpaceStateBuilder root_builder(builder);
  (void)header;
  if (msg.theta_a.has_value()) {
    root_builder.add_theta_a(msg.theta_a.value());
  }
  if (msg.theta_b.has_value()) {
    root_builder.add_theta_b(msg.theta_b.value());
  }
  if (msg.dtheta_a.has_value()) {
    root_builder.add_dtheta_a(msg.dtheta_a.value());
  }
  if (msg.dtheta_b.has_value()) {
    root_builder.add_dtheta_b(msg.dtheta_b.value());
  }
  if (msg.tau_a.has_value()) {
    root_builder.add_tau_a(msg.tau_a.value());
  }
  if (msg.tau_b.has_value()) {
    root_builder.add_tau_b(msg.tau_b.value());
  }
  if (msg.tau_a_valid.has_value()) {
    root_builder.add_tau_a_valid(msg.tau_a_valid.value());
  }
  if (msg.tau_b_valid.has_value()) {
    root_builder.add_tau_b_valid(msg.tau_b_valid.value());
  }
  if (msg.ab_timestamp_us.has_value()) {
    root_builder.add_ab_timestamp_us(msg.ab_timestamp_us.value());
  }
  if (msg.ab_valid.has_value()) {
    root_builder.add_ab_valid(msg.ab_valid.value());
  }
  if (msg.ab_fresh.has_value()) {
    root_builder.add_ab_fresh(msg.ab_fresh.value());
  }
  if (msg.pitch_q.has_value()) {
    root_builder.add_pitch_q(msg.pitch_q.value());
  }
  if (msg.roll_q.has_value()) {
    root_builder.add_roll_q(msg.roll_q.value());
  }
  if (msg.pitch_dq.has_value()) {
    root_builder.add_pitch_dq(msg.pitch_dq.value());
  }
  if (msg.roll_dq.has_value()) {
    root_builder.add_roll_dq(msg.roll_dq.value());
  }
  if (msg.pitch_tau.has_value()) {
    root_builder.add_pitch_tau(msg.pitch_tau.value());
  }
  if (msg.roll_tau.has_value()) {
    root_builder.add_roll_tau(msg.roll_tau.value());
  }
  if (msg.tau_pr_valid.has_value()) {
    root_builder.add_tau_pr_valid(msg.tau_pr_valid.value());
  }
  if (msg.pr_timestamp_us.has_value()) {
    root_builder.add_pr_timestamp_us(msg.pr_timestamp_us.value());
  }
  if (msg.pr_valid.has_value()) {
    root_builder.add_pr_valid(msg.pr_valid.value());
  }
  if (msg.pr_fresh.has_value()) {
    root_builder.add_pr_fresh(msg.pr_fresh.value());
  }
  if (msg.requested_mode.has_value()) {
    root_builder.add_requested_mode(msg.requested_mode.value());
  }
  if (msg.effective_state.has_value()) {
    root_builder.add_effective_state(msg.effective_state.value());
  }
  if (msg.u_des_a.has_value()) {
    root_builder.add_u_des_a(msg.u_des_a.value());
  }
  if (msg.u_des_b.has_value()) {
    root_builder.add_u_des_b(msg.u_des_b.value());
  }
  if (msg.du_des_a.has_value()) {
    root_builder.add_du_des_a(msg.du_des_a.value());
  }
  if (msg.du_des_b.has_value()) {
    root_builder.add_du_des_b(msg.du_des_b.value());
  }
  if (msg.kp_sent_a.has_value()) {
    root_builder.add_kp_sent_a(msg.kp_sent_a.value());
  }
  if (msg.kp_sent_b.has_value()) {
    root_builder.add_kp_sent_b(msg.kp_sent_b.value());
  }
  if (msg.kd_sent_a.has_value()) {
    root_builder.add_kd_sent_a(msg.kd_sent_a.value());
  }
  if (msg.kd_sent_b.has_value()) {
    root_builder.add_kd_sent_b(msg.kd_sent_b.value());
  }
  if (msg.tau_ff_sent_a.has_value()) {
    root_builder.add_tau_ff_sent_a(msg.tau_ff_sent_a.value());
  }
  if (msg.tau_ff_sent_b.has_value()) {
    root_builder.add_tau_ff_sent_b(msg.tau_ff_sent_b.value());
  }
  if (msg.reconstructed_cmd_tau_a.has_value()) {
    root_builder.add_reconstructed_cmd_tau_a(msg.reconstructed_cmd_tau_a.value());
  }
  if (msg.reconstructed_cmd_tau_b.has_value()) {
    root_builder.add_reconstructed_cmd_tau_b(msg.reconstructed_cmd_tau_b.value());
  }
  if (msg.reconstructed_cmd_tau_valid.has_value()) {
    root_builder.add_reconstructed_cmd_tau_valid(msg.reconstructed_cmd_tau_valid.value());
  }
  if (msg.q_oob.has_value()) {
    root_builder.add_q_oob(msg.q_oob.value());
  }
  if (msg.velocity_guarded.has_value()) {
    root_builder.add_velocity_guarded(msg.velocity_guarded.value());
  }
  if (msg.torque_stop_guarded.has_value()) {
    root_builder.add_torque_stop_guarded(msg.torque_stop_guarded.value());
  }
  if (msg.residual_saturated.has_value()) {
    root_builder.add_residual_saturated(msg.residual_saturated.value());
  }
  if (msg.feedforward_saturated.has_value()) {
    root_builder.add_feedforward_saturated(msg.feedforward_saturated.value());
  }
  if (msg.total_tau_clamped.has_value()) {
    root_builder.add_total_tau_clamped(msg.total_tau_clamped.value());
  }
  if (msg.handover_continuity_unavailable.has_value()) {
    root_builder.add_handover_continuity_unavailable(msg.handover_continuity_unavailable.value());
  }
  if (msg.handover_truncated.has_value()) {
    root_builder.add_handover_truncated(msg.handover_truncated.value());
  }
  if (msg.execution_fault.has_value()) {
    root_builder.add_execution_fault(msg.execution_fault.value());
  }
  if (msg.applied_session_id.has_value()) {
    root_builder.add_applied_session_id(msg.applied_session_id.value());
  }
  if (msg.applied_sequence.has_value()) {
    root_builder.add_applied_sequence(msg.applied_sequence.value());
  }
  if (msg.ts_first_output_us.has_value()) {
    root_builder.add_ts_first_output_us(msg.ts_first_output_us.value());
  }
  if (msg.applied_key_valid.has_value()) {
    root_builder.add_applied_key_valid(msg.applied_key_valid.value());
  }
  if (msg.association_source_type.has_value()) {
    root_builder.add_association_source_type(msg.association_source_type.value());
  }
  if (msg.dpitch_exec.has_value()) {
    root_builder.add_dpitch_exec(msg.dpitch_exec.value());
  }
  if (msg.droll_exec.has_value()) {
    root_builder.add_droll_exec(msg.droll_exec.value());
  }
  if (msg.handover_torque_delta_a.has_value()) {
    root_builder.add_handover_torque_delta_a(msg.handover_torque_delta_a.value());
  }
  if (msg.handover_torque_delta_b.has_value()) {
    root_builder.add_handover_torque_delta_b(msg.handover_torque_delta_b.value());
  }
  return root_builder.Finish();
}

inline flatbuffers::Offset<lowlevel::AnklePrCmd> BuildAnklePrCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnklePrCmdMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  ::lowlevel::AnklePrCmdBuilder root_builder(builder);
  (void)header;
  if (msg.pitch.has_value()) {
    root_builder.add_pitch(&msg.pitch.value());
  }
  if (msg.roll.has_value()) {
    root_builder.add_roll(&msg.roll.value());
  }
  return root_builder.Finish();
}

inline flatbuffers::Offset<lowlevel::BodyImuSample> BuildBodyImuSampleTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::BodyImuSampleMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  ::lowlevel::BodyImuSampleBuilder root_builder(builder);
  (void)header;
  if (msg.ts_sampled_us.has_value()) {
    root_builder.add_ts_sampled_us(msg.ts_sampled_us.value());
  }
  if (msg.ts_acquired_hw_us.has_value()) {
    root_builder.add_ts_acquired_hw_us(msg.ts_acquired_hw_us.value());
  }
  if (msg.ts_ingested_us.has_value()) {
    root_builder.add_ts_ingested_us(msg.ts_ingested_us.value());
  }
  if (msg.ts_assembled_us.has_value()) {
    root_builder.add_ts_assembled_us(msg.ts_assembled_us.value());
  }
  if (msg.location.has_value()) {
    root_builder.add_location(msg.location.value());
  }
  if (msg.state.has_value()) {
    root_builder.add_state(&msg.state.value());
  }
  if (msg.status.has_value()) {
    root_builder.add_status(msg.status.value());
  }
  return root_builder.Finish();
}

inline flatbuffers::Offset<lowlevel::BodyState> BuildBodyStateTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::BodyStateMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  flatbuffers::Offset<flatbuffers::Vector<flatbuffers::Offset<::lowlevel::BodyImuSample>>> imu_states_offset;
  if (msg.imu_states.has_value()) {
    ::aorta::detail::ScratchVector<flatbuffers::Offset<::lowlevel::BodyImuSample>> offsets_scratch;
    auto& offsets = offsets_scratch.get();
    offsets.reserve(msg.imu_states.value().size());
    for (const auto& item_ptr : msg.imu_states.value()) {
      if (!item_ptr) {
        continue;
      }
      offsets.push_back(BuildBodyImuSampleTyped(builder, *item_ptr, {}));
    }
    imu_states_offset = builder.CreateVector(offsets);
  }
  flatbuffers::Offset<flatbuffers::Vector<const ::lowlevel::BodyJointState *>> joints_offset;
  if (msg.joints.has_value()) {
    joints_offset = builder.CreateVectorOfStructs(msg.joints.value());
  }
  flatbuffers::Offset<flatbuffers::Vector<flatbuffers::Offset<::lowlevel::AnkleDualSpaceState>>> ankles_offset;
  if (msg.ankles.has_value()) {
    ::aorta::detail::ScratchVector<flatbuffers::Offset<::lowlevel::AnkleDualSpaceState>> offsets_scratch;
    auto& offsets = offsets_scratch.get();
    offsets.reserve(msg.ankles.value().size());
    for (const auto& item_ptr : msg.ankles.value()) {
      if (!item_ptr) {
        continue;
      }
      offsets.push_back(BuildAnkleDualSpaceStateTyped(builder, *item_ptr, {}));
    }
    ankles_offset = builder.CreateVector(offsets);
  }
  flatbuffers::Offset<::lowlevel::AnkleDualSpaceState> waist_offset;
  if (msg.waist.has_value()) {
    if (msg.waist.value()) {
      waist_offset = BuildAnkleDualSpaceStateTyped(builder, *msg.waist.value(), {});
    }
  }
  ::lowlevel::BodyStateBuilder root_builder(builder);
  if (header.o != 0) {
    root_builder.add_aorta_header(header);
  }
  if (msg.protocol_version.has_value()) {
    root_builder.add_protocol_version(msg.protocol_version.value());
  }
  if (msg.roster_version.has_value()) {
    root_builder.add_roster_version(msg.roster_version.value());
  }
  if (msg.state_id.has_value()) {
    root_builder.add_state_id(msg.state_id.value());
  }
  if (msg.ts_state_real_us.has_value()) {
    root_builder.add_ts_state_real_us(msg.ts_state_real_us.value());
  }
  if (msg.ts_state_pub_us.has_value()) {
    root_builder.add_ts_state_pub_us(msg.ts_state_pub_us.value());
  }
  if (msg.ts_consumed_us.has_value()) {
    root_builder.add_ts_consumed_us(msg.ts_consumed_us.value());
  }
  if (msg.attitude_valid.has_value()) {
    root_builder.add_attitude_valid(msg.attitude_valid.value());
  }
  if (imu_states_offset.o != 0) {
    root_builder.add_imu_states(imu_states_offset);
  }
  if (joints_offset.o != 0) {
    root_builder.add_joints(joints_offset);
  }
  if (msg.applied_session_id.has_value()) {
    root_builder.add_applied_session_id(msg.applied_session_id.value());
  }
  if (msg.applied_sequence.has_value()) {
    root_builder.add_applied_sequence(msg.applied_sequence.value());
  }
  if (msg.ts_first_output_us.has_value()) {
    root_builder.add_ts_first_output_us(msg.ts_first_output_us.value());
  }
  if (msg.runtime_id.has_value()) {
    root_builder.add_runtime_id(msg.runtime_id.value());
  }
  if (msg.ts_control_us.has_value()) {
    root_builder.add_ts_control_us(msg.ts_control_us.value());
  }
  if (msg.applied_key_valid.has_value()) {
    root_builder.add_applied_key_valid(msg.applied_key_valid.value());
  }
  if (msg.association_source_type.has_value()) {
    root_builder.add_association_source_type(msg.association_source_type.value());
  }
  if (ankles_offset.o != 0) {
    root_builder.add_ankles(ankles_offset);
  }
  if (waist_offset.o != 0) {
    root_builder.add_waist(waist_offset);
  }
  return root_builder.Finish();
}

}  // namespace typed_lowlevel_body_state
}  // namespace detail

template <>
struct TypedPublishTraits<::lowlevel::BodyState> {
  using Msg = ::lowlevel::BodyStateMsg;
  static constexpr bool kHasAortaHeader = true;

  static flatbuffers::Offset<lowlevel::BodyState> Build(
      flatbuffers::FlatBufferBuilder& builder,
      flatbuffers::Offset<aorta::sys::AortaHeader> header,
      const Msg& msg) {
    return detail::typed_lowlevel_body_state::BuildBodyStateTyped(builder, msg, header);
  }
};

template <>
struct TypedSubscribeTraits<::lowlevel::AnkleDualSpaceState> {
  static bool Verify(const uint8_t* data, std::size_t size) {
    if (data == nullptr || size == 0) {
      return false;
    }
    flatbuffers::Verifier verifier(data, size);
    return verifier.VerifyBuffer<lowlevel::AnkleDualSpaceState>(nullptr);
  }

  static const lowlevel::AnkleDualSpaceState* GetRoot(const uint8_t* data) {
    if (data == nullptr) {
      return nullptr;
    }
    return flatbuffers::GetRoot<lowlevel::AnkleDualSpaceState>(data);
  }
};

template <>
struct TypedSubscribeTraits<::lowlevel::BodyImuSample> {
  static bool Verify(const uint8_t* data, std::size_t size) {
    if (data == nullptr || size == 0) {
      return false;
    }
    flatbuffers::Verifier verifier(data, size);
    return verifier.VerifyBuffer<lowlevel::BodyImuSample>(nullptr);
  }

  static const lowlevel::BodyImuSample* GetRoot(const uint8_t* data) {
    if (data == nullptr) {
      return nullptr;
    }
    return flatbuffers::GetRoot<lowlevel::BodyImuSample>(data);
  }
};

template <>
struct TypedSubscribeTraits<::lowlevel::BodyState> {
  static bool Verify(const uint8_t* data, std::size_t size) {
    if (data == nullptr || size == 0) {
      return false;
    }
    flatbuffers::Verifier verifier(data, size);
    return ::lowlevel::VerifyBodyStateBuffer(verifier);
  }

  static const lowlevel::BodyState* GetRoot(const uint8_t* data) {
    if (data == nullptr) {
      return nullptr;
    }
    return ::lowlevel::GetBodyState(data);
  }
};

}  // namespace aorta
