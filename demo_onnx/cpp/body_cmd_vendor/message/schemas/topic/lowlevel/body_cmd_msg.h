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
#include "body_cmd_generated.h"
#include "body_cmd_schema_meta.h"
// IWYU pragma: end_exports

namespace aorta {
template <typename T>
struct TypedPublishTraits;
}  // namespace aorta

namespace lowlevel {

struct AortaHeaderMsg;
struct AnkleAbCmdMsg;
struct AnklePrCmdMsg;
struct BodyCmdMsg;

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

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEPRCMDMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEPRCMDMSG_DEFINED 1
struct AnklePrCmdMsg {
  std::optional<::lowlevel::AnkleAxisCmd> pitch;
  std::optional<::lowlevel::AnkleAxisCmd> roll;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_ANKLEPRCMDMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYCMDMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYCMDMSG_DEFINED 1
struct BodyCmdMsg {
  std::optional<std::uint32_t> protocol_version;
  std::optional<std::uint64_t> session_id;
  std::optional<std::uint64_t> sequence;
  std::optional<std::uint64_t> input_state_id;
  std::optional<std::uint64_t> input_state_ts_real_us;
  std::optional<std::uint64_t> ts_client_created_us;
  std::optional<std::uint64_t> ts_client_send_us;
  std::optional<std::vector<::lowlevel::BodyJointCmd>> joints;
  std::optional<::lowlevel::BodyCmdAction> action;
  std::optional<::lowlevel::RootQuatWxyz> root_quat;
  std::optional<std::uint64_t> runtime_id;
  std::optional<std::uint64_t> control_id;
  std::optional<std::uint64_t> layout_fingerprint;
  std::optional<AnkleFootCmdPayloadMsg> left_ankle;
  std::optional<AnkleFootCmdPayloadMsg> right_ankle;
  std::optional<AnkleFootCmdPayloadMsg> waist;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_BODYCMDMSG_DEFINED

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

namespace typed_lowlevel_body_cmd {

inline flatbuffers::Offset<aorta::sys::AortaHeader> BuildAortaHeaderTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AortaHeaderMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::AnkleAbCmd> BuildAnkleAbCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnkleAbCmdMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::AnklePrCmd> BuildAnklePrCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::AnklePrCmdMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::BodyCmd> BuildBodyCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::BodyCmdMsg& msg,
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

inline flatbuffers::Offset<lowlevel::BodyCmd> BuildBodyCmdTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::BodyCmdMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  flatbuffers::Offset<flatbuffers::Vector<const ::lowlevel::BodyJointCmd *>> joints_offset;
  if (msg.joints.has_value()) {
    joints_offset = builder.CreateVectorOfStructs(msg.joints.value());
  }
  ::lowlevel::AnkleFootCmdPayload left_ankle_type_value = ::lowlevel::AnkleFootCmdPayload_NONE;
  flatbuffers::Offset<void> left_ankle_value_offset;
  if (msg.left_ankle.has_value()) {
    auto left_ankle_union = BuildAnkleFootCmdPayloadUnionTyped(builder, msg.left_ankle.value());
    left_ankle_type_value = left_ankle_union.first;
    left_ankle_value_offset = left_ankle_union.second;
  }
  ::lowlevel::AnkleFootCmdPayload right_ankle_type_value = ::lowlevel::AnkleFootCmdPayload_NONE;
  flatbuffers::Offset<void> right_ankle_value_offset;
  if (msg.right_ankle.has_value()) {
    auto right_ankle_union = BuildAnkleFootCmdPayloadUnionTyped(builder, msg.right_ankle.value());
    right_ankle_type_value = right_ankle_union.first;
    right_ankle_value_offset = right_ankle_union.second;
  }
  ::lowlevel::AnkleFootCmdPayload waist_type_value = ::lowlevel::AnkleFootCmdPayload_NONE;
  flatbuffers::Offset<void> waist_value_offset;
  if (msg.waist.has_value()) {
    auto waist_union = BuildAnkleFootCmdPayloadUnionTyped(builder, msg.waist.value());
    waist_type_value = waist_union.first;
    waist_value_offset = waist_union.second;
  }
  ::lowlevel::BodyCmdBuilder root_builder(builder);
  if (header.o != 0) {
    root_builder.add_aorta_header(header);
  }
  if (msg.protocol_version.has_value()) {
    root_builder.add_protocol_version(msg.protocol_version.value());
  }
  if (msg.session_id.has_value()) {
    root_builder.add_session_id(msg.session_id.value());
  }
  if (msg.sequence.has_value()) {
    root_builder.add_sequence(msg.sequence.value());
  }
  if (msg.input_state_id.has_value()) {
    root_builder.add_input_state_id(msg.input_state_id.value());
  }
  if (msg.input_state_ts_real_us.has_value()) {
    root_builder.add_input_state_ts_real_us(msg.input_state_ts_real_us.value());
  }
  if (msg.ts_client_created_us.has_value()) {
    root_builder.add_ts_client_created_us(msg.ts_client_created_us.value());
  }
  if (msg.ts_client_send_us.has_value()) {
    root_builder.add_ts_client_send_us(msg.ts_client_send_us.value());
  }
  if (joints_offset.o != 0) {
    root_builder.add_joints(joints_offset);
  }
  if (msg.action.has_value()) {
    root_builder.add_action(msg.action.value());
  }
  if (msg.root_quat.has_value()) {
    root_builder.add_root_quat(&msg.root_quat.value());
  }
  if (msg.runtime_id.has_value()) {
    root_builder.add_runtime_id(msg.runtime_id.value());
  }
  if (msg.control_id.has_value()) {
    root_builder.add_control_id(msg.control_id.value());
  }
  if (msg.layout_fingerprint.has_value()) {
    root_builder.add_layout_fingerprint(msg.layout_fingerprint.value());
  }
  if (left_ankle_type_value != ::lowlevel::AnkleFootCmdPayload_NONE) {
    root_builder.add_left_ankle_type(left_ankle_type_value);
  }
  if (left_ankle_value_offset.o != 0) {
    root_builder.add_left_ankle(left_ankle_value_offset);
  }
  if (right_ankle_type_value != ::lowlevel::AnkleFootCmdPayload_NONE) {
    root_builder.add_right_ankle_type(right_ankle_type_value);
  }
  if (right_ankle_value_offset.o != 0) {
    root_builder.add_right_ankle(right_ankle_value_offset);
  }
  if (waist_type_value != ::lowlevel::AnkleFootCmdPayload_NONE) {
    root_builder.add_waist_type(waist_type_value);
  }
  if (waist_value_offset.o != 0) {
    root_builder.add_waist(waist_value_offset);
  }
  return root_builder.Finish();
}

}  // namespace typed_lowlevel_body_cmd
}  // namespace detail

template <>
struct TypedPublishTraits<::lowlevel::BodyCmd> {
  using Msg = ::lowlevel::BodyCmdMsg;
  static constexpr bool kHasAortaHeader = true;

  static flatbuffers::Offset<lowlevel::BodyCmd> Build(
      flatbuffers::FlatBufferBuilder& builder,
      flatbuffers::Offset<aorta::sys::AortaHeader> header,
      const Msg& msg) {
    return detail::typed_lowlevel_body_cmd::BuildBodyCmdTyped(builder, msg, header);
  }
};

template <>
struct TypedSubscribeTraits<::lowlevel::BodyCmd> {
  static bool Verify(const uint8_t* data, std::size_t size) {
    if (data == nullptr || size == 0) {
      return false;
    }
    flatbuffers::Verifier verifier(data, size);
    return ::lowlevel::VerifyBodyCmdBuffer(verifier);
  }

  static const lowlevel::BodyCmd* GetRoot(const uint8_t* data) {
    if (data == nullptr) {
      return nullptr;
    }
    return ::lowlevel::GetBodyCmd(data);
  }
};

}  // namespace aorta
