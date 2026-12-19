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
#include "end_effector_state_generated.h"
#include "end_effector_state_schema_meta.h"
// IWYU pragma: end_exports

namespace aorta {
template <typename T>
struct TypedPublishTraits;
}  // namespace aorta

namespace lowlevel {
namespace ee {

struct AortaHeaderMsg;
struct EndEffectorStateMsg;
struct TouchRegionInfoMsg;

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_AORTAHEADERMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_AORTAHEADERMSG_DEFINED 1
struct AortaHeaderMsg {
  std::optional<std::uint64_t> publish_stamp_ns;
  std::optional<std::string> publisher_node;
  std::optional<std::uint64_t> sequence;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_AORTAHEADERMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_ENDEFFECTORSTATEMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_ENDEFFECTORSTATEMSG_DEFINED 1
struct EndEffectorStateMsg {
  std::optional<std::uint32_t> protocol_version;
  std::optional<std::uint64_t> runtime_id;
  std::optional<std::uint32_t> layout_id;
  std::optional<std::uint8_t> side;
  std::optional<std::uint64_t> state_id;
  std::optional<std::uint64_t> ts_state_real_us;
  std::optional<std::uint64_t> ts_state_pub_us;
  std::optional<std::uint64_t> ts_acquired_hw_us;
  std::optional<std::uint64_t> ts_ingested_us;
  std::optional<std::uint64_t> ts_assembled_us;
  std::optional<std::uint8_t> sample_status;
  std::optional<bool> ready;
  std::optional<bool> output_allowed;
  std::optional<std::uint8_t> inhibit_reason;
  std::optional<bool> touch_enabled;
  std::optional<std::uint8_t> status_valid_mask;
  std::optional<std::vector<::lowlevel::ee::AxisState>> axes;
  std::optional<std::vector<std::uint8_t>> motor_state;
  std::optional<std::uint64_t> applied_session_id;
  std::optional<std::uint64_t> applied_sequence;
  std::optional<std::uint64_t> ts_first_output_us;
  std::optional<bool> applied_key_valid;
  std::optional<std::uint8_t> association_source_type;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_ENDEFFECTORSTATEMSG_DEFINED

#ifndef AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_TOUCHREGIONINFOMSG_DEFINED
#define AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_TOUCHREGIONINFOMSG_DEFINED 1
struct TouchRegionInfoMsg {
  std::optional<std::uint16_t> region_id;
  std::optional<std::string> name;
  std::optional<std::string> frame;
  std::optional<std::uint16_t> sensor_type;
  std::optional<std::vector<std::uint32_t>> shape;
  std::optional<std::vector<std::string>> components;
  std::optional<std::uint8_t> dtype;
  std::optional<std::string> unit;
  std::optional<std::uint32_t> payload_offset;
  std::optional<std::uint32_t> payload_bytes;
  std::optional<std::uint16_t> encoding_version;
  std::optional<std::vector<float>> geometry;
  std::optional<bool> geometry_valid;
};
#endif  // AORTA_TYPED_WRAPPER_TABLE_MSG_LOWLEVEL_EE_TOUCHREGIONINFOMSG_DEFINED

}  // namespace ee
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

namespace typed_lowlevel_ee_end_effector_state {

inline flatbuffers::Offset<aorta::sys::AortaHeader> BuildAortaHeaderTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::ee::AortaHeaderMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::ee::EndEffectorState> BuildEndEffectorStateTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::ee::EndEffectorStateMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);
inline flatbuffers::Offset<lowlevel::ee::TouchRegionInfo> BuildTouchRegionInfoTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::ee::TouchRegionInfoMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header);

inline flatbuffers::Offset<aorta::sys::AortaHeader> BuildAortaHeaderTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::ee::AortaHeaderMsg& msg,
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

inline flatbuffers::Offset<lowlevel::ee::EndEffectorState> BuildEndEffectorStateTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::ee::EndEffectorStateMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  flatbuffers::Offset<flatbuffers::Vector<const ::lowlevel::ee::AxisState *>> axes_offset;
  if (msg.axes.has_value()) {
    axes_offset = builder.CreateVectorOfStructs(msg.axes.value());
  }
  flatbuffers::Offset<flatbuffers::Vector<std::uint8_t>> motor_state_offset;
  if (msg.motor_state.has_value()) {
    motor_state_offset = builder.CreateVector(msg.motor_state.value().data(), msg.motor_state.value().size());
  }
  ::lowlevel::ee::EndEffectorStateBuilder root_builder(builder);
  if (header.o != 0) {
    root_builder.add_aorta_header(header);
  }
  if (msg.protocol_version.has_value()) {
    root_builder.add_protocol_version(msg.protocol_version.value());
  }
  if (msg.runtime_id.has_value()) {
    root_builder.add_runtime_id(msg.runtime_id.value());
  }
  if (msg.layout_id.has_value()) {
    root_builder.add_layout_id(msg.layout_id.value());
  }
  if (msg.side.has_value()) {
    root_builder.add_side(msg.side.value());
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
  if (msg.ts_acquired_hw_us.has_value()) {
    root_builder.add_ts_acquired_hw_us(msg.ts_acquired_hw_us.value());
  }
  if (msg.ts_ingested_us.has_value()) {
    root_builder.add_ts_ingested_us(msg.ts_ingested_us.value());
  }
  if (msg.ts_assembled_us.has_value()) {
    root_builder.add_ts_assembled_us(msg.ts_assembled_us.value());
  }
  if (msg.sample_status.has_value()) {
    root_builder.add_sample_status(msg.sample_status.value());
  }
  if (msg.ready.has_value()) {
    root_builder.add_ready(msg.ready.value());
  }
  if (msg.output_allowed.has_value()) {
    root_builder.add_output_allowed(msg.output_allowed.value());
  }
  if (msg.inhibit_reason.has_value()) {
    root_builder.add_inhibit_reason(msg.inhibit_reason.value());
  }
  if (msg.touch_enabled.has_value()) {
    root_builder.add_touch_enabled(msg.touch_enabled.value());
  }
  if (msg.status_valid_mask.has_value()) {
    root_builder.add_status_valid_mask(msg.status_valid_mask.value());
  }
  if (axes_offset.o != 0) {
    root_builder.add_axes(axes_offset);
  }
  if (motor_state_offset.o != 0) {
    root_builder.add_motor_state(motor_state_offset);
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
  return root_builder.Finish();
}

inline flatbuffers::Offset<lowlevel::ee::TouchRegionInfo> BuildTouchRegionInfoTyped(
    flatbuffers::FlatBufferBuilder& builder,
    const ::lowlevel::ee::TouchRegionInfoMsg& msg,
    flatbuffers::Offset<aorta::sys::AortaHeader> header) {
  flatbuffers::Offset<flatbuffers::String> name_offset;
  if (msg.name.has_value()) {
    name_offset = builder.CreateString(msg.name.value());
  }
  flatbuffers::Offset<flatbuffers::String> frame_offset;
  if (msg.frame.has_value()) {
    frame_offset = builder.CreateString(msg.frame.value());
  }
  flatbuffers::Offset<flatbuffers::Vector<std::uint32_t>> shape_offset;
  if (msg.shape.has_value()) {
    shape_offset = builder.CreateVector(msg.shape.value().data(), msg.shape.value().size());
  }
  flatbuffers::Offset<flatbuffers::Vector<flatbuffers::Offset<flatbuffers::String>>> components_offset;
  if (msg.components.has_value()) {
    ::aorta::detail::ScratchVector<flatbuffers::Offset<flatbuffers::String>> offsets_scratch;
    auto& offsets = offsets_scratch.get();
    offsets.reserve(msg.components.value().size());
    for (const auto& item : msg.components.value()) {
      offsets.push_back(builder.CreateString(item));
    }
    components_offset = builder.CreateVector(offsets);
  }
  flatbuffers::Offset<flatbuffers::String> unit_offset;
  if (msg.unit.has_value()) {
    unit_offset = builder.CreateString(msg.unit.value());
  }
  flatbuffers::Offset<flatbuffers::Vector<float>> geometry_offset;
  if (msg.geometry.has_value()) {
    geometry_offset = builder.CreateVector(msg.geometry.value().data(), msg.geometry.value().size());
  }
  ::lowlevel::ee::TouchRegionInfoBuilder root_builder(builder);
  (void)header;
  if (msg.region_id.has_value()) {
    root_builder.add_region_id(msg.region_id.value());
  }
  if (name_offset.o != 0) {
    root_builder.add_name(name_offset);
  }
  if (frame_offset.o != 0) {
    root_builder.add_frame(frame_offset);
  }
  if (msg.sensor_type.has_value()) {
    root_builder.add_sensor_type(msg.sensor_type.value());
  }
  if (shape_offset.o != 0) {
    root_builder.add_shape(shape_offset);
  }
  if (components_offset.o != 0) {
    root_builder.add_components(components_offset);
  }
  if (msg.dtype.has_value()) {
    root_builder.add_dtype(msg.dtype.value());
  }
  if (unit_offset.o != 0) {
    root_builder.add_unit(unit_offset);
  }
  if (msg.payload_offset.has_value()) {
    root_builder.add_payload_offset(msg.payload_offset.value());
  }
  if (msg.payload_bytes.has_value()) {
    root_builder.add_payload_bytes(msg.payload_bytes.value());
  }
  if (msg.encoding_version.has_value()) {
    root_builder.add_encoding_version(msg.encoding_version.value());
  }
  if (geometry_offset.o != 0) {
    root_builder.add_geometry(geometry_offset);
  }
  if (msg.geometry_valid.has_value()) {
    root_builder.add_geometry_valid(msg.geometry_valid.value());
  }
  return root_builder.Finish();
}

}  // namespace typed_lowlevel_ee_end_effector_state
}  // namespace detail

template <>
struct TypedPublishTraits<::lowlevel::ee::EndEffectorState> {
  using Msg = ::lowlevel::ee::EndEffectorStateMsg;
  static constexpr bool kHasAortaHeader = true;

  static flatbuffers::Offset<lowlevel::ee::EndEffectorState> Build(
      flatbuffers::FlatBufferBuilder& builder,
      flatbuffers::Offset<aorta::sys::AortaHeader> header,
      const Msg& msg) {
    return detail::typed_lowlevel_ee_end_effector_state::BuildEndEffectorStateTyped(builder, msg, header);
  }
};

template <>
struct TypedSubscribeTraits<::lowlevel::ee::EndEffectorState> {
  static bool Verify(const uint8_t* data, std::size_t size) {
    if (data == nullptr || size == 0) {
      return false;
    }
    flatbuffers::Verifier verifier(data, size);
    return ::lowlevel::ee::VerifyEndEffectorStateBuffer(verifier);
  }

  static const lowlevel::ee::EndEffectorState* GetRoot(const uint8_t* data) {
    if (data == nullptr) {
      return nullptr;
    }
    return ::lowlevel::ee::GetEndEffectorState(data);
  }
};

}  // namespace aorta
