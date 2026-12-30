#include <array>
#include <memory>
#include <stdexcept>

#include "body_state_generated.h"
#include "protocol.h"

namespace production_mock {
std::vector<uint8_t> EncodeState(uint64_t id, const Output& output,
                                 uint64_t wall_us) {
  lowlevel::BodyStateT state;
  state.protocol_version = kBodyStateVersion;
  // This Mock's own startup/tick snapshot, never inferred from a nonzero key.
  state.runtime_id = output.runtime;
  state.applied_policy_id = output.applied_policy_id;
  state.applied_input_state_id = output.applied_input_state_id;
  state.applied_input_state_ts_us = output.applied_input_state_ts_us;
  state.applied_infer_duration_us = output.applied_infer_duration_us;
  state.ts_hw_base_us = wall_us;
  state.state_id = id;
  state.ts_state_real_us = state.ts_state_pub_us = state.ts_consumed_us =
      wall_us;
  state.applied_session_id = output.session;
  state.applied_sequence = output.sequence;
  state.ts_first_output_us = output.first_output_us;
  state.aorta_header = std::make_unique<aorta::sys::AortaHeaderT>();
  state.aorta_header->sequence = id;
  state.aorta_header->publish_stamp_ns = wall_us * kNanosecondsPerMicrosecond;
  state.aorta_header->publisher_node = "production_topic_mock";
  for (size_t j = 0; j < kSlots; ++j) {
    state.virtual_joints.emplace_back(output.q[j], 0.f, 0.f);
    if (j == kUninstalledSlot) continue;
    state.virtual_joint_valid_mask |= uint64_t{1} << j;
    state.motor_joints.emplace_back(
        0, 0, 0, output.q[j], 0.f, 0.f, lowlevel::JointError_NONE,
        kMockMotorTemperatureC, kMockMosTemperatureC, kMockVoltage10mv,
        lowlevel::BodySampleStatus_OK);
  }
  for (size_t j = 0; j < output.imu_q.size(); ++j) {
    const std::array<float, 3> zero{0, 0, 0}, acceleration{0, 0, 9.81f};
    state.imu_states.emplace_back(
        wall_us, wall_us, wall_us, wall_us, output.imu_q[j], zero, acceleration, zero,
        zero, 24.f, static_cast<lowlevel::BodyImuLocation>(j), lowlevel::BodySampleStatus_OK,
        lowlevel::BodySampleStatus_UNCONFIGURED);
  }
  flatbuffers::FlatBufferBuilder b;
  b.Finish(lowlevel::BodyState::Pack(b, &state));
  return {b.GetBufferPointer(), b.GetBufferPointer() + b.GetSize()};
}
void StampState(std::vector<uint8_t>& bytes, uint64_t wall_ns) {
  auto* state = lowlevel::GetMutableBodyState(bytes.data());
  if (!state->mutate_ts_state_pub_us(wall_ns / kNanosecondsPerMicrosecond) ||
      !state->mutable_aorta_header()->mutate_publish_stamp_ns(wall_ns))
    throw std::runtime_error("BodyState publication stamp is absent");
}
}  // namespace production_mock
