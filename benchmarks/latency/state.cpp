#include <array>
#include <chrono>
#include <limits>
#include <vector>
#include "body_state_generated.h"
#include "../../tools/production_topic_mock/protocol.h"

// Separate translation unit: flattened BFBS headers duplicate common types.
std::vector<uint8_t> MakeState(uint64_t sequence, uint64_t runtime) {
  const auto wall_us = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  using namespace production_mock;
  lowlevel::BodyStateT state;
  state.protocol_version = kBodyStateVersion;
  // This producer uses its own fixed synthetic startup R, never a command key.
  state.runtime_id = runtime;
  state.state_id = sequence;
  state.ts_state_real_us = state.ts_state_pub_us = state.ts_consumed_us = wall_us;
  state.aorta_header = std::make_unique<aorta::sys::AortaHeaderT>();
  state.aorta_header->sequence = sequence;
  state.aorta_header->publish_stamp_ns = wall_us * kNanosecondsPerMicrosecond;
  state.aorta_header->publisher_node = "sdk_ci_mock";
  for (size_t j = 0; j < kSlots; ++j) {
    const bool present = j != kUninstalledSlot;
    const float q = present ? static_cast<float>(sequence % 1024) * .0001f + j * .01f
                            : std::numeric_limits<float>::quiet_NaN();
    state.virtual_joints.emplace_back(q, .1f, .2f);
    if (!present) continue;
    state.virtual_joint_valid_mask |= uint64_t{1} << j;
    state.motor_joints.emplace_back(
        std::numeric_limits<int32_t>::min(), 0, 0, q, .1f, .2f,
        lowlevel::JointError_NONE, kMockMotorTemperatureC, kMockMosTemperatureC,
        kMockVoltage10mv, lowlevel::BodySampleStatus_OK);
  }
  const std::array<float, 4> quat{1, 0, 0, 0};
  const std::array<float, 3> zero{0, 0, 0}, accel{0, 0, 9.81f};
  for (const auto location : {lowlevel::BodyImuLocation_HIP, lowlevel::BodyImuLocation_TRUNK})
    state.imu_states.emplace_back(0, 0, wall_us, wall_us, quat, zero, accel, zero, zero,
                                  24.f, location, lowlevel::BodySampleStatus_OK,
                                  lowlevel::BodySampleStatus_UNCONFIGURED);
  flatbuffers::FlatBufferBuilder builder;
  builder.Finish(lowlevel::BodyState::Pack(builder, &state));
  return {builder.GetBufferPointer(), builder.GetBufferPointer() + builder.GetSize()};
}
