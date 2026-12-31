#include <cassert>
#include <limits>
#include <memory>
#include <type_traits>
#include <utility>

#include "aorta_contract.h"
#include "control_request_generated.h"
#include "protocol.h"
using namespace production_mock;
static_assert(std::is_same_v<
              decltype(Request::version),
              decltype(std::declval<const locomotion_sdk::ControlRequest &>()
                           .protocol_version())>);
static_assert(std::is_same_v<
              decltype(Request::layout_fingerprint),
              decltype(std::declval<const locomotion_sdk::ControlRequest &>()
                           .layout_fingerprint())>);
int main() {
  aorta_contract::ValidateGroupLength(
      std::string(aorta_contract::MAX_GROUP_LEN, 'a'));
  bool overlong_rejected = false;
  try {
    aorta_contract::ValidateGroupLength(
        std::string(aorta_contract::MAX_GROUP_LEN + 1, 'a'));
  } catch (const std::invalid_argument &) {
    overlong_rejected = true;
  }
  assert(overlong_rejected);
  assert(NextApplyTick(2000001, 2000000) == 4000000);
  assert(NextApplyTick(4000000, 2000000) == 4000000);
  Protocol p(10, 100, 50);
  Request r{kControlVersion, 1, "req", "EXTERNAL", 7, 0, 10};
  auto nonempty_prepare = r;
  nonempty_prepare.control_id = 1;
  assert(p.RequestControl(nonempty_prepare, 998).error == 1006);
  assert(p.status().phase == 0);
  for (const uint32_t version : {uint32_t{5}, uint32_t{0x80000003},
                                 std::numeric_limits<uint32_t>::max()}) {
    locomotion_sdk::ControlRequestT wire;
    wire.protocol_version = version;
    wire.operation = locomotion_sdk::ControlOperation_PREPARE;
    wire.request_id = "version-check";
    wire.client_id = 7;
    wire.runtime_id = 10;
    wire.action_name = "EXTERNAL";
    flatbuffers::FlatBufferBuilder builder;
    builder.Finish(locomotion_sdk::ControlRequest::Pack(builder, &wire));
    const std::vector<uint8_t> bytes(
        builder.GetBufferPointer(),
        builder.GetBufferPointer() + builder.GetSize());
    const auto decoded = DecodeRequest(bytes);
    assert(decoded.version == version);
    if (version != kControlVersion) {
      assert(p.RequestControl(decoded, 999).error == 1001);
      assert(p.status().phase == 0);
    }
  }
  auto unsupported = r;
  unsupported.joint_space = 0;
  assert(p.RequestControl(unsupported, 999).error == kControlErrorUnsupportedJointSpace);
  auto prep = p.RequestControl(r, 1000);
  assert(prep.accepted && prep.control_id != 0 && prep.runtime == 10);
  assert(prep.joint_space == lowlevel::JointSpace_VIRTUAL);
  auto foreign_runtime = r;
  foreign_runtime.runtime = 11;
  assert(p.RequestControl(foreign_runtime, 1000).error == 1005);
  assert(p.status().phase == 2 && p.status().control_id == prep.control_id);
  assert(p.status().phase == 2);
  auto duplicate = p.RequestControl(r, 1001);
  assert(duplicate.control_id == prep.control_id);
  auto other = r;
  other.client_id = 8;
  assert(p.RequestControl(other, 1002).error == 1008);
  other = r;
  other.request_id = "other";
  assert(p.RequestControl(other, 1002).error == 1004);
  r.operation = 2;
  r.control_id = prep.control_id + 1;
  assert(p.RequestControl(r, 1003).error == 1006);
  r.control_id = prep.control_id;
  assert(p.RequestControl(r, 1004).accepted);
  auto generation = p.status().generation;
  assert(generation && p.status().phase == 4);
  assert(p.RequestControl(r, 1005).accepted &&
         p.status().generation == generation);
  Command cmd;
  cmd.session = generation;
  cmd.runtime = 10; cmd.control_id = prep.control_id;
  cmd.sequence = 1;
  cmd.input_state_ts_us = 1;
  cmd.kp.fill(1);
  cmd.kd.fill(1);
  auto wrong_body = cmd;
  wrong_body.version = kBodyCmdVersion - 1;
  assert(!p.Accept(wrong_body, 1009));
  wrong_body = cmd;
  wrong_body.layout_fingerprint = 0;
  assert(!p.Accept(wrong_body, 1009));
  wrong_body = cmd;
  wrong_body.joint_space = lowlevel::JointSpace_MOTOR;
  assert(!p.Accept(wrong_body, 1009));
  wrong_body = cmd;
  wrong_body.runtime = 11;
  assert(!p.Accept(wrong_body, 1009));
  wrong_body = cmd;
  wrong_body.control_id = prep.control_id + 1;
  assert(!p.Accept(wrong_body, 1009));
  assert(p.status().accepted_sequence == 0);
  assert(p.Accept(cmd, 1010));
  assert(!p.Accept(cmd, 1011));
  assert(p.Tick(1012, 2000));
  assert(p.output().sequence == 1 && p.output().first_output_us == 2000);
  assert(!p.Tick(1013, 2001));
  cmd.sequence = 2;
  cmd.q[0] = std::numeric_limits<float>::quiet_NaN();
  assert(!p.Accept(cmd, 1020));
  cmd.q[0] = 0;
  cmd.session = 0;
  assert(!p.Accept(cmd, 1021));
  cmd.session = generation;
  assert(p.Accept(cmd, 1022));
  cmd.sequence = 3;
  assert(p.Accept(cmd, 1023));
  assert(p.overwritten() == 1);
  assert(p.Tick(1024, 2002));
  assert(p.output().sequence == 3);
  p.Watchdog(1123);
  assert(p.status().phase == 5);
  assert(p.output().session == 0 && p.output().sequence == 0 &&
         p.output().first_output_us == 0);
  cmd.sequence = 4;
  assert(p.Accept(cmd, 1124) && p.status().phase == 4);
  r.operation = 3;
  assert(p.RequestControl(r, 1125).accepted);
  assert(p.status().phase == 0);
  assert(p.status().runtime == 10 && p.output().runtime == 10);
  assert(p.output().session == 0 && p.output().sequence == 0 &&
         p.output().first_output_us == 0);
  assert(!p.Tick(1126, 2003));
  assert(!p.Accept(cmd, 1127));
  assert(p.RequestControl(r, 1128).accepted);
  r.operation = 1;
  r.control_id = 0;
  r.version = 1;
  assert(p.RequestControl(r, 1130).error == 1001);
  r.version = kControlVersion;
  r.action = "OTHER";
  assert(p.RequestControl(r, 1131).error == 1003);
  r.action = "EXTERNAL";
  assert(p.RequestControl(r, 1140).accepted);
  p.Watchdog(1190);
  assert(p.status().phase == 0);
  Protocol rejected(20, 100, 50, 1);
  auto rejected_request = r; rejected_request.runtime = 20;
  assert(!rejected.RequestControl(rejected_request, 1200).accepted);
  Protocol exhausted(std::numeric_limits<uint64_t>::max(), 100, 50);
  auto exhausted_request = r; exhausted_request.runtime = std::numeric_limits<uint64_t>::max();
  assert(exhausted.RequestControl(exhausted_request, 1200).error == 1009);
  Protocol limits(50, 1000, 1000);
  Request lr{kControlVersion, 1, "limits", "EXTERNAL", 7, 0, 50};
  auto la = limits.RequestControl(lr, 1000);
  assert(la.accepted);
  lr.operation = 2;
  lr.control_id = la.control_id;
  assert(limits.RequestControl(lr, 1001).accepted);
  Command lc;
  lc.runtime = 50; lc.control_id = la.control_id;
  lc.session = limits.status().generation;
  lc.sequence = 1;
  lc.input_state_ts_us = 1;
  lc.dq[0] = kJointLimits.dq_max;
  lc.tau[0] = kJointLimits.tau_min;
  assert(limits.Accept(lc, 1002));
  ++lc.sequence;
  lc.dq[0] = kJointLimits.dq_min;
  lc.tau[0] = kJointLimits.tau_max;
  assert(limits.Accept(lc, 1003));
  ++lc.sequence;
  lc.dq[0] = kJointLimits.dq_max + 1;
  assert(!limits.Accept(lc, 1004));
  lc.dq[0] = kJointLimits.dq_min - 1;
  assert(!limits.Accept(lc, 1005));
  lc.dq[0] = 0;
  lc.tau[0] = kJointLimits.tau_max + 1;
  assert(!limits.Accept(lc, 1006));
  lc.tau[0] = kJointLimits.tau_min - 1;
  assert(!limits.Accept(lc, 1007));

  // EE and typed touch borrow the original Body owner, not a second session.
  Protocol shared(100, 100, 50);
  EEInfo hand;
  hand.side = 1; hand.device_model = 1; hand.layout_id = 7;
  hand.touch_available = true;
  EEAxis axis;
  axis.modes = (1u << 1) | (1u << 2);
  axis.command_fields = 1 | 4 | 8 | 64;
  axis.state_fields = 1;
  axis.valid_limits = 1 | 4 | 8;
  axis.pos_min = 0; axis.pos_max = 1; axis.vel_limit_max = 1;
  axis.tau_min = -1; axis.tau_max = 1;
  hand.axes = {axis}; hand.observation_sources = {{2,1}};
  shared.ConfigureEE(hand, {.03f});
  auto gripper = hand;
  gripper.side = 2; gripper.device_model = 3;
  gripper.touch_available = false; gripper.observation_sources = {{2,2}};
  shared.ConfigureEE(gripper, {.02f});
  Request owner{kControlVersion, 1, "shared", "EXTERNAL", 7, 0, 100};
  auto armed = shared.RequestControl(owner, 1000);
  assert(armed.accepted);
  owner.operation = 2; owner.control_id = armed.control_id;
  assert(shared.RequestControl(owner, 1001).accepted);
  EECommand ec;
  ec.version = 2; ec.runtime = shared.runtime_id();
  ec.layout_id = 7; ec.side = 1; ec.control_id = owner.control_id;
  ec.key = {shared.status().generation, 1}; ec.modes = {2}; ec.fields = {1 | 4 | 8};
  ec.columns = {std::vector<float>{.25f}, std::vector<float>{0.f}, std::vector<float>{0.f},
                std::vector<float>{-.5f}, std::vector<float>{0.f}};
  ec.observations = {{shared.runtime_id(),30,100,2,1,7}};
  auto bad = ec;
  bad.control_id = owner.control_id + 1;
  assert(!shared.AcceptEE(bad,1002,100));
  bad = ec; bad.runtime += 1;
  assert(!shared.AcceptEE(bad,1003,100));
  bad = ec; bad.observations[0].side = 2;
  assert(!shared.AcceptEE(bad,1004,100));
  bad = ec; bad.columns[0].clear();
  assert(!shared.AcceptEE(bad,1005,100));
  bad = ec; bad.columns[3][0] = -2;
  assert(!shared.AcceptEE(bad,1006,100));
  bad = ec; bad.columns[3][0] = std::numeric_limits<float>::quiet_NaN();
  assert(!shared.AcceptEE(bad,1007,100));
  assert(!shared.SnapshotEE(1,1007).accepted_valid);
  assert(shared.AcceptEE(ec,1010,200));
  auto before = shared.SnapshotEE(1,1010);
  assert(before.accepted_valid && before.accepted.sequence == 1);
  assert(!before.output_key_valid[0] && before.position[0] == .03f);
  assert(shared.status().accepted_sequence == 0 && shared.status().last_valid_ns == 1001);
  // Independent topics may deliver a globally later right key first.
  auto right = ec; right.side = 2; right.observations[0].side = 2; right.key.sequence = 9;
  assert(shared.AcceptEE(right,1011,201));
  ec.key.sequence = 2; ec.columns[0][0] = .5f;
  assert(shared.AcceptEE(ec,1012,202));
  assert(shared.SnapshotEE(1,1012).overwritten == 1);
  assert(shared.TickEE(1013,203) == 2);
  auto applied = shared.SnapshotEE(1,1013);
  assert(applied.position[0] == .5f && applied.output_key_valid[0]);
  assert(applied.output_keys[0].session == ec.key.session && applied.output_keys[0].sequence == 2);
  assert(!shared.AcceptEE(ec,1014,204));
  // set_touch changes the same published snapshot without consuming a key,
  // changing pending motion, or refreshing the original Body heartbeat.
  TouchRequest tr{2,7,shared.runtime_id(),1,owner.control_id,true};
  auto rejected_touch = tr; rejected_touch.runtime += 1;
  auto rejected_reply = shared.SetTouch(rejected_touch,1015);
  assert(!rejected_reply.success && rejected_reply.runtime == rejected_touch.runtime);
  ec.key.sequence = 3;
  assert(shared.AcceptEE(ec,1016,205));
  const auto last_body = shared.status().last_valid_ns;
  auto switched = shared.SetTouch(tr,1017);
  assert(switched.success && switched.enabled && switched.enabled_valid);
  assert(shared.SnapshotEE(1,1017).touch_enabled);
  assert(shared.SnapshotEE(1,1017).accepted.sequence == 3);
  assert(shared.TickEE(1018,206) == 1);
  assert(shared.status().last_valid_ns == last_body);
  tr.side = 2;
  assert(!shared.SetTouch(tr,1019).success);
  shared.Watchdog(1101);
  assert(shared.status().phase == 5 && !shared.output().applied_policy_id);
  // Body TIMEOUT_HOLD retains the same owner; EE-only remains possible.
  ec.key.sequence = 4;
  assert(shared.AcceptEE(ec,1102,207));
  assert(shared.TickEE(1103,208) == 1);
  assert(shared.status().phase == 5 && shared.status().last_valid_ns == last_body);
  assert(shared.SnapshotEE(1,1202).timeouts == 1);
  assert(!shared.SnapshotEE(1,1203).output_key_valid[0]);
  ec.key.sequence = 5;
  assert(shared.AcceptEE(ec,1204,209));
  owner.operation = 3;
  assert(shared.RequestControl(owner,1205).accepted);
  assert(shared.TickEE(1206,210) == 0);
  const auto cancelled = shared.SnapshotEE(1,1206);
  assert(!cancelled.output_allowed && !cancelled.accepted_valid && !cancelled.output_key_valid[0]);
  assert(cancelled.position[0] == .5f); // No teleported zero on CANCEL.
  assert(!shared.AcceptEE(ec,1207,211));
  tr.side = 1;
  assert(!shared.SetTouch(tr,1208).success);

  // B-sample ControlRequest.layout_fingerprint wire roundtrip and handshake.
  constexpr uint64_t kHighBitLayoutFingerprint = (uint64_t{1} << 63) + 17;
  constexpr uint64_t kWrongLayoutFingerprint = kHighBitLayoutFingerprint + 1;
  constexpr uint64_t kBsampleRuntimeId = 200;
  constexpr uint64_t kBsampleClientId = 7;
  constexpr uint64_t kStreamTimeoutNs = 100;
  constexpr uint64_t kPrepareTimeoutNs = 50;
  constexpr uint32_t kProtocolVersion = kControlVersion;
  constexpr int kControlOpCommit = 2;
  constexpr int kPhaseIdle = 0;
  constexpr int kPhaseArmed = 2;
  constexpr int kPhaseRunning = 4;
  constexpr uint64_t kFirstCheckNs = 2000;
  {
    locomotion_sdk::ControlRequestT wire;
    wire.protocol_version = kProtocolVersion;
    wire.operation = locomotion_sdk::ControlOperation_PREPARE;
    wire.request_id = "bsample-layout-req";
    wire.client_id = kBsampleClientId;
    wire.runtime_id = kBsampleRuntimeId;
    wire.joint_space = lowlevel::JointSpace_VIRTUAL;
    wire.action_name = "EXTERNAL";
    wire.layout_fingerprint = kHighBitLayoutFingerprint;
    flatbuffers::FlatBufferBuilder builder;
    builder.Finish(locomotion_sdk::ControlRequest::Pack(builder, &wire));
    const std::vector<uint8_t> bytes(
        builder.GetBufferPointer(),
        builder.GetBufferPointer() + builder.GetSize());
    const auto decoded = DecodeRequest(bytes);
    assert(decoded.layout_fingerprint == kHighBitLayoutFingerprint);

    Protocol bsample(kBsampleRuntimeId, kStreamTimeoutNs, kPrepareTimeoutNs, 0,
                     kHighBitLayoutFingerprint);
    uint64_t check_ns = kFirstCheckNs;
    auto missing_fp = decoded;
    missing_fp.layout_fingerprint = 0;
    const auto missing_prep = bsample.RequestControl(missing_fp, check_ns++);
    assert(!missing_prep.accepted &&
           missing_prep.error == kControlErrorLayoutMismatch);
    assert(bsample.status().phase == kPhaseIdle);

    auto wrong_fp = decoded;
    wrong_fp.layout_fingerprint = kWrongLayoutFingerprint;
    const auto wrong_prep = bsample.RequestControl(wrong_fp, check_ns++);
    assert(!wrong_prep.accepted &&
           wrong_prep.error == kControlErrorLayoutMismatch);
    assert(bsample.status().phase == kPhaseIdle);

    const auto ok_prep = bsample.RequestControl(decoded, check_ns++);
    assert(ok_prep.accepted && ok_prep.control_id != 0);
    assert(bsample.status().phase == kPhaseArmed);

    Request commit{kProtocolVersion, kControlOpCommit, decoded.request_id,
                   "EXTERNAL", kBsampleClientId, ok_prep.control_id,
                   kBsampleRuntimeId, 0};
    assert(bsample.RequestControl(commit, check_ns++).error ==
           kControlErrorLayoutMismatch);
    assert(bsample.status().phase == kPhaseArmed);
    commit.layout_fingerprint = kWrongLayoutFingerprint;
    assert(bsample.RequestControl(commit, check_ns++).error ==
           kControlErrorLayoutMismatch);
    assert(bsample.status().phase == kPhaseArmed);
    commit.layout_fingerprint = kHighBitLayoutFingerprint;
    assert(bsample.RequestControl(commit, check_ns++).accepted);
    assert(bsample.status().phase == kPhaseRunning);

    // CANCEL is exempt from layout_fingerprint mismatch so safe exit works.
    Request cancel_zero{kProtocolVersion, kControlOpCancel, decoded.request_id,
                        "EXTERNAL", kBsampleClientId, ok_prep.control_id,
                        kBsampleRuntimeId, 0};
    assert(bsample.RequestControl(cancel_zero, check_ns++).accepted);
    assert(bsample.status().phase == kPhaseIdle);

    // Second cycle: matching layout_fingerprint through PREPARE/COMMIT/CANCEL.
    auto second_prep = decoded;
    second_prep.request_id = "bsample-layout-req-2";
    const auto prep2 = bsample.RequestControl(second_prep, check_ns++);
    assert(prep2.accepted);
    Request commit2{kProtocolVersion, kControlOpCommit, second_prep.request_id,
                    "EXTERNAL", kBsampleClientId, prep2.control_id,
                    kBsampleRuntimeId, kHighBitLayoutFingerprint};
    assert(bsample.RequestControl(commit2, check_ns++).accepted);
    Request cancel_match = commit2;
    cancel_match.operation = kControlOpCancel;
    assert(bsample.RequestControl(cancel_match, check_ns++).accepted);
    assert(bsample.status().phase == kPhaseIdle);
  }

  // BrainCo Revo2 ControlMode.CURRENT(3), per-axis mode-field mutual exclusion,
  // motor_state/applied_* snapshot fields, and 500ms current keepalive watchdog.
  {
    constexpr uint64_t kCurrentRuntimeId = 300;
    constexpr uint64_t kPositionTimeoutNs = 100000000ULL;  // 100 ms
    constexpr uint64_t kPrepareNs = 50000000ULL;
    constexpr uint64_t kBaseNs = 1000000000ULL;
    constexpr uint64_t kJustBeforeKeepaliveNs = 499000000ULL;
    constexpr uint64_t kAtKeepaliveNs = kEECurrentKeepaliveTimeoutNs;
    constexpr uint64_t kWallUs = 555000ULL;
    constexpr size_t kFlexAxes = 2;

    Protocol grasp(kCurrentRuntimeId, kPositionTimeoutNs, kPrepareNs);
    EEInfo revo;
    revo.side = 1;
    revo.device_model = kEEModelBrainCoRevo2;
    revo.layout_id = 9;
    revo.touch_available = true;
    EEAxis flex_axis;
    flex_axis.modes = (1u << kEEModePosition) | (1u << kEEModeCurrent);
    flex_axis.command_fields = kEEFieldPos | kEEFieldVelLimit | kEEFieldCurrent;
    flex_axis.state_fields = kEEFieldPos | kEEFieldCurrent;
    flex_axis.valid_limits = kEEFieldPos | kEEFieldVelLimit | kEEFieldCurrent;
    flex_axis.pos_min = 0.f;
    flex_axis.pos_max = 1.f;
    flex_axis.vel_limit_max = 2.f;
    flex_axis.current_min = -1.f;
    flex_axis.current_max = 1.f;
    EEAxis thumb_aux = flex_axis;
    thumb_aux.modes = (1u << kEEModePosition);
    thumb_aux.command_fields = kEEFieldPos | kEEFieldVelLimit;
    thumb_aux.valid_limits = kEEFieldPos | kEEFieldVelLimit;
    revo.axes = {flex_axis, thumb_aux};
    revo.observation_sources = {{2, 1}};
    grasp.ConfigureEE(revo, {0.1f, 0.2f});
    auto controlled_revo = revo;
    controlled_revo.side = 2;
    controlled_revo.capability_flags = kEEControlled6AxisCurrent;
    controlled_revo.observation_sources = {{2, 2}};
    controlled_revo.axes.assign(kEERevo2AxisCount, flex_axis);
    thumb_aux.valid_limits |= kEEFieldCurrent;
    controlled_revo.axes[kEERevo2AuxAxis] = thumb_aux;
    grasp.ConfigureEE(controlled_revo, std::vector<float>(kEERevo2AxisCount, 0.1f));

    Request req{kControlVersion, 1, "grasp-req", "EXTERNAL", 7, 0, kCurrentRuntimeId};
    const auto prep = grasp.RequestControl(req, kBaseNs);
    assert(prep.accepted);
    req.operation = 2;
    req.control_id = prep.control_id;
    assert(grasp.RequestControl(req, kBaseNs + 1).accepted);

    EECommand cur;
    cur.version = 2;
    cur.runtime = kCurrentRuntimeId;
    cur.layout_id = 9;
    cur.side = 1;
    cur.control_id = prep.control_id;
    cur.key = {grasp.status().generation, 1};
    cur.modes = {kEEModeCurrent, kEEModePosition};
    cur.fields = {kEEFieldCurrent, 0};
    cur.columns = {
        std::vector<float>(kFlexAxes, 0.f),
        std::vector<float>(kFlexAxes, 0.f),
        std::vector<float>(kFlexAxes, 0.f),
        std::vector<float>(kFlexAxes, 0.f),
        std::vector<float>{0.4f, 0.f},
    };
    cur.observations = {{kCurrentRuntimeId, 1, 100, 2, 1, 7}};

    // Reject CURRENT on thumb_aux axis 1 (mode unsupported).
    auto bad_thumb = cur;
    bad_thumb.modes = {kEEModeCurrent, kEEModeCurrent};
    bad_thumb.fields = {kEEFieldCurrent, kEEFieldCurrent};
    assert(!grasp.AcceptEE(bad_thumb, kBaseNs + 2, kWallUs));

    // Reject CURRENT combined with POS or missing Field.CURRENT.
    auto bad_mix = cur;
    bad_mix.fields = {kEEFieldCurrent | kEEFieldPos, 0};
    assert(!grasp.AcceptEE(bad_mix, kBaseNs + 3, kWallUs));
    auto bad_empty_cur = cur;
    bad_empty_cur.fields = {0, kEEFieldPos};
    assert(!grasp.AcceptEE(bad_empty_cur, kBaseNs + 4, kWallUs));

    // Reject POSITION combined with Field.CURRENT.
    auto bad_pos_cur = cur;
    bad_pos_cur.modes = {kEEModePosition, kEEModePosition};
    bad_pos_cur.fields = {kEEFieldPos | kEEFieldCurrent, 0};
    assert(!grasp.AcceptEE(bad_pos_cur, kBaseNs + 5, kWallUs));

    // Accept valid mixed CURRENT on axis 0, unselected axis 1.
    const uint64_t t_cmd = kBaseNs + 10;
    assert(grasp.AcceptEE(cur, t_cmd, kWallUs));
    assert(grasp.TickEE(t_cmd + 1, kWallUs + 5) == 1);
    const auto active = grasp.SnapshotEE(1, t_cmd + kJustBeforeKeepaliveNs);
    assert(active.applied_valid);
    assert(active.applied.session == cur.key.session);
    assert(active.applied.sequence == 1);
    assert(active.output_us == kWallUs + 5);
    assert(active.association_source_type == kEEAssociationSourceExternal);
    assert(active.motor_state_valid && active.motor_state.size() == kFlexAxes);
    assert(active.motor_state[0] == kEEAxisMotorStateRunning);
    assert(active.motor_state[1] == kEEAxisMotorStateIdle);
    assert(active.timeouts == 0);

    // 500ms keepalive expiry disarms current mode and clears applied_key_valid.
    const auto expired = grasp.SnapshotEE(1, t_cmd + kAtKeepaliveNs);
    assert(!expired.applied_valid);
    assert(expired.applied.session == 0 && expired.applied.sequence == 0);
    assert(expired.output_us == 0 && expired.association_source_type == 0);
    assert(expired.motor_state[0] == kEEAxisMotorStateIdle);
    assert(expired.timeouts == 1);

    // Re-enter CURRENT then explicitly switch axis 0 back to POSITION: clears
    // current mask so pure POSITION uses command_timeout_ns_ (100ms), not 500ms.
    const uint64_t t_reenter = t_cmd + kAtKeepaliveNs + 10;
    cur.key.sequence = 2;
    assert(grasp.AcceptEE(cur, t_reenter, kWallUs + 100));
    assert(grasp.TickEE(t_reenter + 1, kWallUs + 101) == 1);
    EECommand pos_back = cur;
    pos_back.key.sequence = 3;
    pos_back.modes = {kEEModePosition, kEEModePosition};
    pos_back.fields = {kEEFieldPos, 0};
    pos_back.columns[0] = {0.5f, 0.2f};
    const uint64_t t_pos = t_reenter + 10;
    assert(grasp.AcceptEE(pos_back, t_pos, kWallUs + 200));
    assert(grasp.TickEE(t_pos + 1, kWallUs + 201) == 1);
    const auto back = grasp.SnapshotEE(1, t_pos + 2);
    assert(back.applied_valid && back.applied.sequence == 3);
    assert(back.position[0] == 0.5f);
    assert(back.motor_state[0] == kEEAxisMotorStateIdle);
    // Pure POSITION timeout fires at command_timeout_ns_ (100ms).
    const auto pos_timed_out = grasp.SnapshotEE(1, t_pos + kPositionTimeoutNs);
    assert(!pos_timed_out.applied_valid && pos_timed_out.timeouts == 2);

    auto six_axis = cur;
    six_axis.key.sequence = 4;
    six_axis.command_flags = kEEControlled6AxisCurrent;
    six_axis.modes.assign(kEERevo2AxisCount, kEEModeCurrent);
    six_axis.fields.assign(kEERevo2AxisCount, kEEFieldCurrent);
    for (auto& column : six_axis.columns) column.resize(kEERevo2AxisCount);
    six_axis.columns[4][kEERevo2AuxAxis] = -2.5f;
    const auto t_batch = t_pos + kPositionTimeoutNs + 10;
    assert(!grasp.AcceptEE(six_axis, t_batch, kWallUs));  // Capability absent.
    six_axis.side = 2;
    six_axis.observations[0].side = 2;
    auto unknown_flag = six_axis;
    unknown_flag.command_flags <<= 1;
    assert(!grasp.AcceptEE(unknown_flag, t_batch + 1, kWallUs));
    assert(grasp.AcceptEE(six_axis, t_batch + 2, kWallUs));
    assert(grasp.TickEE(t_batch + 3, kWallUs) == 1);
    const auto batch = grasp.SnapshotEE(2, t_batch + 3);
    assert(batch.applied.sequence == 4);
    assert(batch.motor_state[kEERevo2AuxAxis] == kEEAxisMotorStateRunning);
  }
}
