#include "body_state_decoder.h"
#include "../../trace/native/codec_bridge.h"
namespace lt = locomotion_trace;
#include "native_body_pull.h"

#include <pybind11/numpy.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include "body_cmd_vendor/message/schemas/topic/lowlevel/body_state_generated.h"

namespace py = pybind11;
namespace {

struct Imu {
  uint8_t location, status;
  uint64_t sampled, acquired, ingested, assembled;
  std::optional<lowlevel::BodyImuState> state;
};

struct DualSpace {
  float theta_a, theta_b, dtheta_a, dtheta_b, tau_a, tau_b;
  bool tau_a_valid, tau_b_valid;
  uint64_t ab_timestamp_us;
  bool ab_valid, ab_fresh;
  float pitch_q, roll_q, pitch_dq, roll_dq, pitch_tau, roll_tau;
  bool tau_pr_valid;
  uint64_t pr_timestamp_us;
  bool pr_valid, pr_fresh;
  uint8_t requested_mode, effective_state;
  float u_des_a, u_des_b, du_des_a, du_des_b;
  float kp_sent_a, kp_sent_b, kd_sent_a, kd_sent_b;
  float tau_ff_sent_a, tau_ff_sent_b;
  float reconstructed_cmd_tau_a, reconstructed_cmd_tau_b;
  bool reconstructed_cmd_tau_valid;
  bool q_oob, velocity_guarded, torque_stop_guarded;
  bool residual_saturated, feedforward_saturated, total_tau_clamped;
  bool handover_continuity_unavailable, handover_truncated, execution_fault;
  uint64_t applied_session_id, applied_sequence, ts_first_output_us;
  bool applied_key_valid;
  uint8_t association_source_type;
  double dpitch_exec, droll_exec;
  double handover_torque_delta_a, handover_torque_delta_b;
};

DualSpace ReadDualSpace(const lowlevel::AnkleDualSpaceState *v) {
  return DualSpace{
      v->theta_a(),
      v->theta_b(),
      v->dtheta_a(),
      v->dtheta_b(),
      v->tau_a(),
      v->tau_b(),
      v->tau_a_valid(),
      v->tau_b_valid(),
      v->ab_timestamp_us(),
      v->ab_valid(),
      v->ab_fresh(),
      v->pitch_q(),
      v->roll_q(),
      v->pitch_dq(),
      v->roll_dq(),
      v->pitch_tau(),
      v->roll_tau(),
      v->tau_pr_valid(),
      v->pr_timestamp_us(),
      v->pr_valid(),
      v->pr_fresh(),
      static_cast<uint8_t>(v->requested_mode()),
      static_cast<uint8_t>(v->effective_state()),
      v->u_des_a(),
      v->u_des_b(),
      v->du_des_a(),
      v->du_des_b(),
      v->kp_sent_a(),
      v->kp_sent_b(),
      v->kd_sent_a(),
      v->kd_sent_b(),
      v->tau_ff_sent_a(),
      v->tau_ff_sent_b(),
      v->reconstructed_cmd_tau_a(),
      v->reconstructed_cmd_tau_b(),
      v->reconstructed_cmd_tau_valid(),
      v->q_oob(),
      v->velocity_guarded(),
      v->torque_stop_guarded(),
      v->residual_saturated(),
      v->feedforward_saturated(),
      v->total_tau_clamped(),
      v->handover_continuity_unavailable(),
      v->handover_truncated(),
      v->execution_fault(),
      v->applied_session_id(),
      v->applied_sequence(),
      v->ts_first_output_us(),
      v->applied_key_valid(),
      v->association_source_type(),
      v->dpitch_exec(),
      v->droll_exec(),
      v->handover_torque_delta_a(),
      v->handover_torque_delta_b(),
  };
}

py::object BuildDualSpace(const DualSpace &s, const py::object &dual_type) {
  return dual_type(
      s.theta_a, s.theta_b, s.dtheta_a, s.dtheta_b, s.tau_a, s.tau_b,
      s.tau_a_valid, s.tau_b_valid, s.ab_timestamp_us, s.ab_valid, s.ab_fresh,
      s.pitch_q, s.roll_q, s.pitch_dq, s.roll_dq, s.pitch_tau, s.roll_tau,
      s.tau_pr_valid, s.pr_timestamp_us, s.pr_valid, s.pr_fresh,
      s.requested_mode, s.effective_state, s.u_des_a, s.u_des_b, s.du_des_a,
      s.du_des_b, s.kp_sent_a, s.kp_sent_b, s.kd_sent_a, s.kd_sent_b,
      s.tau_ff_sent_a, s.tau_ff_sent_b, s.reconstructed_cmd_tau_a,
      s.reconstructed_cmd_tau_b, s.reconstructed_cmd_tau_valid, s.q_oob,
      s.velocity_guarded, s.torque_stop_guarded, s.residual_saturated,
      s.feedforward_saturated, s.total_tau_clamped,
      s.handover_continuity_unavailable, s.handover_truncated,
      s.execution_fault, s.applied_session_id, s.applied_sequence,
      s.ts_first_output_us, s.applied_key_valid, s.association_source_type,
      s.dpitch_exec, s.droll_exec, s.handover_torque_delta_a,
      s.handover_torque_delta_b);
}

struct State {
  uint32_t protocol, roster;
  uint64_t id, real, pub, consumed, session, sequence, output;
  bool attitude, key_valid;
  uint64_t control;
  uint8_t source_type;
  uint64_t runtime_id;
  std::vector<lowlevel::BodyJointState> joints;
  std::vector<Imu> imus;
  std::vector<DualSpace> ankles;
  std::optional<DualSpace> waist;
};

template <uint16_t N>
py::tuple Floats(const flatbuffers::Array<float, N> *values) {
  py::tuple result(N);
  for (uint16_t i = 0; i < N; ++i) result[i] = values->Get(i);
  return result;
}

State ReadState(const uint8_t *data, size_t size, size_t offset) {
  if (offset == 0) {
    if (size < sizeof(flatbuffers::uoffset_t))
      throw std::invalid_argument("invalid BodyState root offset");
    offset = flatbuffers::ReadScalar<flatbuffers::uoffset_t>(data);
    if (offset == 0)
      throw std::invalid_argument("invalid BodyState root offset");
  }
  State result;
  // A generated Python view can refer to an embedded table. Verify that
  // exact table offset rather than assuming the root starts at byte zero.
  if (size >= FLATBUFFERS_MAX_BUFFER_SIZE || offset > size ||
      size - offset < sizeof(flatbuffers::soffset_t) ||
      offset % alignof(flatbuffers::soffset_t))
    throw std::invalid_argument("invalid BodyState table offset");
  flatbuffers::Verifier verifier(data, size);
  const auto *view =
      reinterpret_cast<const lowlevel::BodyState *>(data + offset);
  if (!verifier.VerifyTable(view))
    throw std::invalid_argument("invalid BodyState FlatBuffer");
  if (view->protocol_version() != 3)
    throw std::invalid_argument(
        "incompatible BodyState protocol_version; expected BodyState 3");
  result.protocol = view->protocol_version();
  result.roster = view->roster_version();
  result.id = view->state_id();
  result.real = view->ts_state_real_us();
  result.pub = view->ts_state_pub_us();
  result.consumed = view->ts_consumed_us();
  result.attitude = view->attitude_valid();
  result.session = view->applied_session_id();
  result.sequence = view->applied_sequence();
  result.output = view->ts_first_output_us();
  result.control = view->ts_control_us();
  result.key_valid = view->applied_key_valid();
  result.source_type = view->association_source_type();
  result.runtime_id = view->runtime_id();
  const auto *joints = view->joints();
  if (!joints || joints->size() != 31)
    throw std::invalid_argument("body vector requires exactly 31 joint slots");
  result.joints.reserve(31);
  for (const auto *joint : *joints) result.joints.push_back(*joint);
  if (const auto *imus = view->imu_states()) {
    result.imus.reserve(imus->size());
    for (const auto *sample : *imus) {
      Imu imu{static_cast<uint8_t>(sample->location()),
              static_cast<uint8_t>(sample->status()),
              sample->ts_sampled_us(),
              sample->ts_acquired_hw_us(),
              sample->ts_ingested_us(),
              sample->ts_assembled_us(),
              std::nullopt};
      if (sample->state()) imu.state = *sample->state();
      result.imus.push_back(imu);
    }
  }
  if (const auto *ankles = view->ankles()) {
    if (ankles->size() != 0 && ankles->size() != 2)
      throw std::invalid_argument(
          "BodyState ankles vector must be empty or have exactly 2 entries");
    result.ankles.reserve(ankles->size());
    for (const auto *ankle : *ankles) {
      result.ankles.push_back(ReadDualSpace(ankle));
    }
  }
  if (const auto *waist = view->waist()) {
    result.waist = ReadDualSpace(waist);
  }
  return result;
}

State ReadOwnedState(const py::buffer &input, size_t offset) {
  // bytes is retained without copying. Mutable/borrowed buffers are copied
  // and stay alive until ReadState has copied every joint and IMU value.
  py::bytes owned =
      py::reinterpret_steal<py::bytes>(PyObject_Bytes(input.ptr()));
  if (!owned) throw py::error_already_set();
  const auto *data =
      reinterpret_cast<const uint8_t *>(PyBytes_AS_STRING(owned.ptr()));
  const auto size = static_cast<size_t>(PyBytes_GET_SIZE(owned.ptr()));
  return ReadState(data, size, offset);
}

py::object RuntimeId(const State &state) {
  if (!state.runtime_id)
    throw std::invalid_argument(
        "BodyState requires nonzero runtime_id");
  return py::int_(state.runtime_id);
}

lt::Reference Capture(const State &v, lt::Sink *sink) {
  if (!sink || !v.runtime_id)
    return {};
  lt::Record r{};
  r.kind = 5;
  r.stream = 1;
  r.ids[6] = v.runtime_id;
  r.ids[8] = v.session;
  r.ids[9] = v.sequence;
  r.ids[10] = v.id;
  lt::Integer(r, 31);
  lt::Integer(r, v.key_valid);
  lt::Integer(r, v.source_type);
  for (const auto &j : v.joints)
    lt::Value(r, j.q());
  for (const auto &j : v.joints)
    lt::Value(r, j.dq());
  for (const auto &j : v.joints)
    lt::Value(r, j.tau_est());
  for (const auto &j : v.joints)
    lt::Value(r, static_cast<uint32_t>(j.error_code()));
  for (auto time : {v.real, v.pub, v.consumed, v.control, v.output, uint64_t(0),
                    uint64_t(0), uint64_t(0)})
    lt::Time(r, time);
  for (const auto &j : v.joints)
    for (auto t :
         {j.ts_acquired_hw_us(), j.ts_ingested_us(), j.ts_assembled_us()})
      lt::Time(r, t);
  return sink->decoded(sink->owner, r, lt::BodyDecode, 0);
}

py::object Decode(State result, const py::object &state_type,
                  const py::object &joint_type, const py::object &imu_type,
                  const py::object &sample_type, const py::object &dual_type,
                  lt::Sink *sink) {
  const auto reference = Capture(result, sink);
  py::tuple joints(result.joints.size());
  for (size_t i = 0; i < result.joints.size(); ++i) {
    const auto &j = result.joints[i];
    joints[i] = joint_type(j.ts_acquired_hw_us(), j.ts_ingested_us(),
                           j.ts_assembled_us(), j.q(), j.dq(), j.tau_est(),
                           static_cast<uint32_t>(j.error_code()));
  }
  py::tuple imus(result.imus.size());
  for (size_t i = 0; i < result.imus.size(); ++i) {
    const auto &imu = result.imus[i];
    py::object state = py::none();
    if (imu.state) {
      state = imu_type(
          Floats(imu.state->quaternion()), Floats(imu.state->gyroscope()),
          Floats(imu.state->accelerometer()), Floats(imu.state->rpy()));
    }
    imus[i] = sample_type(imu.location, state, imu.status, imu.sampled,
                          imu.acquired, imu.ingested, imu.assembled);
  }
  py::tuple ankles(result.ankles.size());
  for (size_t i = 0; i < result.ankles.size(); ++i) {
    ankles[i] = BuildDualSpace(result.ankles[i], dual_type);
  }
  py::object waist =
      result.waist ? BuildDualSpace(*result.waist, dual_type) : py::none();
  py::object dto =
      state_type(result.id, joints, result.protocol, result.roster, result.real,
                 result.pub, result.consumed, result.attitude, imus,
                 result.session, result.sequence, result.output,
                 RuntimeId(result), result.control,
                 result.key_valid, result.source_type, ankles, waist);
  lt::Attach(dto, reference);
  return dto;
}

struct Arrays {
  State state;
  std::vector<float> q, dq, tau, imu;
  std::vector<uint64_t> joint_stamps, imu_stamps;
  std::vector<uint32_t> errors;
  std::vector<uint8_t> locations, status, present;
};

template <class T>
py::array View(std::vector<T> &data, py::ssize_t columns,
               const py::capsule &owner) {
  py::array result =
      columns == 1
          ? py::array(py::dtype::of<T>(),
                      {static_cast<py::ssize_t>(data.size())},
                      {static_cast<py::ssize_t>(sizeof(T))}, data.data(), owner)
          : py::array(
                py::dtype::of<T>(),
                {static_cast<py::ssize_t>(data.size() / columns), columns},
                {static_cast<py::ssize_t>(columns * sizeof(T)),
                 static_cast<py::ssize_t>(sizeof(T))},
                data.data(), owner);
  result.attr("setflags")(false);
  return result;
}

py::dict DecodeArrays(State state, lt::Sink *sink) {
  const auto reference = Capture(state, sink);
  auto arrays = std::make_unique<Arrays>();
  arrays->state = std::move(state);
  const auto joint_count = arrays->state.joints.size();
  arrays->q.reserve(joint_count);
  arrays->dq.reserve(joint_count);
  arrays->tau.reserve(joint_count);
  arrays->errors.reserve(joint_count);
  arrays->joint_stamps.reserve(joint_count * 3);
  const auto imu_count = arrays->state.imus.size();
  arrays->imu.reserve(imu_count * 13);
  arrays->imu_stamps.reserve(imu_count * 4);
  arrays->locations.reserve(imu_count);
  arrays->status.reserve(imu_count);
  arrays->present.reserve(imu_count);
  for (const auto &j : arrays->state.joints) {
    arrays->q.push_back(j.q());
    arrays->dq.push_back(j.dq());
    arrays->tau.push_back(j.tau_est());
    arrays->joint_stamps.insert(
        arrays->joint_stamps.end(),
        {j.ts_acquired_hw_us(), j.ts_ingested_us(), j.ts_assembled_us()});
    arrays->errors.push_back(static_cast<uint32_t>(j.error_code()));
  }
  for (const auto &i : arrays->state.imus) {
    arrays->locations.push_back(i.location);
    arrays->status.push_back(i.status);
    arrays->present.push_back(i.state.has_value());
    arrays->imu_stamps.insert(arrays->imu_stamps.end(),
                              {i.sampled, i.acquired, i.ingested, i.assembled});
    if (i.state) {
      for (uint16_t j = 0; j < 4; ++j)
        arrays->imu.push_back(i.state->quaternion()->Get(j));
      for (auto *values :
           {i.state->gyroscope(), i.state->accelerometer(), i.state->rpy()})
        for (uint16_t j = 0; j < 3; ++j) arrays->imu.push_back(values->Get(j));
    } else {
      arrays->imu.insert(arrays->imu.end(), 13, 0.0f);
    }
  }
  // All memory is independently owned; NumPy wrappers hold the capsule, not
  // a transport cache or the borrowed input.
  auto *a = arrays.get();
  py::capsule owner(a, [](void *p) { delete static_cast<Arrays *>(p); });
  arrays.release();
  const auto &v = a->state;
  py::dict out;
  out["q"] = View(a->q, 1, owner);
  out["dq"] = View(a->dq, 1, owner);
  out["tau_est"] = View(a->tau, 1, owner);
  out["joint_stamps_us"] = View(a->joint_stamps, 3, owner);
  out["error_code"] = View(a->errors, 1, owner);
  out["imu_values"] = View(a->imu, 13, owner);
  out["imu_stamps_us"] = View(a->imu_stamps, 4, owner);
  out["imu_location"] = View(a->locations, 1, owner);
  out["imu_status"] = View(a->status, 1, owner);
  out["imu_state_present"] = View(a->present, 1, owner);
  out["state_id"] = v.id;
  out["protocol_version"] = v.protocol;
  out["roster_version"] = v.roster;
  out["ts_state_real_us"] = v.real;
  out["ts_state_pub_us"] = v.pub;
  out["ts_consumed_us"] = v.consumed;
  out["attitude_valid"] = v.attitude;
  out["applied_session_id"] = v.session;
  out["applied_sequence"] = v.sequence;
  out["ts_first_output_us"] = v.output;
  out["runtime_id"] = RuntimeId(v);
  out["ts_control_us"] = v.control;
  out["applied_key_valid"] = v.key_valid;
  out["association_source_type"] = v.source_type;
  if (reference.event)
    out["_trace_ref"] = lt::ReferenceObject(reference);
  return out;
}
}  // namespace

void BindBodyState(py::module_ &module) {
  auto types = py::module_::import("locomotion_aorta.body_types");
  py::class_<body_pull::Sample, std::shared_ptr<body_pull::Sample>>(
      module, "NativeBodyPullSample")
      .def_property_readonly("receive_stamp_ns", &body_pull::Sample::ReceiveStamp)
      .def("_discard", &body_pull::Sample::DiscardCandidate)
      .def("_mark_accepted", &body_pull::Sample::MarkAccepted);
  py::class_<body_pull::Reader>(module, "NativeBodyPullReader")
      .def(py::init<py::object>(), py::arg("binding"))
      .def("try_recv", &body_pull::Reader::TryReceive)
      .def("stop", &body_pull::Reader::Stop)
      .def("close", &body_pull::Reader::Close);
  module.def(
      "decode_state_arrays",
      [](py::buffer input, size_t offset, py::object sink) {
        return DecodeArrays(ReadOwnedState(input, offset), lt::GetSink(sink));
      },
      py::arg("payload"), py::arg("table_offset") = 0,
      py::arg("trace_sink") = py::none());
  module.def(
      "decode_state_arrays",
      [](const body_pull::Sample &input, size_t offset, py::object sink) {
        const auto [data, size] = input.Bytes();
        return DecodeArrays(ReadState(data, size, offset), lt::GetSink(sink));
      },
      py::arg("payload"), py::arg("table_offset") = 0,
      py::arg("trace_sink") = py::none());
  module.attr("BODY_STATE_SCHEMA_SHA256") = BODY_STATE_SCHEMA_SHA256;
  module.attr("BODY_STATE_PROTOCOL_VERSION") = 3;
  module.def(
      "decode_state",
      [state = types.attr("BodyState"), joint = types.attr("BodyJointState"),
       imu = types.attr("BodyImuState"), sample = types.attr("BodyImuSample"),
       dual = types.attr("ParallelDualSpaceState")](
          py::buffer input, size_t offset, py::object sink) {
        return Decode(ReadOwnedState(input, offset), state, joint, imu, sample,
                      dual, lt::GetSink(sink));
      },
      py::arg("payload"), py::arg("table_offset") = 0,
      py::arg("trace_sink") = py::none());
  module.def(
      "decode_state",
      [state = types.attr("BodyState"), joint = types.attr("BodyJointState"),
       imu = types.attr("BodyImuState"), sample = types.attr("BodyImuSample"),
       dual = types.attr("ParallelDualSpaceState")](
          const body_pull::Sample &input, size_t offset, py::object sink) {
        const auto [data, size] = input.Bytes();
        return Decode(ReadState(data, size, offset), state, joint, imu, sample,
                      dual, lt::GetSink(sink));
      },
      py::arg("payload"), py::arg("table_offset") = 0,
      py::arg("trace_sink") = py::none());
}
