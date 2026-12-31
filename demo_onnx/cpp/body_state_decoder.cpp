#include "body_state_decoder.h"
#include "../../trace/native/codec_bridge.h"
namespace lt = locomotion_trace;
#include <pybind11/numpy.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>

#include "body_cmd_vendor/message/schemas/topic/lowlevel/body_state_generated.h"
#include "native_body_pull.h"

namespace py = pybind11;
namespace {

constexpr uint32_t kBodyStateVersion = 4;
constexpr size_t kMaxImus = 8;
constexpr size_t kImuValues = 17;
constexpr size_t kImuStamps = 4;

struct State {
  uint64_t id, real, pub, consumed, session, sequence, output, runtime_id;
  uint64_t hw_base, virtual_mask, input_id, input_ts;
  uint16_t policy;
  int32_t stage_dt;
  uint32_t infer_duration;
  std::vector<lowlevel::MotorJointState> motors;
  std::vector<lowlevel::VirtualJointState> virtual_joints;
  std::vector<lowlevel::BodyImuState> imus;
};
template <uint16_t N>
py::tuple Floats(const flatbuffers::Array<float, N> *values) {
  py::tuple result(N);
  for (uint16_t i = 0; i < N; ++i) result[i] = values->Get(i);
  return result;
}

template <class T>
void CheckVector(const flatbuffers::Vector<const T*>* input, size_t maximum,
                 bool required = true) {
  if (required && (!input || !input->size()))
    throw std::invalid_argument("BodyState requires motor and virtual joint vectors");
  if (input && input->size() > maximum)
    throw std::invalid_argument("BodyState vector count outside supported range");
}

template <class T>
void CopyVector(const flatbuffers::Vector<const T*>* input,
                std::vector<T>& output) {
  if (!input) return;
  output.reserve(input->size());
  for (const auto* item : *input) output.push_back(*item);
}

const lowlevel::BodyState* VerifyState(const uint8_t* data, size_t size,
                                       size_t offset) {
  if (offset == 0) {
    if (size < sizeof(flatbuffers::uoffset_t))
      throw std::invalid_argument("invalid BodyState root offset");
    offset = flatbuffers::ReadScalar<flatbuffers::uoffset_t>(data);
    if (offset == 0)
      throw std::invalid_argument("invalid BodyState root offset");
  }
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
  if (view->protocol_version() != kBodyStateVersion)
    throw std::invalid_argument(
        "incompatible BodyState protocol_version; expected BodyState 4");
  if (!view->runtime_id())
    throw std::invalid_argument("BodyState requires nonzero runtime_id");
  CheckVector(view->motor_joints(), lt::kMaxBodyJoints);
  CheckVector(view->virtual_joints(), lt::kMaxBodyJoints);
  CheckVector(view->imu_states(), kMaxImus, false);
  return view;
}

State ReadState(const uint8_t* data, size_t size, size_t offset) {
  const auto* view = VerifyState(data, size, offset);
  State result;
  result.id = view->state_id();
  result.real = view->ts_state_real_us();
  result.pub = view->ts_state_pub_us();
  result.consumed = view->ts_consumed_us();
  result.session = view->applied_session_id();
  result.sequence = view->applied_sequence();
  result.output = view->ts_first_output_us();
  result.runtime_id = view->runtime_id();
  result.hw_base = view->ts_hw_base_us();
  result.virtual_mask = view->virtual_joint_valid_mask();
  result.policy = view->applied_policy_id();
  result.input_id = view->applied_input_state_id();
  result.input_ts = view->applied_input_state_ts_us();
  result.stage_dt = view->applied_policy_stage_dt_us();
  result.infer_duration = view->applied_infer_duration_us();
  CopyVector(view->motor_joints(), result.motors);
  CopyVector(view->virtual_joints(), result.virtual_joints);
  CopyVector(view->imu_states(), result.imus);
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

py::dict Scalars(const State& v) {
  py::dict out;
  out["state_id"] = v.id;
  out["protocol_version"] = kBodyStateVersion;
  out["ts_state_real_us"] = v.real;
  out["ts_state_pub_us"] = v.pub;
  out["ts_consumed_us"] = v.consumed;
  out["applied_session_id"] = v.session;
  out["applied_sequence"] = v.sequence;
  out["ts_first_output_us"] = v.output;
  out["runtime_id"] = v.runtime_id;
  out["ts_hw_base_us"] = v.hw_base;
  out["applied_policy_id"] = v.policy;
  out["virtual_joint_valid_mask"] = v.virtual_mask;
  out["applied_input_state_id"] = v.input_id;
  out["applied_input_state_ts_us"] = v.input_ts;
  out["applied_policy_stage_dt_us"] = v.stage_dt;
  out["applied_infer_duration_us"] = v.infer_duration;
  return out;
}

lt::Reference Capture(const State& v, lt::Sink* sink) {
  if (!sink) return {};
  lt::Record r{};
  r.kind = 5;
  r.stream = 1;
  r.ids[6] = v.runtime_id;
  r.ids[8] = v.session;
  r.ids[9] = v.sequence;
  r.ids[10] = v.id;
  for (auto value : {uint64_t(v.motors.size()), uint64_t(v.virtual_joints.size()),
                     uint64_t(v.policy), v.input_id, uint64_t(uint32_t(v.stage_dt)),
                     uint64_t(v.infer_duration), v.virtual_mask})
    lt::Integer(r, value);
  for (auto field : {&lowlevel::MotorJointState::q, &lowlevel::MotorJointState::dq,
                     &lowlevel::MotorJointState::tau_est})
    for (const auto& joint : v.motors) lt::Value(r, (joint.*field)());
  for (const auto& joint : v.motors) lt::Value(r, static_cast<uint32_t>(joint.error_code()));
  for (auto field : {&lowlevel::VirtualJointState::q, &lowlevel::VirtualJointState::dq,
                     &lowlevel::VirtualJointState::tau_est})
    for (const auto& joint : v.virtual_joints) lt::Value(r, (joint.*field)());
  for (auto time : {v.real, v.pub, v.consumed, v.hw_base, v.output, uint64_t(0),
                    uint64_t(0), uint64_t(0), v.input_ts})
    lt::Time(r, time);
  for (const auto& j : v.motors) {
    lt::Time(r, lt::BodyTimestamp(v.hw_base, j.dt_acquired_hw_us()));
    lt::Time(r, lt::BodyTimestamp(v.real, j.dt_ingested_us()));
    lt::Time(r, lt::BodyTimestamp(v.real, j.dt_assembled_us()));
  }
  return sink->decoded(sink->owner, r, lt::BodyDecode, 0);
}

py::object Decode(const State& v, const py::module_& types, lt::Sink* sink) {
  const auto reference = Capture(v, sink);
  const auto motor_type = types.attr("MotorJointState");
  py::tuple motors(v.motors.size());
  for (size_t i = 0; i < v.motors.size(); ++i) {
    const auto& j = v.motors[i];
    motors[i] = motor_type(j.dt_acquired_hw_us(), j.dt_ingested_us(), j.dt_assembled_us(),
                           j.q(), j.dq(), j.tau_est(), static_cast<uint32_t>(j.error_code()),
                           j.temperature_deg_c(), j.mos_temperature_deg_c(), j.voltage_10mv(),
                           static_cast<uint8_t>(j.sample_status()));
  }
  const auto virtual_type = types.attr("VirtualJointState");
  py::tuple virtual_joints(v.virtual_joints.size());
  for (size_t i = 0; i < v.virtual_joints.size(); ++i) {
    const auto& j = v.virtual_joints[i];
    virtual_joints[i] = virtual_type(j.q(), j.dq(), j.tau_est());
  }
  const auto imu_type = types.attr("BodyImuState");
  py::tuple imus(v.imus.size());
  for (size_t i = 0; i < v.imus.size(); ++i) {
    const auto& imu = v.imus[i];
    imus[i] = imu_type(imu.ts_sampled_us(), imu.ts_acquired_hw_us(), imu.ts_ingested_us(),
                       imu.ts_assembled_us(), Floats(imu.quaternion()), Floats(imu.gyroscope()),
                       Floats(imu.accelerometer()), Floats(imu.rpy()), Floats(imu.high_g_accelerometer()),
                       imu.temperature_deg_c(), static_cast<uint8_t>(imu.location()),
                       static_cast<uint8_t>(imu.status()), static_cast<uint8_t>(imu.high_g_status()));
  }
  auto fields = Scalars(v);
  fields["motor_joints"] = motors;
  fields["virtual_joints"] = virtual_joints;
  fields["imu_states"] = imus;
  auto dto = types.attr("BodyState")(**fields);
  lt::Attach(dto, reference);
  return dto;
}

struct JointArrays {
  std::vector<float> q, dq, tau;
};

struct Arrays {
  JointArrays motor, virtual_joint;
  std::vector<float> imu;
  std::vector<uint64_t> imu_stamps;
  std::vector<uint32_t> errors;
  std::vector<int32_t> dt_acquired, dt_ingested, dt_assembled;
  std::vector<int16_t> temperature, mos_temperature;
  std::vector<uint16_t> voltage;
  std::vector<uint8_t> motor_status, locations, status, high_g_status;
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

template <class T>
void AppendJoints(const std::vector<T>& source, JointArrays& target) {
  target.q.reserve(source.size());
  target.dq.reserve(source.size());
  target.tau.reserve(source.size());
  for (const auto& j : source) {
    target.q.push_back(j.q());
    target.dq.push_back(j.dq());
    target.tau.push_back(j.tau_est());
  }
}

void AppendImu(const lowlevel::BodyImuState& i, Arrays& arrays) {
  arrays.locations.push_back(i.location());
  arrays.status.push_back(i.status());
  arrays.high_g_status.push_back(i.high_g_status());
  arrays.imu_stamps.insert(arrays.imu_stamps.end(),
                          {i.ts_sampled_us(), i.ts_acquired_hw_us(),
                           i.ts_ingested_us(), i.ts_assembled_us()});
  for (uint16_t j = 0; j < 4; ++j) arrays.imu.push_back(i.quaternion()->Get(j));
  for (auto* values : {i.gyroscope(), i.accelerometer(), i.rpy(), i.high_g_accelerometer()})
    for (uint16_t j = 0; j < 3; ++j) arrays.imu.push_back(values->Get(j));
  arrays.imu.push_back(i.temperature_deg_c());
}

py::dict DecodeArrays(const State& v, lt::Sink* sink) {
  const auto reference = Capture(v, sink);
  auto arrays = std::make_unique<Arrays>();
  AppendJoints(v.motors, arrays->motor);
  AppendJoints(v.virtual_joints, arrays->virtual_joint);
  for (const auto& j : v.motors) {
    arrays->errors.push_back(static_cast<uint32_t>(j.error_code()));
    arrays->dt_acquired.push_back(j.dt_acquired_hw_us());
    arrays->dt_ingested.push_back(j.dt_ingested_us());
    arrays->dt_assembled.push_back(j.dt_assembled_us());
    arrays->temperature.push_back(j.temperature_deg_c());
    arrays->mos_temperature.push_back(j.mos_temperature_deg_c());
    arrays->voltage.push_back(j.voltage_10mv());
    arrays->motor_status.push_back(j.sample_status());
  }
  arrays->imu.reserve(v.imus.size() * kImuValues);
  arrays->imu_stamps.reserve(v.imus.size() * kImuStamps);
  for (const auto& i : v.imus) AppendImu(i, *arrays);
  // NumPy wrappers own these columns independently of the source receive slot.
  auto* a = arrays.get();
  py::capsule owner(a, [](void* p) { delete static_cast<Arrays*>(p); });
  arrays.release();
  py::dict out = Scalars(v);
  out["motor_q"] = View(a->motor.q, 1, owner);
  out["motor_dq"] = View(a->motor.dq, 1, owner);
  out["motor_tau_est"] = View(a->motor.tau, 1, owner);
  out["virtual_q"] = View(a->virtual_joint.q, 1, owner);
  out["virtual_dq"] = View(a->virtual_joint.dq, 1, owner);
  out["virtual_tau_est"] = View(a->virtual_joint.tau, 1, owner);
  out["motor_error_code"] = View(a->errors, 1, owner);
  out["motor_dt_acquired_hw_us"] = View(a->dt_acquired, 1, owner);
  out["motor_dt_ingested_us"] = View(a->dt_ingested, 1, owner);
  out["motor_dt_assembled_us"] = View(a->dt_assembled, 1, owner);
  out["motor_temperature_deg_c"] = View(a->temperature, 1, owner);
  out["motor_mos_temperature_deg_c"] = View(a->mos_temperature, 1, owner);
  out["motor_voltage_10mv"] = View(a->voltage, 1, owner);
  out["motor_sample_status"] = View(a->motor_status, 1, owner);
  out["imu_values"] = View(a->imu, kImuValues, owner);
  out["imu_stamps_us"] = View(a->imu_stamps, kImuStamps, owner);
  out["imu_location"] = View(a->locations, 1, owner);
  out["imu_status"] = View(a->status, 1, owner);
  out["imu_high_g_status"] = View(a->high_g_status, 1, owner);
  if (reference.event) out["_trace_ref"] = lt::ReferenceObject(reference);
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
  module.def("read_state_runtime_id", [](py::bytes input) {
    const auto* data =
        reinterpret_cast<const uint8_t*>(PyBytes_AS_STRING(input.ptr()));
    const auto size = static_cast<size_t>(PyBytes_GET_SIZE(input.ptr()));
    return VerifyState(data, size, 0)->runtime_id();
  });
  module.attr("BODY_STATE_SCHEMA_SHA256") = BODY_STATE_SCHEMA_SHA256;
  module.attr("BODY_STATE_PROTOCOL_VERSION") = kBodyStateVersion;
  module.def(
      "decode_state",
      [types](
          py::buffer input, size_t offset, py::object sink) {
        return Decode(ReadOwnedState(input, offset), types, lt::GetSink(sink));
      },
      py::arg("payload"), py::arg("table_offset") = 0,
      py::arg("trace_sink") = py::none());
  module.def(
      "decode_state",
      [types](
          const body_pull::Sample &input, size_t offset, py::object sink) {
        const auto [data, size] = input.Bytes();
        return Decode(ReadState(data, size, offset), types, lt::GetSink(sink));
      },
      py::arg("payload"), py::arg("table_offset") = 0,
      py::arg("trace_sink") = py::none());
}
