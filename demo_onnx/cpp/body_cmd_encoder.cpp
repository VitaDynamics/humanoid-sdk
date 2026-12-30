#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <aorta.h>

#include "../../trace/native/codec_bridge.h"
#include "body_cmd_vendor/message/schemas/topic/lowlevel/body_cmd_generated.h"
#include "body_state_decoder.h"
#include "end_effector_decoder.h"
namespace lt = locomotion_trace;
#include "body_cmd_vendor/message/schemas/topic/lowlevel/end_effector_cmd_generated.h"

namespace py = pybind11;
namespace {
using Clock = std::chrono::steady_clock;
using Stamp = Clock::time_point;
constexpr uint32_t kBodyCmdVersion = 6;
constexpr size_t kJointCmdFields = 5;
int64_t Ns(Stamp from, Stamp to) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(to - from)
      .count();
}

float Float(py::handle value, double *observed = nullptr) {
  const double number = py::cast<double>(value);
  if (observed)
    *observed = number;
  const float result = static_cast<float>(number);
  if (std::isfinite(number) && std::isinf(result))
    throw std::overflow_error("float too large to pack with f format");
  return result;
}

struct BodyCommand {
  std::vector<lowlevel::JointCmd> joints;
  uint64_t session{}, sequence{}, input_id{}, input_ts{}, created{}, sent{};
  uint64_t runtime{}, control{}, fingerprint{};
  uint32_t infer_duration{};
  lowlevel::BodyCmdAction action{lowlevel::BodyCmdAction_EXTERNAL};
  lowlevel::JointSpace joint_space{lowlevel::JointSpace_VIRTUAL};
  std::optional<std::array<float, 4>> quat;
};

void WriteBody(flatbuffers::FlatBufferBuilder& builder, const BodyCommand& command,
               uint64_t stamp, const std::string& publisher_node,
               uint64_t header_sequence) {
  auto string = publisher_node.empty()
                    ? flatbuffers::Offset<flatbuffers::String>()
                    : builder.CreateString(publisher_node);
  // Keep the original Python oracle's primitive insertion order.
  aorta::sys::AortaHeaderBuilder header(builder);
  header.add_publish_stamp_ns(stamp);
  if (!publisher_node.empty()) header.add_publisher_node(string);
  header.add_sequence(header_sequence);
  const auto header_offset = header.Finish();
  const auto vector = builder.CreateVectorOfStructs(command.joints);
  lowlevel::BodyCmdBuilder body(builder);
  body.add_aorta_header(header_offset);
  body.add_joints(vector);
  builder.ForceDefaults(true);
  body.add_protocol_version(kBodyCmdVersion);
  body.add_session_id(command.session);
  body.add_sequence(command.sequence);
  body.add_input_state_id(command.input_id);
  body.add_input_state_ts_us(command.input_ts);
  body.add_ts_client_created_us(command.created);
  body.add_ts_client_send_us(command.sent);
  body.add_layout_fingerprint(command.fingerprint);
  body.add_infer_duration_us(command.infer_duration);
  body.add_joint_space(command.joint_space);
  body.add_action(command.action);
  if (command.quat) {
    const auto& q = *command.quat;
    lowlevel::RootQuatWxyz value(q[0], q[1], q[2], q[3]);
    body.add_root_quat(&value);
  }
  body.add_runtime_id(command.runtime);
  body.add_control_id(command.control);
  builder.ForceDefaults(false);
  builder.Finish(body.Finish());
}

class BodyAllocator final : public flatbuffers::DefaultAllocator {
 public:
  explicit BodyAllocator(size_t limit = 0, const char* root = "BodyCmd")
      : limit_(limit), root_(root) {}
  uint8_t* allocate(size_t size) override {
    if (limit_ && size > limit_)
      throw std::length_error(std::string(root_) + " exceeds its cold layout capacity");
    maximum_ = std::max(maximum_, size);
    ++allocations_;
    return flatbuffers::DefaultAllocator::allocate(size);
  }
  size_t Maximum() const { return maximum_; }
  size_t Allocations() const { return allocations_; }

 private:
  const size_t limit_;
  const char* const root_;
  size_t maximum_ = 0;
  size_t allocations_ = 0;
};

size_t BodyCapacity(const std::string& publisher_node) {
  // Size the cold header context for the largest accepted joint vector.
  BodyCommand command;
  command.joints.resize(lt::kMaxBodyJoints);
  command.quat = std::array<float, 4>{1, 0, 0, 0};
  BodyAllocator allocation;
  for (uint64_t stamp : {uint64_t{0}, uint64_t{1}}) {
    for (uint64_t sequence : {uint64_t{0}, uint64_t{1}}) {
      flatbuffers::FlatBufferBuilder builder(256, &allocation);
      WriteBody(builder, command, stamp, publisher_node, sequence);
    }
  }
  return allocation.Maximum();
}

class HeaderContext {
 public:
  explicit HeaderContext(py::object binding, bool prepare_body = true)
      : binding_(std::move(binding)) {
    reserve_ = reinterpret_cast<decltype(&aorta_publisher_header_context_try_reserve)>(
        binding_.attr("reserve_address").cast<uintptr_t>());
    free_ = reinterpret_cast<decltype(&aorta_publisher_header_context_free)>(
        binding_.attr("free_address").cast<uintptr_t>());
    node_ = binding_.attr("publisher_node").cast<std::string>();
    const bool include = binding_.attr("include_publisher_node").cast<bool>();
    if (!reserve_ || !free_ || (!include && !node_.empty()))
      throw py::value_error("invalid public native header binding");
    if (prepare_body) body_capacity_ = BodyCapacity(node_);
    context_ = reinterpret_cast<aorta_header_context_t>(
        binding_.attr("acquire_context")().cast<uintptr_t>());
    if (!context_) throw py::value_error("native header context is null");
  }
  HeaderContext(const HeaderContext&) = delete;
  HeaderContext& operator=(const HeaderContext&) = delete;
  ~HeaderContext() { Close(); }
  aorta_result_t Close() {
    const auto context = context_;
    context_ = nullptr;  // Valid free consumes the handle even on INTERNAL.
    return context ? free_(context) : AORTA_OK;
  }
  aorta_result_t Reserve(aorta_native_header_t* out) {
    return context_ ? reserve_(context_, out) : AORTA_ERR_NOT_FOUND;
  }
  const std::string& Node() const { return node_; }
  size_t BodyCapacityBytes() const { return body_capacity_; }

 private:
  // Retain the same publisher and the library owning these function addresses.
  py::object binding_;
  decltype(&aorta_publisher_header_context_try_reserve) reserve_ = nullptr;
  decltype(&aorta_publisher_header_context_free) free_ = nullptr;
  aorta_header_context_t context_ = nullptr;
  std::string node_;
  size_t body_capacity_ = 0;
};
static_assert(sizeof(aorta_native_header_t) == 16);
static_assert(offsetof(aorta_native_header_t, sequence) == 0);
static_assert(offsetof(aorta_native_header_t, publish_stamp_ns) == 8);

py::tuple Encode(py::object command, uint64_t stamp, py::object node,
                 uint64_t header_sequence, bool measure,
                 const std::string *prepared_node = nullptr,
                 size_t body_capacity = 0, lt::Sink *sink = nullptr) {
  const auto trace_begin = sink ? lt::NowUs() : 0;
  const auto begin = measure ? Clock::now() : Stamp{};
  const py::object version = command.attr("protocol_version");
  if (!PyLong_CheckExact(version.ptr()) || PyLong_AsLong(version.ptr()) != kBodyCmdVersion)
    throw py::value_error("BodyCmd requires protocol version 6");
  const py::object joints = command.attr("joints");
  if (!py::isinstance<py::tuple>(joints))
    throw py::value_error("BodyCmd requires a joint tuple");
  const auto count = py::len(joints);
  if (count == 0 || count > lt::kMaxBodyJoints)
    throw py::value_error("BodyCmd joint count outside supported range");

  BodyCommand value;
  value.joints.reserve(count);
  std::vector<std::array<double, kJointCmdFields>> requested(sink ? count : 0);
  const char* field_names[] = {"q", "dq", "tau", "kp", "kd"};
  for (auto joint : joints) {
    std::array<float, kJointCmdFields> row;
    for (size_t i = 0; i < row.size(); ++i)
      row[i] = Float(joint.attr(field_names[i]),
                     sink ? &requested[value.joints.size()][i] : nullptr);
    value.joints.emplace_back(row[0], row[1], row[2], row[3], row[4]);
  }
  value.session = command.attr("session_id").cast<uint64_t>();
  value.sequence = command.attr("sequence").cast<uint64_t>();
  value.input_id = command.attr("input_state_id").cast<uint64_t>();
  value.input_ts = command.attr("input_state_ts_us").cast<uint64_t>();
  value.created = command.attr("ts_client_created_us").cast<uint64_t>();
  value.sent = command.attr("ts_client_send_us").cast<uint64_t>();
  value.fingerprint = command.attr("layout_fingerprint").cast<uint64_t>();
  value.infer_duration = command.attr("infer_duration_us").cast<uint32_t>();
  value.action = static_cast<lowlevel::BodyCmdAction>(command.attr("action").cast<uint8_t>());
  value.joint_space = static_cast<lowlevel::JointSpace>(command.attr("joint_space").cast<uint8_t>());
  if (value.joint_space != lowlevel::JointSpace_VIRTUAL &&
      value.joint_space != lowlevel::JointSpace_MOTOR)
    throw py::value_error("BodyCmd requires a known joint space");

  const py::object runtime = command.attr("runtime_id");
  const py::object control = command.attr("control_id");
  if (!PyLong_CheckExact(runtime.ptr()) || !PyLong_CheckExact(control.ptr()))
    throw py::value_error("BodyCmd runtime and control IDs must be uint64");
  value.runtime = runtime.cast<uint64_t>();
  value.control = control.cast<uint64_t>();
  if (value.runtime == 0 || value.control == 0)
    throw py::value_error("BodyCmd requires nonzero runtime and control IDs");
  const py::object root = command.attr("root_quat");
  if (root.is_none()) {
    if (value.action == lowlevel::BodyCmdAction_HUMANOID_TRACKING)
      throw py::value_error("tracking BodyCmd requires root_quat");
    value.quat = std::array<float, 4>{1, 0, 0, 0};
  } else {
    if (py::len(root) != 4)
      throw py::value_error("root_quat requires four values");
    value.quat.emplace();
    for (size_t i = 0; i < value.quat->size(); ++i)
      (*value.quat)[i] = Float(root[py::int_(i)]);
  }
  std::string node_storage;
  const auto& publisher_node = prepared_node ? *prepared_node
      : (node_storage = node.is_none() ? "" : node.cast<std::string>());
  const auto marshalled = measure ? Clock::now() : Stamp{};
  Stamp start{}, finish{};
  if (measure) {
    start = Clock::now();
  }
  BodyAllocator allocation(body_capacity);
  flatbuffers::FlatBufferBuilder builder(body_capacity ? body_capacity : 256,
                                         &allocation);
  WriteBody(builder, value, stamp, publisher_node, header_sequence);
  if (sink) {
    lt::Record wanted{}, wire{};
    wanted.kind = wire.kind = 4;
    wanted.stream = wire.stream = 1;
    wanted.ids[6] = wire.ids[6] = value.runtime;
    wanted.ids[7] = wire.ids[7] = value.control;
    wanted.ids[8] = wire.ids[8] = value.session;
    wanted.ids[9] = wire.ids[9] = value.sequence;
    wanted.ids[10] = wire.ids[10] = value.input_id;
    for (auto *r : {&wanted, &wire}) {
      lt::Integer(*r, count);
      lt::Integer(*r, kBodyCmdVersion);
      lt::Integer(*r, value.joint_space);
      lt::Integer(*r, value.infer_duration);
      lt::Time(*r, value.created);
      lt::Time(*r, value.sent);
      lt::Time(*r, value.input_ts);
    }
    for (size_t field = 0; field < kJointCmdFields; ++field)
      for (size_t i = 0; i < count; ++i) {
        lt::Value(wanted, requested[i][field]);
        lt::Value(wire, static_cast<float>(requested[i][field]));
      }
    sink->command(sink->owner, wanted, wire, trace_begin, lt::NowUs());
  }
  if (measure) finish = Clock::now();
  const auto acquired = measure ? Clock::now() : Stamp{};
  py::bytes bytes(reinterpret_cast<const char *>(builder.GetBufferPointer()),
                  builder.GetSize());
  if (!measure) return py::make_tuple(bytes, py::none());
  const auto copied = Clock::now();
  py::dict timing;
  timing["marshal_ns"] = Ns(begin, marshalled);
  timing["encode_native_ns"] = Ns(start, finish);
  timing["encode_return_bytes_ns"] = Ns(acquired, copied);
  timing["encode_buffer_capacity_bytes"] = allocation.Maximum();
  timing["encode_buffer_allocations"] = allocation.Allocations();
  return py::make_tuple(bytes, timing);
}

py::tuple EncodeWithHeader(py::object command, HeaderContext &context,
                           bool measure, py::object trace_sink) {
  auto *sink = lt::GetSink(trace_sink);
  aorta_native_header_t header{};  // Per-call storage also isolates getter reentry.
  const auto began = measure ? Clock::now() : Stamp{};
  const auto rc = context.Reserve(&header);
  const auto reserved = measure ? Clock::now() : Stamp{};
  if (rc != AORTA_OK) return py::make_tuple(rc, py::none(), py::none());
  if (header.publish_stamp_ns < 0)
    throw py::type_error("native header timestamp cannot be encoded as uint64");
  auto encoded = Encode(command, static_cast<uint64_t>(header.publish_stamp_ns),
                        py::none(), header.sequence, measure, &context.Node(),
                        context.BodyCapacityBytes(), sink);
  if (measure) {
    auto timing = encoded[1].cast<py::dict>();
    timing["header_reserve_ns"] = Ns(began, reserved);
    timing["header_sequence"] = header.sequence;
  }
  return py::make_tuple(rc, encoded[0], encoded[1]);
}

uint64_t EEId(py::handle value) {
  if (!PyLong_CheckExact(value.ptr()))
    throw py::value_error("EE identity must be uint64");
  return py::cast<uint64_t>(value);
}

constexpr uint32_t kKnownEECommandFlags =
    lowlevel::ee::EndEffectorCommandFlag_CONTROLLED_6AXIS_CURRENT;

template <typename Axis, typename Sample>
void WriteEE(flatbuffers::FlatBufferBuilder& builder, size_t n, size_t k,
             Axis axis, Sample sample, uint64_t runtime, uint32_t layout,
             uint8_t side, uint64_t control, const lowlevel::CommandKey& key,
             uint64_t created, uint64_t sent, uint64_t stamp,
             const std::string& node, uint64_t sequence, uint32_t command_flags) {
  const auto name = node.empty() ? flatbuffers::Offset<flatbuffers::String>()
                                 : builder.CreateString(node);
  aorta::sys::AortaHeaderBuilder header(builder);
  header.add_publish_stamp_ns(stamp);
  if (!node.empty()) header.add_publisher_node(name);
  header.add_sequence(sequence);
  const auto header_offset = header.Finish();
  lowlevel::SampleRef* samples;
  // Python StartVector retains struct alignment for K=0; C++ PreAlign(0)
  // skips it. Keep the original byte oracle even for an empty observation set.
  if (k == 0) builder.Align(flatbuffers::AlignOf<lowlevel::SampleRef>());
  const auto observations = builder.CreateUninitializedVectorOfStructs(k, &samples);
  for (size_t i = 0; i < k; ++i) samples[i] = sample(i);
  lowlevel::ee::AxisCommand* axes;
  const auto values = builder.CreateUninitializedVectorOfStructs(n, &axes);
  for (size_t i = 0; i < n; ++i) axes[i] = axis(i);
  lowlevel::ee::EndEffectorCmdBuilder command(builder);
  command.add_aorta_header(header_offset);
  command.add_input_observations(observations);
  command.add_axes(values);
  builder.ForceDefaults(true);
  command.add_protocol_version(2);
  command.add_runtime_id(runtime);
  command.add_key(&key);
  command.add_layout_id(layout);
  command.add_side(side);
  command.add_control_id(control);
  command.add_ts_client_created_us(created);
  command.add_ts_client_send_us(sent);
  if (command_flags != 0) command.add_command_flags(command_flags);
  builder.ForceDefaults(false);
  builder.Finish(command.Finish());
}

class EECommandContext {
 public:
  EECommandContext(py::object binding, uint64_t runtime, uint32_t layout,
                   uint8_t side, size_t n, py::tuple sources)
      : header_(std::move(binding), false), runtime_(runtime), layout_(layout),
        side_(side), n_(n) {
    if (!runtime || (side != 1 && side != 2) || !n || sources.size() > 5)
      throw py::value_error("invalid frozen EE command layout");
    for (auto value : sources) {
      const auto pair = py::cast<py::tuple>(value);
      if (pair.size() != 2) throw py::value_error("invalid observation source");
      const auto stream = pair[0].cast<uint8_t>();
      const auto source_side = pair[1].cast<uint8_t>();
      const std::pair<uint8_t, uint8_t> source(stream, source_side);
      if (!((stream == 1 && source_side == 0) ||
            ((stream == 2 || stream == 3) && (source_side == 1 || source_side == 2))) ||
          std::find(sources_.begin(), sources_.end(), source) != sources_.end())
        throw py::value_error("invalid or duplicate observation source");
      sources_.push_back(source);
    }
    BodyAllocator allocation(0, "EndEffectorCmd");
    // The same writer sizes the actual frozen N/K/node, including scratch,
    // vectors, tables and all zero/nonzero header and flag combinations.
    for (uint64_t stamp : {uint64_t{0}, uint64_t{1}}) {
      for (uint64_t sequence : {uint64_t{0}, uint64_t{1}}) {
        for (uint32_t flags : {uint32_t{0}, kKnownEECommandFlags}) {
          flatbuffers::FlatBufferBuilder builder(256, &allocation);
          WriteEE(builder, n_, sources_.size(),
                  [](size_t) { return lowlevel::ee::AxisCommand(); },
                  [](size_t) { return lowlevel::SampleRef(); }, runtime_, layout_,
                  side_, 0, lowlevel::CommandKey(), 0, 0, stamp,
                  header_.Node(), sequence, flags);
        }
      }
    }
    capacity_ = allocation.Maximum();
  }
  aorta_result_t Close() { return header_.Close(); }
  size_t CapacityBytes() const { return capacity_; }

  py::tuple EncodeCommand(py::object command, bool measure,
                          py::object trace_sink) {
    auto *sink = lt::GetSink(trace_sink);
    const auto trace_begin = sink ? lt::NowUs() : 0;
    const bool capture = sink && n_ <= 15;
    std::optional<std::array<lt::Record, 2>> captured;
    if (capture)
      captured.emplace();
    aorta_native_header_t header{};
    const auto began = measure ? Clock::now() : Stamp{};
    const auto rc = header_.Reserve(&header);
    const auto reserved = measure ? Clock::now() : Stamp{};
    if (rc != AORTA_OK) return py::make_tuple(rc, py::none(), py::none());
    if (header.publish_stamp_ns < 0)
      throw py::type_error("native header timestamp cannot be encoded as uint64");
    if (command.attr("protocol_version").cast<uint32_t>() != 2 ||
        EEId(command.attr("runtime_id")) != runtime_ ||
        command.attr("layout_id").cast<uint32_t>() != layout_ ||
        command.attr("side").cast<uint8_t>() != side_)
      throw py::value_error("EE command differs from its frozen Info");
    const auto control = EEId(command.attr("control_id"));
    if (!control) throw py::value_error("EE command requires nonzero control_id");
    const auto key = command.attr("key");
    const lowlevel::CommandKey command_key(EEId(key.attr("session_id")),
                                              EEId(key.attr("sequence")));
    const auto created = EEId(command.attr("ts_client_created_us"));
    const auto sent = EEId(command.attr("ts_client_send_us"));
    const auto target = command.attr("target");
    const auto flags_value = target.attr("command_flags");
    if (!PyLong_CheckExact(flags_value.ptr()))
      throw py::value_error("command_flags must be uint32");
    int overflow = 0;
    const auto flags = PyLong_AsLongLongAndOverflow(flags_value.ptr(), &overflow);
    if (overflow || flags < 0 || flags > UINT32_MAX)
      throw py::value_error("command_flags must be uint32");
    const auto command_flags = static_cast<uint32_t>(flags);
    if (command_flags & ~kKnownEECommandFlags)
      throw py::value_error("unsupported command_flags");
    const auto mode = target.attr("mode").cast<py::tuple>();
    const auto fields = target.attr("command_fields").cast<py::tuple>();
    if (mode.size() != n_ || fields.size() != n_)
      throw py::value_error("EE command axis count differs from frozen Info");
    const char* names[] = {"pos", "vel", "vel_limit", "tau", "current"};
    std::array<py::object, 5> columns;
    for (size_t i = 0; i < columns.size(); ++i) {
      columns[i] = target.attr(names[i]);
      if (!py::isinstance<py::tuple>(columns[i]) ||
          (py::len(columns[i]) && py::len(columns[i]) != n_))
        throw py::value_error("EE command column differs from frozen Info");
    }
    const auto observations = command.attr("input_observations").cast<py::tuple>();
    if (observations.size() != sources_.size())
      throw py::value_error("EE observations differ from startup K");
    if (capture) {
      auto &wanted = (*captured)[0];
      auto &wire = (*captured)[1];
      wanted.kind = wire.kind = 6;
      wanted.stream = wire.stream = 1 + side_;
      wanted.ids[6] = wire.ids[6] = runtime_;
      wanted.ids[7] = wire.ids[7] = control;
      wanted.ids[8] = wire.ids[8] = command_key.session_id();
      wanted.ids[9] = wire.ids[9] = command_key.sequence();
      for (auto *r : {&wanted, &wire}) {
        lt::Integer(*r, n_);
        for (auto v : mode)
          lt::Integer(*r, v.cast<uint64_t>());
        for (auto v : fields)
          lt::Integer(*r, v.cast<uint64_t>());
        lt::Time(*r, created);
        lt::Time(*r, sent);
        r->n_values = 5 * n_;
      }
    }
    BodyAllocator allocation(capacity_, "EndEffectorCmd");
    flatbuffers::FlatBufferBuilder builder(capacity_, &allocation);
    WriteEE(builder, n_, sources_.size(), [&](size_t index) {
      std::array<float, 5> row{};
      for (size_t i = 0; i < row.size(); ++i) {
        double original = 0;
        if (py::len(columns[i]))
          row[i] =
              Float(columns[i][py::int_(index)], capture ? &original : nullptr);
        if (capture) {
          auto &wanted = (*captured)[0];
          auto &wire = (*captured)[1];
          const bool active = fields[index].cast<uint32_t>() & (1u << i);
          wanted.values[i * n_ + index] = active ? original : 0;
          wire.values[i * n_ + index] = row[i];
          wanted.validity[i * n_ + index] = wire.validity[i * n_ + index] =
              active && std::isfinite(original);
        }
        if (!std::isfinite(row[i])) throw py::value_error("EE command must be finite float32");
      }
      return lowlevel::ee::AxisCommand(fields[index].cast<uint32_t>(),
          mode[index].cast<uint16_t>(), row[0], row[1], row[2], row[3], row[4]);
    }, [&](size_t index) {
      const auto sample = observations[index];
      // Local R is checked before projecting the smaller wire SampleRef.
      if (EEId(sample.attr("runtime_id")) != runtime_)
        throw py::value_error("observation runtime_id differs from command runtime_id");
      const auto stream = sample.attr("stream").cast<uint8_t>();
      const auto side = sample.attr("side").cast<uint8_t>();
      if (std::pair<uint8_t, uint8_t>(stream, side) != sources_[index])
        throw py::value_error("EE observations differ from startup stream/side order");
      const auto validity = sample.attr("validity").cast<uint8_t>();
      if (validity & ~uint8_t{15}) throw py::value_error("unknown SampleRef validity bits");
      return lowlevel::SampleRef(stream, side, EEId(sample.attr("sample_id")),
                                    EEId(sample.attr("source_time_us")), validity);
    }, runtime_, layout_, side_, control, command_key, created, sent,
       static_cast<uint64_t>(header.publish_stamp_ns), header_.Node(),
       header.sequence, command_flags);
    if (capture)
      sink->command(sink->owner, (*captured)[0], (*captured)[1], trace_begin,
                    lt::NowUs());
    py::bytes payload(reinterpret_cast<const char*>(builder.GetBufferPointer()), builder.GetSize());
    if (!measure) return py::make_tuple(rc, payload, py::none());
    py::dict trace;
    trace["header_reserve_ns"] = Ns(began, reserved);
    trace["header_sequence"] = header.sequence;
    trace["encode_native_ns"] = Ns(reserved, Clock::now());
    trace["encode_buffer_capacity_bytes"] = allocation.Maximum();
    trace["encode_buffer_allocations"] = allocation.Allocations();
    return py::make_tuple(rc, payload, trace);
  }

 private:
  HeaderContext header_;
  const uint64_t runtime_;
  const uint32_t layout_;
  const uint8_t side_;
  const size_t n_;
  std::vector<std::pair<uint8_t, uint8_t>> sources_;  // Cold, immutable after construction.
  size_t capacity_ = 0;
};
}  // namespace

PYBIND11_MODULE(_body_cmd_native, module) {
  module.attr("TRACE_CODEC_API_VERSION") = 1;
  BindBodyState(module);
  BindEndEffectorFeedback(module);
  module.attr("BODY_SCHEMA_SHA256") = BODY_CMD_SCHEMA_SHA256;
  module.def("read_command_joints", [](py::buffer input, size_t offset) {
    py::bytes owned =
        py::reinterpret_steal<py::bytes>(PyObject_Bytes(input.ptr()));
    if (!owned) throw py::error_already_set();
    const auto* data =
        reinterpret_cast<const uint8_t*>(PyBytes_AS_STRING(owned.ptr()));
    const auto size = static_cast<size_t>(PyBytes_GET_SIZE(owned.ptr()));
    if (size >= FLATBUFFERS_MAX_BUFFER_SIZE || offset > size ||
        size - offset < sizeof(flatbuffers::soffset_t) ||
        offset % alignof(flatbuffers::soffset_t))
      throw py::value_error("invalid BodyCmd table offset");
    flatbuffers::Verifier verifier(data, size);
    const auto* view =
        reinterpret_cast<const lowlevel::BodyCmd*>(data + offset);
    if (!verifier.VerifyTable(view))
      throw py::value_error("invalid BodyCmd FlatBuffer");
    if (view->protocol_version() != kBodyCmdVersion)
      throw py::value_error("incompatible BodyCmd protocol_version");
    const auto* joints = view->joints();
    if (!joints || joints->size() == 0 || joints->size() > lt::kMaxBodyJoints)
      throw py::value_error("BodyCmd joint count outside supported range");
    py::tuple rows(joints->size());
    for (size_t index = 0; index < joints->size(); ++index) {
      const auto* joint = joints->Get(index);
      rows[index] = py::make_tuple(joint->q(), joint->dq(), joint->tau(),
                                   joint->kp(), joint->kd());
    }
    return rows;
  });
  module.attr("BODY_CMD_PROTOCOL_VERSION") = kBodyCmdVersion;
  module.attr("EE_CMD_SCHEMA_SHA256") = EE_CMD_SCHEMA_SHA256;
  module.attr("EE_CMD_PROTOCOL_VERSION") = 2;
  py::class_<EECommandContext>(module, "EECommandContext")
      .def(py::init<py::object, uint64_t, uint32_t, uint8_t, size_t,
                    py::tuple>())
      .def_property_readonly("capacity_bytes", &EECommandContext::CapacityBytes)
      .def("encode", &EECommandContext::EncodeCommand, py::arg("command"),
           py::arg("measure") = false, py::arg("trace_sink") = py::none())
      .def("close", &EECommandContext::Close);
  py::class_<HeaderContext>(module, "HeaderContext")
      .def(py::init<py::object>())
      .def_property_readonly("body_capacity_bytes", &HeaderContext::BodyCapacityBytes)
      .def("close", &HeaderContext::Close);
  module.def("encode_with_header", &EncodeWithHeader, py::arg("command"),
             py::arg("context"), py::arg("measure") = false,
             py::arg("trace_sink") = py::none());
  module.def(
      "encode",
      [](py::object command, uint64_t stamp, py::object node, uint64_t sequence,
         bool measure, py::object trace_sink) {
        return Encode(command, stamp, node, sequence, measure, nullptr, 0,
                      lt::GetSink(trace_sink));
      },
      py::arg("command"), py::arg("publish_stamp_ns"),
      py::arg("publisher_node"), py::arg("header_sequence"),
      py::arg("measure") = false, py::arg("trace_sink") = py::none());
}
