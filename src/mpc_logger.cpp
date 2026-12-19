#include "affine_mpc/mpc_logger.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cassert>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

#include "npy_writer.hpp"
#include "npz_writer.hpp"

namespace affine_mpc {

namespace {

// 1: scalar metadata with shape (), string metadata in the NPZ, meta.npz in
// the NPY and raw directories, and <save_name>_params.yaml
// 2: the per-step status and iterations; the snapshot keeps only what is
// needed to interpret the trajectories (dimensions, options, parameterization,
// and limits), with one opt_<field> key per Options field (renamed and added
// with the fields, e.g. opt_min_refined_intervals and
// opt_num_general_constraints_hard/soft) and the options' enums by name (e.g.
// ControlPoints); the predicted and reference outputs with tracked outputs;
// status and iterations as int64; and the custom streams as stream_<name>
constexpr int kLogFormatVersion{2};

constexpr const char* kStreamPrefix{"stream_"};

// Every key the logger writes itself, whether or not the options log it.
// addMetadata() rejects them, so load_log() can tell built-in values from user
// metadata.
constexpr std::array<std::string_view, 38> kBuiltinKeys{
    "log_format_version",
    "t_pred_offsets",
    "ts",
    "prediction_stride",
    "log_control_points",
    "logging_mode",
    "state_dim",
    "input_dim",
    "horizon_steps",
    "formulation",
    "parameterization_type",
    "spline_degree",
    "num_control_points",
    "knots",
    "basis",
    "opt_state_output_cost",
    "opt_num_outputs",
    "opt_use_output_feedthrough",
    "opt_use_linear_cost",
    "opt_slew_initial_input",
    "opt_slew_bounds",
    "opt_input_rate_cost",
    "opt_input_cost",
    "opt_input_bounds",
    "opt_min_refined_intervals",
    "opt_state_bounds",
    "opt_num_general_constraints_hard",
    "opt_num_general_constraints_soft",
    "opt_num_terminal_constraints_hard",
    "opt_num_terminal_constraints_soft",
    "opt_model",
    "u_min",
    "u_max",
    "u0_slew",
    "slew_rate",
    "bounded_states",
    "x_min",
    "x_max",
};

bool isBuiltinKey(const std::string& key)
{
  return std::find(kBuiltinKeys.begin(), kBuiltinKeys.end(), key)
         != kBuiltinKeys.end();
}

const Eigen::IOFormat kVectorFormat(
    Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", ", ", "", "", "[", "]");

std::string vec2Str(const Eigen::VectorXd& vec, int precision)
{
  if (vec.size() == 0)
    return "[]";
  std::stringstream ss;
  if (precision >= 0)
    ss << std::fixed << std::setprecision(precision);
  ss << vec.format(kVectorFormat);
  return ss.str();
}

// Strings are written bare unless a reader could take them for a number or a
// vector, or YAML would change them; those are double-quoted with JSON escapes.
std::string formatString(const std::string& str)
{
  bool quote{
      str.empty() || std::isspace(static_cast<unsigned char>(str.front()))
      || std::isspace(static_cast<unsigned char>(str.back()))
      || std::string{"[]{}\"'#&*!|>%@`,"}.find(str.front()) != std::string::npos
      || str.find(": ") != std::string::npos
      || str.find(" #") != std::string::npos};
  if (!quote) {
    char* end{nullptr};
    std::strtod(str.c_str(), &end);
    quote = *end == '\0';
  }
  for (const char c : str)
    quote = quote || static_cast<unsigned char>(c) < 0x20;
  if (!quote)
    return str;

  std::string out{"\""};
  for (const char c : str) {
    switch (c) {
    case '"':
      out += "\\\"";
      break;
    case '\\':
      out += "\\\\";
      break;
    case '\n':
      out += "\\n";
      break;
    case '\t':
      out += "\\t";
      break;
    case '\r':
      out += "\\r";
      break;
    default:
      if (static_cast<unsigned char>(c) < 0x20) {
        char buf[8];
        std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
        out += buf;
      } else {
        out += c;
      }
    }
  }
  return out + "\"";
}

void writeBinary(std::ofstream& fout,
                 const Eigen::Ref<const Eigen::VectorXd>& vec)
{
  if (vec.size() > 0) {
    fout.write(reinterpret_cast<const char*>(vec.data()),
               static_cast<std::streamsize>(vec.size() * sizeof(double)));
  }
}

std::string loggingModeToString(affine_mpc::MPCLogger::Mode mode)
{
  switch (mode) {
  case MPCLogger::Mode::RawRecoverable:
    return "RawRecoverable";
  case MPCLogger::Mode::Npy:
    return "Npy";
  case MPCLogger::Mode::NpzUncompressed:
    return "NpzUncompressed";
  case MPCLogger::Mode::NpzCompressed:
    return "NpzCompressed";
  }
  return "Unknown";
}

// An option's enum by name, as streamed (e.g. ControlPoints)
template <class Enum> std::string enumName(const Enum value)
{
  std::ostringstream oss;
  oss << value;
  return oss.str();
}

std::string dtypeName(const std::string& descr)
{
  return descr == "<i8" ? "int64" : "float64";
}

std::string makeShapeString(const std::vector<size_t>& shape)
{
  std::ostringstream oss;
  oss << "[";
  for (size_t i{0}; i < shape.size(); ++i) {
    if (i > 0)
      oss << ", ";
    oss << shape[i];
  }
  oss << "]";
  return oss.str();
}

} // namespace

MPCLogger::MPCLogger(const MPC* const mpc,
                     const std::filesystem::path& save_dir,
                     double ts,
                     int prediction_stride,
                     bool log_control_points,
                     const std::string& save_name,
                     MPCLogger::Mode mode) :
    mpc_{mpc},
    state_dim_{mpc_->getStateDim()},
    input_dim_{mpc_->getInputDim()},
    horizon_steps_{mpc_->getHorizonSteps()},
    num_ctrls_{mpc_->getNumControlPoints()},
    spline_degree_{mpc_->getParameterization().degree},
    input_param_{input_dim_, mpc_->getParameterization()},
    ts_{ts},
    prediction_stride_{prediction_stride},
    log_control_points_{log_control_points},
    log_ref_inputs_{mpc_->getOptions().input_cost != InputCostMode::Off},
    ref_inputs_control_points_{log_control_points
                               && mpc_->getOptions().input_cost
                                      == InputCostMode::ControlPoints},
    num_outputs_{mpc_->getOptions().num_outputs},
    logging_mode_{mode},
    save_dir_{save_dir.lexically_normal()},
    save_name_{save_name},
    is_finalized_{false},
    num_logged_steps_{0},
    loop_time_{-1.0},
    mpc_solve_time_{0.0},
    qp_solve_time_{0.0},
    prepare_time_{0.0},
    status_{0},
    iterations_{0},
    x_traj_buf_{state_dim_ * horizon_steps_},
    u_traj_buf_{input_dim_ * horizon_steps_}
{
  if (prediction_stride_ <= 0) {
    strided_k_.push_back(0);
  } else {
    for (int k = 0; k <= horizon_steps_; k += prediction_stride_) {
      strided_k_.push_back(k);
    }
    if (strided_k_.back() != horizon_steps_)
      strided_k_.push_back(horizon_steps_);
  }

  logged_x_dim_ = state_dim_ * strided_k_.size();
  logged_u_dim_ = log_control_points_ ? input_dim_ * num_ctrls_
                                      : input_dim_ * strided_k_.size();
  logged_ref_u_dim_ = ref_inputs_control_points_
                          ? input_dim_ * num_ctrls_
                          : input_dim_ * strided_k_.size();
  logged_y_dim_ = num_outputs_ * strided_k_.size();

  states_out_buf_.resize(logged_x_dim_);
  inputs_out_buf_.resize(logged_u_dim_);
  ref_states_out_buf_.resize(logged_x_dim_);
  ref_inputs_out_buf_.resize(logged_ref_u_dim_);
  outputs_out_buf_.resize(logged_y_dim_);
  ref_outputs_out_buf_.resize(logged_y_dim_);

  // read by load_log() to tell log layouts apart
  setBuiltinMetadata("log_format_version", kLogFormatVersion);
  captureMPCSnapshot();

  std::vector<double> t_pred_offsets(strided_k_.size());
  for (size_t i = 0; i < strided_k_.size(); ++i)
    t_pred_offsets[i] = strided_k_[i] * ts_;

  setBuiltinMetadata("t_pred_offsets", t_pred_offsets);
  setBuiltinMetadata("ts", ts_);
  setBuiltinMetadata("prediction_stride", prediction_stride_);
  setBuiltinMetadata("log_control_points", int{log_control_points_});
  setBuiltinMetadata("logging_mode", loggingModeToString(logging_mode_));

  initRawFiles();
}

MPCLogger::~MPCLogger()
{
  try {
    if (!is_finalized_)
      finalize();
  } catch (const std::exception& e) {
    std::cerr << "[MPCLogger Destructor] Error: " << e.what() << std::endl;
  }
}

void MPCLogger::captureMPCSnapshot()
{
  setBuiltinMetadata("state_dim", mpc_->getStateDim());
  setBuiltinMetadata("input_dim", mpc_->getInputDim());
  setBuiltinMetadata("horizon_steps", mpc_->getHorizonSteps());
  setBuiltinMetadata("formulation",
                     std::string{mpc_->getFormulation() == Formulation::Sparse
                                     ? "sparse"
                                     : "condensed"});
  const Parameterization& param{mpc_->getParameterization()};
  const bool bspline{param.type == Parameterization::Type::BSpline};
  setBuiltinMetadata("parameterization_type",
                     std::string{bspline ? "bspline" : "custom"});
  if (bspline)
    setBuiltinMetadata("spline_degree", param.degree);
  setBuiltinMetadata("num_control_points", mpc_->getNumControlPoints());

  if (bspline)
    setBuiltinMetadata("knots", param.knots);

  // the sampled basis row by row (horizon_steps x num_control_points), for
  // every parameterization, so logged control points can be evaluated offline
  const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
      basis{param.getBasisMatrix()};
  setBuiltinMetadata("basis", Eigen::VectorXd{Eigen::Map<const Eigen::VectorXd>{
                                  basis.data(), basis.size()}});

  const Options& opts{mpc_->getOptions()};
  setBuiltinMetadata("opt_slew_initial_input",
                     static_cast<int>(opts.slew_initial_input));
  setBuiltinMetadata("opt_slew_bounds", enumName(opts.slew_bounds));
  setBuiltinMetadata("opt_state_output_cost", enumName(opts.state_output_cost));
  setBuiltinMetadata("opt_num_outputs", opts.num_outputs);
  setBuiltinMetadata("opt_use_output_feedthrough",
                     static_cast<int>(opts.use_output_feedthrough));
  setBuiltinMetadata("opt_use_linear_cost",
                     static_cast<int>(opts.use_linear_cost));
  setBuiltinMetadata("opt_input_rate_cost", enumName(opts.input_rate_cost));
  setBuiltinMetadata("opt_input_cost", enumName(opts.input_cost));
  setBuiltinMetadata("opt_input_bounds", enumName(opts.input_bounds));
  setBuiltinMetadata("opt_min_refined_intervals", opts.min_refined_intervals);
  setBuiltinMetadata("opt_state_bounds", enumName(opts.state_bounds));
  setBuiltinMetadata("opt_num_general_constraints_hard",
                     opts.num_general_constraints_hard);
  setBuiltinMetadata("opt_num_general_constraints_soft",
                     opts.num_general_constraints_soft);
  setBuiltinMetadata("opt_num_terminal_constraints_hard",
                     opts.num_terminal_constraints_hard);
  setBuiltinMetadata("opt_num_terminal_constraints_soft",
                     opts.num_terminal_constraints_soft);
  setBuiltinMetadata("opt_model", enumName(opts.model));

  // the limits, to plot alongside the trajectories; weights and constraint
  // matrices are left to addMetadata(), since they may change during a run
  setBuiltinMetadata("u_min", mpc_->getInputMin());
  setBuiltinMetadata("u_max", mpc_->getInputMax());
  if (opts.slew_initial_input)
    setBuiltinMetadata("u0_slew", mpc_->getSlewRateInitial());
  if (opts.slew_bounds != SlewBoundMode::Off)
    setBuiltinMetadata("slew_rate", mpc_->getSlewRate());
  if (opts.state_bounds != StateBoundMode::Off) {
    // x_min and x_max have one entry per bounded state
    const std::vector<int>& bounded{mpc_->getBoundedStates()};
    setBuiltinMetadata("bounded_states",
                       std::vector<double>(bounded.begin(), bounded.end()));
    setBuiltinMetadata("x_min", mpc_->getStateMin());
    setBuiltinMetadata("x_max", mpc_->getStateMax());
  }
}

void MPCLogger::addMetadata(const std::string& key,
                            const MetadataValue& value,
                            int precision)
{
  if (isBuiltinKey(key))
    throw std::invalid_argument("[MPCLogger::addMetadata] '" + key
                                + "' is logged by MPCLogger itself; choose "
                                  "another key.");
  setMetadata(key, value, precision);
}

void MPCLogger::setBuiltinMetadata(const std::string& key,
                                   const MetadataValue& value)
{
  assert(isBuiltinKey(key) && "add the key to kBuiltinKeys");
  setMetadata(key, value, -1);
}

void MPCLogger::setMetadata(const std::string& key,
                            const MetadataValue& value,
                            int precision)
{
  if (metadata_registry_.find(key) == metadata_registry_.end())
    metadata_keys_.push_back(key);
  metadata_registry_[key] = {value, precision};
}

void MPCLogger::logStep(double t,
                        const Eigen::Ref<const Eigen::VectorXd>& x0,
                        double loop_time)
{
  if (!mpc_->isSolverInitialized())
    throw std::logic_error("[MPCLogger::logStep] MPC solver must be "
                           "initialized before logging.");
  if (x0.size() != state_dim_)
    throw std::invalid_argument("[MPCLogger::logStep] x0 must have size "
                                + std::to_string(state_dim_) + ", got "
                                + std::to_string(x0.size()) + ".");
  for (const Stream& s : streams_)
    if (!s.set)
      throw std::logic_error("[MPCLogger::logStep] Stream '" + s.name
                             + "' was not set since the last logStep(); set "
                               "every stream with setStream() before each "
                               "step.");
  const SolveInfo info{mpc_->getSolveInfo()};
  loop_time_ = loop_time;
  mpc_solve_time_ = info.mpc_solve_time;
  qp_solve_time_ = info.qp_solve_time;
  prepare_time_ = info.prepare_time;
  status_ = static_cast<std::int64_t>(info.status);
  iterations_ = info.iterations;

  mpc_->getPredictedStateTrajectory(x_traj_buf_);
  const bool strided_input_ref{log_ref_inputs_ && !ref_inputs_control_points_};
  const Options& opts{mpc_->getOptions()};
  const bool sampled_input_ref{opts.input_cost == InputCostMode::Trajectory};
  // the sampled inputs are also needed for the outputs' D_k u_k
  const bool feedthrough{num_outputs_ > 0 && opts.use_output_feedthrough};

  if (log_control_points_) {
    mpc_->getInputControlPoints(inputs_out_buf_);
    if (ref_inputs_control_points_)
      ref_inputs_out_buf_ = mpc_->getReferenceInputControlPoints();
  }
  if (!log_control_points_ || feedthrough)
    mpc_->getInputTrajectory(u_traj_buf_);

  for (size_t i = 0; i < strided_k_.size(); ++i) {
    const int k{strided_k_[i]};
    const auto i_idx{static_cast<Eigen::Index>(i)};

    if (k == 0) {
      states_out_buf_.head(state_dim_) = x0;
      ref_states_out_buf_.head(state_dim_) =
          mpc_->getReferenceStateTrajectory().head(state_dim_);
    } else {
      states_out_buf_.segment(i_idx * state_dim_, state_dim_) =
          x_traj_buf_.segment((k - 1) * state_dim_, state_dim_);
      ref_states_out_buf_.segment(i_idx * state_dim_, state_dim_) =
          mpc_->getReferenceStateTrajectory().segment((k - 1) * state_dim_,
                                                      state_dim_);
    }

    const Eigen::Index u_idx{std::min(k, horizon_steps_ - 1)};
    if (!log_control_points_) {
      inputs_out_buf_.segment(i_idx * input_dim_, input_dim_) =
          u_traj_buf_.segment(u_idx * input_dim_, input_dim_);
    }

    if (strided_input_ref && sampled_input_ref) {
      ref_inputs_out_buf_.segment(i_idx * input_dim_, input_dim_) =
          mpc_->getReferenceInputTrajectory().segment(u_idx * input_dim_,
                                                      input_dim_);
    } else if (strided_input_ref) {
      input_param_.evaluate(
          u_idx, mpc_->getReferenceInputControlPoints(),
          ref_inputs_out_buf_.segment(i_idx * input_dim_, input_dim_));
    }

    if (num_outputs_ > 0)
      logOutputs(i_idx, k, feedthrough);
  }

  writeStep(t);
}

void MPCLogger::logOutputs(const Eigen::Index i, const int k, bool feedthrough)
{
  // C holds C_0, ..., C_T and D holds D_0, ..., D_{T-1} side by side with a
  // time-varying model, else the shared C and D
  const bool varying{mpc_->getOptions().model == ModelVariation::TimeVarying};
  const Eigen::Index p{num_outputs_};
  auto y_k{outputs_out_buf_.segment(i * p, p)};
  y_k.noalias() = mpc_->getOutputStateMatrix().middleCols(
                      varying ? k * state_dim_ : 0, state_dim_)
                  * states_out_buf_.segment(i * state_dim_, state_dim_);
  if (feedthrough && k < horizon_steps_) {
    y_k.noalias() += mpc_->getOutputInputMatrix().middleCols(
                         varying ? k * input_dim_ : 0, input_dim_)
                     * u_traj_buf_.segment(k * input_dim_, input_dim_);
  }
  ref_outputs_out_buf_.segment(i * p, p) =
      mpc_->getReferenceOutputTrajectory().segment(k * p, p);
}

int MPCLogger::addStream(const std::string& name,
                         const int size,
                         const StreamType type)
{
  if (is_finalized_ || num_logged_steps_ > 0)
    throw std::logic_error("[MPCLogger::addStream] Streams must be added "
                           "before the first logStep() and finalize().");
  const bool valid_name{
      !name.empty() && std::all_of(name.begin(), name.end(), [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) || c == '_';
      })};
  if (!valid_name)
    throw std::invalid_argument("[MPCLogger::addStream] The name '" + name
                                + "' must be letters, digits, and "
                                  "underscores.");
  for (const Stream& s : streams_)
    if (s.name == name)
      throw std::invalid_argument("[MPCLogger::addStream] A stream named '"
                                  + name + "' was already added.");
  if (size <= 0)
    throw std::invalid_argument(
        "[MPCLogger::addStream] size must be positive, got "
        + std::to_string(size) + ".");

  Stream s{name, size, type, {}, {}, false, {}};
  if (type == StreamType::Int64)
    s.int_values.assign(static_cast<std::size_t>(size), 0);
  else
    s.values.setZero(size);
  const std::filesystem::path path{rawDataPath(kStreamPrefix + name)};
  s.bin.open(path, std::ios::binary | std::ios::out);
  if (!s.bin.is_open())
    throw std::runtime_error("[MPCLogger] Failed to open raw payload file: "
                             + path.string());
  streams_.push_back(std::move(s));
  // so a log that is never finalized can still be loaded with the stream
  writeStagingInfoFile(buildPayloadEntries(),
                       rawDirPath() / "staging_info.yaml");
  return static_cast<int>(streams_.size()) - 1;
}

void MPCLogger::setStream(const int stream,
                          const Eigen::Ref<const Eigen::VectorXd>& values)
{
  if (stream < 0 || stream >= static_cast<int>(streams_.size()))
    throw std::invalid_argument("[MPCLogger::setStream] Unknown stream handle "
                                + std::to_string(stream) + ".");
  Stream& s{streams_[static_cast<std::size_t>(stream)]};
  if (values.size() != s.size)
    throw std::invalid_argument("[MPCLogger::setStream] Stream '" + s.name
                                + "' has size " + std::to_string(s.size)
                                + ", got " + std::to_string(values.size())
                                + ".");
  if (s.type == StreamType::Float64) {
    s.values = values;
  } else {
    // within the int64 range (2^63), where llround is defined
    constexpr double limit{9.2e18};
    for (Eigen::Index i{0}; i < values.size(); ++i) {
      if (!(std::abs(values(i)) < limit))
        throw std::invalid_argument("[MPCLogger::setStream] Stream '" + s.name
                                    + "' is int64, so its values must be "
                                      "finite and within the int64 range.");
      s.int_values[static_cast<std::size_t>(i)] = std::llround(values(i));
    }
  }
  s.set = true;
}

void MPCLogger::setStream(const int stream, const double value)
{
  setStream(stream, Eigen::Matrix<double, 1, 1>{value});
}

void MPCLogger::finalize()
{
  if (is_finalized_)
    return;

  closeRawFiles();
  const std::vector<PayloadEntry> payloads = buildPayloadEntries();

  switch (logging_mode_) {
  case MPCLogger::Mode::RawRecoverable:
    finalizeRawRecoverable(payloads);
    return;
  case MPCLogger::Mode::Npy:
    finalizeNpy(payloads);
    return;
  case MPCLogger::Mode::NpzUncompressed:
    finalizeNpz(payloads, false);
    return;
  case MPCLogger::Mode::NpzCompressed:
    finalizeNpz(payloads, true);
    return;
  }
}

void MPCLogger::initRawFiles()
{
  std::filesystem::create_directories(save_dir_);

  const std::filesystem::path raw_dir = rawDirPath();
  if (std::filesystem::exists(raw_dir))
    std::filesystem::remove_all(raw_dir);
  std::filesystem::create_directories(raw_dir);

  auto open_bin = [&](std::ofstream& fout, const std::string& name) {
    fout.open(rawDataPath(name), std::ios::binary | std::ios::out);
    if (!fout.is_open()) {
      throw std::runtime_error("[MPCLogger] Failed to open raw payload file: "
                               + rawDataPath(name).string());
    }
  };

  open_bin(time_bin_, "time");
  open_bin(loop_time_bin_, "loop_time");
  open_bin(mpc_solve_time_bin_, "mpc_solve_time");
  open_bin(qp_solve_time_bin_, "qp_solve_time");
  open_bin(prepare_time_bin_, "prepare_time");
  open_bin(status_bin_, "status");
  open_bin(iterations_bin_, "iterations");
  open_bin(states_bin_, "states");
  open_bin(inputs_bin_, "inputs");
  open_bin(ref_states_bin_, "ref_states");
  if (log_ref_inputs_)
    open_bin(ref_inputs_bin_, "ref_inputs");
  if (num_outputs_ > 0) {
    open_bin(outputs_bin_, "outputs");
    open_bin(ref_outputs_bin_, "ref_outputs");
  }

  // written up front so the payloads can still be loaded if the process ends
  // before finalize()
  writeParamFileToPath(raw_dir / "params.yaml");
  writeMetaNpzFile(raw_dir / "meta.npz");
  writeStagingInfoFile(buildPayloadEntries(), raw_dir / "staging_info.yaml");
}

void MPCLogger::closeRawFiles()
{
  time_bin_.close();
  loop_time_bin_.close();
  mpc_solve_time_bin_.close();
  qp_solve_time_bin_.close();
  prepare_time_bin_.close();
  status_bin_.close();
  iterations_bin_.close();
  states_bin_.close();
  inputs_bin_.close();
  ref_states_bin_.close();
  if (ref_inputs_bin_.is_open())
    ref_inputs_bin_.close();
  if (outputs_bin_.is_open())
    outputs_bin_.close();
  if (ref_outputs_bin_.is_open())
    ref_outputs_bin_.close();
  for (Stream& s : streams_)
    if (s.bin.is_open())
      s.bin.close();
}

std::vector<MPCLogger::PayloadEntry> MPCLogger::buildPayloadEntries() const
{
  const size_t N{num_logged_steps_};
  const size_t K{strided_k_.size()};
  const size_t n{static_cast<size_t>(state_dim_)};
  const size_t m{static_cast<size_t>(input_dim_)};
  const size_t nc{static_cast<size_t>(num_ctrls_)};

  std::vector<PayloadEntry> payloads;
  payloads.push_back({"time", rawDataPath("time"), rawHeaderPath("time"), {N}});
  for (const char* name :
       {"loop_time", "mpc_solve_time", "qp_solve_time", "prepare_time"})
    payloads.push_back({name, rawDataPath(name), rawHeaderPath(name), {N}});
  for (const char* name : {"status", "iterations"})
    payloads.push_back(
        {name, rawDataPath(name), rawHeaderPath(name), {N}, "<i8"});

  if (K == 1) {
    payloads.push_back(
        {"states", rawDataPath("states"), rawHeaderPath("states"), {N, n}});
    payloads.push_back({"ref_states",
                        rawDataPath("ref_states"),
                        rawHeaderPath("ref_states"),
                        {N, n}});
  } else {
    payloads.push_back(
        {"states", rawDataPath("states"), rawHeaderPath("states"), {N, K, n}});
    payloads.push_back({"ref_states",
                        rawDataPath("ref_states"),
                        rawHeaderPath("ref_states"),
                        {N, K, n}});
  }

  const std::vector<size_t> control_point_shape{N, nc, m};
  const std::vector<size_t> strided_shape{
      K == 1 ? std::vector<size_t>{N, m} : std::vector<size_t>{N, K, m}};

  payloads.push_back(
      {"inputs", rawDataPath("inputs"), rawHeaderPath("inputs"),
       log_control_points_ ? control_point_shape : strided_shape});
  if (log_ref_inputs_) {
    payloads.push_back(
        {"ref_inputs", rawDataPath("ref_inputs"), rawHeaderPath("ref_inputs"),
         ref_inputs_control_points_ ? control_point_shape : strided_shape});
  }
  if (num_outputs_ > 0) {
    const size_t p{static_cast<size_t>(num_outputs_)};
    const std::vector<size_t> shape{K == 1 ? std::vector<size_t>{N, p}
                                           : std::vector<size_t>{N, K, p}};
    for (const char* name : {"outputs", "ref_outputs"})
      payloads.push_back({name, rawDataPath(name), rawHeaderPath(name), shape});
  }
  for (const Stream& s : streams_) {
    const std::string name{kStreamPrefix + s.name};
    payloads.push_back({name,
                        rawDataPath(name),
                        rawHeaderPath(name),
                        {N, static_cast<size_t>(s.size)},
                        s.type == StreamType::Int64 ? "<i8" : "<f8"});
  }

  return payloads;
}

void MPCLogger::cleanupRawDirectory() const
{
  const std::filesystem::path raw_dir = rawDirPath();
  if (std::filesystem::exists(raw_dir))
    std::filesystem::remove_all(raw_dir);
}

void MPCLogger::finalizeRawRecoverable(
    const std::vector<PayloadEntry>& payloads)
{
  const std::filesystem::path raw_dir = rawDirPath();
  for (const auto& payload : payloads)
    NpyWriter::writeHeader(payload.header_path, payload.shape, payload.descr);

  writeParamFileToPath(raw_dir / "params.yaml");
  writeMetaNpzFile(raw_dir / "meta.npz");
  writeDataInfoFile(payloads, raw_dir / "data_info.yaml");
  std::filesystem::remove(raw_dir / "staging_info.yaml");
  is_finalized_ = true;
}

void MPCLogger::finalizeNpy(const std::vector<PayloadEntry>& payloads)
{
  const std::filesystem::path npy_dir = npyDirPath();
  try {
    writeNpyOutputs(payloads, npy_dir);
    writeMetaNpzFile(npy_dir / "meta.npz");
    writeParamFileToPath(paramFilePath());
    cleanupRawDirectory();
    is_finalized_ = true;
  } catch (...) {
    if (std::filesystem::exists(npy_dir))
      std::filesystem::remove_all(npy_dir);
    throw;
  }
}

void MPCLogger::finalizeNpz(const std::vector<PayloadEntry>& payloads,
                            bool compress)
{
  const std::filesystem::path archive_path = npzPath();
  const std::filesystem::path npy_dir = npyDirPath();

  try {
    writeNpzFromPayloads(payloads, archive_path, compress);
    writeParamFileToPath(paramFilePath());
    cleanupRawDirectory();
    is_finalized_ = true;
    return;
  } catch (const std::overflow_error& exc) {
    if (std::filesystem::exists(archive_path))
      std::filesystem::remove(archive_path);

    try {
      writeNpyOutputs(payloads, npy_dir);
      writeMetaNpzFile(npy_dir / "meta.npz");
      writeParamFileToPath(paramFilePath());
      cleanupRawDirectory();
      is_finalized_ = true;
    } catch (...) {
      if (std::filesystem::exists(npy_dir))
        std::filesystem::remove_all(npy_dir);
      throw;
    }

    throw std::runtime_error(
        std::string{
            "[MPCLogger::finalize] NPZ packaging exceeded ZIP32 limits: "}
        + exc.what() + ". Wrote fallback NPY files to " + npy_dir.string()
        + " and removed staged raw payload files.");
  } catch (...) {
    if (std::filesystem::exists(archive_path))
      std::filesystem::remove(archive_path);
    throw;
  }
}

void MPCLogger::writeNpzFromPayloads(const std::vector<PayloadEntry>& payloads,
                                     const std::filesystem::path& npz_path,
                                     bool compress) const
{
  NpzWriter writer(npz_path, compress ? NpzWriter::CompressionMode::Deflated
                                      : NpzWriter::CompressionMode::Stored);
  for (const auto& payload : payloads)
    writer.addArrayFromFile(payload.name, payload.data_path, payload.shape,
                            payload.descr);
  addMetadataEntries(writer);
  writer.finalize();
}

void MPCLogger::writeMetaNpzFile(const std::filesystem::path& path) const
{
  NpzWriter writer(path, NpzWriter::CompressionMode::Stored);
  addMetadataEntries(writer);
  writer.finalize();
}

void MPCLogger::addMetadataEntries(NpzWriter& writer) const
{
  for (const auto& key : metadata_keys_) {
    const auto& entry = metadata_registry_.at(key);
    std::visit(
        [&](auto&& arg) {
          using T = std::decay_t<decltype(arg)>;
          if constexpr (std::is_same_v<T, int>) {
            writer.addScalar("meta_" + key, static_cast<std::int32_t>(arg));
          } else if constexpr (std::is_same_v<T, double>) {
            writer.addScalar("meta_" + key, arg);
          } else if constexpr (std::is_same_v<T, Eigen::VectorXd>) {
            writer.addArray("meta_" + key, arg.data(),
                            {static_cast<size_t>(arg.size())});
          } else if constexpr (std::is_same_v<T, std::vector<double>>) {
            writer.addArray("meta_" + key, arg.data(), {arg.size()});
          } else if constexpr (std::is_same_v<T, std::string>) {
            writer.addString("meta_" + key, arg);
          }
        },
        entry.value);
  }
}

void MPCLogger::writeNpyOutputs(const std::vector<PayloadEntry>& payloads,
                                const std::filesystem::path& npy_dir) const
{
  if (std::filesystem::exists(npy_dir))
    std::filesystem::remove_all(npy_dir);
  std::filesystem::create_directories(npy_dir);

  for (const auto& payload : payloads) {
    NpyWriter::writeArrayFromFile(npy_dir / (payload.name + ".npy"),
                                  payload.data_path, payload.shape,
                                  payload.descr);
  }
}

void MPCLogger::writeDataInfoFile(
    const std::vector<PayloadEntry>& payloads,
    const std::filesystem::path& data_info_path) const
{
  const std::filesystem::path tmp_path = data_info_path.string() + ".tmp";
  std::ofstream fout{tmp_path};
  if (!fout.is_open()) {
    throw std::runtime_error("[MPCLogger] Failed to open data info file: "
                             + tmp_path.string());
  }

  fout << "format_version: 1\n";
  fout << "mode: " << loggingModeToString(logging_mode_) << "\n";
  fout << "save_name: " << save_name_ << "\n";
  fout << "num_logged_steps: " << num_logged_steps_ << "\n";
  fout << "payloads:\n";
  for (const auto& payload : payloads) {
    fout << "  - name: " << payload.name << "\n";
    fout << "    data_file: " << payload.data_path.filename().string() << "\n";
    fout << "    header_file: " << payload.header_path.filename().string()
         << "\n";
    fout << "    dtype: " << dtypeName(payload.descr) << "\n";
    fout << "    shape: " << makeShapeString(payload.shape) << "\n";
    fout << "    endianness: little\n";
    fout << "    fortran_order: false\n";
  }

  fout.close();
  if (!fout) {
    throw std::runtime_error("[MPCLogger] Failed while writing data info file: "
                             + tmp_path.string());
  }

  if (std::filesystem::exists(data_info_path))
    std::filesystem::remove(data_info_path);
  std::filesystem::rename(tmp_path, data_info_path);
}

void MPCLogger::writeStagingInfoFile(
    const std::vector<PayloadEntry>& payloads,
    const std::filesystem::path& staging_info_path) const
{
  std::ofstream fout{staging_info_path};
  if (!fout.is_open()) {
    throw std::runtime_error("[MPCLogger] Failed to open staging info file: "
                             + staging_info_path.string());
  }

  // each `<name>.bin` holds rows of row_shape, one per logged step, of the
  // payload's dtype (float64 unless listed under dtypes)
  fout << "format_version: 1\n";
  fout << "mode: " << loggingModeToString(logging_mode_) << "\n";
  fout << "save_name: " << formatString(save_name_) << "\n";
  fout << "row_shapes:\n";
  for (const auto& payload : payloads) {
    fout << "  " << payload.name << ": "
         << makeShapeString({payload.shape.begin() + 1, payload.shape.end()})
         << "\n";
  }
  fout << "dtypes:\n";
  for (const auto& payload : payloads)
    if (payload.descr != "<f8")
      fout << "  " << payload.name << ": " << dtypeName(payload.descr) << "\n";

  fout.close();
  if (!fout) {
    throw std::runtime_error(
        "[MPCLogger] Failed while writing staging info file: "
        + staging_info_path.string());
  }
}

void MPCLogger::writeParamFile(const std::filesystem::path& filename)
{
  writeParamFileToPath(filename.empty() ? paramFilePath()
                                        : save_dir_ / filename);
}

void MPCLogger::writeParamFileToPath(const std::filesystem::path& path) const
{
  if (path.has_parent_path())
    std::filesystem::create_directories(path.parent_path());

  std::ofstream fout{path};
  fout << std::boolalpha;
  for (const auto& key : metadata_keys_) {
    const auto& entry = metadata_registry_.at(key);
    fout << key << ": ";
    std::visit(
        [&](auto&& arg) {
          using T = std::decay_t<decltype(arg)>;
          if constexpr (std::is_same_v<T, std::string>) {
            fout << formatString(arg) << "\n";
          } else if constexpr (std::is_same_v<T, int>
                               || std::is_same_v<T, double>) {
            if (entry.precision >= 0 && std::is_same_v<T, double>) {
              // a separate stream, so the precision does not carry over to
              // later entries
              std::ostringstream oss;
              oss << std::fixed << std::setprecision(entry.precision) << arg;
              fout << oss.str() << "\n";
            } else {
              fout << arg << "\n";
            }
          } else if constexpr (std::is_same_v<T, Eigen::VectorXd>) {
            fout << vec2Str(arg, entry.precision) << "\n";
          } else if constexpr (std::is_same_v<T, std::vector<double>>) {
            const Eigen::VectorXd v =
                Eigen::Map<const Eigen::VectorXd>(arg.data(), arg.size());
            fout << vec2Str(v, entry.precision) << "\n";
          }
        },
        entry.value);
  }
}

void MPCLogger::writeStep(double t)
{
  time_bin_.write(reinterpret_cast<const char*>(&t), sizeof(double));
  loop_time_bin_.write(reinterpret_cast<const char*>(&loop_time_),
                       sizeof(double));
  mpc_solve_time_bin_.write(reinterpret_cast<const char*>(&mpc_solve_time_),
                            sizeof(double));
  qp_solve_time_bin_.write(reinterpret_cast<const char*>(&qp_solve_time_),
                           sizeof(double));
  prepare_time_bin_.write(reinterpret_cast<const char*>(&prepare_time_),
                          sizeof(double));
  status_bin_.write(reinterpret_cast<const char*>(&status_),
                    sizeof(std::int64_t));
  iterations_bin_.write(reinterpret_cast<const char*>(&iterations_),
                        sizeof(std::int64_t));
  writeBinary(states_bin_, states_out_buf_);
  writeBinary(inputs_bin_, inputs_out_buf_);
  writeBinary(ref_states_bin_, ref_states_out_buf_);
  if (log_ref_inputs_)
    writeBinary(ref_inputs_bin_, ref_inputs_out_buf_);
  if (num_outputs_ > 0) {
    writeBinary(outputs_bin_, outputs_out_buf_);
    writeBinary(ref_outputs_bin_, ref_outputs_out_buf_);
  }
  for (Stream& s : streams_) {
    if (s.type == StreamType::Int64)
      s.bin.write(reinterpret_cast<const char*>(s.int_values.data()),
                  static_cast<std::streamsize>(s.int_values.size()
                                               * sizeof(std::int64_t)));
    else
      writeBinary(s.bin, s.values);
    s.set = false;
  }
  ++num_logged_steps_;
}

std::filesystem::path MPCLogger::paramFilePath() const
{
  return save_dir_ / (save_name_ + "_params.yaml");
}

std::filesystem::path MPCLogger::rawDirPath() const
{
  return save_dir_ / (save_name_ + "_raw");
}

std::filesystem::path MPCLogger::rawDataPath(const std::string& name) const
{
  return rawDirPath() / (name + ".bin");
}

std::filesystem::path MPCLogger::rawHeaderPath(const std::string& name) const
{
  return rawDirPath() / (name + ".npyh");
}

std::filesystem::path MPCLogger::npyDirPath() const
{
  return save_dir_ / (save_name_ + "_npy");
}

std::filesystem::path MPCLogger::npzPath() const
{
  return save_dir_ / (save_name_ + ".npz");
}

} // namespace affine_mpc
