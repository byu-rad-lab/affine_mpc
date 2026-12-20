#include "affine_mpc/mpc.hpp"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/SparseCore>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "affine_mpc/detail/vector_parameterization.hpp"
#include "affine_mpc/parameterization.hpp"
#ifdef AFFINE_MPC_WITH_DAQP
#include "affine_mpc/daqp_solver.hpp"
#endif
#include "affine_mpc/solve_status.hpp"
#include "eigen_compat.hpp" // remove this once Eigen 3.5 is required
#include "formulation.hpp"
#include "qp_builder.hpp"

using namespace Eigen;
// revert back to this once Eigen 3.5 is required
// namespace ph = Eigen::placeholders;

namespace affine_mpc {

namespace { // utilities for this file

constexpr int validateStateDim(int state_dim)
{
  if (state_dim <= 0)
    throw std::invalid_argument(
        "[MPC::validateStateDim] state_dim must be positive.");
  return state_dim;
}

constexpr int validateInputDim(int input_dim)
{
  if (input_dim <= 0)
    throw std::invalid_argument(
        "[MPC::validateInputDim] input_dim must be positive.");
  return input_dim;
}

// The bounded states need state bounds and must be valid indices.
// Slew bounds on control points rely on B-spline properties.
const Options& validateOptions(const Options& opts,
                               int state_dim,
                               const Parameterization& param)
{
  if (opts.state_bounds == StateBoundMode::Off && !opts.bounded_states.empty())
    throw std::invalid_argument(
        "[MPC::validateOptions] bounded_states requires state_bounds "
        "(StateBoundMode::Hard or Soft).");
  int previous{-1};
  for (const int i : opts.bounded_states) {
    if (i <= previous || i >= state_dim)
      throw std::invalid_argument(
          "[MPC::validateOptions] bounded_states must be strictly "
          "increasing state indices in [0, state_dim).");
    previous = i;
  }
  if (opts.num_outputs < 0
      || (opts.num_outputs > 0)
             != detail::tracksOutputs(opts.state_output_cost))
    throw std::invalid_argument(
        "[MPC::validateOptions] num_outputs must be positive exactly when the "
        "outputs are tracked (state_output_cost is Outputs or "
        "StatesAndOutputs) and zero otherwise.");
  if (opts.use_output_feedthrough
      && !detail::tracksOutputs(opts.state_output_cost))
    throw std::invalid_argument(
        "[MPC::validateOptions] use_output_feedthrough requires tracked "
        "outputs (state_output_cost is Outputs or StatesAndOutputs).");
  if (opts.min_refined_intervals < 0)
    throw std::invalid_argument(
        "[MPC::validateOptions] min_refined_intervals must not be negative.");
  if (opts.num_general_constraints_hard < 0
      || opts.num_general_constraints_soft < 0
      || opts.num_terminal_constraints_hard < 0
      || opts.num_terminal_constraints_soft < 0)
    throw std::invalid_argument(
        "[MPC::validateOptions] The numbers of general and terminal "
        "constraints must be non-negative.");
  if (opts.slew_bounds == SlewBoundMode::ControlPoints
      && param.type != Parameterization::Type::BSpline)
    throw std::invalid_argument(
        "[MPC::validateOptions] SlewBoundMode::ControlPoints requires a "
        "B-spline parameterization: differences of custom basis coefficients "
        "do not bound input changes (use SlewBoundMode::Trajectory).");
  if (opts.input_rate_cost == InputRateCostMode::ControlPoints
      && param.type != Parameterization::Type::BSpline)
    throw std::invalid_argument(
        "[MPC::validateOptions] InputRateCostMode::ControlPoints requires a "
        "B-spline parameterization: differences of custom basis coefficients "
        "are not input changes (use InputRateCostMode::Trajectory).");
  return opts;
}

// Size checks for setters, which are not on the solve path. The message is
// only built when the check fails.
void validateSize(Index size,
                  Index expected,
                  const char* func,
                  const char* name)
{
  if (size != expected)
    throw std::invalid_argument(std::string{"[MPC::"} + func + "] " + name
                                + " must have size " + std::to_string(expected)
                                + ", got " + std::to_string(size) + ".");
}

// Weights and penalties: finite and non-negative (a NaN fails both)
bool isWeight(const Ref<const VectorXd>& w)
{
  return w.allFinite() && (w.array() >= 0.0).all();
}

// Penalties of soft limits or constraints: `size` each, weights
void validatePenalties(const Ref<const VectorXd>& l1,
                       const Ref<const VectorXd>& l2,
                       const Index size,
                       const char* func)
{
  validateSize(l1.size(), size, func, "l1");
  validateSize(l2.size(), size, func, "l2");
  if (!isWeight(l1) || !isWeight(l2))
    throw std::invalid_argument(std::string{"[MPC::"} + func
                                + "] Penalties must be finite and "
                                  "non-negative.");
}

void validateShape(const Ref<const MatrixXd>& mat,
                   Index rows,
                   Index cols,
                   const char* func,
                   const char* name)
{
  if (mat.rows() != rows || mat.cols() != cols)
    throw std::invalid_argument(
        std::string{"[MPC::"} + func + "] " + name + " must be "
        + std::to_string(rows) + "x" + std::to_string(cols) + ", got "
        + std::to_string(mat.rows()) + "x" + std::to_string(mat.cols()) + ".");
}

// A per-step trajectory is a stacked vector (dim * steps) or a dim x steps
// matrix with one column per step, which have the same memory when the
// matrix's columns are contiguous. Returns whether it is the stacked vector.
bool validateSteps(Index rows,
                   Index cols,
                   Index dim,
                   Index steps,
                   const char* func,
                   const char* name)
{
  const bool stacked{rows == dim * steps && cols == 1};
  if (!stacked && (rows != dim || cols != steps))
    throw std::invalid_argument(
        std::string{"[MPC::"} + func + "] " + name + " must be "
        + std::to_string(dim * steps) + "x1 or " + std::to_string(dim) + "x"
        + std::to_string(steps) + ", got " + std::to_string(rows) + "x"
        + std::to_string(cols) + ".");
  return stacked;
}

// A per-step trajectory viewed as the dim x steps matrix, column k is step k
using StepView = Map<const MatrixXd, 0, OuterStride<>>;

StepView stepView(const Ref<const MatrixXd>& src,
                  Index dim,
                  Index steps,
                  const char* func,
                  const char* name)
{
  const bool stacked{
      validateSteps(src.rows(), src.cols(), dim, steps, func, name)};
  return {src.data(), dim, steps,
          OuterStride<>{stacked ? dim : src.outerStride()}};
}

// Copy a per-step trajectory into stacked storage: one linear copy when its
// columns are contiguous (any vector, whole matrix, or Map); only a block of
// a larger matrix is copied column by column.
void copySteps(const StepView& src, Ref<VectorXd> dst)
{
  if (src.outerStride() == src.rows())
    dst = Map<const VectorXd>{src.data(), src.size()};
  else
    Map<MatrixXd>{dst.data(), src.rows(), src.cols()} = src;
}

// The stacked vector inside a caller's per-step output (a stacked vector or a
// dim x steps matrix). Its columns must be contiguous: a block of a larger
// matrix with fewer rows is rejected instead of written through a buffer.
Map<VectorXd> stackedOutput(Ref<MatrixXd> dst,
                            Index dim,
                            Index steps,
                            const char* func,
                            const char* name)
{
  const bool stacked{
      validateSteps(dst.rows(), dst.cols(), dim, steps, func, name)};
  if (!stacked && dst.outerStride() != dim)
    throw std::invalid_argument(
        std::string{"[MPC::"} + func + "] " + name
        + " must have contiguous columns, not be a block of a larger "
          "matrix with more rows.");
  return {dst.data(), dim * steps};
}

// Checks a terminal state weight given as its diagonal (n x 1) or in full
// (n x n). Only one with off-diagonal entries needs the symmetry and
// eigenvalue checks, which allocate.
void validateTerminalWeight(const Ref<const MatrixXd>& Qf,
                            const Index n,
                            const char* func)
{
  const bool is_vector{Qf.rows() == n && Qf.cols() == 1};
  if (!is_vector && (Qf.rows() != n || Qf.cols() != n))
    throw std::invalid_argument(std::string{"[MPC::"} + func + "] Qf must be "
                                + std::to_string(n) + "x1 (its diagonal) or "
                                + std::to_string(n) + "x" + std::to_string(n)
                                + ", got " + std::to_string(Qf.rows()) + "x"
                                + std::to_string(Qf.cols()) + ".");
  if (!Qf.allFinite())
    throw std::invalid_argument(std::string{"[MPC::"} + func
                                + "] Qf must be finite.");
  if (is_vector || Qf.isDiagonal(0.0)) {
    if ((is_vector ? Qf.col(0).minCoeff() : Qf.diagonal().minCoeff()) < 0.0)
      throw std::invalid_argument(std::string{"[MPC::"} + func
                                  + "] Qf must have a non-negative diagonal.");
    return;
  }
  const double scale{Qf.cwiseAbs().maxCoeff()};
  if ((Qf - Qf.transpose()).cwiseAbs().maxCoeff() > 1e-10 * scale)
    throw std::invalid_argument(std::string{"[MPC::"} + func
                                + "] Qf must be symmetric.");
  // rounding can leave a positive semidefinite Qf (e.g. a computed one) with
  // slightly negative eigenvalues
  const double tol{100.0 * n * std::numeric_limits<double>::epsilon() * scale};
  const SelfAdjointEigenSolver<MatrixXd> eig{0.5 * (Qf + Qf.transpose()),
                                             EigenvaluesOnly};
  if (eig.info() != Success || eig.eigenvalues().minCoeff() < -tol)
    throw std::invalid_argument(std::string{"[MPC::"} + func
                                + "] Qf must be positive semidefinite.");
}

// Stores a terminal state weight checked by validateTerminalWeight() as the
// full matrix, without allocating: its symmetric part, which is exactly a
// diagonal Qf, with diagonal entries that rounding left slightly negative
// (within the eigenvalue check's tolerance) clamped to zero.
void storeTerminalWeight(const Ref<const MatrixXd>& Qf, MatrixXd& dst)
{
  if (Qf.cols() == 1)
    dst = Qf.col(0).asDiagonal();
  else {
    dst = 0.5 * (Qf + Qf.transpose());
    dst.diagonal() = dst.diagonal().cwiseMax(0.0);
  }
}

// Validate and store general constraints; returns whether Hx or Hu changed
bool setGeneralConstraintData(detail::GeneralConstraintData& c,
                              const Ref<const MatrixXd>& Hx,
                              const Ref<const MatrixXd>& Hu,
                              const Ref<const VectorXd>& h_min,
                              const Ref<const VectorXd>& h_max,
                              const char* func)
{
  const Index p{c.Hx.rows()};
  validateShape(Hx, p, c.Hx.cols(), func, "Hx");
  validateShape(Hu, p, c.Hu.cols(), func, "Hu");
  validateSize(h_min.size(), p, func, "h_min");
  validateSize(h_max.size(), p, func, "h_max");
  if ((h_min.array() > h_max.array()).any())
    throw std::invalid_argument(std::string{"[MPC::"} + func
                                + "] h_min cannot be greater than h_max.");
  c.h_min = h_min;
  c.h_max = h_max;
  // new matrices refactor, so only report them when they changed
  if (c.Hx == Hx && c.Hu == Hu)
    return false;
  c.Hx = Hx;
  c.Hu = Hu;
  return true;
}

// Validate and store terminal constraints; returns whether Hf changed
bool setTerminalConstraintData(detail::TerminalConstraintData& c,
                               const Ref<const MatrixXd>& Hf,
                               const Ref<const VectorXd>& hf_min,
                               const Ref<const VectorXd>& hf_max,
                               const char* func)
{
  const Index p{c.Hf.rows()};
  validateShape(Hf, p, c.Hf.cols(), func, "Hf");
  validateSize(hf_min.size(), p, func, "hf_min");
  validateSize(hf_max.size(), p, func, "hf_max");
  if ((hf_min.array() > hf_max.array()).any())
    throw std::invalid_argument(std::string{"[MPC::"} + func
                                + "] hf_min cannot be greater than hf_max.");
  c.hf_min = hf_min;
  c.hf_max = hf_max;
  if (c.Hf == Hf)
    return false;
  c.Hf = Hf;
  return true;
}

// Throw if the constraints a setter or getter names are not enabled
void requireConstraints(const int count, const char* func, const char* option)
{
  if (count == 0)
    throw std::logic_error(std::string{"[MPC::"} + func
                           + "] Constraints are not enabled (" + option
                           + " is zero).");
}

} // namespace

MPC::MPC(int state_dim,
         int input_dim,
         const Parameterization& param,
         const Options& opts,
         Formulation formulation) :
    state_dim_{validateStateDim(state_dim)},
    input_dim_{validateInputDim(input_dim)},
    horizon_steps_{param.horizon_steps},
    num_ctrl_pts_{param.num_control_points},
    x_traj_dim_{state_dim * param.horizon_steps},
    u_traj_dim_{input_dim * param.horizon_steps},
    ctrls_dim_{input_dim * param.num_control_points},
    opts_{validateOptions(opts, state_dim_, param)},
    input_param_{input_dim_, param},
    bounded_states_{detail::boundedStates(opts_, state_dim_)},
    solution_map_{nullptr, 0},
    solver_{nullptr},
    data_{state_dim_, input_dim_, horizon_steps_, num_ctrl_pts_, opts_},
    // nothing is in the QP yet, so initializeSolver() assembles everything
    pending_{DataChangeSet::all()},
    model_set_{false},
    model_from_continuous_{false},
    u_lims_set_{false},
    x_lims_set_{false},
    x_penalties_set_{false},
    output_set_{false},
    general_hard_set_{false},
    general_soft_set_{false},
    terminal_hard_set_{false},
    terminal_soft_set_{false},
    general_penalties_set_{false},
    terminal_penalties_set_{false},
    slew0_rate_set_{false},
    slew_rate_set_{false},
    solver_initialized_{false},
    model_sparsity_{ModelSparsity::InitialNonzeros},
    mpc_solve_time_{0.0},
    prepare_time_{0.0},
    unsolved_prepare_time_{0.0},
    discretizer_{state_dim_, input_dim_},
    formulation_{formulation},
    qp_builder_{std::make_unique<detail::QPBuilder>(
        formulation, state_dim_, input_param_, opts_)}
{
  qp_builder_->writeConstantParts(data_);
}

MPC::MPC(int state_dim,
         int input_dim,
         const Parameterization& param,
         Formulation formulation) :
    MPC(state_dim, input_dim, param, Options{}, formulation)
{}

MPC::MPC(int state_dim,
         int input_dim,
         int horizon_steps,
         const Options& opts,
         Formulation formulation) :
    MPC(state_dim,
        input_dim,
        Parameterization::moveBlocking(horizon_steps, horizon_steps),
        opts,
        formulation)
{}

MPC::MPC(int state_dim,
         int input_dim,
         int horizon_steps,
         Formulation formulation) :
    MPC(state_dim, input_dim, horizon_steps, Options{}, formulation)
{}

MPC::~MPC() = default;

const detail::QP& MPC::qp() const noexcept { return qp_builder_->qp(); }

const Eigen::MatrixXd& MPC::getQPCostMatrix() const
{
  return qp_builder_->denseCostMatrix();
}

const detail::QPBuilder& MPC::qpBuilder() const noexcept
{
  return *qp_builder_;
}

namespace {

// Write the QP's nonzero entries into the public form, whichever storage the
// formulation uses: both matrices CSC, and P full symmetric, mirrored from its
// upper triangle, which is all the solver reads (a dense P from matrix
// products is symmetric only to round-off).
void toQuadraticProgram(const detail::QP& qp, QuadraticProgram& out)
{
  const auto nonzero{[](const Index&, const Index&, const double& value) {
    return value != 0.0;
  }};
  if (qp.storage == detail::QPStorage::Dense) {
    MatrixXd P{qp.P.triangularView<Upper>()};
    P.triangularView<StrictlyLower>() = P.transpose();
    out.P = P.sparseView();
    out.A = qp.A.sparseView();
  } else {
    // P_csc holds the upper triangle: mirror the entries below the diagonal
    std::vector<Triplet<double>> entries;
    entries.reserve(2 * static_cast<std::size_t>(qp.P_csc.nonZeros()));
    for (Index j{0}; j < qp.P_csc.outerSize(); ++j)
      for (detail::QP::SparseMatrix::InnerIterator it{qp.P_csc, j}; it; ++it) {
        if (it.value() == 0.0)
          continue;
        entries.emplace_back(it.row(), it.col(), it.value());
        if (it.row() != it.col())
          entries.emplace_back(it.col(), it.row(), it.value());
      }
    out.P.resize(qp.P_csc.rows(), qp.P_csc.cols());
    out.P.setFromTriplets(entries.begin(), entries.end());
    out.A = qp.A_csc;
    out.A.prune(nonzero);
  }
  out.P.makeCompressed();
  out.A.makeCompressed();
  out.q = qp.q;
  out.l = qp.l;
  out.u = qp.u;
}

} // namespace

QuadraticProgram MPC::getQP() const
{
  QuadraticProgram out;
  toQuadraticProgram(qp(), out);
  return out;
}

void MPC::assembleQP(const Ref<const VectorXd>& x0, QuadraticProgram& out)
{
  validateSize(x0.size(), state_dim_, "assembleQP", "x0");
  checkSetup("assembleQP", "assembling the QP");
  // Write the pending changes and x0 into the QP without sending them: the
  // changes stay pending, so the next prepare() or solve() writes them again
  // and sends them (the x0 parts are written by every solve anyway)
  if (!pending_.empty())
    (void)qp_builder_->apply(pending_, data_);
  data_.x0 = x0;
  qp_builder_->applyX0(data_);
  toQuadraticProgram(qp(), out);
}

std::vector<QPBlock> MPC::getQPVariableBlocks() const
{
  const int num_ctrl{input_param_.numCoefficients()};
  const int own{qp_builder_->formulation().numVariables()};
  std::vector<QPBlock> blocks{{"control_points", 0, num_ctrl}};
  if (own > num_ctrl)
    blocks.push_back({"states", num_ctrl, own - num_ctrl});
  const detail::SlackBlocks& s{qp_builder_->slackBlocks()};
  for (const auto& [name, block] :
       {std::pair<const char*, detail::VarBlock>{"state_slacks",
                                                 s.state_bounds},
        {"general_slacks", s.general_constraints},
        {"terminal_slacks", s.terminal_constraints}})
    if (block.size > 0)
      blocks.push_back({name, block.offset, block.size});
  return blocks;
}

std::vector<QPBlock> MPC::getQPConstraintBlocks() const
{
  const detail::ConstraintBlocks& c{qp_builder_->constraintBlocks()};
  std::vector<QPBlock> blocks;
  for (const auto& [name, block] :
       {std::pair<const char*, detail::ConstraintBlock>{"dynamics", c.dynamics},
        {"input_bounds", c.input_bounds},
        {"initial_slew", c.initial_slew},
        {"slew_bounds", c.slew_bounds},
        {"state_bounds", c.state_bounds},
        {"general_constraints", c.general_constraints},
        {"soft_general_constraints", c.soft_general_constraints},
        {"terminal_constraints", c.terminal_constraints},
        {"soft_terminal_constraints", c.soft_terminal_constraints}})
    if (block.size > 0)
      blocks.push_back({name, block.offset, block.size});
  return blocks;
}

int MPC::getNumQPVariables() const noexcept
{
  return qp_builder_->numVariables();
}

int MPC::getNumQPConstraints() const noexcept
{
  return qp_builder_->numConstraints();
}

void MPC::checkSetup(const char* caller, const char* action) const
{
  const auto missing{[&](const char* what, const char* reason) {
    throw std::logic_error(std::string{"[MPC::"} + caller + "] " + what
                           + " must be set before " + action + reason + ".");
  }};
  if (!model_set_)
    missing("Model", "");
  if (!u_lims_set_)
    missing("Input limits", "");
  if (opts_.slew_bounds != SlewBoundMode::Off && !slew_rate_set_)
    missing("Slew rate", " (slew_bounds is ControlPoints or Trajectory)");
  if (opts_.slew_initial_input && !slew0_rate_set_)
    missing("Initial slew rate", " (slew_initial_input is enabled)");
  if (opts_.state_bounds != StateBoundMode::Off && !x_lims_set_)
    missing("State limits", " (state_bounds is Hard or Soft)");
  if (opts_.state_bounds == StateBoundMode::Soft && !x_penalties_set_)
    missing("State bound penalties", " (state_bounds is Soft)");
  if (detail::tracksOutputs(opts_.state_output_cost) && !output_set_)
    missing("Output matrices",
            " (state_output_cost is Outputs or StatesAndOutputs)");
  if (opts_.num_general_constraints_hard > 0 && !general_hard_set_)
    missing("Hard general constraints",
            " (num_general_constraints_hard is positive)");
  if (opts_.num_general_constraints_soft > 0 && !general_soft_set_)
    missing("Soft general constraints",
            " (num_general_constraints_soft is positive)");
  if (opts_.num_terminal_constraints_hard > 0 && !terminal_hard_set_)
    missing("Hard terminal constraints",
            " (num_terminal_constraints_hard is positive)");
  if (opts_.num_terminal_constraints_soft > 0 && !terminal_soft_set_)
    missing("Soft terminal constraints",
            " (num_terminal_constraints_soft is positive)");
  if (opts_.num_general_constraints_soft > 0 && !general_penalties_set_)
    missing("General constraint penalties",
            " (num_general_constraints_soft is positive)");
  if (opts_.num_terminal_constraints_soft > 0 && !terminal_penalties_set_)
    missing("Terminal constraint penalties",
            " (num_terminal_constraints_soft is positive)");
}

bool MPC::initializeSolver(const ModelSparsity model_sparsity)
{
  return initializeSolver(OSQPSolver::getRecommendedSettings(), model_sparsity);
}

bool MPC::initializeSolver(const OSQPSettings& solver_settings,
                           const ModelSparsity model_sparsity)
{
  // the options decided the terms and so the QP's sizes
  return initializeSolver(std::make_unique<OSQPSolver>(
                              qp_builder_->numVariables(),
                              qp_builder_->numConstraints(), solver_settings),
                          model_sparsity);
}

bool MPC::initializeSolver(const DAQPSettings& solver_settings,
                           const ModelSparsity model_sparsity)
{
#ifdef AFFINE_MPC_WITH_DAQP
  return initializeSolver(std::make_unique<DAQPSolver>(solver_settings),
                          model_sparsity);
#else
  (void)solver_settings;
  (void)model_sparsity;
  throw std::logic_error("[MPC::initializeSolver] affine_mpc was built without "
                         "DAQP (needs -DAFFINE_MPC_WITH_DAQP=ON).");
#endif
}

bool hasDAQP() noexcept
{
#ifdef AFFINE_MPC_WITH_DAQP
  return true;
#else
  return false;
#endif
}

bool MPC::initializeSolver(std::unique_ptr<QPSolver> solver,
                           const ModelSparsity model_sparsity)
{
  checkSetup("initializeSolver", "initializing solver");

  if (solver_initialized_)
    return true;

  if (!solver)
    throw std::invalid_argument(
        "[MPC::initializeSolver] The solver must not be null.");
  if (solver->isInitialized())
    throw std::invalid_argument("[MPC::initializeSolver] The solver is "
                                "already initialized; pass a new one.");
  if (!solver->supportsStorage(qp().storage))
    throw std::invalid_argument(
        std::string{"[MPC::initializeSolver] "} + solver->getName()
        + " does not support the "
        + (formulation_ == Formulation::Sparse ? "sparse" : "condensed")
        + " formulation.");

  const bool sparse{qp().storage == detail::QPStorage::Sparse};
  if (model_sparsity == ModelSparsity::Full && !sparse)
    throw std::invalid_argument(
        "[MPC::initializeSolver] ModelSparsity::Full is not supported yet "
        "by the condensed formulation; use ModelSparsity::InitialNonzeros.");
  model_sparsity_ = model_sparsity;
  // The sparse QP declares every entry of Ad, Bd, C, and D and the terminal
  // state block at construction; rebuild it with only the nonzero entries of
  // the model with InitialNonzeros, and without the terminal block when Q_f
  // and the terminal output cost are diagonal (the condensed QP is dense, and
  // the solver takes its nonzeros below)
  if (sparse) {
    detail::TrackedEntries entries{
        model_sparsity == ModelSparsity::InitialNonzeros
            ? detail::TrackedEntries::nonzerosOf(data_)
            : detail::TrackedEntries::all()};
    entries.trackTerminalFor(data_);
    if (!entries.allFull()) {
      qp_builder_ = std::make_unique<detail::QPBuilder>(
          Formulation::Sparse, state_dim_, input_param_, opts_, entries);
      qp_builder_->writeConstantParts(data_);
      pending_ = DataChangeSet::all();
    }
  }

  // x0 only affects vector terms (q, l, u) so the values don't matter to set
  // initial sparsity structure. Setting to ones. The solver is not
  // initialized yet, so only the assembled QP matters here, not the result.
  // OSQPSolver sets OSQP up with a q too small to set its cost scaling, so
  // the placeholder does not affect that scaling either.
  VectorXd x_full{state_dim_};
  x_full.setOnes();
  (void)qpUpdateX0(x_full);

  solver_ = std::move(solver);
  solver_initialized_ = solver_->initialize(
      qp(), QPBlockLayout{getQPVariableBlocks(), getQPConstraintBlocks()});
  // According to Eigen's documentation, use "placement new" syntax to update
  // solution_map_ with the new pointer to the solution vector. This does not
  // allocate new memory that needs to be deleted, it just updates the pointer.
  // This location in memory is managed by the solver_ object and is unchanged
  // while the solver_ is in scope. solution_map_ will function like an Eigen
  // VectorXd object that automatically updates when solve() is called. Using
  // Eigen Map allows the solution to be accessed without copying memory.
  new (&solution_map_) Map<const VectorXd>(solver_->getSolutionMap());
  return solver_initialized_;
}

SolveStatus MPC::solve(const Ref<const VectorXd>& x0)
{
  validateSize(x0.size(), state_dim_, "solve", "x0");
  if (!solver_initialized_)
    return SolveStatus::NotInitialized;

  // SolveInfo describes one cycle: the prepare() calls since the last solve
  // and this solve
  prepare_time_ = unsolved_prepare_time_;
  unsolved_prepare_time_ = 0.0;

  using Clock = std::chrono::steady_clock;
  const Clock::time_point start{Clock::now()};
  if (!applyPendingChanges() || !applyX0(x0)) {
    mpc_solve_time_ =
        std::chrono::duration<double>(Clock::now() - start).count();
    return SolveStatus::UpdateFailed;
  }
  const SolveStatus status{solver_->solve()};

  // update u_prev after solve rather than before so user can manually
  // overwrite it between solves if desired. Other statuses leave an iterate
  // that is not a solution (e.g. an infeasibility certificate), which would
  // corrupt the initial slew constraint of every later solve.
  if (usesPreviousInput()
      && (status == SolveStatus::Success
          || status == SolveStatus::SolvedInaccurate)) {
    getNextInput(data_.u_prev);
    pending_ |= DataChange::PreviousInput;
  }
  mpc_solve_time_ = std::chrono::duration<double>(Clock::now() - start).count();
  return status;
}

SolveStatus MPC::prepare()
{
  if (!solver_initialized_)
    return SolveStatus::NotInitialized;

  using Clock = std::chrono::steady_clock;
  const Clock::time_point start{Clock::now()};
  const bool applied{applyPendingChanges()};
  unsolved_prepare_time_ +=
      std::chrono::duration<double>(Clock::now() - start).count();
  return applied ? SolveStatus::Success : SolveStatus::UpdateFailed;
}

bool MPC::qpUpdateX0(const Ref<const VectorXd>& x0)
{
  const bool applied{applyPendingChanges()};
  return applyX0(x0) && applied;
}

bool MPC::applyPendingChanges()
{
  // Nothing changed is the common case, which costs only this check
  if (pending_.empty())
    return true;
  const detail::FormulationImpl::Update written{
      qp_builder_->apply(pending_, data_)};
  pending_ = {};
  // Before initializeSolver() the QP is only assembled
  if (!solver_initialized_)
    return true;

  // Send only the changed parts. When both matrices changed, one combined
  // update rescales and refactors once instead of twice. The parts that
  // applyX0() writes are sent there.
  if (!written.P.empty() || !written.A.empty()) {
    if (!solver_->updateMatrices(qp(), !written.P.empty(), !written.A.empty()))
      pending_ |= written.P | written.A;
  }
  if (!written.q.empty() && !qp_builder_->applyX0WritesCostVector()
      && !solver_->updateCostVector(qp()))
    pending_ |= written.q;
  if (!written.bounds.empty() && !qp_builder_->applyX0WritesBounds()
      && !solver_->updateBounds(qp()))
    pending_ |= written.bounds;
  return pending_.empty();
}

bool MPC::applyX0(const Ref<const VectorXd>& x0)
{
  data_.x0 = x0;
  qp_builder_->applyX0(data_);
  if (!solver_initialized_)
    return true;
  bool success{true};
  if (qp_builder_->applyX0WritesCostVector())
    success &= solver_->updateCostVector(qp());
  if (qp_builder_->applyX0WritesBounds())
    success &= solver_->updateBounds(qp());
  return success;
}

bool MPC::withinTrackedEntries() const
{
  return !solver_initialized_
         || qp_builder_->formulation().withinTrackedEntries(data_);
}

bool MPC::isWithinSparsityPattern() const
{
  if (!solver_initialized_)
    return true;
  if (!withinTrackedEntries())
    return false;
  return solver_->isWithinSparsityPattern(qp());
}

void MPC::getNextInput(Ref<VectorXd> u0) const
{
  assert(solver_initialized_);
  validateSize(u0.size(), input_dim_, "getNextInput", "u0");
  // Assumes that the control points are first elements of solution
  input_param_.evaluate(0, solution_map_, u0);
}

bool MPC::getDualSolution(Ref<VectorXd> y) const
{
  assert(solver_initialized_);
  validateSize(y.size(), getNumQPConstraints(), "getDualSolution", "y");
  return solver_ && solver_->getDualSolution(y);
}

void MPC::getInputControlPoints(Ref<MatrixXd> control_points) const
{
  assert(solver_initialized_);
  // Assumes that the control points are first elements of solution
  stackedOutput(control_points, input_dim_, num_ctrl_pts_,
                "getInputControlPoints", "control_points") =
      solution_map_.head(ctrls_dim_);
}

void MPC::getInputTrajectory(Ref<MatrixXd> u_traj) const
{
  assert(solver_initialized_);
  // Assumes that the control points are first elements of solution
  input_param_.evaluateTrajectory(
      solution_map_, stackedOutput(u_traj, input_dim_, horizon_steps_,
                                   "getInputTrajectory", "u_traj"));
}

void MPC::getPredictedStateTrajectory(Ref<MatrixXd> x_traj) const
{
  assert(solver_initialized_);
  qp_builder_->predictStates(
      solution_map_, stackedOutput(x_traj, state_dim_, horizon_steps_,
                                   "getPredictedStateTrajectory", "x_traj"));
}

void MPC::propagateModel(const Ref<const VectorXd>& x0,
                         const Ref<const VectorXd>& u,
                         Ref<VectorXd> x_next) const
{
  if (!model_set_)
    throw std::logic_error(
        "[MPC::propagateModel] Model must be set before propagation");
  validateSize(x0.size(), state_dim_, "propagateModel", "x");
  validateSize(u.size(), input_dim_, "propagateModel", "u");
  validateSize(x_next.size(), state_dim_, "propagateModel", "x_next");
  if (data_.varyingOffset()) {
    // step 0's model
    x_next = data_.A(0) * x0 + data_.B(0) * u + data_.w(0);
    return;
  }
  // do not use noalias here since x_next could be an alias of x0
  x_next = data_.Ad * x0 + data_.Bd * u + data_.wd;
}

void MPC::propagateModel(const int k,
                         const Ref<const VectorXd>& x,
                         const Ref<const VectorXd>& u,
                         Ref<VectorXd> x_next) const
{
  validateStep(k, "propagateModel");
  if (!model_set_)
    throw std::logic_error(
        "[MPC::propagateModel] Model must be set before propagation");
  validateSize(x.size(), state_dim_, "propagateModel", "x");
  validateSize(u.size(), input_dim_, "propagateModel", "u");
  validateSize(x_next.size(), state_dim_, "propagateModel", "x_next");
  // do not use noalias here since x_next could be an alias of x
  x_next = data_.A(k) * x + data_.B(k) * u + data_.w(k);
}

void MPC::getModelDiscrete(const int k,
                           Ref<MatrixXd> Ad,
                           Ref<MatrixXd> Bd,
                           Ref<VectorXd> wd) const
{
  validateStep(k, "getModelDiscrete");
  validateShape(Ad, state_dim_, state_dim_, "getModelDiscrete", "Ad");
  validateShape(Bd, state_dim_, input_dim_, "getModelDiscrete", "Bd");
  validateSize(wd.size(), state_dim_, "getModelDiscrete", "wd");
  Ad = data_.A(k);
  Bd = data_.B(k);
  wd = data_.w(k);
}

void MPC::requireModelVariation(const char* caller,
                                const bool allowed,
                                const char* allowed_names) const
{
  if (!allowed)
    throw std::logic_error(std::string{"[MPC::"} + caller
                           + "] Requires Options::model to be " + allowed_names
                           + ".");
}

void MPC::validateStep(const int k, const char* caller) const
{
  if (k < 0 || k >= horizon_steps_)
    throw std::invalid_argument(std::string{"[MPC::"} + caller
                                + "] k must be in [0, horizon_steps), got "
                                + std::to_string(k) + ".");
}

void MPC::setSharedModel(const Ref<const MatrixXd>& Ad,
                         const Ref<const MatrixXd>& Bd,
                         const Ref<const VectorXd>& wd,
                         const int first_step)
{
  // the shared matrices are written once (A(k) is A for every k then)
  const int matrix_steps{data_.varyingMatrices() ? horizon_steps_ : 1};
  for (int k{first_step}; k < matrix_steps; ++k) {
    data_.A(k) = Ad;
    data_.B(k) = Bd;
  }
  for (int k{first_step}; k < horizon_steps_; ++k)
    data_.w(k) = wd;
}

void MPC::setModelDiscrete(const Ref<const MatrixXd>& Ad,
                           const Ref<const MatrixXd>& Bd,
                           const Ref<const VectorXd>& wd)
{
  validateShape(Ad, state_dim_, state_dim_, "setModelDiscrete", "Ad");
  validateShape(Bd, state_dim_, input_dim_, "setModelDiscrete", "Bd");
  validateSize(wd.size(), state_dim_, "setModelDiscrete", "wd");

  if (opts_.model == ModelVariation::TimeInvariant) {
    data_.Ad = Ad;
    data_.Bd = Bd;
    data_.wd = wd;
  } else {
    setSharedModel(Ad, Bd, wd);
  }
  // not checked in Release, where it would cost every model update
  assert(withinTrackedEntries()
         && "[MPC::setModelDiscrete] Ad or Bd has a nonzero entry the "
            "solver does not track (see ModelSparsity).");
  model_set_ = true;
  model_from_continuous_ = false;
  pending_ |= DataChange::Model | DataChange::ModelOffset;
}

void MPC::setModelContinuous2Discrete(const Ref<const MatrixXd>& Ac,
                                      const Ref<const MatrixXd>& Bc,
                                      const Ref<const VectorXd>& wc,
                                      double dt,
                                      double tol)
{
  validateShape(Ac, state_dim_, state_dim_, "setModelContinuous2Discrete",
                "Ac");
  validateShape(Bc, state_dim_, input_dim_, "setModelContinuous2Discrete",
                "Bc");
  validateSize(wc.size(), state_dim_, "setModelContinuous2Discrete", "wc");
  // Discretization stays in the setter: it is needed once per call anyway, and
  // the user controls when the setter runs. Only the QP work is deferred.
  if (opts_.model == ModelVariation::TimeInvariant) {
    discretizer_.discretize(Ac, Bc, wc, dt, data_.Ad, data_.Bd, data_.wd, tol);
  } else {
    // discretize once into step 0, then copy it to every other step
    discretizer_.discretize(Ac, Bc, wc, dt, data_.A(0), data_.B(0), data_.w(0),
                            tol);
    setSharedModel(data_.A(0), data_.B(0), data_.w(0), 1);
  }
  // not checked in Release, where it would cost every model update
  assert(withinTrackedEntries()
         && "[MPC::setModelContinuous2Discrete] The discrete Ad or Bd has "
            "a nonzero entry the solver does not track (see ModelSparsity).");
  model_set_ = true;
  model_from_continuous_ = true;
  pending_ |= DataChange::Model | DataChange::ModelOffset;
}

void MPC::setModelOffsetDiscrete(const Ref<const VectorXd>& wd)
{
  validateSize(wd.size(), state_dim_, "setModelOffsetDiscrete", "wd");
  if (!model_set_)
    throw std::logic_error("[MPC::setModelOffsetDiscrete] Model must be "
                           "set before its offset.");
  if (opts_.model == ModelVariation::TimeInvariant) {
    data_.wd = wd;
  } else {
    for (int k{0}; k < horizon_steps_; ++k)
      data_.w(k) = wd;
  }
  pending_ |= DataChange::ModelOffset;
}

void MPC::setModelOffsetContinuous2Discrete(const Ref<const VectorXd>& wc)
{
  validateSize(wc.size(), state_dim_, "setModelOffsetContinuous2Discrete",
               "wc");
  // Each step of a time-varying model has its own discretization, but only
  // the last one is kept
  requireModelVariation("setModelOffsetContinuous2Discrete",
                        opts_.model != ModelVariation::TimeVarying,
                        "ModelVariation::TimeInvariant or TimeVaryingOffset");
  if (!model_from_continuous_)
    throw std::logic_error(
        "[MPC::setModelOffsetContinuous2Discrete] The model must be last "
        "set with setModelContinuous2Discrete(), whose discretization is "
        "reused.");
  if (opts_.model == ModelVariation::TimeInvariant) {
    discretizer_.discretizeOffset(wc, data_.wd);
  } else {
    discretizer_.discretizeOffset(wc, data_.w(0));
    for (int k{1}; k < horizon_steps_; ++k)
      data_.w(k) = data_.w(0);
  }
  pending_ |= DataChange::ModelOffset;
}

// Time-varying models. A change of any step marks the whole model category:
// tracking the earliest changed step would only save part of the condensed S,
// while P = S^T Q S, every row derived from S, and the solver's
// refactorization change completely anyway.

void MPC::setModelDiscrete(const int k,
                           const Ref<const MatrixXd>& Ad,
                           const Ref<const MatrixXd>& Bd,
                           const Ref<const VectorXd>& wd)
{
  requireModelVariation("setModelDiscrete",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateStep(k, "setModelDiscrete");
  validateShape(Ad, state_dim_, state_dim_, "setModelDiscrete", "Ad");
  validateShape(Bd, state_dim_, input_dim_, "setModelDiscrete", "Bd");
  validateSize(wd.size(), state_dim_, "setModelDiscrete", "wd");
  data_.A(k) = Ad;
  data_.B(k) = Bd;
  data_.w(k) = wd;
  assert(withinTrackedEntries()
         && "[MPC::setModelDiscrete] Ad or Bd has a nonzero entry the "
            "solver does not track (see ModelSparsity).");
  model_set_ = true;
  model_from_continuous_ = false;
  pending_ |= DataChange::Model | DataChange::ModelOffset;
}

void MPC::setModelContinuous2Discrete(const int k,
                                      const Ref<const MatrixXd>& Ac,
                                      const Ref<const MatrixXd>& Bc,
                                      const Ref<const VectorXd>& wc,
                                      const double dt,
                                      const double tol)
{
  requireModelVariation("setModelContinuous2Discrete",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateStep(k, "setModelContinuous2Discrete");
  validateShape(Ac, state_dim_, state_dim_, "setModelContinuous2Discrete",
                "Ac");
  validateShape(Bc, state_dim_, input_dim_, "setModelContinuous2Discrete",
                "Bc");
  validateSize(wc.size(), state_dim_, "setModelContinuous2Discrete", "wc");
  discretizer_.discretize(Ac, Bc, wc, dt, data_.A(k), data_.B(k), data_.w(k),
                          tol);
  assert(withinTrackedEntries()
         && "[MPC::setModelContinuous2Discrete] The discrete Ad or Bd has "
            "a nonzero entry the solver does not track (see ModelSparsity).");
  model_set_ = true;
  model_from_continuous_ = true;
  pending_ |= DataChange::Model | DataChange::ModelOffset;
}

void MPC::setModelOffsetDiscrete(const int k, const Ref<const VectorXd>& wd)
{
  requireModelVariation("setModelOffsetDiscrete",
                        opts_.model != ModelVariation::TimeInvariant,
                        "ModelVariation::TimeVaryingOffset or TimeVarying");
  validateStep(k, "setModelOffsetDiscrete");
  validateSize(wd.size(), state_dim_, "setModelOffsetDiscrete", "wd");
  if (!model_set_)
    throw std::logic_error("[MPC::setModelOffsetDiscrete] Model must be "
                           "set before its offset.");
  data_.w(k) = wd;
  pending_ |= DataChange::ModelOffset;
}

void MPC::setModelOffsetContinuous2Discrete(const int k,
                                            const Ref<const VectorXd>& wc)
{
  requireModelVariation("setModelOffsetContinuous2Discrete",
                        opts_.model == ModelVariation::TimeVaryingOffset,
                        "ModelVariation::TimeVaryingOffset");
  validateStep(k, "setModelOffsetContinuous2Discrete");
  validateSize(wc.size(), state_dim_, "setModelOffsetContinuous2Discrete",
               "wc");
  if (!model_from_continuous_)
    throw std::logic_error(
        "[MPC::setModelOffsetContinuous2Discrete] The model must be last "
        "set with setModelContinuous2Discrete(), whose discretization is "
        "reused.");
  discretizer_.discretizeOffset(wc, data_.w(k));
  pending_ |= DataChange::ModelOffset;
}

void MPC::setModelTrajectoryDiscrete(const Ref<const MatrixXd>& Ad_traj,
                                     const Ref<const MatrixXd>& Bd_traj,
                                     const Ref<const MatrixXd>& wd_traj)
{
  requireModelVariation("setModelTrajectoryDiscrete",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateShape(Ad_traj, state_dim_, x_traj_dim_, "setModelTrajectoryDiscrete",
                "Ad_traj");
  validateShape(Bd_traj, state_dim_, u_traj_dim_, "setModelTrajectoryDiscrete",
                "Bd_traj");
  const StepView wd{stepView(wd_traj, state_dim_, horizon_steps_,
                             "setModelTrajectoryDiscrete", "wd_traj")};
  data_.Ad = Ad_traj;
  data_.Bd = Bd_traj;
  copySteps(wd, data_.wd);
  assert(withinTrackedEntries()
         && "[MPC::setModelTrajectoryDiscrete] Ad_traj or Bd_traj has a "
            "nonzero entry the solver does not track (see ModelSparsity).");
  model_set_ = true;
  model_from_continuous_ = false;
  pending_ |= DataChange::Model | DataChange::ModelOffset;
}

void MPC::setModelTrajectoryContinuous2Discrete(
    const Ref<const MatrixXd>& Ac_traj,
    const Ref<const MatrixXd>& Bc_traj,
    const Ref<const MatrixXd>& wc_traj,
    const double dt,
    const double tol)
{
  requireModelVariation("setModelTrajectoryContinuous2Discrete",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateShape(Ac_traj, state_dim_, x_traj_dim_,
                "setModelTrajectoryContinuous2Discrete", "Ac_traj");
  validateShape(Bc_traj, state_dim_, u_traj_dim_,
                "setModelTrajectoryContinuous2Discrete", "Bc_traj");
  const StepView wc{stepView(wc_traj, state_dim_, horizon_steps_,
                             "setModelTrajectoryContinuous2Discrete",
                             "wc_traj")};
  // marked first, so a discretization that throws partway does not leave
  // earlier steps changed without a pending rebuild
  pending_ |= DataChange::Model | DataChange::ModelOffset;
  // one matrix exponential per step, through the discretizer's workspaces
  for (int k{0}; k < horizon_steps_; ++k)
    discretizer_.discretize(Ac_traj.middleCols(k * state_dim_, state_dim_),
                            Bc_traj.middleCols(k * input_dim_, input_dim_),
                            wc.col(k), dt, data_.A(k), data_.B(k), data_.w(k),
                            tol);
  assert(withinTrackedEntries()
         && "[MPC::setModelTrajectoryContinuous2Discrete] A discrete A_k or "
            "B_k has a nonzero entry the solver does not track (see "
            "ModelSparsity).");
  model_set_ = true;
  model_from_continuous_ = true;
}

void MPC::setModelOffsetTrajectoryDiscrete(const Ref<const MatrixXd>& wd_traj)
{
  requireModelVariation("setModelOffsetTrajectoryDiscrete",
                        opts_.model != ModelVariation::TimeInvariant,
                        "ModelVariation::TimeVaryingOffset or TimeVarying");
  const StepView wd{stepView(wd_traj, state_dim_, horizon_steps_,
                             "setModelOffsetTrajectoryDiscrete", "wd_traj")};
  if (!model_set_)
    throw std::logic_error("[MPC::setModelOffsetTrajectoryDiscrete] Model "
                           "must be set before its offset.");
  copySteps(wd, data_.wd);
  pending_ |= DataChange::ModelOffset;
}

void MPC::setModelOffsetTrajectoryContinuous2Discrete(
    const Ref<const MatrixXd>& wc_traj)
{
  requireModelVariation("setModelOffsetTrajectoryContinuous2Discrete",
                        opts_.model == ModelVariation::TimeVaryingOffset,
                        "ModelVariation::TimeVaryingOffset");
  const StepView wc{stepView(wc_traj, state_dim_, horizon_steps_,
                             "setModelOffsetTrajectoryContinuous2Discrete",
                             "wc_traj")};
  if (!model_from_continuous_)
    throw std::logic_error(
        "[MPC::setModelOffsetTrajectoryContinuous2Discrete] The model must "
        "be last set with setModelContinuous2Discrete(), whose "
        "discretization is reused.");
  for (int k{0}; k < horizon_steps_; ++k)
    discretizer_.discretizeOffset(wc.col(k), data_.w(k));
  pending_ |= DataChange::ModelOffset;
}

void MPC::setStateWeights(const Ref<const VectorXd>& Q_diag)
{
  requireStateCost("setStateWeights");
  validateSize(Q_diag.size(), state_dim_, "setStateWeights", "Q_diag");
  if (!isWeight(Q_diag))
    throw std::invalid_argument("[MPC::setStateWeights] State weights must be "
                                "finite and non-negative.");
  data_.Q_diag = Q_diag;
  data_.Qf = Q_diag.asDiagonal();
  pending_ |= DataChange::Weights;
}

void MPC::setStateWeights(const Ref<const VectorXd>& Q_diag,
                          const Ref<const MatrixXd>& Qf)
{
  requireStateCost("setStateWeights");
  validateSize(Q_diag.size(), state_dim_, "setStateWeights", "Q_diag");
  if (!isWeight(Q_diag))
    throw std::invalid_argument("[MPC::setStateWeights] State weights must be "
                                "finite and non-negative.");
  validateTerminalWeight(Qf, state_dim_, "setStateWeights");
  data_.Q_diag = Q_diag;
  storeTerminalWeight(Qf, data_.Qf);
  // not checked in Release, where it would cost every weight update
  assert(withinTrackedEntries()
         && "[MPC::setStateWeights] Q_f is dense, but the solver tracks only "
            "its diagonal (set a dense Q_f before initializeSolver()).");
  pending_ |= DataChange::Weights;
}

void MPC::setStateWeightsTerminal(const Ref<const MatrixXd>& Qf)
{
  validateTerminalWeight(Qf, state_dim_, "setStateWeightsTerminal");
  storeTerminalWeight(Qf, data_.Qf);
  // not checked in Release, where it would cost every weight update
  assert(withinTrackedEntries()
         && "[MPC::setStateWeightsTerminal] Q_f is dense, but the solver "
            "tracks only its diagonal (set a dense Q_f before "
            "initializeSolver()).");
  pending_ |= DataChange::Weights;
}

void MPC::setInputWeights(const Ref<const VectorXd>& R_diag)
{
  if (opts_.input_cost == InputCostMode::Off)
    throw std::logic_error("[MPC::setInputWeights] Input cost is not enabled "
                           "(input_cost is Off).");
  validateSize(R_diag.size(), input_dim_, "setInputWeights", "R_diag");
  if (!isWeight(R_diag))
    throw std::invalid_argument("[MPC::setInputWeights] Input weights must be "
                                "finite and non-negative.");
  data_.R_diag = R_diag;
  pending_ |= DataChange::Weights;
}

void MPC::setInputRateWeights(const Ref<const VectorXd>& R_rate_diag)
{
  if (opts_.input_rate_cost == InputRateCostMode::Off)
    throw std::logic_error(
        "[MPC::setInputRateWeights] Input rate cost is not enabled.");
  validateSize(R_rate_diag.size(), input_dim_, "setInputRateWeights",
               "R_rate_diag");
  if (!isWeight(R_rate_diag))
    throw std::invalid_argument("[MPC::setInputRateWeights] Input rate "
                                "weights must be finite and non-negative.");
  data_.R_rate = R_rate_diag;
  pending_ |= DataChange::Weights;
}

void MPC::setReferenceState(const Ref<const VectorXd>& x_step)
{
  validateSize(x_step.size(), state_dim_, "setReferenceState", "x_step");
  data_.x_ref = x_step.replicate(horizon_steps_, 1);
  pending_ |= DataChange::References;
}

void MPC::setReferenceStateTrajectory(const Ref<const MatrixXd>& x_traj)
{
  copySteps(stepView(x_traj, state_dim_, horizon_steps_,
                     "setReferenceStateTrajectory", "x_traj"),
            data_.x_ref);
  pending_ |= DataChange::References;
}

void MPC::setReferenceStateTerminal(const Ref<const VectorXd>& x_T)
{
  validateSize(x_T.size(), state_dim_, "setReferenceStateTerminal", "x_T");
  data_.x_ref.tail(state_dim_) = x_T;
  pending_ |= DataChange::References;
}

void MPC::setReferenceInput(const Ref<const VectorXd>& u_step)
{
  if (opts_.input_cost == InputCostMode::Off)
    throw std::logic_error("[MPC::setReferenceInput] Input cost is not "
                           "enabled (input_cost is Off).");
  if (opts_.input_cost == InputCostMode::ControlPoints
      && input_param_.parameterization().type
             != Parameterization::Type::BSpline)
    throw std::logic_error(
        "[MPC::setReferenceInput] A custom basis has no control points "
        "that represent a constant input; with InputCostMode::ControlPoints "
        "the input cost weights the basis coefficients, whose reference "
        "defaults to zero. Use setReferenceInputControlPoints() to set "
        "coefficient references, or InputCostMode::Trajectory.");
  validateSize(u_step.size(), input_dim_, "setReferenceInput", "u_step");
  if (opts_.input_cost == InputCostMode::ControlPoints)
    data_.ctrls_ref = u_step.replicate(num_ctrl_pts_, 1);
  else
    data_.u_ref = u_step.replicate(horizon_steps_, 1);
  pending_ |= DataChange::References;
}

void MPC::setReferenceInputControlPoints(
    const Ref<const MatrixXd>& control_points)
{
  if (opts_.input_cost != InputCostMode::ControlPoints)
    throw std::logic_error("[MPC::setReferenceInputControlPoints] Requires "
                           "input_cost to be InputCostMode::ControlPoints.");
  copySteps(stepView(control_points, input_dim_, num_ctrl_pts_,
                     "setReferenceInputControlPoints", "control_points"),
            data_.ctrls_ref);
  pending_ |= DataChange::References;
}

void MPC::setReferenceInputTrajectory(const Ref<const MatrixXd>& u_traj)
{
  if (opts_.input_cost != InputCostMode::Trajectory)
    throw std::logic_error("[MPC::setReferenceInputTrajectory] Requires "
                           "input_cost to be InputCostMode::Trajectory.");
  copySteps(stepView(u_traj, input_dim_, horizon_steps_,
                     "setReferenceInputTrajectory", "u_traj"),
            data_.u_ref);
  pending_ |= DataChange::References;
}

void MPC::setLinearCostState(const Ref<const VectorXd>& q_x)
{
  requireLinearCost("setLinearCostState");
  validateSize(q_x.size(), state_dim_, "setLinearCostState", "q_x");
  data_.q_x = q_x.replicate(horizon_steps_, 1);
  pending_ |= DataChange::References;
}

void MPC::setLinearCostStateTrajectory(const Ref<const MatrixXd>& q_x_traj)
{
  requireLinearCost("setLinearCostStateTrajectory");
  copySteps(stepView(q_x_traj, state_dim_, horizon_steps_,
                     "setLinearCostStateTrajectory", "q_x_traj"),
            data_.q_x);
  pending_ |= DataChange::References;
}

void MPC::setLinearCostInput(const Ref<const VectorXd>& q_u)
{
  requireLinearCost("setLinearCostInput");
  validateSize(q_u.size(), input_dim_, "setLinearCostInput", "q_u");
  data_.q_u = q_u.replicate(horizon_steps_, 1);
  pending_ |= DataChange::References;
}

void MPC::setLinearCostInputTrajectory(const Ref<const MatrixXd>& q_u_traj)
{
  requireLinearCost("setLinearCostInputTrajectory");
  copySteps(stepView(q_u_traj, input_dim_, horizon_steps_,
                     "setLinearCostInputTrajectory", "q_u_traj"),
            data_.q_u);
  pending_ |= DataChange::References;
}

void MPC::setOutputMatrices(const Ref<const MatrixXd>& C)
{
  requireOutputCost("setOutputMatrices");
  validateShape(C, opts_.num_outputs, state_dim_, "setOutputMatrices", "C");
  // every step's C, and D = 0 (one copy when they are shared)
  for (int k{0}; k < (data_.C_stride == 0 ? 1 : horizon_steps_ + 1); ++k)
    data_.C(k) = C;
  data_.Dy.setZero();
  // not checked in Release, where it would cost every output update
  assert(withinTrackedEntries()
         && "[MPC::setOutputMatrices] C has a nonzero entry the solver does "
            "not track (see ModelSparsity).");
  output_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setOutputMatrices(const Ref<const MatrixXd>& C,
                            const Ref<const MatrixXd>& D)
{
  requireOutputInputs("setOutputMatrices");
  validateShape(C, opts_.num_outputs, state_dim_, "setOutputMatrices", "C");
  validateShape(D, opts_.num_outputs, input_dim_, "setOutputMatrices", "D");
  for (int k{0}; k < (data_.C_stride == 0 ? 1 : horizon_steps_ + 1); ++k)
    data_.C(k) = C;
  for (int k{0}; k < (data_.D_stride == 0 ? 1 : horizon_steps_); ++k)
    data_.D(k) = D;
  // not checked in Release, where it would cost every output update
  assert(withinTrackedEntries()
         && "[MPC::setOutputMatrices] C or D has a nonzero entry the solver "
            "does not track (see ModelSparsity).");
  output_set_ = true;
  pending_ |= DataChange::Weights;
}

// Time-varying outputs. As for the model, a change of any step marks the
// whole category.

void MPC::validateOutputStep(const int k, const char* caller) const
{
  if (k < 0 || k > horizon_steps_)
    throw std::invalid_argument(std::string{"[MPC::"} + caller
                                + "] k must be in [0, horizon_steps], got "
                                + std::to_string(k) + ".");
}

void MPC::setOutputMatrices(const int k, const Ref<const MatrixXd>& C)
{
  requireOutputCost("setOutputMatrices");
  requireModelVariation("setOutputMatrices",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateOutputStep(k, "setOutputMatrices");
  validateShape(C, opts_.num_outputs, state_dim_, "setOutputMatrices", "C");
  data_.C(k) = C;
  if (opts_.use_output_feedthrough && k < horizon_steps_)
    data_.D(k).setZero();
  assert(withinTrackedEntries()
         && "[MPC::setOutputMatrices] C has a nonzero entry the solver does "
            "not track (see ModelSparsity).");
  output_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setOutputMatrices(const int k,
                            const Ref<const MatrixXd>& C,
                            const Ref<const MatrixXd>& D)
{
  requireOutputInputs("setOutputMatrices");
  requireModelVariation("setOutputMatrices",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateStep(k, "setOutputMatrices");
  validateShape(C, opts_.num_outputs, state_dim_, "setOutputMatrices", "C");
  validateShape(D, opts_.num_outputs, input_dim_, "setOutputMatrices", "D");
  data_.C(k) = C;
  data_.D(k) = D;
  assert(withinTrackedEntries()
         && "[MPC::setOutputMatrices] C or D has a nonzero entry the solver "
            "does not track (see ModelSparsity).");
  output_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setOutputMatricesTrajectory(const Ref<const MatrixXd>& C_traj)
{
  requireOutputCost("setOutputMatricesTrajectory");
  requireModelVariation("setOutputMatricesTrajectory",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateShape(C_traj, opts_.num_outputs, x_traj_dim_ + state_dim_,
                "setOutputMatricesTrajectory", "C_traj");
  data_.Cy = C_traj;
  data_.Dy.setZero();
  assert(withinTrackedEntries()
         && "[MPC::setOutputMatricesTrajectory] C_traj has a nonzero entry "
            "the solver does not track (see ModelSparsity).");
  output_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setOutputMatricesTrajectory(const Ref<const MatrixXd>& C_traj,
                                      const Ref<const MatrixXd>& D_traj)
{
  requireOutputInputs("setOutputMatricesTrajectory");
  requireModelVariation("setOutputMatricesTrajectory",
                        opts_.model == ModelVariation::TimeVarying,
                        "ModelVariation::TimeVarying");
  validateShape(C_traj, opts_.num_outputs, x_traj_dim_ + state_dim_,
                "setOutputMatricesTrajectory", "C_traj");
  validateShape(D_traj, opts_.num_outputs, u_traj_dim_,
                "setOutputMatricesTrajectory", "D_traj");
  data_.Cy = C_traj;
  data_.Dy = D_traj;
  assert(withinTrackedEntries()
         && "[MPC::setOutputMatricesTrajectory] C_traj or D_traj has a "
            "nonzero entry the solver does not track (see ModelSparsity).");
  output_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setOutputWeights(const Ref<const VectorXd>& W_diag)
{
  requireOutputCost("setOutputWeights");
  validateSize(W_diag.size(), opts_.num_outputs, "setOutputWeights", "W_diag");
  if (!isWeight(W_diag))
    throw std::invalid_argument("[MPC::setOutputWeights] Output weights must "
                                "be finite and non-negative.");
  data_.W_diag = W_diag;
  data_.Wf_diag = W_diag;
  pending_ |= DataChange::Weights;
}

void MPC::setOutputWeightsTerminal(const Ref<const VectorXd>& Wf_diag)
{
  requireOutputCost("setOutputWeightsTerminal");
  validateSize(Wf_diag.size(), opts_.num_outputs, "setOutputWeightsTerminal",
               "Wf_diag");
  if (!isWeight(Wf_diag))
    throw std::invalid_argument("[MPC::setOutputWeightsTerminal] Terminal "
                                "output weights must be finite and "
                                "non-negative.");
  data_.Wf_diag = Wf_diag;
  pending_ |= DataChange::Weights;
}

void MPC::setReferenceOutput(const Ref<const VectorXd>& y_step)
{
  requireOutputCost("setReferenceOutput");
  validateSize(y_step.size(), opts_.num_outputs, "setReferenceOutput",
               "y_step");
  data_.y_ref = y_step.replicate(horizon_steps_ + 1, 1);
  pending_ |= DataChange::References;
}

void MPC::setReferenceOutputTrajectory(const Ref<const MatrixXd>& y_traj)
{
  requireOutputCost("setReferenceOutputTrajectory");
  copySteps(stepView(y_traj, opts_.num_outputs, horizon_steps_ + 1,
                     "setReferenceOutputTrajectory", "y_traj"),
            data_.y_ref);
  pending_ |= DataChange::References;
}

void MPC::requireStateCost(const char* func) const
{
  if (!detail::tracksStates(opts_.state_output_cost))
    throw std::logic_error(std::string{"[MPC::"} + func
                           + "] The states are not tracked (state_output_cost "
                             "is Outputs or Off).");
}

void MPC::requireLinearCost(const char* func) const
{
  if (!opts_.use_linear_cost)
    throw std::logic_error(std::string{"[MPC::"} + func
                           + "] The linear cost is not enabled "
                             "(use_linear_cost is false).");
}

void MPC::requireOutputCost(const char* func) const
{
  if (!detail::tracksOutputs(opts_.state_output_cost))
    throw std::logic_error(std::string{"[MPC::"} + func
                           + "] The outputs are not tracked (state_output_cost "
                             "is States or Off).");
}

void MPC::requireOutputInputs(const char* func) const
{
  if (!opts_.use_output_feedthrough)
    throw std::logic_error(std::string{"[MPC::"} + func
                           + "] The outputs do not depend on the inputs "
                             "(use_output_feedthrough is false).");
}

void MPC::setInputLimits(const Ref<const VectorXd>& u_min,
                         const Ref<const VectorXd>& u_max)
{
  validateSize(u_min.size(), input_dim_, "setInputLimits", "u_min");
  validateSize(u_max.size(), input_dim_, "setInputLimits", "u_max");
  if ((u_max - u_min).minCoeff() < 0.0)
    throw std::invalid_argument(
        "[MPC::setInputLimits] u_min cannot be greater than u_max.");
  data_.u_min = u_min;
  data_.u_max = u_max;
  u_lims_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setStateLimits(const Ref<const VectorXd>& x_min,
                         const Ref<const VectorXd>& x_max)
{
  if (opts_.state_bounds == StateBoundMode::Off)
    throw std::logic_error("[MPC::setStateLimits] State bounds are not enabled "
                           "(state_bounds is Off).");
  // one entry per bounded state
  const Index num_bounded{static_cast<Index>(bounded_states_.size())};
  validateSize(x_min.size(), num_bounded, "setStateLimits", "x_min");
  validateSize(x_max.size(), num_bounded, "setStateLimits", "x_max");
  if ((x_max - x_min).minCoeff() < 0.0)
    throw std::invalid_argument(
        "[MPC::setStateLimits] x_min cannot be greater than x_max.");
  data_.x_min = x_min;
  data_.x_max = x_max;
  x_lims_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setStateBoundPenalties(const Ref<const VectorXd>& l1,
                                 const Ref<const VectorXd>& l2)
{
  if (opts_.state_bounds != StateBoundMode::Soft)
    throw std::logic_error("[MPC::setStateBoundPenalties] Soft state "
                           "bounds are not enabled (state_bounds is not "
                           "Soft).");
  validatePenalties(l1, l2, static_cast<Index>(bounded_states_.size()),
                    "setStateBoundPenalties");
  data_.x_soft_l1 = l1;
  data_.x_soft_l2 = l2;
  x_penalties_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setGeneralConstraintsHard(const Ref<const MatrixXd>& Hx,
                                    const Ref<const MatrixXd>& Hu,
                                    const Ref<const VectorXd>& h_min,
                                    const Ref<const VectorXd>& h_max)
{
  requireConstraints(opts_.num_general_constraints_hard,
                     "setGeneralConstraintsHard",
                     "num_general_constraints_hard");
  if (setGeneralConstraintData(data_.general_hard, Hx, Hu, h_min, h_max,
                               "setGeneralConstraintsHard"))
    pending_ |= DataChange::ConstraintMatrices;
  general_hard_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setGeneralConstraintsSoft(const Ref<const MatrixXd>& Hx,
                                    const Ref<const MatrixXd>& Hu,
                                    const Ref<const VectorXd>& h_min,
                                    const Ref<const VectorXd>& h_max)
{
  requireConstraints(opts_.num_general_constraints_soft,
                     "setGeneralConstraintsSoft",
                     "num_general_constraints_soft");
  if (setGeneralConstraintData(data_.general_soft, Hx, Hu, h_min, h_max,
                               "setGeneralConstraintsSoft"))
    pending_ |= DataChange::ConstraintMatrices;
  general_soft_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setTerminalConstraintsHard(const Ref<const MatrixXd>& Hf,
                                     const Ref<const VectorXd>& hf_min,
                                     const Ref<const VectorXd>& hf_max)
{
  requireConstraints(opts_.num_terminal_constraints_hard,
                     "setTerminalConstraintsHard",
                     "num_terminal_constraints_hard");
  if (setTerminalConstraintData(data_.terminal_hard, Hf, hf_min, hf_max,
                                "setTerminalConstraintsHard"))
    pending_ |= DataChange::ConstraintMatrices;
  terminal_hard_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setTerminalConstraintsSoft(const Ref<const MatrixXd>& Hf,
                                     const Ref<const VectorXd>& hf_min,
                                     const Ref<const VectorXd>& hf_max)
{
  requireConstraints(opts_.num_terminal_constraints_soft,
                     "setTerminalConstraintsSoft",
                     "num_terminal_constraints_soft");
  if (setTerminalConstraintData(data_.terminal_soft, Hf, hf_min, hf_max,
                                "setTerminalConstraintsSoft"))
    pending_ |= DataChange::ConstraintMatrices;
  terminal_soft_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setGeneralConstraintPenalties(const Ref<const VectorXd>& l1,
                                        const Ref<const VectorXd>& l2)
{
  if (opts_.num_general_constraints_soft == 0)
    throw std::logic_error("[MPC::setGeneralConstraintPenalties] Soft general "
                           "constraints are not enabled "
                           "(num_general_constraints_soft is zero).");
  validatePenalties(l1, l2, opts_.num_general_constraints_soft,
                    "setGeneralConstraintPenalties");
  data_.h_soft_l1 = l1;
  data_.h_soft_l2 = l2;
  general_penalties_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setTerminalConstraintPenalties(const Ref<const VectorXd>& l1,
                                         const Ref<const VectorXd>& l2)
{
  if (opts_.num_terminal_constraints_soft == 0)
    throw std::logic_error("[MPC::setTerminalConstraintPenalties] Soft "
                           "terminal constraints are not enabled "
                           "(num_terminal_constraints_soft is zero).");
  validatePenalties(l1, l2, opts_.num_terminal_constraints_soft,
                    "setTerminalConstraintPenalties");
  data_.hf_soft_l1 = l1;
  data_.hf_soft_l2 = l2;
  terminal_penalties_set_ = true;
  pending_ |= DataChange::Weights;
}

void MPC::setSlewRate(const Ref<const VectorXd>& slew_rate)
{
  if (opts_.slew_bounds == SlewBoundMode::Off)
    throw std::logic_error("[MPC::setSlewRate] Slew rate is not enabled.");
  validateSize(slew_rate.size(), input_dim_, "setSlewRate", "slew_rate");
  // infinite rates are allowed (no limit); a NaN fails the comparison
  if (!(slew_rate.array() >= 0.0).all())
    throw std::invalid_argument(
        "[MPC::setSlewRate] Slew rate must be non-negative.");
  data_.slew_rate = slew_rate;
  slew_rate_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setSlewRateInitial(const Ref<const VectorXd>& u0_slew)
{
  if (!opts_.slew_initial_input)
    throw std::logic_error(
        "[MPC::setSlewRateInitial] Initial slew rate is not enabled.");
  validateSize(u0_slew.size(), input_dim_, "setSlewRateInitial", "u0_slew");
  if (!(u0_slew.array() >= 0.0).all())
    throw std::invalid_argument(
        "[MPC::setSlewRateInitial] Slew rate must be non-negative.");
  data_.u0_slew = u0_slew;
  slew0_rate_set_ = true;
  pending_ |= DataChange::Limits;
}

void MPC::setPreviousInput(const Ref<const VectorXd>& u_prev)
{
  if (!usesPreviousInput())
    throw std::logic_error("[MPC::setPreviousInput] The initial slew rate "
                           "and the input rate cost are not enabled.");
  validateSize(u_prev.size(), input_dim_, "setPreviousInput", "u_prev");
  data_.u_prev = u_prev;
  pending_ |= DataChange::PreviousInput;
}

VectorXd MPC::getStateWeights() const
{
  requireStateCost("getStateWeights");
  return data_.Q_diag;
}

const VectorXd& MPC::getLinearCostStateTrajectory() const
{
  requireLinearCost("getLinearCostStateTrajectory");
  return data_.q_x;
}

const VectorXd& MPC::getLinearCostInputTrajectory() const
{
  requireLinearCost("getLinearCostInputTrajectory");
  return data_.q_u;
}

const MatrixXd& MPC::getOutputStateMatrix() const
{
  requireOutputCost("getOutputStateMatrix");
  return data_.Cy;
}

const MatrixXd& MPC::getOutputInputMatrix() const
{
  requireOutputInputs("getOutputInputMatrix");
  return data_.Dy;
}

void MPC::getOutputMatrices(const int k, Ref<MatrixXd> C) const
{
  requireOutputCost("getOutputMatrices");
  validateOutputStep(k, "getOutputMatrices");
  validateShape(C, opts_.num_outputs, state_dim_, "getOutputMatrices", "C");
  C = data_.C(k);
}

void MPC::getOutputMatrices(const int k, Ref<MatrixXd> C, Ref<MatrixXd> D) const
{
  requireOutputInputs("getOutputMatrices");
  validateStep(k, "getOutputMatrices");
  validateShape(C, opts_.num_outputs, state_dim_, "getOutputMatrices", "C");
  validateShape(D, opts_.num_outputs, input_dim_, "getOutputMatrices", "D");
  C = data_.C(k);
  D = data_.D(k);
}

const VectorXd& MPC::getOutputWeights() const
{
  requireOutputCost("getOutputWeights");
  return data_.W_diag;
}

const VectorXd& MPC::getOutputWeightsTerminal() const
{
  requireOutputCost("getOutputWeightsTerminal");
  return data_.Wf_diag;
}

const VectorXd& MPC::getReferenceOutputTrajectory() const
{
  requireOutputCost("getReferenceOutputTrajectory");
  return data_.y_ref;
}

MatrixXd MPC::getStateWeightsTerminal() const { return data_.Qf; }

VectorXd MPC::getInputWeights() const
{
  if (opts_.input_cost == InputCostMode::Off)
    throw std::logic_error("[MPC::getInputWeights] Input cost is not enabled "
                           "(input_cost is Off).");
  return data_.R_diag;
}

const VectorXd& MPC::getInputRateWeights() const
{
  if (opts_.input_rate_cost == InputRateCostMode::Off)
    throw std::logic_error(
        "[MPC::getInputRateWeights] Input rate cost is not enabled.");
  return data_.R_rate;
}

const VectorXd& MPC::getStateMin() const
{
  if (opts_.state_bounds == StateBoundMode::Off)
    throw std::logic_error("[MPC::getStateMin] State bounds are not enabled "
                           "(state_bounds is Off).");
  return data_.x_min;
}

const VectorXd& MPC::getStateMax() const
{
  if (opts_.state_bounds == StateBoundMode::Off)
    throw std::logic_error("[MPC::getStateMax] State bounds are not enabled "
                           "(state_bounds is Off).");
  return data_.x_max;
}

const VectorXd& MPC::getStateBoundL1Penalties() const
{
  if (opts_.state_bounds != StateBoundMode::Soft)
    throw std::logic_error("[MPC::getStateBoundL1Penalties] Soft state "
                           "bounds are not enabled (state_bounds is not "
                           "Soft).");
  return data_.x_soft_l1;
}

const VectorXd& MPC::getStateBoundL2Penalties() const
{
  if (opts_.state_bounds != StateBoundMode::Soft)
    throw std::logic_error("[MPC::getStateBoundL2Penalties] Soft state "
                           "bounds are not enabled (state_bounds is not "
                           "Soft).");
  return data_.x_soft_l2;
}

const MatrixXd& MPC::getGeneralConstraintStateMatrixHard() const
{
  requireConstraints(opts_.num_general_constraints_hard,
                     "getGeneralConstraintStateMatrixHard",
                     "num_general_constraints_hard");
  return data_.general_hard.Hx;
}

const MatrixXd& MPC::getGeneralConstraintStateMatrixSoft() const
{
  requireConstraints(opts_.num_general_constraints_soft,
                     "getGeneralConstraintStateMatrixSoft",
                     "num_general_constraints_soft");
  return data_.general_soft.Hx;
}

const MatrixXd& MPC::getGeneralConstraintInputMatrixHard() const
{
  requireConstraints(opts_.num_general_constraints_hard,
                     "getGeneralConstraintInputMatrixHard",
                     "num_general_constraints_hard");
  return data_.general_hard.Hu;
}

const MatrixXd& MPC::getGeneralConstraintInputMatrixSoft() const
{
  requireConstraints(opts_.num_general_constraints_soft,
                     "getGeneralConstraintInputMatrixSoft",
                     "num_general_constraints_soft");
  return data_.general_soft.Hu;
}

const VectorXd& MPC::getGeneralConstraintMinHard() const
{
  requireConstraints(opts_.num_general_constraints_hard,
                     "getGeneralConstraintMinHard",
                     "num_general_constraints_hard");
  return data_.general_hard.h_min;
}

const VectorXd& MPC::getGeneralConstraintMinSoft() const
{
  requireConstraints(opts_.num_general_constraints_soft,
                     "getGeneralConstraintMinSoft",
                     "num_general_constraints_soft");
  return data_.general_soft.h_min;
}

const VectorXd& MPC::getGeneralConstraintMaxHard() const
{
  requireConstraints(opts_.num_general_constraints_hard,
                     "getGeneralConstraintMaxHard",
                     "num_general_constraints_hard");
  return data_.general_hard.h_max;
}

const VectorXd& MPC::getGeneralConstraintMaxSoft() const
{
  requireConstraints(opts_.num_general_constraints_soft,
                     "getGeneralConstraintMaxSoft",
                     "num_general_constraints_soft");
  return data_.general_soft.h_max;
}

const VectorXd& MPC::getGeneralConstraintL1Penalties() const
{
  if (opts_.num_general_constraints_soft == 0)
    throw std::logic_error("[MPC::getGeneralConstraintL1Penalties] Soft "
                           "general constraints are not enabled.");
  return data_.h_soft_l1;
}

const VectorXd& MPC::getGeneralConstraintL2Penalties() const
{
  if (opts_.num_general_constraints_soft == 0)
    throw std::logic_error("[MPC::getGeneralConstraintL2Penalties] Soft "
                           "general constraints are not enabled.");
  return data_.h_soft_l2;
}

const MatrixXd& MPC::getTerminalConstraintMatrixHard() const
{
  requireConstraints(opts_.num_terminal_constraints_hard,
                     "getTerminalConstraintMatrixHard",
                     "num_terminal_constraints_hard");
  return data_.terminal_hard.Hf;
}

const MatrixXd& MPC::getTerminalConstraintMatrixSoft() const
{
  requireConstraints(opts_.num_terminal_constraints_soft,
                     "getTerminalConstraintMatrixSoft",
                     "num_terminal_constraints_soft");
  return data_.terminal_soft.Hf;
}

const VectorXd& MPC::getTerminalConstraintMinHard() const
{
  requireConstraints(opts_.num_terminal_constraints_hard,
                     "getTerminalConstraintMinHard",
                     "num_terminal_constraints_hard");
  return data_.terminal_hard.hf_min;
}

const VectorXd& MPC::getTerminalConstraintMinSoft() const
{
  requireConstraints(opts_.num_terminal_constraints_soft,
                     "getTerminalConstraintMinSoft",
                     "num_terminal_constraints_soft");
  return data_.terminal_soft.hf_min;
}

const VectorXd& MPC::getTerminalConstraintMaxHard() const
{
  requireConstraints(opts_.num_terminal_constraints_hard,
                     "getTerminalConstraintMaxHard",
                     "num_terminal_constraints_hard");
  return data_.terminal_hard.hf_max;
}

const VectorXd& MPC::getTerminalConstraintMaxSoft() const
{
  requireConstraints(opts_.num_terminal_constraints_soft,
                     "getTerminalConstraintMaxSoft",
                     "num_terminal_constraints_soft");
  return data_.terminal_soft.hf_max;
}

const VectorXd& MPC::getTerminalConstraintL1Penalties() const
{
  if (opts_.num_terminal_constraints_soft == 0)
    throw std::logic_error("[MPC::getTerminalConstraintL1Penalties] Soft "
                           "terminal constraints are not enabled.");
  return data_.hf_soft_l1;
}

const VectorXd& MPC::getTerminalConstraintL2Penalties() const
{
  if (opts_.num_terminal_constraints_soft == 0)
    throw std::logic_error("[MPC::getTerminalConstraintL2Penalties] Soft "
                           "terminal constraints are not enabled.");
  return data_.hf_soft_l2;
}

const VectorXd& MPC::getSlewRate() const
{
  if (opts_.slew_bounds == SlewBoundMode::Off)
    throw std::logic_error("[MPC::getSlewRate] Slew rate is not enabled.");
  return data_.slew_rate;
}

const VectorXd& MPC::getSlewRateInitial() const
{
  if (!opts_.slew_initial_input)
    throw std::logic_error(
        "[MPC::getSlewRateInitial] Initial slew rate is not enabled.");
  return data_.u0_slew;
}

const VectorXd& MPC::getPreviousInput() const
{
  if (!usesPreviousInput())
    throw std::logic_error("[MPC::getPreviousInput] The initial slew rate "
                           "and the input rate cost are not enabled.");
  return data_.u_prev;
}

const VectorXd& MPC::getReferenceInputControlPoints() const
{
  if (opts_.input_cost != InputCostMode::ControlPoints)
    throw std::logic_error("[MPC::getReferenceInputControlPoints] Requires "
                           "input_cost to be InputCostMode::ControlPoints.");
  return data_.ctrls_ref;
}

const VectorXd& MPC::getReferenceInputTrajectory() const
{
  if (opts_.input_cost != InputCostMode::Trajectory)
    throw std::logic_error("[MPC::getReferenceInputTrajectory] Requires "
                           "input_cost to be InputCostMode::Trajectory.");
  return data_.u_ref;
}

std::ostream& operator<<(std::ostream& os, const Formulation formulation)
{
  os << (formulation == Formulation::Sparse ? "Sparse" : "Condensed");
  return os;
}

std::ostream& print(std::ostream& os, const MPC& mpc, bool capitalize_bools)
{
  const Parameterization& param{mpc.getParameterization()};

  os << mpc.getClassName() << ":\n  formulation = " << mpc.getFormulation()
     << "\n  state_dim = " << mpc.getStateDim()
     << "\n  input_dim = " << mpc.getInputDim()
     << "\n  parameterization = " << param << "\n  options = ";
  print(os, mpc.getOptions(), capitalize_bools);
  os << "\n  solver_initialized = ";
  if (capitalize_bools)
    os << (mpc.isSolverInitialized() ? "True" : "False");
  else
    os << (mpc.isSolverInitialized() ? "true" : "false");

  const IOFormat fmt{
      StreamPrecision, DontAlignCols, ", ", ", ", "", "", "[", "]"};
  const IOFormat mat_fmt{
      StreamPrecision, DontAlignCols, ", ", ", ", "[", "]", "[", "]"};
  // a dense terminal weight as a matrix, a diagonal one as its diagonal
  const MatrixXd Qf{mpc.getStateWeightsTerminal()};
  if (detail::tracksStates(mpc.getOptions().state_output_cost))
    os << "\n  Q = " << mpc.getStateWeights().format(fmt);
  os << "\n  Qf = ";
  if (Qf.isDiagonal(0.0))
    os << Qf.diagonal().format(fmt);
  else
    os << Qf.format(mat_fmt);
  if (detail::tracksOutputs(mpc.getOptions().state_output_cost)) {
    os << "\n  C = " << mpc.getOutputStateMatrix().format(mat_fmt);
    if (mpc.getOptions().use_output_feedthrough)
      os << "\n  D = " << mpc.getOutputInputMatrix().format(mat_fmt);
    os << "\n  W = " << mpc.getOutputWeights().format(fmt);
    os << "\n  Wf = " << mpc.getOutputWeightsTerminal().format(fmt);
  }
  if (mpc.getOptions().input_cost != InputCostMode::Off)
    os << "\n  R = " << mpc.getInputWeights().format(fmt);
  if (mpc.getOptions().input_rate_cost != InputRateCostMode::Off)
    os << "\n  R_rate = " << mpc.getInputRateWeights().format(fmt);
  os << "\n  u_min = " << mpc.getInputMin().format(fmt)
     << "\n  u_max = " << mpc.getInputMax().format(fmt);
  if (mpc.getOptions().state_bounds != StateBoundMode::Off)
    os << "\n  x_min = " << mpc.getStateMin().format(fmt)
       << "\n  x_max = " << mpc.getStateMax().format(fmt);
  if (mpc.getOptions().state_bounds == StateBoundMode::Soft)
    os << "\n  x_soft_l1 = " << mpc.getStateBoundL1Penalties().format(fmt)
       << "\n  x_soft_l2 = " << mpc.getStateBoundL2Penalties().format(fmt);
  if (mpc.getOptions().slew_initial_input)
    os << "\n  u0_slew = " << mpc.getSlewRateInitial().format(fmt);
  if (mpc.getOptions().slew_bounds != SlewBoundMode::Off)
    os << "\n  slew_rate = " << mpc.getSlewRate().format(fmt);
  if (mpc.getOptions().num_general_constraints_hard > 0)
    os << "\n  Hx_hard = "
       << mpc.getGeneralConstraintStateMatrixHard().format(mat_fmt)
       << "\n  Hu_hard = "
       << mpc.getGeneralConstraintInputMatrixHard().format(mat_fmt)
       << "\n  h_min_hard = " << mpc.getGeneralConstraintMinHard().format(fmt)
       << "\n  h_max_hard = " << mpc.getGeneralConstraintMaxHard().format(fmt);
  if (mpc.getOptions().num_general_constraints_soft > 0)
    os << "\n  Hx_soft = "
       << mpc.getGeneralConstraintStateMatrixSoft().format(mat_fmt)
       << "\n  Hu_soft = "
       << mpc.getGeneralConstraintInputMatrixSoft().format(mat_fmt)
       << "\n  h_min_soft = " << mpc.getGeneralConstraintMinSoft().format(fmt)
       << "\n  h_max_soft = " << mpc.getGeneralConstraintMaxSoft().format(fmt);
  if (mpc.getOptions().num_general_constraints_soft > 0)
    os << "\n  h_soft_l1 = "
       << mpc.getGeneralConstraintL1Penalties().format(fmt)
       << "\n  h_soft_l2 = "
       << mpc.getGeneralConstraintL2Penalties().format(fmt);
  if (mpc.getOptions().num_terminal_constraints_hard > 0)
    os << "\n  Hf_hard = "
       << mpc.getTerminalConstraintMatrixHard().format(mat_fmt)
       << "\n  hf_min_hard = " << mpc.getTerminalConstraintMinHard().format(fmt)
       << "\n  hf_max_hard = "
       << mpc.getTerminalConstraintMaxHard().format(fmt);
  if (mpc.getOptions().num_terminal_constraints_soft > 0)
    os << "\n  Hf_soft = "
       << mpc.getTerminalConstraintMatrixSoft().format(mat_fmt)
       << "\n  hf_min_soft = " << mpc.getTerminalConstraintMinSoft().format(fmt)
       << "\n  hf_max_soft = "
       << mpc.getTerminalConstraintMaxSoft().format(fmt);
  if (mpc.getOptions().num_terminal_constraints_soft > 0)
    os << "\n  hf_soft_l1 = "
       << mpc.getTerminalConstraintL1Penalties().format(fmt)
       << "\n  hf_soft_l2 = "
       << mpc.getTerminalConstraintL2Penalties().format(fmt);
  return os;
}

std::ostream&
printInline(std::ostream& os, const MPC& mpc, bool capitalize_bools)
{
  const Parameterization& param{mpc.getParameterization()};

  os << mpc.getClassName() << "(formulation=" << mpc.getFormulation()
     << ", state_dim=" << mpc.getStateDim()
     << ", input_dim=" << mpc.getInputDim() << ", parameterization=" << param
     << ", options=";
  print(os, mpc.getOptions(), capitalize_bools);
  os << ", solver_initialized=";
  if (capitalize_bools)
    os << (mpc.isSolverInitialized() ? "True" : "False");
  else
    os << (mpc.isSolverInitialized() ? "true" : "false");

  const IOFormat fmt{
      StreamPrecision, DontAlignCols, ", ", ", ", "", "", "[", "]"};
  const IOFormat mat_fmt{
      StreamPrecision, DontAlignCols, ", ", ", ", "[", "]", "[", "]"};
  // a dense terminal weight as a matrix, a diagonal one as its diagonal
  const MatrixXd Qf{mpc.getStateWeightsTerminal()};
  if (detail::tracksStates(mpc.getOptions().state_output_cost))
    os << ", Q=" << mpc.getStateWeights().format(fmt);
  os << ", Qf=";
  if (Qf.isDiagonal(0.0))
    os << Qf.diagonal().format(fmt);
  else
    os << Qf.format(mat_fmt);
  if (detail::tracksOutputs(mpc.getOptions().state_output_cost)) {
    os << ", C=" << mpc.getOutputStateMatrix().format(mat_fmt);
    if (mpc.getOptions().use_output_feedthrough)
      os << ", D=" << mpc.getOutputInputMatrix().format(mat_fmt);
    os << ", W=" << mpc.getOutputWeights().format(fmt);
    os << ", Wf=" << mpc.getOutputWeightsTerminal().format(fmt);
  }
  if (mpc.getOptions().input_cost != InputCostMode::Off)
    os << ", R=" << mpc.getInputWeights().format(fmt);
  if (mpc.getOptions().input_rate_cost != InputRateCostMode::Off)
    os << ", R_rate=" << mpc.getInputRateWeights().format(fmt);
  os << ", u_min=" << mpc.getInputMin().format(fmt)
     << ", u_max=" << mpc.getInputMax().format(fmt);
  if (mpc.getOptions().state_bounds != StateBoundMode::Off)
    os << ", x_min=" << mpc.getStateMin().format(fmt)
       << ", x_max=" << mpc.getStateMax().format(fmt);
  if (mpc.getOptions().state_bounds == StateBoundMode::Soft)
    os << ", x_soft_l1=" << mpc.getStateBoundL1Penalties().format(fmt)
       << ", x_soft_l2=" << mpc.getStateBoundL2Penalties().format(fmt);
  if (mpc.getOptions().slew_initial_input)
    os << ", u0_slew=" << mpc.getSlewRateInitial().format(fmt);
  if (mpc.getOptions().slew_bounds != SlewBoundMode::Off)
    os << ", slew_rate=" << mpc.getSlewRate().format(fmt);
  if (mpc.getOptions().num_general_constraints_hard > 0)
    os << ", Hx_hard="
       << mpc.getGeneralConstraintStateMatrixHard().format(mat_fmt)
       << ", Hu_hard="
       << mpc.getGeneralConstraintInputMatrixHard().format(mat_fmt)
       << ", h_min_hard=" << mpc.getGeneralConstraintMinHard().format(fmt)
       << ", h_max_hard=" << mpc.getGeneralConstraintMaxHard().format(fmt);
  if (mpc.getOptions().num_general_constraints_soft > 0)
    os << ", Hx_soft="
       << mpc.getGeneralConstraintStateMatrixSoft().format(mat_fmt)
       << ", Hu_soft="
       << mpc.getGeneralConstraintInputMatrixSoft().format(mat_fmt)
       << ", h_min_soft=" << mpc.getGeneralConstraintMinSoft().format(fmt)
       << ", h_max_soft=" << mpc.getGeneralConstraintMaxSoft().format(fmt);
  if (mpc.getOptions().num_general_constraints_soft > 0)
    os << ", h_soft_l1=" << mpc.getGeneralConstraintL1Penalties().format(fmt)
       << ", h_soft_l2=" << mpc.getGeneralConstraintL2Penalties().format(fmt);
  if (mpc.getOptions().num_terminal_constraints_hard > 0)
    os << ", Hf_hard=" << mpc.getTerminalConstraintMatrixHard().format(mat_fmt)
       << ", hf_min_hard=" << mpc.getTerminalConstraintMinHard().format(fmt)
       << ", hf_max_hard=" << mpc.getTerminalConstraintMaxHard().format(fmt);
  if (mpc.getOptions().num_terminal_constraints_soft > 0)
    os << ", Hf_soft=" << mpc.getTerminalConstraintMatrixSoft().format(mat_fmt)
       << ", hf_min_soft=" << mpc.getTerminalConstraintMinSoft().format(fmt)
       << ", hf_max_soft=" << mpc.getTerminalConstraintMaxSoft().format(fmt);
  if (mpc.getOptions().num_terminal_constraints_soft > 0)
    os << ", hf_soft_l1=" << mpc.getTerminalConstraintL1Penalties().format(fmt)
       << ", hf_soft_l2=" << mpc.getTerminalConstraintL2Penalties().format(fmt);
  os << ')';
  return os;
}

std::ostream& operator<<(std::ostream& os, const MPC& mpc)
{
  return print(os, mpc);
}

} // namespace affine_mpc
