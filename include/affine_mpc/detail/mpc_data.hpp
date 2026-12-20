#ifndef AFFINE_MPC_DETAIL_MPC_DATA_HPP
#define AFFINE_MPC_DETAIL_MPC_DATA_HPP

/**
 * @file detail/mpc_data.hpp
 * @brief Defines MPCData and the change categories: the internal MPC data
 *   (as opposed to the QP data built from it) shared by MPC and the
 *   formulations.
 *
 * Internal: installed only because public headers include it (MPC holds
 * these types by value); not part of the public API.
 */

#include <Eigen/Core>
#include <cstdint>
#include <limits>
#include <numeric>
#include <type_traits>
#include <vector>

#include "affine_mpc/options.hpp"

namespace affine_mpc::detail {

/**
 * @enum DataChange
 * @brief Internal: categories of MPC data changes. Each category updates
 *   a different part of the QP, so a setter only marks its category and the
 *   QP is updated once per category in MPC::prepare() or MPC::solve().
 *
 * The initial state x0 is never pending: solve() applies it every call. It is
 * still a category (X0, the highest bit and not part of DataChangeSet::all())
 * so the QP terms can declare which of their parts depend on it. A new
 * category takes the bit of X0, and X0 moves to the next one.
 */
enum class DataChange : std::uint16_t
{
  ModelOffset = 1 << 0, ///< model offset `wd` (QP vectors only)
  Model = 1 << 1,       ///< model matrices `Ad`, `Bd` (QP matrices)
  /// cost weights `Q`, `Q_f`, `R`, `R_rate`, `W`, `W_f`, the output matrices
  /// `C`, `D`, and the penalties of the soft state bounds and constraints
  /// (cost matrix and vector)
  Weights = 1 << 2,
  /// state, input, and output references and the linear cost (cost vector)
  References = 1 << 3,
  /// input and state limits, slew rates, general and terminal constraint
  /// bounds (bounds)
  Limits = 1 << 4,
  /// `u_prev` of the initial slew rate (bounds) and the input rate cost (cost
  /// vector)
  PreviousInput = 1 << 5,
  /// general and terminal constraint matrices `Hx`, `Hu`, `Hf` (QP matrices)
  ConstraintMatrices = 1 << 6,
  X0 = 1 << 7, ///< initial state (applied by every solve())
};

/**
 * @class DataChangeSet
 * @brief Internal: a set of DataChange categories.
 */
class DataChangeSet
{
  using Bits = std::underlying_type_t<DataChange>;

public:
  constexpr DataChangeSet() noexcept = default;
  constexpr DataChangeSet(DataChange change) noexcept :
      bits_{static_cast<Bits>(change)}
  {}

  /// @brief Every category that can be pending (all but X0).
  static constexpr DataChangeSet all() noexcept
  {
    DataChangeSet set;
    set.bits_ = static_cast<Bits>(static_cast<Bits>(DataChange::X0) - 1);
    return set;
  }

  /// @brief Whether no category is in the set.
  constexpr bool empty() const noexcept { return bits_ == 0; }

  /// @brief Whether any category of `other` is in the set.
  constexpr bool has(DataChangeSet other) const noexcept
  {
    return (bits_ & other.bits_) != 0;
  }

  constexpr DataChangeSet operator|(DataChangeSet other) const noexcept
  {
    DataChangeSet set;
    set.bits_ = static_cast<Bits>(bits_ | other.bits_);
    return set;
  }

  constexpr DataChangeSet operator&(DataChangeSet other) const noexcept
  {
    DataChangeSet set;
    set.bits_ = static_cast<Bits>(bits_ & other.bits_);
    return set;
  }

  constexpr DataChangeSet& operator|=(DataChangeSet other) noexcept
  {
    bits_ |= other.bits_;
    return *this;
  }

  constexpr bool operator==(DataChangeSet other) const noexcept
  {
    return bits_ == other.bits_;
  }

  constexpr bool operator!=(DataChangeSet other) const noexcept
  {
    return bits_ != other.bits_;
  }

private:
  Bits bits_{0};
};

constexpr DataChangeSet operator|(DataChange lhs, DataChange rhs) noexcept
{
  return DataChangeSet{lhs} | rhs;
}

/**
 * @brief Internal: the indices of the bounded states with state bounds
 *   (Options::bounded_states, or every state when it is empty), and none
 *   with StateBoundMode::Off.
 */
inline std::vector<int> boundedStates(const Options& opts, int state_dim)
{
  if (opts.state_bounds == StateBoundMode::Off)
    return {};
  if (!opts.bounded_states.empty())
    return opts.bounded_states;
  std::vector<int> all(state_dim);
  std::iota(all.begin(), all.end(), 0);
  return all;
}

/// @brief Internal: whether the states are tracked (the stage state cost).
inline bool tracksStates(StateOutputCostMode mode) noexcept
{
  return mode == StateOutputCostMode::States
         || mode == StateOutputCostMode::StatesAndOutputs;
}

/// @brief Internal: whether the outputs are tracked (the output cost).
inline bool tracksOutputs(StateOutputCostMode mode) noexcept
{
  return mode == StateOutputCostMode::Outputs
         || mode == StateOutputCostMode::StatesAndOutputs;
}

/// @brief Internal: general constraints h_min <= Hx x_k + Hu u_k <= h_max at
///   every step, the hard or the soft ones (p rows each).
struct GeneralConstraintData
{
  GeneralConstraintData() = default;
  GeneralConstraintData(int p, int state_dim, int input_dim) :
      Hx{Eigen::MatrixXd::Zero(p, state_dim)},
      Hu{Eigen::MatrixXd::Zero(p, input_dim)},
      h_min{Eigen::VectorXd::Constant(
          p, -std::numeric_limits<double>::infinity())},
      h_max{
          Eigen::VectorXd::Constant(p, std::numeric_limits<double>::infinity())}
  {}

  Eigen::MatrixXd Hx, Hu;
  Eigen::VectorXd h_min, h_max;
};

/// @brief Internal: terminal constraints hf_min <= Hf x_T <= hf_max, the hard
///   or the soft ones (p rows each).
struct TerminalConstraintData
{
  TerminalConstraintData() = default;
  TerminalConstraintData(int p, int state_dim) :
      Hf{Eigen::MatrixXd::Zero(p, state_dim)},
      hf_min{Eigen::VectorXd::Constant(
          p, -std::numeric_limits<double>::infinity())},
      hf_max{
          Eigen::VectorXd::Constant(p, std::numeric_limits<double>::infinity())}
  {}

  Eigen::MatrixXd Hf;
  Eigen::VectorXd hf_min, hf_max;
};

/**
 * @struct MPCData
 * @brief Internal: the MPC problem as set through the MPC setters (model,
 *   weights, references, limits, and the previous input). Owned by MPC,
 *   which validates every value; formulations only read it. Not part of the
 *   stable API and not exposed in Python.
 *
 * Optional members are allocated only when their option is enabled.
 */
struct MPCData
{
  /**
   * @brief Allocate the data and set the defaults (zero model, unit weights,
   *   zero references, infinite limits and slew rates, zero previous input).
   * @param state_dim State dimension.
   * @param input_dim Input dimension.
   * @param horizon_steps Number of horizon steps.
   * @param num_ctrl_pts Number of control points.
   * @param opts Options enabled at construction.
   */
  MPCData(int state_dim,
          int input_dim,
          int horizon_steps,
          int num_ctrl_pts,
          const Options& opts) :
      model{opts.model},
      A_stride{model == ModelVariation::TimeVarying ? state_dim : 0},
      B_stride{model == ModelVariation::TimeVarying ? input_dim : 0},
      w_stride{model == ModelVariation::TimeInvariant ? 0 : state_dim},
      C_stride{model == ModelVariation::TimeVarying ? state_dim : 0},
      D_stride{model == ModelVariation::TimeVarying ? input_dim : 0},
      B_cols{input_dim},
      wd_size{state_dim},
      Q_diag{Eigen::VectorXd::Ones(state_dim)},
      // without tracked states, no default pull of x_T toward x_ref,T
      Qf{(tracksStates(opts.state_output_cost) ? 1.0 : 0.0)
         * Eigen::MatrixXd::Identity(state_dim, state_dim)},
      x_ref{Eigen::VectorXd::Zero(state_dim * horizon_steps)},
      u_min{Eigen::VectorXd::Constant(input_dim, -inf)},
      u_max{Eigen::VectorXd::Constant(input_dim, inf)},
      x0{Eigen::VectorXd::Zero(state_dim)}
  {
    int steps{
        modelSteps(opts.model, ModelVariation::TimeVarying, horizon_steps)};
    Ad.setZero(state_dim, state_dim * steps);
    Bd.setZero(state_dim, input_dim * steps);
    steps = modelSteps(opts.model, ModelVariation::TimeVaryingOffset,
                       horizon_steps);
    wd.setZero(state_dim * steps);
    if (opts.input_cost != InputCostMode::Off)
      R_diag.setOnes(input_dim);
    if (opts.use_linear_cost) {
      q_x.setZero(state_dim * horizon_steps);
      q_u.setZero(input_dim * horizon_steps);
    }
    if (const int p{opts.num_outputs}; p > 0) {
      // C_0, ..., C_T (C_T for the terminal output) and D_0, ..., D_{T-1}
      const int C_steps{
          opts.model == ModelVariation::TimeVarying ? horizon_steps + 1 : 1};
      Cy.setZero(p, state_dim * C_steps);
      if (opts.use_output_feedthrough)
        Dy.setZero(p, Bd.cols());
      W_diag.setOnes(p);
      Wf_diag.setOnes(p);
      y_ref.setZero(p * (horizon_steps + 1));
    }
    if (opts.input_cost == InputCostMode::ControlPoints)
      ctrls_ref.setZero(input_dim * num_ctrl_pts);
    else if (opts.input_cost == InputCostMode::Trajectory)
      u_ref.setZero(input_dim * horizon_steps);
    if (opts.slew_initial_input)
      u0_slew.setConstant(input_dim, inf);
    if (opts.slew_initial_input
        || opts.input_rate_cost != InputRateCostMode::Off)
      u_prev.setZero(input_dim);
    if (opts.input_rate_cost != InputRateCostMode::Off)
      R_rate.setOnes(input_dim);
    if (opts.slew_bounds != SlewBoundMode::Off)
      slew_rate.setConstant(input_dim, inf);
    if (opts.state_bounds != StateBoundMode::Off) {
      const int num_bounded{
          static_cast<int>(boundedStates(opts, state_dim).size())};
      x_min.setConstant(num_bounded, -inf);
      x_max.setConstant(num_bounded, inf);
      if (opts.state_bounds == StateBoundMode::Soft) {
        x_soft_l1.setZero(num_bounded);
        x_soft_l2.setZero(num_bounded);
      }
    }
    general_hard = {opts.num_general_constraints_hard, state_dim, input_dim};
    general_soft = {opts.num_general_constraints_soft, state_dim, input_dim};
    h_soft_l1.setZero(opts.num_general_constraints_soft);
    h_soft_l2.setZero(opts.num_general_constraints_soft);
    terminal_hard = {opts.num_terminal_constraints_hard, state_dim};
    terminal_soft = {opts.num_terminal_constraints_soft, state_dim};
    hf_soft_l1.setZero(opts.num_terminal_constraints_soft);
    hf_soft_l2.setZero(opts.num_terminal_constraints_soft);
  }

  static constexpr double inf{std::numeric_limits<double>::infinity()};

  /// The number of stored models (or offsets): T when the model variation is
  /// at least `varying`, else one.
  static int
  modelSteps(ModelVariation model, ModelVariation varying, int horizon_steps)
  {
    return static_cast<int>(model) >= static_cast<int>(varying) ? horizon_steps
                                                                : 1;
  }

  /// Discrete state matrix: A (n x n), or A_0, ..., A_{T-1} side by side
  /// (n x nT) with ModelVariation::TimeVarying.
  Eigen::MatrixXd Ad;
  /// Discrete input matrix: B (n x m), or B_0, ..., B_{T-1} side by side
  /// (n x mT) with ModelVariation::TimeVarying.
  Eigen::MatrixXd Bd;
  /// Discrete model offset: w (n), or w_0, ..., w_{T-1} stacked (nT, the
  /// memory of an n x T matrix) with a time-varying model or offset.
  Eigen::VectorXd wd;

  /// Whether the model may change along the horizon (Options::model)
  const ModelVariation model;
  /// The offset between consecutive steps' models in Ad's and Bd's columns
  /// and wd's entries: zero where every step shares one model or offset
  const Eigen::Index A_stride, B_stride, w_stride;
  /// The offset between consecutive steps' output matrices in Cy's and Dy's
  /// columns: zero where every step shares one
  const Eigen::Index C_stride, D_stride;
  /// The columns of B (input_dim) and the size of w (state_dim)
  const Eigen::Index B_cols, wd_size;

  /// Whether the model matrices differ per step (ModelVariation::TimeVarying).
  bool varyingMatrices() const noexcept { return A_stride != 0; }
  /// Whether the model offset differs per step (both varying modes).
  bool varyingOffset() const noexcept { return w_stride != 0; }
  /// The state matrix A_k of step k (A itself when it is shared).
  auto A(Eigen::Index k) const
  {
    return Ad.middleCols(k * A_stride, Ad.rows());
  }
  /// The input matrix B_k of step k (B itself when it is shared).
  auto B(Eigen::Index k) const { return Bd.middleCols(k * B_stride, B_cols); }
  /// The offset w_k of step k (w itself when it is shared).
  auto w(Eigen::Index k) const { return wd.segment(k * w_stride, wd_size); }
  /// Writable views of step k's model (the shared one when it is shared).
  auto A(Eigen::Index k) { return Ad.middleCols(k * A_stride, Ad.rows()); }
  auto B(Eigen::Index k) { return Bd.middleCols(k * B_stride, B_cols); }
  auto w(Eigen::Index k) { return wd.segment(k * w_stride, wd_size); }

  /// diagonal state weights, one per state, for every step but the last
  Eigen::VectorXd Q_diag;
  /// terminal state weight (symmetric, with a non-negative diagonal)
  Eigen::MatrixXd Qf;
  /// diagonal input weights, one per input (`input_cost` not Off)
  Eigen::VectorXd R_diag;
  /// diagonal input rate weights, one per input (`input_rate_cost`)
  Eigen::VectorXd R_rate;

  /// linear cost on the states x_1, ..., x_T and the sampled inputs
  /// u_0, ..., u_{T-1}, stacked over the horizon (`use_linear_cost`)
  Eigen::VectorXd q_x, q_u;
  /// tracked outputs (`state_output_cost`): y_k = C_k x_k + D_k u_k for
  /// k < T and y_T = C_T x_T, with C (p x n) and D (p x m), or C_0, ..., C_T
  /// and D_0, ..., D_{T-1} side by side with ModelVariation::TimeVarying (as
  /// Ad and Bd); D is empty without `use_output_feedthrough`
  Eigen::MatrixXd Cy, Dy;
  /// the diagonal stage and terminal output weights, and the references
  /// y_ref,0, ..., y_ref,T stacked
  Eigen::VectorXd W_diag, Wf_diag, y_ref;

  /// The output matrices C_k (k <= T) and D_k (k < T) of step k (C and D
  /// themselves when they are shared).
  auto C(Eigen::Index k) const
  {
    return Cy.middleCols(k * C_stride, Ad.rows());
  }
  auto D(Eigen::Index k) const { return Dy.middleCols(k * D_stride, B_cols); }
  auto C(Eigen::Index k) { return Cy.middleCols(k * C_stride, Ad.rows()); }
  auto D(Eigen::Index k) { return Dy.middleCols(k * D_stride, B_cols); }

  Eigen::VectorXd x_ref; ///< stacked reference states over the horizon
  /// stacked reference control points (InputCostMode::ControlPoints)
  Eigen::VectorXd ctrls_ref;
  /// stacked reference sampled inputs over the horizon
  /// (InputCostMode::Trajectory)
  Eigen::VectorXd u_ref;

  Eigen::VectorXd u_min, u_max; ///< input limits
  /// limits of the bounded states (`state_bounds`, see boundedStates())
  Eigen::VectorXd x_min, x_max;
  /// L1 and L2 penalties on the slack of each bounded state
  /// (StateBoundMode::Soft)
  Eigen::VectorXd x_soft_l1, x_soft_l2;
  /// slew rate per sample step, |u_k - u_{k-1}| for k >= 1 (`slew_bounds`)
  Eigen::VectorXd slew_rate;
  Eigen::VectorXd u0_slew; ///< initial input slew rate
  /// previous input (`slew_initial_input` or `input_rate_cost`)
  Eigen::VectorXd u_prev;

  /// general constraints (empty without them)
  GeneralConstraintData general_hard, general_soft;
  /// L1 and L2 penalties on the slack of each soft general constraint
  Eigen::VectorXd h_soft_l1, h_soft_l2;
  /// terminal constraints (empty without them)
  TerminalConstraintData terminal_hard, terminal_soft;
  /// L1 and L2 penalties on the slack of each soft terminal constraint
  Eigen::VectorXd hf_soft_l1, hf_soft_l2;

  /// the initial state of the last solve() (X0, set by MPC before the QP
  /// parts that depend on it are updated)
  Eigen::VectorXd x0;
};

} // namespace affine_mpc::detail

#endif // AFFINE_MPC_DETAIL_MPC_DATA_HPP
