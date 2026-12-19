#ifndef AFFINE_MPC_QP_TERMS_HPP
#define AFFINE_MPC_QP_TERMS_HPP

// Internal (not installed): the features of the MPC problem as QP terms. Each
// term writes one cost or one block of constraint rows through the
// formulation, so the same term works for every formulation.

#include <Eigen/Core>
#include <cstddef>
#include <vector>

#include "affine_mpc/detail/mpc_data.hpp"
#include "affine_mpc/detail/vector_parameterization.hpp"
#include "formulation.hpp"

namespace affine_mpc::detail {

/**
 * One feature of the QP: a cost (added into P and q through the formulation)
 * or a block of constraint rows it owns and overwrites.
 *
 * The matrix part (P or the rows of A) and the vector part (q or the bounds)
 * are updated separately, each when a category it depends on changes. Parts
 * that depend on X0 are updated by every solve(); the others by prepare() or
 * the start of solve(). Parts with no dependencies are written once.
 */
class QPTerm
{
public:
  virtual ~QPTerm() = default;

  /// Declare the constraint rows the term owns (costs own none), its extra
  /// variables, and the entries of P and A it writes. Entries are written by
  /// position (QPEntries), never through the matrices; entries the term writes
  /// through the formulation (state rows, control point costs) are declared
  /// with the formulation's declare functions.
  virtual void declare(QPLayout& /*layout*/, FormulationImpl& /*f*/) {}
  /// Whether the term is a cost (adds into P and q).
  virtual bool isCost() const noexcept { return false; }
  /// Categories that change the term's part of P or of A.
  virtual DataChangeSet matrixDependsOn(const FormulationImpl& f) const = 0;
  /// Categories that change the term's part of q or of the bounds.
  ///
  /// When both parts run for a change, the matrix part runs first (see
  /// QPBuilder::apply()), and the X0 update runs only vector parts. So a
  /// vector part may read state its matrix part caches (e.g. the nonzero
  /// entries of a constraint matrix) if every category that refreshes that
  /// state is also in vectorDependsOn().
  virtual DataChangeSet vectorDependsOn(const FormulationImpl& f) const = 0;
  /// Cache what the term derives from the weights alone. Called for the cost
  /// terms on every change of the weights, before any matrix or vector part,
  /// so both parts may read the cache.
  virtual void cacheWeights(const MPCData& /*d*/) {}
  virtual void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) = 0;
  virtual void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) = 0;

  /// The constraints declared by declare() (empty for costs).
  const ConstraintBlock& constraints() const noexcept { return constraints_; }

protected:
  ConstraintBlock constraints_{};
};

/// Entries with values fixed at construction (constant rows of A).
struct ConstantEntries
{
  QPEntries entries;
  std::vector<double> values; // in the order of the entries

  void declare(int row, int col, double value)
  {
    entries.declare(row, col);
    values.push_back(value);
  }
  void write()
  {
    for (std::size_t i{0}; i < values.size(); ++i)
      entries.set(static_cast<Eigen::Index>(i), values[i]);
  }
};

/**
 * The slacks that soften a block of constraints lo_j <= g_r <= hi_j: one slack
 * s_j >= 0 per constrained quantity j, shared over the horizon, widens both
 * sides, lo_j - s_j <= g_r <= hi_j + s_j. One constraint can not hold a slack
 * on both sides, so each side is its own one-sided constraint: the upper block
 * (g_r - s_j <= hi_j), the lower block (g_r + s_j >= lo_j), then s >= 0. The
 * term writes g and the bounds of both blocks; constraint r of each block uses
 * slack j = r % (number of slacks), so the constraints are grouped by step.
 * SlackPenalty prices the slacks.
 */
class SoftConstraints
{
public:
  /// Declare the slacks and the soft block, `per_side` constraints in each of
  /// the upper and lower blocks (a multiple of `num_slacks`).
  void declare(QPLayout& layout, int num_slacks, int per_side);
  /// Write the slack columns (constant).
  void writeMatrix() { slack_A_.write(); }
  /// Write the bounds of s >= 0.
  void writeSlackBounds(QP& qp) const;

  /// The whole block: the upper, the lower, then the s >= 0 constraints.
  ConstraintBlock constraints() const noexcept
  {
    return {upper_.offset, upper_.size + lower_.size + nonneg_.size};
  }
  const ConstraintBlock& upper() const noexcept { return upper_; }
  const ConstraintBlock& lower() const noexcept { return lower_; }
  const VarBlock& slack() const noexcept { return slack_; }
  /// The open sides of the upper and lower constraints, one per slack.
  const Eigen::VectorXd& minusInf() const noexcept { return minus_inf_; }
  const Eigen::VectorXd& plusInf() const noexcept { return plus_inf_; }

private:
  VarBlock slack_;
  ConstraintBlock upper_, lower_, nonneg_;
  ConstantEntries slack_A_; // the slack columns
  Eigen::VectorXd minus_inf_, plus_inf_;
};

/// 1/2 sum_k (x_k - x_ref,k)^T Q_k (x_k - x_ref,k), with Q_{T-1} = Q_f (Q_k
/// diagonal for k < T - 1; Q_f diagonal or dense). Without tracked states
/// (StateOutputCostMode Outputs or Off), only the terminal cost on x_T.
class StateTrackingCost final : public QPTerm
{
public:
  StateTrackingCost(int state_dim, int horizon_steps, bool stage_cost);
  bool isCost() const noexcept override { return true; }
  DataChangeSet matrixDependsOn(const FormulationImpl& f) const override
  {
    return DataChangeSet{DataChange::Weights} | f.stateMatrixDependsOn();
  }
  DataChangeSet vectorDependsOn(const FormulationImpl& f) const override
  {
    return DataChange::Weights | DataChange::References
           | f.stateMatrixDependsOn() | f.stateOffsetDependsOn();
  }
  void cacheWeights(const MPCData& d) override;
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  // From cacheWeights(): the diagonal weights stacked over the horizon (zero
  // before x_T without the stage cost), the last block Q_f's diagonal, and
  // Q_f's off-diagonal part, added when it is nonzero
  const bool stage_cost_;
  const Eigen::Index first_; // the first nonzero entry of Q_bar_
  Eigen::VectorXd Q_bar_;
  Eigen::MatrixXd Qf_offdiag_;
  bool Qf_dense_{false};
};

/// 1/2 sum_i (c_i - c_ref,i)^T R (c_i - c_ref,i) on the control points
/// (InputCostMode::ControlPoints).
class ControlPointTrackingCost final : public QPTerm
{
public:
  explicit ControlPointTrackingCost(const VectorParameterization& input_param);
  bool isCost() const noexcept override { return true; }
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights;
  }
  DataChangeSet vectorDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights | DataChange::References;
  }
  void cacheWeights(const MPCData& d) override;
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  Eigen::VectorXd R_bar_; // R repeated for every control point
};

/// q_x,k^T x_k + q_u,k^T u_k on the predicted states x_1, ..., x_T and the
/// sampled inputs u_0, ..., u_{T-1} (`use_linear_cost`). Only the cost vector:
/// per input channel, the input part is Phi^T q_u on the control points.
class LinearCost final : public QPTerm
{
public:
  LinearCost(int state_dim, const VectorParameterization& input_param);
  bool isCost() const noexcept override { return true; }
  void declare(QPLayout&, FormulationImpl& f) override
  {
    f.declareStateLinear();
  }
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return {};
  }
  DataChangeSet vectorDependsOn(const FormulationImpl& f) const override
  {
    return DataChangeSet{DataChange::References} | f.stateMatrixDependsOn();
  }
  void updateMatrix(const MPCData&, FormulationImpl&, QP&) override {}
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  const VectorParameterization& input_param_;
  // halved like the rest of the cost (the QP minimizes J / 2)
  Eigen::VectorXd half_q_x_; // the state part, q_x / 2
  Eigen::VectorXd q_c_;      // the input part, on all coefficients
};

/// 1/2 sum_k (y_k - y_ref,k)^T diag(W_k) (y_k - y_ref,k) for the outputs
/// y_k = C_k x_k + D_k u_k, k = 0, ..., T-1, and y_T = C_T x_T, with W_k = W
/// for k < T and W_T = W_f (tracked outputs, `state_output_cost`), written by
/// the formulation. x_0 is the measured state, so the k = 0 term only acts
/// through D u_0.
class OutputCost final : public QPTerm
{
public:
  OutputCost(int num_outputs, bool with_inputs) :
      num_outputs_{num_outputs}, with_inputs_{with_inputs}
  {}
  bool isCost() const noexcept override { return true; }
  void declare(QPLayout& layout, FormulationImpl& f) override
  {
    f.declareOutputCost(layout, num_outputs_, with_inputs_);
  }
  DataChangeSet matrixDependsOn(const FormulationImpl& f) const override
  {
    return DataChangeSet{DataChange::Weights} | f.stateMatrixDependsOn();
  }
  DataChangeSet vectorDependsOn(const FormulationImpl& f) const override
  {
    return DataChange::Weights | DataChange::References | DataChange::X0
           | f.stateMatrixDependsOn() | f.stateOffsetDependsOn();
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP&) override
  {
    f.addOutputCostMatrix(d);
  }
  void updateVector(const MPCData& d, FormulationImpl& f, QP&) override
  {
    f.addOutputCostVector(d);
  }

private:
  const int num_outputs_;
  const bool with_inputs_;
};

/// A symmetric matrix G on one input channel's control points, added on every
/// channel's control points times that channel's weight (G (x) diag(w) in the
/// interleaved layout). G depends only on the basis, so its nonzero entries
/// are kept once. Used by the cost terms on the sampled inputs.
class ChannelMatrix
{
public:
  /// Keep the nonzero entries of G (num_control_points square).
  explicit ChannelMatrix(const Eigen::MatrixXd& G);
  /// Declare the entries on every channel (allocates the values).
  void declare(const VectorParameterization& input_param,
               QPLayout& layout,
               FormulationImpl& f);
  /// Add G times weights(ch) on each channel ch.
  void add(const VectorParameterization& input_param,
           const Eigen::VectorXd& weights,
           FormulationImpl& f);

private:
  struct Entry // a nonzero G(i, j) between control points i and j
  {
    int i, j;
    double value;
  };
  std::vector<Entry> G_;
  // G on each channel's control points (channel by channel, G_'s order), and
  // its values times the weights
  QPEntries P_c_;
  Eigen::VectorXd P_c_values_;
};

/// 1/2 sum_k (u_k - u_ref,k)^T R (u_k - u_ref,k) over the sampled inputs
/// k = 0, ..., T-1 (InputCostMode::Trajectory).
///
/// Per input channel, the samples are Phi c, so the matrix part is
/// G = Phi^T Phi times the channel's weight (banded, bandwidth 2 degree + 1
/// for B-splines; dense for custom bases), and the linear part is
/// -Phi^T R u_ref, accumulated from the basis band of each sample.
class InputTrajectoryTrackingCost final : public QPTerm
{
public:
  explicit InputTrajectoryTrackingCost(
      const VectorParameterization& input_param);
  bool isCost() const noexcept override { return true; }
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights;
  }
  DataChangeSet vectorDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights | DataChange::References;
  }
  void declare(QPLayout& layout, FormulationImpl& f) override;
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  const VectorParameterization& input_param_;
  ChannelMatrix G_;
  Eigen::VectorXd q_c_; // the linear part, on all coefficients
};

/// 1/2 sum_k (u_k - u_{k-1})^T R_rate (u_k - u_{k-1}) over the sampled inputs
/// (InputRateCostMode::Trajectory), or its control point form
/// 1/2 sum_i w_i (c_i - c_{i-1})^T R_rate (c_i - c_{i-1}) with
/// w_i = p / (t_{i+p} - t_i) (InputRateCostMode::ControlPoints), both with the
/// first change u_0 - u_prev.
///
/// Per input channel, the differences are D Phi c - e_0 u_prev, where Phi maps
/// the channel's control points to its samples and D takes differences (its
/// first row is e_0^T). So the matrix part is G = (D Phi)^T (D Phi) times the
/// channel's weight, and the linear part is -Phi_0^T R_rate u_prev (Phi_0 is
/// the first row of Phi, the basis weights of u_0). With ControlPoints, G is
/// instead e_0 e_0^T + sum_i w_i (e_i - e_{i-1}) (e_i - e_{i-1})^T
/// (tridiagonal), since u_0 = c_0 for a clamped B-spline. G is banded and
/// depends only on the basis, so it is computed once.
class InputRateCost final : public QPTerm
{
public:
  InputRateCost(const VectorParameterization& input_param,
                InputRateCostMode mode);
  bool isCost() const noexcept override { return true; }
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights;
  }
  DataChangeSet vectorDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights | DataChange::PreviousInput;
  }
  void declare(QPLayout& layout, FormulationImpl& f) override;
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  struct Phi0Entry // a nonzero Phi_0(i)
  {
    int i;
    double value;
  };

  InputRateCost(const VectorParameterization& input_param,
                InputRateCostMode mode,
                const Eigen::MatrixXd& Phi);

  const VectorParameterization& input_param_;
  ChannelMatrix G_;
  std::vector<Phi0Entry> phi0_;
  Eigen::VectorXd q_c_; // the linear part, on all coefficients
};

/// u_min <= M c <= u_max on each input channel's control points c, where the
/// rows of M are chosen by the InputBoundMode so that bounding M c bounds
/// every sampled input: the identity (ControlPoints), the sampled basis rows
/// that make it exact (Trajectory, or any mode with a custom basis), or the map
/// from the control points to the refined control points after knot
/// insertion (Refined, or the sampled rows when those are fewer). M is banded
/// and depends only on the basis, so it is computed once.
class InputBounds final : public QPTerm
{
public:
  InputBounds(const VectorParameterization& input_param,
              InputBoundMode mode,
              int min_refined_intervals);
  void declare(QPLayout& layout, FormulationImpl& f) override;
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return {};
  }
  DataChangeSet vectorDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Limits;
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  // The rows of M in banded form: row r is the sum over i of weights(i, r)
  // times control point start[r] + i. Empty: M is the identity.
  struct BoundRows
  {
    std::vector<int> start;
    Eigen::MatrixXd weights;
    // leave zero weights out of the pattern (refined rows, whose band often
    // has exact zeros where no knot was inserted); the sampled rows keep the
    // whole band
    bool skip_zeros{false};
  };
  static BoundRows boundRows(const VectorParameterization& input_param,
                             InputBoundMode mode,
                             int min_refined_intervals);

  const VectorParameterization& input_param_;
  const BoundRows M_;
  const int num_bounded_; // number of bounded rows per channel
  ConstantEntries A_;
};

/// |u_0 - u_prev| <= u0_slew (`slew_initial_input`).
class InitialSlew final : public QPTerm
{
public:
  explicit InitialSlew(const VectorParameterization& input_param) :
      input_param_{input_param}
  {}
  void declare(QPLayout& layout, FormulationImpl& f) override;
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return {};
  }
  DataChangeSet vectorDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Limits | DataChange::PreviousInput;
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  const VectorParameterization& input_param_;
  ConstantEntries A_;
};

/// |u_k - u_{k-1}| <= du_max for k = 1, ..., T-1 (`slew_bounds`, du_max set
/// with setSlewRate()).
///
/// Each row r bounds a weighted sum of one input channel's control points,
/// D_r c, by factor_r du_max, with the same rows and factors for every
/// channel (interleaved: row r of channel ch is row r m + ch of the block).
/// Either the control point differences c_i - c_{i-1}, with the factors of a
/// degree-p B-spline's derivative control points, (t_{i+p} - t_i) / p (1 for
/// degree 0), or the sampled differences (phi_k - phi_{k-1})^T c with factor
/// 1 (SlewBoundMode::Trajectory when the control point rows are not exact). The
/// rows and factors depend only on the basis, so they are computed once and a
/// limit change only rewrites the bounds.
class SlewBounds final : public QPTerm
{
public:
  SlewBounds(const VectorParameterization& input_param, SlewBoundMode mode);
  void declare(QPLayout& layout, FormulationImpl& f) override;
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return {};
  }
  DataChangeSet vectorDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Limits;
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  struct Entry // a nonzero D(row, cp) on one channel's control points
  {
    int row, cp;
    double value;
  };

  const VectorParameterization& input_param_;
  std::vector<Entry> D_;        // the rows on one channel
  std::vector<double> factors_; // the limit factor of each row
  ConstantEntries A_;
};

/// x_min <= x_{k,i} <= x_max at every step k for each bounded state i
/// (StateBoundMode::Hard or Soft; `bounded_states` selects them).
///
/// Soft (StateBoundMode::Soft): one slack s_j >= 0 per bounded state, shared
/// over the horizon, widens both of its limits,
/// x_min,j - s_j <= x_{k,i_j} <= x_max,j + s_j (see SoftConstraints).
class StateBounds final : public QPTerm
{
public:
  StateBounds(const std::vector<int>& states,
              int state_dim,
              int horizon_steps,
              bool soft);
  void declare(QPLayout& layout, FormulationImpl& f) override;
  DataChangeSet matrixDependsOn(const FormulationImpl& f) const override
  {
    return f.stateMatrixDependsOn();
  }
  DataChangeSet vectorDependsOn(const FormulationImpl& f) const override
  {
    return DataChangeSet{DataChange::Limits} | f.stateOffsetDependsOn();
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

  /// The slack variables (empty unless soft).
  const VarBlock& slack() const noexcept { return soft_.slack(); }

private:
  const StateRowMap states_; // the bounded states (rows of the identity)
  const int T_;
  const bool is_soft_;
  SoftConstraints soft_; // soft only
  // the formulation's rows
  StateConstraints hard_constraints_, upper_constraints_, lower_constraints_;
};

/// h_min <= Hx x_k + Hu u_k <= h_max at every step k = 0, ..., T-1, p rows per
/// step.
///
/// The QP's predicted states are x_1, ..., x_T, and x_0 is the measured state:
/// the k = 0 rows are Hu u_0 with Hx x_0 moved into the bounds (so the bounds
/// depend on X0 in every formulation), and the rows for k >= 1 are the
/// formulation's state rows Hx x_k plus Hu u_k on the control points. A k = 0
/// row without an input part is left unbounded.
///
/// The term holds the hard or the soft constraints (`data`), where for the soft
/// ones a slack s_i >= 0 per constraint, shared over the horizon, widens both
/// of its bounds (see SoftConstraints).
class GeneralConstraints final : public QPTerm
{
public:
  GeneralConstraints(const VectorParameterization& input_param,
                     GeneralConstraintData MPCData::* data,
                     int num_constraints,
                     int state_dim,
                     bool soft);
  void declare(QPLayout& layout, FormulationImpl& f) override;
  DataChangeSet matrixDependsOn(const FormulationImpl& f) const override
  {
    return DataChangeSet{DataChange::ConstraintMatrices}
           | f.stateMatrixDependsOn();
  }
  DataChangeSet vectorDependsOn(const FormulationImpl& f) const override
  {
    return DataChange::Limits | DataChange::ConstraintMatrices | DataChange::X0
           | f.stateOffsetDependsOn();
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

  /// The slack variables (empty unless soft).
  const VarBlock& slack() const noexcept { return soft_.slack(); }

private:
  // Declare Hu u_k on the control points for the block from QP row `qp_row`
  void declareInputPart(int qp_row);
  // Bounds of the k = 0 rows from QP row `qp_row` (Hx x_0 moved into them)
  void setInitialBounds(
      const MPCData& d, QP& qp, int qp_row, bool lower, bool upper) const;

  const VectorParameterization& input_param_;
  GeneralConstraintData MPCData::* const data_;
  const int p_, T_;
  const bool is_soft_;
  StateRowMap Hx_; // the nonzero entries of Hx (refreshed with the matrix)
  SoftConstraints soft_; // soft only
  // the formulation's rows Hx x_k for k >= 1 (soft: of the upper and the
  // lower block)
  StateConstraints state_constraints_, lower_state_constraints_;
  // Hu times the basis weights of u_k, a p x m block per step k and band
  // entry, on the control points (soft: for the upper, then the lower block)
  QPEntries Hu_;
  Eigen::VectorXd Hx0_;     // Hx x_0
  const bool u0_has_basis_; // whether u_0 depends on the control points
};

/// hf_min <= Hf x_T <= hf_max.
///
/// The term holds the hard or the soft constraints (`data`), where for the soft
/// ones a slack s_i >= 0 per constraint widens both of its bounds (see
/// SoftConstraints).
class TerminalConstraints final : public QPTerm
{
public:
  TerminalConstraints(TerminalConstraintData MPCData::* data,
                      int num_constraints,
                      int state_dim,
                      int horizon_steps,
                      bool soft);
  void declare(QPLayout& layout, FormulationImpl& f) override;
  DataChangeSet matrixDependsOn(const FormulationImpl& f) const override
  {
    return DataChangeSet{DataChange::ConstraintMatrices}
           | f.stateMatrixDependsOn();
  }
  DataChangeSet vectorDependsOn(const FormulationImpl& f) const override
  {
    return DataChange::Limits | DataChange::ConstraintMatrices
           | f.stateOffsetDependsOn();
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

  /// The slack variables (empty unless soft).
  const VarBlock& slack() const noexcept { return soft_.slack(); }

private:
  TerminalConstraintData MPCData::* const data_;
  const int T_;
  const bool is_soft_;
  StateRowMap Hf_; // the nonzero entries of Hf (refreshed with the matrix)
  SoftConstraints soft_; // soft only
  // the formulation's rows Hf x_T (soft: of the upper and the lower block)
  StateConstraints state_constraints_, lower_state_constraints_;
};

/// l1^T s + s^T diag(l2) s on the slacks s of a SoftConstraints block, in the
/// units of the rest of the cost (so 1/2 of it enters the QP). The penalties
/// are the MPCData members `l1` and `l2`.
class SlackPenalty final : public QPTerm
{
public:
  using Penalty = Eigen::VectorXd MPCData::*;
  SlackPenalty(const VarBlock& slack, Penalty l1, Penalty l2) :
      slack_{slack}, l1_{l1}, l2_{l2}, half_l1_{slack.size}
  {}
  bool isCost() const noexcept override { return true; }
  DataChangeSet matrixDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights;
  }
  DataChangeSet vectorDependsOn(const FormulationImpl&) const override
  {
    return DataChange::Weights;
  }
  void updateMatrix(const MPCData& d, FormulationImpl& f, QP& qp) override;
  void updateVector(const MPCData& d, FormulationImpl& f, QP& qp) override;

private:
  const VarBlock slack_;
  const Penalty l1_, l2_;
  Eigen::VectorXd half_l1_; // the linear part, l1 / 2
};

} // namespace affine_mpc::detail

#endif // AFFINE_MPC_QP_TERMS_HPP
