#ifndef AFFINE_MPC_FORMULATION_HPP
#define AFFINE_MPC_FORMULATION_HPP

// Internal (not installed): the row layout and the formulations
// that map state-space costs and constraints onto the QP variables.

#include <Eigen/Core>
#include <memory>
#include <vector>

#include "affine_mpc/detail/mpc_data.hpp"
#include "affine_mpc/detail/qp.hpp"
#include "affine_mpc/detail/vector_parameterization.hpp"
#include "qp_entries.hpp"

namespace affine_mpc::detail {

/// A contiguous block of constraint rows.
struct ConstraintBlock
{
  int offset{0};
  int size{0};
};

/**
 * The entries the sparse formulation tracks beyond its fixed pattern.
 *
 * Of the model matrices Ad, Bd and the output matrices C, D (the output
 * cost): column-major indices into each matrix, or every entry (`full`), as
 * chosen by ModelSparsity. Values outside the tracked entries must be zero. A
 * time-varying model has one entry set per matrix, applied to every step (the
 * indices are into one step's matrix).
 *
 * Of the terminal state block of P above its diagonal: all of it
 * (`terminal_full`) or none, from the values at initialization whatever the
 * ModelSparsity (see trackTerminalFor()). Without it, Q_f and the terminal
 * output cost's C_T^T diag(W_f) C_T must be diagonal.
 */
struct TrackedEntries
{
  bool Ad_full{true}, Bd_full{true}, C_full{true}, D_full{true};
  bool terminal_full{true};
  std::vector<Eigen::Index> Ad, Bd, C, D; ///< sorted, used when not full

  /// Every entry of every matrix.
  static TrackedEntries all() { return {}; }
  /// The nonzero entries of d.Ad, d.Bd, d.C, and d.D (full when a matrix has
  /// no zero); for a time-varying model, the union of every step's nonzero
  /// entries. The terminal block is set by trackTerminalFor().
  static TrackedEntries nonzerosOf(const MPCData& d);
  /// Track the terminal block only when it can be nonzero: a dense d.Qf, or an
  /// output row with two tracked entries of C (so C_T^T diag(W_f) C_T can be
  /// dense). Untracked, a diagonal Q_f costs OSQP no fill in the x_T block.
  void trackTerminalFor(const MPCData& d);
  /// Whether every matrix and the terminal block are full.
  bool allFull() const noexcept
  {
    return Ad_full && Bd_full && C_full && D_full && terminal_full;
  }
};

/// A contiguous block of QP variables.
struct VarBlock
{
  int offset{0};
  int size{0};
};

/**
 * A matrix H (p x n) applied to a state in constraint rows, H x_k. It is
 * stored by its nonzero entries in row order, so the rows cost O(nnz(H)) per
 * step: a selection of states (rows of the identity, one entry per row) and a
 * general matrix share the same rows.
 */
class StateRowMap
{
public:
  struct Entry
  {
    int row, state;
    double value;
  };
  /// The rows of the identity for the given states (strictly increasing).
  static StateRowMap selection(const std::vector<int>& states, int state_dim);
  /// Room for a general p x n matrix, set with assign().
  static StateRowMap general(int rows, int state_dim);

  /// Store the nonzero entries of H (p x n), without allocating.
  void assign(const Eigen::Ref<const Eigen::MatrixXd>& H);
  /// Whether the stored entries are exactly the nonzero entries of H (for
  /// debug checks that a cached map is current).
  bool matches(const Eigen::Ref<const Eigen::MatrixXd>& H) const;

  int rows() const noexcept { return rows_; }
  /// Whether H is the identity (a selection of every state), which the
  /// formulations write as one block.
  bool isIdentity() const noexcept { return identity_; }
  /// Whether H is a general matrix, whose nonzero entries can change (a
  /// selection's entries are fixed).
  bool isGeneral() const noexcept { return general_; }
  const std::vector<Entry>& entries() const noexcept { return entries_; }

private:
  StateRowMap(int rows, bool identity, bool general) :
      rows_{rows}, identity_{identity}, general_{general}
  {}
  int rows_;
  bool identity_, general_;
  std::vector<Entry> entries_;
};

/// Constraint rows H x_k for the predicted states x_k,
/// k = first_step, ..., first_step + num_steps - 1 (1 <= k <= T), H.rows()
/// rows per step in step order from block.offset. Returned by
/// FormulationImpl::declareStateConstraints() and passed back to write the
/// rows.
struct StateConstraints
{
  ConstraintBlock block;
  int first_step{1};
  int num_steps{0};
  QPEntries* entries{nullptr}; // the formulation's entries, if it declares any
};

/// Hands out QP variables (after the formulation's own) and constraint rows in
/// declaration order, and collects the entries of P and A that writers declare
/// (construction only). The builder resolves the entries once the QP is
/// allocated.
class QPLayout
{
public:
  explicit QPLayout(int formulation_variables) :
      num_variables_{formulation_variables}
  {}
  VarBlock addVariables(int count)
  {
    const VarBlock block{num_variables_, count};
    num_variables_ += count;
    return block;
  }
  ConstraintBlock addConstraints(int count)
  {
    const ConstraintBlock block{num_constraints_, count};
    num_constraints_ += count;
    return block;
  }
  /// Register entries of P that a writer declared (it keeps them at a stable
  /// address and writes them after the builder resolved them).
  void declareP(QPEntries& entries) { P_entries_.push_back(&entries); }
  /// Register entries of A (as declareP()).
  void declareA(QPEntries& entries) { A_entries_.push_back(&entries); }
  int numVariables() const noexcept { return num_variables_; }
  int numConstraints() const noexcept { return num_constraints_; }
  const std::vector<QPEntries*>& entriesP() const noexcept
  {
    return P_entries_;
  }
  const std::vector<QPEntries*>& entriesA() const noexcept
  {
    return A_entries_;
  }

private:
  int num_variables_;
  int num_constraints_{0};
  std::vector<QPEntries*> P_entries_, A_entries_;
};

/**
 * A formulation chooses the QP variables z, with the control points c first
 * (so control point terms are the same in every formulation), and maps costs
 * and constraints on the predicted states x_k onto them. Terms may declare
 * extra variables after the formulation's own (e.g. slacks); their cost
 * entries (diagonal only) are handled here, the same for every formulation.
 *
 * Costs accumulate into P and q between begin...() and end...(). Instead of
 * clearing P or q first, begin...() marks them stale: the first write to a
 * stale part assigns, later writes add, and end...() zeroes the parts no term
 * wrote. With one cost term per part this is a plain assignment, so it costs
 * nothing over writing P and q directly.
 */
class FormulationImpl
{
public:
  /// @param qp The QP the formulation writes (owned by the QP builder).
  explicit FormulationImpl(QP& qp) : qp_{qp} {}
  virtual ~FormulationImpl() = default;
  FormulationImpl(const FormulationImpl&) = delete;
  FormulationImpl& operator=(const FormulationImpl&) = delete;

  /// Number of the formulation's own QP variables (before any extra ones).
  virtual int numVariables() const noexcept = 0;
  /// The extra variables the terms declared (after the formulation's own),
  /// and the entries of their cost (P's diagonal).
  void declareExtraVariables(const VarBlock& extra, QPLayout& layout);
  /// Declare the formulation's own constraint rows (the first rows of A) and
  /// the entries of P and A it writes by position.
  virtual ConstraintBlock declare(QPLayout& layout) = 0;
  /// Write the parts of the own rows that never change (after allocation).
  virtual void writeConstantConstraints() {}

  /// Categories that change the map from z to the states' matrix part (terms
  /// on states add them to their matrix and vector dependencies).
  virtual DataChangeSet stateMatrixDependsOn() const noexcept = 0;
  /// Categories that change the map's offset part (vector dependencies only).
  virtual DataChangeSet stateOffsetDependsOn() const noexcept = 0;

  /// The QP parts written by an update, each with the categories behind it.
  struct Update
  {
    DataChangeSet P, A, q, bounds;
  };
  /// Update the state map and the own rows for the changed categories (no x0
  /// dependence).
  virtual Update update(DataChangeSet changes, const MPCData& d) = 0;
  /// Update the parts that depend on x0 (d.x0).
  virtual void updateX0(const MPCData& d) = 0;
  /// Whether updateX0() writes bounds (those are then sent at every solve).
  virtual bool updateX0WritesBounds() const noexcept = 0;

  /// Whether the model and Q_f are zero outside the entries the formulation
  /// tracks (see TrackedEntries; for debugging, and formulations that track
  /// every entry return true).
  virtual bool withinTrackedEntries(const MPCData& /*d*/) const { return true; }

  /// Predicted states x = (x_1, ..., x_T) for the QP solution z.
  virtual void
  predictStates(const Eigen::Ref<const Eigen::VectorXd>& z,
                Eigen::Ref<Eigen::VectorXd> x_traj) const noexcept = 0;

  // ---- costs (between begin and end) ---------------------------------------
  void beginCostMatrix()
  {
    P_extra_.stale = true;
    beginOwnCostMatrix();
  }
  void endCostMatrix()
  {
    endOwnCostMatrix();
    finish(P_extra_, P_extra_entries_);
  }
  void beginCostVector()
  {
    q_extra_.stale = true;
    beginOwnCostVector();
  }
  void endCostVector()
  {
    endOwnCostVector();
    finish(q_extra_, qp_.q.segment(extra_.offset, extra_.size));
  }

  /// 1/2 v^T diag(w) v on extra variables v (a block declared by a term).
  void addVariableQuadratic(const VarBlock& block,
                            const Eigen::Ref<const Eigen::VectorXd>& w)
  {
    startPartialWrite(P_extra_, P_extra_entries_);
    P_extra_entries_.add(w, block.offset - extra_.offset);
  }
  /// g^T v on extra variables v.
  void addVariableLinear(const VarBlock& block,
                         const Eigen::Ref<const Eigen::VectorXd>& g)
  {
    startPartialWrite(q_extra_, qp_.q.segment(extra_.offset, extra_.size));
    qp_.q.segment(block.offset, block.size) += g;
  }

  /// Matrix part of 1/2 sum_k (x_k - r_k)^T Q_k (x_k - r_k), Q diagonal and
  /// stacked over the horizon. Q is zero before entry `first` (a hint that
  /// lets the condensed formulation skip those rows).
  virtual void
  addStateQuadraticMatrix(const Eigen::Ref<const Eigen::VectorXd>& Q,
                          Eigen::Index first = 0) = 0;
  /// Vector part of the same cost, with the stacked references r.
  virtual void
  addStateQuadraticVector(const Eigen::Ref<const Eigen::VectorXd>& Q,
                          const Eigen::Ref<const Eigen::VectorXd>& r,
                          Eigen::Index first = 0) = 0;
  /// Declare the linear state cost (once, before addStateLinear()).
  virtual void declareStateLinear() {}
  /// g^T x on the predicted states, g stacked over the horizon.
  virtual void addStateLinear(const Eigen::Ref<const Eigen::VectorXd>& g) = 0;
  /// Matrix part of 1/2 (x_T - r_T)^T Q_o (x_T - r_T) on the terminal state,
  /// Q_o symmetric with a zero diagonal (the off-diagonal part of a dense
  /// terminal weight, whose diagonal is in addStateQuadraticMatrix()).
  virtual void addTerminalStateQuadraticMatrix(
      const Eigen::Ref<const Eigen::MatrixXd>& Q_o) = 0;
  /// Vector part of the same cost, with the terminal reference r_T.
  virtual void addTerminalStateQuadraticVector(
      const Eigen::Ref<const Eigen::MatrixXd>& Q_o,
      const Eigen::Ref<const Eigen::VectorXd>& r_T) = 0;
  /// Matrix part of 1/2 (c - c_ref)^T diag(R) (c - c_ref).
  virtual void
  addControlQuadraticMatrix(const Eigen::Ref<const Eigen::VectorXd>& R) = 0;
  /// Vector part of the same cost.
  virtual void
  addControlQuadraticVector(const Eigen::Ref<const Eigen::VectorXd>& R,
                            const Eigen::Ref<const Eigen::VectorXd>& c_ref) = 0;
  /// Declare the entries (row, col) of a symmetric matrix P_c on the control
  /// points that a cost term adds with addControlMatrix(): its nonzero
  /// entries, both triangles (the term keeps the set at a stable address).
  virtual void declareControlMatrix(QPLayout& layout, QPEntries& entries) = 0;
  /// 1/2 c^T P_c c for a symmetric P_c on the control points, given by its
  /// values on the entries declared with declareControlMatrix() (zero
  /// elsewhere).
  virtual void
  addControlMatrix(QPEntries& entries,
                   const Eigen::Ref<const Eigen::VectorXd>& values) = 0;
  /// q_c^T c on the control points.
  virtual void
  addControlLinear(const Eigen::Ref<const Eigen::VectorXd>& q_c) = 0;

  /// Declare the entries of the output cost
  /// 1/2 sum_k (y_k - r_k)^T diag(W_k) (y_k - r_k), y_k = C_k x_k + D_k u_k for
  /// k = 0, ..., T-1 (x_0 is the measured state) and y_T = C_T x_T, with
  /// W_k = W for k < T and W_T = W_f, and p outputs (once). Without inputs
  /// (no `use_output_feedthrough`), D is empty and declares no entries.
  virtual void
  declareOutputCost(QPLayout& layout, int num_outputs, bool with_inputs) = 0;
  /// Matrix part of the output cost, from d.C(k), d.D(k) (none when d.Dy is
  /// empty), d.W_diag, and d.Wf_diag.
  virtual void addOutputCostMatrix(const MPCData& d) = 0;
  /// Vector part of the output cost, with the references d.y_ref and the
  /// measured state d.x0. Reads what the matrix part cached, so its
  /// categories must also be the vector part's.
  virtual void addOutputCostVector(const MPCData& d) = 0;

  // ---- constraint rows -----------------------------------------------------
  /// Declare the rows H x_k of `block` for the given steps (see
  /// StateConstraints), where H has the structure of `H`: a selection's fixed
  /// entries, or any entry of a general matrix (whose nonzero entries can
  /// change). The term keeps the result to write the rows.
  virtual StateConstraints declareStateConstraints(QPLayout& layout,
                                                   const ConstraintBlock& block,
                                                   const StateRowMap& H,
                                                   int first_step,
                                                   int num_steps) = 0;
  /// Write H x_k in the rows (H with the declared structure). Only the
  /// formulation's own entries of the rows are assigned. Another writer of the
  /// same rows (e.g. a term's entries on the control points) zeroes its own
  /// entries first, then calls this, then adds its values: the formulation's
  /// entries may overlap the term's (condensed rows are dense on the control
  /// points) and are then assigned over the zeros.
  virtual void setStateConstraintMatrix(const StateConstraints& constraints,
                                        const StateRowMap& H) = 0;
  /// Bounds lo <= H x_k <= hi (lo and hi have size H.rows()) for the rows.
  virtual void setStateBounds(const StateConstraints& constraints,
                              const StateRowMap& H,
                              const Eigen::Ref<const Eigen::VectorXd>& lo,
                              const Eigen::Ref<const Eigen::VectorXd>& hi) = 0;

protected:
  virtual void beginOwnCostMatrix() = 0;
  virtual void endOwnCostMatrix() = 0;
  virtual void beginOwnCostVector() = 0;
  virtual void endOwnCostVector() = 0;

  // A part of P or q that costs accumulate into (see the class comment)
  struct CostPart
  {
    bool stale{false};   // assign on the next write
    bool written{false}; // may hold nonzero values
  };
  // Prepare a write that covers only some entries of `part` (stored in
  // `whole`): a stale part is zeroed first, since the write must add
  template <class Whole>
  static void startPartialWrite(CostPart& part, Whole&& whole)
  {
    if (part.stale) {
      whole.setZero();
      part.stale = false;
    }
    part.written = true;
  }
  // Zero a part that no term wrote but that may hold old values
  template <class Whole> static void finish(CostPart& part, Whole&& whole)
  {
    if (part.stale && part.written) {
      whole.setZero();
      part.written = false;
    }
    part.stale = false;
  }

  QP& qp_; // owned by the QP builder

private:
  VarBlock extra_{};           // the extra variables (empty without any)
  CostPart P_extra_, q_extra_; // their cost entries (diagonal of P, and q)
  QPEntries P_extra_entries_;  // their diagonal entries of P
};

/**
 * Condensed: z = c, and the states are eliminated with the model,
 * x = S c + v (stacked over the horizon), where S depends on the model
 * matrices and v on the model, its offset, and x0.
 */
class CondensedFormulation : public FormulationImpl
{
public:
  CondensedFormulation(int state_dim,
                       const VectorParameterization& input_param,
                       QP& qp);

  int numVariables() const noexcept override { return nc_; }
  ConstraintBlock declare(QPLayout&) override { return {}; }

  DataChangeSet stateMatrixDependsOn() const noexcept override
  {
    return DataChange::Model;
  }
  DataChangeSet stateOffsetDependsOn() const noexcept override
  {
    return DataChange::Model | DataChange::ModelOffset | DataChange::X0;
  }
  Update update(DataChangeSet changes, const MPCData& d) override;
  void updateX0(const MPCData& d) override;
  bool updateX0WritesBounds() const noexcept override { return false; }
  void
  predictStates(const Eigen::Ref<const Eigen::VectorXd>& z,
                Eigen::Ref<Eigen::VectorXd> x_traj) const noexcept override;

  void addStateQuadraticMatrix(const Eigen::Ref<const Eigen::VectorXd>& Q,
                               Eigen::Index first) override;
  void addStateQuadraticVector(const Eigen::Ref<const Eigen::VectorXd>& Q,
                               const Eigen::Ref<const Eigen::VectorXd>& r,
                               Eigen::Index first) override;
  void declareStateLinear() override;
  void addStateLinear(const Eigen::Ref<const Eigen::VectorXd>& g) override;
  void addTerminalStateQuadraticMatrix(
      const Eigen::Ref<const Eigen::MatrixXd>& Q_o) override;
  void addTerminalStateQuadraticVector(
      const Eigen::Ref<const Eigen::MatrixXd>& Q_o,
      const Eigen::Ref<const Eigen::VectorXd>& r_T) override;
  void addControlQuadraticMatrix(
      const Eigen::Ref<const Eigen::VectorXd>& R) override;
  void addControlQuadraticVector(
      const Eigen::Ref<const Eigen::VectorXd>& R,
      const Eigen::Ref<const Eigen::VectorXd>& c_ref) override;
  void declareControlMatrix(QPLayout& layout, QPEntries& entries) override;
  void
  addControlMatrix(QPEntries& entries,
                   const Eigen::Ref<const Eigen::VectorXd>& values) override;
  void addControlLinear(const Eigen::Ref<const Eigen::VectorXd>& q_c) override;
  void declareOutputCost(QPLayout& layout,
                         int num_outputs,
                         bool with_inputs) override;
  void addOutputCostMatrix(const MPCData& d) override;
  void addOutputCostVector(const MPCData& d) override;

  StateConstraints declareStateConstraints(QPLayout& layout,
                                           const ConstraintBlock& block,
                                           const StateRowMap& H,
                                           int first_step,
                                           int num_steps) override;
  void setStateConstraintMatrix(const StateConstraints& constraints,
                                const StateRowMap& H) override;
  void setStateBounds(const StateConstraints& constraints,
                      const StateRowMap& H,
                      const Eigen::Ref<const Eigen::VectorXd>& lo,
                      const Eigen::Ref<const Eigen::VectorXd>& hi) override;

  const Eigen::MatrixXd& S() const noexcept { return S_; }
  const Eigen::VectorXd& v() const noexcept { return v_; }

  /// How addStateQuadraticMatrix() computes S^T diag(Q) S (see there).
  enum class StateCostProduct
  {
    Dense,    ///< one matrix product
    BandDots, ///< the upper triangle on the band, by dot products
    BandGemv, ///< the upper triangle on the band, one product per column
  };
  StateCostProduct stateCostProduct() const noexcept { return product_; }

protected:
  // the formulation's own block of P (q): all of it without extra variables
  auto ownP() { return qp_.P.topLeftCorner(nc_, nc_); }
  auto ownQ() { return qp_.q.head(nc_); }
  void beginOwnCostMatrix() override { P_.stale = true; }
  void endOwnCostMatrix() override { finish(P_, ownP()); }
  void beginOwnCostVector() override { q_.stale = true; }
  void endOwnCostVector() override { finish(q_, ownQ()); }

  void updateS(const MPCData& d); // from the model matrices
  void updateV(const MPCData& d);

  const int n_, m_, T_, nx_, nc_;
  const VectorParameterization& input_param_;
  // Number of leading columns of S that can be nonzero in each step's rows
  // (the control points after the step do not affect its state)
  const std::vector<int> band_cols_;
  Eigen::MatrixXd S_;
  Eigen::VectorXd v_;
  Eigen::MatrixXd weighted_S_;         // diag(Q) S, avoids a temp for P
  Eigen::VectorXd weighted_state_err_; // diag(Q) (v - r), avoids a temp
  // Q_o S_T (S_T: the rows of S for x_T), v_T - r_T, and Q_o (v_T - r_T), for
  // a dense terminal weight
  Eigen::MatrixXd weighted_S_T_;
  Eigen::VectorXd terminal_err_, weighted_terminal_err_;
  // The first row of S that can be nonzero in each column (the first row of
  // the first step whose state the column's control point affects)
  const std::vector<int> band_rows_;
  const StateCostProduct product_;
  // The own blocks of P and q are dense, so each is one part (the state cost
  // writes all of it, the control point cost adds to the control points)
  CostPart P_, q_;
  // a control point matrix scattered from its entries (zero elsewhere), sized
  // by declareControlMatrix()
  Eigen::MatrixXd P_c_;
  // The linear state cost S^T g (declareStateLinear()), cached with its g
  // and recomputed only when S or g changes: the condensed q is rebuilt on
  // every x0, but S^T g does not depend on x0
  Eigen::VectorXd state_linear_g_, state_linear_q_;
  bool state_linear_valid_{false};
  // The output cost, sized by declareOutputCost(): M (p (T + 1) x nc) with
  // rows y_k - (C v_k) = (C S_k + D Psi_k) c (k = 0: D Psi_0 c; k = T: no D),
  // diag(W) M, W stacked over the horizon (W_f last), and the weighted output
  // errors. M is banded like S: the leading output_cols_[k] columns of the
  // rows of y_k can be nonzero, and output_rows_[j] is the first row of M
  // that can be nonzero in column j.
  Eigen::MatrixXd M_, weighted_M_;
  Eigen::VectorXd W_bar_, output_err_;
  std::vector<int> output_cols_, output_rows_;
};

/**
 * Condensed with a model (ModelVariation::TimeVarying) or an offset
 * (TimeVaryingOffset) per step: S_k = A_k S_{k-1} + B_k W_k and
 * v_k = A_k v_{k-1} + w_k. A class of its own, so the time-invariant
 * formulation's update passes stay as they are.
 */
class TimeVaryingCondensedFormulation final : public CondensedFormulation
{
public:
  using CondensedFormulation::CondensedFormulation;
  Update update(DataChangeSet changes, const MPCData& d) override;
  void updateX0(const MPCData& d) override;

private:
  void updateSVarying(const MPCData& d);
  void updateVVarying(const MPCData& d);
};

/**
 * Sparse: z = (c, x), and the model is kept as equality rows
 * x_{k+1} = Ad x_k + Bd u_k + wd, the formulation's own rows.
 *
 * The dynamics rows declare the tracked entries of Ad and Bd (TrackedEntries)
 * at every step: full blocks, or only the listed entries.
 */
class SparseFormulation : public FormulationImpl
{
public:
  SparseFormulation(int state_dim,
                    const VectorParameterization& input_param,
                    const TrackedEntries& tracked_entries,
                    QP& qp);

  int numVariables() const noexcept override { return nc_ + nx_; }
  ConstraintBlock declare(QPLayout& layout) override;
  void writeConstantConstraints() override;

  DataChangeSet stateMatrixDependsOn() const noexcept override { return {}; }
  DataChangeSet stateOffsetDependsOn() const noexcept override { return {}; }
  Update update(DataChangeSet changes, const MPCData& d) override;
  void updateX0(const MPCData& d) override;
  bool updateX0WritesBounds() const noexcept override { return true; }
  void
  predictStates(const Eigen::Ref<const Eigen::VectorXd>& z,
                Eigen::Ref<Eigen::VectorXd> x_traj) const noexcept override;
  bool withinTrackedEntries(const MPCData& d) const override;

  void addStateQuadraticMatrix(const Eigen::Ref<const Eigen::VectorXd>& Q,
                               Eigen::Index first) override;
  void addStateQuadraticVector(const Eigen::Ref<const Eigen::VectorXd>& Q,
                               const Eigen::Ref<const Eigen::VectorXd>& r,
                               Eigen::Index first) override;
  void addStateLinear(const Eigen::Ref<const Eigen::VectorXd>& g) override;
  void addTerminalStateQuadraticMatrix(
      const Eigen::Ref<const Eigen::MatrixXd>& Q_o) override;
  void addTerminalStateQuadraticVector(
      const Eigen::Ref<const Eigen::MatrixXd>& Q_o,
      const Eigen::Ref<const Eigen::VectorXd>& r_T) override;
  void addControlQuadraticMatrix(
      const Eigen::Ref<const Eigen::VectorXd>& R) override;
  void addControlQuadraticVector(
      const Eigen::Ref<const Eigen::VectorXd>& R,
      const Eigen::Ref<const Eigen::VectorXd>& c_ref) override;
  void declareControlMatrix(QPLayout& layout, QPEntries& entries) override;
  void
  addControlMatrix(QPEntries& entries,
                   const Eigen::Ref<const Eigen::VectorXd>& values) override;
  void addControlLinear(const Eigen::Ref<const Eigen::VectorXd>& q_c) override;
  void declareOutputCost(QPLayout& layout,
                         int num_outputs,
                         bool with_inputs) override;
  void addOutputCostMatrix(const MPCData& d) override;
  void addOutputCostVector(const MPCData& d) override;

  StateConstraints declareStateConstraints(QPLayout& layout,
                                           const ConstraintBlock& block,
                                           const StateRowMap& H,
                                           int first_step,
                                           int num_steps) override;
  void setStateConstraintMatrix(const StateConstraints& constraints,
                                const StateRowMap& H) override;
  void setStateBounds(const StateConstraints& constraints,
                      const StateRowMap& H,
                      const Eigen::Ref<const Eigen::VectorXd>& lo,
                      const Eigen::Ref<const Eigen::VectorXd>& hi) override;

protected:
  void beginOwnCostMatrix() override
  {
    P_ctrl_.stale = P_state_.stale = P_terminal_.stale = P_cross_.stale = true;
  }
  // Prepare a write into the state block of P, whose entries are the diagonal
  // and the output cost's blocks: a stale block zeroes the sets other than
  // `own` (assigned by the caller) first
  void startStateBlockWrite(const QPEntries& own);
  void endOwnCostMatrix() override;
  void beginOwnCostVector() override { q_ctrl_.stale = q_state_.stale = true; }
  // The entries of C^T W C, D^T W C, and D^T W D that can be nonzero for any
  // W: (i, j) when some output has both column i and column j of the tracked
  // entries of C (or D) (declareOutputCost())
  using Mask = Eigen::Matrix<bool, Eigen::Dynamic, Eigen::Dynamic>;
  Mask xx_mask_, ux_mask_, uu_mask_;
  void endOwnCostVector() override;
  // Add the part above the diagonal of G (n x n) to the terminal state block
  // of P (the terminal state and output costs)
  void addTerminalUpper(const Eigen::Ref<const Eigen::MatrixXd>& G);
  // dynamics blocks of A (Bd times the basis weights, and Ad)
  void setDynamicsMatrixBlocks(const MPCData& d);
  // Declare a rows x cols block at (row, col): every entry, or only the
  // entries listed in `listed` (column-major indices into the block)
  static void declareModelBlock(QPEntries& entries,
                                int row,
                                int col,
                                int rows,
                                int cols,
                                const std::vector<Eigen::Index>* listed);
  // dynamics-row bounds -wd for steps k >= 1 (k = 0 also depends on x0)
  void setDynamicsOffsetBounds(const MPCData& d);

  const int n_, m_, T_, nx_, nc_; // the states start at column nc_
  const VectorParameterization& input_param_;
  // The entries of the control point block of P: its diagonal (the control
  // point cost) and the control matrices the cost terms declared (owned by the
  // terms). Entries can be in several sets.
  struct ControlEntries
  {
    QPEntries diagonal;
    std::vector<QPEntries*> matrices;
    void setZero()
    {
      diagonal.setZero();
      for (QPEntries* entries : matrices)
        entries->setZero();
    }
  };

  // The cost parts are the control point block of P (its declared entries),
  // the state block of P (its diagonal, and the output cost's blocks), the
  // terminal state block of P above the diagonal (a dense terminal weight),
  // the output cost's control point and state block, and the two blocks of q.
  CostPart P_ctrl_, P_state_, P_terminal_, P_cross_, q_ctrl_, q_state_;
  ControlEntries P_ctrl_entries_;
  QPEntries P_state_entries_; // the state block of P's diagonal
  // The output cost (declareOutputCost()): the upper triangle of each x_k
  // block (k = 1, ..., T-1) and the diagonal of the x_T block (the terminal
  // output, whose entries above the diagonal are P_terminal_entries_), the
  // control point and x_k blocks of the inputs
  // of step k, and the control point block (both triangles, each pair once),
  // on the masks of the tracked entries of C and D (the same at every step).
  // Its values: C_k^T diag(W) C_k, D_k^T diag(W) C_k, D_k^T diag(W) D_k (once
  // when every step shares C and D), the control point matrix scattered
  // densely, and q's control point part.
  QPEntries P_output_state_, P_output_cross_, P_output_ctrl_;
  Eigen::MatrixXd WC_, WD_, G_xx_, G_ux_, G_uu_, P_output_c_;
  Eigen::VectorXd P_output_ctrl_values_, output_q_c_, output_r_weighted_;
  // the terminal state block of P above the diagonal, column by column,
  // declared only when it can be nonzero at initialization (see
  // TrackedEntries::trackTerminalFor())
  QPEntries P_terminal_entries_;
  // The dynamics rows: Bd times the basis weights (an n x m block per step and
  // band entry), Ad on x_k (n x n per step k >= 1), and -x_{k+1}
  QPEntries Bd_entries_, Ad_entries_, minus_I_entries_;
  // the tracked entries of Ad and Bd (full blocks, or the listed entries)
  const TrackedEntries tracked_entries_;
  // the entries of the state rows (one set per declareStateConstraints())
  std::vector<std::unique_ptr<QPEntries>> state_constraint_entries_;
};

/**
 * Sparse with a model (ModelVariation::TimeVarying) or an offset
 * (TimeVaryingOffset) per step: the dynamics rows of step k hold A_k, B_k,
 * and w_k, with the same tracked entries at every step. A class of its own,
 * so the time-invariant formulation's update passes stay as they are.
 */
class TimeVaryingSparseFormulation final : public SparseFormulation
{
public:
  using SparseFormulation::SparseFormulation;
  Update update(DataChangeSet changes, const MPCData& d) override;
  void updateX0(const MPCData& d) override;
  bool withinTrackedEntries(const MPCData& d) const override;

private:
  void setVaryingDynamicsMatrixBlocks(const MPCData& d);
  void setVaryingDynamicsOffsetBounds(const MPCData& d);
};

} // namespace affine_mpc::detail

#endif // AFFINE_MPC_FORMULATION_HPP
