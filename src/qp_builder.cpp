#include "qp_builder.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include "affine_mpc/options.hpp"
#include "affine_mpc/parameterization.hpp"
#include "formulation.hpp"
#include "qp_terms.hpp"

using namespace Eigen;

namespace affine_mpc::detail {

namespace {

// A time-varying model or offset has formulations of their own, so the
// time-invariant ones keep their update passes free of per-step lookups
std::unique_ptr<FormulationImpl>
makeFormulation(const Formulation kind,
                const int state_dim,
                const VectorParameterization& input_param,
                const TrackedEntries& tracked_entries,
                const ModelVariation model,
                QP& qp)
{
  const bool varying{model != ModelVariation::TimeInvariant};
  if (kind == Formulation::Sparse) {
    if (varying)
      return std::make_unique<TimeVaryingSparseFormulation>(
          state_dim, input_param, tracked_entries, qp);
    return std::make_unique<SparseFormulation>(state_dim, input_param,
                                               tracked_entries, qp);
  }
  if (varying)
    return std::make_unique<TimeVaryingCondensedFormulation>(state_dim,
                                                             input_param, qp);
  return std::make_unique<CondensedFormulation>(state_dim, input_param, qp);
}

// Allocate M (rows x cols, CSC) with the declared entries as its pattern,
// each entry once and with zero values. With `upper`, M is the upper triangle
// of a symmetric matrix: entries below the diagonal are left out and the whole
// diagonal is stored (OSQP keeps it in any case).
void allocatePattern(QP::SparseMatrix& M,
                     const Index rows,
                     const Index cols,
                     const std::vector<QPEntries*>& sets,
                     const bool upper)
{
  // the entries as col * rows + row, sorted in CSC order
  std::size_t count{upper ? static_cast<std::size_t>(cols) : 0};
  for (const QPEntries* entries : sets)
    count += static_cast<std::size_t>(entries->size());
  std::vector<Index> keys;
  keys.reserve(count);
  if (upper)
    for (Index j{0}; j < cols; ++j)
      keys.push_back(j * rows + j);
  for (const QPEntries* entries : sets)
    for (Index i{0}; i < entries->size(); ++i)
      if (!upper || entries->row(i) <= entries->col(i))
        keys.push_back(entries->col(i) * rows + entries->row(i));
  std::sort(keys.begin(), keys.end());
  keys.erase(std::unique(keys.begin(), keys.end()), keys.end());

  M.resize(rows, cols);
  M.resizeNonZeros(static_cast<Index>(keys.size()));
  auto* outer{M.outerIndexPtr()};
  auto* inner{M.innerIndexPtr()};
  std::fill(outer, outer + cols + 1, 0);
  for (std::size_t k{0}; k < keys.size(); ++k) {
    ++outer[keys[k] / rows + 1];
    inner[k] = static_cast<detail::QPIndex>(keys[k] % rows);
  }
  for (Index j{0}; j < cols; ++j)
    outer[j + 1] += outer[j];
  M.coeffs().setZero();
}

} // namespace

template <class Term, class... Args>
const Term& QPBuilder::add(QPLayout& layout, Args&&... args)
{
  auto term{std::make_unique<Term>(std::forward<Args>(args)...)};
  term->declare(layout, *formulation_);
  const Term& ref{*term};
  terms_.push_back(std::move(term));
  return ref;
}

QPBuilder::QPBuilder(const Formulation kind,
                     const int state_dim,
                     const VectorParameterization& input_param,
                     const Options& opts,
                     const TrackedEntries& tracked_entries) :
    formulation_{makeFormulation(
        kind, state_dim, input_param, tracked_entries, opts.model, qp_)}
{
  // The options select the terms; each term's rows follow the previous ones
  QPLayout layout{formulation_->numVariables()};
  constraint_blocks_.dynamics = formulation_->declare(layout);
  add<StateTrackingCost>(layout, state_dim,
                         input_param.parameterization().horizon_steps,
                         tracksStates(opts.state_output_cost));
  // before ControlPointTrackingCost, so the sparse formulation assigns its
  // control point block once instead of zeroing it first for
  // ControlPointTrackingCost's diagonal
  if (opts.input_rate_cost != InputRateCostMode::Off)
    add<InputRateCost>(layout, input_param, opts.input_rate_cost);
  if (opts.input_cost == InputCostMode::ControlPoints)
    add<ControlPointTrackingCost>(layout, input_param);
  else if (opts.input_cost == InputCostMode::Trajectory)
    add<InputTrajectoryTrackingCost>(layout, input_param);
  if (tracksOutputs(opts.state_output_cost))
    add<OutputCost>(layout, opts.num_outputs, opts.use_output_feedthrough);
  if (opts.use_linear_cost)
    add<LinearCost>(layout, state_dim, input_param);
  constraint_blocks_.input_bounds =
      add<InputBounds>(layout, input_param, opts.input_bounds,
                       opts.min_refined_intervals)
          .constraints();
  if (opts.slew_initial_input)
    constraint_blocks_.initial_slew =
        add<InitialSlew>(layout, input_param).constraints();
  if (opts.slew_bounds != SlewBoundMode::Off)
    constraint_blocks_.slew_bounds =
        add<SlewBounds>(layout, input_param, opts.slew_bounds).constraints();
  if (opts.state_bounds != StateBoundMode::Off) {
    const StateBounds& bounds{
        add<StateBounds>(layout, boundedStates(opts, state_dim), state_dim,
                         input_param.parameterization().horizon_steps,
                         opts.state_bounds == StateBoundMode::Soft)};
    constraint_blocks_.state_bounds = bounds.constraints();
    slack_blocks_.state_bounds = bounds.slack();
    if (opts.state_bounds == StateBoundMode::Soft)
      add<SlackPenalty>(layout, bounds.slack(), &MPCData::x_soft_l1,
                        &MPCData::x_soft_l2);
  }
  const int T{input_param.parameterization().horizon_steps};
  if (const int p{opts.num_general_constraints_hard}; p > 0)
    constraint_blocks_.general_constraints =
        add<GeneralConstraints>(layout, input_param, &MPCData::general_hard, p,
                                state_dim, false)
            .constraints();
  if (const int p{opts.num_general_constraints_soft}; p > 0) {
    const GeneralConstraints& soft{add<GeneralConstraints>(
        layout, input_param, &MPCData::general_soft, p, state_dim, true)};
    constraint_blocks_.soft_general_constraints = soft.constraints();
    slack_blocks_.general_constraints = soft.slack();
    add<SlackPenalty>(layout, soft.slack(), &MPCData::h_soft_l1,
                      &MPCData::h_soft_l2);
  }
  if (const int p{opts.num_terminal_constraints_hard}; p > 0)
    constraint_blocks_.terminal_constraints =
        add<TerminalConstraints>(layout, &MPCData::terminal_hard, p, state_dim,
                                 T, false)
            .constraints();
  if (const int p{opts.num_terminal_constraints_soft}; p > 0) {
    const TerminalConstraints& soft{add<TerminalConstraints>(
        layout, &MPCData::terminal_soft, p, state_dim, T, true)};
    constraint_blocks_.soft_terminal_constraints = soft.constraints();
    slack_blocks_.terminal_constraints = soft.slack();
    add<SlackPenalty>(layout, soft.slack(), &MPCData::hf_soft_l1,
                      &MPCData::hf_soft_l2);
  }
  num_constraints_ = layout.numConstraints();
  num_variables_ = layout.numVariables();
  // variables the terms declared (after the formulation's own)
  const int own_variables{formulation_->numVariables()};
  formulation_->declareExtraVariables(
      {own_variables, num_variables_ - own_variables}, layout);
  declared_P_ = layout.entriesP();
  declared_A_ = layout.entriesA();

  // Allocate the QP in the formulation's storage; the declared entries'
  // places depend on it and on the final sizes
  qp_.q.setZero(num_variables_);
  qp_.l.setZero(num_constraints_);
  qp_.u.setZero(num_constraints_);
  if (kind == Formulation::Sparse) {
    // CSC with the declared entries as the pattern (every write is to a
    // declared entry)
    qp_.storage = QPStorage::Sparse;
    allocatePattern(qp_.P_csc, num_variables_, num_variables_, declared_P_,
                    true);
    allocatePattern(qp_.A_csc, num_constraints_, num_variables_, declared_A_,
                    false);
    for (QPEntries* entries : declared_P_)
      entries->resolve(qp_.P_csc, true);
    for (QPEntries* entries : declared_A_)
      entries->resolve(qp_.A_csc, false);
  } else {
    // dense: the condensed formulation also writes the matrices directly
    qp_.storage = QPStorage::Dense;
    qp_.P.setZero(num_variables_, num_variables_);
    qp_.A.setZero(num_constraints_, num_variables_);
    for (QPEntries* entries : declared_P_)
      entries->resolve(qp_.P);
    for (QPEntries* entries : declared_A_)
      entries->resolve(qp_.A);
  }

  // Sort the term parts by when they are updated
  bounds_x0_ = formulation_->updateX0WritesBounds();
  for (const auto& term : terms_) {
    const DataChangeSet matrix_deps{term->matrixDependsOn(*formulation_)};
    const DataChangeSet vector_deps{term->vectorDependsOn(*formulation_)};
    if (term->isCost()) {
      cost_terms_.push_back(term.get());
      cost_matrix_deps_ |= matrix_deps;
      cost_vector_deps_ |= vector_deps;
      continue;
    }
    if (matrix_deps.empty())
      constant_constraint_matrices_.push_back(term.get());
    else
      constraint_matrices_.push_back({term.get(), matrix_deps});
    if (vector_deps.has(DataChange::X0)) {
      constraint_bounds_x0_.push_back(term.get());
      bounds_x0_ = true;
    } else {
      constraint_bounds_.push_back({term.get(), vector_deps});
    }
  }
  cost_vector_x0_ = cost_vector_deps_.has(DataChange::X0);
}

const MatrixXd& QPBuilder::denseCostMatrix() const
{
  if (qp_.storage == QPStorage::Dense)
    return qp_.P;
  // allocates on the first call only (same size afterwards)
  detail::denseCostMatrix(qp_, dense_P_);
  return dense_P_;
}

void QPBuilder::writeConstantParts(const MPCData& d)
{
  formulation_->writeConstantConstraints();
  for (QPTerm* term : constant_constraint_matrices_)
    term->updateMatrix(d, *formulation_, qp_);
}

FormulationImpl::Update QPBuilder::apply(const DataChangeSet changes,
                                         const MPCData& d)
{
  FormulationImpl& f{*formulation_};
  // first the formulation (the terms read its state map), then every matrix
  // part before any vector part (a vector part may read what its matrix part
  // cached, see QPTerm::vectorDependsOn())
  FormulationImpl::Update written{f.update(changes, d)};

  if (changes.has(DataChange::Weights))
    for (QPTerm* term : cost_terms_)
      term->cacheWeights(d);
  if (changes.has(cost_matrix_deps_)) {
    f.beginCostMatrix();
    for (QPTerm* term : cost_terms_)
      term->updateMatrix(d, f, qp_);
    f.endCostMatrix();
    written.P |= changes & cost_matrix_deps_;
  }
  for (const Entry& e : constraint_matrices_) {
    if (changes.has(e.deps)) {
      e.term->updateMatrix(d, f, qp_);
      written.A |= changes & e.deps;
    }
  }

  if (!cost_vector_x0_ && changes.has(cost_vector_deps_)) {
    f.beginCostVector();
    for (QPTerm* term : cost_terms_)
      term->updateVector(d, f, qp_);
    f.endCostVector();
    written.q |= changes & cost_vector_deps_;
  }
  for (const Entry& e : constraint_bounds_) {
    if (changes.has(e.deps)) {
      e.term->updateVector(d, f, qp_);
      written.bounds |= changes & e.deps;
    }
  }
  return written;
}

void QPBuilder::applyX0(const MPCData& d)
{
  FormulationImpl& f{*formulation_};
  f.updateX0(d);
  if (cost_vector_x0_) {
    f.beginCostVector();
    for (QPTerm* term : cost_terms_)
      term->updateVector(d, f, qp_);
    f.endCostVector();
  }
  for (QPTerm* term : constraint_bounds_x0_)
    term->updateVector(d, f, qp_);
}

} // namespace affine_mpc::detail
