#include "formulation.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cstddef>
#include <vector>

#include "affine_mpc/parameterization.hpp"

using namespace Eigen;

namespace affine_mpc::detail {

namespace {

// Assign or add `value` to a part written whole, then mark it written. Only
// for coefficient-wise values: a matrix product would be evaluated into a
// temporary (a heap allocation) without noalias().
template <class Part, class Dst, class Src>
void assignOrAdd(Part& part, Dst&& dst, const Src& value)
{
  if (part.stale)
    dst = value;
  else
    dst += value;
  part.stale = false;
  part.written = true;
}

// assignOrAdd() for a part written through its declared entries
template <class Part>
void assignOrAddEntries(Part& part,
                        QPEntries& entries,
                        const Ref<const VectorXd>& value)
{
  if (part.stale)
    entries.assign(value);
  else
    entries.add(value);
  part.stale = false;
  part.written = true;
}

// For each step, the number of leading control point columns that can affect
// the state after it (the columns of every control point up to the last one
// in the band of this or an earlier step)
std::vector<int> bandColumns(const VectorParameterization& input_param)
{
  const Parameterization& param{input_param.parameterization()};
  std::vector<int> cols(static_cast<std::size_t>(param.horizon_steps));
  int last{0};
  for (int k{0}; k < param.horizon_steps; ++k) {
    last = std::max(last, param.band_start(k) + param.band_width - 1);
    int c{0};
    for (int ch{0}; ch < input_param.inputDim(); ++ch)
      c = std::max(c, input_param.coefficientIndex(ch, last) + 1);
    cols[static_cast<std::size_t>(k)] = c;
  }
  return cols;
}

// For each column of S, its first row that can be nonzero: the first row of
// the first step whose band columns include it
std::vector<int> bandRows(const std::vector<int>& band_cols,
                          const int state_dim,
                          const int num_cols)
{
  std::vector<int> rows(static_cast<std::size_t>(num_cols), 0);
  int col{0};
  for (std::size_t k{0}; k < band_cols.size(); ++k)
    for (; col < band_cols[k]; ++col)
      rows[static_cast<std::size_t>(col)] = static_cast<int>(k) * state_dim;
  return rows;
}

// How to compute the state cost S^T diag(Q) S (see
// CondensedFormulation::addStateQuadraticMatrix()). Measured with the
// library's default flags (x86-64 without -march, Eigen 5, GCC 16 and
// Clang 23) on every banded basis tried, from n = 1, T = 5 to n = 16, T = 100
// with up to 400 control point coefficients: the dot products take 0.3-0.9x
// the dense product's time (about equal at worst, for n = 1 and T < 10), so no
// size threshold is needed against the dense product; one matrix-vector product
// per column is faster than the dot products once the dense product has about
// 64k multiply-adds (10-25% on the largest problems) but up to 2.7x slower on
// small ones. The dense product of column chunks on the band was not used:
// chunk shapes that fit Eigen's matrix product kernels badly made it up to 2x
// slower than the dense product on small and medium problems.
CondensedFormulation::StateCostProduct chooseStateCostProduct(
    const std::vector<int>& band_rows, const int nx, const int nc)
{
  using Product = CondensedFormulation::StateCostProduct;
  if (band_rows.empty() || band_rows.back() == 0)
    return Product::Dense; // no band: every column can be nonzero in every row
  constexpr double gemv_min_madds{64e3};
  return static_cast<double>(nx) * nc * nc < gemv_min_madds ? Product::BandDots
                                                            : Product::BandGemv;
}

// v = [Ad x0 + wd; Ad v_0 + wd; ...; Ad v_(T-2) + wd], the free response.
// Adding wd separately avoids a temporary for the product inside a sum. With
// Inline, the T products of Ad (n x n) and an n-vector use lazyProduct(),
// which is inlined; otherwise operator* calls Eigen's general matrix-vector
// kernel for each of them.
template <bool Inline>
void freeResponse(const MatrixXd& Ad,
                  const VectorXd& x0,
                  const VectorXd& wd,
                  const int T,
                  VectorXd& v)
{
  const int n{static_cast<int>(x0.size())};
  if constexpr (Inline)
    v.head(n).noalias() = Ad.lazyProduct(x0);
  else
    v.head(n).noalias() = Ad * x0;
  v.head(n) += wd;

  for (int k{1}, row{n}; k < T; ++k, row += n) {
    if constexpr (Inline)
      v.segment(row, n).noalias() = Ad.lazyProduct(v.segment(row - n, n));
    else
      v.segment(row, n).noalias() = Ad * v.segment(row - n, n);
    v.segment(row, n) += wd;
  }
}

} // namespace

// ---- StateRowMap ------------------------------------------------------------

StateRowMap StateRowMap::selection(const std::vector<int>& states,
                                   const int state_dim)
{
  const int num_selected{static_cast<int>(states.size())};
  StateRowMap map{num_selected, num_selected == state_dim, false};
  map.entries_.reserve(states.size());
  for (int j{0}; j < num_selected; ++j)
    map.entries_.push_back({j, states[static_cast<std::size_t>(j)], 1.0});
  return map;
}

StateRowMap StateRowMap::general(const int rows, const int state_dim)
{
  StateRowMap map{rows, false, true};
  map.entries_.reserve(static_cast<std::size_t>(rows)
                       * static_cast<std::size_t>(state_dim));
  return map;
}

void StateRowMap::assign(const Ref<const MatrixXd>& H)
{
  assert(H.rows() == rows_);
  assert(static_cast<Index>(entries_.capacity()) >= H.size());
  entries_.clear();
  for (int i{0}; i < rows_; ++i)
    for (int j{0}; j < H.cols(); ++j)
      if (H(i, j) != 0.0)
        entries_.push_back({i, j, H(i, j)});
}

bool StateRowMap::matches(const Ref<const MatrixXd>& H) const
{
  if (H.rows() != rows_)
    return false;
  std::size_t next{0};
  for (int i{0}; i < rows_; ++i)
    for (int j{0}; j < H.cols(); ++j) {
      if (H(i, j) == 0.0)
        continue;
      if (next == entries_.size())
        return false;
      const Entry& e{entries_[next++]};
      if (e.row != i || e.state != j || e.value != H(i, j))
        return false;
    }
  return next == entries_.size();
}

// ---- FormulationImpl -------------------------------------------------------

void FormulationImpl::declareExtraVariables(const VarBlock& extra,
                                            QPLayout& layout)
{
  extra_ = extra;
  P_extra_entries_.reserve(static_cast<std::size_t>(extra.size));
  for (int i{extra.offset}; i < extra.offset + extra.size; ++i)
    P_extra_entries_.declare(i, i);
  layout.declareP(P_extra_entries_);
}

// ---- CondensedFormulation ---------------------------------------------------

CondensedFormulation::CondensedFormulation(
    const int state_dim, const VectorParameterization& input_param, QP& qp) :
    FormulationImpl{qp},
    n_{state_dim},
    m_{input_param.inputDim()},
    T_{input_param.parameterization().horizon_steps},
    nx_{state_dim * T_},
    nc_{input_param.numCoefficients()},
    input_param_{input_param},
    band_cols_{bandColumns(input_param)},
    // the first row block of S is only written in the band columns, so the
    // rest of it must stay zero
    S_{MatrixXd::Zero(nx_, nc_)},
    v_{VectorXd::Zero(nx_)},
    weighted_S_{nx_, nc_},
    weighted_state_err_{nx_},
    weighted_S_T_{n_, nc_},
    terminal_err_{n_},
    weighted_terminal_err_{n_},
    band_rows_{bandRows(band_cols_, n_, nc_)},
    product_{chooseStateCostProduct(band_rows_, nx_, nc_)}
{}

FormulationImpl::Update
CondensedFormulation::update(const DataChangeSet changes, const MPCData& d)
{
  // S only feeds the terms, which write the QP
  if (changes.has(DataChange::Model))
    updateS(d);
  return {};
}

void CondensedFormulation::updateX0(const MPCData& d) { updateV(d); }

void CondensedFormulation::predictStates(const Ref<const VectorXd>& z,
                                         Ref<VectorXd> x_traj) const noexcept
{
  x_traj.noalias() = S_ * z.head(nc_);
  x_traj += v_;
}

void CondensedFormulation::addStateQuadraticMatrix(const Ref<const VectorXd>& Q,
                                                   const Index first)
{
  auto P{ownP()};
  if (product_ == StateCostProduct::Dense) {
    // P = S^T diag(Q) S as one product over the rows from `first` (Q is zero
    // before). Eigen's matrix product still heap-allocates its blocking
    // buffers when they exceed EIGEN_STACK_ALLOCATION_LIMIT (128 KB), i.e. for
    // large problems. Products with a DiagonalMatrix copy it (a heap
    // allocation) in Eigen 3.4, so the weights are applied through
    // asDiagonal() of a vector.
    const Index rows{nx_ - first};
    const auto S_rows{S_.bottomRows(rows)};
    auto weighted{weighted_S_.bottomRows(rows)};
    weighted.noalias() = Q.tail(rows).asDiagonal() * S_rows;
    if (P_.stale)
      P.noalias() = S_rows.transpose() * weighted;
    else
      P.noalias() += S_rows.transpose() * weighted;
  } else {
    // The upper triangle on the band: entry (i, j), i <= j, sums over the
    // rows from column j's first nonzero row (S is zero above it in column j)
    // or `first`, so only that part of column j of diag(Q) S is needed. The
    // lower triangle is mirrored from the upper one.
    for (Index j{0}; j < nc_; ++j) {
      const Index row{
          std::max<Index>(band_rows_[static_cast<std::size_t>(j)], first)};
      const Index rows{nx_ - row};
      auto weighted{weighted_S_.col(j).tail(rows)};
      weighted = Q.tail(rows).cwiseProduct(S_.col(j).tail(rows));
      if (product_ == StateCostProduct::BandGemv) {
        auto dst{P.col(j).head(j + 1)};
        const auto S_rows{S_.block(row, 0, rows, j + 1)};
        if (P_.stale)
          dst.noalias() = S_rows.transpose() * weighted;
        else
          dst.noalias() += S_rows.transpose() * weighted;
      } else if (P_.stale) {
        for (Index i{0}; i <= j; ++i)
          P(i, j) = S_.col(i).tail(rows).dot(weighted);
      } else {
        for (Index i{0}; i <= j; ++i)
          P(i, j) += S_.col(i).tail(rows).dot(weighted);
      }
    }
    for (Index j{0}; j < nc_; ++j)
      for (Index i{j + 1}; i < nc_; ++i)
        P(i, j) = P(j, i);
  }
  P_.stale = false;
  P_.written = true;
}

void CondensedFormulation::addStateQuadraticVector(const Ref<const VectorXd>& Q,
                                                   const Ref<const VectorXd>& r,
                                                   const Index first)
{
  // q = S^T diag(Q) (v - r) over the rows from `first`
  const Index rows{nx_ - first};
  auto weighted{weighted_state_err_.tail(rows)};
  weighted.noalias() = Q.tail(rows).cwiseProduct(v_.tail(rows) - r.tail(rows));
  if (q_.stale)
    ownQ().noalias() = S_.bottomRows(rows).transpose() * weighted;
  else
    ownQ().noalias() += S_.bottomRows(rows).transpose() * weighted;
  q_.stale = false;
  q_.written = true;
}

void CondensedFormulation::declareStateLinear()
{
  state_linear_g_.resize(nx_);
  state_linear_q_.resize(nc_);
}

void CondensedFormulation::addStateLinear(const Ref<const VectorXd>& g)
{
  // g^T (S c + v): v does not depend on c. Comparing g costs nx operations,
  // S^T g nx nc.
  if (!state_linear_valid_ || state_linear_g_ != g) {
    state_linear_g_ = g;
    state_linear_q_.noalias() = S_.transpose() * g;
    state_linear_valid_ = true;
  }
  startPartialWrite(q_, ownQ());
  ownQ() += state_linear_q_;
}

void CondensedFormulation::addTerminalStateQuadraticMatrix(
    const Ref<const MatrixXd>& Q_o)
{
  // P += S_T^T Q_o S_T. The last step's state depends on every control point,
  // so S_T is dense.
  const auto S_T{S_.bottomRows(n_)};
  weighted_S_T_.noalias() = Q_o * S_T;
  startPartialWrite(P_, ownP());
  ownP().noalias() += S_T.transpose() * weighted_S_T_;
}

void CondensedFormulation::addTerminalStateQuadraticVector(
    const Ref<const MatrixXd>& Q_o, const Ref<const VectorXd>& r_T)
{
  // q += S_T^T Q_o (v_T - r_T)
  terminal_err_ = v_.tail(n_) - r_T;
  weighted_terminal_err_.noalias() = Q_o * terminal_err_;
  startPartialWrite(q_, ownQ());
  ownQ().noalias() += S_.bottomRows(n_).transpose() * weighted_terminal_err_;
}

void CondensedFormulation::addControlQuadraticMatrix(
    const Ref<const VectorXd>& R)
{
  startPartialWrite(P_, ownP());
  ownP().diagonal() += R;
}

void CondensedFormulation::addControlQuadraticVector(
    const Ref<const VectorXd>& R, const Ref<const VectorXd>& c_ref)
{
  startPartialWrite(q_, ownQ());
  ownQ().noalias() -= R.cwiseProduct(c_ref);
}

void CondensedFormulation::declareControlMatrix(QPLayout& /*layout*/,
                                                QPEntries& /*entries*/)
{
  // written densely (not by position), through P_c_
  if (P_c_.size() == 0)
    P_c_.setZero(nc_, nc_);
}

void CondensedFormulation::addControlMatrix(QPEntries& entries,
                                            const Ref<const VectorXd>& values)
{
  // The dense block is added whole, as a dense P_c would be, then P_c_ is
  // cleared again for the next matrix
  for (Index i{0}; i < entries.size(); ++i)
    P_c_(entries.row(i), entries.col(i)) = values(i);
  startPartialWrite(P_, ownP());
  ownP() += P_c_;
  for (Index i{0}; i < entries.size(); ++i)
    P_c_(entries.row(i), entries.col(i)) = 0.0;
}

void CondensedFormulation::addControlLinear(const Ref<const VectorXd>& q_c)
{
  startPartialWrite(q_, ownQ());
  ownQ() += q_c;
}

void CondensedFormulation::declareOutputCost(QPLayout& /*layout*/,
                                             const int num_outputs,
                                             const bool with_inputs)
{
  // written densely (not by position), with the terminal output y_T last
  const Index rows{static_cast<Index>(num_outputs) * (T_ + 1)};
  M_.setZero(rows, nc_);
  weighted_M_.resize(rows, nc_);
  W_bar_.resize(rows);
  output_err_.resize(rows);
  // y_k depends on the control points of x_k (the band of step k - 1), and
  // with a feedthrough also on those of u_k (the band of step k, k < T). A
  // column first in the band of step s (the rows of x_{s+1} in S) first
  // appears in y_{s+1}, or in y_s with a feedthrough.
  const auto T{static_cast<std::size_t>(T_)};
  output_cols_.assign(T + 1, 0);
  for (std::size_t k{1}; k <= T; ++k)
    output_cols_[k] = band_cols_[k - 1];
  if (with_inputs)
    for (std::size_t k{0}; k < T; ++k)
      output_cols_[k] = band_cols_[k];
  output_rows_.resize(static_cast<std::size_t>(nc_));
  for (std::size_t j{0}; j < output_rows_.size(); ++j)
    output_rows_[j] =
        (band_rows_[j] / n_ + (with_inputs ? 0 : 1)) * num_outputs;
}

void CondensedFormulation::addOutputCostMatrix(const MPCData& d)
{
  // y_k = M_k c + C_k v_k, M_k = C_k S_k + D_k Psi_k (M_0 = D_0 Psi_0, x_0
  // known; M_T = C_T S_T, no input at T), so P += M^T diag(W) M with W_f at T
  const Index p{d.Cy.rows()};
  const Parameterization& param{input_param_.parameterization()};
  // only the band of M is written; it stays zero outside it
  for (int k{0}; k <= T_; ++k) {
    const auto C{d.C(k)};
    W_bar_.segment(k * p, p) = k < T_ ? d.W_diag : d.Wf_diag;
    auto M_k{M_.middleRows(k * p, p)};
    const int cols{output_cols_[static_cast<std::size_t>(k)]};
    const int state_cols{k >= 1 ? band_cols_[static_cast<std::size_t>(k - 1)]
                                : 0};
    if (k >= 1)
      M_k.leftCols(state_cols).noalias() =
          C * S_.block((k - 1) * n_, 0, n_, state_cols);
    M_k.middleCols(state_cols, cols - state_cols).setZero();
    if (d.Dy.size() == 0 || k == T_)
      continue; // no feedthrough, or the terminal output
    const auto D{d.D(k)};
    for (int i{0}; i < param.band_width; ++i)
      for (int ch{0}; ch < m_; ++ch)
        M_k.col(input_param_.coefficientIndex(ch, param.band_start(k) + i)) +=
            param.band_weights(i, k) * D.col(ch);
  }
  startPartialWrite(P_, ownP());
  auto P{ownP()};
  if (product_ == StateCostProduct::Dense) {
    weighted_M_.noalias() = W_bar_.asDiagonal() * M_;
    P.noalias() += M_.transpose() * weighted_M_;
    return;
  }
  // The upper triangle on the band, as for the state cost
  // (addStateQuadraticMatrix()), then mirrored. P is symmetric before, so
  // mirroring its whole upper triangle keeps the other terms.
  const Index rows_M{M_.rows()};
  for (Index j{0}; j < nc_; ++j) {
    const Index row{output_rows_[static_cast<std::size_t>(j)]};
    const Index rows{rows_M - row};
    auto weighted{weighted_M_.col(j).tail(rows)};
    weighted = W_bar_.tail(rows).cwiseProduct(M_.col(j).tail(rows));
    if (product_ == StateCostProduct::BandGemv)
      P.col(j).head(j + 1).noalias() +=
          M_.block(row, 0, rows, j + 1).transpose() * weighted;
    else
      for (Index i{0}; i <= j; ++i)
        P(i, j) += M_.col(i).tail(rows).dot(weighted);
  }
  for (Index j{0}; j < nc_; ++j)
    for (Index i{j + 1}; i < nc_; ++i)
      P(i, j) = P(j, i);
}

void CondensedFormulation::addOutputCostVector(const MPCData& d)
{
  // q += M^T diag(W) (C_k v_k - r_k stacked), with x_0 in place of v_0 (M and
  // the stacked W from the matrix part)
  const Index p{d.Cy.rows()};
  output_err_.head(p).noalias() = d.C(0) * d.x0;
  for (int k{1}; k <= T_; ++k)
    output_err_.segment(k * p, p).noalias() =
        d.C(k) * v_.segment((k - 1) * n_, n_);
  output_err_ -= d.y_ref;
  output_err_.array() *= W_bar_.array();
  startPartialWrite(q_, ownQ());
  ownQ().noalias() += M_.transpose() * output_err_;
}

StateConstraints
CondensedFormulation::declareStateConstraints(QPLayout& /*layout*/,
                                              const ConstraintBlock& block,
                                              const StateRowMap& /*H*/,
                                              const int first_step,
                                              const int num_steps)
{
  // the rows are written densely from S (not by position)
  return {block, first_step, num_steps, nullptr};
}

void CondensedFormulation::setStateConstraintMatrix(
    const StateConstraints& constraints, const StateRowMap& H)
{
  const ConstraintBlock& block{constraints.block};
  const int first_step{constraints.first_step},
      num_steps{constraints.num_steps};
  if (H.isIdentity()) {
    // the rows of S itself
    qp_.A.block(block.offset, 0, num_steps * n_, nc_) =
        S_.middleRows((first_step - 1) * n_, num_steps * n_);
    return;
  }
  // Row i of H S_k (S_k: the rows of S for x_k) as a sum over the nonzero
  // entries of row i of H. A selection of states copies rows of S. Only the
  // band columns are the formulation's (S_k is zero after them).
  const int p{H.rows()};
  const std::vector<StateRowMap::Entry>& entries{H.entries()};
  for (int k{first_step}, row{block.offset}; k < first_step + num_steps;
       ++k, row += p) {
    const int t{(k - 1) * n_};
    const int cols{band_cols_[static_cast<std::size_t>(k - 1)]};
    auto e{entries.begin()};
    for (int i{0}; i < p; ++i) {
      auto dst{qp_.A.row(row + i).head(cols)};
      if (e == entries.end() || e->row != i) {
        dst.setZero();
        continue;
      }
      dst = e->value * S_.row(t + e->state).head(cols);
      for (++e; e != entries.end() && e->row == i; ++e)
        dst += e->value * S_.row(t + e->state).head(cols);
    }
  }
}

void CondensedFormulation::setStateBounds(const StateConstraints& constraints,
                                          const StateRowMap& H,
                                          const Ref<const VectorXd>& lo,
                                          const Ref<const VectorXd>& hi)
{
  const ConstraintBlock& block{constraints.block};
  const int first_step{constraints.first_step},
      num_steps{constraints.num_steps};
  // lo <= H (S_k c + v_k) <= hi becomes lo - H v_k <= H S_k c <= hi - H v_k
  if (H.isIdentity()) {
    const int rows{num_steps * n_};
    const auto v{v_.segment((first_step - 1) * n_, rows)};
    qp_.l.segment(block.offset, rows) = lo.replicate(num_steps, 1) - v;
    qp_.u.segment(block.offset, rows) = hi.replicate(num_steps, 1) - v;
    return;
  }
  const int p{H.rows()};
  const std::vector<StateRowMap::Entry>& entries{H.entries()};
  for (int k{first_step}, row{block.offset}; k < first_step + num_steps;
       ++k, row += p) {
    const int t{(k - 1) * n_};
    auto e{entries.begin()};
    for (int i{0}; i < p; ++i) {
      // (H v_k)_i, the first entry assigned (a selection copies v exactly)
      double offset{0.0};
      if (e != entries.end() && e->row == i) {
        offset = e->value * v_(t + e->state);
        for (++e; e != entries.end() && e->row == i; ++e)
          offset += e->value * v_(t + e->state);
      }
      qp_.l(row + i) = lo(i) - offset;
      qp_.u(row + i) = hi(i) - offset;
    }
  }
}

void CondensedFormulation::updateS(const MPCData& d)
{
  state_linear_valid_ = false;
  const Parameterization& param{input_param_.parameterization()};
  const MatrixXd& Ad{d.Ad};
  const MatrixXd& Bd{d.Bd};

  // add dynamics of initial time step (k=0)
  for (int i{0}; i < param.band_width; ++i) {
    const int col{input_param_.coefficientIndex(0, param.band_start(0) + i)};
    S_.block(0, col, n_, m_) = param.band_weights(i, 0) * Bd;
  }

  for (int k{1}, row{n_}; k < T_; ++k, row += n_) {
    // add cumulative effect of all previous dynamics
    S_.middleRows(row, n_).noalias() = Ad * S_.middleRows(row - n_, n_);

    // add effect of current input parameterized by the basis
    for (int i{0}; i < param.band_width; ++i) {
      const int col{input_param_.coefficientIndex(0, param.band_start(k) + i)};
      S_.block(row, col, n_, m_) += param.band_weights(i, k) * Bd;
    }
  }
}

// ---- TimeVaryingCondensedFormulation ---------------------------------------

FormulationImpl::Update
TimeVaryingCondensedFormulation::update(const DataChangeSet changes,
                                        const MPCData& d)
{
  // a time-varying offset alone keeps the time-invariant S
  if (changes.has(DataChange::Model)) {
    if (d.varyingMatrices())
      updateSVarying(d);
    else
      updateS(d);
  }
  return {};
}

void TimeVaryingCondensedFormulation::updateX0(const MPCData& d)
{
  updateVVarying(d);
}

void TimeVaryingCondensedFormulation::updateSVarying(const MPCData& d)
{
  state_linear_valid_ = false;
  // S_k = A_k S_{k-1} + B_k W_k, with the model of step k (x_{k+1} = A_k x_k
  // + B_k u_k + w_k, so the rows of x_{k+1} use step k's model)
  const Parameterization& param{input_param_.parameterization()};
  for (int i{0}; i < param.band_width; ++i) {
    const int col{input_param_.coefficientIndex(0, param.band_start(0) + i)};
    S_.block(0, col, n_, m_) = param.band_weights(i, 0) * d.B(0);
  }
  for (int k{1}, row{n_}; k < T_; ++k, row += n_) {
    S_.middleRows(row, n_).noalias() = d.A(k) * S_.middleRows(row - n_, n_);
    const auto Bk{d.B(k)};
    for (int i{0}; i < param.band_width; ++i) {
      const int col{input_param_.coefficientIndex(0, param.band_start(k) + i)};
      S_.block(row, col, n_, m_) += param.band_weights(i, k) * Bk;
    }
  }
}

void CondensedFormulation::updateV(const MPCData& d)
{
  // For small n the kernel's per-call cost dominates the x0 update, and the
  // inlined products take 25-40% less time (n <= 4). For n >= 24 the kernel
  // is faster: inlining took up to 1.7x as long on x86-64 and 1.15x on a
  // Raspberry Pi. n = 8 to 12 is close to even, and n = 12 already favors the
  // kernel on the Raspberry Pi.
  constexpr int max_inline_states{8};
  if (n_ <= max_inline_states)
    freeResponse<true>(d.Ad, d.x0, d.wd, T_, v_);
  else
    freeResponse<false>(d.Ad, d.x0, d.wd, T_, v_);
}

void TimeVaryingCondensedFormulation::updateVVarying(const MPCData& d)
{
  // v_k = A_k v_{k-1} + w_k (A_k is A at every step with a varying offset
  // only)
  v_.head(n_).noalias() = d.A(0) * d.x0;
  v_.head(n_) += d.w(0);
  for (int k{1}, row{n_}; k < T_; ++k, row += n_) {
    v_.segment(row, n_).noalias() = d.A(k) * v_.segment(row - n_, n_);
    v_.segment(row, n_) += d.w(k);
  }
}

// ---- SparseFormulation ------------------------------------------------------

namespace {

// The column-major indices of the nonzero entries of M; false (and no list)
// when every entry is nonzero
bool nonzeroIndices(const MatrixXd& M, std::vector<Index>& indices)
{
  indices.clear();
  for (Index i{0}; i < M.size(); ++i)
    if (M.data()[i] != 0.0)
      indices.push_back(i);
  if (static_cast<Index>(indices.size()) < M.size())
    return true;
  indices.clear();
  return false;
}

// nonzeroIndices() for the union of the nonzero entries of the blocks of M,
// `cols` columns each side by side (one per step of a time-varying model)
bool nonzeroIndicesOfUnion(const MatrixXd& M,
                           const Index cols,
                           std::vector<Index>& indices)
{
  indices.clear();
  const Index size{M.rows() * cols};
  for (Index i{0}; i < size; ++i)
    for (Index first{0}; first < M.size(); first += size)
      if (M.data()[first + i] != 0.0) {
        indices.push_back(i);
        break;
      }
  if (static_cast<Index>(indices.size()) < size)
    return true;
  indices.clear();
  return false;
}

// Whether M is zero outside the listed entries (sorted column-major indices)
bool zeroOutside(const MatrixXd& M, const std::vector<Index>& listed)
{
  auto next{listed.begin()};
  for (Index i{0}; i < M.size(); ++i) {
    if (next != listed.end() && *next == i) {
      ++next;
      continue;
    }
    if (M.data()[i] != 0.0)
      return false;
  }
  return true;
}

// zeroOutside() for every block of M, `cols` columns each side by side, with
// the listed entries indexing into one block
bool everyBlockZeroOutside(const MatrixXd& M,
                           const Index cols,
                           const std::vector<Index>& listed)
{
  const Index size{M.rows() * cols};
  for (Index first{0}; first < M.size(); first += size) {
    auto next{listed.begin()};
    for (Index i{0}; i < size; ++i) {
      if (next != listed.end() && *next == i) {
        ++next;
        continue;
      }
      if (M.data()[first + i] != 0.0)
        return false;
    }
  }
  return true;
}

} // namespace

TrackedEntries TrackedEntries::nonzerosOf(const MPCData& d)
{
  TrackedEntries entries;
  if (d.varyingMatrices()) {
    // one entry set for every step: the union of the steps' nonzeros
    entries.Ad_full = !nonzeroIndicesOfUnion(d.Ad, d.Ad.rows(), entries.Ad);
    entries.Bd_full = !nonzeroIndicesOfUnion(d.Bd, d.B_cols, entries.Bd);
  } else {
    entries.Ad_full = !nonzeroIndices(d.Ad, entries.Ad);
    entries.Bd_full = !nonzeroIndices(d.Bd, entries.Bd);
  }
  if (d.C_stride != 0) {
    entries.C_full = !nonzeroIndicesOfUnion(d.Cy, d.Ad.rows(), entries.C);
    entries.D_full = !nonzeroIndicesOfUnion(d.Dy, d.B_cols, entries.D);
  } else {
    entries.C_full = !nonzeroIndices(d.Cy, entries.C);
    entries.D_full = !nonzeroIndices(d.Dy, entries.D);
  }
  return entries;
}

namespace {

using Mask = Matrix<bool, Dynamic, Dynamic>;

// The tracked entries of a rows x cols matrix as a mask
Mask trackedMask(const bool full,
                 const std::vector<Index>& listed,
                 const Index rows,
                 const Index cols)
{
  Mask mask{Mask::Constant(rows, cols, full)};
  if (!full)
    for (const Index i : listed)
      mask(i % rows, i / rows) = true;
  return mask;
}

// (i, j) when some row has both entry (row, i) of `a` and (row, j) of `b`
Mask sharedRows(const Mask& a, const Mask& b)
{
  Mask mask{Mask::Constant(a.cols(), b.cols(), false)};
  for (Index r{0}; r < a.rows(); ++r)
    for (Index i{0}; i < a.cols(); ++i)
      if (a(r, i))
        for (Index j{0}; j < b.cols(); ++j)
          mask(i, j) = mask(i, j) || b(r, j);
  return mask;
}

bool isDiagonal(const MatrixXd& M)
{
  for (Index j{0}; j < M.cols(); ++j)
    for (Index i{0}; i < M.rows(); ++i)
      if (i != j && M(i, j) != 0.0)
        return false;
  return true;
}

} // namespace

void TrackedEntries::trackTerminalFor(const MPCData& d)
{
  // C has no rows without tracked outputs
  const Mask C_mask{trackedMask(C_full, C, d.Cy.rows(), d.Ad.rows())};
  bool coupled{false};
  for (Index r{0}; r < C_mask.rows(); ++r)
    coupled = coupled || C_mask.row(r).count() > 1;
  terminal_full = coupled || !isDiagonal(d.Qf);
}

SparseFormulation::SparseFormulation(const int state_dim,
                                     const VectorParameterization& input_param,
                                     const TrackedEntries& tracked_entries,
                                     QP& qp) :
    FormulationImpl{qp},
    n_{state_dim},
    m_{input_param.inputDim()},
    T_{input_param.parameterization().horizon_steps},
    nx_{state_dim * T_},
    nc_{input_param.numCoefficients()},
    input_param_{input_param},
    tracked_entries_{tracked_entries}
{}

bool SparseFormulation::withinTrackedEntries(const MPCData& d) const
{
  return (tracked_entries_.Ad_full || zeroOutside(d.Ad, tracked_entries_.Ad))
         && (tracked_entries_.Bd_full || zeroOutside(d.Bd, tracked_entries_.Bd))
         && (tracked_entries_.C_full || zeroOutside(d.Cy, tracked_entries_.C))
         && (tracked_entries_.D_full || zeroOutside(d.Dy, tracked_entries_.D))
         && (tracked_entries_.terminal_full || isDiagonal(d.Qf));
}

void SparseFormulation::declareModelBlock(QPEntries& entries,
                                          const int row,
                                          const int col,
                                          const int rows,
                                          const int cols,
                                          const std::vector<Index>* listed)
{
  if (listed == nullptr) {
    entries.declareBlock(row, col, rows, cols);
    return;
  }
  for (const Index i : *listed)
    entries.declare(row + static_cast<int>(i % rows),
                    col + static_cast<int>(i / rows));
}

ConstraintBlock SparseFormulation::declare(QPLayout& layout)
{
  // the cost entries: the control point and state blocks of P's diagonal
  P_ctrl_entries_.diagonal.reserve(static_cast<std::size_t>(nc_));
  for (int i{0}; i < nc_; ++i)
    P_ctrl_entries_.diagonal.declare(i, i);
  layout.declareP(P_ctrl_entries_.diagonal);
  P_state_entries_.reserve(static_cast<std::size_t>(nx_));
  for (int i{nc_}; i < nc_ + nx_; ++i)
    P_state_entries_.declare(i, i);
  layout.declareP(P_state_entries_);
  // the terminal state block above the diagonal, only when it can be nonzero
  // (see TrackedEntries): tracked zeros there would make OSQP's factorization
  // fill the whole x_T block
  if (tracked_entries_.terminal_full) {
    const int terminal{nc_ + nx_ - n_}; // the first column of x_T
    P_terminal_entries_.reserve(static_cast<std::size_t>(n_ * (n_ - 1) / 2));
    for (int j{1}; j < n_; ++j)
      for (int i{0}; i < j; ++i)
        P_terminal_entries_.declare(terminal + i, terminal + j);
  }
  layout.declareP(P_terminal_entries_);

  // the dynamics rows (the first rows of A)
  const ConstraintBlock dynamics{layout.addConstraints(nx_)};
  // Ad and Bd at every step: the tracked entries, or full blocks
  const Parameterization& param{input_param_.parameterization()};
  const TrackedEntries& tracked{tracked_entries_};
  const std::vector<Index>* Bd_listed{tracked.Bd_full ? nullptr : &tracked.Bd};
  const std::vector<Index>* Ad_listed{tracked.Ad_full ? nullptr : &tracked.Ad};
  const std::size_t Bd_count{tracked.Bd_full ? static_cast<std::size_t>(n_ * m_)
                                             : tracked.Bd.size()};
  const std::size_t Ad_count{tracked.Ad_full ? static_cast<std::size_t>(n_ * n_)
                                             : tracked.Ad.size()};
  Bd_entries_.reserve(static_cast<std::size_t>(T_ * param.band_width)
                      * Bd_count);
  Ad_entries_.reserve(static_cast<std::size_t>(T_ - 1) * Ad_count);
  for (int k{0}, row{dynamics.offset}; k < T_; ++k, row += n_) {
    for (int i{0}; i < param.band_width; ++i) {
      const int col{input_param_.coefficientIndex(0, param.band_start(k) + i)};
      declareModelBlock(Bd_entries_, row, col, n_, m_, Bd_listed);
    }
  }
  for (int k{1}, row{dynamics.offset + n_}, col{nc_}; k < T_;
       ++k, row += n_, col += n_)
    declareModelBlock(Ad_entries_, row, col, n_, n_, Ad_listed);
  minus_I_entries_.reserve(static_cast<std::size_t>(nx_));
  for (int i{0}; i < nx_; ++i)
    minus_I_entries_.declare(dynamics.offset + i, nc_ + i);
  layout.declareA(Bd_entries_);
  layout.declareA(Ad_entries_);
  layout.declareA(minus_I_entries_);
  return dynamics;
}

void SparseFormulation::writeConstantConstraints()
{
  // -x_{k+1} in the dynamics rows
  minus_I_entries_.setConstant(-1.0);
}

FormulationImpl::Update SparseFormulation::update(const DataChangeSet changes,
                                                  const MPCData& d)
{
  Update written{};
  if (changes.has(DataChange::Model)) {
    setDynamicsMatrixBlocks(d);
    written.A = DataChange::Model;
  }
  if (changes.has(DataChange::ModelOffset)) {
    setDynamicsOffsetBounds(d);
    written.bounds = DataChange::ModelOffset;
  }
  return written;
}

void SparseFormulation::updateX0(const MPCData& d)
{
  // the k = 0 dynamics rows: -x_1 + Bd u_0 = -Ad x0 - wd. Separate statements
  // avoid a temporary for the product inside a sum.
  qp_.l.head(n_) = -d.wd;
  qp_.l.head(n_).noalias() -= d.Ad * d.x0;
  qp_.u.head(n_) = qp_.l.head(n_);
}

void SparseFormulation::predictStates(const Ref<const VectorXd>& z,
                                      Ref<VectorXd> x_traj) const noexcept
{
  x_traj = z.segment(nc_, nx_);
}

void SparseFormulation::endOwnCostMatrix()
{
  finish(P_ctrl_, P_ctrl_entries_);
  if (P_state_.stale && P_state_.written)
    P_output_state_.setZero();
  finish(P_state_, P_state_entries_);
  finish(P_terminal_, P_terminal_entries_);
  finish(P_cross_, P_output_cross_);
}

void SparseFormulation::startStateBlockWrite(const QPEntries& own)
{
  // a write into a stale block must not leave old values in the other set
  // (the diagonal and the output cost's blocks share entries)
  if (!P_state_.stale)
    return;
  if (&own != &P_state_entries_)
    P_state_entries_.setZero();
  if (&own != &P_output_state_)
    P_output_state_.setZero();
}

void SparseFormulation::endOwnCostVector()
{
  finish(q_ctrl_, qp_.q.head(nc_));
  finish(q_state_, qp_.q.segment(nc_, nx_));
}

void SparseFormulation::addStateQuadraticMatrix(const Ref<const VectorXd>& Q,
                                                Index /*first*/)
{
  startStateBlockWrite(P_state_entries_);
  assignOrAddEntries(P_state_, P_state_entries_, Q);
}

void SparseFormulation::addStateQuadraticVector(const Ref<const VectorXd>& Q,
                                                const Ref<const VectorXd>& r,
                                                Index /*first*/)
{
  // Products with a DiagonalMatrix copy it (a heap allocation) in Eigen 3.4
  assignOrAdd(q_state_, qp_.q.segment(nc_, nx_), -Q.cwiseProduct(r));
}

void SparseFormulation::addStateLinear(const Ref<const VectorXd>& g)
{
  assignOrAdd(q_state_, qp_.q.segment(nc_, nx_), g);
}

void SparseFormulation::addTerminalStateQuadraticMatrix(
    const Ref<const MatrixXd>& Q_o)
{
  addTerminalUpper(Q_o);
}

void SparseFormulation::addTerminalUpper(const Ref<const MatrixXd>& G)
{
  // the declared entries are the upper triangle above the diagonal, column by
  // column; the terminal state and output costs both add to them. Without
  // them, G is diagonal (see TrackedEntries).
  if (!tracked_entries_.terminal_full)
    return;
  startPartialWrite(P_terminal_, P_terminal_entries_);
  Index i{0};
  for (Index col{1}; col < n_; ++col)
    for (Index row{0}; row < col; ++row)
      P_terminal_entries_.add(i++, G(row, col));
}

void SparseFormulation::addTerminalStateQuadraticVector(
    const Ref<const MatrixXd>& Q_o, const Ref<const VectorXd>& r_T)
{
  // q_T -= Q_o r_T
  auto q_T{qp_.q.segment(nc_ + nx_ - n_, n_)};
  startPartialWrite(q_state_, qp_.q.segment(nc_, nx_));
  q_T.noalias() -= Q_o * r_T;
}

void SparseFormulation::addControlQuadraticMatrix(const Ref<const VectorXd>& R)
{
  // a write into a stale block must not leave old values in the other sets
  if (P_ctrl_.stale)
    for (QPEntries* entries : P_ctrl_entries_.matrices)
      entries->setZero();
  assignOrAddEntries(P_ctrl_, P_ctrl_entries_.diagonal, R);
}

void SparseFormulation::addControlQuadraticVector(
    const Ref<const VectorXd>& R, const Ref<const VectorXd>& c_ref)
{
  assignOrAdd(q_ctrl_, qp_.q.head(nc_), -R.cwiseProduct(c_ref));
}

void SparseFormulation::declareControlMatrix(QPLayout& layout,
                                             QPEntries& entries)
{
  layout.declareP(entries);
  P_ctrl_entries_.matrices.push_back(&entries);
}

void SparseFormulation::addControlMatrix(QPEntries& entries,
                                         const Ref<const VectorXd>& values)
{
  // a write into a stale block must not leave old values in the other sets
  // (zeroed before this set is assigned, since entries can be shared)
  if (P_ctrl_.stale) {
    P_ctrl_entries_.diagonal.setZero();
    for (QPEntries* other : P_ctrl_entries_.matrices)
      if (other != &entries)
        other->setZero();
  }
  assignOrAddEntries(P_ctrl_, entries, values);
}

void SparseFormulation::addControlLinear(const Ref<const VectorXd>& q_c)
{
  assignOrAdd(q_ctrl_, qp_.q.head(nc_), q_c);
}

void SparseFormulation::declareOutputCost(QPLayout& layout,
                                          const int num_outputs,
                                          const bool with_inputs)
{
  const Parameterization& param{input_param_.parameterization()};
  const int bw{param.band_width};
  // the entries C^T W C, D^T W C, and D^T W D can have for any W, from the
  // tracked entries of C and D (every entry, or the nonzeros at
  // initializeSolver(), see ModelSparsity; none of D without inputs)
  const Mask C_mask{trackedMask(tracked_entries_.C_full, tracked_entries_.C,
                                num_outputs, n_)};
  const Mask D_mask{with_inputs
                        ? trackedMask(tracked_entries_.D_full,
                                      tracked_entries_.D, num_outputs, m_)
                        : Mask::Constant(num_outputs, m_, false)};
  xx_mask_ = sharedRows(C_mask, C_mask);
  ux_mask_ = sharedRows(D_mask, C_mask);
  uu_mask_ = sharedRows(D_mask, D_mask);
  // the upper triangle of each x_k block, k = 1, ..., T-1, column by column,
  // then the diagonal of the x_T block (the terminal output; its entries above
  // the diagonal are the terminal state cost's, declared when xx_mask_ has
  // any, see TrackedEntries::trackTerminalFor())
  for (int k{1}; k < T_; ++k) {
    const int x{nc_ + (k - 1) * n_};
    for (int j{0}; j < n_; ++j)
      for (int i{0}; i <= j; ++i)
        if (xx_mask_(i, j))
          P_output_state_.declare(x + i, x + j);
  }
  for (int i{0}; i < n_; ++i)
    if (xx_mask_(i, i))
      P_output_state_.declare(nc_ + nx_ - n_ + i, nc_ + nx_ - n_ + i);
  layout.declareP(P_output_state_);
  // the inputs of step k against x_k (the control points come first, so
  // these are above the diagonal)
  for (int k{1}; k < T_; ++k)
    for (int i{0}; i < bw; ++i)
      for (int ch{0}; ch < m_; ++ch) {
        const int c{input_param_.coefficientIndex(ch, param.band_start(k) + i)};
        for (int s{0}; s < n_; ++s)
          if (ux_mask_(ch, s))
            P_output_cross_.declare(c, nc_ + (k - 1) * n_ + s);
      }
  layout.declareP(P_output_cross_);
  // the control points of each step's band against each other, each pair once
  P_output_c_.setZero(nc_, nc_);
  for (int k{0}; k < T_; ++k)
    for (int i1{0}; i1 < bw; ++i1)
      for (int i2{0}; i2 < bw; ++i2)
        for (int ch1{0}; ch1 < m_; ++ch1)
          for (int ch2{0}; ch2 < m_; ++ch2)
            if (uu_mask_(ch1, ch2))
              P_output_c_(
                  input_param_.coefficientIndex(ch1, param.band_start(k) + i1),
                  input_param_.coefficientIndex(ch2, param.band_start(k)
                                                         + i2)) = 1.0;
  for (Index j{0}; j < nc_; ++j)
    for (Index i{0}; i < nc_; ++i)
      if (P_output_c_(i, j) != 0.0)
        P_output_ctrl_.declare(static_cast<int>(i), static_cast<int>(j));
  P_output_c_.setZero();
  declareControlMatrix(layout, P_output_ctrl_);
  P_output_ctrl_values_.resize(P_output_ctrl_.size());
  G_xx_.resize(n_, n_);
  G_ux_.resize(m_, n_);
  G_uu_.resize(m_, m_);
  WC_.resize(num_outputs, n_);
  WD_.resize(num_outputs, m_);
  output_q_c_.resize(nc_);
  output_r_weighted_.resize(num_outputs);
}

void SparseFormulation::addOutputCostMatrix(const MPCData& d)
{
  // (C_k x_k + D_k u_k)^T diag(W) (C_k x_k + D_k u_k) with u_k = Psi_k c:
  // C_k^T W C_k on x_k (k >= 1), D_k^T W C_k between the inputs of step k and
  // x_k, and Psi_k^T D_k^T W D_k Psi_k on the control points (every k, x_0 is
  // known)
  const Parameterization& param{input_param_.parameterization()};
  const int bw{param.band_width};
  const bool shared{d.C_stride == 0};
  // without use_output_feedthrough, there is no D and no input entries
  const bool with_inputs{d.Dy.size() != 0};

  startStateBlockWrite(P_output_state_);
  const bool assign_state{P_state_.stale};
  // every entry is written, so a stale part is assigned
  const bool assign_cross{P_cross_.stale};
  Index e_state{0}, e_cross{0};
  for (int k{0}; k < T_; ++k) {
    if (k == 0 || !shared) {
      const auto C{d.C(k)};
      WC_.noalias() = d.W_diag.asDiagonal() * C;
      G_xx_.noalias() = C.transpose() * WC_;
      if (with_inputs) {
        const auto D{d.D(k)};
        WD_.noalias() = d.W_diag.asDiagonal() * D;
        G_ux_.noalias() = D.transpose() * WC_;
        G_uu_.noalias() = D.transpose() * WD_;
      }
    }

    if (k >= 1) {
      for (Index j{0}; j < n_; ++j)
        for (Index i{0}; i <= j; ++i) {
          if (!xx_mask_(i, j))
            continue;
          if (assign_state)
            P_output_state_.set(e_state++, G_xx_(i, j));
          else
            P_output_state_.add(e_state++, G_xx_(i, j));
        }
      if (!with_inputs)
        continue;
      for (int i{0}; i < bw; ++i)
        for (Index ch{0}; ch < m_; ++ch)
          for (Index s{0}; s < n_; ++s) {
            if (!ux_mask_(ch, s))
              continue;
            const double value{param.band_weights(i, k) * G_ux_(ch, s)};
            if (assign_cross)
              P_output_cross_.set(e_cross++, value);
            else
              P_output_cross_.add(e_cross++, value);
          }
    }
    if (!with_inputs)
      continue;

    for (int i1{0}; i1 < bw; ++i1)
      for (int i2{0}; i2 < bw; ++i2) {
        const double w{param.band_weights(i1, k) * param.band_weights(i2, k)};
        for (int ch1{0}; ch1 < m_; ++ch1)
          for (int ch2{0}; ch2 < m_; ++ch2)
            if (uu_mask_(ch1, ch2)) // the others are not declared
              P_output_c_(
                  input_param_.coefficientIndex(ch1, param.band_start(k) + i1),
                  input_param_.coefficientIndex(
                      ch2, param.band_start(k) + i2)) += w * G_uu_(ch1, ch2);
      }
  }
  // the terminal output y_T = C_T x_T: C_T^T diag(W_f) C_T on x_T, its
  // diagonal here and the rest with the terminal state cost's entries
  const auto C_T{d.C(T_)};
  WC_.noalias() = d.Wf_diag.asDiagonal() * C_T;
  G_xx_.noalias() = C_T.transpose() * WC_;
  for (Index i{0}; i < n_; ++i) {
    if (!xx_mask_(i, i))
      continue;
    if (assign_state)
      P_output_state_.set(e_state++, G_xx_(i, i));
    else
      P_output_state_.add(e_state++, G_xx_(i, i));
  }
  addTerminalUpper(G_xx_);
  P_state_.stale = false;
  P_state_.written = true;
  if (!with_inputs)
    return;
  P_cross_.stale = false;
  P_cross_.written = true;

  for (Index i{0}; i < P_output_ctrl_.size(); ++i) {
    double& value{P_output_c_(P_output_ctrl_.row(i), P_output_ctrl_.col(i))};
    P_output_ctrl_values_(i) = value;
    value = 0.0;
  }
  addControlMatrix(P_output_ctrl_, P_output_ctrl_values_);
}

void SparseFormulation::addOutputCostVector(const MPCData& d)
{
  // with e_k = W (C_0 x_0 - r_0) for k = 0 and -W r_k for k >= 1: C_k^T e_k
  // on x_k (k >= 1) and Psi_k^T D_k^T e_k on the control points
  const Parameterization& param{input_param_.parameterization()};
  const Index p{d.Cy.rows()};
  const bool with_inputs{d.Dy.size() != 0}; // use_output_feedthrough
  output_q_c_.setZero();
  startPartialWrite(q_state_, qp_.q.segment(nc_, nx_));
  for (int k{0}; k < T_; ++k) {
    const auto C{d.C(k)};
    VectorXd& e_k{output_r_weighted_};
    if (k == 0) {
      e_k.noalias() = C * d.x0;
      e_k -= d.y_ref.head(p);
    } else {
      e_k = -d.y_ref.segment(k * p, p);
    }
    e_k.array() *= d.W_diag.array();
    if (k >= 1)
      qp_.q.segment(nc_ + (k - 1) * n_, n_).noalias() += C.transpose() * e_k;
    if (!with_inputs)
      continue;
    const auto D{d.D(k)};
    for (int i{0}; i < param.band_width; ++i)
      for (int ch{0}; ch < m_; ++ch)
        output_q_c_(
            input_param_.coefficientIndex(ch, param.band_start(k) + i)) +=
            param.band_weights(i, k) * D.col(ch).dot(e_k);
  }
  // the terminal output: C_T^T e_T on x_T, e_T = -W_f r_T
  VectorXd& e_T{output_r_weighted_};
  e_T = -d.y_ref.tail(p);
  e_T.array() *= d.Wf_diag.array();
  qp_.q.segment(nc_ + nx_ - n_, n_).noalias() += d.C(T_).transpose() * e_T;
  if (with_inputs)
    addControlLinear(output_q_c_);
}

StateConstraints
SparseFormulation::declareStateConstraints(QPLayout& layout,
                                           const ConstraintBlock& block,
                                           const StateRowMap& H,
                                           const int first_step,
                                           const int num_steps)
{
  // H on the columns of x_k: a selection's entries, or the whole p x n block
  // for a general H (any of its entries can become nonzero)
  QPEntries& entries{
      *state_constraint_entries_.emplace_back(std::make_unique<QPEntries>())};
  const int p{H.rows()};
  const std::size_t per_step{H.isGeneral() ? static_cast<std::size_t>(p * n_)
                                           : H.entries().size()};
  entries.reserve(per_step * static_cast<std::size_t>(num_steps));
  for (int k{first_step}, row{block.offset}; k < first_step + num_steps;
       ++k, row += p) {
    const int col{nc_ + (k - 1) * n_};
    if (H.isGeneral()) {
      entries.declareBlock(row, col, p, n_);
      continue;
    }
    for (const StateRowMap::Entry& e : H.entries())
      entries.declare(row + e.row, col + e.state);
  }
  layout.declareA(entries);
  return {block, first_step, num_steps, &entries};
}

void SparseFormulation::setStateConstraintMatrix(
    const StateConstraints& constraints, const StateRowMap& H)
{
  QPEntries& entries{*constraints.entries};
  if (!H.isGeneral()) {
    // a selection: the declared entries, step by step
    assert(entries.size()
           == static_cast<Index>(H.entries().size()) * constraints.num_steps);
    Index i{0};
    for (int s{0}; s < constraints.num_steps; ++s)
      for (const StateRowMap::Entry& e : H.entries())
        entries.set(i++, e.value);
    return;
  }
  // a general H: every entry of each step's block, since an entry that became
  // zero must not keep its old value
  const Index p{H.rows()}, block{p * n_};
  assert(entries.size() == block * constraints.num_steps);
  for (Index first{0}; first < entries.size(); first += block) {
    entries.setZero(first, block);
    for (const StateRowMap::Entry& e : H.entries())
      entries.set(first + e.state * p + e.row, e.value);
  }
}

void SparseFormulation::setStateBounds(const StateConstraints& constraints,
                                       const StateRowMap& H,
                                       const Ref<const VectorXd>& lo,
                                       const Ref<const VectorXd>& hi)
{
  const int num_steps{constraints.num_steps};
  const int size{H.rows() * num_steps};
  qp_.l.segment(constraints.block.offset, size) = lo.replicate(num_steps, 1);
  qp_.u.segment(constraints.block.offset, size) = hi.replicate(num_steps, 1);
}

void SparseFormulation::setDynamicsMatrixBlocks(const MPCData& d)
{
  // set model constraints that multiply controls, in declaration order
  // (only the tracked entries: the model is zero outside them)
  const Parameterization& param{input_param_.parameterization()};
  Index first{0};
  if (!tracked_entries_.Bd_full) {
    const double* Bd{d.Bd.data()};
    for (int k{0}; k < T_; ++k)
      for (int i{0}; i < param.band_width; ++i) {
        const double s{param.band_weights(i, k)};
        for (const Index j : tracked_entries_.Bd)
          Bd_entries_.set(first++, s * Bd[j]);
      }
  } else {
    for (int k{0}; k < T_; ++k) {
      for (int i{0}; i < param.band_width; ++i, first += d.Bd.size())
        Bd_entries_.assignBlock(first, param.band_weights(i, k), d.Bd);
    }
  }

  // set model constraints that multiply states
  first = 0;
  if (!tracked_entries_.Ad_full) {
    const double* Ad{d.Ad.data()};
    for (int k{1}; k < T_; ++k)
      for (const Index j : tracked_entries_.Ad)
        Ad_entries_.set(first++, Ad[j]);
  } else {
    for (int k{1}; k < T_; ++k, first += d.Ad.size())
      Ad_entries_.assignBlock(first, d.Ad);
  }
}

// ---- TimeVaryingSparseFormulation -------------------------------------------

FormulationImpl::Update
TimeVaryingSparseFormulation::update(const DataChangeSet changes,
                                     const MPCData& d)
{
  // a time-varying offset alone keeps the time-invariant blocks
  Update written{};
  if (changes.has(DataChange::Model)) {
    if (d.varyingMatrices())
      setVaryingDynamicsMatrixBlocks(d);
    else
      setDynamicsMatrixBlocks(d);
    written.A = DataChange::Model;
  }
  if (changes.has(DataChange::ModelOffset)) {
    setVaryingDynamicsOffsetBounds(d);
    written.bounds = DataChange::ModelOffset;
  }
  return written;
}

void TimeVaryingSparseFormulation::updateX0(const MPCData& d)
{
  // the k = 0 dynamics rows with step 0's model
  qp_.l.head(n_) = -d.w(0);
  qp_.l.head(n_).noalias() -= d.A(0) * d.x0;
  qp_.u.head(n_) = qp_.l.head(n_);
}

bool TimeVaryingSparseFormulation::withinTrackedEntries(const MPCData& d) const
{
  if (!d.varyingMatrices())
    return SparseFormulation::withinTrackedEntries(d);
  return (tracked_entries_.Ad_full
          || everyBlockZeroOutside(d.Ad, d.Ad.rows(), tracked_entries_.Ad))
         && (tracked_entries_.Bd_full
             || everyBlockZeroOutside(d.Bd, d.B_cols, tracked_entries_.Bd))
         && (tracked_entries_.C_full
             || everyBlockZeroOutside(d.Cy, d.Ad.rows(), tracked_entries_.C))
         && (tracked_entries_.D_full
             || everyBlockZeroOutside(d.Dy, d.B_cols, tracked_entries_.D))
         && (tracked_entries_.terminal_full || isDiagonal(d.Qf));
}

void TimeVaryingSparseFormulation::setVaryingDynamicsMatrixBlocks(
    const MPCData& d)
{
  // as setDynamicsMatrixBlocks(), with the model of each step (the tracked
  // entries are the same at every step)
  const Parameterization& param{input_param_.parameterization()};
  Index first{0};
  if (!tracked_entries_.Bd_full) {
    for (int k{0}; k < T_; ++k) {
      const double* Bd{d.B(k).data()};
      for (int i{0}; i < param.band_width; ++i) {
        const double s{param.band_weights(i, k)};
        for (const Index j : tracked_entries_.Bd)
          Bd_entries_.set(first++, s * Bd[j]);
      }
    }
  } else {
    const Index size{d.Bd.rows() * d.B_cols};
    for (int k{0}; k < T_; ++k) {
      const auto Bk{d.B(k)};
      for (int i{0}; i < param.band_width; ++i, first += size)
        Bd_entries_.assignBlock(first, param.band_weights(i, k), Bk);
    }
  }

  first = 0;
  if (!tracked_entries_.Ad_full) {
    for (int k{1}; k < T_; ++k) {
      const double* Ad{d.A(k).data()};
      for (const Index j : tracked_entries_.Ad)
        Ad_entries_.set(first++, Ad[j]);
    }
  } else {
    const Index size{d.Ad.rows() * d.Ad.rows()};
    for (int k{1}; k < T_; ++k, first += size)
      Ad_entries_.assignBlock(first, d.A(k));
  }
}

void TimeVaryingSparseFormulation::setVaryingDynamicsOffsetBounds(
    const MPCData& d)
{
  // k = 0 is written by updateX0() at every solve
  for (Index k{1}, offset{n_}; k < T_; ++k, offset += n_) {
    qp_.l.segment(offset, n_) = -d.w(k);
    qp_.u.segment(offset, n_) = -d.w(k);
  }
}

void SparseFormulation::setDynamicsOffsetBounds(const MPCData& d)
{
  // k = 0 is written by updateX0() at every solve
  for (Index k{1}, offset{n_}; k < T_; ++k, offset += n_) {
    qp_.l.segment(offset, n_) = -d.wd;
    qp_.u.segment(offset, n_) = -d.wd;
  }
}

} // namespace affine_mpc::detail
