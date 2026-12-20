#include "qp_terms.hpp"

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <vector>

#include "affine_mpc/parameterization.hpp"
#include "formulation.hpp"

using namespace Eigen;

namespace affine_mpc::detail {

// ---- StateTrackingCost ------------------------------------------------------

StateTrackingCost::StateTrackingCost(const int state_dim,
                                     const int horizon_steps,
                                     const bool stage_cost) :
    stage_cost_{stage_cost},
    first_{stage_cost ? 0
                      : static_cast<Index>(state_dim) * (horizon_steps - 1)},
    Q_bar_{VectorXd::Zero(state_dim * horizon_steps)},
    Qf_offdiag_{state_dim, state_dim}
{}

void StateTrackingCost::cacheWeights(const MPCData& d)
{
  // One copy per step: replicate() reads element i as Q_diag(i % n), which
  // does not vectorize and was several times slower from n = 12
  const Index n{d.Q_diag.size()};
  if (stage_cost_)
    for (Index i{0}; i < Q_bar_.size() - n; i += n)
      Q_bar_.segment(i, n) = d.Q_diag;
  Q_bar_.tail(n) = d.Qf.diagonal();
  Qf_offdiag_ = d.Qf;
  Qf_offdiag_.diagonal().setZero();
  Qf_dense_ = !Qf_offdiag_.isZero(0.0);
}

void StateTrackingCost::updateMatrix(const MPCData&, FormulationImpl& f, QP&)
{
  f.addStateQuadraticMatrix(Q_bar_, first_);
  if (Qf_dense_)
    f.addTerminalStateQuadraticMatrix(Qf_offdiag_);
}

void StateTrackingCost::updateVector(const MPCData& d, FormulationImpl& f, QP&)
{
  f.addStateQuadraticVector(Q_bar_, d.x_ref, first_);
  if (Qf_dense_)
    f.addTerminalStateQuadraticVector(Qf_offdiag_, d.x_ref.tail(d.Ad.rows()));
}

// ---- ControlPointTrackingCost -----------------------------------------------

ControlPointTrackingCost::ControlPointTrackingCost(
    const VectorParameterization& input_param) :
    R_bar_{input_param.numCoefficients()}
{}

void ControlPointTrackingCost::cacheWeights(const MPCData& d)
{
  // one copy per control point, as in StateTrackingCost::cacheWeights()
  const Index m{d.R_diag.size()};
  for (Index i{0}; i < R_bar_.size(); i += m)
    R_bar_.segment(i, m) = d.R_diag;
}

void ControlPointTrackingCost::updateMatrix(const MPCData&,
                                            FormulationImpl& f,
                                            QP&)
{
  f.addControlQuadraticMatrix(R_bar_);
}

void ControlPointTrackingCost::updateVector(const MPCData& d,
                                            FormulationImpl& f,
                                            QP&)
{
  f.addControlQuadraticVector(R_bar_, d.ctrls_ref);
}

// ---- LinearCost -------------------------------------------------------------

LinearCost::LinearCost(const int state_dim,
                       const VectorParameterization& input_param) :
    input_param_{input_param},
    half_q_x_{state_dim * input_param.parameterization().horizon_steps},
    q_c_{input_param.numCoefficients()}
{}

void LinearCost::updateVector(const MPCData& d, FormulationImpl& f, QP&)
{
  half_q_x_.noalias() = 0.5 * d.q_x;
  f.addStateLinear(half_q_x_);
  // sum_k q_u,k^T u_k / 2 with u_k = Psi_k c, accumulated from each sample's
  // band
  const Parameterization& param{input_param_.parameterization()};
  const int m{input_param_.inputDim()};
  q_c_.setZero();
  for (int k{0}; k < param.horizon_steps; ++k)
    for (int i{0}; i < param.band_width; ++i)
      for (int ch{0}; ch < m; ++ch)
        q_c_(input_param_.coefficientIndex(ch, param.band_start(k) + i)) +=
            0.5 * param.band_weights(i, k) * d.q_u(k * m + ch);
  f.addControlLinear(q_c_);
}

// ---- ChannelMatrix ----------------------------------------------------------

ChannelMatrix::ChannelMatrix(const MatrixXd& G)
{
  for (Index j{0}; j < G.cols(); ++j)
    for (Index i{0}; i < G.rows(); ++i)
      if (G(i, j) != 0.0)
        G_.push_back({static_cast<int>(i), static_cast<int>(j), G(i, j)});
}

void ChannelMatrix::declare(const VectorParameterization& input_param,
                            QPLayout& layout,
                            FormulationImpl& f)
{
  const int m{input_param.inputDim()};
  const Index size{m * static_cast<Index>(G_.size())};
  P_c_.reserve(static_cast<std::size_t>(size));
  P_c_values_.resize(size);
  for (int ch{0}; ch < m; ++ch)
    for (const Entry& e : G_)
      P_c_.declare(input_param.coefficientIndex(ch, e.i),
                   input_param.coefficientIndex(ch, e.j));
  f.declareControlMatrix(layout, P_c_);
}

void ChannelMatrix::add(const VectorParameterization& input_param,
                        const VectorXd& weights,
                        FormulationImpl& f)
{
  // G times each channel's weight
  Index idx{0};
  for (int ch{0}; ch < input_param.inputDim(); ++ch)
    for (const Entry& e : G_)
      P_c_values_(idx++) = e.value * weights(ch);
  f.addControlMatrix(P_c_, P_c_values_);
}

// ---- InputTrajectoryTrackingCost --------------------------------------------

InputTrajectoryTrackingCost::InputTrajectoryTrackingCost(
    const VectorParameterization& input_param) :
    input_param_{input_param},
    G_{[&input_param] {
      // Construction only: G = Phi^T Phi
      const MatrixXd Phi{input_param.parameterization().getBasisMatrix()};
      return MatrixXd{Phi.transpose() * Phi};
    }()},
    q_c_{VectorXd::Zero(input_param.numCoefficients())}
{}

void InputTrajectoryTrackingCost::declare(QPLayout& layout, FormulationImpl& f)
{
  G_.declare(input_param_, layout, f);
}

void InputTrajectoryTrackingCost::updateMatrix(const MPCData& d,
                                               FormulationImpl& f,
                                               QP&)
{
  G_.add(input_param_, d.R_diag, f);
}

void InputTrajectoryTrackingCost::updateVector(const MPCData& d,
                                               FormulationImpl& f,
                                               QP&)
{
  // -Phi^T R u_ref, channel by channel, from the basis band of each sample
  const Parameterization& param{input_param_.parameterization()};
  const int m{input_param_.inputDim()};
  q_c_.setZero();
  for (int k{0}; k < param.horizon_steps; ++k) {
    for (int i{0}; i < param.band_width; ++i) {
      const double w{param.band_weights(i, k)};
      const int cp{param.band_start(k) + i};
      for (int ch{0}; ch < m; ++ch)
        q_c_(input_param_.coefficientIndex(ch, cp)) -=
            w * d.R_diag(ch) * d.u_ref(k * m + ch);
    }
  }
  f.addControlLinear(q_c_);
}

// ---- InputRateCost ----------------------------------------------------------

InputRateCost::InputRateCost(const VectorParameterization& input_param,
                             const InputRateCostMode mode) :
    InputRateCost{input_param, mode,
                  input_param.parameterization().getBasisMatrix()}
{}

InputRateCost::InputRateCost(const VectorParameterization& input_param,
                             const InputRateCostMode mode,
                             const MatrixXd& Phi) :
    input_param_{input_param},
    G_{[&] {
      // Construction only
      if (mode == InputRateCostMode::ControlPoints) {
        // e_0 e_0^T for u_0 = c_0, and w_i (e_i - e_{i-1}) (e_i - e_{i-1})^T:
        // the derivative's control points p (c_i - c_{i-1}) / (t_{i+p} - t_i)
        // squared, times their basis functions' integrals (t_{i+p} - t_i) / p
        // (knots in samples), so the sum bounds the integral of u'^2 and with
        // it the sampled changes squared (exact for degree 0). A jump (a knot
        // of multiplicity p + 1, span 0) counts once, like a degree-0 change.
        const Parameterization& param{input_param.parameterization()};
        const int n{param.num_control_points}, p{param.degree};
        MatrixXd G{MatrixXd::Zero(n, n)};
        G(0, 0) = 1.0;
        for (int i{1}; i < n; ++i) {
          const double span{p == 0 ? 0.0 : param.knots(i + p) - param.knots(i)};
          const double w{span > 0.0 ? p / span : 1.0};
          G(i - 1, i - 1) += w;
          G(i, i) += w;
          G(i - 1, i) -= w;
          G(i, i - 1) -= w;
        }
        return G;
      }
      // the differences D Phi, and G = (D Phi)^T (D Phi)
      const Index T{Phi.rows()};
      MatrixXd DPhi{Phi};
      DPhi.bottomRows(T - 1) -= Phi.topRows(T - 1);
      return MatrixXd{DPhi.transpose() * DPhi};
    }()},
    q_c_{VectorXd::Zero(input_param.numCoefficients())}
{
  for (Index i{0}; i < Phi.cols(); ++i)
    if (Phi(0, i) != 0.0)
      phi0_.push_back({static_cast<int>(i), Phi(0, i)});
}

void InputRateCost::declare(QPLayout& layout, FormulationImpl& f)
{
  G_.declare(input_param_, layout, f);
}

void InputRateCost::updateMatrix(const MPCData& d, FormulationImpl& f, QP&)
{
  G_.add(input_param_, d.R_rate, f);
}

void InputRateCost::updateVector(const MPCData& d, FormulationImpl& f, QP&)
{
  // the u_0 - u_prev difference: -Phi_0^T R_rate u_prev
  for (int ch{0}; ch < input_param_.inputDim(); ++ch)
    for (const Phi0Entry& e : phi0_)
      q_c_(input_param_.coefficientIndex(ch, e.i)) =
          -e.value * d.R_rate(ch) * d.u_prev(ch);
  f.addControlLinear(q_c_);
}

// ---- InputBounds ------------------------------------------------------------

// Bounding B-spline control points bounds the sampled inputs (convex hull
// property), and so does bounding the control points of a refined
// representation of the same input curve (after knot insertion). A custom
// basis has no such property, so its sampled inputs are always bounded.
InputBounds::BoundRows
InputBounds::boundRows(const VectorParameterization& input_param,
                       const InputBoundMode mode,
                       const int min_refined_intervals)
{
  const Parameterization& param{input_param.parameterization()};
  const bool bspline{param.type == Parameterization::Type::BSpline};
  BoundRows M;
  if (bspline && mode == InputBoundMode::ControlPoints)
    return M;

  // Refined, degree >= 2: the refined control points the samples depend on,
  // unless they are at least as many as the samples (T); the sampled rows are
  // then exact and fewer. That is always the case from T - 1 intervals on
  // (each is at most one sample step long), so the refinement, whose cost
  // grows with the intervals, is skipped there. Degree 0 and 1 already have
  // exact bounds with few rows, so Refined uses them (the control points for
  // degree 0, the knot samples for degree 1).
  const VectorParameterization::KnotRefinement r{
      bspline && mode == InputBoundMode::Refined && param.degree >= 2
              && min_refined_intervals < param.horizon_steps - 1
          ? input_param.refineKnots(min_refined_intervals)
          : VectorParameterization::KnotRefinement{}};
  if (!r.sampled.empty()
      && r.sampled.size() < std::size_t(param.horizon_steps)) {
    const int num_rows{static_cast<int>(r.sampled.size())};
    M.start.reserve(r.sampled.size());
    M.weights.resize(r.weights.rows(), num_rows);
    for (int row{0}; row < num_rows; ++row) {
      const int j{r.sampled[static_cast<std::size_t>(row)]};
      M.start.push_back(r.start(j));
      M.weights.col(row) = r.weights.col(j);
    }
    M.skip_zeros = true;
    return M;
  }

  // the sampled inputs that make the bound exact (empty for degree 0: the
  // control points are the sampled inputs)
  const std::vector<int> samples{input_param.inputSaturationSamples()};
  const int num_rows{static_cast<int>(samples.size())};
  M.start.reserve(samples.size());
  M.weights.resize(param.band_width, num_rows);
  for (int row{0}; row < num_rows; ++row) {
    const int k{samples[static_cast<std::size_t>(row)]};
    M.start.push_back(param.band_start(k));
    M.weights.col(row) = param.band_weights.col(k);
  }
  return M;
}

InputBounds::InputBounds(const VectorParameterization& input_param,
                         const InputBoundMode mode,
                         const int min_refined_intervals) :
    input_param_{input_param},
    M_{boundRows(input_param, mode, min_refined_intervals)},
    num_bounded_{M_.start.empty()
                     ? input_param.parameterization().num_control_points
                     : static_cast<int>(M_.start.size())}
{}

void InputBounds::declare(QPLayout& layout, FormulationImpl& /*f*/)
{
  constraints_ = layout.addConstraints(input_param_.inputDim() * num_bounded_);
  // The control points come first in every formulation, so these rows do not
  // depend on it
  if (M_.start.empty()) {
    // bound the control points directly (much fewer constraints)
    for (int i{0}; i < constraints_.size; ++i)
      A_.declare(constraints_.offset + i, i, 1.0);
  } else {
    // bound weighted sums of control points (sampled inputs or refined
    // control points), with the same weights for every channel
    const int m{input_param_.inputDim()};
    int row{constraints_.offset};
    for (int r{0}; r < num_bounded_; ++r) {
      for (int i{0}; i < M_.weights.rows(); ++i) {
        const double w{M_.weights(i, r)};
        if (M_.skip_zeros && w == 0.0)
          continue;
        const int col{input_param_.coefficientIndex(
            0, M_.start[static_cast<std::size_t>(r)] + i)};
        for (int ch{0}; ch < m; ++ch)
          A_.declare(row + ch, col + ch, w);
      }
      row += m;
    }
  }
  layout.declareA(A_.entries);
}

void InputBounds::updateMatrix(const MPCData&, FormulationImpl&, QP&)
{
  A_.write();
}

void InputBounds::updateVector(const MPCData& d, FormulationImpl&, QP& qp)
{
  qp.l.segment(constraints_.offset, constraints_.size) =
      d.u_min.replicate(num_bounded_, 1);
  qp.u.segment(constraints_.offset, constraints_.size) =
      d.u_max.replicate(num_bounded_, 1);
}

// ---- InitialSlew ------------------------------------------------------------

void InitialSlew::declare(QPLayout& layout, FormulationImpl& /*f*/)
{
  constraints_ = layout.addConstraints(input_param_.inputDim());
  // the first sampled input u_0
  const Parameterization& param{input_param_.parameterization()};
  const int m{input_param_.inputDim()};
  for (int i{0}; i < param.band_width; ++i) {
    const int col{input_param_.coefficientIndex(0, param.band_start(0) + i)};
    for (int ch{0}; ch < m; ++ch)
      A_.declare(constraints_.offset + ch, col + ch, param.band_weights(i, 0));
  }
  layout.declareA(A_.entries);
}

void InitialSlew::updateMatrix(const MPCData&, FormulationImpl&, QP&)
{
  A_.write();
}

void InitialSlew::updateVector(const MPCData& d, FormulationImpl&, QP& qp)
{
  qp.l.segment(constraints_.offset, constraints_.size) = d.u_prev - d.u0_slew;
  qp.u.segment(constraints_.offset, constraints_.size) = d.u_prev + d.u0_slew;
}

// ---- SlewBounds -------------------------------------------------------------

namespace {

// Whether the control point differences bound the sampled changes exactly:
// always for degree 0 (each change is zero or one difference), and for degree
// 1 when every knot interval [t_i, t_{i+1}] contains a whole sample step
// [k-1, k], over which the change equals the interval's slope (a step across
// knots changes by a convex combination of the slopes it spans, so it adds no
// limit). A zero-length interval (a jump) does not, since its factor 0 would
// forbid the jump.
bool controlPointSlewIsExact(const Parameterization& param)
{
  if (param.type != Parameterization::Type::BSpline || param.degree > 1)
    return false;
  if (param.degree == 0)
    return true;
  constexpr double snap_tol{1e-9}; // round-off from integer knots
  for (int i{1}; i < param.num_control_points; ++i) {
    const double first{std::ceil(param.knots(i) - snap_tol)};
    const double last{std::floor(param.knots(i + 1) + snap_tol)};
    if (first + 1.0 > last)
      return false;
  }
  return true;
}

} // namespace

SlewBounds::SlewBounds(const VectorParameterization& input_param,
                       const SlewBoundMode mode) :
    input_param_{input_param}
{
  const Parameterization& param{input_param.parameterization()};
  const bool control_point_rows{param.type == Parameterization::Type::BSpline
                                && (mode == SlewBoundMode::ControlPoints
                                    || controlPointSlewIsExact(param))};
  if (control_point_rows) {
    // c_i - c_{i-1}. The derivative of a degree-p B-spline has the control
    // points p (c_i - c_{i-1}) / (t_{i+p} - t_i) (knots in samples), so by
    // the convex hull property and the mean value theorem, bounding them by
    // du_max bounds every sampled change. Degree 0 changes by exactly the
    // differences.
    const int p{param.degree};
    const auto num_rows{static_cast<std::size_t>(param.num_control_points - 1)};
    D_.reserve(2 * num_rows);
    factors_.reserve(num_rows);
    for (int i{1}; i < param.num_control_points; ++i) {
      D_.push_back({i - 1, i - 1, -1.0});
      D_.push_back({i - 1, i, 1.0});
      factors_.push_back(p == 0 ? 1.0
                                : (param.knots(i + p) - param.knots(i)) / p);
    }
    return;
  }

  // Construction only: the sampled differences D Phi, k = 1, ..., T-1,
  // omitting rows that are negligible next to the largest (e.g. where a custom
  // basis has decayed), as the input bounds of a custom basis do
  const MatrixXd Phi{param.getBasisMatrix()};
  const Index num_steps{Phi.rows() - 1};
  if (num_steps <= 0)
    return;
  const MatrixXd DPhi{Phi.bottomRows(num_steps) - Phi.topRows(num_steps)};
  const VectorXd norms{DPhi.rowwise().norm()};
  constexpr double prune_tol{1e-9};
  const double keep_above{prune_tol * norms.maxCoeff()};
  int row{0};
  for (Index k{0}; k < num_steps; ++k) {
    if (!(norms(k) > keep_above))
      continue;
    for (Index i{0}; i < DPhi.cols(); ++i)
      if (DPhi(k, i) != 0.0)
        D_.push_back({row, static_cast<int>(i), DPhi(k, i)});
    factors_.push_back(1.0);
    ++row;
  }
}

void SlewBounds::declare(QPLayout& layout, FormulationImpl& /*f*/)
{
  const int m{input_param_.inputDim()};
  constraints_ = layout.addConstraints(m * static_cast<int>(factors_.size()));
  // The control points come first in every formulation, so these rows do not
  // depend on it
  for (const Entry& e : D_)
    for (int ch{0}; ch < m; ++ch)
      A_.declare(constraints_.offset + e.row * m + ch,
                 input_param_.coefficientIndex(ch, e.cp), e.value);
  layout.declareA(A_.entries);
}

void SlewBounds::updateMatrix(const MPCData&, FormulationImpl&, QP&)
{
  A_.write();
}

void SlewBounds::updateVector(const MPCData& d, FormulationImpl&, QP& qp)
{
  const int m{input_param_.inputDim()};
  int row{constraints_.offset};
  for (const double factor : factors_) {
    for (int ch{0}; ch < m; ++ch, ++row) {
      // an infinite limit stays infinite on a factor-0 row (0 * inf is NaN)
      const double du{d.slew_rate(ch)};
      const double bound{std::isinf(du) ? du : factor * du};
      qp.l(row) = -bound;
      qp.u(row) = bound;
    }
  }
}

// ---- SoftConstraints --------------------------------------------------------

void SoftConstraints::declare(QPLayout& layout,
                              const int num_slacks,
                              const int per_side)
{
  assert(num_slacks > 0 && per_side % num_slacks == 0);
  slack_ = layout.addVariables(num_slacks);
  upper_ = layout.addConstraints(per_side);
  lower_ = layout.addConstraints(per_side);
  nonneg_ = layout.addConstraints(num_slacks);
  // the slack columns: -s in the upper block, +s in the lower block, s >= 0
  for (int r{0}; r < per_side; ++r) {
    const int col{slack_.offset + r % num_slacks};
    slack_A_.declare(upper_.offset + r, col, -1.0);
    slack_A_.declare(lower_.offset + r, col, 1.0);
  }
  for (int j{0}; j < num_slacks; ++j)
    slack_A_.declare(nonneg_.offset + j, slack_.offset + j, 1.0);
  layout.declareA(slack_A_.entries);
  minus_inf_.setConstant(num_slacks, -MPCData::inf);
  plus_inf_.setConstant(num_slacks, MPCData::inf);
}

void SoftConstraints::writeSlackBounds(QP& qp) const
{
  qp.l.segment(nonneg_.offset, nonneg_.size).setZero();
  qp.u.segment(nonneg_.offset, nonneg_.size) = plus_inf_;
}

// ---- StateBounds ------------------------------------------------------------

StateBounds::StateBounds(const std::vector<int>& states,
                         const int state_dim,
                         const int horizon_steps,
                         const bool soft) :
    states_{StateRowMap::selection(states, state_dim)},
    T_{horizon_steps},
    is_soft_{soft}
{}

void StateBounds::declare(QPLayout& layout, FormulationImpl& f)
{
  const int num_bounded{states_.rows()};
  if (!is_soft_) {
    constraints_ = layout.addConstraints(num_bounded * T_);
    hard_constraints_ =
        f.declareStateConstraints(layout, constraints_, states_, 1, T_);
    return;
  }
  soft_.declare(layout, num_bounded, num_bounded * T_);
  constraints_ = soft_.constraints();
  upper_constraints_ =
      f.declareStateConstraints(layout, soft_.upper(), states_, 1, T_);
  lower_constraints_ =
      f.declareStateConstraints(layout, soft_.lower(), states_, 1, T_);
}

void StateBounds::updateMatrix(const MPCData&, FormulationImpl& f, QP&)
{
  if (!is_soft_) {
    f.setStateConstraintMatrix(hard_constraints_, states_);
    return;
  }
  f.setStateConstraintMatrix(upper_constraints_, states_);
  f.setStateConstraintMatrix(lower_constraints_, states_);
  soft_.writeMatrix();
}

void StateBounds::updateVector(const MPCData& d, FormulationImpl& f, QP& qp)
{
  if (!is_soft_) {
    f.setStateBounds(hard_constraints_, states_, d.x_min, d.x_max);
    return;
  }
  f.setStateBounds(upper_constraints_, states_, soft_.minusInf(), d.x_max);
  f.setStateBounds(lower_constraints_, states_, d.x_min, soft_.plusInf());
  soft_.writeSlackBounds(qp);
}

// ---- GeneralConstraints -----------------------------------------------------

GeneralConstraints::GeneralConstraints(
    const VectorParameterization& input_param,
    GeneralConstraintData MPCData::* const data,
    const int num_constraints,
    const int state_dim,
    const bool soft) :
    input_param_{input_param},
    data_{data},
    p_{num_constraints},
    T_{input_param.parameterization().horizon_steps},
    is_soft_{soft},
    Hx_{StateRowMap::general(num_constraints, state_dim)},
    Hx0_{num_constraints},
    u0_has_basis_{
        (input_param.parameterization().band_weights.col(0).array() != 0.0)
            .any()}
{}

void GeneralConstraints::declare(QPLayout& layout, FormulationImpl& f)
{
  // the rows Hx x_k (k >= 1) of a block of p T rows from `first`
  const auto declareStateConstraintsFrom{[&](const int first) {
    return f.declareStateConstraints(layout, {first + p_, p_ * (T_ - 1)}, Hx_,
                                     1, T_ - 1);
  }};
  const Parameterization& param{input_param_.parameterization()};
  const int m{input_param_.inputDim()};
  const int blocks{is_soft_ ? 2 : 1};
  Hu_.reserve(
      static_cast<std::size_t>(blocks * T_ * param.band_width * p_ * m));
  if (!is_soft_) {
    constraints_ = layout.addConstraints(p_ * T_);
    state_constraints_ = declareStateConstraintsFrom(constraints_.offset);
    declareInputPart(constraints_.offset);
  } else {
    soft_.declare(layout, p_, p_ * T_);
    constraints_ = soft_.constraints();
    state_constraints_ = declareStateConstraintsFrom(soft_.upper().offset);
    lower_state_constraints_ =
        declareStateConstraintsFrom(soft_.lower().offset);
    declareInputPart(soft_.upper().offset);
    declareInputPart(soft_.lower().offset);
  }
  layout.declareA(Hu_);
}

void GeneralConstraints::declareInputPart(const int qp_row)
{
  const Parameterization& param{input_param_.parameterization()};
  const int m{input_param_.inputDim()};
  for (int k{0}; k < T_; ++k) {
    for (int i{0}; i < param.band_width; ++i) {
      const int col{input_param_.coefficientIndex(0, param.band_start(k) + i)};
      Hu_.declareBlock(qp_row + k * p_, col, p_, m);
    }
  }
}

void GeneralConstraints::updateMatrix(const MPCData& d, FormulationImpl& f, QP&)
{
  const GeneralConstraintData& c{d.*data_};
  Hx_.assign(c.Hx);
  const Eigen::MatrixXd& Hu{c.Hu};
  // k = 0: Hu u_0 only (x_0 is not a QP variable in any formulation). k >= 1:
  // Hx x_k by the formulation, which may assign over the zeroed Hu entries,
  // then Hu u_k added.
  Hu_.setZero();
  f.setStateConstraintMatrix(state_constraints_, Hx_);
  if (is_soft_)
    f.setStateConstraintMatrix(lower_state_constraints_, Hx_);
  const Parameterization& param{input_param_.parameterization()};
  const Index block{Hu.size()};
  Index first{0};
  for (int b{0}; b < (is_soft_ ? 2 : 1); ++b) {
    for (int k{0}; k < T_; ++k) {
      for (int i{0}; i < param.band_width; ++i, first += block)
        Hu_.addBlock(first, param.band_weights(i, k), Hu);
    }
  }
  if (is_soft_)
    soft_.writeMatrix();
}

void GeneralConstraints::setInitialBounds(const MPCData& d,
                                          QP& qp,
                                          const int qp_row,
                                          const bool lower,
                                          const bool upper) const
{
  // k = 0: h - Hx x_0 on Hu u_0. A row without an input part at k = 0 (a zero
  // row of Hu, or u_0 = 0 in the basis) can not change the solution and would
  // only make the QP infeasible when x_0 violates it, so it is left unbounded,
  // as the state limits leave x_0
  const GeneralConstraintData& c{d.*data_};
  for (int i{0}; i < p_; ++i) {
    const bool has_input{u0_has_basis_ && (c.Hu.row(i).array() != 0.0).any()};
    qp.l(qp_row + i) =
        has_input && lower ? c.h_min(i) - Hx0_(i) : -MPCData::inf;
    qp.u(qp_row + i) = has_input && upper ? c.h_max(i) - Hx0_(i) : MPCData::inf;
  }
}

void GeneralConstraints::updateVector(const MPCData& d,
                                      FormulationImpl& f,
                                      QP& qp)
{
  const GeneralConstraintData& c{d.*data_};
  // Hx_ was refreshed by updateMatrix(), which runs first on every change of
  // Hx (ConstraintMatrices is in both parts' dependencies)
  assert(Hx_.matches(c.Hx));
  Hx0_.noalias() = c.Hx * d.x0;
  if (!is_soft_) {
    setInitialBounds(d, qp, constraints_.offset, true, true);
    f.setStateBounds(state_constraints_, Hx_, c.h_min, c.h_max);
    return;
  }
  setInitialBounds(d, qp, soft_.upper().offset, false, true);
  setInitialBounds(d, qp, soft_.lower().offset, true, false);
  f.setStateBounds(state_constraints_, Hx_, soft_.minusInf(), c.h_max);
  f.setStateBounds(lower_state_constraints_, Hx_, c.h_min, soft_.plusInf());
  soft_.writeSlackBounds(qp);
}

// ---- TerminalConstraints ----------------------------------------------------

TerminalConstraints::TerminalConstraints(
    TerminalConstraintData MPCData::* const data,
    const int num_constraints,
    const int state_dim,
    const int horizon_steps,
    const bool soft) :
    data_{data},
    T_{horizon_steps},
    is_soft_{soft},
    Hf_{StateRowMap::general(num_constraints, state_dim)}
{}

void TerminalConstraints::declare(QPLayout& layout, FormulationImpl& f)
{
  const int p{Hf_.rows()};
  if (!is_soft_) {
    constraints_ = layout.addConstraints(p);
    state_constraints_ =
        f.declareStateConstraints(layout, constraints_, Hf_, T_, 1);
    return;
  }
  soft_.declare(layout, p, p);
  constraints_ = soft_.constraints();
  state_constraints_ =
      f.declareStateConstraints(layout, soft_.upper(), Hf_, T_, 1);
  lower_state_constraints_ =
      f.declareStateConstraints(layout, soft_.lower(), Hf_, T_, 1);
}

void TerminalConstraints::updateMatrix(const MPCData& d,
                                       FormulationImpl& f,
                                       QP&)
{
  Hf_.assign((d.*data_).Hf);
  f.setStateConstraintMatrix(state_constraints_, Hf_);
  if (!is_soft_)
    return;
  f.setStateConstraintMatrix(lower_state_constraints_, Hf_);
  soft_.writeMatrix();
}

void TerminalConstraints::updateVector(const MPCData& d,
                                       FormulationImpl& f,
                                       QP& qp)
{
  const TerminalConstraintData& c{d.*data_};
  // refreshed by updateMatrix(), as for the general rows
  assert(Hf_.matches(c.Hf));
  if (!is_soft_) {
    f.setStateBounds(state_constraints_, Hf_, c.hf_min, c.hf_max);
    return;
  }
  f.setStateBounds(state_constraints_, Hf_, soft_.minusInf(), c.hf_max);
  f.setStateBounds(lower_state_constraints_, Hf_, c.hf_min, soft_.plusInf());
  soft_.writeSlackBounds(qp);
}

// ---- SlackPenalty -----------------------------------------------------------

void SlackPenalty::updateMatrix(const MPCData& d, FormulationImpl& f, QP&)
{
  // 1/2 of s^T diag(l2) s
  f.addVariableQuadratic(slack_, d.*l2_);
}

void SlackPenalty::updateVector(const MPCData& d, FormulationImpl& f, QP&)
{
  // 1/2 of l1^T s
  half_l1_.noalias() = 0.5 * (d.*l1_);
  f.addVariableLinear(slack_, half_l1_);
}

} // namespace affine_mpc::detail
