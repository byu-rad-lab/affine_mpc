#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <functional>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "affine_mpc/discretizer.hpp"
#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/osqp_solver.hpp"
#include "affine_mpc/parameterization.hpp"
#include "formulation.hpp" // internal (src/): the condensed state map
#include "qp_builder.hpp"
#include "utils.hpp"

using namespace Eigen;
namespace ampc = affine_mpc;

namespace {

using ampc::Formulation;
using ampc::ModelSparsity;
using ampc::ModelVariation;

// Exposes the model storage, the pending changes, the condensed state map, and
// lets tests overwrite the QP matrices held by the MPC object
class Inspector : public ampc::MPC
{
public:
  using ampc::MPC::MPC;
  const ampc::detail::MPCData& modelData() const { return this->data(); }
  ampc::detail::DataChangeSet pending() const { return this->pendingChanges(); }
  const MatrixXd& S() const { return condensed().S(); }
  const VectorXd& v() const { return condensed().v(); }
  Eigen::Index patternP() const { return this->qp().P_csc.nonZeros(); }
  void assemble(const Ref<const VectorXd>& x0)
  {
    ASSERT_TRUE(this->qpUpdateX0(x0));
  }
  // OSQP keeps its own copy, so solves are unaffected unless the MPC
  // rebuilds the matrices and sends them
  void poisonMatrices()
  {
    auto& qp{const_cast<ampc::detail::QP&>(this->qp())};
    const double nan{std::numeric_limits<double>::quiet_NaN()};
    qp.P.setConstant(nan);
    qp.A.setConstant(nan);
    qp.P_csc.coeffs().setConstant(nan);
    qp.A_csc.coeffs().setConstant(nan);
  }
  bool matricesAreNaN() const
  {
    const ampc::detail::QP& qp{this->qp()};
    if (qp.storage == ampc::detail::QPStorage::Dense)
      return qp.P.array().isNaN().all() && qp.A.array().isNaN().all();
    return qp.P_csc.coeffs().isNaN().all() && qp.A_csc.coeffs().isNaN().all();
  }
  Index numANonzeros() const { return this->qp().A_csc.nonZeros(); }
  // the solution's variables of the named block (e.g. "general_slacks")
  VectorXd variables(const std::string& name) const
  {
    for (const ampc::QPBlock& b : this->getQPVariableBlocks())
      if (b.name == name)
        return this->solution_map_.segment(b.offset, b.size);
    ADD_FAILURE() << "no variable block " << name;
    return {};
  }

private:
  const ampc::detail::CondensedFormulation& condensed() const
  {
    return static_cast<const ampc::detail::CondensedFormulation&>(
        qpBuilder().formulation());
  }
};

// A model trajectory, stacked as the setters take it
struct ModelTrajectory
{
  MatrixXd A, B, W; // n x nT, n x mT, n x T
  MatrixXd Ak(int k) const { return A.middleCols(k * A.rows(), A.rows()); }
  MatrixXd Bk(int k) const
  {
    const Index m{B.cols() / W.cols()};
    return B.middleCols(k * m, m);
  }
  VectorXd wk(int k) const { return W.col(k); }
};

// Every entry differs from step to step (and none is zero)
ModelTrajectory varyingModel(int n, int m, int T, double scale = 1.0)
{
  ModelTrajectory traj{MatrixXd(n, n * T), MatrixXd(n, m * T), MatrixXd(n, T)};
  for (int k{0}; k < T; ++k) {
    for (int i{0}; i < n; ++i) {
      for (int j{0}; j < n; ++j)
        traj.A(i, k * n + j) =
            i == j ? 0.95 + 0.03 * std::cos(0.4 * k + i)
                   : scale * 0.08 * std::sin(1.0 + 0.7 * k + 2 * i + 3 * j);
      for (int j{0}; j < m; ++j)
        traj.B(i, k * m + j) =
            scale * 0.1 * (1.2 + std::cos(0.3 * k + i + 2 * j));
      traj.W(i, k) = scale * 0.02 * std::sin(0.5 * k + i);
    }
  }
  return traj;
}

// The same model at every step
ModelTrajectory
constantModel(const MatrixXd& A, const MatrixXd& B, const VectorXd& w, int T)
{
  return {A.replicate(1, T), B.replicate(1, T), w.replicate(1, T)};
}

ampc::Options withModel(ampc::Options opts, ModelVariation model)
{
  opts.model = model;
  return opts;
}

// Sets the model trajectory with the setters of the variation: the whole
// trajectory, or the offsets per step with the first step's A and B
void setTrajectory(ampc::MPC& mpc, const ModelTrajectory& traj)
{
  if (mpc.getOptions().model == ModelVariation::TimeVarying) {
    mpc.setModelTrajectoryDiscrete(traj.A, traj.B, traj.W);
  } else {
    mpc.setModelDiscrete(traj.Ak(0), traj.Bk(0), traj.wk(0));
    mpc.setModelOffsetTrajectoryDiscrete(traj.W);
  }
}

// The same through the per-step setters
void setTrajectoryPerStep(ampc::MPC& mpc, const ModelTrajectory& traj)
{
  const int T{mpc.getHorizonSteps()};
  if (mpc.getOptions().model == ModelVariation::TimeVarying) {
    for (int k{0}; k < T; ++k)
      mpc.setModelDiscrete(k, traj.Ak(k), traj.Bk(k), traj.wk(k));
  } else {
    mpc.setModelDiscrete(traj.Ak(0), traj.Bk(0), traj.wk(0));
    for (int k{0}; k < T; ++k)
      mpc.setModelOffsetDiscrete(k, traj.wk(k));
  }
}

// The time-varying-offset version of a trajectory: the first step's A and B
ModelTrajectory sharedMatrices(const ModelTrajectory& traj)
{
  const int T{static_cast<int>(traj.W.cols())};
  return {traj.Ak(0).replicate(1, T), traj.Bk(0).replicate(1, T), traj.W};
}

// A dense terminal weight (symmetric positive definite)
MatrixXd denseTerminalWeight(int n, double scale = 1.0)
{
  const MatrixXd L{
      MatrixXd::Identity(n, n)
      + 0.3 * MatrixXd::Ones(n, n).triangularView<Lower>().toDenseMatrix()};
  return scale * L * L.transpose();
}

// Everything but the model, with distinct values so mismatched rows show up.
// With soft terminal constraints (every_soft), the terminal weight is dense, so
// the option sets cover both a diagonal and a dense Q_f.
void configure(ampc::MPC& mpc, double scale = 1.0)
{
  const ampc::Options& opts{mpc.getOptions()};
  const int n{mpc.getStateDim()}, m{mpc.getInputDim()};
  const int T{mpc.getHorizonSteps()}, nc{mpc.getNumControlPoints()};
  mpc.setInputLimits(-scale * VectorXd::LinSpaced(m, 1.0, 2.0),
                     scale * VectorXd::LinSpaced(m, 1.5, 2.5));
  mpc.setStateWeights(scale * VectorXd::LinSpaced(n, 1.0, 2.0),
                      scale * VectorXd::LinSpaced(n, 3.0, 4.0));
  mpc.setReferenceStateTrajectory(scale * VectorXd::LinSpaced(n * T, 0.5, 1.5));
  if (opts.input_cost != ampc::InputCostMode::Off)
    mpc.setInputWeights(scale * VectorXd::LinSpaced(m, 0.1, 0.2));
  if (opts.input_cost == ampc::InputCostMode::ControlPoints)
    mpc.setReferenceInputControlPoints(
        scale * VectorXd::LinSpaced(m * nc, -0.3, 0.3));
  if (opts.input_cost == ampc::InputCostMode::Trajectory)
    mpc.setReferenceInputTrajectory(scale
                                    * VectorXd::LinSpaced(m * T, -0.3, 0.3));
  if (opts.input_rate_cost != ampc::InputRateCostMode::Off)
    mpc.setInputRateWeights(scale * VectorXd::LinSpaced(m, 0.2, 0.3));
  if (opts.slew_initial_input) {
    mpc.setSlewRateInitial(scale * VectorXd::LinSpaced(m, 0.4, 0.6));
    mpc.setPreviousInput(scale * VectorXd::LinSpaced(m, 0.1, 0.2));
  }
  if (opts.slew_bounds != ampc::SlewBoundMode::Off)
    mpc.setSlewRate(scale * VectorXd::LinSpaced(m, 0.3, 0.5));
  if (opts.state_bounds != ampc::StateBoundMode::Off) {
    const auto b{static_cast<Index>(mpc.getBoundedStates().size())};
    mpc.setStateLimits(-scale * VectorXd::LinSpaced(b, 1.0, 1.5),
                       scale * VectorXd::LinSpaced(b, 1.2, 1.8));
  }
  if (opts.state_bounds == ampc::StateBoundMode::Soft) {
    const auto b{static_cast<Index>(mpc.getBoundedStates().size())};
    mpc.setStateBoundPenalties(VectorXd::Constant(b, 10.0 * scale),
                               VectorXd::Constant(b, 100.0 * scale));
  }
  if (opts.num_general_constraints_hard > 0) {
    const int p{opts.num_general_constraints_hard};
    MatrixXd Hx{MatrixXd::Zero(p, n)}, Hu{MatrixXd::Zero(p, m)};
    Hx(0, 0) = scale;
    Hx(0, n - 1) = 0.5;
    Hu(0, 0) = 0.2 * scale;
    mpc.setGeneralConstraintsHard(Hx, Hu, VectorXd::Constant(p, -3.0 * scale),
                                  VectorXd::Constant(p, 2.0 * scale));
  }
  if (opts.num_general_constraints_soft > 0) {
    // tight enough to be active, so the slacks enter the solution
    const int p{opts.num_general_constraints_soft};
    MatrixXd Hx{MatrixXd::Zero(p, n)}, Hu{MatrixXd::Zero(p, m)};
    Hx(0, 1) = scale;
    Hx(0, 0) = -0.3;
    Hu(0, m - 1) = 0.4 * scale;
    mpc.setGeneralConstraintsSoft(Hx, Hu, VectorXd::Constant(p, -0.05 * scale),
                                  VectorXd::Constant(p, 0.05 * scale));
    mpc.setGeneralConstraintPenalties(VectorXd::Constant(p, 2.0 * scale),
                                      VectorXd::Constant(p, 50.0 * scale));
  }
  if (opts.num_terminal_constraints_hard > 0) {
    const int p{opts.num_terminal_constraints_hard};
    MatrixXd Hf{MatrixXd::Zero(p, n)};
    Hf(0, 0) = 1.0;
    Hf(0, 1) = 0.5 * scale;
    mpc.setTerminalConstraintsHard(Hf, VectorXd::Constant(p, -2.0 * scale),
                                   VectorXd::Constant(p, 2.5 * scale));
  }
  if (opts.num_terminal_constraints_soft > 0) {
    const int p{opts.num_terminal_constraints_soft};
    MatrixXd Hf{MatrixXd::Zero(p, n)};
    Hf(0, n - 1) = 1.0;
    Hf(0, 0) = -0.5 * scale;
    mpc.setTerminalConstraintsSoft(Hf, VectorXd::Constant(p, 0.8 * scale),
                                   VectorXd::Constant(p, 1.0 * scale));
    mpc.setTerminalConstraintPenalties(VectorXd::Constant(p, 3.0 * scale),
                                       VectorXd::Constant(p, 40.0 * scale));
    mpc.setStateWeightsTerminal(denseTerminalWeight(n, scale));
  }
}

ampc::OSQPSettings tightSettings()
{
  ampc::OSQPSettings settings{ampc::OSQPSolver::getRecommendedSettings()};
  settings.eps_abs = settings.eps_rel = 1e-10;
  settings.max_iter = 100000;
  return settings;
}

VectorXd controlPoints(const ampc::MPC& mpc)
{
  VectorXd c{mpc.getInputDim() * mpc.getNumControlPoints()};
  mpc.getInputControlPoints(c);
  return c;
}

// A time-varying model runs other code than the time-invariant one (e.g. a
// matrix-vector kernel instead of an inlined product), so the two agree to
// round-off, with last bits that depend on the compiler and on whether it
// contracts products into fused multiply-adds
constexpr double round_off{1e-12};
// The solutions of QPs that agree to round-off (solved to 1e-10)
constexpr double solution_tol{1e-9};

void expectSameQP(const ampc::QuadraticProgram& a,
                  const ampc::QuadraticProgram& b,
                  const double tol = 0.0)
{
  EXPECT_TRUE(expectEigenNear(MatrixXd{a.P}, MatrixXd{b.P}, tol)) << "P";
  EXPECT_TRUE(expectEigenNear(MatrixXd{a.A}, MatrixXd{b.A}, tol)) << "A";
  EXPECT_TRUE(expectEigenNear(a.q, b.q, tol)) << "q";
  EXPECT_TRUE(expectEigenNear(a.l, b.l, tol)) << "l";
  EXPECT_TRUE(expectEigenNear(a.u, b.u, tol)) << "u";
}

// Throws std::logic_error that is not a std::invalid_argument (a mode error,
// not a bad argument)
void expectModeError(const std::function<void()>& fn, const char* what)
{
  SCOPED_TRACE(what);
  try {
    fn();
    ADD_FAILURE() << "Expected std::logic_error";
  } catch (const std::invalid_argument& e) {
    ADD_FAILURE() << "Expected a mode error, got std::invalid_argument: "
                  << e.what();
  } catch (const std::logic_error& e) {
    EXPECT_NE(std::string{e.what()}.find("Options::model"), std::string::npos)
        << e.what();
  }
}

const ampc::Options every_feature{
    .input_cost = ampc::InputCostMode::ControlPoints,
    .input_rate_cost = ampc::InputRateCostMode::Trajectory,
    .slew_initial_input = true,
    .slew_bounds = ampc::SlewBoundMode::ControlPoints,
    .state_bounds = ampc::StateBoundMode::Hard,
    .bounded_states = {0},
    .num_general_constraints_hard = 1,
    .num_terminal_constraints_hard = 1};

// The soft constraints: soft state bounds, general constraints, and terminal
// constraints, each with slacks after the formulation's variables
const ampc::Options every_soft{.input_cost = ampc::InputCostMode::Trajectory,
                               .state_bounds = ampc::StateBoundMode::Soft,
                               .bounded_states = {0},
                               .num_general_constraints_hard = 1,
                               .num_general_constraints_soft = 1,
                               .num_terminal_constraints_soft = 1};

} // namespace

// ---- storage and setters ---------------------------------------------------

// Only the varying modes allocate per-step storage, at construction
TEST(TimeVaryingModelTester, givenModelVariation_AllocatesPerStepStorageOnce)
{
  const int n{3}, m{2}, T{7};
  const auto param{ampc::Parameterization::bspline(T, 2, 4)};
  Inspector ti{n, m, param};
  Inspector offset{n, m, param, {.model = ModelVariation::TimeVaryingOffset}};
  Inspector varying{n, m, param, {.model = ModelVariation::TimeVarying}};
  EXPECT_EQ(ti.getOptions().model, ModelVariation::TimeInvariant);
  for (const auto& [mpc, A_cols, B_cols, w_size] :
       {std::tuple{&ti, n, m, n}, std::tuple{&offset, n, m, n * T},
        std::tuple{&varying, n * T, m * T, n * T}}) {
    SCOPED_TRACE(::testing::Message() << mpc->getOptions().model);
    EXPECT_EQ(mpc->modelData().Ad.rows(), n);
    EXPECT_EQ(mpc->modelData().Ad.cols(), A_cols);
    EXPECT_EQ(mpc->modelData().Bd.rows(), n);
    EXPECT_EQ(mpc->modelData().Bd.cols(), B_cols);
    EXPECT_EQ(mpc->modelData().wd.size(), w_size);
  }
}

TEST(TimeVaryingModelTester, givenPerStepAndTrajectorySetters_StoreEveryStep)
{
  const int n{3}, m{2}, T{6};
  const auto param{ampc::Parameterization::bspline(T, 1, 4)};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  MatrixXd A{n, n}, B{n, m};
  VectorXd w{n};
  for (const bool per_step : {false, true}) {
    SCOPED_TRACE(per_step ? "per step" : "trajectory");
    ampc::MPC varying{n, m, param, {.model = ModelVariation::TimeVarying}};
    ampc::MPC offset{n, m, param, {.model = ModelVariation::TimeVaryingOffset}};
    for (ampc::MPC* mpc : {&varying, &offset}) {
      if (per_step)
        setTrajectoryPerStep(*mpc, traj);
      else
        setTrajectory(*mpc, traj);
    }
    for (int k{0}; k < T; ++k) {
      varying.getModelDiscrete(k, A, B, w);
      EXPECT_TRUE(expectEigenNear(A, traj.Ak(k), 0.0));
      EXPECT_TRUE(expectEigenNear(B, traj.Bk(k), 0.0));
      EXPECT_TRUE(expectEigenNear(w, traj.wk(k), 0.0));
      offset.getModelDiscrete(k, A, B, w);
      EXPECT_TRUE(expectEigenNear(A, traj.Ak(0), 0.0));
      EXPECT_TRUE(expectEigenNear(B, traj.Bk(0), 0.0));
      EXPECT_TRUE(expectEigenNear(w, traj.wk(k), 0.0));
    }
  }
}

// The setters without a step index set the same model at every step
TEST(TimeVaryingModelTester, givenSharedSetters_SetEveryStep)
{
  const int n{2}, m{1}, T{5};
  const auto param{ampc::Parameterization::linearInterp(T, 3)};
  const Matrix2d Ac{{0.0, 1.0}, {-0.6, -0.1}};
  const Vector2d Bc{0.0, 0.2}, wc{0.1, -0.3};
  ampc::Discretizer discretizer{n, m};
  MatrixXd Ad{n, n}, Bd{n, m};
  VectorXd wd{n}, wd2{n};
  discretizer.discretize(Ac, Bc, wc, 0.1, Ad, Bd, wd);
  discretizer.discretizeOffset(2.0 * wc, wd2);

  for (const ModelVariation model :
       {ModelVariation::TimeInvariant, ModelVariation::TimeVaryingOffset,
        ModelVariation::TimeVarying}) {
    SCOPED_TRACE(::testing::Message() << model);
    ampc::MPC mpc{n, m, param, {.model = model}};
    MatrixXd A{n, n}, B{n, m};
    VectorXd w{n};
    const auto expectEveryStep{[&](const VectorXd& w_expected) {
      for (int k{0}; k < T; ++k) {
        mpc.getModelDiscrete(k, A, B, w);
        EXPECT_TRUE(expectEigenNear(A, Ad, 0.0));
        EXPECT_TRUE(expectEigenNear(B, Bd, 0.0));
        EXPECT_TRUE(expectEigenNear(w, w_expected, 0.0));
      }
    }};
    mpc.setModelContinuous2Discrete(Ac, Bc, wc, 0.1);
    expectEveryStep(wd);
    mpc.setModelOffsetDiscrete(wd2);
    expectEveryStep(wd2);
    mpc.setModelDiscrete(Ad, Bd, wd);
    expectEveryStep(wd);
    if (model != ModelVariation::TimeVarying) {
      mpc.setModelContinuous2Discrete(Ac, Bc, wc, 0.1);
      mpc.setModelOffsetContinuous2Discrete(2.0 * wc);
      expectEveryStep(wd2);
    }
  }
}

TEST(TimeVaryingModelTester, givenContinuousSetters_DiscretizeEachStep)
{
  const int n{3}, m{2}, T{5};
  const auto param{ampc::Parameterization::bspline(T, 2, 4)};
  // continuous models that differ per step (the discrete trajectory's values
  // serve as continuous ones)
  const ModelTrajectory cont{varyingModel(n, m, T)};
  const double dt{0.05};
  ampc::Discretizer discretizer{n, m};
  MatrixXd Ad{n, n}, Bd{n, m}, A{n, n}, B{n, m};
  VectorXd wd{n}, w{n};

  ampc::MPC trajectory{n, m, param, {.model = ModelVariation::TimeVarying}};
  ampc::MPC per_step{n, m, param, {.model = ModelVariation::TimeVarying}};
  trajectory.setModelTrajectoryContinuous2Discrete(cont.A, cont.B, cont.W, dt);
  for (int k{0}; k < T; ++k)
    per_step.setModelContinuous2Discrete(k, cont.Ak(k), cont.Bk(k), cont.wk(k),
                                         dt);
  for (int k{0}; k < T; ++k) {
    discretizer.discretize(cont.Ak(k), cont.Bk(k), cont.wk(k), dt, Ad, Bd, wd);
    for (ampc::MPC* mpc : {&trajectory, &per_step}) {
      mpc->getModelDiscrete(k, A, B, w);
      EXPECT_TRUE(expectEigenNear(A, Ad, 0.0));
      EXPECT_TRUE(expectEigenNear(B, Bd, 0.0));
      EXPECT_TRUE(expectEigenNear(w, wd, 0.0));
    }
  }

  // a time-varying offset reuses the shared discretization: w_k = G wc_k
  ampc::MPC offset{n, m, param, {.model = ModelVariation::TimeVaryingOffset}};
  offset.setModelContinuous2Discrete(cont.Ak(0), cont.Bk(0), cont.wk(0), dt);
  discretizer.discretize(cont.Ak(0), cont.Bk(0), cont.wk(0), dt, Ad, Bd, wd);
  offset.setModelOffsetTrajectoryContinuous2Discrete(cont.W);
  for (int k{0}; k < T; ++k) {
    discretizer.discretizeOffset(cont.wk(k), wd);
    offset.getModelDiscrete(k, A, B, w);
    EXPECT_TRUE(expectEigenNear(w, wd, 0.0));
  }
  offset.setModelOffsetContinuous2Discrete(2, 3.0 * cont.wk(0));
  discretizer.discretizeOffset(3.0 * cont.wk(0), wd);
  offset.getModelDiscrete(2, A, B, w);
  EXPECT_TRUE(expectEigenNear(w, wd, 0.0));
}

TEST(TimeVaryingModelTester, givenStep_PropagatesThatStepsModel)
{
  const int n{3}, m{2}, T{6};
  const auto param{ampc::Parameterization::bspline(T, 2, 4)};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  const Vector3d x{0.3, -0.2, 0.1};
  const Vector2d u{0.5, -1.0};
  VectorXd x_next{n};
  for (const ModelVariation model :
       {ModelVariation::TimeVaryingOffset, ModelVariation::TimeVarying}) {
    SCOPED_TRACE(::testing::Message() << model);
    ampc::MPC mpc{n, m, param, {.model = model}};
    const ModelTrajectory expected{
        model == ModelVariation::TimeVarying ? traj : sharedMatrices(traj)};
    EXPECT_THROW(mpc.propagateModel(0, x, u, x_next), std::logic_error);
    setTrajectory(mpc, traj);
    for (int k{0}; k < T; ++k) {
      mpc.propagateModel(k, x, u, x_next);
      const VectorXd x_expected{expected.Ak(k) * x + expected.Bk(k) * u
                                + expected.wk(k)};
      EXPECT_TRUE(expectEigenNear(x_next, x_expected, 1e-15));
    }
    // without a step: step 0
    VectorXd x0_next{n};
    mpc.propagateModel(x, u, x0_next);
    mpc.propagateModel(0, x, u, x_next);
    EXPECT_TRUE(expectEigenNear(x0_next, x_next, 0.0));
    // x_next may alias x
    VectorXd x_alias{x};
    mpc.propagateModel(T - 1, x_alias, u, x_alias);
    mpc.propagateModel(T - 1, x, u, x_next);
    EXPECT_TRUE(expectEigenNear(x_alias, x_next, 0.0));
  }

  // a time-invariant model is the same at every step
  ampc::MPC ti{n, m, param};
  ti.setModelDiscrete(traj.Ak(0), traj.Bk(0), traj.wk(0));
  VectorXd x_ti{n};
  ti.propagateModel(x, u, x_ti);
  ti.propagateModel(T - 1, x, u, x_next);
  EXPECT_TRUE(expectEigenNear(x_ti, x_next, 0.0));
}

TEST(TimeVaryingModelTester, givenWrongModelVariation_PerStepSettersThrow)
{
  const int n{2}, m{1}, T{5};
  const auto param{ampc::Parameterization::linearInterp(T, 3)};
  const Matrix2d A{{1.0, 0.1}, {0.0, 1.0}};
  const Vector2d B{0.0, 0.1}, w{0.0, 0.0};
  const MatrixXd A_traj{A.replicate(1, T)}, B_traj{B.replicate(1, T)};
  const MatrixXd w_traj{MatrixXd::Zero(n, T)};

  ampc::MPC ti{n, m, param};
  ampc::MPC offset{n, m, param, {.model = ModelVariation::TimeVaryingOffset}};
  ampc::MPC varying{n, m, param, {.model = ModelVariation::TimeVarying}};
  for (ampc::MPC* mpc : {&ti, &offset, &varying})
    mpc->setModelContinuous2Discrete(A, B, w, 0.1);

  // model matrices per step: TimeVarying only
  for (ampc::MPC* mpc : {&ti, &offset}) {
    SCOPED_TRACE(::testing::Message() << mpc->getOptions().model);
    expectModeError([&] { mpc->setModelDiscrete(0, A, B, w); },
                    "setModelDiscrete(k)");
    expectModeError([&] { mpc->setModelContinuous2Discrete(0, A, B, w, 0.1); },
                    "setModelContinuous2Discrete(k)");
    expectModeError(
        [&] { mpc->setModelTrajectoryDiscrete(A_traj, B_traj, w_traj); },
        "setModelTrajectoryDiscrete");
    expectModeError(
        [&] {
          mpc->setModelTrajectoryContinuous2Discrete(A_traj, B_traj, w_traj,
                                                     0.1);
        },
        "setModelTrajectoryContinuous2Discrete");
  }
  // offsets per step: both varying modes
  expectModeError([&] { ti.setModelOffsetDiscrete(0, w); },
                  "setModelOffsetDiscrete(k)");
  expectModeError([&] { ti.setModelOffsetTrajectoryDiscrete(w_traj); },
                  "setModelOffsetTrajectoryDiscrete");
  // continuous offsets per step: TimeVaryingOffset only (it shares G)
  for (ampc::MPC* mpc : {&ti, &varying}) {
    SCOPED_TRACE(::testing::Message() << mpc->getOptions().model);
    expectModeError([&] { mpc->setModelOffsetContinuous2Discrete(0, w); },
                    "setModelOffsetContinuous2Discrete(k)");
    expectModeError(
        [&] { mpc->setModelOffsetTrajectoryContinuous2Discrete(w_traj); },
        "setModelOffsetTrajectoryContinuous2Discrete");
  }
  // the shared continuous offset needs one discretization for every step
  expectModeError([&] { varying.setModelOffsetContinuous2Discrete(w); },
                  "setModelOffsetContinuous2Discrete");

  // the allowed calls
  EXPECT_NO_THROW(varying.setModelDiscrete(0, A, B, w));
  EXPECT_NO_THROW(varying.setModelOffsetDiscrete(1, w));
  EXPECT_NO_THROW(varying.setModelOffsetTrajectoryDiscrete(w_traj));
  EXPECT_NO_THROW(offset.setModelOffsetDiscrete(1, w));
  EXPECT_NO_THROW(offset.setModelOffsetTrajectoryDiscrete(w_traj));
  EXPECT_NO_THROW(offset.setModelOffsetContinuous2Discrete(1, w));
  EXPECT_NO_THROW(offset.setModelOffsetTrajectoryContinuous2Discrete(w_traj));
  EXPECT_NO_THROW(offset.setModelOffsetContinuous2Discrete(w));
  EXPECT_NO_THROW(ti.setModelOffsetContinuous2Discrete(w));
}

TEST(TimeVaryingModelTester, givenInvalidStepOrShape_Throws)
{
  const int n{2}, m{1}, T{5};
  const auto param{ampc::Parameterization::linearInterp(T, 3)};
  const Matrix2d A{{1.0, 0.1}, {0.0, 1.0}};
  const Vector2d B{0.0, 0.1}, w{0.0, 0.0};
  const MatrixXd A_traj{A.replicate(1, T)}, B_traj{B.replicate(1, T)};
  const MatrixXd w_traj{MatrixXd::Zero(n, T)};
  ampc::MPC varying{n, m, param, {.model = ModelVariation::TimeVarying}};
  ampc::MPC offset{n, m, param, {.model = ModelVariation::TimeVaryingOffset}};

  // the offset setters need the model
  EXPECT_THROW(varying.setModelOffsetDiscrete(0, w), std::logic_error);
  EXPECT_THROW(varying.setModelOffsetTrajectoryDiscrete(w_traj),
               std::logic_error);
  // ... and the continuous ones its discretization
  offset.setModelDiscrete(A, B, w);
  expectLogicErrorWithMessage(
      [&] { offset.setModelOffsetContinuous2Discrete(0, w); },
      "setModelContinuous2Discrete()");
  expectLogicErrorWithMessage(
      [&] { offset.setModelOffsetTrajectoryContinuous2Discrete(w_traj); },
      "setModelContinuous2Discrete()");
  offset.setModelContinuous2Discrete(A, B, w, 0.1);

  for (const int k : {-1, T}) {
    SCOPED_TRACE(k);
    expectInvalidArgumentWithMessage(
        [&] { varying.setModelDiscrete(k, A, B, w); }, "k must be in");
    expectInvalidArgumentWithMessage(
        [&] { varying.setModelContinuous2Discrete(k, A, B, w, 0.1); },
        "k must be in");
    expectInvalidArgumentWithMessage(
        [&] { offset.setModelOffsetDiscrete(k, w); }, "k must be in");
    expectInvalidArgumentWithMessage(
        [&] { offset.setModelOffsetContinuous2Discrete(k, w); },
        "k must be in");
    VectorXd x_next{n};
    expectInvalidArgumentWithMessage(
        [&] { offset.propagateModel(k, w, VectorXd::Zero(m), x_next); },
        "k must be in");
    MatrixXd Ad{n, n}, Bd{n, m};
    VectorXd wd{n};
    expectInvalidArgumentWithMessage(
        [&] { offset.getModelDiscrete(k, Ad, Bd, wd); }, "k must be in");
  }

  const MatrixXd A3{MatrixXd::Identity(3, 3)};
  expectInvalidArgumentWithMessage(
      [&] { varying.setModelDiscrete(0, A3, B, w); }, "Ad must be 2x2");
  expectInvalidArgumentWithMessage(
      [&] { varying.setModelDiscrete(0, A, B, Vector3d::Zero()); },
      "wd must have size 2");
  expectInvalidArgumentWithMessage(
      [&] { varying.setModelTrajectoryDiscrete(A, B_traj, w_traj); },
      "Ad_traj must be 2x10");
  expectInvalidArgumentWithMessage(
      [&] { varying.setModelTrajectoryDiscrete(A_traj, B, w_traj); },
      "Bd_traj must be 2x5");
  expectInvalidArgumentWithMessage(
      [&] {
        varying.setModelTrajectoryDiscrete(A_traj, B_traj, w_traj.leftCols(4));
      },
      "wd_traj must be 10x1 or 2x5");
  expectInvalidArgumentWithMessage(
      [&] {
        varying.setModelTrajectoryContinuous2Discrete(A_traj, B_traj, w_traj,
                                                      -0.1);
      },
      "dt must be positive");
  expectInvalidArgumentWithMessage(
      [&] { offset.setModelOffsetTrajectoryDiscrete(w_traj.transpose()); },
      "wd_traj must be 10x1 or 2x5");
  expectInvalidArgumentWithMessage(
      [&] {
        offset.setModelOffsetTrajectoryContinuous2Discrete(w_traj.leftCols(2));
      },
      "wc_traj must be 10x1 or 2x5");
  MatrixXd Ad{n, n}, Bd{n, m + 1};
  VectorXd wd{n};
  expectInvalidArgumentWithMessage(
      [&] { offset.getModelDiscrete(0, Ad, Bd, wd); }, "Bd must be 2x1");
}

// ---- the QP ----------------------------------------------------------------

// A time-varying model or offset with the same model at every step gives the
// QP and the solutions of the time-invariant model, however it is set
TEST(TimeVaryingModelTester, givenIdenticalSteps_MatchesTimeInvariant)
{
  const int n{3}, m{2}, T{12};
  const ModelTrajectory base{varyingModel(n, m, T)};
  const MatrixXd A{base.Ak(3)}, B{base.Bk(3)};
  const VectorXd w{base.wk(3)};
  const ModelTrajectory same{constantModel(A, B, w, T)};
  const Vector3d x0{0.3, -0.1, 0.2};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};

  using Setter = std::function<void(ampc::MPC&, double)>;
  const std::vector<std::pair<const char*, Setter>> setters{
      {"shared", [&](ampc::MPC& mpc,
                     double s) { mpc.setModelDiscrete(A, s * B, s * w); }},
      {"trajectory",
       [&](ampc::MPC& mpc, double s) {
         setTrajectory(mpc, {same.A, s * same.B, s * same.W});
       }},
      {"perStep",
       [&](ampc::MPC& mpc, double s) {
         setTrajectoryPerStep(mpc, {same.A, s * same.B, s * same.W});
       }},
  };

  for (const Formulation f : {Formulation::Condensed, Formulation::Sparse})
    for (const ampc::Options& opts :
         {ampc::Options{}, every_feature, every_soft})
      for (const ModelVariation model :
           {ModelVariation::TimeVaryingOffset, ModelVariation::TimeVarying})
        for (const auto& [name, set] : setters) {
          SCOPED_TRACE(::testing::Message()
                       << f << " " << model << " " << name << " " << opts);
          ampc::MPC ti{n, m, param, opts, f};
          ampc::MPC tv{n, m, param, withModel(opts, model), f};
          ti.setModelDiscrete(A, B, w);
          set(tv, 1.0);
          for (ampc::MPC* mpc : {&ti, &tv})
            configure(*mpc);
          ASSERT_TRUE(ti.initializeSolver());
          ASSERT_TRUE(tv.initializeSolver());

          ampc::QuadraticProgram qp_ti, qp_tv;
          for (const double s : {1.0, 1.3}) {
            if (s != 1.0) {
              ti.setModelDiscrete(A, s * B, s * w);
              set(tv, s);
            }
            ASSERT_EQ(ti.solve(x0), ampc::SolveStatus::Success);
            ASSERT_EQ(tv.solve(x0), ampc::SolveStatus::Success);
            EXPECT_TRUE(expectEigenNear(controlPoints(tv), controlPoints(ti),
                                        solution_tol));
            ti.assembleQP(x0, qp_ti);
            tv.assembleQP(x0, qp_tv);
            expectSameQP(qp_tv, qp_ti, round_off);
          }
        }

  // the continuous setters
  const Matrix3d Ac{A - Matrix3d::Identity()};
  for (const Formulation f : {Formulation::Condensed, Formulation::Sparse}) {
    SCOPED_TRACE(::testing::Message() << f);
    ampc::MPC ti{n, m, param, every_feature, f};
    ampc::MPC shared{n, m, param,
                     withModel(every_feature, ModelVariation::TimeVarying), f};
    ampc::MPC traj{n, m, param,
                   withModel(every_feature, ModelVariation::TimeVarying), f};
    ti.setModelContinuous2Discrete(Ac, B, w, 0.1);
    shared.setModelContinuous2Discrete(Ac, B, w, 0.1);
    traj.setModelTrajectoryContinuous2Discrete(
        Ac.replicate(1, T), B.replicate(1, T), w.replicate(1, T), 0.1);
    ampc::QuadraticProgram qp_ti, qp;
    for (ampc::MPC* mpc : {&ti, &shared, &traj}) {
      configure(*mpc);
      ASSERT_TRUE(mpc->initializeSolver());
      ASSERT_EQ(mpc->solve(x0), ampc::SolveStatus::Success);
    }
    ti.assembleQP(x0, qp_ti);
    for (ampc::MPC* mpc : {&shared, &traj}) {
      mpc->assembleQP(x0, qp);
      expectSameQP(qp, qp_ti, round_off);
      EXPECT_TRUE(expectEigenNear(controlPoints(*mpc), controlPoints(ti),
                                  solution_tol));
    }
  }
}

// The condensed state map x = S c + v against one built by propagating every
// step's model: column j of S is the response to control point j alone (from
// x0 = 0 without offsets), and v the response to x0 and the offsets alone
TEST(TimeVaryingModelTester, givenVaryingModel_CondensedSAndVMatchPropagation)
{
  const int n{3}, m{2}, T{10};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  const Vector3d x0{0.3, -0.1, 0.2};
  for (const ampc::Parameterization& param :
       {ampc::Parameterization::bspline(T, 2, 5),
        ampc::Parameterization::moveBlocking(T, 4, 1.3),
        ampc::Parameterization::fromBasis(T, laguerreBasis(T, 4, 0.6))})
    for (const ModelVariation model :
         {ModelVariation::TimeVaryingOffset, ModelVariation::TimeVarying}) {
      SCOPED_TRACE(::testing::Message() << model << " " << param);
      Inspector mpc{n, m, param, {.model = model}};
      setTrajectory(mpc, traj);
      configure(mpc);
      mpc.assemble(x0);
      const ModelTrajectory used{
          model == ModelVariation::TimeVarying ? traj : sharedMatrices(traj)};

      const int nz{m * param.num_control_points};
      const auto propagate{[&](const VectorXd& z, const VectorXd& x_init,
                               bool offsets) {
        const VectorXd u{param.evaluate(m, z)};
        VectorXd x_traj{n * T}, x{x_init};
        for (int k{0}; k < T; ++k) {
          VectorXd x_next{used.Ak(k) * x + used.Bk(k) * u.segment(k * m, m)};
          if (offsets)
            x_next += used.wk(k);
          x = x_next;
          x_traj.segment(k * n, n) = x;
        }
        return x_traj;
      }};
      MatrixXd S{n * T, nz};
      for (int j{0}; j < nz; ++j)
        S.col(j) = propagate(VectorXd::Unit(nz, j), VectorXd::Zero(n), false);
      const VectorXd v{propagate(VectorXd::Zero(nz), x0, true)};
      EXPECT_TRUE(expectEigenNear(mpc.S(), S, 1e-14));
      EXPECT_TRUE(expectEigenNear(mpc.v(), v, 1e-14));
    }
}

// Checks that the condensed and sparse formulations define the same QP, as in
// the consistency tests, propagating each step's model: for random control
// points z and y = [z; x(z)], the costs differ by a constant, the sparse model
// rows hold, and the other rows have the same margins to their bounds
void expectSameQPPerStep(ampc::MPC& condensed,
                         ampc::MPC& sparse,
                         const ampc::Parameterization& param,
                         const VectorXd& x0)
{
  ampc::QuadraticProgram qc, qs;
  condensed.assembleQP(x0, qc);
  sparse.assembleQP(x0, qs);
  const MatrixXd Pc{qc.P}, Ps{qs.P}, Ac{qc.A}, As{qs.A};
  const int n{static_cast<int>(x0.size())};
  const int nz{static_cast<int>(qc.q.size())};
  const int m{condensed.getInputDim()};
  // the control points, then any slacks (after the states in the sparse QP)
  const int nc{m * param.num_control_points};
  const int num_slacks{nz - nc};
  const int T{param.horizon_steps};
  const int num_model_rows{n * T};
  const double tol{1e-9};
  ASSERT_EQ(As.rows(), num_model_rows + Ac.rows());

  std::srand(1);
  double cost_offset{0.0};
  for (int trial{0}; trial < 4; ++trial) {
    const VectorXd z{2.0 * VectorXd::Random(nz)};
    const VectorXd u_traj{param.evaluate(m, z.head(nc))};
    VectorXd y{nz + num_model_rows}, x{x0};
    y.head(nc) = z.head(nc);
    y.tail(num_slacks) = z.tail(num_slacks);
    for (int k{0}; k < T; ++k) {
      condensed.propagateModel(k, x, u_traj.segment(k * m, m), x);
      y.segment(nc + k * n, n) = x;
    }
    const double cost_c{0.5 * z.dot(Pc * z) + qc.q.dot(z)};
    const double cost_s{0.5 * y.dot(Ps * y) + qs.q.dot(y)};
    if (trial == 0)
      cost_offset = cost_c - cost_s;
    else
      EXPECT_NEAR(cost_c - cost_s, cost_offset, tol * (1.0 + std::abs(cost_c)));

    const VectorXd Ay{As * y}, Az{Ac * z};
    const int shared{static_cast<int>(Az.size())};
    expectEigenNear(Ay.head(num_model_rows), qs.l.head(num_model_rows), tol);
    expectEigenNear(qs.u.head(num_model_rows), qs.l.head(num_model_rows), 0.0);
    expectEigenNear(VectorXd{Az - qc.l},
                    VectorXd{Ay.tail(shared) - qs.l.tail(shared)}, tol);
    expectEigenNear(VectorXd{qc.u - Az},
                    VectorXd{qs.u.tail(shared) - Ay.tail(shared)}, tol);
  }
}

TEST(TimeVaryingModelTester, givenVaryingModel_CondensedAndSparseQPsMatch)
{
  const int T{10}, nc{5};
  using IC = ampc::InputCostMode;
  using IB = ampc::InputBoundMode;
  using SB = ampc::StateBoundMode;
  const std::vector<ampc::Options> option_sets{
      {},
      {.input_cost = IC::ControlPoints, .input_bounds = IB::Trajectory},
      {.input_cost = IC::Trajectory,
       .input_bounds = IB::Refined,
       .min_refined_intervals = 0},
      {.input_cost = IC::ControlPoints,
       .input_rate_cost = ampc::InputRateCostMode::Trajectory,
       .slew_initial_input = true,
       .slew_bounds = ampc::SlewBoundMode::ControlPoints,
       .state_bounds = SB::Hard},
      {.slew_bounds = ampc::SlewBoundMode::Trajectory,
       .state_bounds = SB::Hard,
       .bounded_states = {1},
       .num_general_constraints_hard = 1,
       .num_terminal_constraints_hard = 1},
      every_soft,
  };
  for (const int n : {2, 3})
    for (int degree{0}; degree <= 3; ++degree)
      for (const ampc::Options& base_opts : option_sets)
        for (const ModelVariation model :
             {ModelVariation::TimeVaryingOffset, ModelVariation::TimeVarying}) {
          const int m{n - 1};
          const auto param{ampc::Parameterization::bspline(T, degree, nc)};
          const ampc::Options opts{withModel(base_opts, model)};
          SCOPED_TRACE(::testing::Message()
                       << "n=" << n << " degree=" << degree << " " << model
                       << " input_cost=" << opts.input_cost
                       << " input_bounds=" << opts.input_bounds << " " << opts);
          ampc::MPC condensed{n, m, param, opts};
          ampc::MPC sparse{n, m, param, opts, Formulation::Sparse};
          const VectorXd x0{VectorXd::LinSpaced(n, 0.3, -0.2)};
          for (ampc::MPC* mpc : {&condensed, &sparse}) {
            setTrajectory(*mpc, varyingModel(n, m, T));
            configure(*mpc);
            ASSERT_TRUE(mpc->initializeSolver());
          }
          {
            SCOPED_TRACE("after initialization");
            expectSameQPPerStep(condensed, sparse, param, x0);
          }
          for (ampc::MPC* mpc : {&condensed, &sparse}) {
            setTrajectoryPerStep(*mpc, varyingModel(n, m, T, 1.3));
            configure(*mpc, 1.3);
          }
          {
            SCOPED_TRACE("after runtime updates");
            expectSameQPPerStep(condensed, sparse, param, -0.5 * x0);
          }
          EXPECT_TRUE(condensed.isWithinSparsityPattern());
          EXPECT_TRUE(sparse.isWithinSparsityPattern());
        }
}

// Both formulations solve the same problem with a varying model, with every
// basis kind, and their predictions follow each step's model
TEST(TimeVaryingModelTester, givenVaryingModel_CondensedAndSparseSolutionsAgree)
{
  const int n{3}, m{2}, T{12};
  for (const ampc::Parameterization& param :
       {ampc::Parameterization::bspline(T, 2, 5),
        ampc::Parameterization::moveBlocking(T, 4, 1.3),
        ampc::Parameterization::fromBasis(T, laguerreBasis(T, 4, 0.6))})
    for (const ampc::Options& base_opts : {every_feature, every_soft})
      for (const ModelVariation model :
           {ModelVariation::TimeVaryingOffset, ModelVariation::TimeVarying}) {
        ampc::Options opts{withModel(base_opts, model)};
        if (param.type != ampc::Parameterization::Type::BSpline
            && opts.slew_bounds == ampc::SlewBoundMode::ControlPoints)
          opts.slew_bounds = ampc::SlewBoundMode::Trajectory;
        SCOPED_TRACE(::testing::Message()
                     << model << " " << param << " " << opts.state_bounds);
        ampc::MPC condensed{n, m, param, opts};
        ampc::MPC sparse{n, m, param, opts, Formulation::Sparse};
        const Vector3d x0{0.3, -0.1, 0.2};
        for (ampc::MPC* mpc : {&condensed, &sparse}) {
          setTrajectory(*mpc, varyingModel(n, m, T));
          configure(*mpc);
          ASSERT_TRUE(mpc->initializeSolver(tightSettings()));
          ASSERT_EQ(mpc->solve(x0), ampc::SolveStatus::Success);
          // a new trajectory after initialization
          setTrajectoryPerStep(*mpc, varyingModel(n, m, T, 1.2));
          ASSERT_EQ(mpc->solve(x0), ampc::SolveStatus::Success);
        }
        EXPECT_TRUE(expectEigenNear(controlPoints(condensed),
                                    controlPoints(sparse), 1e-6));

        // the predicted states follow each step's model
        VectorXd u_traj{m * T}, x_pred{n * T};
        for (ampc::MPC* mpc : {&condensed, &sparse}) {
          mpc->getInputTrajectory(u_traj);
          mpc->getPredictedStateTrajectory(x_pred);
          VectorXd x{x0};
          for (int k{0}; k < T; ++k)
            mpc->propagateModel(k, x, u_traj.segment(k * m, m), x);
          EXPECT_TRUE(expectEigenNear(x_pred.tail(n), x, 1e-6));
        }
      }
}

// A soft position limit |x_k,0| <= 0.5 starting past it, with inputs too weak
// to return in one step: the slack, shared over the horizon, is the largest
// violation of the states propagated through each step's model, and both
// formulations agree
TEST(TimeVaryingModelTester,
     givenSoftGeneralConstraints_SlackIsLargestViolationAlongVaryingModel)
{
  const int n{3}, m{2}, T{12};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  const Vector3d x0{1.0, 0.0, 0.0};
  ampc::OSQPSettings settings{tightSettings()};
  settings.polishing = true;
  for (const ModelVariation model :
       {ModelVariation::TimeVaryingOffset, ModelVariation::TimeVarying}) {
    VectorXd c_condensed;
    for (const Formulation f : {Formulation::Condensed, Formulation::Sparse}) {
      SCOPED_TRACE(::testing::Message() << model << " " << f);
      Inspector mpc{n, m, param,
                    ampc::Options{.input_cost = ampc::InputCostMode::Trajectory,
                                  .num_general_constraints_soft = 1,
                                  .model = model},
                    f};
      setTrajectory(mpc, traj);
      mpc.setInputLimits(VectorXd::Constant(m, -0.2),
                         VectorXd::Constant(m, 0.2));
      mpc.setGeneralConstraintsSoft(
          RowVector3d{1.0, 0.0, 0.0}, MatrixXd::Zero(1, m),
          VectorXd::Constant(1, -0.5), VectorXd::Constant(1, 0.5));
      mpc.setGeneralConstraintPenalties(VectorXd::Constant(1, 10.0),
                                        VectorXd::Constant(1, 100.0));
      ASSERT_TRUE(mpc.initializeSolver(settings));
      ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);

      // x_1, ..., x_{T-1} through each step's model (x_0 is not constrained,
      // and the general constraints end before x_T)
      const ModelTrajectory used{
          model == ModelVariation::TimeVarying ? traj : sharedMatrices(traj)};
      VectorXd u_traj{m * T};
      mpc.getInputTrajectory(u_traj);
      VectorXd x{x0};
      double violation{-std::numeric_limits<double>::infinity()};
      for (int k{0}; k < T - 1; ++k) {
        x = VectorXd{used.Ak(k) * x + used.Bk(k) * u_traj.segment(k * m, m)
                     + used.wk(k)};
        violation = std::max(violation, std::abs(x(0)) - 0.5);
      }
      const double slack{mpc.variables("general_slacks")(0)};
      EXPECT_GT(slack, 0.1);
      EXPECT_NEAR(slack, violation, 1e-7);

      if (f == Formulation::Condensed)
        c_condensed = controlPoints(mpc);
      else
        EXPECT_TRUE(expectEigenNear(controlPoints(mpc), c_condensed, 1e-7));
    }
  }
}

// ---- change categories -----------------------------------------------------

// Per-step offsets only update QP vectors: the matrices are not rebuilt, and
// the solution is that of a fresh MPC with the new offsets
TEST(TimeVaryingModelTester, givenOffsetOnlyChanges_UpdateIsVectorOnly)
{
  const int n{3}, m{2}, T{12};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  ModelTrajectory changed{traj};
  changed.W *= -2.0;
  const Vector3d x0{0.3, -0.1, 0.2};
  for (const Formulation f : {Formulation::Condensed, Formulation::Sparse})
    for (const ModelVariation model :
         {ModelVariation::TimeVaryingOffset, ModelVariation::TimeVarying})
      for (const bool per_step : {false, true}) {
        SCOPED_TRACE(::testing::Message()
                     << f << " " << model << (per_step ? " per step" : ""));
        const ampc::Options opts{.input_cost =
                                     ampc::InputCostMode::ControlPoints,
                                 .state_bounds = ampc::StateBoundMode::Hard,
                                 .model = model};
        Inspector mpc{n, m, param, opts, f};
        Inspector fresh{n, m, param, opts, f};
        setTrajectory(mpc, traj);
        setTrajectory(fresh, changed);
        for (Inspector* each : {&mpc, &fresh}) {
          configure(*each);
          ASSERT_TRUE(each->initializeSolver(tightSettings()));
        }
        ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);

        if (per_step) {
          for (int k{0}; k < T; ++k)
            mpc.setModelOffsetDiscrete(k, changed.wk(k));
        } else {
          mpc.setModelOffsetTrajectoryDiscrete(changed.W);
        }
        EXPECT_EQ(mpc.pending(), ampc::detail::DataChange::ModelOffset);
        mpc.poisonMatrices();
        ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
        EXPECT_TRUE(mpc.matricesAreNaN()) << "a QP matrix was rebuilt";
        ASSERT_EQ(fresh.solve(x0), ampc::SolveStatus::Success);
        EXPECT_TRUE(
            expectEigenNear(controlPoints(mpc), controlPoints(fresh), 1e-6));
      }
}

// Changing one step's model marks the whole model (matrices and offsets)
TEST(TimeVaryingModelTester, givenOneStepModelChange_MarksTheWholeModel)
{
  const int n{3}, m{2}, T{8};
  const auto param{ampc::Parameterization::bspline(T, 2, 4)};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  Inspector mpc{n, m, param, {.model = ModelVariation::TimeVarying}};
  setTrajectory(mpc, traj);
  configure(mpc);
  ASSERT_TRUE(mpc.initializeSolver());
  ASSERT_EQ(mpc.solve(Vector3d::Zero()), ampc::SolveStatus::Success);
  EXPECT_TRUE(mpc.pending().empty());
  mpc.setModelDiscrete(T - 1, 1.1 * traj.Ak(T - 1), traj.Bk(T - 1),
                       traj.wk(T - 1));
  EXPECT_EQ(mpc.pending(), ampc::detail::DataChange::Model
                               | ampc::detail::DataChange::ModelOffset);
  ASSERT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
  mpc.setModelOffsetDiscrete(2, traj.wk(1));
  EXPECT_EQ(mpc.pending(), ampc::detail::DataChange::ModelOffset);
}

// ---- sparsity ---------------------------------------------------------------

namespace {

// A chain of two double integrators whose couplings (zero by default) appear
// at chosen steps
ModelTrajectory structuredModel(int T)
{
  const int n{4}, m{2};
  ModelTrajectory traj{MatrixXd::Zero(n, n * T), MatrixXd::Zero(n, m * T),
                       MatrixXd::Zero(n, T)};
  for (int k{0}; k < T; ++k) {
    // clang-format off
    traj.A.middleCols(k * n, n) <<
        1.0, 0.1, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.1,
        0.0, 0.0, 0.0, 0.98 - 0.001 * k;
    traj.B.middleCols(k * m, m) <<
        0.005, 0.0,
        0.1,   0.0,
        0.0,   0.005,
        0.0,   0.1 + 0.001 * k;
    // clang-format on
  }
  return traj;
}

} // namespace

// The tracked entries are the union of the nonzeros over every step, applied
// to every step: an entry nonzero at one step at initialization may be nonzero
// at any step later
TEST(TimeVaryingModelTester, givenVaryingStructure_TracksUnionAtEveryStep)
{
  const int n{4}, m{2}, T{10};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints,
                           .state_bounds = ampc::StateBoundMode::Hard,
                           .model = ModelVariation::TimeVarying};
  ModelTrajectory init{structuredModel(T)};
  init.A(1, 3 * n + 3) = 0.02; // A_3(1, 3)
  init.B(1, 5 * m + 1) = 0.01; // B_5(1, 1)

  Inspector tracked{n, m, param, opts, Formulation::Sparse};
  Inspector full{n, m, param, opts, Formulation::Sparse};
  for (ampc::MPC* mpc : std::vector<ampc::MPC*>{&tracked, &full}) {
    setTrajectory(*mpc, init);
    configure(*mpc);
  }
  ASSERT_TRUE(tracked.initializeSolver(tightSettings()));
  ASSERT_TRUE(full.initializeSolver(tightSettings(), ModelSparsity::Full));

  // the union of A_k has 7 nonzeros (of 16), of B_k 5 (of 8), at every step
  const Index band{param.band_width};
  EXPECT_EQ(full.numANonzeros() - tracked.numANonzeros(),
            T * band * (n * m - 5) + (T - 1) * (n * n - 7));

  // the couplings at other steps than at initialization
  ModelTrajectory later{structuredModel(T)};
  later.A(1, 7 * n + 3) = -0.03; // A_7(1, 3)
  later.B(1, 0 * m + 1) = 0.02;  // B_0(1, 1)
  const Vector4d x0{0.3, -0.1, 0.2, 0.05};
  for (ampc::MPC* mpc : std::vector<ampc::MPC*>{&tracked, &full}) {
    setTrajectory(*mpc, later);
    ASSERT_EQ(mpc->solve(x0), ampc::SolveStatus::Success);
    EXPECT_TRUE(mpc->isWithinSparsityPattern());
  }
  EXPECT_TRUE(
      expectEigenNear(controlPoints(tracked), controlPoints(full), 1e-6));
}

// The condensed pattern is the nonzeros of the products of A_k and B_k at
// initialization, not of their union: a coupling that is nonzero at another
// step later may be outside it (with no debug assertion), unless every step
// had the same representative model at initialization
TEST(TimeVaryingModelTester, givenCondensedVaryingStructure_NeedsUnionAtInit)
{
  const int n{4}, m{2}, T{10};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints,
                           .state_bounds = ampc::StateBoundMode::Hard,
                           .model = ModelVariation::TimeVarying};
  ModelTrajectory per_step{structuredModel(T)};
  per_step.A(1, 3 * n + 3) = 0.02; // A_3(1, 3) only
  ModelTrajectory union_model{structuredModel(T)};
  for (int k{0}; k < T; ++k)
    union_model.A(1, k * n + 3) = 0.02; // A_k(1, 3) at every step

  ModelTrajectory later{structuredModel(T)};
  later.A(1, 7 * n + 3) = -0.03; // A_7(1, 3)
  const Vector4d x0{0.3, -0.1, 0.2, 0.05};
  for (const bool same_at_every_step : {false, true}) {
    SCOPED_TRACE(same_at_every_step ? "union at every step" : "per step");
    ampc::MPC mpc{n, m, param, opts};
    setTrajectory(mpc, same_at_every_step ? union_model : per_step);
    configure(mpc);
    ASSERT_TRUE(mpc.initializeSolver(tightSettings()));
    setTrajectory(mpc, later);
    ASSERT_NE(mpc.solve(x0), ampc::SolveStatus::NotInitialized);
    EXPECT_EQ(mpc.isWithinSparsityPattern(), same_at_every_step);
  }
}

// A later per-step model outside the tracked entries: debug builds assert in
// the setters, and in Release isWithinSparsityPattern() reports it
TEST(TimeVaryingModelDeathTester,
     givenUntrackedEntryAtOneStep_DebugAssertsReleaseReports)
{
  const int n{4}, m{2}, T{8};
  const auto param{ampc::Parameterization::bspline(T, 2, 4)};
  const ModelTrajectory init{structuredModel(T)};
  ampc::MPC mpc{
      n, m, param, {.model = ModelVariation::TimeVarying}, Formulation::Sparse};
  setTrajectory(mpc, init);
  configure(mpc);
  ASSERT_TRUE(mpc.initializeSolver());
  ASSERT_EQ(mpc.solve(Vector4d::Zero()), ampc::SolveStatus::Success);
  EXPECT_TRUE(mpc.isWithinSparsityPattern());

  ModelTrajectory out{init};
  out.A(0, 5 * n + 2) = 0.05; // A_5(0, 2), zero at every step at init
  const MatrixXd A_out{out.Ak(5)};
  const MatrixXd Ac_out{A_out - MatrixXd::Identity(n, n)};
  EXPECT_DEBUG_DEATH(mpc.setModelDiscrete(5, A_out, init.Bk(5), init.wk(5)),
                     "solver does not track");
  EXPECT_DEBUG_DEATH(mpc.setModelTrajectoryDiscrete(out.A, out.B, out.W),
                     "solver does not track");
  EXPECT_DEBUG_DEATH(
      mpc.setModelContinuous2Discrete(5, Ac_out, init.Bk(5), init.wk(5), 0.1),
      "solver does not track");
#ifdef NDEBUG
  EXPECT_FALSE(mpc.isWithinSparsityPattern());
  setTrajectory(mpc, init);
  EXPECT_TRUE(mpc.isWithinSparsityPattern());
  mpc.setModelDiscrete(5, A_out, init.Bk(5), init.wk(5));
  EXPECT_FALSE(mpc.isWithinSparsityPattern());
#endif
}

// The offset trajectories may also be stacked (n * T), the same memory as the
// n x T matrix of columns
TEST(TimeVaryingModelTester, givenStackedOffsets_StoresTheSameOffsets)
{
  const int n{2}, m{1}, T{5};
  const auto param{ampc::Parameterization::linearInterp(T, 3)};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  const VectorXd w_stacked{traj.W.reshaped()};
  const auto expectOffsets = [&](const ampc::MPC& mpc, const MatrixXd& W) {
    MatrixXd Ad{n, n}, Bd{n, m};
    VectorXd wd{n};
    for (int k{0}; k < T; ++k) {
      mpc.getModelDiscrete(k, Ad, Bd, wd);
      EXPECT_TRUE(expectEigenNear(W.col(k), wd, 1e-14)) << "step " << k;
    }
  };

  ampc::MPC varying{n, m, param, {.model = ModelVariation::TimeVarying}};
  varying.setModelTrajectoryDiscrete(traj.A, traj.B, w_stacked);
  expectOffsets(varying, traj.W);
  varying.setModelOffsetTrajectoryDiscrete(2 * w_stacked);
  expectOffsets(varying, 2 * traj.W);

  // the continuous offsets discretize the same columns either way
  ampc::MPC from_matrix{n, m, param, {.model = ModelVariation::TimeVarying}};
  from_matrix.setModelTrajectoryContinuous2Discrete(traj.A, traj.B, traj.W,
                                                    0.1);
  varying.setModelTrajectoryContinuous2Discrete(traj.A, traj.B, w_stacked, 0.1);
  MatrixXd W_discrete{n, T};
  MatrixXd Ad{n, n}, Bd{n, m};
  VectorXd wd{n};
  for (int k{0}; k < T; ++k) {
    from_matrix.getModelDiscrete(k, Ad, Bd, wd);
    W_discrete.col(k) = wd;
  }
  expectOffsets(varying, W_discrete);

  ampc::MPC offset{n, m, param, {.model = ModelVariation::TimeVaryingOffset}};
  ampc::MPC offset_matrix{
      n, m, param, {.model = ModelVariation::TimeVaryingOffset}};
  for (ampc::MPC* mpc : {&offset, &offset_matrix})
    mpc->setModelContinuous2Discrete(traj.Ak(0), traj.Bk(0), VectorXd::Zero(n),
                                     0.1);
  offset.setModelOffsetTrajectoryContinuous2Discrete(w_stacked);
  offset_matrix.setModelOffsetTrajectoryContinuous2Discrete(traj.W);
  for (int k{0}; k < T; ++k) {
    offset_matrix.getModelDiscrete(k, Ad, Bd, wd);
    W_discrete.col(k) = wd;
  }
  expectOffsets(offset, W_discrete);
}

// ---- output cost ------------------------------------------------------------

namespace {

// Output matrices that differ per step (side by side, as the setters take
// them), with every entry nonzero
struct OutputTrajectory
{
  MatrixXd C, D; // p x n(T + 1) (C_0, ..., C_T), p x mT
};

OutputTrajectory varyingOutputs(int p, int n, int m, int T)
{
  OutputTrajectory out{MatrixXd(p, n * (T + 1)), MatrixXd(p, m * T)};
  for (int k{0}; k <= T; ++k)
    for (int i{0}; i < p; ++i) {
      for (int j{0}; j < n; ++j)
        out.C(i, k * n + j) = 0.5 + 0.4 * std::cos(0.3 * k + i + 2 * j);
      if (k < T)
        for (int j{0}; j < m; ++j)
          out.D(i, k * m + j) = 0.2 * std::sin(1.0 + 0.5 * k + i + j);
    }
  return out;
}

} // namespace

// C_k = A_k, D_k = B_k, and y_ref,k = x_ref,k+1 - w_k give the state cost on
// x_1, ..., x_T with Q = Qf = W, so each step's output matrices meet its own
// model; the per-step and trajectory setters give the same QP. The condensed
// QPs equal the state cost's; the sparse ones differ off the dynamics, so
// their solutions are compared.
TEST(TimeVaryingModelTester, givenNextStateOutputsPerStep_MatchesStateCost)
{
  const int n{3}, m{2}, T{10};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  const Vector3d W{1.0, 2.0, 0.5}, x0{0.4, -0.2, 0.1};
  const VectorXd x_ref{VectorXd::LinSpaced(n * T, -1.0, 1.0)};
  // y_ref,k = x_ref,k+1 - w_k for k < T; y_T has no weight (W_f = 0)
  VectorXd y_ref{VectorXd::Zero(n * (T + 1))};
  y_ref.head(n * T) = x_ref - traj.W.reshaped();
  MatrixXd C_traj{n, n * (T + 1)};
  C_traj << traj.A, traj.Ak(T - 1);
  const ampc::Options output_opts{.state_output_cost =
                                      ampc::StateOutputCostMode::Outputs,
                                  .num_outputs = n,
                                  .use_output_feedthrough = true,
                                  .model = ModelVariation::TimeVarying};

  for (const Formulation f : {Formulation::Condensed, Formulation::Sparse}) {
    SCOPED_TRACE(::testing::Message() << f);
    ampc::MPC states{n, m, param, {.model = ModelVariation::TimeVarying}, f};
    ampc::MPC outputs{n, m, param, output_opts, f};
    ampc::MPC per_step{n, m, param, output_opts, f};
    for (ampc::MPC* mpc : {&states, &outputs, &per_step}) {
      setTrajectory(*mpc, traj);
      mpc->setInputLimits(Vector2d::Constant(-5.0), Vector2d::Constant(5.0));
    }
    states.setStateWeights(W, W);
    states.setReferenceStateTrajectory(x_ref);
    outputs.setOutputMatricesTrajectory(C_traj, traj.B);
    for (int k{0}; k < T; ++k)
      per_step.setOutputMatrices(k, traj.Ak(k), traj.Bk(k));
    per_step.setOutputMatrices(T, traj.Ak(T - 1));
    for (ampc::MPC* mpc : {&outputs, &per_step}) {
      mpc->setOutputWeights(W);
      mpc->setOutputWeightsTerminal(Vector3d::Zero());
      mpc->setReferenceOutputTrajectory(y_ref);
    }

    ampc::QuadraticProgram qp_states, qp_outputs, qp_per_step;
    states.assembleQP(x0, qp_states);
    outputs.assembleQP(x0, qp_outputs);
    per_step.assembleQP(x0, qp_per_step);
    expectSameQP(qp_per_step, qp_outputs);
    if (f == Formulation::Condensed) {
      EXPECT_TRUE(expectEigenNear(MatrixXd{qp_outputs.P}, MatrixXd{qp_states.P},
                                  1e-10));
      EXPECT_TRUE(expectEigenNear(qp_outputs.q, qp_states.q, 1e-10));
    }
    for (ampc::MPC* mpc : {&states, &outputs}) {
      ASSERT_TRUE(mpc->initializeSolver(tightSettings()));
      ASSERT_EQ(mpc->solve(x0), ampc::SolveStatus::Success);
    }
    EXPECT_TRUE(
        expectEigenNear(controlPoints(outputs), controlPoints(states), 1e-6));
  }
}

// The shared setter sets C and D at every step, so a time-varying MPC with
// one C and D builds the time-invariant QP, before and after a change
TEST(TimeVaryingModelTester, givenSharedOutputs_MatchesTimeInvariant)
{
  const int n{3}, m{2}, T{12}, p{2};
  const ModelTrajectory base{varyingModel(n, m, T)};
  const MatrixXd A{base.Ak(3)}, B{base.Bk(3)};
  const VectorXd w{base.wk(3)};
  const OutputTrajectory out{varyingOutputs(p, n, m, T)};
  const MatrixXd C{out.C.leftCols(n)}, D{out.D.leftCols(m)};
  const Vector3d x0{0.3, -0.1, 0.2};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};

  for (const Formulation f : {Formulation::Condensed, Formulation::Sparse})
    for (ampc::Options opts : {ampc::Options{}, every_feature, every_soft}) {
      SCOPED_TRACE(::testing::Message() << f << " " << opts);
      opts.state_output_cost = ampc::StateOutputCostMode::StatesAndOutputs;
      opts.num_outputs = p;
      opts.use_output_feedthrough = true;
      ampc::MPC ti{n, m, param, opts, f};
      ampc::MPC tv{n, m, param, withModel(opts, ModelVariation::TimeVarying),
                   f};
      for (ampc::MPC* mpc : {&ti, &tv}) {
        mpc->setModelDiscrete(A, B, w);
        configure(*mpc);
        mpc->setOutputMatrices(C, D);
        mpc->setOutputWeights(Vector2d{1.5, 0.5});
        mpc->setReferenceOutputTrajectory(
            VectorXd::LinSpaced(p * (T + 1), -0.5, 0.5));
        ASSERT_TRUE(mpc->initializeSolver());
      }

      ampc::QuadraticProgram qp_ti, qp_tv;
      for (const double s : {1.0, 1.3}) {
        if (s != 1.0)
          for (ampc::MPC* mpc : {&ti, &tv})
            mpc->setOutputMatrices(s * C, s * D);
        ASSERT_EQ(ti.solve(x0), ampc::SolveStatus::Success);
        ASSERT_EQ(tv.solve(x0), ampc::SolveStatus::Success);
        EXPECT_TRUE(expectEigenNear(controlPoints(tv), controlPoints(ti),
                                    solution_tol));
        ti.assembleQP(x0, qp_ti);
        tv.assembleQP(x0, qp_tv);
        expectSameQP(qp_tv, qp_ti, round_off);
      }
    }
}

// Varying outputs with every feature: the formulations agree, before and
// after the outputs of one step change
TEST(TimeVaryingModelTester, givenVaryingOutputs_FormulationsAgree)
{
  const int n{3}, m{2}, T{10}, p{2};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  OutputTrajectory out{varyingOutputs(p, n, m, T)};
  const Vector3d x0{0.3, -0.1, 0.2};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  for (ampc::Options opts : {ampc::Options{}, every_feature, every_soft}) {
    SCOPED_TRACE(::testing::Message() << opts);
    opts.state_output_cost = ampc::StateOutputCostMode::StatesAndOutputs;
    opts.num_outputs = p;
    opts.use_output_feedthrough = true;
    opts.model = ModelVariation::TimeVarying;
    ampc::MPC condensed{n, m, param, opts, Formulation::Condensed};
    ampc::MPC sparse{n, m, param, opts, Formulation::Sparse};
    for (ampc::MPC* mpc : {&condensed, &sparse}) {
      setTrajectory(*mpc, traj);
      configure(*mpc);
      mpc->setOutputMatricesTrajectory(out.C, out.D);
      mpc->setReferenceOutputTrajectory(
          VectorXd::LinSpaced(p * (T + 1), 0.5, -0.5));
      ASSERT_TRUE(mpc->initializeSolver(tightSettings()));
    }
    for (int round{0}; round < 2; ++round) {
      if (round == 1)
        for (ampc::MPC* mpc : {&condensed, &sparse})
          mpc->setOutputMatrices(4, 2.0 * out.C.middleCols(4 * n, n),
                                 -out.D.middleCols(4 * m, m));
      ASSERT_EQ(condensed.solve(x0), ampc::SolveStatus::Success);
      ASSERT_EQ(sparse.solve(x0), ampc::SolveStatus::Success);
      EXPECT_TRUE(expectEigenNear(controlPoints(condensed),
                                  controlPoints(sparse), 1e-6));
    }
  }
}

// The tracked entries of C_k and D_k are the union over the steps at
// initialization, applied to every step, as for the model
TEST(TimeVaryingModelTester, givenVaryingOutputStructure_TracksUnion)
{
  const int n{4}, m{2}, T{10}, p{2};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  const ampc::Options opts{.state_output_cost =
                               ampc::StateOutputCostMode::StatesAndOutputs,
                           .num_outputs = p,
                           .use_output_feedthrough = true,
                           .input_cost = ampc::InputCostMode::ControlPoints,
                           .model = ModelVariation::TimeVarying};
  const ModelTrajectory traj{structuredModel(T)};
  // y_k = (x_0, x_2), with x_1 at step 3 and u_1 at step 6 at initialization
  OutputTrajectory init{MatrixXd::Zero(p, n * (T + 1)),
                        MatrixXd::Zero(p, m * T)};
  for (int k{0}; k <= T; ++k) {
    init.C(0, k * n + 0) = 1.0;
    init.C(1, k * n + 2) = 1.0;
  }
  init.C(0, 3 * n + 1) = 0.5;
  init.D(1, 6 * m + 1) = 0.2;

  Inspector tracked{n, m, param, opts, Formulation::Sparse};
  Inspector full{n, m, param, opts, Formulation::Sparse};
  for (ampc::MPC* mpc : std::vector<ampc::MPC*>{&tracked, &full}) {
    setTrajectory(*mpc, traj);
    configure(*mpc);
    mpc->setOutputMatricesTrajectory(init.C, init.D);
  }
  ASSERT_TRUE(tracked.initializeSolver(tightSettings()));
  ASSERT_TRUE(full.initializeSolver(tightSettings(), ModelSparsity::Full));

  // the same entries at other steps
  OutputTrajectory later{init};
  later.C(0, 3 * n + 1) = 0.0;
  later.D(1, 6 * m + 1) = 0.0;
  later.C(0, 8 * n + 1) = -0.4;
  later.D(1, 0 * m + 1) = 0.3;
  const Vector4d x0{0.3, -0.1, 0.2, 0.05};
  for (ampc::MPC* mpc : std::vector<ampc::MPC*>{&tracked, &full}) {
    mpc->setOutputMatricesTrajectory(later.C, later.D);
    ASSERT_EQ(mpc->solve(x0), ampc::SolveStatus::Success);
    EXPECT_TRUE(mpc->isWithinSparsityPattern());
  }
  EXPECT_TRUE(
      expectEigenNear(controlPoints(tracked), controlPoints(full), 1e-6));

#ifdef NDEBUG
  // an entry zero at every step at initialization
  MatrixXd C_out{later.C.middleCols(5 * n, n)};
  C_out(1, 3) = 0.1;
  tracked.setOutputMatrices(5, C_out);
  EXPECT_FALSE(tracked.isWithinSparsityPattern());
#endif
}

TEST(TimeVaryingModelTester, givenOutputSetters_StoreEachStep)
{
  const int n{2}, m{1}, T{5}, p{2};
  const auto param{ampc::Parameterization::bspline(T, 1, 3)};
  ampc::MPC mpc{
      n,
      m,
      param,
      {.state_output_cost = ampc::StateOutputCostMode::StatesAndOutputs,
       .num_outputs = p,
       .use_output_feedthrough = true,
       .model = ModelVariation::TimeVarying}};
  const OutputTrajectory out{varyingOutputs(p, n, m, T)};
  MatrixXd C(p, n), D(p, m);

  mpc.setOutputMatricesTrajectory(out.C, out.D);
  EXPECT_TRUE(expectEigenNear(mpc.getOutputStateMatrix(), out.C, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getOutputInputMatrix(), out.D, 0.0));
  mpc.getOutputMatrices(3, C, D);
  EXPECT_TRUE(expectEigenNear(C, out.C.middleCols(3 * n, n), 0.0));
  EXPECT_TRUE(expectEigenNear(D, out.D.middleCols(3 * m, m), 0.0));

  // the C-only setters zero D
  mpc.setOutputMatrices(3, 2.0 * C);
  mpc.getOutputMatrices(3, C, D);
  EXPECT_TRUE(expectEigenNear(C, 2.0 * out.C.middleCols(3 * n, n), 0.0));
  EXPECT_TRUE(D.isZero(0.0));
  mpc.getOutputMatrices(2, C, D);
  EXPECT_TRUE(expectEigenNear(D, out.D.middleCols(2 * m, m), 0.0));
  mpc.setOutputMatricesTrajectory(out.C);
  EXPECT_TRUE(mpc.getOutputInputMatrix().isZero(0.0));

  // the shared setter sets every step
  mpc.setOutputMatrices(out.C.leftCols(n), out.D.leftCols(m));
  EXPECT_TRUE(expectEigenNear(mpc.getOutputStateMatrix(),
                              out.C.leftCols(n).replicate(1, T + 1), 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getOutputInputMatrix(),
                              out.D.leftCols(m).replicate(1, T), 0.0));

  // a shared model stores one C and D, returned for every step
  ampc::MPC shared{
      n,
      m,
      param,
      {.state_output_cost = ampc::StateOutputCostMode::StatesAndOutputs,
       .num_outputs = p,
       .use_output_feedthrough = true}};
  shared.setOutputMatrices(out.C.leftCols(n), out.D.leftCols(m));
  EXPECT_EQ(shared.getOutputStateMatrix().cols(), n);
  shared.getOutputMatrices(T - 1, C, D);
  EXPECT_TRUE(expectEigenNear(C, out.C.leftCols(n), 0.0));
  EXPECT_TRUE(expectEigenNear(D, out.D.leftCols(m), 0.0));
}

TEST(TimeVaryingModelTester, givenInvalidOutputUse_Throws)
{
  const int n{2}, m{1}, T{5}, p{2};
  const auto param{ampc::Parameterization::bspline(T, 1, 3)};
  const MatrixXd C{MatrixXd::Ones(p, n)}, D{MatrixXd::Ones(p, m)};
  const MatrixXd C_traj{MatrixXd::Ones(p, n * (T + 1))};
  const MatrixXd D_traj{MatrixXd::Ones(p, m * T)};

  for (const ModelVariation model :
       {ModelVariation::TimeInvariant, ModelVariation::TimeVaryingOffset}) {
    SCOPED_TRACE(::testing::Message() << model);
    ampc::MPC mpc{
        n,
        m,
        param,
        {.state_output_cost = ampc::StateOutputCostMode::StatesAndOutputs,
         .num_outputs = p,
         .use_output_feedthrough = true,
         .model = model}};
    expectModeError([&] { mpc.setOutputMatrices(0, C); }, "perStep");
    expectModeError([&] { mpc.setOutputMatrices(0, C, D); }, "perStepD");
    expectModeError([&] { mpc.setOutputMatricesTrajectory(C_traj); },
                    "trajectory");
    expectModeError([&] { mpc.setOutputMatricesTrajectory(C_traj, D_traj); },
                    "trajectoryD");
  }

  ampc::MPC no_outputs{n, m, param, {.model = ModelVariation::TimeVarying}};
  EXPECT_THROW(no_outputs.setOutputMatrices(0, C), std::logic_error);
  EXPECT_THROW(no_outputs.setOutputMatricesTrajectory(C_traj),
               std::logic_error);

  ampc::MPC mpc{
      n,
      m,
      param,
      {.state_output_cost = ampc::StateOutputCostMode::StatesAndOutputs,
       .num_outputs = p,
       .use_output_feedthrough = true,
       .model = ModelVariation::TimeVarying}};
  MatrixXd C_out(p, n), D_out(p, m);
  EXPECT_THROW(mpc.setOutputMatrices(-1, C), std::invalid_argument);
  EXPECT_THROW(mpc.setOutputMatrices(T + 1, C), std::invalid_argument);
  // the terminal output y_T = C_T x_T has no D
  mpc.setOutputMatrices(T, C);
  EXPECT_THROW(mpc.setOutputMatrices(T, C, D), std::invalid_argument);
  // C_0, ..., C_T (T + 1 blocks)
  EXPECT_THROW(
      mpc.setOutputMatricesTrajectory(MatrixXd::Ones(p, n * T), D_traj),
      std::invalid_argument);
  EXPECT_THROW(mpc.setOutputMatrices(0, C_traj), std::invalid_argument);
  EXPECT_THROW(mpc.setOutputMatrices(0, C, C), std::invalid_argument);
  EXPECT_THROW(mpc.setOutputMatricesTrajectory(C), std::invalid_argument);
  EXPECT_THROW(mpc.setOutputMatricesTrajectory(C_traj, D),
               std::invalid_argument);
  EXPECT_THROW(mpc.getOutputMatrices(T, C_out, D_out), std::invalid_argument);
  EXPECT_THROW(mpc.getOutputMatrices(0, D_out, D_out), std::invalid_argument);
}

// Without a feedthrough (use_output_feedthrough false), the per-step setters
// and getters take C_k alone, the D forms throw, and ModelSparsity::Full tracks
// no input entries; the formulations agree with varying C_k
TEST(TimeVaryingModelTester, givenStatesOnlyOutputs_HaveNoD)
{
  const int n{3}, m{2}, T{10}, p{2};
  const ModelTrajectory traj{varyingModel(n, m, T)};
  const OutputTrajectory out{varyingOutputs(p, n, m, T)};
  const Vector3d x0{0.3, -0.1, 0.2};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  ampc::Options opts{.state_output_cost =
                         ampc::StateOutputCostMode::StatesAndOutputs,
                     .num_outputs = p,
                     .model = ModelVariation::TimeVarying};
  ampc::MPC condensed{n, m, param, opts, Formulation::Condensed};
  Inspector states{n, m, param, opts, Formulation::Sparse};
  opts.use_output_feedthrough = true;
  Inspector inputs{n, m, param, opts, Formulation::Sparse};
  for (ampc::MPC* mpc : std::vector<ampc::MPC*>{&condensed, &states, &inputs}) {
    setTrajectory(*mpc, traj);
    configure(*mpc);
    mpc->setOutputMatricesTrajectory(out.C);
    mpc->setReferenceOutputTrajectory(
        VectorXd::LinSpaced(p * (T + 1), 0.5, -0.5));
  }
  ASSERT_TRUE(condensed.initializeSolver(tightSettings()));
  ASSERT_TRUE(states.initializeSolver(tightSettings(), ModelSparsity::Full));
  ASSERT_TRUE(inputs.initializeSolver(tightSettings(), ModelSparsity::Full));
  EXPECT_GT(inputs.patternP(), states.patternP());

  MatrixXd C(p, n), D(p, m);
  EXPECT_THROW(states.setOutputMatrices(0, C, D), std::logic_error);
  EXPECT_THROW(states.setOutputMatricesTrajectory(out.C, out.D),
               std::logic_error);
  EXPECT_THROW(states.getOutputMatrices(0, C, D), std::logic_error);
  EXPECT_THROW((void)states.getOutputInputMatrix(), std::logic_error);

  for (int round{0}; round < 2; ++round) {
    if (round == 1)
      for (ampc::MPC* mpc : std::vector<ampc::MPC*>{&condensed, &states})
        mpc->setOutputMatrices(4, 2.0 * out.C.middleCols(4 * n, n));
    ASSERT_EQ(condensed.solve(x0), ampc::SolveStatus::Success);
    ASSERT_EQ(states.solve(x0), ampc::SolveStatus::Success);
    EXPECT_TRUE(
        expectEigenNear(controlPoints(condensed), controlPoints(states), 1e-6));
  }
  states.getOutputMatrices(4, C);
  EXPECT_TRUE(expectEigenNear(C, 2.0 * out.C.middleCols(4 * n, n), 0.0));
  ASSERT_EQ(inputs.solve(x0), ampc::SolveStatus::Success);
}
