#include <Eigen/Core>
#include <gtest/gtest.h>
#include <stdexcept>
#include <string>
#include <vector>

#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/osqp_solver.hpp"
#include "affine_mpc/parameterization.hpp"
#include "utils.hpp"

namespace ampc = affine_mpc;
using namespace Eigen;

namespace {

// Exposes the pending change categories
class CostInspector : public ampc::MPC
{
public:
  using ampc::MPC::MPC;
  ampc::detail::DataChangeSet pending() const { return this->pendingChanges(); }
  void assemble(const Ref<const VectorXd>& x0) { (void)this->qpUpdateX0(x0); }
  // the entries of P the solver's pattern holds (the sparse storage)
  Index patternP() const { return this->qp().P_csc.nonZeros(); }
};

constexpr int n{3}, m{2};
const Vector3d x0{0.4, -0.2, 0.1};

// A coupled 3-state, 2-input model (no offset: the output tests below use
// y_k = x_{k+1})
void setModel(ampc::MPC& mpc)
{
  Matrix3d Ad;
  Ad << 0.9, 0.1, 0.0, -0.2, 0.8, 0.1, 0.05, 0.0, 0.95;
  Matrix<double, 3, 2> Bd;
  Bd << 0.1, 0.0, 0.05, 0.2, 0.0, 0.1;
  mpc.setModelDiscrete(Ad, Bd, Vector3d::Zero());
  mpc.setInputLimits(Vector2d::Constant(-5.0), Vector2d::Constant(5.0));
}

// A banded basis (BandDots), a long one (BandGemv), and a custom basis whose
// columns are nonzero in every row (the dense product)
std::vector<ampc::Parameterization> parameterizations()
{
  const auto banded{ampc::Parameterization::bspline(12, 2, 5)};
  return {banded, ampc::Parameterization::bspline(100, 2, 20),
          ampc::Parameterization::fromBasis(12, laguerreBasis(12, 5, 0.6))};
}

ampc::QuadraticProgram assembled(ampc::MPC& mpc)
{
  ampc::QuadraticProgram qp;
  mpc.assembleQP(x0, qp);
  return qp;
}

void expectSameCost(ampc::MPC& a, ampc::MPC& b, double tol)
{
  const ampc::QuadraticProgram qa{assembled(a)}, qb{assembled(b)};
  EXPECT_TRUE(expectEigenNear(MatrixXd(qa.P), MatrixXd(qb.P), tol));
  EXPECT_TRUE(expectEigenNear(qa.q, qb.q, tol));
}

ampc::OSQPSettings tightSettings()
{
  ampc::OSQPSettings settings{ampc::OSQPSolver::getRecommendedSettings()};
  settings.eps_abs = settings.eps_rel = 1e-10;
  settings.max_iter = 100000;
  settings.polishing = true;
  return settings;
}

VectorXd solveControlPoints(ampc::MPC& mpc)
{
  EXPECT_TRUE(mpc.initializeSolver(tightSettings()));
  EXPECT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  VectorXd c{mpc.getInputDim() * mpc.getNumControlPoints()};
  mpc.getInputControlPoints(c);
  return c;
}

const std::vector<ampc::Formulation> formulations{ampc::Formulation::Condensed,
                                                  ampc::Formulation::Sparse};

std::string name(ampc::Formulation f)
{
  return f == ampc::Formulation::Sparse ? "sparse" : "condensed";
}

} // namespace

// ---- StateOutputCostMode ----------------------------------------------------

// Without tracked states, the QP is the one with Q = 0 and the same terminal
// weight (a dense Qf, so its off-diagonal part is checked too); the condensed
// formulation skips the rows before x_T in each of its products
TEST(StateOutputCostModeTester, givenOff_MatchesZeroStageWeights)
{
  Matrix3d Qf;
  Qf << 2.0, 0.3, 0.0, 0.3, 1.0, 0.1, 0.0, 0.1, 1.5;
  for (const ampc::Parameterization& param : parameterizations())
    for (const ampc::Formulation f : formulations) {
      SCOPED_TRACE(name(f) + ", T = " + std::to_string(param.horizon_steps));
      ampc::MPC off{
          n, m, param,
          ampc::Options{.state_output_cost = ampc::StateOutputCostMode::Off},
          f};
      ampc::MPC zero{n, m, param, ampc::Options{}, f};
      for (ampc::MPC* mpc : {&off, &zero}) {
        setModel(*mpc);
        mpc->setReferenceState(Vector3d{1.0, -0.5, 0.2});
        mpc->setStateWeightsTerminal(Qf);
      }
      zero.setStateWeights(Vector3d::Zero(), Qf);
      expectSameCost(off, zero, 1e-12);
    }
}

TEST(StateOutputCostModeTester, givenOff_TerminalWeightDefaultsToZero)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  ampc::MPC off{
      n, m, param,
      ampc::Options{.state_output_cost = ampc::StateOutputCostMode::Off}};
  EXPECT_TRUE(expectEigenNear(off.getStateWeightsTerminal(),
                              Matrix3d::Zero().eval(), 0.0));
  EXPECT_THROW(off.setStateWeights(Vector3d::Ones()), std::logic_error);
  EXPECT_THROW(off.setStateWeights(Vector3d::Ones(), Vector3d::Ones()),
               std::logic_error);
  EXPECT_THROW((void)off.getStateWeights(), std::logic_error);
  off.setStateWeightsTerminal(Vector3d::Ones()); // still allowed
}

// The terminal weights follow the mode: Q_f = Q = I when the states are
// tracked (else 0), W_f = W = 1 when the outputs are, and the setters of an
// untracked kind throw
TEST(StateOutputCostModeTester, givenMode_DefaultsAndGatesWeights)
{
  using Mode = ampc::StateOutputCostMode;
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  for (const Mode mode :
       {Mode::States, Mode::Outputs, Mode::StatesAndOutputs, Mode::Off}) {
    SCOPED_TRACE(::testing::Message() << mode);
    const bool states{mode == Mode::States || mode == Mode::StatesAndOutputs};
    const bool outputs{mode == Mode::Outputs || mode == Mode::StatesAndOutputs};
    ampc::MPC mpc{n, m, param,
                  ampc::Options{.state_output_cost = mode,
                                .num_outputs = outputs ? 2 : 0}};
    EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                                (states ? 1.0 : 0.0) * Matrix3d::Identity(),
                                0.0));
    mpc.setStateWeightsTerminal(Vector3d::Ones()); // in every mode
    mpc.setReferenceStateTerminal(Vector3d{1.0, 2.0, 3.0});
    EXPECT_TRUE(
        expectEigenNear(mpc.getReferenceStateTrajectory().tail(n).eval(),
                        Vector3d{1.0, 2.0, 3.0}, 0.0));
    if (states) {
      mpc.setStateWeights(Vector3d::Constant(2.0));
      EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                                  (2.0 * Matrix3d::Identity()).eval(), 0.0));
    } else {
      EXPECT_THROW(mpc.setStateWeights(Vector3d::Ones()), std::logic_error);
    }
    if (outputs) {
      EXPECT_TRUE(expectEigenNear(mpc.getOutputWeightsTerminal(),
                                  Vector2d::Ones().eval(), 0.0));
      // setOutputWeights() replaces W_f; setOutputWeightsTerminal() only W_f
      mpc.setOutputWeightsTerminal(Vector2d{4.0, 5.0});
      mpc.setOutputWeights(Vector2d{2.0, 3.0});
      EXPECT_TRUE(expectEigenNear(mpc.getOutputWeightsTerminal(),
                                  Vector2d{2.0, 3.0}, 0.0));
      mpc.setOutputWeightsTerminal(Vector2d{0.0, 1.0});
      EXPECT_TRUE(
          expectEigenNear(mpc.getOutputWeights(), Vector2d{2.0, 3.0}, 0.0));
      EXPECT_TRUE(expectEigenNear(mpc.getOutputWeightsTerminal(),
                                  Vector2d{0.0, 1.0}, 0.0));
      EXPECT_THROW(mpc.setOutputWeightsTerminal(Vector2d{-1.0, 0.0}),
                   std::invalid_argument);
      EXPECT_EQ(mpc.getReferenceOutputTrajectory().size(),
                2 * (param.horizon_steps + 1));
    } else {
      EXPECT_THROW(mpc.setOutputWeights(Vector2d::Ones()), std::logic_error);
      EXPECT_THROW(mpc.setOutputWeightsTerminal(Vector2d::Ones()),
                   std::logic_error);
      EXPECT_THROW((void)mpc.getOutputWeightsTerminal(), std::logic_error);
    }
  }
}

// num_outputs is positive exactly when the outputs are tracked, and a
// feedthrough needs tracked outputs
TEST(StateOutputCostModeTester, givenInconsistentOptions_Throws)
{
  using Mode = ampc::StateOutputCostMode;
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  for (const Mode mode : {Mode::States, Mode::Off}) {
    EXPECT_THROW(
        (ampc::MPC{n, m, param,
                   ampc::Options{.state_output_cost = mode, .num_outputs = 1}}),
        std::invalid_argument);
    EXPECT_THROW((ampc::MPC{n, m, param,
                            ampc::Options{.state_output_cost = mode,
                                          .use_output_feedthrough = true}}),
                 std::invalid_argument);
  }
  for (const Mode mode : {Mode::Outputs, Mode::StatesAndOutputs})
    EXPECT_THROW(
        (ampc::MPC{n, m, param, ampc::Options{.state_output_cost = mode}}),
        std::invalid_argument);
}

// ---- linear cost ------------------------------------------------------------

// The linear cost only adds to q, halved like the rest of the cost: q_x / 2 on
// the sparse states, Phi^T q_u / 2 on the control points (from the basis)
TEST(LinearCostTester, givenLinearCost_AddsOnlyToCostVector)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  const int T{param.horizon_steps};
  const VectorXd q_x{VectorXd::LinSpaced(n * T, -1.0, 2.0)};
  const VectorXd q_u{VectorXd::LinSpaced(m * T, 0.5, -0.5)};
  ampc::MPC with{n, m, param, ampc::Options{.use_linear_cost = true},
                 ampc::Formulation::Sparse};
  ampc::MPC without{n, m, param, ampc::Options{}, ampc::Formulation::Sparse};
  for (ampc::MPC* mpc : {&with, &without})
    setModel(*mpc);
  with.setLinearCostStateTrajectory(q_x);
  with.setLinearCostInputTrajectory(q_u);
  const ampc::QuadraticProgram a{assembled(with)}, b{assembled(without)};
  EXPECT_TRUE(expectEigenNear(MatrixXd(a.P), MatrixXd(b.P), 0.0));
  const int nc{m * param.num_control_points};
  EXPECT_TRUE(
      expectEigenNear((a.q - b.q).segment(nc, n * T).eval(), 0.5 * q_x, 1e-14));
  // Phi^T q_u per channel, interleaved like the control points
  const MatrixXd basis{denseBasis(param)};
  VectorXd expected_c{nc};
  for (int ch{0}; ch < m; ++ch) {
    VectorXd q_ch{T};
    for (int k{0}; k < T; ++k)
      q_ch(k) = q_u(k * m + ch);
    const VectorXd per_point{0.5 * basis.transpose() * q_ch};
    for (int j{0}; j < param.num_control_points; ++j)
      expected_c(j * m + ch) = per_point(j);
  }
  EXPECT_TRUE(expectEigenNear((a.q - b.q).head(nc).eval(), expected_c, 1e-12));
}

// With x_{k+1} = u_k and no other cost, each step minimizes Q x^2 + q x (or
// R u^2 + q u), so x = -q / (2 Q): the linear cost is weighted as documented,
// one to one with the quadratic terms
TEST(LinearCostTester, givenScalarCosts_OptimumIsDocumented)
{
  const int T{4};
  const double q{0.6};
  for (const ampc::Formulation formulation :
       {ampc::Formulation::Condensed, ampc::Formulation::Sparse}) {
    SCOPED_TRACE(formulation);
    ampc::MPC states{1, 1, T, ampc::Options{.use_linear_cost = true},
                     formulation};
    ampc::MPC inputs{
        1, 1, T,
        ampc::Options{.state_output_cost = ampc::StateOutputCostMode::Off,
                      .input_cost = ampc::InputCostMode::Trajectory,
                      .use_linear_cost = true},
        formulation};
    for (ampc::MPC* mpc : {&states, &inputs}) {
      mpc->setModelDiscrete(Eigen::Matrix<double, 1, 1>::Zero(),
                            Eigen::Matrix<double, 1, 1>::Ones(),
                            Eigen::Matrix<double, 1, 1>::Zero());
      mpc->setInputLimits(Eigen::VectorXd::Constant(1, -10.0),
                          Eigen::VectorXd::Constant(1, 10.0));
    }
    states.setStateWeights(Eigen::VectorXd::Constant(1, 2.0)); // Q = Q_f = 2
    states.setLinearCostState(Eigen::VectorXd::Constant(1, q));
    inputs.setInputWeights(Eigen::VectorXd::Constant(1, 3.0));
    inputs.setLinearCostInput(Eigen::VectorXd::Constant(1, q));
    for (ampc::MPC* mpc : {&states, &inputs}) {
      ampc::OSQPSettings settings{ampc::OSQPSolver::getRecommendedSettings()};
      settings.eps_abs = settings.eps_rel = 1e-9;
      settings.polishing = true;
      ASSERT_TRUE(mpc->initializeSolver(settings));
      ASSERT_EQ(mpc->solve(Eigen::VectorXd::Zero(1)),
                ampc::SolveStatus::Success);
    }
    VectorXd x{T}, u{T};
    states.getPredictedStateTrajectory(x);
    inputs.getInputTrajectory(u);
    EXPECT_TRUE(expectEigenNear(x, VectorXd::Constant(T, -q / 4.0), 1e-7));
    EXPECT_TRUE(expectEigenNear(u, VectorXd::Constant(T, -q / 6.0), 1e-7));
  }
}

TEST(LinearCostTester, givenLinearCost_FormulationsAgree)
{
  for (const ampc::Parameterization& param : parameterizations()) {
    SCOPED_TRACE("T = " + std::to_string(param.horizon_steps));
    std::vector<VectorXd> solutions;
    for (const ampc::Formulation f : formulations) {
      ampc::MPC mpc{n, m, param,
                    ampc::Options{.input_cost = ampc::InputCostMode::Trajectory,
                                  .use_linear_cost = true},
                    f};
      setModel(mpc);
      mpc.setLinearCostState(Vector3d{0.5, -0.3, 0.2});
      mpc.setLinearCostInput(Vector2d{0.4, -0.1});
      solutions.push_back(solveControlPoints(mpc));
    }
    EXPECT_TRUE(expectEigenNear(solutions[0], solutions[1], 1e-6));
  }
}

// The condensed formulation caches S^T q_x, so after q_x, the model, or x0
// change the QP matches one built from scratch with the new data
TEST(LinearCostTester, givenUpdates_MatchesFreshMPC)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  const int T{param.horizon_steps};
  const VectorXd q_x{VectorXd::LinSpaced(n * T, -1.0, 2.0)};
  Matrix3d Ad;
  Ad << 0.7, 0.2, 0.0, -0.1, 0.9, 0.0, 0.0, 0.3, 0.8;
  Matrix<double, 3, 2> Bd;
  Bd << 0.0, 0.1, 0.2, 0.0, 0.1, 0.1;
  const Vector3d x0_new{-0.3, 0.5, 0.2};
  for (const ampc::Formulation f : formulations)
    for (const ampc::ModelVariation model :
         {ampc::ModelVariation::TimeInvariant,
          ampc::ModelVariation::TimeVarying}) {
      SCOPED_TRACE(::testing::Message() << name(f) << ", " << model);
      const ampc::Options opts{.use_linear_cost = true, .model = model};
      ampc::MPC mpc{n, m, param, opts, f};
      setModel(mpc);
      mpc.setLinearCostState(Vector3d{0.5, -0.3, 0.2});
      (void)assembled(mpc);
      // q_x
      mpc.setLinearCostStateTrajectory(q_x);
      ampc::MPC fresh_q{n, m, param, opts, f};
      setModel(fresh_q);
      fresh_q.setLinearCostStateTrajectory(q_x);
      expectSameCost(mpc, fresh_q, 1e-12);
      // the model
      mpc.setModelDiscrete(Ad, Bd, Vector3d::Zero());
      ampc::MPC fresh_model{n, m, param, opts, f};
      setModel(fresh_model);
      fresh_model.setModelDiscrete(Ad, Bd, Vector3d::Zero());
      fresh_model.setLinearCostStateTrajectory(q_x);
      expectSameCost(mpc, fresh_model, 1e-12);
      // x0 only
      ampc::QuadraticProgram a, b;
      mpc.assembleQP(x0_new, a);
      fresh_model.assembleQP(x0_new, b);
      EXPECT_TRUE(expectEigenNear(a.q, b.q, 1e-12));
    }
}

// Economic use: with only a linear cost on the inputs, each input goes to the
// limit its cost favors
TEST(LinearCostTester, givenOnlyLinearInputCost_InputsGoToLimits)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  for (const ampc::Formulation f : formulations) {
    SCOPED_TRACE(name(f));
    ampc::MPC mpc{
        n, m, param,
        ampc::Options{.state_output_cost = ampc::StateOutputCostMode::Off,
                      .input_rate_cost = ampc::InputRateCostMode::Trajectory,
                      .use_linear_cost = true},
        f};
    setModel(mpc);
    mpc.setInputLimits(Vector2d{0.0, -1.0}, Vector2d{2.0, 1.0});
    mpc.setInputRateWeights(Vector2d::Constant(1e-3)); // regularization
    mpc.setLinearCostInput(Vector2d{1.0, -1.0});       // u_0 down, u_1 up
    (void)solveControlPoints(mpc);
    MatrixXd u{m, param.horizon_steps};
    mpc.getInputTrajectory(u);
    EXPECT_NEAR(u.row(0).cwiseAbs().maxCoeff(), 0.0, 1e-6);
    EXPECT_NEAR(u.row(1).minCoeff(), 1.0, 1e-6);
  }
}

TEST(LinearCostTester, givenLinearCostChange_OnlyReferencesPending)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  CostInspector mpc{n, m, param, ampc::Options{.use_linear_cost = true}};
  setModel(mpc);
  mpc.assemble(x0);
  ASSERT_TRUE(mpc.pending().empty());
  mpc.setLinearCostState(Vector3d::Ones());
  mpc.setLinearCostInput(Vector2d::Ones());
  EXPECT_EQ(mpc.pending(), ampc::detail::DataChange::References);
}

TEST(LinearCostTester, givenInvalidUse_Throws)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  ampc::MPC plain{n, m, param};
  EXPECT_THROW(plain.setLinearCostState(Vector3d::Ones()), std::logic_error);
  EXPECT_THROW(plain.setLinearCostInput(Vector2d::Ones()), std::logic_error);
  EXPECT_THROW((void)plain.getLinearCostStateTrajectory(), std::logic_error);
  ampc::MPC mpc{n, m, param, ampc::Options{.use_linear_cost = true}};
  EXPECT_THROW(mpc.setLinearCostState(Vector2d::Ones()), std::invalid_argument);
  EXPECT_THROW(mpc.setLinearCostInputTrajectory(VectorXd::Ones(m)),
               std::invalid_argument);
  mpc.setLinearCostInput(Vector2d{1.0, 2.0});
  EXPECT_DOUBLE_EQ(mpc.getLinearCostInputTrajectory()(m + 1), 2.0);
}

// ---- output cost ------------------------------------------------------------

// C = I, D = 0, W = W_f = Q, and y_ref = x_ref give the state cost: the k = 0
// term C x_0 is constant, and the terminal output weights x_T
TEST(OutputCostTester, givenIdentityOutputs_MatchesStateCost)
{
  const Vector3d Q{1.0, 2.0, 0.5};
  for (const ampc::Parameterization& param : parameterizations())
    for (const ampc::Formulation f : formulations) {
      SCOPED_TRACE(name(f) + ", T = " + std::to_string(param.horizon_steps));
      const int T{param.horizon_steps};
      const VectorXd x_ref{VectorXd::LinSpaced(n * T, -1.0, 1.0)};
      ampc::MPC states{n, m, param, ampc::Options{}, f};
      ampc::MPC outputs{
          n, m, param,
          ampc::Options{.state_output_cost = ampc::StateOutputCostMode::Outputs,
                        .num_outputs = n},
          f};
      for (ampc::MPC* mpc : {&states, &outputs})
        setModel(*mpc);
      states.setStateWeights(Q, Q);
      states.setReferenceStateTrajectory(x_ref);
      // Q_f = 0 without tracked states: W_f = W weights y_T = x_T instead
      outputs.setOutputMatrices(Matrix3d::Identity());
      outputs.setOutputWeights(Q);
      // y_ref,k = x_ref,k for k >= 1 (x_ref is x_1, ..., x_T); y_ref,0 only
      // enters a constant
      VectorXd y_ref{VectorXd::Zero(n * (T + 1))};
      y_ref.tail(n * T) = x_ref;
      outputs.setReferenceOutputTrajectory(y_ref);
      expectSameCost(states, outputs, 1e-10);
    }
}

// C = 0, D = I, W = R, and y_ref = u_ref give the input cost on the sampled
// inputs (k = 0 included): the D path alone
TEST(OutputCostTester, givenInputOutputs_MatchesInputTrajectoryCost)
{
  const Vector2d R{0.3, 2.0};
  for (const ampc::Parameterization& param : parameterizations())
    for (const ampc::Formulation f : formulations) {
      SCOPED_TRACE(name(f) + ", T = " + std::to_string(param.horizon_steps));
      const int T{param.horizon_steps};
      const VectorXd u_ref{VectorXd::LinSpaced(m * T, 0.5, -1.0)};
      ampc::MPC inputs{
          n, m, param,
          ampc::Options{.input_cost = ampc::InputCostMode::Trajectory}, f};
      ampc::MPC outputs{
          n, m, param,
          ampc::Options{.state_output_cost =
                            ampc::StateOutputCostMode::StatesAndOutputs,
                        .num_outputs = m,
                        .use_output_feedthrough = true},
          f};
      for (ampc::MPC* mpc : {&inputs, &outputs})
        setModel(*mpc);
      inputs.setInputWeights(R);
      inputs.setReferenceInputTrajectory(u_ref);
      outputs.setOutputMatrices(MatrixXd::Zero(m, n), Matrix2d::Identity());
      outputs.setOutputWeights(R);
      // the terminal output y_T = C x_T is zero
      VectorXd y_ref{VectorXd::Zero(m * (T + 1))};
      y_ref.head(m * T) = u_ref;
      outputs.setReferenceOutputTrajectory(y_ref);
      expectSameCost(inputs, outputs, 1e-10);
    }
}

// y_k = Ad x_k + Bd u_k is x_{k+1} (no offset), so outputs with C = Ad,
// D = Bd, and y_ref,k = x_ref,k+1 for k = 0, ..., T-1 give the state cost on
// x_1, ..., x_T with Q = Qf = W (W_f = 0, since y_T = Ad x_T is not a
// state of the horizon): the cross terms and both parts together. The
// condensed QPs are equal; the sparse ones differ off the dynamics, so their
// solutions are compared.
TEST(OutputCostTester, givenNextStateOutputs_MatchesStateCost)
{
  Matrix3d Ad;
  Ad << 0.9, 0.1, 0.0, -0.2, 0.8, 0.1, 0.05, 0.0, 0.95;
  Matrix<double, 3, 2> Bd;
  Bd << 0.1, 0.0, 0.05, 0.2, 0.0, 0.1;
  const Vector3d W{1.0, 2.0, 0.5};
  for (const ampc::Parameterization& param : parameterizations())
    for (const ampc::Formulation f : formulations) {
      SCOPED_TRACE(name(f) + ", T = " + std::to_string(param.horizon_steps));
      const int T{param.horizon_steps};
      const VectorXd x_ref{VectorXd::LinSpaced(n * T, -1.0, 1.0)};
      ampc::MPC states{n, m, param, ampc::Options{}, f};
      ampc::MPC outputs{
          n, m, param,
          ampc::Options{.state_output_cost = ampc::StateOutputCostMode::Outputs,
                        .num_outputs = n,
                        .use_output_feedthrough = true},
          f};
      for (ampc::MPC* mpc : {&states, &outputs})
        setModel(*mpc);
      states.setStateWeights(W, W);
      states.setReferenceStateTrajectory(x_ref);
      outputs.setOutputMatrices(Ad, Bd);
      outputs.setOutputWeights(W);
      outputs.setOutputWeightsTerminal(Vector3d::Zero());
      VectorXd y_ref{VectorXd::Zero(n * (T + 1))};
      y_ref.head(n * T) = x_ref;
      outputs.setReferenceOutputTrajectory(y_ref);
      if (f == ampc::Formulation::Condensed)
        expectSameCost(states, outputs, 1e-10);
      EXPECT_TRUE(expectEigenNear(solveControlPoints(states),
                                  solveControlPoints(outputs), 1e-6));
    }
}

// The terminal output cost 1/2 (C_T x_T - r_T)^T diag(W_f) (C_T x_T - r_T) is
// the terminal state weight Q_f = C_T^T diag(W_f) C_T plus the linear cost
// -C_T^T diag(W_f) r_T on x_T (up to a constant), with a shared C and a
// time-varying C_T that differs from the stage C_k
TEST(OutputCostTester, givenTerminalOutput_MatchesHandBuiltTerminalCost)
{
  Matrix<double, 2, 3> C_T;
  C_T << 1.0, 0.5, 0.0, 0.0, -0.3, 1.0;
  const Vector2d Wf{3.0, 0.5}, r_T{1.0, -0.4};
  const Matrix3d Qf{C_T.transpose() * Wf.asDiagonal() * C_T};
  for (const ampc::Parameterization& param : parameterizations())
    for (const ampc::Formulation f : formulations)
      for (const ampc::ModelVariation model :
           {ampc::ModelVariation::TimeInvariant,
            ampc::ModelVariation::TimeVarying}) {
        SCOPED_TRACE(::testing::Message()
                     << name(f) << ", T = " << param.horizon_steps << ", "
                     << model);
        const int T{param.horizon_steps};
        ampc::MPC outputs{n, m, param,
                          ampc::Options{.state_output_cost =
                                            ampc::StateOutputCostMode::Outputs,
                                        .num_outputs = 2,
                                        .model = model},
                          f};
        ampc::MPC hand{
            n, m, param,
            ampc::Options{.state_output_cost = ampc::StateOutputCostMode::Off,
                          .use_linear_cost = true,
                          .model = model},
            f};
        for (ampc::MPC* mpc : {&outputs, &hand})
          setModel(*mpc);
        if (model == ampc::ModelVariation::TimeVarying) {
          outputs.setOutputMatrices(Matrix<double, 2, 3>::Ones());
          outputs.setOutputMatrices(T, C_T);
        } else {
          outputs.setOutputMatrices(C_T);
        }
        outputs.setOutputWeights(Vector2d::Zero()); // the stage outputs
        outputs.setOutputWeightsTerminal(Wf);
        VectorXd y_ref{VectorXd::Constant(2 * (T + 1), 5.0)};
        y_ref.tail(2) = r_T;
        outputs.setReferenceOutputTrajectory(y_ref);
        hand.setStateWeightsTerminal(Qf);
        VectorXd q_x{VectorXd::Zero(n * T)};
        // the cross term of |C_T x_T - r_T|^2_Wf
        q_x.tail(n) = -2.0 * C_T.transpose() * Wf.asDiagonal() * r_T;
        hand.setLinearCostStateTrajectory(q_x);
        expectSameCost(outputs, hand, 1e-10);
      }
}

// The output cost adds to the state cost, and both formulations agree with
// every cost and a general output
TEST(OutputCostTester, givenEveryCost_FormulationsAgree)
{
  Matrix<double, 2, 3> C;
  C << 1.0, 0.5, 0.0, 0.0, -0.3, 1.0;
  Matrix2d D;
  D << 0.2, 0.0, 0.1, -0.4;
  for (const ampc::Parameterization& param : parameterizations()) {
    SCOPED_TRACE("T = " + std::to_string(param.horizon_steps));
    std::vector<VectorXd> solutions;
    for (const ampc::Formulation f : formulations) {
      ampc::MPC mpc{
          n, m, param,
          ampc::Options{.state_output_cost =
                            ampc::StateOutputCostMode::StatesAndOutputs,
                        .num_outputs = 2,
                        .use_output_feedthrough = true,
                        .input_cost = ampc::InputCostMode::Trajectory,
                        .input_rate_cost = ampc::InputRateCostMode::Trajectory,
                        .use_linear_cost = true},
          f};
      setModel(mpc);
      mpc.setReferenceState(Vector3d{0.5, 0.0, -0.5});
      mpc.setOutputMatrices(C, D);
      mpc.setOutputWeights(Vector2d{3.0, 0.5});
      mpc.setReferenceOutput(Vector2d{1.0, -0.4});
      mpc.setLinearCostInput(Vector2d{0.1, 0.0});
      solutions.push_back(solveControlPoints(mpc));
    }
    EXPECT_TRUE(expectEigenNear(solutions[0], solutions[1], 1e-6));
  }
}

// New output matrices and references applied after a solve give the QP of a
// freshly built MPC (the sparse blocks are reassigned, not added twice)
TEST(OutputCostTester, givenChanges_MatchFreshMPC)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  Matrix<double, 2, 3> C;
  C << 1.0, 0.5, 0.0, 0.0, -0.3, 1.0;
  Matrix2d D;
  D << 0.2, 0.0, 0.1, -0.4;
  const ampc::Options opts{.state_output_cost =
                               ampc::StateOutputCostMode::StatesAndOutputs,
                           .num_outputs = 2,
                           .use_output_feedthrough = true,
                           .use_linear_cost = true};
  auto set = [&](ampc::MPC& mpc, double s) {
    setModel(mpc);
    mpc.setOutputMatrices(s * C, s * D);
    mpc.setOutputWeights(Vector2d{s, 2.0 * s});
    mpc.setReferenceOutput(Vector2d{s, -s});
    mpc.setLinearCostState(Vector3d::Constant(0.1 * s));
  };
  for (const ampc::Formulation f : formulations) {
    SCOPED_TRACE(name(f));
    ampc::MPC changed{n, m, param, opts, f};
    set(changed, 1.0);
    ASSERT_TRUE(changed.initializeSolver(tightSettings()));
    ASSERT_EQ(changed.solve(x0), ampc::SolveStatus::Success);
    set(changed, 1.3);
    ASSERT_EQ(changed.solve(x0), ampc::SolveStatus::Success);
    EXPECT_TRUE(changed.isWithinSparsityPattern());
    ampc::MPC fresh{n, m, param, opts, f};
    set(fresh, 1.3);
    ASSERT_TRUE(fresh.initializeSolver(tightSettings()));
    ASSERT_EQ(fresh.solve(x0), ampc::SolveStatus::Success);
    const ampc::QuadraticProgram a{changed.getQP()}, b{fresh.getQP()};
    EXPECT_TRUE(expectEigenNear(MatrixXd(a.P), MatrixXd(b.P), 1e-12));
    EXPECT_TRUE(expectEigenNear(a.q, b.q, 1e-12));
  }
}

TEST(OutputCostTester, givenReferenceChange_OnlyReferencesPending)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  CostInspector mpc{
      n, m, param,
      ampc::Options{.state_output_cost =
                        ampc::StateOutputCostMode::StatesAndOutputs,
                    .num_outputs = 1}};
  setModel(mpc);
  mpc.setOutputMatrices(RowVector3d{1.0, 0.0, 0.5});
  mpc.assemble(x0);
  ASSERT_TRUE(mpc.pending().empty());
  mpc.setReferenceOutput(VectorXd::Ones(1));
  EXPECT_EQ(mpc.pending(), ampc::detail::DataChange::References);
  mpc.setOutputWeights(VectorXd::Constant(1, 2.0));
  EXPECT_TRUE(mpc.pending().has(ampc::detail::DataChange::Weights));
}

TEST(OutputCostTester, givenInvalidUse_Throws)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  EXPECT_THROW(
      (ampc::MPC{n, m, param,
                 ampc::Options{.state_output_cost =
                                   ampc::StateOutputCostMode::StatesAndOutputs,
                               .num_outputs = -1}}),
      std::invalid_argument);
  // num_outputs is positive exactly when the outputs are tracked
  EXPECT_THROW((ampc::MPC{n, m, param, ampc::Options{.num_outputs = 1}}),
               std::invalid_argument);
  EXPECT_THROW(
      (ampc::MPC{
          n, m, param,
          ampc::Options{.state_output_cost =
                            ampc::StateOutputCostMode::StatesAndOutputs}}),
      std::invalid_argument);
  ampc::MPC plain{n, m, param};
  EXPECT_THROW(plain.setOutputMatrices(RowVector3d::Ones()), std::logic_error);
  EXPECT_THROW(plain.setReferenceOutput(VectorXd::Ones(1)), std::logic_error);
  EXPECT_THROW((void)plain.getOutputWeights(), std::logic_error);

  // without inputs, D can not be set or read
  ampc::MPC states{
      n, m, param,
      ampc::Options{.state_output_cost =
                        ampc::StateOutputCostMode::StatesAndOutputs,
                    .num_outputs = 1}};
  EXPECT_THROW(
      states.setOutputMatrices(RowVector3d::Ones(), RowVector2d::Ones()),
      std::logic_error);
  EXPECT_THROW((void)states.getOutputInputMatrix(), std::logic_error);

  ampc::MPC mpc{n, m, param,
                ampc::Options{.state_output_cost =
                                  ampc::StateOutputCostMode::StatesAndOutputs,
                              .num_outputs = 1,
                              .use_output_feedthrough = true}};
  setModel(mpc);
  EXPECT_THROW(mpc.setOutputMatrices(Matrix3d::Identity()),
               std::invalid_argument);
  EXPECT_THROW(mpc.setOutputMatrices(RowVector3d::Ones(), RowVector3d::Ones()),
               std::invalid_argument);
  EXPECT_THROW(mpc.setOutputWeights(VectorXd::Constant(1, -1.0)),
               std::invalid_argument);
  EXPECT_THROW(mpc.setReferenceOutputTrajectory(VectorXd::Ones(2)),
               std::invalid_argument);
  // the output matrices are required before initializeSolver()
  EXPECT_THROW((void)mpc.initializeSolver(), std::logic_error);
  mpc.setOutputMatrices(RowVector3d{1.0, 0.0, 0.0});
  EXPECT_TRUE(mpc.initializeSolver());
  EXPECT_TRUE(expectEigenNear(mpc.getOutputInputMatrix(),
                              MatrixXd::Zero(1, m).eval(), 0.0));
}

// With ModelSparsity::InitialNonzeros (the default), the sparse output blocks
// track only what the nonzero entries of C and D at initialization can reach,
// like the model: the stretch x_1 - x_2 of three states has a 2 x 2 block per
// step instead of 3 x 3, and no input blocks without D. The solution matches
// tracking every entry, and an entry outside the pattern is reported.
TEST(OutputCostTester, givenInitialNonzeros_SparseTracksOutputStructure)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  const int T{param.horizon_steps};
  const ampc::Options opts{.state_output_cost =
                               ampc::StateOutputCostMode::StatesAndOutputs,
                           .num_outputs = 1,
                           .use_output_feedthrough = true};
  const RowVector3d stretch{1.0, -1.0, 0.0};
  CostInspector tracked{n, m, param, opts, ampc::Formulation::Sparse};
  CostInspector full{n, m, param, opts, ampc::Formulation::Sparse};
  CostInspector plain{n, m, param, {}, ampc::Formulation::Sparse};
  setModel(plain);
  for (ampc::MPC* mpc : {&tracked, &full}) {
    setModel(*mpc);
    mpc->setOutputMatrices(stretch);
    mpc->setOutputWeights(VectorXd::Constant(1, 5.0));
    mpc->setReferenceOutput(VectorXd::Constant(1, 0.2));
  }
  ASSERT_TRUE(plain.initializeSolver());
  ASSERT_TRUE(tracked.initializeSolver(tightSettings()));
  ASSERT_TRUE(
      full.initializeSolver(tightSettings(), ampc::ModelSparsity::Full));
  // the stretch adds one entry per step k = 1, ..., T-1, (x_1, x_2), to the
  // diagonal the state cost tracks, and couples two states in an output row,
  // so the terminal block above the diagonal is tracked too; every entry
  // adds the whole x_k blocks and the input blocks
  EXPECT_EQ(tracked.patternP() - plain.patternP(), T - 1 + n * (n - 1) / 2);
  EXPECT_GT(full.patternP(), tracked.patternP() + (T - 1) * n * m);
  ASSERT_EQ(tracked.solve(x0), ampc::SolveStatus::Success);
  ASSERT_EQ(full.solve(x0), ampc::SolveStatus::Success);
  VectorXd c_tracked{m * param.num_control_points}, c_full{c_tracked.size()};
  tracked.getInputControlPoints(c_tracked);
  full.getInputControlPoints(c_full);
  EXPECT_TRUE(expectEigenNear(c_tracked, c_full, 1e-6));
  EXPECT_TRUE(tracked.isWithinSparsityPattern());
#ifdef NDEBUG
  // a D that was zero at initialization (Debug builds assert in the setter)
  tracked.setOutputMatrices(stretch, RowVector2d{0.5, 0.0});
  EXPECT_FALSE(tracked.isWithinSparsityPattern());
#endif
}

// The sparse formulation tracks the terminal state block above the diagonal
// only for a dense Q_f at initialization, so a diagonal Q_f costs OSQP no fill
// in the x_T block; a dense Q_f set after a diagonal one is reported
TEST(OutputCostTester, givenDiagonalQf_SparseTracksNoTerminalBlock)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  Matrix3d Qf;
  Qf << 2.0, 0.5, 0.0, 0.5, 2.0, 0.1, 0.0, 0.1, 2.0;
  for (const ampc::ModelSparsity sparsity :
       {ampc::ModelSparsity::InitialNonzeros, ampc::ModelSparsity::Full}) {
    CostInspector diagonal{n, m, param, {}, ampc::Formulation::Sparse};
    CostInspector dense{n, m, param, {}, ampc::Formulation::Sparse};
    for (ampc::MPC* mpc : {&diagonal, &dense})
      setModel(*mpc);
    dense.setStateWeightsTerminal(Qf);
    ASSERT_TRUE(diagonal.initializeSolver(tightSettings(), sparsity));
    ASSERT_TRUE(dense.initializeSolver(tightSettings(), sparsity));
    EXPECT_EQ(dense.patternP() - diagonal.patternP(), n * (n - 1) / 2);
    EXPECT_TRUE(diagonal.isWithinSparsityPattern());
    EXPECT_TRUE(dense.isWithinSparsityPattern());
#ifdef NDEBUG
    // Debug builds assert in the setter
    diagonal.setStateWeightsTerminal(Qf);
    EXPECT_FALSE(diagonal.isWithinSparsityPattern());
#endif
  }
}

// Without a feedthrough, ModelSparsity::Full tracks no input entries for the
// output cost: only the upper triangle of each x_k block, k = 1, ..., T,
// beyond the diagonal the state cost tracks (plain, with a diagonal Q_f, does
// not track x_T's). With inputs, a D of zeros is still tracked. Both give the
// same solution.
TEST(OutputCostTester, givenStatesOnly_FullTracksNoInputEntries)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  const int T{param.horizon_steps};
  const RowVector3d stretch{1.0, -1.0, 0.0};
  CostInspector plain{n, m, param, {}, ampc::Formulation::Sparse};
  CostInspector states{
      n, m, param,
      ampc::Options{.state_output_cost =
                        ampc::StateOutputCostMode::StatesAndOutputs,
                    .num_outputs = 1},
      ampc::Formulation::Sparse};
  CostInspector inputs{
      n, m, param,
      ampc::Options{.state_output_cost =
                        ampc::StateOutputCostMode::StatesAndOutputs,
                    .num_outputs = 1,
                    .use_output_feedthrough = true},
      ampc::Formulation::Sparse};
  setModel(plain);
  for (ampc::MPC* mpc : {&states, &inputs}) {
    setModel(*mpc);
    mpc->setOutputMatrices(stretch);
    mpc->setOutputWeights(VectorXd::Constant(1, 5.0));
    mpc->setReferenceOutput(VectorXd::Constant(1, 0.2));
  }
  for (ampc::MPC* mpc : {&plain, &states, &inputs})
    ASSERT_TRUE(
        mpc->initializeSolver(tightSettings(), ampc::ModelSparsity::Full));
  EXPECT_EQ(states.patternP() - plain.patternP(), T * n * (n - 1) / 2);
  EXPECT_GT(inputs.patternP(), states.patternP() + (T - 1) * n * m);
  ASSERT_EQ(states.solve(x0), ampc::SolveStatus::Success);
  ASSERT_EQ(inputs.solve(x0), ampc::SolveStatus::Success);
  VectorXd c_states{m * param.num_control_points}, c_inputs{c_states.size()};
  states.getInputControlPoints(c_states);
  inputs.getInputControlPoints(c_inputs);
  EXPECT_TRUE(expectEigenNear(c_states, c_inputs, 1e-6));
  EXPECT_TRUE(states.isWithinSparsityPattern());
}
