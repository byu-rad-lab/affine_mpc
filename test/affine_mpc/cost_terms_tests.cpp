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

// ---- StateCostMode ----------------------------------------------------------

// Without the stage cost, the QP is the one with Q = 0 and the same terminal
// weight (a dense Qf, so its off-diagonal part is checked too); the condensed
// formulation skips the rows before x_T in each of its products
TEST(StateCostModeTester, givenOff_MatchesZeroStageWeights)
{
  Matrix3d Qf;
  Qf << 2.0, 0.3, 0.0, 0.3, 1.0, 0.1, 0.0, 0.1, 1.5;
  for (const ampc::Parameterization& param : parameterizations())
    for (const ampc::Formulation f : formulations) {
      SCOPED_TRACE(name(f) + ", T = " + std::to_string(param.horizon_steps));
      ampc::MPC off{n, m, param,
                    ampc::Options{.state_cost = ampc::StateCostMode::Off}, f};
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

TEST(StateCostModeTester, givenOff_TerminalWeightDefaultsToZero)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  ampc::MPC off{n, m, param,
                ampc::Options{.state_cost = ampc::StateCostMode::Off}};
  EXPECT_TRUE(expectEigenNear(off.getStateWeightsTerminal(),
                              Matrix3d::Zero().eval(), 0.0));
  EXPECT_THROW(off.setStateWeights(Vector3d::Ones()), std::logic_error);
  EXPECT_THROW(off.setStateWeights(Vector3d::Ones(), Vector3d::Ones()),
               std::logic_error);
  EXPECT_THROW(off.setWeights(Vector3d::Ones(), Vector2d::Ones()),
               std::logic_error);
  EXPECT_THROW((void)off.getStateWeights(), std::logic_error);
  off.setStateWeightsTerminal(Vector3d::Ones()); // still allowed
}

// ---- linear cost ------------------------------------------------------------

// The linear cost only adds to q: q_x on the sparse states, Phi^T q_u on the
// control points (from the basis), and the condensed and sparse solutions agree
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
      expectEigenNear((a.q - b.q).segment(nc, n * T).eval(), q_x, 1e-14));
  // Phi^T q_u per channel, interleaved like the control points
  const MatrixXd basis{denseBasis(param)};
  VectorXd expected_c{nc};
  for (int ch{0}; ch < m; ++ch) {
    VectorXd q_ch{T};
    for (int k{0}; k < T; ++k)
      q_ch(k) = q_u(k * m + ch);
    const VectorXd per_point{basis.transpose() * q_ch};
    for (int j{0}; j < param.num_control_points; ++j)
      expected_c(j * m + ch) = per_point(j);
  }
  EXPECT_TRUE(expectEigenNear((a.q - b.q).head(nc).eval(), expected_c, 1e-12));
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

// Economic use: with only a linear cost on the inputs, each input goes to the
// limit its cost favors
TEST(LinearCostTester, givenOnlyLinearInputCost_InputsGoToLimits)
{
  const auto param{ampc::Parameterization::bspline(12, 2, 5)};
  for (const ampc::Formulation f : formulations) {
    SCOPED_TRACE(name(f));
    ampc::MPC mpc{n, m, param,
                  ampc::Options{.state_cost = ampc::StateCostMode::Off,
                                .use_input_rate_cost = true,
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
