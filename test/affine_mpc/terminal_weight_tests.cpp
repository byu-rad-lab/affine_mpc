#include "affine_mpc/discretizer.hpp"
#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/parameterization.hpp"
#include "affine_mpc/quadratic_program.hpp"
#include "affine_mpc/riccati.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <stdexcept>

#include "utils.hpp"

using namespace Eigen;
namespace ampc = affine_mpc;

namespace {

constexpr int n{2}, m{1}, T{10};
const Vector2d Q_diag{1.0, 0.1};
constexpr double r{1e-2};

// the mass-spring-damper of the other tests, discretized at 0.1 s
struct Model
{
  MatrixXd Ad{n, n}, Bd{n, m};
  VectorXd wd{n};
  Model()
  {
    Matrix2d A;
    A << 0, 1, -0.6, -0.1;
    ampc::Discretizer{n, m}.discretize(A, Vector2d{0, 0.2}, Vector2d::Zero(),
                                       0.1, Ad, Bd, wd);
  }
};

std::unique_ptr<ampc::MPC>
makeMPC(const ampc::Formulation formulation,
        const ampc::InputCostMode input_cost = ampc::InputCostMode::Trajectory)
{
  auto mpc{std::make_unique<ampc::MPC>(
      n, m, ampc::Parameterization::linearInterp(T, 4),
      ampc::Options{.input_cost = input_cost}, formulation)};
  const Model model;
  mpc->setModelDiscrete(model.Ad, model.Bd, model.wd);
  mpc->setInputLimits(VectorXd::Constant(m, -1.0), VectorXd::Constant(m, 1.0));
  mpc->setStateWeights(Q_diag);
  mpc->setInputWeights(VectorXd::Constant(m, r));
  mpc->setReferenceState(Vector2d{1.0, 0.0});
  return mpc;
}

// The DARE for the model and weights of makeMPC()
MatrixXd dare()
{
  const Model model;
  return ampc::solveDARE(model.Ad, model.Bd, MatrixXd{Q_diag.asDiagonal()},
                         MatrixXd::Constant(m, m, r));
}

const ampc::Formulation kFormulations[]{ampc::Formulation::Condensed,
                                        ampc::Formulation::Sparse};

} // namespace

TEST(TerminalWeightTester, givenDenseQf_GetterReturnsIt)
{
  const auto owned{makeMPC(ampc::Formulation::Condensed)};
  ampc::MPC& mpc{*owned};
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                              MatrixXd{Q_diag.asDiagonal()}, 0.0));
  const MatrixXd Qf{dare()};
  mpc.setStateWeightsTerminal(Qf);
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(), Qf, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeights(), VectorXd{Q_diag}, 0.0));

  // a diagonal replaces it, and setStateWeights(Q) resets it to Q
  mpc.setStateWeightsTerminal(Vector2d{3.0, 4.0});
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                              MatrixXd{Vector2d{3.0, 4.0}.asDiagonal()}, 0.0));
  mpc.setStateWeightsTerminal(Qf);
  mpc.setStateWeights(Q_diag);
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                              MatrixXd{Q_diag.asDiagonal()}, 0.0));
}

TEST(TerminalWeightTester, givenQfInEverySetter_SetsIt)
{
  const auto owned{makeMPC(ampc::Formulation::Condensed)};
  ampc::MPC& mpc{*owned};
  const Vector2d Q2{2.0, 0.2};
  const MatrixXd Qf{dare()};
  mpc.setStateWeights(Q2, Qf);
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeights(), VectorXd{Q2}, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(), Qf, 0.0));
  mpc.setStateWeights(Q_diag, Vector2d{3.0, 4.0});
  mpc.setInputWeights(VectorXd::Constant(m, 2 * r));
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeights(), VectorXd{Q_diag}, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getInputWeights(),
                              VectorXd::Constant(m, 2 * r), 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                              MatrixXd{Vector2d{3.0, 4.0}.asDiagonal()}, 0.0));
}

TEST(TerminalWeightTester, givenInvalidQf_Throws)
{
  const auto owned{makeMPC(ampc::Formulation::Condensed)};
  ampc::MPC& mpc{*owned};
  expectInvalidArgumentWithMessage(
      [&] { mpc.setStateWeightsTerminal(MatrixXd::Identity(3, 3)); },
      "[MPC::setStateWeightsTerminal] Qf must be 2x1 (its diagonal) or 2x2, "
      "got 3x3.");
  expectInvalidArgumentWithMessage(
      [&] { mpc.setStateWeightsTerminal(RowVector2d{1.0, 1.0}); },
      "Qf must be 2x1 (its diagonal) or 2x2, got 1x2.");
  expectInvalidArgumentWithMessage(
      [&] { mpc.setStateWeights(Q_diag, Vector3d::Ones()); },
      "[MPC::setStateWeights] Qf must be 2x1");
  expectInvalidArgumentWithMessage(
      [&] { mpc.setStateWeightsTerminal(Vector2d{1.0, -1.0}); },
      "Qf must have a non-negative diagonal.");
  Matrix2d Qf;
  Qf << 1.0, 0.0, 0.0, -1.0; // diagonal
  expectInvalidArgumentWithMessage([&] { mpc.setStateWeightsTerminal(Qf); },
                                   "Qf must have a non-negative diagonal.");
  Qf << 1.0, 0.5, 0.4, 1.0;
  expectInvalidArgumentWithMessage([&] { mpc.setStateWeightsTerminal(Qf); },
                                   "Qf must be symmetric.");
  Qf << 1.0, 2.0, 2.0, 1.0;
  expectInvalidArgumentWithMessage([&] { mpc.setStateWeightsTerminal(Qf); },
                                   "Qf must be positive semidefinite.");
  Qf << 1.0, 0.0, 0.0, std::numeric_limits<double>::infinity();
  expectInvalidArgumentWithMessage([&] { mpc.setStateWeightsTerminal(Qf); },
                                   "Qf must be finite.");
  // a failed setter leaves the weights unchanged
  EXPECT_THROW(mpc.setStateWeights(Vector2d{5.0, 5.0}, Vector2d{1.0, -1.0}),
               std::invalid_argument);
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeights(), VectorXd{Q_diag}, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                              MatrixXd{Q_diag.asDiagonal()}, 0.0));
  // semidefinite and symmetric up to round-off are accepted
  Qf << 1.0, 1.0, 1.0 + 1e-14, 1.0;
  EXPECT_NO_THROW(mpc.setStateWeightsTerminal(Qf));
  EXPECT_TRUE(expectEigenNear(mpc.getStateWeightsTerminal(),
                              mpc.getStateWeightsTerminal().transpose(), 0.0));
}

TEST(TerminalWeightTester, givenDiagonalQfMatrix_QPIsUnchangedBitForBit)
{
  const Vector2d Qf_diag{5.0, 0.5};
  const Vector2d x0{0.3, -0.1};
  for (const ampc::Formulation formulation : kFormulations) {
    SCOPED_TRACE(::testing::Message() << "formulation=" << formulation);
    const auto diag_owned{makeMPC(formulation)},
        matrix_owned{makeMPC(formulation)};
    ampc::MPC& diag{*diag_owned};
    ampc::MPC& matrix{*matrix_owned};
    diag.setStateWeights(Q_diag, Qf_diag);
    matrix.setStateWeightsTerminal(MatrixXd{Qf_diag.asDiagonal()});
    ampc::QuadraticProgram qp_diag, qp_matrix;
    diag.assembleQP(x0, qp_diag);
    matrix.assembleQP(x0, qp_matrix);
    EXPECT_TRUE(
        expectEigenNear(MatrixXd{qp_matrix.P}, MatrixXd{qp_diag.P}, 0.0));
    EXPECT_TRUE(expectEigenNear(qp_matrix.q, qp_diag.q, 0.0));

    // and a dense Qf followed by a diagonal one leaves no trace
    matrix.setStateWeightsTerminal(dare());
    matrix.assembleQP(x0, qp_matrix);
    matrix.setStateWeights(Q_diag, Qf_diag);
    matrix.assembleQP(x0, qp_matrix);
    EXPECT_TRUE(
        expectEigenNear(MatrixXd{qp_matrix.P}, MatrixXd{qp_diag.P}, 0.0));
    EXPECT_TRUE(expectEigenNear(qp_matrix.q, qp_diag.q, 0.0));
  }
}

TEST(TerminalWeightTester, givenDenseQf_SparseQPHasItOnTheTerminalState)
{
  const auto owned{makeMPC(ampc::Formulation::Sparse)};
  ampc::MPC& mpc{*owned};
  const MatrixXd Qf{dare()};
  const Vector2d r_T{1.0, 0.0};
  mpc.setStateWeightsTerminal(Qf);
  ampc::QuadraticProgram qp;
  mpc.assembleQP(Vector2d{0.3, -0.1}, qp);
  const int x_T{static_cast<int>(qp.P.rows()) - n}; // no slack variables
  const MatrixXd P{qp.P};
  EXPECT_TRUE(expectEigenNear(P.block(x_T, x_T, n, n), Qf, 1e-14));
  EXPECT_TRUE(
      expectEigenNear(qp.q.tail(n), VectorXd{-Qf * r_T}, 1e-14 * Qf.norm()));
}

TEST(TerminalWeightTester, givenDenseQf_CondensedAndSparseAgree)
{
  const Vector2d x0{0.3, -0.1};
  for (const ampc::InputCostMode mode :
       {ampc::InputCostMode::ControlPoints, ampc::InputCostMode::Trajectory}) {
    SCOPED_TRACE(::testing::Message() << "input_cost=" << mode);
    VectorXd x_traj[2]{VectorXd{n * T}, VectorXd{n * T}};
    VectorXd x_traj_diag{n * T};
    for (int i{0}; i < 2; ++i) {
      const auto owned{makeMPC(kFormulations[i], mode)};
      ampc::MPC& mpc{*owned};
      mpc.setStateWeightsTerminal(dare());
      auto settings{ampc::OSQPSolver::getRecommendedSettings(true)};
      ASSERT_TRUE(mpc.initializeSolver(settings));
      ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
      mpc.getPredictedStateTrajectory(x_traj[i]);
      if (i == 0) {
        // the dense terminal weight changes the solution
        mpc.setStateWeights(Q_diag);
        ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
        mpc.getPredictedStateTrajectory(x_traj_diag);
        EXPECT_GT((x_traj_diag - x_traj[0]).cwiseAbs().maxCoeff(), 1e-2);
      }
    }
    EXPECT_TRUE(expectEigenNear(x_traj[0], x_traj[1], 1e-6));
  }
}

TEST(TerminalWeightTester, givenDenseQfBeforeInitialization_LaterQfSolvesSame)
{
  // a dense Q_f at initialization makes both formulations track its
  // off-diagonal entries, so a different dense Q_f may be set later
  const Vector2d x0{0.3, -0.1};
  for (const ampc::Formulation formulation : kFormulations) {
    SCOPED_TRACE(::testing::Message() << "formulation=" << formulation);
    const auto before_owned{makeMPC(formulation)},
        after_owned{makeMPC(formulation)};
    ampc::MPC& before{*before_owned};
    ampc::MPC& after{*after_owned};
    before.setStateWeightsTerminal(dare());
    after.setStateWeightsTerminal(MatrixXd{dare() + MatrixXd::Ones(n, n)});
    auto settings{ampc::OSQPSolver::getRecommendedSettings(true)};
    ASSERT_TRUE(before.initializeSolver(settings));
    ASSERT_TRUE(after.initializeSolver(settings));
    after.setStateWeightsTerminal(dare());
    ASSERT_EQ(before.solve(x0), ampc::SolveStatus::Success);
    ASSERT_EQ(after.solve(x0), ampc::SolveStatus::Success);
    EXPECT_TRUE(after.isWithinSparsityPattern());
    VectorXd u_before{m}, u_after{m};
    before.getNextInput(u_before);
    after.getNextInput(u_after);
    EXPECT_TRUE(expectEigenNear(u_after, u_before, 1e-6));
  }
}
