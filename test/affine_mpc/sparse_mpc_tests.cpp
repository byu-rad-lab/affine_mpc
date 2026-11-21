#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/parameterization.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "utils.hpp"

using namespace Eigen;
namespace ampc = affine_mpc;

// Tests are done with a Mass-Spring-Damper system (2 states, 1 input)
class SparseMPCProtectedTester : public affine_mpc::MPC
{
public:
  SparseMPCProtectedTester(int n,
                           int m,
                           const affine_mpc::Parameterization& param,
                           const affine_mpc::Options& opts = {}) :
      MPC{n, m, param, opts, affine_mpc::Formulation::Sparse}
  {}

  void setModel()
  {
    Matrix2d A;
    Vector2d B, w;
    A << 0, 1, -0.6, -0.1;
    B << 0, 0.2;
    w.setZero();
    setModelContinuous2Discrete(A, B, w, 0.1);
  }

  void updateQPTerms(const Ref<const VectorXd>& x0) { (void)qpUpdateX0(x0); }

  auto getAd() const { return readModel(*this).Ad; }
  auto getBd() const { return readModel(*this).Bd; }
  auto getWd() const { return readModel(*this).wd; }
  auto getP() const { return getQPCostMatrix(); }
  auto getQ() const { return this->qp().q; }
  auto getA() const { return denseA(this->qp()); }
  auto getL() const { return this->qp().l; }
  auto getU() const { return this->qp().u; }
};

// ---- Constraint tests ------------------------------------------------------

TEST(SparseMPCProtectedTester, givenModel_FormsModelConstraintsCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{n, m,
                               ampc::Parameterization::linearInterp(T, nc)};
  mpc.setModel();
  mpc.updateQPTerms(Vector2d::Zero()); // the setter only stores the model

  const MatrixXd A = mpc.getA();
  const int ctrls_dim = m * nc;
  const int x_traj_dim = n * T;
  const int total_cols = ctrls_dim + x_traj_dim;
  const int total_rows = x_traj_dim   // model constraints
                         + ctrls_dim; // input saturation

  ASSERT_EQ(A.rows(), total_rows);
  ASSERT_EQ(A.cols(), total_cols);

  const MatrixXd A_model = A.topRows(x_traj_dim);

  const MatrixXd Ad = mpc.getAd();
  const MatrixXd Bd = mpc.getBd();
  const MatrixXd In = MatrixXd::Identity(n, n);
  const MatrixXd zeroA = MatrixXd::Zero(n, n);
  const MatrixXd zeroB = MatrixXd::Zero(n, m);

  MatrixXd A_test{x_traj_dim, total_cols};
  // clang-format off
  A_test.block(0, 0, x_traj_dim, ctrls_dim) << Bd,     zeroB,  zeroB,
                                               0.5*Bd, 0.5*Bd, zeroB,
                                               zeroB,  Bd,     zeroB,
                                               zeroB,  0.5*Bd, 0.5*Bd,
                                               zeroB,  zeroB,  Bd;

  A_test.block(0, ctrls_dim, x_traj_dim, x_traj_dim) <<
      -In,    zeroA, zeroA, zeroA, zeroA,
       Ad,   -In,    zeroA, zeroA, zeroA,
       zeroA, Ad,   -In,    zeroA, zeroA,
       zeroA, zeroA, Ad,   -In,    zeroA,
       zeroA, zeroA, zeroA, Ad,   -In;
  // clang-format on

  ASSERT_TRUE(expectEigenNear(A_model, A_test, 1e-15));

  const Vector2d x0{0, 1.0};
  mpc.updateQPTerms(x0); // to update l_ and u_ with model constraints

  const VectorXd l_model = mpc.getL().head(x_traj_dim);
  const VectorXd u_model = mpc.getU().head(x_traj_dim);
  const VectorXd wd = mpc.getWd();

  VectorXd l_test{x_traj_dim}, u_test{x_traj_dim};
  l_test << -(Ad * x0 + wd), -wd, -wd, -wd, -wd;
  u_test = l_test;

  ASSERT_TRUE(expectEigenNear(l_model, l_test, 1e-15));
  ASSERT_TRUE(expectEigenNear(u_model, u_test, 1e-15));
}

TEST(SparseMPCProtectedTester,
     givenInputLimits_FormsSaturationConstraintsCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{n, m,
                               ampc::Parameterization::linearInterp(T, nc)};
  mpc.setModel();

  // update l_ and u_ with input limits
  const VectorXd u_min = VectorXd::Zero(m);
  const VectorXd u_max = VectorXd::Constant(m, 3.0);
  mpc.setInputLimits(u_min, u_max);
  mpc.updateQPTerms(VectorXd::Zero(n));

  // test shape of input saturation portion of A
  const MatrixXd A_sat = mpc.getA().bottomRows(m * nc);
  ASSERT_EQ(A_sat.cols(), m * nc + n * T);

  // test values of input saturation portion of A
  const MatrixXd A_sat_test = MatrixXd::Identity(m * nc, A_sat.cols());
  ASSERT_TRUE(expectEigenNear(A_sat, A_sat_test, 1e-15));

  // test values of l_ and u_ for input saturation constraints
  const VectorXd l_sat = mpc.getL().tail(m * nc);
  const VectorXd u_sat = mpc.getU().tail(m * nc);
  const VectorXd l_sat_test = u_min.replicate(nc, 1);
  const VectorXd u_sat_test = u_max.replicate(nc, 1);
  ASSERT_TRUE(expectEigenNear(l_sat, l_sat_test, 1e-15));
  ASSERT_TRUE(expectEigenNear(u_sat, u_sat_test, 1e-15));
}

TEST(SparseMPCProtectedTester,
     givenInputTrajSat_FormsInputSaturationConstraintsCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3}, deg{2};
  const auto param{ampc::Parameterization::bspline(T, deg, nc)};
  const ampc::Options opts{.input_bounds = ampc::InputBoundMode::Trajectory};
  SparseMPCProtectedTester mpc{n, m, param, opts};
  SparseMPCProtectedTester mpc_no_sat{n, m, param};
  mpc.setModel();
  mpc_no_sat.setModel();
  mpc.updateQPTerms(Vector2d::Zero()); // the setter only stores the model
  mpc_no_sat.updateQPTerms(Vector2d::Zero());

  const int x_traj_dim{n * T}, ctrls_dim{m * nc};
  const MatrixXd A = mpc.getA();
  ASSERT_EQ(A.rows(), x_traj_dim + m * T);

  // model constraint rows must be unaffected by input trajectory saturation
  const MatrixXd A_model = A.topRows(x_traj_dim);
  const MatrixXd A_model_expected = mpc_no_sat.getA().topRows(x_traj_dim);
  ASSERT_TRUE(expectEigenNear(A_model, A_model_expected, 1e-15));

  // this only works for m = 1 and nc = deg+1, otherwise each weight is
  // multiplied by I(m,m) or 0(m,m)
  const MatrixXd A_sat = A.bottomRows(m * T);
  const MatrixXd A_sat_expected =
      mpc.getParameterization().band_weights.transpose();
  const MatrixXd A_sat_ctrls = A_sat.leftCols(ctrls_dim);
  ASSERT_TRUE(expectEigenNear(A_sat_ctrls, A_sat_expected, 1e-15));
  ASSERT_TRUE(A_sat.rightCols(x_traj_dim).isZero());
}

TEST(SparseMPCProtectedTester, givenSlewRate_FormsSlewConstraintsCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.slew_bounds = ampc::SlewBoundMode::ControlPoints}};
  mpc.setModel();

  VectorXd slew{1};
  slew << 0.5;
  mpc.setSlewRate(slew);
  mpc.updateQPTerms(VectorXd::Zero(n)); // to update l_ and u_

  const MatrixXd A = mpc.getA();
  const int ctrls_dim = m * nc;
  const int x_traj_dim = n * T;
  const int slew_rows = ctrls_dim - m; // nc-1 slew constraints

  // Slew rate block starts at x_traj_dim + ctrls_dim
  const int slew_start = x_traj_dim + ctrls_dim;
  ASSERT_EQ(A.rows(), slew_start + slew_rows);

  // test values of slew rate portion of A
  const MatrixXd A_slew = A.bottomRows(slew_rows);
  MatrixXd A_slew_test = MatrixXd::Zero(slew_rows, A.cols());
  A_slew_test.diagonal().setConstant(-1.0);
  A_slew_test.rightCols(A.cols() - m).diagonal().setConstant(1.0);
  ASSERT_TRUE(expectEigenNear(A_slew, A_slew_test, 1e-15));

  // test values of l_ and u_ for slew rate constraints
  const VectorXd l_slew = mpc.getL().tail(slew_rows);
  const VectorXd ctrls_slew = mpc.getU().tail(slew_rows);
  VectorXd l_slew_test{slew_rows}, ctrls_slew_test{slew_rows};
  // linear segments of 2 samples: |c_i - c_{i-1}| <= 2 slew
  l_slew_test << -2.0 * slew, -2.0 * slew;
  ctrls_slew_test << 2.0 * slew, 2.0 * slew;
  ASSERT_TRUE(expectEigenNear(l_slew, l_slew_test, 1e-15));
  ASSERT_TRUE(expectEigenNear(ctrls_slew, ctrls_slew_test, 1e-15));
}

TEST(SparseMPCProtectedTester,
     givenStateSaturation_FormsStateSaturationConstraintsCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.state_bounds = ampc::StateBoundMode::Hard}};
  mpc.setModel();

  const Vector2d x_min{-1.0, -5.0}, x_max{3.0, 5.0};
  mpc.setStateLimits(x_min, x_max);
  mpc.updateQPTerms(VectorXd::Zero(n)); // to update l_ and u_

  const MatrixXd A = mpc.getA();
  const int ctrls_dim = m * nc;
  const int x_traj_dim = n * T;
  const int x_sat_start = x_traj_dim + ctrls_dim;

  // test shape of A
  ASSERT_EQ(A.rows(), x_sat_start + x_traj_dim);
  ASSERT_EQ(A.cols(), ctrls_dim + x_traj_dim);

  // test values of state saturation portion of A
  const MatrixXd A_sat = A.bottomRows(x_traj_dim);
  MatrixXd A_sat_test{x_traj_dim, ctrls_dim + x_traj_dim};
  A_sat_test << MatrixXd::Zero(x_traj_dim, ctrls_dim),
      MatrixXd::Identity(x_traj_dim, x_traj_dim);
  ASSERT_TRUE(expectEigenNear(A_sat, A_sat_test, 1e-15));

  // test values of l_ and u_ for state saturation constraints
  const VectorXd l_sat = mpc.getL().tail(x_traj_dim);
  const VectorXd u_sat = mpc.getU().tail(x_traj_dim);
  const VectorXd l_sat_test = x_min.replicate(T, 1);
  const VectorXd u_sat_test = x_max.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(l_sat, l_sat_test, 1e-15));
  ASSERT_TRUE(expectEigenNear(u_sat, u_sat_test, 1e-15));
}

TEST(SparseMPCProtectedTester,
     givenSlewRateAndStateSaturation_FormsConstraintsCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.slew_bounds = ampc::SlewBoundMode::ControlPoints,
                    .state_bounds = ampc::StateBoundMode::Hard}};
  mpc.setModel();

  VectorXd slew{1};
  slew << 0.5;
  mpc.setSlewRate(slew);

  Vector2d x_min{-1.0, -5.0}, x_max{3.0, 5.0};
  mpc.setStateLimits(x_min, x_max);

  mpc.updateQPTerms(VectorXd::Zero(n)); // to update l_ and u_

  const MatrixXd A = mpc.getA();
  const int ctrls_dim = m * nc;
  const int x_traj_dim = n * T;
  const int slew_rows = ctrls_dim - m; // nc-1 slew constraints
  const int slew_start = x_traj_dim + ctrls_dim;
  const int x_sat_start = slew_start + slew_rows;

  // test shape of A
  ASSERT_EQ(A.rows(), x_sat_start + x_traj_dim);
  ASSERT_EQ(A.cols(), ctrls_dim + x_traj_dim);

  // test values of state saturation portion of A
  const MatrixXd A_sat = A.bottomRows(x_traj_dim);
  MatrixXd A_sat_test{x_traj_dim, ctrls_dim + x_traj_dim};
  A_sat_test << MatrixXd::Zero(x_traj_dim, ctrls_dim),
      MatrixXd::Identity(x_traj_dim, x_traj_dim);
  ASSERT_TRUE(expectEigenNear(A_sat, A_sat_test, 1e-15));

  // test values of slew rate portion of A
  const MatrixXd A_slew = A.middleRows(slew_start, slew_rows);
  MatrixXd A_slew_test = MatrixXd::Zero(slew_rows, A.cols());
  A_slew_test.diagonal().setConstant(-1.0);
  A_slew_test.rightCols(A.cols() - m).diagonal().setConstant(1.0);
  ASSERT_TRUE(expectEigenNear(A_slew, A_slew_test, 1e-15));

  // test values of l_ and u_ for state saturation constraints
  const VectorXd l_sat = mpc.getL().tail(x_traj_dim);
  const VectorXd u_sat = mpc.getU().tail(x_traj_dim);
  const VectorXd l_sat_test = x_min.replicate(T, 1);
  const VectorXd u_sat_test = x_max.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(l_sat, l_sat_test, 1e-15));
  ASSERT_TRUE(expectEigenNear(u_sat, u_sat_test, 1e-15));

  // test values of l_ and u_ for slew rate constraints
  const VectorXd l_slew = mpc.getL().segment(slew_start, slew_rows);
  const VectorXd ctrls_slew = mpc.getU().segment(slew_start, slew_rows);
  VectorXd l_slew_test{slew_rows}, ctrls_slew_test{slew_rows};
  // linear segments of 2 samples: |c_i - c_{i-1}| <= 2 slew
  l_slew_test << -2.0 * slew, -2.0 * slew;
  ctrls_slew_test << 2.0 * slew, 2.0 * slew;
  ASSERT_TRUE(expectEigenNear(l_slew, l_slew_test, 1e-15));
  ASSERT_TRUE(expectEigenNear(ctrls_slew, ctrls_slew_test, 1e-15));
}

// ---- Cost matrix (P_) and cost vector (q_) tests ---------------------------

TEST(SparseMPCProtectedTester, givenStateWeightsOnly_FormsCorrectCostTerms)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{n, m,
                               ampc::Parameterization::linearInterp(T, nc)};
  mpc.setModel();
  // assemble as during solves
  mpc.setInputLimits(VectorXd::Constant(m, -1.0), VectorXd::Constant(m, 1.0));
  ASSERT_TRUE(mpc.initializeSolver());

  const Vector2d Q_diag{2.0, 3.0};
  const Vector2d x_goal_step{1.0, 0.1};
  mpc.setStateWeights(Q_diag);
  mpc.setReferenceState(x_goal_step);

  const Vector2d x0{0.0, 0.0};
  mpc.updateQPTerms(x0);

  const MatrixXd P = mpc.getP();
  const VectorXd q = mpc.getQ();
  const int ctrls_dim = m * nc;
  const int x_traj_dim = n * T;

  MatrixXd P_expected{ctrls_dim + x_traj_dim, ctrls_dim + x_traj_dim};
  P_expected.setZero();
  P_expected.diagonal().tail(x_traj_dim) = Q_diag.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(P, P_expected, 1e-15));

  // State cost part of q: -Q_bar * x_goal
  VectorXd q_expected{ctrls_dim + x_traj_dim};
  q_expected.setZero();
  q_expected.tail(x_traj_dim) =
      (-Q_diag.cwiseProduct(x_goal_step)).replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(q, q_expected, 1e-15));
}

TEST(SparseMPCProtectedTester,
     givenZeroWeightsBeforeInit_WeightsCanBecomeNonzeroLater)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.input_cost = ampc::InputCostMode::ControlPoints}};
  mpc.setModel();
  mpc.setStateWeights(Vector2d{1.0, 0.0});
  mpc.setInputWeights(VectorXd::Zero(m));
  mpc.setInputLimits(VectorXd::Constant(m, -1.0), VectorXd::Constant(m, 1.0));

  // initializeSolver() hands OSQP the weights as set: the zero weights are in
  // the pattern anyway (every weight position on P's diagonal is stored)
  ASSERT_TRUE(mpc.initializeSolver());
  MatrixXd P_expected{MatrixXd::Zero(n * T + m * nc, n * T + m * nc)};
  P_expected.diagonal().tail(n * T) = Vector2d{1.0, 0.0}.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(mpc.getP(), P_expected, 0.0));

  mpc.setStateWeights(Vector2d{1.0, 2.0});
  mpc.setInputWeights(VectorXd::Constant(m, 0.5));
  ASSERT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
  P_expected.diagonal().head(m * nc).setConstant(0.5);
  P_expected.diagonal().tail(n * T) = Vector2d{1.0, 2.0}.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(mpc.getP(), P_expected, 0.0));
  EXPECT_TRUE(mpc.isWithinSparsityPattern());
}

TEST(SparseMPCProtectedTester, givenInputCost_FormsCorrectCostTerms)
{
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.input_cost = ampc::InputCostMode::ControlPoints}};
  mpc.setModel();
  // assemble as during solves
  mpc.setInputLimits(VectorXd::Constant(m, -1.0), VectorXd::Constant(m, 1.0));
  ASSERT_TRUE(mpc.initializeSolver());

  const Vector2d Q_diag{1.0, 1.0};
  const VectorXd R_diag = VectorXd::Constant(m, 0.5);
  const VectorXd u_goal = VectorXd::Constant(m, 2.0);
  const Vector2d x_goal_step{1.0, 0.1};
  mpc.setStateWeights(Q_diag);
  mpc.setInputWeights(R_diag);
  mpc.setReferenceInput(u_goal);
  mpc.setReferenceState(x_goal_step);

  const Vector2d x0{0.0, 0.0};
  mpc.updateQPTerms(x0);

  const MatrixXd P = mpc.getP();
  const VectorXd q = mpc.getQ();
  const int ctrls_dim = m * nc;
  const int x_traj_dim = n * T;

  MatrixXd P_expected{ctrls_dim + x_traj_dim, ctrls_dim + x_traj_dim};
  P_expected.setZero();
  P_expected.diagonal() << R_diag.replicate(nc, 1), Q_diag.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(P, P_expected, 1e-15));

  VectorXd q_expected{ctrls_dim + x_traj_dim};
  q_expected << (-R_diag.cwiseProduct(u_goal)).replicate(nc, 1),
      (-Q_diag.cwiseProduct(x_goal_step)).replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(q, q_expected, 1e-15));
}

TEST(SparseMPCProtectedTester,
     givenWeightsAndReferenceUpdatedSimultaneously_QvectorIsCorrect)
{
  // Verifies the References change is not lost when the Weights change is
  // applied with it. Both must be reflected in q_ after a single update.
  const int n{2}, m{1}, T{5}, nc{3};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.input_cost = ampc::InputCostMode::ControlPoints}};
  mpc.setModel();

  const Vector2d Q_diag{1.0, 1.0};
  const VectorXd R_diag = VectorXd::Constant(m, 0.5);
  const Vector2d x_goal_step{1.0, 0.1};
  const VectorXd u_goal = VectorXd::Constant(m, 2.0);
  mpc.setStateWeights(Q_diag);
  mpc.setInputWeights(R_diag);
  mpc.setReferenceState(x_goal_step);
  mpc.setReferenceInput(u_goal);
  mpc.setInputLimits(VectorXd::Constant(m, -10.0), VectorXd::Constant(m, 10.0));
  ASSERT_TRUE(mpc.initializeSolver());

  const Vector2d x0{0.0, 0.0};
  mpc.updateQPTerms(x0); // first solve cycle

  // Now update both weights and reference between solves
  const Vector2d Q_diag2{2.0, 3.0};
  const VectorXd R_diag2 = VectorXd::Constant(m, 4.0);
  const Vector2d x_goal_step2{0.5, -0.5};
  const VectorXd u_goal2 = VectorXd::Constant(m, 0.5);
  mpc.setStateWeights(Q_diag2);
  mpc.setInputWeights(R_diag2);        // marks Weights
  mpc.setReferenceState(x_goal_step2); // marks References
  mpc.setReferenceInput(u_goal2);      // marks References

  // the Weights update recomputes q, which must use the new references
  mpc.updateQPTerms(x0);

  const VectorXd q = mpc.getQ();
  const int ctrls_dim = m * nc;
  const int x_traj_dim = n * T;

  // Expected q: -(R_diag2 * u_goal2).replicate(nc) for controls,
  //             -(Q_diag2 * x_goal_step2).replicate(T) for states
  VectorXd q_expected{ctrls_dim + x_traj_dim};
  q_expected << (-R_diag2.cwiseProduct(u_goal2)).replicate(nc, 1),
      (-Q_diag2.cwiseProduct(x_goal_step2)).replicate(T, 1);

  ASSERT_TRUE(expectEigenNear(q, q_expected, 1e-12));
}

// ---- End-to-end solve tests ------------------------------------------------

TEST(SparseMPCProtectedTester, initializedAndAskedToSolve_SolvesCorrectly)
{
  const int n{2}, m{1}, T{10}, nc{10};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.input_cost = ampc::InputCostMode::ControlPoints}};
  mpc.setModel();

  Vector2d Q_diag{1.0, 0.1};
  VectorXd R_diag = VectorXd::Constant(m, 1e-4);
  mpc.setStateWeights(Q_diag);
  mpc.setInputWeights(R_diag);

  Vector2d x_goal{1.0, 0.0};
  mpc.setReferenceState(x_goal);

  VectorXd u_min = VectorXd::Constant(m, 0.0);
  VectorXd u_max = VectorXd::Constant(m, 3.0);
  VectorXd u_goal = VectorXd::Zero(m);
  mpc.setInputLimits(u_min, u_max);
  mpc.setReferenceInput(u_goal);

  ASSERT_TRUE(mpc.initializeSolver());

  Vector2d x0{0.0, 0.0};
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);

  VectorXd u_star{m};
  mpc.getNextInput(u_star);

  // From rest, with goal at (1,0) and u in [0,3], optimal first input is max
  VectorXd u_expected = VectorXd::Constant(m, 3.0);
  ASSERT_TRUE(expectEigenNear(u_star, u_expected, 1e-5));

  // verify input bounds were respected in the trajectory
  VectorXd u_traj{m * nc};
  mpc.getInputControlPoints(u_traj);

  for (int i = 0; i < nc; ++i) {
    EXPECT_LE(u_traj(i), u_max(0) + 1e-5);
    EXPECT_GE(u_traj(i), u_min(0) - 1e-5);
  }
}

TEST(SparseMPCProtectedTester, initializedAndAskedToSolve_RespectsSlewRate)
{
  const int n{2}, m{1}, T{10}, nc{10};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.input_cost = ampc::InputCostMode::ControlPoints,
                    .slew_bounds = ampc::SlewBoundMode::ControlPoints}};
  mpc.setModel();

  Vector2d Q_diag{1.0, 0.11};
  VectorXd R_diag = VectorXd::Constant(m, 1e-4);
  mpc.setStateWeights(Q_diag);
  mpc.setInputWeights(R_diag);

  Vector2d x_goal{1.0, 0.0};
  mpc.setReferenceState(x_goal);

  VectorXd u_min = VectorXd::Constant(m, 0.0);
  VectorXd u_max = VectorXd::Constant(m, 3.0);
  VectorXd ctrls_slew = VectorXd::Constant(m, 1.0);
  VectorXd u_goal = VectorXd::Zero(m);
  mpc.setInputLimits(u_min, u_max);
  mpc.setReferenceInput(u_goal);
  mpc.setSlewRate(ctrls_slew);

  ampc::OSQPSettings settings{
      affine_mpc::OSQPSolver::getRecommendedSettings(true)};
  ASSERT_TRUE(mpc.initializeSolver(settings));

  Vector2d x0{0.0, 0.0};
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);

  // verify slew rate was respected in the trajectory
  VectorXd u_traj{m * nc};
  mpc.getInputControlPoints(u_traj);

  int slew_violations{0};
  for (int i = 0; i < nc - 1; ++i)
    slew_violations +=
        std::abs(u_traj(i + 1) - u_traj(i)) > ctrls_slew(0) + 1e-5;
  ASSERT_EQ(slew_violations, 0);
}

TEST(SparseMPCProtectedTester, initializedAndAskedToSolve_RespectsStateBounds)
{
  const int n{2}, m{1}, T{10}, nc{10};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.input_cost = ampc::InputCostMode::ControlPoints,
                    .state_bounds = ampc::StateBoundMode::Hard}};
  mpc.setModel();

  mpc.setStateWeights(Vector2d{1.0, 0.1});
  mpc.setInputWeights(VectorXd::Constant(m, 1e-4));
  mpc.setReferenceState(Vector2d{1.0, 0.0});
  mpc.setInputLimits(VectorXd::Constant(m, -3.0), VectorXd::Constant(m, 3.0));

  // Tight state bounds that will be active given x0={0,0} and goal at (1,0)
  const Vector2d x_min{-0.5, -2.0}, x_max{0.5, 2.0};
  mpc.setStateLimits(x_min, x_max);

  ASSERT_TRUE(mpc.initializeSolver());
  ASSERT_EQ(mpc.solve(Vector2d{0.0, 0.0}), ampc::SolveStatus::Success);

  VectorXd x_traj(n * T);
  mpc.getPredictedStateTrajectory(x_traj);

  int bound_violations{0};
  for (int k = 0; k < T; ++k) {
    Vector2d xk = x_traj.segment(n * k, n);
    bound_violations += (xk.array() > x_max.array() + 1e-5).any();
    bound_violations += (xk.array() < x_min.array() - 1e-5).any();
  }
  ASSERT_EQ(bound_violations, 0);
}

TEST(SparseMPCProtectedTester,
     givenWeightUpdateBetweenSolves_ProducesCorrectSolution)
{
  const int n{2}, m{1}, T{10}, nc{10};
  SparseMPCProtectedTester mpc{
      n, m, ampc::Parameterization::linearInterp(T, nc),
      ampc::Options{.input_cost = ampc::InputCostMode::ControlPoints}};
  mpc.setModel();

  mpc.setStateWeights(Vector2d{1.0, 0.1});
  mpc.setInputWeights(VectorXd::Constant(m, 1e-4));
  mpc.setReferenceState(Vector2d{1.0, 0.0});
  mpc.setInputLimits(VectorXd::Constant(m, 0.0), VectorXd::Constant(m, 3.0));
  mpc.setReferenceInput(VectorXd::Zero(m));

  ASSERT_TRUE(mpc.initializeSolver());

  const Vector2d x0{0.0, 0.0};
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  VectorXd u_first{m};
  mpc.getNextInput(u_first);

  // Heavy input penalty: solution should move away from saturation
  mpc.setStateWeights(Vector2d{1.0, 0.1});
  mpc.setInputWeights(VectorXd::Constant(m, 1.0));
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  VectorXd u_second{m};
  mpc.getNextInput(u_second);

  ASSERT_LT(u_second(0), u_first(0) - 1e-3);
}

TEST(SparseMPCProtectedTester, givenSmallWeights_ScalesCostUpForOSQP)
{
  // With R = 0 and small state weights, P is small next to the dynamics rows
  // of A. OSQP's cost scaling must come from P (scaling the cost up), not be
  // capped at 1 as it is when OSQP is set up with q = 0 (175 iterations here).
  const int T{50};
  ampc::MPC mpc{2, 1, T, {}, ampc::Formulation::Sparse};
  Matrix2d A;
  A << 0, 1, -0.6, -0.1;
  mpc.setModelContinuous2Discrete(A, Vector2d{0, 0.2}, Vector2d::Zero(), 0.1);
  mpc.setStateWeights(Vector2d::Constant(0.1));
  mpc.setReferenceState(Vector2d{1, 0});
  mpc.setInputLimits(Matrix<double, 1, 1>{-1}, Matrix<double, 1, 1>{1});
  ASSERT_TRUE(mpc.initializeSolver());
  ASSERT_EQ(mpc.solve(Vector2d::Zero()), ampc::SolveStatus::Success);
  EXPECT_LE(mpc.getSolveInfo().iterations, 100);
}
