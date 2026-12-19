#include <Eigen/Core>
#include <algorithm>
#include <gtest/gtest.h>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/osqp_solver.hpp"
#include "affine_mpc/parameterization.hpp"
#include "qp_builder.hpp" // internal (src/): the row layout
#include "utils.hpp"

namespace ampc = affine_mpc;
using namespace Eigen;

namespace {

const double inf{std::numeric_limits<double>::infinity()};

// Exposes the assembled QP, its row layout, and the pending categories
class ConstraintInspector : public ampc::MPC
{
public:
  using ampc::MPC::MPC;
  void assemble(const Ref<const VectorXd>& x0) { (void)this->qpUpdateX0(x0); }
  MatrixXd A() const { return denseA(this->qp()); }
  const VectorXd& l() const { return this->qp().l; }
  const VectorXd& u() const { return this->qp().u; }
  ampc::detail::DataChangeSet pending() const { return this->pendingChanges(); }
  const ampc::detail::ConstraintBlocks& constraintBlocks() const
  {
    return this->qpBuilder().constraintBlocks();
  }
  // the solution's variables of the named block (e.g. "general_slacks")
  VectorXd variables(const std::string& name) const
  {
    for (const ampc::QPBlock& b : this->getQPVariableBlocks())
      if (b.name == name)
        return this->solution_map_.segment(b.offset, b.size);
    ADD_FAILURE() << "no variable block " << name;
    return {};
  }
};

const auto param{ampc::Parameterization::bspline(20, 2, 8)};
const int T{param.horizon_steps};

// Mass-spring-damper (position, velocity) asked to move to position 1
void configure(ampc::MPC& mpc, double u_limit = 3.0)
{
  Matrix2d Ac;
  Ac << 0, 1, -0.6, -0.1;
  mpc.setModelContinuous2Discrete(Ac, Vector2d{0, 0.2}, Vector2d::Zero(), 0.1);
  mpc.setStateWeights(Vector2d{1.0, 0.1});
  mpc.setReferenceState(Vector2d{1.0, 0.0});
  mpc.setInputLimits(VectorXd::Constant(1, -u_limit),
                     VectorXd::Constant(1, u_limit));
}

// Polishing makes the solutions of equivalent QPs agree to round-off
ampc::OSQPSettings polishedSettings()
{
  ampc::OSQPSettings settings{ampc::OSQPSolver::getRecommendedSettings()};
  settings.polishing = true;
  settings.max_iter = 20000;
  return settings;
}

VectorXd solveControlPoints(ampc::MPC& mpc, const Vector2d& x0)
{
  EXPECT_TRUE(mpc.initializeSolver(polishedSettings()));
  EXPECT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  VectorXd c{param.num_control_points};
  mpc.getInputControlPoints(c);
  return c;
}

// Predicted states as columns x_1, ..., x_T and inputs u_0, ..., u_{T-1}
MatrixXd states(const ampc::MPC& mpc)
{
  VectorXd x_traj{2 * T};
  mpc.getPredictedStateTrajectory(x_traj);
  return Map<const MatrixXd>(x_traj.data(), 2, T);
}

VectorXd inputs(const ampc::MPC& mpc)
{
  VectorXd u_traj{T};
  mpc.getInputTrajectory(u_traj);
  return u_traj;
}

const ampc::Options general_only{.num_general_constraints_hard = 1};
const ampc::Options general_and_terminal{.num_general_constraints_hard = 1,
                                         .num_terminal_constraints_hard = 1};

// ---- equivalence with the existing bounds -----------------------------------

// Hx = rows of the identity and Hu = 0 on every step, plus the same rows as
// terminal constraints, equal state limits on the same states: the general
// rows skip x_0 (their k = 0 rows have no input part) and stop at x_{T-1},
// which the terminal rows cover
template <ampc::Formulation F> void checkIdentityRowsMatchStateLimits()
{
  struct Case
  {
    std::vector<int> states;
    VectorXd lo, hi;
  };
  const std::vector<Case> cases{
      {{0}, VectorXd::Constant(1, -0.5), VectorXd::Constant(1, 0.5)},
      {{0, 1}, Vector2d{-0.5, -inf}, Vector2d{0.5, inf}},
  };
  for (const Case& c : cases) {
    const auto p{static_cast<int>(c.states.size())};
    SCOPED_TRACE(::testing::Message() << p << " bounded states");
    ampc::MPC bounded{2, 1, param,
                      ampc::Options{.state_bounds = ampc::StateBoundMode::Hard,
                                    .bounded_states = c.states},
                      F};
    configure(bounded);
    bounded.setStateLimits(c.lo, c.hi);

    MatrixXd Hx{MatrixXd::Zero(p, 2)};
    for (int i{0}; i < p; ++i)
      Hx(i, c.states[static_cast<size_t>(i)]) = 1.0;
    ampc::MPC general{2, 1, param,
                      ampc::Options{.num_general_constraints_hard = p,
                                    .num_terminal_constraints_hard = p},
                      F};
    configure(general);
    general.setGeneralConstraintsHard(Hx, MatrixXd::Zero(p, 1), c.lo, c.hi);
    general.setTerminalConstraintsHard(Hx, c.lo, c.hi);

    const VectorXd c_bounded{solveControlPoints(bounded, Vector2d::Zero())};
    const VectorXd c_general{solveControlPoints(general, Vector2d::Zero())};
    EXPECT_TRUE(expectEigenNear(c_general, c_bounded, 1e-8));
    // the limit is active, so the comparison means something
    EXPECT_NEAR(states(general).row(0).maxCoeff(), 0.5, 1e-8);
  }
}

TEST(GeneralConstraintsTester, givenIdentityRows_CondensedMatchesStateLimits)
{
  checkIdentityRowsMatchStateLimits<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenIdentityRows_SparseMatchesStateLimits)
{
  checkIdentityRowsMatchStateLimits<ampc::Formulation::Sparse>();
}

// Hx = 0 and Hu = I bound every sampled input u_0, ..., u_{T-1}, which is what
// InputBoundMode::Trajectory does for degree 2
template <ampc::Formulation F> void checkInputRowsMatchSampledInputLimits()
{
  // (a tighter limit is active at more samples than there are control points,
  // which OSQP's polishing does not resolve to round-off)
  const double limit{2.0};
  ampc::MPC sampled{
      2, 1, param,
      ampc::Options{.input_bounds = ampc::InputBoundMode::Trajectory}, F};
  configure(sampled, limit);
  ampc::MPC general{2, 1, param, general_only, F};
  configure(general, 100.0); // inactive limits on the control points
  general.setGeneralConstraintsHard(
      RowVector2d::Zero(), MatrixXd::Identity(1, 1),
      VectorXd::Constant(1, -limit), VectorXd::Constant(1, limit));

  const VectorXd c_sampled{solveControlPoints(sampled, Vector2d::Zero())};
  const VectorXd c_general{solveControlPoints(general, Vector2d::Zero())};
  EXPECT_TRUE(expectEigenNear(c_general, c_sampled, 1e-8));
  EXPECT_NEAR(inputs(general).maxCoeff(), limit, 1e-8);
}

TEST(GeneralConstraintsTester, givenInputRows_CondensedMatchesSampledLimits)
{
  checkInputRowsMatchSampledInputLimits<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenInputRows_SparseMatchesSampledLimits)
{
  checkInputRowsMatchSampledInputLimits<ampc::Formulation::Sparse>();
}

// ---- coupled, initial-step, and terminal rows -------------------------------

// x_k + u_k <= c holds at every step (x_0 is the measured state) and is
// active; both formulations give the same solution
VectorXd checkCoupledConstraint(ampc::MPC& mpc, const Vector2d& x0)
{
  // active at fewer steps than there are control points, so polishing gives
  // the exact solution (a tighter c is active at more of them)
  const double c{3.0};
  configure(mpc);
  mpc.setGeneralConstraintsHard(RowVector2d{1.0, 0.0}, MatrixXd::Identity(1, 1),
                                VectorXd::Constant(1, -inf),
                                VectorXd::Constant(1, c));
  const VectorXd ctrl{solveControlPoints(mpc, x0)};

  const MatrixXd x{states(mpc)};
  const VectorXd u{inputs(mpc)};
  VectorXd g{T};
  g(0) = x0(0) + u(0);
  for (int k{1}; k < T; ++k)
    g(k) = x(0, k - 1) + u(k);
  EXPECT_LE(g.maxCoeff(), c + 1e-8);
  EXPECT_NEAR(g.maxCoeff(), c, 1e-8); // active
  return ctrl;
}

TEST(GeneralConstraintsTester, givenCoupledConstraint_HoldsAtEveryStep)
{
  ampc::MPC condensed{2, 1, param, general_only};
  ampc::MPC sparse{2, 1, param, general_only, ampc::Formulation::Sparse};
  const VectorXd c_condensed{
      checkCoupledConstraint(condensed, Vector2d::Zero())};
  const VectorXd c_sparse{checkCoupledConstraint(sparse, Vector2d::Zero())};
  EXPECT_TRUE(expectEigenNear(c_condensed, c_sparse, 1e-8));
}

// A custom basis (dense band: Hu on every coefficient at every step, all
// condensed columns from the first step on) equal to the B-spline's sampled
// basis gives the B-spline's solution, and a Laguerre basis holds the
// constraint at every step in both formulations. The custom basis bounds
// every sampled input, so the B-spline does too (InputBoundMode::Trajectory).
TEST(GeneralConstraintsTester, givenCustomBasis_HoldsAtEveryStep)
{
  const auto custom{ampc::Parameterization::fromBasis(T, denseBasis(param))};
  const ampc::Options sampled{.input_bounds = ampc::InputBoundMode::Trajectory,
                              .num_general_constraints_hard = 1};
  ampc::MPC condensed_b{2, 1, param, sampled};
  ampc::MPC condensed_c{2, 1, custom, general_only};
  ampc::MPC sparse_b{2, 1, param, sampled, ampc::Formulation::Sparse};
  ampc::MPC sparse_c{2, 1, custom, general_only, ampc::Formulation::Sparse};
  const VectorXd c_b{checkCoupledConstraint(condensed_b, Vector2d::Zero())};
  EXPECT_TRUE(expectEigenNear(
      checkCoupledConstraint(condensed_c, Vector2d::Zero()), c_b, 1e-8));
  EXPECT_TRUE(expectEigenNear(
      checkCoupledConstraint(sparse_b, Vector2d::Zero()), c_b, 1e-8));
  EXPECT_TRUE(expectEigenNear(
      checkCoupledConstraint(sparse_c, Vector2d::Zero()), c_b, 1e-8));

  // same number of coefficients as the B-spline (solveControlPoints)
  const auto laguerre{ampc::Parameterization::fromBasis(
      T, laguerreBasis(T, param.num_control_points, 0.7))};
  ampc::MPC condensed_l{2, 1, laguerre, general_only};
  ampc::MPC sparse_l{2, 1, laguerre, general_only, ampc::Formulation::Sparse};
  EXPECT_TRUE(expectEigenNear(
      checkCoupledConstraint(condensed_l, Vector2d::Zero()),
      checkCoupledConstraint(sparse_l, Vector2d::Zero()), 1e-8));
}

// Starting at position 1, x_0 + u_0 <= 3 limits u_0 to 2, through the
// measured state only
TEST(GeneralConstraintsTester, givenMeasuredState_InitialRowsLimitFirstInput)
{
  auto check = [](ampc::MPC& mpc) {
    configure(mpc, 10.0);
    mpc.setReferenceState(Vector2d{3.0, 0.0});
    mpc.setGeneralConstraintsHard(
        RowVector2d{1.0, 0.0}, MatrixXd::Identity(1, 1),
        VectorXd::Constant(1, -inf), VectorXd::Constant(1, 3.0));
    (void)solveControlPoints(mpc, Vector2d{1.0, 0.0});
    VectorXd u0{1};
    mpc.getNextInput(u0);
    EXPECT_NEAR(u0(0), 2.0, 1e-8);
  };
  ampc::MPC condensed{2, 1, param, general_only};
  check(condensed);
  ampc::MPC sparse{2, 1, param, general_only, ampc::Formulation::Sparse};
  check(sparse);
}

// Changing x0 alone only moves bounds: nothing is pending, A is unchanged,
// and the k = 0 rows hold h - Hx x_0 (sparse: the rows for k >= 1 do not move)
template <ampc::Formulation F> void checkInitialRowsFollowX0()
{
  ConstraintInspector mpc{2, 1, param, general_and_terminal, F};
  configure(mpc);
  const RowVector2d Hx{1.0, 0.5};
  mpc.setGeneralConstraintsHard(Hx, MatrixXd::Constant(1, 1, 0.3),
                                VectorXd::Constant(1, -2.0),
                                VectorXd::Constant(1, 1.5));
  mpc.setTerminalConstraintsHard(RowVector2d{1.0, 1.0},
                                 VectorXd::Constant(1, -inf),
                                 VectorXd::Constant(1, 2.0));
  ASSERT_TRUE(mpc.initializeSolver());
  const Vector2d x0_a{0.1, 0.2}, x0_b{-0.3, 0.4};
  ASSERT_EQ(mpc.solve(x0_a), ampc::SolveStatus::Success);
  EXPECT_TRUE(mpc.pending().empty());
  const MatrixXd A{mpc.A()};
  const VectorXd l{mpc.l()}, u{mpc.u()};

  EXPECT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
  mpc.assemble(x0_b);
  EXPECT_TRUE(expectEigenNear(mpc.A(), A, 0.0));
  const ampc::detail::ConstraintBlock block{
      mpc.constraintBlocks().general_constraints};
  ASSERT_EQ(block.size, T);
  EXPECT_DOUBLE_EQ(mpc.l()(block.offset), -2.0 - Hx.dot(x0_b));
  EXPECT_DOUBLE_EQ(mpc.u()(block.offset), 1.5 - Hx.dot(x0_b));
  EXPECT_NE(mpc.u()(block.offset), u(block.offset));
  if (F == ampc::Formulation::Sparse) {
    EXPECT_TRUE(expectEigenNear(mpc.l().tail(mpc.l().size() - block.offset - 1),
                                l.tail(l.size() - block.offset - 1), 0.0));
  }
}

TEST(GeneralConstraintsTester, givenNewX0_CondensedMovesOnlyBounds)
{
  checkInitialRowsFollowX0<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenNewX0_SparseMovesOnlyBounds)
{
  checkInitialRowsFollowX0<ampc::Formulation::Sparse>();
}

// A row without an input part can not change u_0, so its k = 0 row is
// unbounded: x_0 outside the limit still solves, as with state limits, and
// the row is bounded again once Hu gives it an input part
template <ampc::Formulation F> void checkStateOnlyRowsSkipX0()
{
  ConstraintInspector mpc{2, 1, param, general_only, F};
  configure(mpc, 100.0);
  const RowVector2d Hx{0.0, 1.0}; // a velocity limit
  const VectorXd h_min{VectorXd::Constant(1, -0.5)},
      h_max{VectorXd::Constant(1, 0.5)};
  // nonzero at initialization, so the condensed pattern holds the Hu entries
  mpc.setGeneralConstraintsHard(Hx, MatrixXd::Constant(1, 1, 0.1), h_min,
                                h_max);
  ASSERT_TRUE(mpc.initializeSolver(polishedSettings()));
  mpc.setGeneralConstraintsHard(Hx, MatrixXd::Zero(1, 1), h_min, h_max);

  const Vector2d x0{0.0, 0.8}; // outside the velocity limit
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  const int row{mpc.constraintBlocks().general_constraints.offset};
  EXPECT_EQ(mpc.l()(row), -inf);
  EXPECT_EQ(mpc.u()(row), inf);
  // the predicted velocities are within the limit
  EXPECT_LE(states(mpc).row(1).head(T - 1).maxCoeff(), 0.5 + 1e-6);

  mpc.setGeneralConstraintsHard(Hx, MatrixXd::Constant(1, 1, 0.1), h_min,
                                h_max);
  mpc.assemble(x0);
  EXPECT_DOUBLE_EQ(mpc.l()(row), -0.5 - 0.8);
  EXPECT_DOUBLE_EQ(mpc.u()(row), 0.5 - 0.8);
}

TEST(GeneralConstraintsTester, givenStateOnlyRows_CondensedSkipsX0)
{
  checkStateOnlyRowsSkipX0<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenStateOnlyRows_SparseSkipsX0)
{
  checkStateOnlyRowsSkipX0<ampc::Formulation::Sparse>();
}

// hf_min <= Hf x_T <= hf_max holds at the final predicted state; here it pins
// the final position below the reference
TEST(GeneralConstraintsTester, givenTerminalConstraints_HoldAtFinalState)
{
  const ampc::Options terminal{.num_terminal_constraints_hard = 2};
  Matrix2d Hf;
  Hf << 1.0, 0.0, 1.0, 1.0;
  const Vector2d hf_min{0.3, -inf}, hf_max{0.3, 0.35};
  auto check = [&](ampc::MPC& mpc) {
    configure(mpc);
    mpc.setTerminalConstraintsHard(Hf, hf_min, hf_max);
    const VectorXd c{solveControlPoints(mpc, Vector2d::Zero())};
    const Vector2d xT{states(mpc).col(T - 1)};
    EXPECT_NEAR(xT(0), 0.3, 1e-8);
    EXPECT_LE(xT(0) + xT(1), 0.35 + 1e-8);
    return c;
  };
  ampc::MPC condensed{2, 1, param, terminal};
  ampc::MPC sparse{2, 1, param, terminal, ampc::Formulation::Sparse};
  EXPECT_TRUE(expectEigenNear(check(condensed), check(sparse), 1e-8));
}

// With one step the general rows are only the k = 0 rows (Hu u_0 with Hx x_0
// in the bounds, no state rows) and the terminal rows are on x_1. The cost
// drives u_0 to its limit, so whichever constraint is tighter is active. One
// step barely moves the state, so the weights are large enough for OSQP to
// converge on the active constraint.
template <ampc::Formulation F> VectorXd checkSingleStepHorizon()
{
  const auto one_step{ampc::Parameterization::moveBlocking(1, 1)};
  ConstraintInspector mpc{2, 1, one_step, general_and_terminal, F};
  configure(mpc);
  mpc.setStateWeights(Vector2d{1e4, 1e3});
  // 0.3 u_0 <= 0.5 - Hx x_0, so u_0 <= 1 for the x0 below
  const RowVector2d Hx{1.0, 0.5};
  const Vector2d x0{0.1, 0.2};
  mpc.setGeneralConstraintsHard(Hx, MatrixXd::Constant(1, 1, 0.3),
                                VectorXd::Constant(1, -inf),
                                VectorXd::Constant(1, 0.5));
  mpc.setTerminalConstraintsHard(RowVector2d{0.0, 1.0},
                                 VectorXd::Constant(1, -inf),
                                 VectorXd::Constant(1, inf));
  EXPECT_TRUE(mpc.initializeSolver(polishedSettings()));
  EXPECT_EQ(mpc.constraintBlocks().general_constraints.size, 1);
  EXPECT_EQ(mpc.constraintBlocks().terminal_constraints.size, 1);

  EXPECT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  // the one general row is Hu on the control point, with Hx x_0 in its bounds
  const int row{mpc.constraintBlocks().general_constraints.offset};
  EXPECT_DOUBLE_EQ(mpc.A()(row, 0), 0.3);
  EXPECT_DOUBLE_EQ(mpc.u()(row), 0.5 - Hx.dot(x0));
  EXPECT_EQ(mpc.l()(row), -inf);
  VectorXd u0{1};
  mpc.getInputTrajectory(u0);
  EXPECT_NEAR(u0(0), 1.0, 1e-8);

  // a tighter bound on the velocity of x_1 takes over
  mpc.setTerminalConstraintsHard(RowVector2d{0.0, 1.0},
                                 VectorXd::Constant(1, -inf),
                                 VectorXd::Constant(1, 0.205));
  EXPECT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  Vector2d x1;
  mpc.getPredictedStateTrajectory(x1);
  mpc.getInputTrajectory(u0);
  EXPECT_NEAR(x1(1), 0.205, 1e-8);
  EXPECT_LT(u0(0), 1.0 - 1e-3);
  return u0;
}

TEST(GeneralConstraintsTester, givenSingleStepHorizon_ConstraintsAreActive)
{
  EXPECT_TRUE(expectEigenNear(
      checkSingleStepHorizon<ampc::Formulation::Condensed>(),
      checkSingleStepHorizon<ampc::Formulation::Sparse>(), 1e-8));
}

// ---- runtime changes --------------------------------------------------------

// New Hx, Hu, Hf (same nonzero pattern) applied by prepare() give exactly the
// QP of a freshly built MPC, and the same solution
template <ampc::Formulation F> void checkMatrixChangeMatchesFreshMPC()
{
  auto set = [](ampc::MPC& mpc, double s) {
    mpc.setGeneralConstraintsHard(
        s * RowVector2d{1.0, 0.2}, MatrixXd::Constant(1, 1, 0.5 * s),
        VectorXd::Constant(1, -inf), VectorXd::Constant(1, 2.0));
    mpc.setTerminalConstraintsHard(s * RowVector2d{1.0, 0.5},
                                   VectorXd::Constant(1, -inf),
                                   VectorXd::Constant(1, 1.5));
  };
  const Vector2d x0{0.1, 0.0};
  ConstraintInspector changed{2, 1, param, general_and_terminal, F};
  configure(changed);
  set(changed, 1.0);
  ASSERT_TRUE(changed.initializeSolver(polishedSettings()));
  ASSERT_EQ(changed.solve(x0), ampc::SolveStatus::Success);

  set(changed, 1.3);
  using ampc::detail::DataChange;
  EXPECT_EQ(changed.pending(),
            DataChange::ConstraintMatrices | DataChange::Limits);
  ASSERT_EQ(changed.prepare(), ampc::SolveStatus::Success);
  EXPECT_TRUE(changed.pending().empty());
  ASSERT_EQ(changed.solve(x0), ampc::SolveStatus::Success);
  EXPECT_TRUE(changed.isWithinSparsityPattern());

  ConstraintInspector fresh{2, 1, param, general_and_terminal, F};
  configure(fresh);
  set(fresh, 1.3);
  ASSERT_TRUE(fresh.initializeSolver(polishedSettings()));
  ASSERT_EQ(fresh.solve(x0), ampc::SolveStatus::Success);

  EXPECT_TRUE(expectEigenNear(changed.A(), fresh.A(), 0.0));
  EXPECT_TRUE(expectEigenNear(changed.l(), fresh.l(), 0.0));
  EXPECT_TRUE(expectEigenNear(changed.u(), fresh.u(), 0.0));
  VectorXd c_changed{param.num_control_points}, c_fresh{c_changed.size()};
  changed.getInputControlPoints(c_changed);
  fresh.getInputControlPoints(c_fresh);
  EXPECT_TRUE(expectEigenNear(c_changed, c_fresh, 1e-8));
}

TEST(GeneralConstraintsTester, givenNewMatrices_CondensedMatchesFreshMPC)
{
  checkMatrixChangeMatchesFreshMPC<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenNewMatrices_SparseMatchesFreshMPC)
{
  checkMatrixChangeMatchesFreshMPC<ampc::Formulation::Sparse>();
}

// The setters mark the matrices only when they change; bounds are limits
TEST(GeneralConstraintsTester, givenSetters_MarkMatricesOnlyWhenChanged)
{
  using ampc::detail::DataChange;
  ConstraintInspector mpc{2, 1, param, general_and_terminal};
  configure(mpc);
  const RowVector2d Hx{1.0, 0.0};
  const MatrixXd Hu{MatrixXd::Ones(1, 1)};
  const VectorXd lo{VectorXd::Constant(1, -1.0)};
  const VectorXd hi{VectorXd::Constant(1, 1.0)};
  mpc.setGeneralConstraintsHard(Hx, Hu, lo, hi);
  mpc.setTerminalConstraintsHard(Hx, lo, hi);
  mpc.assemble(Vector2d::Zero());
  ASSERT_TRUE(mpc.pending().empty());

  mpc.setGeneralConstraintsHard(Hx, Hu, 2 * lo, 2 * hi);
  mpc.setTerminalConstraintsHard(Hx, 2 * lo, 2 * hi);
  EXPECT_EQ(mpc.pending(), DataChange::Limits);
  mpc.assemble(Vector2d::Zero());

  mpc.setGeneralConstraintsHard(Hx, 2 * Hu, lo, hi);
  EXPECT_EQ(mpc.pending(), DataChange::ConstraintMatrices | DataChange::Limits);
  mpc.assemble(Vector2d::Zero());
  mpc.setTerminalConstraintsHard(2 * Hx, lo, hi);
  EXPECT_EQ(mpc.pending(), DataChange::ConstraintMatrices | DataChange::Limits);

  EXPECT_TRUE(
      expectEigenNear(mpc.getGeneralConstraintStateMatrixHard(), Hx, 0.0));
  EXPECT_TRUE(
      expectEigenNear(mpc.getGeneralConstraintInputMatrixHard(), 2 * Hu, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getGeneralConstraintMinHard(), lo, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getGeneralConstraintMaxHard(), hi, 0.0));
  EXPECT_TRUE(
      expectEigenNear(mpc.getTerminalConstraintMatrixHard(), 2 * Hx, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getTerminalConstraintMinHard(), lo, 0.0));
  EXPECT_TRUE(expectEigenNear(mpc.getTerminalConstraintMaxHard(), hi, 0.0));
}

// ---- layout, validation, and printing ---------------------------------------

TEST(GeneralConstraintsTester, givenOptions_AddRowsAfterTheOtherBlocks)
{
  const ampc::Options opts{.state_bounds = ampc::StateBoundMode::Hard,
                           .num_general_constraints_hard = 3,
                           .num_terminal_constraints_hard = 2};
  ConstraintInspector mpc{2, 1, param, opts, ampc::Formulation::Sparse};
  const ampc::detail::ConstraintBlocks& blocks{mpc.constraintBlocks()};
  EXPECT_EQ(blocks.general_constraints.offset,
            blocks.state_bounds.offset + blocks.state_bounds.size);
  EXPECT_EQ(blocks.general_constraints.size, 3 * T);
  EXPECT_EQ(blocks.terminal_constraints.offset,
            blocks.general_constraints.offset + 3 * T);
  EXPECT_EQ(blocks.terminal_constraints.size, 2);
  EXPECT_EQ(mpc.A().rows(), blocks.terminal_constraints.offset + 2);
}

TEST(GeneralConstraintsTester, givenInvalidArguments_Throws)
{
  EXPECT_THROW((ampc::MPC{2, 1, param,
                          ampc::Options{.num_general_constraints_soft = -1}}),
               std::invalid_argument);
  EXPECT_THROW((ampc::MPC{2, 1, param,
                          ampc::Options{.num_terminal_constraints_hard = -1},
                          ampc::Formulation::Sparse}),
               std::invalid_argument);

  // disabled
  ampc::MPC plain{2, 1, param};
  const RowVector2d Hx{1.0, 0.0};
  const MatrixXd Hu{MatrixXd::Zero(1, 1)};
  const VectorXd lo{VectorXd::Constant(1, -1.0)};
  const VectorXd hi{VectorXd::Constant(1, 1.0)};
  auto expectNotEnabled = [](auto&& call) {
    try {
      call();
      ADD_FAILURE() << "expected std::logic_error";
    } catch (const std::logic_error& e) {
      EXPECT_NE(std::string{e.what()}.find("not enabled"), std::string::npos)
          << e.what();
    }
  };
  expectNotEnabled([&] { plain.setGeneralConstraintsHard(Hx, Hu, lo, hi); });
  expectNotEnabled([&] { plain.setTerminalConstraintsHard(Hx, lo, hi); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintStateMatrixHard(); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintInputMatrixHard(); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintMinHard(); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintMaxHard(); });
  expectNotEnabled([&] { (void)plain.getTerminalConstraintMatrixHard(); });
  expectNotEnabled([&] { (void)plain.getTerminalConstraintMinHard(); });
  expectNotEnabled([&] { (void)plain.getTerminalConstraintMaxHard(); });
  expectNotEnabled([&] { plain.setGeneralConstraintsSoft(Hx, Hu, lo, hi); });
  expectNotEnabled([&] { plain.setTerminalConstraintsSoft(Hx, lo, hi); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintStateMatrixSoft(); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintInputMatrixSoft(); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintMinSoft(); });
  expectNotEnabled([&] { (void)plain.getGeneralConstraintMaxSoft(); });
  expectNotEnabled([&] { (void)plain.getTerminalConstraintMatrixSoft(); });
  expectNotEnabled([&] { (void)plain.getTerminalConstraintMinSoft(); });
  expectNotEnabled([&] { (void)plain.getTerminalConstraintMaxSoft(); });
  // hard constraints do not enable the soft setters, nor soft the hard ones
  ampc::MPC hard_only{2, 1, param, general_and_terminal};
  expectNotEnabled(
      [&] { hard_only.setGeneralConstraintsSoft(Hx, Hu, lo, hi); });
  expectNotEnabled([&] { hard_only.setTerminalConstraintsSoft(Hx, lo, hi); });
  ampc::MPC soft_only{2, 1, param,
                      ampc::Options{.num_general_constraints_soft = 1,
                                    .num_terminal_constraints_soft = 1}};
  expectNotEnabled(
      [&] { soft_only.setGeneralConstraintsHard(Hx, Hu, lo, hi); });
  expectNotEnabled([&] { soft_only.setTerminalConstraintsHard(Hx, lo, hi); });

  // sizes and bound order
  ampc::MPC mpc{2, 1, param, general_and_terminal, ampc::Formulation::Sparse};
  EXPECT_THROW(mpc.setGeneralConstraintsHard(Matrix2d::Identity(), Hu, lo, hi),
               std::invalid_argument);
  EXPECT_THROW(mpc.setGeneralConstraintsHard(Hx, MatrixXd::Zero(1, 2), lo, hi),
               std::invalid_argument);
  EXPECT_THROW(mpc.setGeneralConstraintsHard(Hx, Hu, Vector2d::Zero(), hi),
               std::invalid_argument);
  EXPECT_THROW(mpc.setGeneralConstraintsHard(Hx, Hu, lo, Vector2d::Zero()),
               std::invalid_argument);
  EXPECT_THROW(mpc.setGeneralConstraintsHard(Hx, Hu, hi, lo),
               std::invalid_argument);
  EXPECT_THROW(mpc.setTerminalConstraintsHard(RowVector3d::Zero(), lo, hi),
               std::invalid_argument);
  EXPECT_THROW(mpc.setTerminalConstraintsHard(Hx, Vector2d::Zero(), hi),
               std::invalid_argument);
  EXPECT_THROW(mpc.setTerminalConstraintsHard(Hx, hi, lo),
               std::invalid_argument);
  // infinite bounds are allowed
  mpc.setGeneralConstraintsHard(Hx, Hu, VectorXd::Constant(1, -inf),
                                VectorXd::Constant(1, inf));

  // each setter is required before initializeSolver()
  configure(mpc);
  EXPECT_THROW((void)mpc.initializeSolver(), std::logic_error);
  mpc.setTerminalConstraintsHard(Hx, lo, hi);
  EXPECT_TRUE(mpc.initializeSolver());

  ampc::MPC no_general{2, 1, param, general_only};
  configure(no_general);
  EXPECT_THROW((void)no_general.initializeSolver(), std::logic_error);
}

TEST(GeneralConstraintsTester, givenConstraints_PrintsThem)
{
  ampc::MPC mpc{2, 1, ampc::Parameterization::linearInterp(4, 3),
                general_and_terminal};
  mpc.setGeneralConstraintsHard(RowVector2d{1, 2}, MatrixXd::Constant(1, 1, 3),
                                VectorXd::Constant(1, -4),
                                VectorXd::Constant(1, 5));
  mpc.setTerminalConstraintsHard(RowVector2d{6, 7}, VectorXd::Constant(1, -8),
                                 VectorXd::Constant(1, 9));
  std::ostringstream inline_os, multiline_os;
  printInline(inline_os, mpc);
  print(multiline_os, mpc);
  EXPECT_NE(inline_os.str().find(
                "num_general_constraints_hard=1, "
                "num_general_constraints_soft=0, "
                "num_terminal_constraints_hard=1, "
                "num_terminal_constraints_soft=0, model=TimeInvariant)"),
            std::string::npos);
  EXPECT_NE(inline_os.str().find(", Hx_hard=[[1, 2]], Hu_hard=[[3]], "
                                 "h_min_hard=[-4], h_max_hard=[5], "
                                 "Hf_hard=[[6, 7]], hf_min_hard=[-8], "
                                 "hf_max_hard=[9])"),
            std::string::npos)
      << inline_os.str();
  EXPECT_NE(
      multiline_os.str().find("\n  Hx_hard = [[1, 2]]\n  Hu_hard = [[3]]\n  "
                              "h_min_hard = [-4]\n  h_max_hard = [5]\n  "
                              "Hf_hard = [[6, 7]]\n  hf_min_hard = [-8]\n  "
                              "hf_max_hard = [9]"),
      std::string::npos)
      << multiline_os.str();
}


// ---- soft constraints -------------------------------------------------------

const ampc::Options soft_general{.num_general_constraints_soft = 1};
const ampc::Options soft_terminal{.num_terminal_constraints_soft = 1};
const ampc::Options soft_both{.num_general_constraints_soft = 1,
                              .num_terminal_constraints_soft = 1};

// Set the general (terminal) constraint with the hard or the soft setter, as
// the options of `mpc` choose
void setGeneral(ampc::MPC& mpc,
                const RowVector2d& Hx,
                const MatrixXd& Hu,
                double lo,
                double hi)
{
  const VectorXd l{VectorXd::Constant(1, lo)}, u{VectorXd::Constant(1, hi)};
  if (mpc.getOptions().num_general_constraints_soft > 0)
    mpc.setGeneralConstraintsSoft(Hx, Hu, l, u);
  else
    mpc.setGeneralConstraintsHard(Hx, Hu, l, u);
}

void setTerminal(ampc::MPC& mpc, const RowVector2d& Hf, double lo, double hi)
{
  const VectorXd l{VectorXd::Constant(1, lo)}, u{VectorXd::Constant(1, hi)};
  if (mpc.getOptions().num_terminal_constraints_soft > 0)
    mpc.setTerminalConstraintsSoft(Hf, l, u);
  else
    mpc.setTerminalConstraintsHard(Hf, l, u);
}

// x_k + u_k <= 3 at every step (active) and the final position below 0.8:
// with a large enough L1 penalty (exact) the soft constraints give the hard
// solution with zero slack
template <ampc::Formulation F> void checkSoftMatchesHardWhenFeasible()
{
  auto set = [](ampc::MPC& mpc) {
    configure(mpc);
    setGeneral(mpc, RowVector2d{1.0, 0.0}, MatrixXd::Identity(1, 1), -inf, 3.0);
    setTerminal(mpc, RowVector2d{1.0, 0.0}, -inf, 0.8);
  };
  ampc::MPC hard{2, 1, param, general_and_terminal, F};
  set(hard);
  ConstraintInspector soft{2, 1, param, soft_both, F};
  set(soft);
  soft.setGeneralConstraintPenalties(VectorXd::Constant(1, 10.0),
                                     VectorXd::Constant(1, 100.0));
  soft.setTerminalConstraintPenalties(VectorXd::Constant(1, 10.0),
                                      VectorXd::Constant(1, 100.0));

  const VectorXd c_hard{solveControlPoints(hard, Vector2d::Zero())};
  const VectorXd c_soft{solveControlPoints(soft, Vector2d::Zero())};
  EXPECT_TRUE(expectEigenNear(c_soft, c_hard, 1e-7));
  EXPECT_LT(soft.variables("general_slacks").cwiseAbs().maxCoeff(), 1e-8);
  EXPECT_LT(soft.variables("terminal_slacks").cwiseAbs().maxCoeff(), 1e-8);
  // the terminal constraint is active, so the comparison means something
  EXPECT_NEAR(states(soft)(0, T - 1), 0.8, 1e-7);
}

TEST(GeneralConstraintsTester,
     givenFeasibleConstraints_CondensedSoftMatchesHard)
{
  checkSoftMatchesHardWhenFeasible<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenFeasibleConstraints_SparseSoftMatchesHard)
{
  checkSoftMatchesHardWhenFeasible<ampc::Formulation::Sparse>();
}

// Starting past a position limit (a state-only general constraint) and with
// a final position the inputs can not reach, the hard problem is infeasible;
// the soft one solves, each slack is its constraint's largest violation, and
// both formulations agree
template <ampc::Formulation F> VectorXd checkSoftRecoversInfeasible()
{
  const Vector2d x_outside{0.9, 0.0};
  auto set = [](ampc::MPC& mpc) {
    configure(mpc);
    setGeneral(mpc, RowVector2d{1.0, 0.0}, MatrixXd::Zero(1, 1), -0.5, 0.5);
    setTerminal(mpc, RowVector2d{1.0, 0.0}, -inf, -1.0);
  };
  ampc::MPC hard{2, 1, param, general_and_terminal, F};
  set(hard);
  EXPECT_TRUE(hard.initializeSolver(polishedSettings()));
  EXPECT_EQ(hard.solve(x_outside), ampc::SolveStatus::PrimalInfeasible);

  ConstraintInspector soft{2, 1, param, soft_both, F};
  set(soft);
  soft.setGeneralConstraintPenalties(VectorXd::Constant(1, 10.0),
                                     VectorXd::Constant(1, 100.0));
  soft.setTerminalConstraintPenalties(VectorXd::Constant(1, 10.0),
                                      VectorXd::Constant(1, 100.0));
  const VectorXd c{solveControlPoints(soft, x_outside)};
  // the state rows are x_1, ..., x_{T-1}; x_0 is not constrained
  const MatrixXd x{states(soft)};
  const double general_violation{x.row(0).head(T - 1).cwiseAbs().maxCoeff()
                                 - 0.5};
  const double s_general{soft.variables("general_slacks")(0)};
  const double s_terminal{soft.variables("terminal_slacks")(0)};
  EXPECT_GT(s_general, 0.1);
  EXPECT_NEAR(s_general, general_violation, 1e-7);
  EXPECT_GT(s_terminal, 0.1);
  EXPECT_NEAR(s_terminal, x(0, T - 1) + 1.0, 1e-7);
  return c;
}

TEST(GeneralConstraintsTester, givenInfeasibleConstraints_SoftSolves)
{
  EXPECT_TRUE(expectEigenNear(
      checkSoftRecoversInfeasible<ampc::Formulation::Condensed>(),
      checkSoftRecoversInfeasible<ampc::Formulation::Sparse>(), 1e-7));
}

// A soft x_k + u_k <= 3 from position 6.5 with |u| <= 3: the k = 0 row, which
// involves the measured state, can not be met (x_0 + u_0 >= 3.5), so the hard
// constraint is infeasible and the soft one is violated by 0.5 at u_0 = -3
template <ampc::Formulation F> VectorXd checkSoftInitialRow()
{
  const Vector2d x0{6.5, 0.0};
  auto set = [](ampc::MPC& mpc) {
    configure(mpc);
    setGeneral(mpc, RowVector2d{1.0, 0.0}, MatrixXd::Ones(1, 1), -inf, 3.0);
  };
  ampc::MPC hard{2, 1, param, general_only, F};
  set(hard);
  EXPECT_TRUE(hard.initializeSolver(polishedSettings()));
  EXPECT_EQ(hard.solve(x0), ampc::SolveStatus::PrimalInfeasible);

  ConstraintInspector soft{2, 1, param,
                           ampc::Options{.num_general_constraints_soft = 1}, F};
  set(soft);
  soft.setGeneralConstraintPenalties(VectorXd::Constant(1, 10.0),
                                     VectorXd::Constant(1, 100.0));
  // the input limit is active, where polishing does not finish, so tight
  // tolerances instead
  ampc::OSQPSettings settings{polishedSettings()};
  settings.eps_abs = settings.eps_rel = 1e-10;
  settings.max_iter = 1000000;
  EXPECT_TRUE(soft.initializeSolver(settings));
  EXPECT_EQ(soft.solve(x0), ampc::SolveStatus::Success);
  VectorXd c{param.num_control_points};
  soft.getInputControlPoints(c);
  EXPECT_NEAR(inputs(soft)(0), -3.0, 1e-7);
  EXPECT_NEAR(soft.variables("general_slacks")(0), 0.5, 1e-7);
  return c;
}

TEST(GeneralConstraintsTester, givenInfeasibleInitialRow_SoftSolves)
{
  EXPECT_TRUE(
      expectEigenNear(checkSoftInitialRow<ampc::Formulation::Condensed>(),
                      checkSoftInitialRow<ampc::Formulation::Sparse>(), 1e-7));
}

// Hard x_k + u_k <= 3 and a soft position limit |x_k| <= 0.5 starting past
// it: the hard constraint holds exactly at every step, the soft one is
// violated by its slack, and each family's blocks hold only its constraints
template <ampc::Formulation F> VectorXd checkMixedHardAndSoft()
{
  const Vector2d x0{0.9, 0.0};
  ConstraintInspector mpc{2, 1, param,
                          ampc::Options{.num_general_constraints_hard = 1,
                                        .num_general_constraints_soft = 1},
                          F};
  configure(mpc);
  mpc.setReferenceState(Vector2d{5.0, 0.0}); // pushes against both
  mpc.setGeneralConstraintsHard(RowVector2d{1.0, 0.0}, MatrixXd::Ones(1, 1),
                                VectorXd::Constant(1, -inf),
                                VectorXd::Constant(1, 3.0));
  mpc.setGeneralConstraintsSoft(RowVector2d{1.0, 0.0}, MatrixXd::Zero(1, 1),
                                VectorXd::Constant(1, -0.5),
                                VectorXd::Constant(1, 0.5));
  mpc.setGeneralConstraintPenalties(VectorXd::Constant(1, 10.0),
                                    VectorXd::Constant(1, 100.0));
  // each setter keeps its own constraints
  EXPECT_EQ(mpc.getGeneralConstraintMaxHard()(0), 3.0);
  EXPECT_EQ(mpc.getGeneralConstraintMaxSoft()(0), 0.5);
  EXPECT_EQ(mpc.getGeneralConstraintInputMatrixSoft()(0, 0), 0.0);
  // the hard constraint is active at many steps, where polishing does not
  // finish, so tight tolerances instead
  ampc::OSQPSettings settings{polishedSettings()};
  settings.eps_abs = settings.eps_rel = 1e-10;
  settings.max_iter = 1000000;
  EXPECT_TRUE(mpc.initializeSolver(settings));
  EXPECT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  VectorXd c{param.num_control_points};
  mpc.getInputControlPoints(c);
  EXPECT_EQ(mpc.constraintBlocks().general_constraints.size, T);
  EXPECT_EQ(mpc.constraintBlocks().soft_general_constraints.size, 2 * T + 1);

  const MatrixXd x{states(mpc)};
  const VectorXd u{inputs(mpc)};
  VectorXd g{T};
  g(0) = x0(0) + u(0);
  for (int k{1}; k < T; ++k)
    g(k) = x(0, k - 1) + u(k);
  EXPECT_LE(g.maxCoeff(), 3.0 + 1e-7);
  const double s{mpc.variables("general_slacks")(0)};
  EXPECT_GT(s, 0.1);
  EXPECT_NEAR(s, x.row(0).head(T - 1).cwiseAbs().maxCoeff() - 0.5, 1e-7);
  return c;
}

TEST(GeneralConstraintsTester, givenMixedConstraints_OnlySoftOnesAreViolated)
{
  EXPECT_TRUE(expectEigenNear(
      checkMixedHardAndSoft<ampc::Formulation::Condensed>(),
      checkMixedHardAndSoft<ampc::Formulation::Sparse>(), 1e-7));
}

// A soft block is the upper rows (slack -1), the lower rows (slack +1), then
// s >= 0, with the hard block's rows in both; the k = 0 rows keep Hx x_0 in
// their bounds
template <ampc::Formulation F> void checkSoftBlockLayout()
{
  const RowVector2d Hx{1.0, 0.5}, Hf{0.3, 1.0};
  const MatrixXd Hu{MatrixXd::Constant(1, 1, 0.7)};
  const Vector2d x0{0.2, -0.1};
  auto set = [&](ampc::MPC& mpc) {
    configure(mpc);
    setGeneral(mpc, Hx, Hu, -1.0, 2.0);
    setTerminal(mpc, Hf, -3.0, 4.0);
  };
  ConstraintInspector hard{2, 1, param, general_and_terminal, F};
  set(hard);
  hard.assemble(x0);
  ConstraintInspector soft{2, 1, param, soft_both, F};
  set(soft);
  soft.setGeneralConstraintPenalties(VectorXd::Ones(1), VectorXd::Ones(1));
  soft.setTerminalConstraintPenalties(VectorXd::Ones(1), VectorXd::Ones(1));
  soft.assemble(x0);

  const std::vector<ampc::QPBlock> vars{soft.getQPVariableBlocks()};
  ASSERT_GE(vars.size(), 2u);
  const ampc::QPBlock& gs{vars[vars.size() - 2]};
  const ampc::QPBlock& ts{vars.back()};
  EXPECT_EQ(gs.name, "general_slacks");
  EXPECT_EQ(ts.name, "terminal_slacks");
  EXPECT_EQ(gs.size, 1);
  EXPECT_EQ(ts.size, 1);
  EXPECT_EQ(ts.offset, gs.offset + 1);
  EXPECT_EQ(soft.getNumQPVariables(), hard.getNumQPVariables() + 2);

  const MatrixXd A_hard{hard.A()}, A_soft{soft.A()};
  const int n_hard{hard.getNumQPVariables()};
  struct Block
  {
    ampc::detail::ConstraintBlock hard, soft;
    int slack;
    double lo, hi;
  };
  const std::vector<Block> blocks{
      {hard.constraintBlocks().general_constraints,
       soft.constraintBlocks().soft_general_constraints, gs.offset, -1.0, 2.0},
      {hard.constraintBlocks().terminal_constraints,
       soft.constraintBlocks().soft_terminal_constraints, ts.offset, -3.0,
       4.0}};
  for (const Block& b : blocks) {
    const int rows{b.hard.size};
    ASSERT_EQ(b.soft.size, 2 * rows + 1);
    const int upper{b.soft.offset}, lower{upper + rows}, nonneg{lower + rows};
    for (int r{0}; r < rows; ++r) {
      SCOPED_TRACE(::testing::Message() << "row " << r);
      const auto hard_row{A_hard.row(b.hard.offset + r)};
      EXPECT_TRUE(
          expectEigenNear(A_soft.row(upper + r).head(n_hard), hard_row, 0.0));
      EXPECT_TRUE(
          expectEigenNear(A_soft.row(lower + r).head(n_hard), hard_row, 0.0));
      EXPECT_EQ(A_soft(upper + r, b.slack), -1.0);
      EXPECT_EQ(A_soft(lower + r, b.slack), 1.0);
      // the upper rows bound above, the lower rows below, as the hard row
      EXPECT_EQ(soft.l()(upper + r), -inf);
      EXPECT_EQ(soft.u()(upper + r), hard.u()(b.hard.offset + r));
      EXPECT_EQ(soft.l()(lower + r), hard.l()(b.hard.offset + r));
      EXPECT_EQ(soft.u()(lower + r), inf);
    }
    EXPECT_EQ(A_soft(nonneg, b.slack), 1.0);
    EXPECT_EQ(A_soft.row(nonneg).sum(), 1.0);
    EXPECT_EQ(soft.l()(nonneg), 0.0);
    EXPECT_EQ(soft.u()(nonneg), inf);
  }
  // the k = 0 row bounds Hu u_0 by h - Hx x_0
  EXPECT_DOUBLE_EQ(
      soft.u()(soft.constraintBlocks().soft_general_constraints.offset),
      2.0 - Hx.dot(x0));
  EXPECT_EQ(soft.constraintBlocks().general_constraints.size, 0);
  EXPECT_EQ(soft.constraintBlocks().terminal_constraints.size, 0);
}

TEST(GeneralConstraintsTester,
     givenSoftConstraints_CondensedBlocksHoldBothSides)
{
  checkSoftBlockLayout<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenSoftConstraints_SparseBlocksHoldBothSides)
{
  checkSoftBlockLayout<ampc::Formulation::Sparse>();
}

// New matrices and penalties applied by prepare() give exactly the QP of a
// freshly built MPC
template <ampc::Formulation F> void checkSoftChangeMatchesFreshMPC()
{
  auto set = [](ampc::MPC& mpc, double s) {
    configure(mpc);
    mpc.setGeneralConstraintsSoft(
        s * RowVector2d{1.0, 0.2}, MatrixXd::Constant(1, 1, 0.5 * s),
        VectorXd::Constant(1, -inf), VectorXd::Constant(1, 2.0));
    mpc.setTerminalConstraintsSoft(s * RowVector2d{1.0, 0.5},
                                   VectorXd::Constant(1, -inf),
                                   VectorXd::Constant(1, 1.5));
    mpc.setGeneralConstraintPenalties(VectorXd::Constant(1, 10.0 * s),
                                      VectorXd::Constant(1, 3.0 * s));
    mpc.setTerminalConstraintPenalties(VectorXd::Constant(1, 20.0 * s),
                                       VectorXd::Constant(1, 4.0 * s));
  };
  const Vector2d x0{0.1, 0.0};
  ConstraintInspector changed{2, 1, param, soft_both, F};
  set(changed, 1.0);
  ASSERT_TRUE(changed.initializeSolver(polishedSettings()));
  ASSERT_EQ(changed.solve(x0), ampc::SolveStatus::Success);
  set(changed, 1.3);
  ASSERT_EQ(changed.solve(x0), ampc::SolveStatus::Success);
  EXPECT_TRUE(changed.isWithinSparsityPattern());

  ConstraintInspector fresh{2, 1, param, soft_both, F};
  set(fresh, 1.3);
  ASSERT_TRUE(fresh.initializeSolver(polishedSettings()));
  ASSERT_EQ(fresh.solve(x0), ampc::SolveStatus::Success);

  const ampc::QuadraticProgram qp_changed{changed.getQP()};
  const ampc::QuadraticProgram qp_fresh{fresh.getQP()};
  EXPECT_TRUE(
      expectEigenNear(MatrixXd(qp_changed.P), MatrixXd(qp_fresh.P), 0.0));
  EXPECT_TRUE(
      expectEigenNear(MatrixXd(qp_changed.A), MatrixXd(qp_fresh.A), 0.0));
  EXPECT_TRUE(expectEigenNear(qp_changed.q, qp_fresh.q, 0.0));
  EXPECT_TRUE(expectEigenNear(qp_changed.l, qp_fresh.l, 0.0));
  EXPECT_TRUE(expectEigenNear(qp_changed.u, qp_fresh.u, 0.0));
}

TEST(GeneralConstraintsTester, givenSoftChanges_CondensedMatchesFreshMPC)
{
  checkSoftChangeMatchesFreshMPC<ampc::Formulation::Condensed>();
}

TEST(GeneralConstraintsTester, givenSoftChanges_SparseMatchesFreshMPC)
{
  checkSoftChangeMatchesFreshMPC<ampc::Formulation::Sparse>();
}

TEST(GeneralConstraintsTester, givenSoftOptions_ValidatesSetup)
{
  for (const bool general : {true, false}) {
    SCOPED_TRACE(general ? "general" : "terminal");
    ampc::MPC mpc{2, 1, param, general ? soft_general : soft_terminal};
    configure(mpc);
    if (general)
      mpc.setGeneralConstraintsSoft(RowVector2d{1, 0}, MatrixXd::Zero(1, 1),
                                    VectorXd::Constant(1, -1),
                                    VectorXd::Constant(1, 1));
    else
      mpc.setTerminalConstraintsSoft(RowVector2d{1, 0},
                                     VectorXd::Constant(1, -1),
                                     VectorXd::Constant(1, 1));
    expectLogicErrorWithMessage([&]() { (void)mpc.initializeSolver(); },
                                "penalties must be set");
    auto set = [&](const VectorXd& l1, const VectorXd& l2) {
      if (general)
        mpc.setGeneralConstraintPenalties(l1, l2);
      else
        mpc.setTerminalConstraintPenalties(l1, l2);
    };
    expectInvalidArgumentWithMessage(
        [&]() { set(Vector2d::Ones(), VectorXd::Ones(1)); },
        "must have size 1");
    expectInvalidArgumentWithMessage(
        [&]() { set(VectorXd::Constant(1, -1.0), VectorXd::Zero(1)); },
        "non-negative");
    // zero until set
    EXPECT_EQ((general ? mpc.getGeneralConstraintL1Penalties()
                       : mpc.getTerminalConstraintL1Penalties())(0),
              0.0);
    set(VectorXd::Constant(1, 2.0), VectorXd::Constant(1, 3.0));
    EXPECT_EQ((general ? mpc.getGeneralConstraintL1Penalties()
                       : mpc.getTerminalConstraintL1Penalties())(0),
              2.0);
    EXPECT_EQ((general ? mpc.getGeneralConstraintL2Penalties()
                       : mpc.getTerminalConstraintL2Penalties())(0),
              3.0);
    EXPECT_TRUE(mpc.initializeSolver());
  }

  ampc::MPC hard{2, 1, param, general_and_terminal};
  expectLogicErrorWithMessage(
      [&]() {
        hard.setGeneralConstraintPenalties(VectorXd::Ones(1),
                                           VectorXd::Ones(1));
      },
      "Soft general constraints are not enabled");
  expectLogicErrorWithMessage(
      [&]() {
        hard.setTerminalConstraintPenalties(VectorXd::Ones(1),
                                            VectorXd::Ones(1));
      },
      "Soft terminal constraints are not enabled");
  expectLogicErrorWithMessage(
      [&]() { (void)hard.getGeneralConstraintL2Penalties(); },
      "Soft general constraints are not enabled");
  expectLogicErrorWithMessage(
      [&]() { (void)hard.getTerminalConstraintL1Penalties(); },
      "Soft terminal constraints are not enabled");
}

TEST(GeneralConstraintsTester, givenSoftConstraints_PrintsPenalties)
{
  ampc::MPC mpc{2, 1, ampc::Parameterization::linearInterp(4, 3), soft_both};
  mpc.setGeneralConstraintPenalties(VectorXd::Constant(1, 1),
                                    VectorXd::Constant(1, 2));
  mpc.setTerminalConstraintPenalties(VectorXd::Constant(1, 3),
                                     VectorXd::Constant(1, 4));
  std::ostringstream inline_os, multiline_os;
  printInline(inline_os, mpc);
  print(multiline_os, mpc);
  EXPECT_NE(inline_os.str().find("num_general_constraints_soft=1"),
            std::string::npos);
  EXPECT_NE(inline_os.str().find(", h_soft_l1=[1], h_soft_l2=[2]"),
            std::string::npos)
      << inline_os.str();
  EXPECT_NE(inline_os.str().find(", hf_soft_l1=[3], hf_soft_l2=[4])"),
            std::string::npos)
      << inline_os.str();
  EXPECT_NE(multiline_os.str().find("\n  h_soft_l1 = [1]\n  h_soft_l2 = [2]"),
            std::string::npos)
      << multiline_os.str();
  EXPECT_NE(multiline_os.str().find("\n  hf_soft_l1 = [3]\n  hf_soft_l2 = [4]"),
            std::string::npos)
      << multiline_os.str();
}

} // namespace
