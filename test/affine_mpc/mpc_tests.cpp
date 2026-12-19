#include <Eigen/Core>
#include <cmath>
#include <cstdlib>
#include <gtest/gtest.h>
#include <limits>

#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/parameterization.hpp"
#include "qp_builder.hpp" // internal (src/): the row layout
#include "utils.hpp"

namespace ampc = affine_mpc;
using namespace Eigen;
using ampc::operator<<;

// Tests use varying parameters for the MPC class, so a GTest fixture is not
// used. The shared rows (input bounds and slew rates) are the same in every
// formulation; the condensed one has no rows of its own.
class MPCTester : public ampc::MPC
{
public:
  MPCTester(const int n,
            const int m,
            const ampc::Parameterization& param,
            const ampc::Options& opts = {}) :
      MPC{n, m, param, opts}
  {}
  auto getAd() const { return readModel(*this).Ad; }
  auto getBd() const { return readModel(*this).Bd; }
  auto getWd() const { return readModel(*this).wd; }
  // the bound rows are written when the pending changes are applied; the
  // views are read-only so a test can not write into the QP storage
  MatrixXd getASlew() const
  {
    return denseA(this->qp()).middleRows(slewOffset(), slewRows());
  }
  auto getLSlew()
  {
    applyChanges();
    return this->qp().l.segment(slewOffset(), slewRows());
  }
  auto getUSlew()
  {
    applyChanges();
    return this->qp().u.segment(slewOffset(), slewRows());
  }
  MatrixXd getASatU() const
  {
    return denseA(this->qp())
        .middleRows(inputBounds().offset, inputBounds().size);
  }
  auto getLSatU()
  {
    applyChanges();
    return this->qp().l.segment(inputBounds().offset, inputBounds().size);
  }
  auto getUSatU()
  {
    applyChanges();
    return this->qp().u.segment(inputBounds().offset, inputBounds().size);
  }
  DataChangeSet getPendingChanges() const { return pendingChanges(); }
  void applyChanges() { (void)qpUpdateX0(Eigen::VectorXd::Zero(state_dim_)); }

protected:
  ampc::detail::ConstraintBlock inputBounds() const
  {
    return qpBuilder().constraintBlocks().input_bounds;
  }
  // the initial slew rows directly precede the control point slew rows
  int slewOffset() const { return inputBounds().offset + inputBounds().size; }
  int slewRows() const
  {
    const ampc::detail::ConstraintBlocks& blocks{
        qpBuilder().constraintBlocks()};
    return blocks.initial_slew.size + blocks.slew_bounds.size;
  }
};

TEST(MPCTester, givenParams_StoresParameterization)
{
  // the banded basis itself is tested in parameterization_tests.cpp
  const int n{2}, m{1}, T{10}, n_ctrls{5}, deg{2};
  const ampc::Parameterization param{
      ampc::Parameterization::bspline(T, deg, n_ctrls)};
  MPCTester msd_mpc{n, m, param};

  const ampc::Parameterization& stored{msd_mpc.getParameterization()};
  EXPECT_EQ(stored.horizon_steps, T);
  EXPECT_EQ(stored.degree, deg);
  EXPECT_EQ(stored.num_control_points, n_ctrls);
  EXPECT_TRUE(expectEigenNear(stored.knots, param.knots, 0.0));
  EXPECT_TRUE(expectEigenNear(stored.band_start, param.band_start, 0.0));
  EXPECT_TRUE(expectEigenNear(stored.band_weights, param.band_weights, 0.0));
}

TEST(MPCTester, givenConfiguration_GettersReturnSetValues)
{
  const int n{2}, m{2}, T{6}, nc{3};
  const auto param{ampc::Parameterization::linearInterp(T, nc)};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints,
                           .slew_initial_input = true,
                           .slew_bounds = ampc::SlewBoundMode::ControlPoints,
                           .state_bounds = ampc::StateBoundMode::Hard};
  MPCTester base{n, m, param, opts};

  const ampc::Options& got{base.getOptions()};
  EXPECT_EQ(got.input_cost, opts.input_cost);
  EXPECT_EQ(got.slew_initial_input, opts.slew_initial_input);
  EXPECT_EQ(got.slew_bounds, opts.slew_bounds);
  EXPECT_EQ(got.state_bounds, opts.state_bounds);
  EXPECT_EQ(got.input_bounds, opts.input_bounds);

  // defaults before the setters are called
  // isConstant() compares approximately, which fails for infinities
  const double inf{std::numeric_limits<double>::infinity()};
  EXPECT_TRUE((base.getInputMin().array() == -inf).all());
  EXPECT_TRUE((base.getSlewRate().array() == inf).all());
  EXPECT_TRUE(base.getPreviousInput().isZero());

  const Vector2d Q{1.0, 2.0}, Qf{3.0, 4.0}, R{0.5, 0.6};
  base.setStateWeights(Q, Qf);
  base.setInputWeights(R);
  ASSERT_TRUE(expectEigenNear(base.getStateWeights(), Q, 0.0));
  ASSERT_TRUE(expectEigenNear(base.getStateWeightsTerminal(),
                              MatrixXd{Qf.asDiagonal()}, 0.0));
  ASSERT_TRUE(expectEigenNear(base.getInputWeights(), R, 0.0));

  const Vector2d u_min{-1.0, -2.0}, u_max{1.0, 2.0};
  base.setInputLimits(u_min, u_max);
  ASSERT_TRUE(expectEigenNear(base.getInputMin(), u_min, 0.0));
  ASSERT_TRUE(expectEigenNear(base.getInputMax(), u_max, 0.0));

  const Vector2d x_min{-5.0, -6.0}, x_max{5.0, 6.0};
  base.setStateLimits(x_min, x_max);
  ASSERT_TRUE(expectEigenNear(base.getStateMin(), x_min, 0.0));
  ASSERT_TRUE(expectEigenNear(base.getStateMax(), x_max, 0.0));

  const Vector2d slew{0.1, 0.2}, slew0{0.3, 0.4}, u_prev{0.7, 0.8};
  base.setSlewRate(slew);
  base.setSlewRateInitial(slew0);
  base.setPreviousInput(u_prev);
  ASSERT_TRUE(expectEigenNear(base.getSlewRate(), slew, 0.0));
  ASSERT_TRUE(expectEigenNear(base.getSlewRateInitial(), slew0, 0.0));
  ASSERT_TRUE(expectEigenNear(base.getPreviousInput(), u_prev, 0.0));

  const VectorXd x_ref{VectorXd::LinSpaced(n * T, 0.0, 1.0)};
  const VectorXd ctrls_ref{VectorXd::LinSpaced(m * nc, -1.0, 1.0)};
  base.setReferenceStateTrajectory(x_ref);
  base.setReferenceInputControlPoints(ctrls_ref);
  ASSERT_TRUE(expectEigenNear(base.getReferenceStateTrajectory(), x_ref, 0.0));
  ASSERT_TRUE(
      expectEigenNear(base.getReferenceInputControlPoints(), ctrls_ref, 0.0));
}

TEST(MPCTester, givenDisabledOptions_OptionalGettersThrow)
{
  MPCTester base{2, 1, ampc::Parameterization::linearInterp(5, 3)};
  expectLogicErrorWithMessage([&]() { (void)base.getInputWeights(); },
                              "Input cost is not enabled");
  expectLogicErrorWithMessage(
      [&]() { (void)base.getReferenceInputControlPoints(); },
      "Requires input_cost to be InputCostMode::ControlPoints");
  expectLogicErrorWithMessage(
      [&]() { (void)base.getReferenceInputTrajectory(); },
      "Requires input_cost to be InputCostMode::Trajectory");
  expectLogicErrorWithMessage([&]() { (void)base.getStateMin(); },
                              "State bounds are not enabled");
  expectLogicErrorWithMessage([&]() { (void)base.getStateMax(); },
                              "State bounds are not enabled");
  expectLogicErrorWithMessage([&]() { (void)base.getSlewRate(); },
                              "Slew rate is not enabled");
  expectLogicErrorWithMessage([&]() { (void)base.getSlewRateInitial(); },
                              "Initial slew rate is not enabled");
  expectLogicErrorWithMessage(
      [&]() { (void)base.getPreviousInput(); },
      "The initial slew rate and the input rate cost are not enabled");
  expectLogicErrorWithMessage([&]() { (void)base.getInputRateWeights(); },
                              "Input rate cost is not enabled");
}

TEST(MPCTester, givenSetters_MarkTheirChangeCategoriesOnly)
{
  const int n{2}, m{1};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints,
                           .slew_initial_input = true,
                           .slew_bounds = ampc::SlewBoundMode::ControlPoints,
                           .state_bounds = ampc::StateBoundMode::Hard};
  MPCTester base{n, m, ampc::Parameterization::linearInterp(5, 3), opts};
  using ampc::detail::DataChange;
  using ampc::detail::DataChangeSet;

  // nothing is in the QP before the first update, so everything is pending
  EXPECT_EQ(base.getPendingChanges(), DataChangeSet::all());
  base.applyChanges();
  EXPECT_TRUE(base.getPendingChanges().empty());

  const Vector2d v2{Vector2d::Ones()};
  const VectorXd v1{VectorXd::Ones(m)};
  auto expectMarks = [&](const std::function<void()>& setter,
                         DataChangeSet expected, const char* name) {
    SCOPED_TRACE(name);
    setter();
    EXPECT_EQ(base.getPendingChanges(), expected);
    base.applyChanges();
    EXPECT_TRUE(base.getPendingChanges().empty());
  };

  const Matrix2d Ad{Matrix2d::Identity()};
  expectMarks([&] { base.setModelDiscrete(Ad, v2, v2); },
              DataChange::Model | DataChange::ModelOffset, "setModelDiscrete");
  expectMarks([&] { base.setModelContinuous2Discrete(Ad, v2, v2, 0.1); },
              DataChange::Model | DataChange::ModelOffset,
              "setModelContinuous2Discrete");
  expectMarks([&] { base.setModelOffsetDiscrete(v2); }, DataChange::ModelOffset,
              "setModelOffsetDiscrete");
  expectMarks([&] { base.setModelOffsetContinuous2Discrete(v2); },
              DataChange::ModelOffset, "setModelOffsetContinuous2Discrete");
  expectMarks([&] { base.setStateWeights(v2); }, DataChange::Weights,
              "setStateWeights");
  expectMarks([&] { base.setStateWeights(v2, v2); }, DataChange::Weights,
              "setStateWeights(Q, Qf)");
  expectMarks([&] { base.setInputWeights(v1); }, DataChange::Weights,
              "setInputWeights");
  expectMarks([&] { base.setStateWeightsTerminal(v2); }, DataChange::Weights,
              "setStateWeightsTerminal");
  expectMarks([&] { base.setReferenceState(v2); }, DataChange::References,
              "setReferenceState");
  expectMarks([&] { base.setReferenceStateTrajectory(VectorXd::Ones(10)); },
              DataChange::References, "setReferenceStateTrajectory");
  expectMarks([&] { base.setReferenceInput(v1); }, DataChange::References,
              "setReferenceInput");
  expectMarks([&] { base.setReferenceInputControlPoints(VectorXd::Ones(3)); },
              DataChange::References, "setReferenceInputControlPoints");
  expectMarks([&] { base.setInputLimits(-v1, v1); }, DataChange::Limits,
              "setInputLimits");
  expectMarks([&] { base.setStateLimits(-v2, v2); }, DataChange::Limits,
              "setStateLimits");
  expectMarks([&] { base.setSlewRate(v1); }, DataChange::Limits, "setSlewRate");
  expectMarks([&] { base.setSlewRateInitial(v1); }, DataChange::Limits,
              "setSlewRateInitial");
  expectMarks([&] { base.setPreviousInput(v1); }, DataChange::PreviousInput,
              "setPreviousInput");

  // categories accumulate until they are applied
  base.setStateWeights(v2);
  base.setReferenceState(v2);
  EXPECT_EQ(base.getPendingChanges(),
            DataChange::Weights | DataChange::References);
}

TEST(MPCTester, givenContinuousLinearSystem_DiscretizesCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::MatrixXd A{n, n}, B{n, m}, w{n, 1};
  A << 0, 1, -0.6, -0.1;
  B << 0, 0.2;
  w.setZero();

  double ts{0.1};
  base.setModelContinuous2Discrete(A, B, w, ts);

  Eigen::MatrixXd Ad_expected{n, n}, Bd_expected{n, m}, wd_expected{n, 1};
  Ad_expected << 0.99701147, 0.09940219, -0.05964131, 0.98707125;
  Bd_expected << 0.00099618, 0.01988044;
  wd_expected.setZero();

  ASSERT_TRUE(expectEigenNear(Ad_expected, base.getAd(), 1e-6));
  ASSERT_TRUE(expectEigenNear(Bd_expected, base.getBd(), 1e-6));
  ASSERT_TRUE(expectEigenNear(wd_expected, base.getWd(), 1e-6));
}

// This is a Quadcopter system (with throttle and angular rates as inputs)
// linearized about equilibrium
TEST(MPCTester,
     givenContinuousSystemLinearizedAtEquilibrium_DiscretizesCorrectly)
{
  const int n{9}, m{4}, T{5}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::MatrixXd A{n, n}, B{n, m}, w{n, 1};
  A.setZero();
  A(0, 6) = A(1, 7) = A(2, 8) = 1;
  A(6, 4) = -9.81;
  A(7, 3) = 9.81;
  A(6, 6) = A(7, 7) = -0.1;

  B.setZero();
  B(8, 0) = -9.81 / 0.5;
  B(3, 1) = B(4, 2) = B(5, 3) = 1;

  w.setZero();

  double dt{0.1};
  base.setModelContinuous2Discrete(A, B, w, dt);

  Eigen::MatrixXd Ad_expected{n, n}, Bd_expected{n, m}, wd_expected{n, 1};
  // clang-format off
  Ad_expected << 1, 0, 0, 0,     -0.0488869, 0, 0.0995017, 0,   0,
                 0, 1, 0, 0.0488869, 0,      0, 0,   0.0995017, 0,
                 0, 0, 1, 0,         0,      0, 0,         0,   0.1,
                 0, 0, 0, 1,         0,      0, 0,         0,   0,
                 0, 0, 0, 0,         1,      0, 0,         0,   0,
                 0, 0, 0, 0,         0,      1, 0,         0,   0,
                 0, 0, 0, 0,     -0.9761113, 0, 0.9900498, 0,   0,
                 0, 0, 0, 0.9761113, 0,      0, 0,   0.9900498, 0,
                 0, 0, 0, 0,         0,      0, 0,         0,   1;

  Bd_expected << 0,      0, -0.0016309, 0,
                 0,   0.0016309, 0,     0,
                -0.0981, 0,      0,     0,
                 0,      0.1,    0,     0,
                 0,      0,      0.1,   0,
                 0,      0,      0,     0.1,
                 0,      0, -0.0488869, 0,
                 0,   0.0488869, 0,     0,
                -1.962,  0,      0,     0;
  // clang-format on

  wd_expected.setZero();

  ASSERT_TRUE(expectEigenNear(Ad_expected, base.getAd(), 1e-6));
  ASSERT_TRUE(expectEigenNear(Bd_expected, base.getBd(), 1e-6));
  ASSERT_TRUE(expectEigenNear(wd_expected, base.getWd(), 1e-6));
}

// ||A*dt|| = 10, outside the range where an unscaled Taylor series is reliable
TEST(MPCTester, givenStiffScalarSystem_DiscretizesCorrectly)
{
  const int n{1}, m{1}, T{5}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  const double a{-100}, b{3}, w{2}, dt{0.1};
  base.setModelContinuous2Discrete(MatrixXd::Constant(1, 1, a),
                                   MatrixXd::Constant(1, 1, b),
                                   VectorXd::Constant(1, w), dt, 1e-12);

  const double e{std::exp(a * dt)};
  const double g{(e - 1) / a}; // integral_0^dt exp(a*s) ds
  EXPECT_NEAR(base.getAd()(0, 0), e, 1e-12);
  EXPECT_NEAR(base.getBd()(0, 0), g * b, 1e-12);
  EXPECT_NEAR(base.getWd()(0), g * w, 1e-12);
}

// Singular A (integrator) with a fast pole: ||A*dt|| = 50
TEST(MPCTester, givenIntegratorWithFastPole_DiscretizesCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  const double a{-500}, dt{0.1};
  Matrix2d A;
  A << 0, 1, 0, a;
  const Vector2d B{0, 1}, w{0, 0.5};
  base.setModelContinuous2Discrete(A, B, w, dt, 1e-12);

  const double e{std::exp(a * dt)};
  const double g{(e - 1) / a};   // integral_0^dt exp(a*s) ds
  const double g2{(g - dt) / a}; // integral_0^dt (exp(a*s) - 1) / a ds
  Matrix2d Ad_expected;
  Ad_expected << 1, g, 0, e;
  const Vector2d G_col2{g2, g}; // B and w only excite the second column of G

  ASSERT_TRUE(expectEigenNear(base.getAd(), Ad_expected, 1e-12));
  ASSERT_TRUE(expectEigenNear(base.getBd(), G_col2, 1e-12));
  ASSERT_TRUE(expectEigenNear(base.getWd(), 0.5 * G_col2, 1e-12));
}

// Undamped oscillator with ||A*dt|| = 20 (does not decay, unlike stiff cases)
TEST(MPCTester, givenFastOscillator_DiscretizesCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  const double omega{200}, dt{0.1};
  Matrix2d A;
  A << 0, omega, -omega, 0;
  const Vector2d B{0, 1}, w{1, 0};
  base.setModelContinuous2Discrete(A, B, w, dt, 1e-12);

  const double c{std::cos(omega * dt)}, s{std::sin(omega * dt)};
  Matrix2d Ad_expected, G_expected;
  Ad_expected << c, s, -s, c;
  G_expected << s / omega, (1 - c) / omega, -(1 - c) / omega, s / omega;
  const Vector2d Bd_expected = G_expected * B;
  const Vector2d wd_expected = G_expected * w;

  ASSERT_TRUE(expectEigenNear(base.getAd(), Ad_expected, 1e-10));
  ASSERT_TRUE(expectEigenNear(base.getBd(), Bd_expected, 1e-12));
  ASSERT_TRUE(expectEigenNear(base.getWd(), wd_expected, 1e-12));
}

TEST(MPCTester, givenZeroStateMatrix_DiscretizesCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  const double dt{0.1};
  const Vector2d B{1, 2}, w{3, 4};
  base.setModelContinuous2Discrete(Matrix2d::Zero(), B, w, dt);

  const Vector2d Bd_expected = dt * B;
  const Vector2d wd_expected = dt * w;
  ASSERT_TRUE(base.getAd().isIdentity());
  ASSERT_TRUE(expectEigenNear(base.getBd(), Bd_expected, 1e-15));
  ASSERT_TRUE(expectEigenNear(base.getWd(), wd_expected, 1e-15));
}

TEST(MPCTester, givenInvalidDiscretizationArgs_Throws)
{
  const int n{2}, m{1}, T{5}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Matrix2d A;
  A << 0, 1, -0.6, -0.1;
  const Vector2d B{0, 0.2}, w{0, 0};

  expectInvalidArgumentWithMessage(
      [&]() { base.setModelContinuous2Discrete(A, B, w, 0.0); },
      "dt must be positive");
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelContinuous2Discrete(A, B, w, 0.1, 0.0); },
      "tol must be positive");

  A(0, 0) = std::numeric_limits<double>::quiet_NaN();
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelContinuous2Discrete(A, B, w, 0.1); },
      "Ac*dt must be finite");
}

TEST(MPCConstructorTester, givenEachConstructor_StoresFormulationAndOptions)
{
  using ampc::Formulation;
  const auto param{ampc::Parameterization::linearInterp(10, 4)};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints};
  struct Case
  {
    ampc::MPC mpc;
    Formulation formulation;
    ampc::InputCostMode input_cost;
    int num_control_points;
  };
  const Case cases[]{
      {{2, 1, param}, Formulation::Condensed, ampc::InputCostMode::Off, 4},
      {{2, 1, param, opts},
       Formulation::Condensed,
       ampc::InputCostMode::ControlPoints,
       4},
      {{2, 1, param, opts, Formulation::Sparse},
       Formulation::Sparse,
       ampc::InputCostMode::ControlPoints,
       4},
      {{2, 1, param, Formulation::Sparse},
       Formulation::Sparse,
       ampc::InputCostMode::Off,
       4},
      {{2, 1, 10}, Formulation::Condensed, ampc::InputCostMode::Off, 10},
      {{2, 1, 10, opts},
       Formulation::Condensed,
       ampc::InputCostMode::ControlPoints,
       10},
      {{2, 1, 10, opts, Formulation::Sparse},
       Formulation::Sparse,
       ampc::InputCostMode::ControlPoints,
       10},
      {{2, 1, 10, Formulation::Sparse},
       Formulation::Sparse,
       ampc::InputCostMode::Off,
       10},
  };
  for (const Case& c : cases) {
    EXPECT_EQ(c.mpc.getFormulation(), c.formulation);
    EXPECT_EQ(c.mpc.getOptions().input_cost, c.input_cost);
    EXPECT_EQ(c.mpc.getNumControlPoints(), c.num_control_points);
    EXPECT_EQ(c.mpc.getHorizonSteps(), 10);
    EXPECT_STREQ(c.mpc.getClassName(), "MPC");
    // only the sparse formulation has the states as QP variables
    const int num_states{c.formulation == Formulation::Sparse ? 2 * 10 : 0};
    EXPECT_EQ(c.mpc.getNumQPVariables(), c.num_control_points + num_states);
  }
}

TEST(MPCStreamOperator, givenCondensedAndSparse_FormatsSummary)
{
  const ampc::Parameterization param{5, 1, 3};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints,
                           .slew_initial_input = true,
                           .slew_bounds = ampc::SlewBoundMode::ControlPoints,
                           .state_bounds = ampc::StateBoundMode::Hard};
  ampc::MPC condensed{2, 1, param, opts};
  ampc::MPC sparse{2, 1, param, opts, ampc::Formulation::Sparse};

  condensed.setStateWeights(Vector2d{1.0, 2.0}, Vector2d{3.0, 4.0});
  condensed.setInputWeights(Vector<double, 1>{5.0});
  condensed.setInputLimits(Vector<double, 1>{-6.0}, Vector<double, 1>{7.0});
  condensed.setStateLimits(Vector2d{-8.0, -9.0}, Vector2d{10.0, 11.0});
  condensed.setSlewRateInitial(Vector<double, 1>{12.0});
  condensed.setSlewRate(Vector<double, 1>{13.0});

  sparse.setStateWeights(Vector2d{1.0, 2.0}, Vector2d{3.0, 4.0});
  sparse.setInputWeights(Vector<double, 1>{5.0});
  sparse.setInputLimits(Vector<double, 1>{-6.0}, Vector<double, 1>{7.0});
  sparse.setStateLimits(Vector2d{-8.0, -9.0}, Vector2d{10.0, 11.0});
  sparse.setSlewRateInitial(Vector<double, 1>{12.0});
  sparse.setSlewRate(Vector<double, 1>{13.0});

  std::ostringstream condensed_ss;
  condensed_ss << condensed;
  EXPECT_EQ(condensed_ss.str(),
            "MPC:\n"
            "  formulation = Condensed\n"
            "  state_dim = 2\n"
            "  input_dim = 1\n"
            "  parameterization = Parameterization(horizon_steps=5, degree=1, "
            "num_control_points=3, knots=[0, 0, 2, 4, 4])\n"
            "  options = Options(state_output_cost=States, num_outputs=0, "
            "use_output_feedthrough=false, input_cost=ControlPoints, "
            "use_input_rate_cost=false, use_linear_cost=false, "
            "input_bounds=ControlPoints, "
            "min_refined_intervals=16, "
            "slew_initial_input=true, slew_bounds=ControlPoints, "
            "state_bounds=Hard, bounded_states=[], "
            "num_general_constraints_hard=0, num_general_constraints_soft=0, "
            "num_terminal_constraints_hard=0, num_terminal_constraints_soft=0, "
            "model=TimeInvariant)\n"
            "  solver_initialized = false\n"
            "  Q = [1, 2]\n"
            "  Qf = [3, 4]\n"
            "  R = [5]\n"
            "  u_min = [-6]\n"
            "  u_max = [7]\n"
            "  x_min = [-8, -9]\n"
            "  x_max = [10, 11]\n"
            "  u0_slew = [12]\n"
            "  slew_rate = [13]");

  std::ostringstream condensed_summary_ss;
  ampc::printInline(condensed_summary_ss, condensed);
  EXPECT_EQ(condensed_summary_ss.str(),
            "MPC(formulation=Condensed, state_dim=2, input_dim=1, "
            "parameterization=Parameterization(horizon_steps=5, degree=1, "
            "num_control_points=3, knots=[0, 0, 2, 4, 4]), "
            "options=Options(state_output_cost=States, num_outputs=0, "
            "use_output_feedthrough=false, input_cost=ControlPoints, "
            "use_input_rate_cost=false, use_linear_cost=false, "
            "input_bounds=ControlPoints, "
            "min_refined_intervals=16, "
            "slew_initial_input=true, slew_bounds=ControlPoints, "
            "state_bounds=Hard, bounded_states=[], "
            "num_general_constraints_hard=0, num_general_constraints_soft=0, "
            "num_terminal_constraints_hard=0, num_terminal_constraints_soft=0, "
            "model=TimeInvariant), "
            "solver_initialized=false, "
            "Q=[1, 2], Qf=[3, 4], R=[5], u_min=[-6], u_max=[7], "
            "x_min=[-8, -9], x_max=[10, 11], u0_slew=[12], "
            "slew_rate=[13])");

  std::ostringstream sparse_ss;
  sparse_ss << sparse;
  EXPECT_EQ(sparse_ss.str(),
            "MPC:\n"
            "  formulation = Sparse\n"
            "  state_dim = 2\n"
            "  input_dim = 1\n"
            "  parameterization = Parameterization(horizon_steps=5, degree=1, "
            "num_control_points=3, knots=[0, 0, 2, 4, 4])\n"
            "  options = Options(state_output_cost=States, num_outputs=0, "
            "use_output_feedthrough=false, input_cost=ControlPoints, "
            "use_input_rate_cost=false, use_linear_cost=false, "
            "input_bounds=ControlPoints, "
            "min_refined_intervals=16, "
            "slew_initial_input=true, slew_bounds=ControlPoints, "
            "state_bounds=Hard, bounded_states=[], "
            "num_general_constraints_hard=0, num_general_constraints_soft=0, "
            "num_terminal_constraints_hard=0, num_terminal_constraints_soft=0, "
            "model=TimeInvariant)\n"
            "  solver_initialized = false\n"
            "  Q = [1, 2]\n"
            "  Qf = [3, 4]\n"
            "  R = [5]\n"
            "  u_min = [-6]\n"
            "  u_max = [7]\n"
            "  x_min = [-8, -9]\n"
            "  x_max = [10, 11]\n"
            "  u0_slew = [12]\n"
            "  slew_rate = [13]");

  std::ostringstream sparse_summary_ss;
  ampc::printInline(sparse_summary_ss, sparse);
  EXPECT_EQ(sparse_summary_ss.str(),
            "MPC(formulation=Sparse, state_dim=2, input_dim=1, "
            "parameterization=Parameterization(horizon_steps=5, degree=1, "
            "num_control_points=3, knots=[0, 0, 2, 4, 4]), "
            "options=Options(state_output_cost=States, num_outputs=0, "
            "use_output_feedthrough=false, input_cost=ControlPoints, "
            "use_input_rate_cost=false, use_linear_cost=false, "
            "input_bounds=ControlPoints, "
            "min_refined_intervals=16, "
            "slew_initial_input=true, slew_bounds=ControlPoints, "
            "state_bounds=Hard, bounded_states=[], "
            "num_general_constraints_hard=0, num_general_constraints_soft=0, "
            "num_terminal_constraints_hard=0, num_terminal_constraints_soft=0, "
            "model=TimeInvariant), "
            "solver_initialized=false, "
            "Q=[1, 2], Qf=[3, 4], R=[5], u_min=[-6], u_max=[7], "
            "x_min=[-8, -9], x_max=[10, 11], u0_slew=[12], "
            "slew_rate=[13])");
}

TEST(MPCTester, askedToUpdateTrajectories_updatesCorrectly)
{
  const int n{2}, m{2}, T{3}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::ControlPoints}};

  Eigen::Vector2d x_des{1, 2}, u_des{3, 4};
  base.setReferenceState(x_des);
  base.setReferenceInput(u_des);

  Eigen::Matrix<double, n * T, 1> x_traj_expected;
  x_traj_expected << x_des, x_des, x_des;
  Eigen::Matrix<double, m * nc, 1> u_traj_expected;
  u_traj_expected << u_des, u_des, u_des;

  ASSERT_TRUE(expectEigenNear(x_traj_expected,
                              base.getReferenceStateTrajectory(), 1e-6));
  ASSERT_TRUE(expectEigenNear(u_traj_expected,
                              base.getReferenceInputControlPoints(), 1e-6));
}

TEST(MPCTester, givenStackedOrMatrixReferences_StoresTheSameTrajectory)
{
  const int n{2}, m{2}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::ControlPoints}};

  // column k of the matrix is step k, the same memory as the stacked vector
  const MatrixXd X{MatrixXd::Random(n, T)};
  const VectorXd x{X.reshaped()};
  base.setReferenceStateTrajectory(x);
  ASSERT_TRUE(expectEigenNear(x, base.getReferenceStateTrajectory(), 0));
  base.setReferenceStateTrajectory(2 * X);
  ASSERT_TRUE(expectEigenNear(2 * x, base.getReferenceStateTrajectory(), 0));
  // a block of a larger matrix (its columns are not contiguous)
  MatrixXd big{MatrixXd::Zero(n + 3, T + 2)};
  big.block(1, 2, n, T) = 3 * X;
  base.setReferenceStateTrajectory(big.block(1, 2, n, T));
  ASSERT_TRUE(expectEigenNear(3 * x, base.getReferenceStateTrajectory(), 0));
  expectInvalidArgumentWithMessage(
      [&]() { base.setReferenceStateTrajectory(X.transpose()); },
      "[MPC::setReferenceStateTrajectory] x_traj must be 8x1 or 2x4, got "
      "4x2.");

  const MatrixXd C{MatrixXd::Random(m, nc)};
  base.setReferenceInputControlPoints(C);
  ASSERT_TRUE(
      expectEigenNear(C.reshaped(), base.getReferenceInputControlPoints(), 0));

  MPCTester trajectory{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::Trajectory}};
  const MatrixXd U{MatrixXd::Random(m, T)};
  trajectory.setReferenceInputTrajectory(U);
  ASSERT_TRUE(expectEigenNear(U.reshaped(),
                              trajectory.getReferenceInputTrajectory(), 0));
}

// The diagonal of P on one block of QP variables in the sparse formulation,
// where the state cost puts the stacked state weights on the "states" block
// and the control point cost the stacked input weights on "control_points"
VectorXd sparseCostDiagonal(ampc::MPC& mpc, const std::string& block)
{
  const int n{mpc.getStateDim()}, m{mpc.getInputDim()};
  mpc.setModelDiscrete(MatrixXd::Identity(n, n), MatrixXd::Ones(n, m),
                       VectorXd::Zero(n));
  mpc.setInputLimits(-VectorXd::Ones(m), VectorXd::Ones(m));
  ampc::QuadraticProgram qp;
  mpc.assembleQP(VectorXd::Zero(n), qp);
  for (const ampc::QPBlock& b : mpc.getQPVariableBlocks())
    if (b.name == block)
      return MatrixXd{qp.P}.diagonal().segment(b.offset, b.size);
  ADD_FAILURE() << "no block " << block;
  return {};
}

TEST(MPCTester, givenStateWeights_StacksThemWithTerminalWeight)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  ampc::MPC mpc{n, m, {T, deg, nc}, {}, ampc::Formulation::Sparse};

  const Vector2d Q{1.0, 2.0}, Qf{10.0, 20.0};
  VectorXd Q_bar{n * T};

  // Qf = Q when not specified, so all steps use Q
  mpc.setStateWeights(Q);
  Q_bar << Q, Q, Q, Q;
  EXPECT_TRUE(expectEigenNear(Q_bar, sparseCostDiagonal(mpc, "states"), 1e-15));

  // the intermediate steps use Q and the final step Qf
  mpc.setStateWeights(Q, Qf);
  Q_bar << Q, Q, Q, Qf;
  EXPECT_TRUE(expectEigenNear(Q_bar, sparseCostDiagonal(mpc, "states"), 1e-15));
}

TEST(MPCTester, givenInputWeights_StacksThemOverControlPoints)
{
  const int n{2}, m{2}, T{4}, nc{3}, deg{1};
  ampc::MPC mpc{n,
                m,
                {T, deg, nc},
                {.input_cost = ampc::InputCostMode::ControlPoints},
                ampc::Formulation::Sparse};

  const Vector2d R{3.0, 4.0};
  VectorXd R_bar{m * nc};
  R_bar << R, R, R;

  mpc.setInputWeights(R);
  EXPECT_TRUE(
      expectEigenNear(R_bar, sparseCostDiagonal(mpc, "control_points"), 1e-15));
}

TEST(MPCTester, givenInvalidStateDim_Throws)
{
  auto testInvalidStateDim = [](int invalid_n) {
    const int m{1}, T{4}, nc{3}, deg{1};
    expectInvalidArgumentWithMessage(
        [&]() { MPCTester base(invalid_n, m, {T, deg, nc}); },
        "state_dim must be positive");
  };
  testInvalidStateDim(0);
  testInvalidStateDim(-1);
}

TEST(MPCTester, givenInvalidInputDim_Throws)
{
  auto testInvalidInputDim = [](int invalid_m) {
    const int n{2}, T{4}, nc{3}, deg{1};
    expectInvalidArgumentWithMessage(
        [&]() { MPCTester base(n, invalid_m, {T, deg, nc}); },
        "input_dim must be positive");
  };
  testInvalidInputDim(0);
  testInvalidInputDim(-1);
}

TEST(MPCTester, inputCostDisabledButUsed_Throws)
{
  const int n{2}, m{1}, T{4}, nc{1}, deg{0};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::Vector<double, 1> R{1.0};
  expectLogicErrorWithMessage([&base, &R]() { base.setInputWeights(R); },
                              "Input cost is not enabled");
  expectLogicErrorWithMessage([&base, &R]() { base.setReferenceInput(R); },
                              "Input cost is not enabled");
  expectLogicErrorWithMessage(
      [&base, &R]() { base.setReferenceInputControlPoints(R); },
      "Requires input_cost to be InputCostMode::ControlPoints");
  expectLogicErrorWithMessage(
      [&base]() { base.setReferenceInputTrajectory(VectorXd::Ones(T)); },
      "Requires input_cost to be InputCostMode::Trajectory");
}

TEST(MPCTester, givenInputCostMode_ReferenceSettersOfTheOtherModeThrow)
{
  const int n{2}, m{1}, T{4}, nc{2}, deg{1};
  MPCTester control_points{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::ControlPoints}};
  expectLogicErrorWithMessage(
      [&]() { control_points.setReferenceInputTrajectory(VectorXd::Ones(T)); },
      "[MPC::setReferenceInputTrajectory] Requires input_cost to be "
      "InputCostMode::Trajectory");
  expectLogicErrorWithMessage(
      [&]() { (void)control_points.getReferenceInputTrajectory(); },
      "Requires input_cost to be InputCostMode::Trajectory");

  MPCTester trajectory{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::Trajectory}};
  expectLogicErrorWithMessage(
      [&]() { trajectory.setReferenceInputControlPoints(VectorXd::Ones(nc)); },
      "[MPC::setReferenceInputControlPoints] Requires input_cost to be "
      "InputCostMode::ControlPoints");
  expectLogicErrorWithMessage(
      [&]() { (void)trajectory.getReferenceInputControlPoints(); },
      "Requires input_cost to be InputCostMode::ControlPoints");
  expectInvalidArgumentWithMessage(
      [&]() { trajectory.setReferenceInputTrajectory(VectorXd::Ones(nc)); },
      "u_traj must be 4x1 or 1x4, got 2x1.");
  expectInvalidArgumentWithMessage(
      [&]() { trajectory.setInputWeights(VectorXd::Constant(1, -1.0)); },
      "must be finite and non-negative");

  // defaults: unit weights and a zero reference, then the set values
  EXPECT_TRUE(
      expectEigenNear(trajectory.getInputWeights(), VectorXd::Ones(m), 0.0));
  EXPECT_TRUE(expectEigenNear(trajectory.getReferenceInputTrajectory(),
                              VectorXd::Zero(m * T), 0.0));
  trajectory.setInputWeights(VectorXd::Constant(1, 2.5));
  EXPECT_TRUE(expectEigenNear(trajectory.getInputWeights(),
                              VectorXd::Constant(1, 2.5), 0.0));
  trajectory.setReferenceInput(VectorXd::Constant(1, 0.7));
  EXPECT_TRUE(expectEigenNear(trajectory.getReferenceInputTrajectory(),
                              VectorXd::Constant(m * T, 0.7), 0.0));
  const VectorXd u_traj{VectorXd::LinSpaced(m * T, -1.0, 1.0)};
  trajectory.setReferenceInputTrajectory(u_traj);
  EXPECT_TRUE(
      expectEigenNear(trajectory.getReferenceInputTrajectory(), u_traj, 0.0));
}

TEST(MPCTester, givenTrajectoryInputCost_SettersMarkTheirChangeCategoriesOnly)
{
  const int n{2}, m{1}, T{5};
  MPCTester base{n,
                 m,
                 ampc::Parameterization::linearInterp(T, 3),
                 {.input_cost = ampc::InputCostMode::Trajectory}};
  using ampc::detail::DataChange;
  base.applyChanges();
  const VectorXd v1{VectorXd::Ones(m)};

  base.setInputWeights(v1);
  EXPECT_EQ(base.getPendingChanges(), DataChange::Weights);
  base.applyChanges();
  base.setStateWeights(Vector2d::Ones());
  base.setInputWeights(v1);
  EXPECT_EQ(base.getPendingChanges(), DataChange::Weights);
  base.applyChanges();
  base.setReferenceInput(v1);
  EXPECT_EQ(base.getPendingChanges(), DataChange::References);
  base.applyChanges();
  base.setReferenceInputTrajectory(VectorXd::Ones(m * T));
  EXPECT_EQ(base.getPendingChanges(), DataChange::References);
  base.applyChanges();
  EXPECT_TRUE(base.getPendingChanges().empty());
}

TEST(MPCTester, initialSlewRateDisabledButUsed_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::Vector<double, 1> ctrls_slew{0.5};
  expectLogicErrorWithMessage(
      [&base, &ctrls_slew]() { base.setSlewRateInitial(ctrls_slew); },
      "Initial slew rate is not enabled");
  expectLogicErrorWithMessage(
      [&base, &ctrls_slew]() { base.setPreviousInput(ctrls_slew); },
      "The initial slew rate and the input rate cost are not enabled");
}

TEST(MPCTester, slewRateDisabledButUsed_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::Vector<double, 1> ctrls_slew{0.5};
  expectLogicErrorWithMessage(
      [&base, &ctrls_slew]() { base.setSlewRate(ctrls_slew); },
      "Slew rate is not enabled");
}

TEST(MPCTester, stateSaturationDisabledButUsed_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::Vector<double, 2> x_min{-1, -1}, x_max{1, 1};
  expectLogicErrorWithMessage(
      [&base, &x_min, &x_max]() { base.setStateLimits(x_min, x_max); },
      "State bounds are not enabled");
}

TEST(MPCTester, givenNegativeSlewRate_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.slew_bounds = ampc::SlewBoundMode::ControlPoints}};

  Eigen::Vector<double, 1> ctrls_slew{-0.5};
  expectInvalidArgumentWithMessage(
      [&base, &ctrls_slew]() { base.setSlewRate(ctrls_slew); },
      "Slew rate must be non-negative");
}

TEST(MPCTester, givenNegativeInitialSlewRate_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}, {.slew_initial_input = true}};

  Eigen::Vector<double, 1> ctrls_slew{-0.5};
  expectInvalidArgumentWithMessage(
      [&base, &ctrls_slew]() { base.setSlewRateInitial(ctrls_slew); },
      "Slew rate must be non-negative");
}

TEST(MPCTester, givenInvalidInputLimits_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.state_bounds = ampc::StateBoundMode::Hard}};

  Eigen::Vector<double, 1> u_min{1}, u_max{0};
  expectInvalidArgumentWithMessage(
      [&base, &u_min, &u_max]() { base.setInputLimits(u_min, u_max); },
      "u_min cannot be greater than u_max");
}

TEST(MPCTester, givenInvalidStateLimits_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.state_bounds = ampc::StateBoundMode::Hard}};

  Eigen::Vector<double, 2> x_min{1, 1}, x_max{-1, -1};
  expectInvalidArgumentWithMessage(
      [&base, &x_min, &x_max]() { base.setStateLimits(x_min, x_max); },
      "x_min cannot be greater than x_max");
}

TEST(MPCTester, givenInvalidStateWeights_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::Vector2d Q{-1, 1}, Q2{1, 1};
  expectInvalidArgumentWithMessage(
      [&base, &Q]() { base.setStateWeights(Q); },
      "State weights must be finite and non-negative");
  // a NaN fails every comparison, and an infinite weight is not finite
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()})
    expectInvalidArgumentWithMessage(
        [&base, bad]() { base.setStateWeights(Eigen::Vector2d{bad, 1.0}); },
        "State weights must be finite and non-negative");
  // same test but on Qf
  expectInvalidArgumentWithMessage(
      [&base, &Q, &Q2]() { base.setStateWeights(Q2, Q); },
      "Qf must have a non-negative diagonal");
}

TEST(MPCTester, givenInvalidInputWeights_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::ControlPoints}};

  Eigen::Vector<double, 1> R{-1};
  expectInvalidArgumentWithMessage(
      [&base, &R]() { base.setInputWeights(R); },
      "Input weights must be finite and non-negative");
  expectInvalidArgumentWithMessage(
      [&base]() {
        base.setInputWeights(
            Eigen::Vector<double, 1>{std::numeric_limits<double>::quiet_NaN()});
      },
      "Input weights must be finite and non-negative");
}

TEST(MPCTester, givenWrongSizeArguments_Throws)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints,
                           .slew_initial_input = true,
                           .slew_bounds = ampc::SlewBoundMode::ControlPoints,
                           .state_bounds = ampc::StateBoundMode::Hard};
  MPCTester base{n, m, {T, deg, nc}, opts};

  const MatrixXd A2{MatrixXd::Identity(n, n)}, A3{MatrixXd::Identity(3, 3)};
  const MatrixXd B{MatrixXd::Ones(n, m)}, B_wide{MatrixXd::Ones(n, 2)};
  const VectorXd x2{VectorXd::Ones(n)}, x3{VectorXd::Ones(3)};
  const VectorXd u1{VectorXd::Ones(m)}, u2{VectorXd::Ones(2)};

  // the message should name the function, the argument, and both sizes
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelDiscrete(A3, B, x2); },
      "[MPC::setModelDiscrete] Ad must be 2x2, got 3x3.");
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelDiscrete(A2, B_wide, x2); }, "Bd must be 2x1");
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelDiscrete(A2, B, x3); },
      "[MPC::setModelDiscrete] wd must have size 2, got 3.");
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelContinuous2Discrete(A3, B, x2, 0.1); },
      "Ac must be 2x2");
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelContinuous2Discrete(A2, B_wide, x2, 0.1); },
      "Bc must be 2x1");
  expectInvalidArgumentWithMessage(
      [&]() { base.setModelContinuous2Discrete(A2, B, x3, 0.1); },
      "wc must have size 2");

  expectInvalidArgumentWithMessage([&]() { base.setStateWeights(x3); },
                                   "Q_diag must have size 2");
  expectInvalidArgumentWithMessage([&]() { base.setStateWeights(x2, x3); },
                                   "Qf must be 2x1 (its diagonal) or 2x2");
  expectInvalidArgumentWithMessage([&]() { base.setInputWeights(u2); },
                                   "R_diag must have size 1");

  expectInvalidArgumentWithMessage([&]() { base.setReferenceState(x3); },
                                   "x_step must have size 2");
  expectInvalidArgumentWithMessage(
      [&]() { base.setReferenceStateTrajectory(x2); },
      "x_traj must be 8x1 or 2x4, got 2x1.");
  expectInvalidArgumentWithMessage([&]() { base.setReferenceInput(u2); },
                                   "u_step must have size 1");
  expectInvalidArgumentWithMessage(
      [&]() { base.setReferenceInputControlPoints(u2); },
      "control_points must be 3x1 or 1x3, got 2x1.");

  expectInvalidArgumentWithMessage([&]() { base.setInputLimits(u2, u1); },
                                   "u_min must have size 1");
  expectInvalidArgumentWithMessage([&]() { base.setInputLimits(u1, u2); },
                                   "u_max must have size 1");
  expectInvalidArgumentWithMessage([&]() { base.setStateLimits(x3, x2); },
                                   "x_min must have size 2");
  expectInvalidArgumentWithMessage([&]() { base.setStateLimits(x2, x3); },
                                   "x_max must have size 2");

  expectInvalidArgumentWithMessage([&]() { base.setSlewRate(u2); },
                                   "slew_rate must have size 1");
  expectInvalidArgumentWithMessage([&]() { base.setSlewRateInitial(u2); },
                                   "u0_slew must have size 1");
  expectInvalidArgumentWithMessage([&]() { base.setPreviousInput(u2); },
                                   "u_prev must have size 1");

  // propagateModel checks sizes after confirming the model is set
  base.setModelDiscrete(A2, B, x2);
  VectorXd x_next{n}, x_next3{3};
  expectInvalidArgumentWithMessage(
      [&]() { base.propagateModel(x3, u1, x_next); }, "x must have size 2");
  expectInvalidArgumentWithMessage(
      [&]() { base.propagateModel(x2, u2, x_next); }, "u must have size 1");
  expectInvalidArgumentWithMessage(
      [&]() { base.propagateModel(x2, u1, x_next3); },
      "x_next must have size 2");
}

TEST(MPCTester, givenWrongSizeLimits_ThrowsSizeErrorBeforeOrderCheck)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.state_bounds = ampc::StateBoundMode::Hard}};

  // the size check must run before (u_max - u_min) is formed
  const VectorXd u_min{VectorXd::Ones(m)}, u_max{VectorXd::Zero(2)};
  expectInvalidArgumentWithMessage([&]() { base.setInputLimits(u_min, u_max); },
                                   "u_max must have size 1");
  const VectorXd x_min{VectorXd::Ones(n)}, x_max{VectorXd::Zero(3)};
  expectInvalidArgumentWithMessage([&]() { base.setStateLimits(x_min, x_max); },
                                   "x_max must have size 2");
}

TEST(MPCTester,
     givenControlPointSatOption_FormsInputSaturationConstraintsCorrectly)
{

  auto test = [&](bool sat_u_traj) {
    const int n{2}, m{1}, T{4}, nc{3}, deg{0};
    const ampc::Options opts{
        .input_bounds = sat_u_traj ? ampc::InputBoundMode::Trajectory
                                   : ampc::InputBoundMode::ControlPoints};
    MPCTester base{n, m, {T, deg, nc}, opts};

    Eigen::Vector<double, 1> u_min{-1}, u_max{2};
    base.setInputLimits(u_min, u_max);

    const MatrixXd A = base.getASatU();
    const VectorXd l = base.getLSatU();
    const VectorXd u = base.getUSatU();

    ASSERT_EQ(A.rows(), m * nc);
    ASSERT_EQ(l.size(), m * nc);
    ASSERT_EQ(u.size(), m * nc);

    ASSERT_TRUE(A.isIdentity());

    VectorXd l_expected = u_min.replicate(nc, 1);
    VectorXd u_expected = u_max.replicate(nc, 1);
    ASSERT_TRUE(expectEigenNear(l, l_expected, 1e-15));
    ASSERT_TRUE(expectEigenNear(u, u_expected, 1e-15));
  };

  test(false);
  // degree 0 control points equal the sampled inputs, so saturating the input
  // trajectory still only saturates the control points
  test(true);
}

TEST(MPCTester, givenDeg1WithoutInputTrajSat_SaturatesControlPoints)
{
  // active knots {0, 2.5, 6, 9}: still control points without the option
  const int n{2}, m{1}, T{10}, deg{1};
  VectorXd knots{6};
  knots << 0, 0, 2.5, 6, 9, 9;
  MPCTester base{n, m, {T, deg, knots}};

  const MatrixXd A = base.getASatU();
  ASSERT_EQ(A.rows(), m * 4);
  ASSERT_TRUE(A.isIdentity());
}

TEST(MPCTester,
     givenInputTrajSatOptionDeg1IntegerKnots_SaturatesKnotSamplesOnly)
{
  // uniform active knots {0, 3, 6, 9}: every knot is a sample, one row per knot
  const int n{2}, m{1}, T{10}, nc{4}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_bounds = ampc::InputBoundMode::Trajectory}};

  Eigen::Vector<double, 1> u_min{-1}, u_max{2};
  base.setInputLimits(u_min, u_max);

  const MatrixXd A = base.getASatU();
  const VectorXd l = base.getLSatU();
  const VectorXd u = base.getUSatU();
  ASSERT_EQ(A.rows(), m * nc);
  ASSERT_TRUE(A.isIdentity());
  ASSERT_TRUE(expectEigenNear(l, VectorXd{u_min.replicate(nc, 1)}, 1e-15));
  ASSERT_TRUE(expectEigenNear(u, VectorXd{u_max.replicate(nc, 1)}, 1e-15));
}

namespace {

// Expected input saturation rows: sampled inputs at the given sample indices
MatrixXd expectedSatRows(const MPCTester& base,
                         int m,
                         int deg,
                         int num_ctrls,
                         const std::vector<int>& samples)
{
  const MatrixXd w = base.getParameterization().band_weights;
  const VectorXi seg = base.getParameterization().band_start;
  const MatrixXd I = MatrixXd::Identity(m, m);
  const int num_rows{static_cast<int>(samples.size())};
  MatrixXd A = MatrixXd::Zero(m * num_rows, m * num_ctrls);
  for (int r{0}; r < num_rows; ++r) {
    const int k{samples[r]};
    for (int i{0}; i < deg + 1; ++i)
      A.block(m * r, m * (seg(k) + i), m, m) = w(i, k) * I;
  }
  return A;
}

} // namespace

TEST(MPCTester,
     givenInputTrajSatOptionDeg1FractionalKnots_SaturatesKnotAdjacentSamples)
{
  // active knots {0, 2.5, 6, 9}: samples {0, 2, 3, 6, 9}
  const int n{2}, m{2}, T{10}, deg{1};
  VectorXd knots{6};
  knots << 0, 0, 2.5, 6, 9, 9;
  MPCTester base{n,
                 m,
                 {T, deg, knots},
                 {.input_bounds = ampc::InputBoundMode::Trajectory}};

  Eigen::Vector<double, m> u_min{-1, -0.1}, u_max{2, 1};
  base.setInputLimits(u_min, u_max);

  const std::vector<int> samples{0, 2, 3, 6, 9};
  const int num_rows{static_cast<int>(samples.size())};
  const MatrixXd A = base.getASatU();
  ASSERT_EQ(A.rows(), m * num_rows);
  ASSERT_TRUE(
      expectEigenNear(A, expectedSatRows(base, m, deg, 4, samples), 1e-15));

  const VectorXd l = base.getLSatU();
  const VectorXd u = base.getUSatU();
  ASSERT_TRUE(
      expectEigenNear(l, VectorXd{u_min.replicate(num_rows, 1)}, 1e-15));
  ASSERT_TRUE(
      expectEigenNear(u, VectorXd{u_max.replicate(num_rows, 1)}, 1e-15));
}

TEST(MPCTester, givenInputTrajSatOptionDeg1_RemovesDuplicateSamples)
{
  // active knots {0, 2.3, 2.7, 3.5, 9}: floor/ceil give {0, 2, 3, 2, 3, 3, 4,
  // 9}
  const int n{2}, m{1}, T{10}, deg{1};
  VectorXd knots{7};
  knots << 0, 0, 2.3, 2.7, 3.5, 9, 9;
  MPCTester base{n,
                 m,
                 {T, deg, knots},
                 {.input_bounds = ampc::InputBoundMode::Trajectory}};

  const std::vector<int> samples{0, 2, 3, 4, 9};
  const MatrixXd A = base.getASatU();
  ASSERT_EQ(A.rows(), m * static_cast<int>(samples.size()));
  ASSERT_TRUE(
      expectEigenNear(A, expectedSatRows(base, m, deg, 5, samples), 1e-15));
}

TEST(MPCTester, givenInputTrajSatOptionDeg1NearIntegerKnot_SnapsToInteger)
{
  // knots within round-off of an integer are treated as that integer
  const int n{2}, m{1}, T{10}, deg{1};
  VectorXd knots{6};
  knots << 0, 0, 3 + 1e-12, 6 - 1e-12, 9, 9;
  MPCTester base{n,
                 m,
                 {T, deg, knots},
                 {.input_bounds = ampc::InputBoundMode::Trajectory}};

  const std::vector<int> samples{0, 3, 6, 9};
  const MatrixXd A = base.getASatU();
  ASSERT_EQ(A.rows(), m * static_cast<int>(samples.size()));
  ASSERT_TRUE(
      expectEigenNear(A, expectedSatRows(base, m, deg, 4, samples), 1e-9));
}

TEST(MPCTester, givenInputTrajSatOptionDeg1RepeatedKnots_BoundsBothSides)
{
  // a double knot makes the spline jump, so the last sample before the knot
  // is constrained too: active knots {0, 4, 4, 6.5, 6.5, 9} give samples
  // {0, 3, 4, 6, 7, 9}
  const int n{2}, m{1}, T{10}, deg{1};
  VectorXd knots{8};
  knots << 0, 0, 4, 4, 6.5, 6.5, 9, 9;
  const ampc::Parameterization param{T, deg, knots};
  MPCTester base{
      n, m, param, {.input_bounds = ampc::InputBoundMode::Trajectory}};

  const std::vector<int> samples{0, 3, 4, 6, 7, 9};
  const int num_rows{static_cast<int>(samples.size())};
  const MatrixXd A = base.getASatU();
  ASSERT_EQ(A.rows(), m * num_rows);
  ASSERT_TRUE(expectEigenNear(
      A, expectedSatRows(base, m, deg, param.num_control_points, samples),
      1e-15));

  // the extreme sampled inputs always lie on the constrained samples
  std::srand(0);
  for (int trial{0}; trial < 100; ++trial) {
    const VectorXd ctrls{VectorXd::Random(m * param.num_control_points)};
    const VectorXd u_traj{param.evaluate(m, ctrls)};
    const VectorXd u_cons{A * ctrls};
    EXPECT_NEAR(u_cons.maxCoeff(), u_traj.maxCoeff(), 1e-12);
    EXPECT_NEAR(u_cons.minCoeff(), u_traj.minCoeff(), 1e-12);
  }
}

TEST(MPCTester, givenInputTrajSatOptionDeg1_ConstrainedRowsMatchSampledInputs)
{
  // active knots {0, 1.5, 4.2, 4.8, 11, 19}: samples {0, 1, 2, 4, 5, 11, 19}
  const int n{2}, m{2}, T{20}, deg{1};
  VectorXd knots{8};
  knots << 0, 0, 1.5, 4.2, 4.8, 11, 19, 19;
  const ampc::Parameterization param{T, deg, knots};
  MPCTester base{
      n, m, param, {.input_bounds = ampc::InputBoundMode::Trajectory}};

  const std::vector<int> samples{0, 1, 2, 4, 5, 11, 19};
  const int num_rows{static_cast<int>(samples.size())};
  const MatrixXd A = base.getASatU();
  ASSERT_EQ(A.rows(), m * num_rows);

  std::srand(0);
  for (int trial{0}; trial < 100; ++trial) {
    // Parameterization::evaluate is independent of MPC's spline weights
    const VectorXd ctrls{VectorXd::Random(m * param.num_control_points)};
    const VectorXd u_traj{param.evaluate(m, ctrls)};
    const VectorXd u_cons{A * ctrls};
    for (int r{0}; r < num_rows; ++r)
      ASSERT_TRUE(expectEigenNear(VectorXd{u_cons.segment(m * r, m)},
                                  VectorXd{u_traj.segment(m * samples[r], m)},
                                  1e-12));

    // the spline is linear between knots, so the extreme sampled inputs always
    // lie on the constrained samples
    const Map<const MatrixXd> u_traj_mat{u_traj.data(), m, T};
    const Map<const MatrixXd> u_cons_mat{u_cons.data(), m, num_rows};
    ASSERT_TRUE(expectEigenNear(VectorXd{u_cons_mat.rowwise().maxCoeff()},
                                VectorXd{u_traj_mat.rowwise().maxCoeff()},
                                1e-12));
    ASSERT_TRUE(expectEigenNear(VectorXd{u_cons_mat.rowwise().minCoeff()},
                                VectorXd{u_traj_mat.rowwise().minCoeff()},
                                1e-12));
  }
}

TEST(MPCTester, givenInputTrajSatOptionDeg1_AllowsControlPointsOutsideLimits)
{
  // active knots {0, 2.5, 6.5, 12}: the control points at 2.5 and 6.5 are
  // never sampled, so they can leave [0, 1] while every sample stays inside
  const int n{2}, m{1}, T{13}, deg{1};
  VectorXd knots{6};
  knots << 0, 0, 2.5, 6.5, 12, 12;
  const ampc::Parameterization param{T, deg, knots};
  MPCTester base{
      n, m, param, {.input_bounds = ampc::InputBoundMode::Trajectory}};

  Eigen::Vector<double, 1> u_min{0}, u_max{1};
  base.setInputLimits(u_min, u_max);

  // u_3 = (3.5*c1 + 0.5*c2)/4 = 1 and u_7 = (5*c2 + 0.5*c3)/5.5 = 0
  Vector4d ctrls;
  ctrls << 0.0, 0.0, -0.08, 0.8;
  ctrls(1) = (4.0 - 0.5 * ctrls(2)) / 3.5;
  ASSERT_GT(ctrls(1), u_max(0));
  ASSERT_LT(ctrls(2), u_min(0));

  const VectorXd u_traj{param.evaluate(m, ctrls)};
  EXPECT_NEAR(u_traj.maxCoeff(), u_max(0), 1e-12);
  EXPECT_NEAR(u_traj.minCoeff(), u_min(0), 1e-12);

  const VectorXd u_cons{base.getASatU() * ctrls};
  const VectorXd l = base.getLSatU();
  const VectorXd u = base.getUSatU();
  EXPECT_TRUE(((u_cons - l).array() >= -1e-12).all());
  EXPECT_TRUE(((u - u_cons).array() >= -1e-12).all());
}

TEST(MPCTester,
     givenInputTrajSatOptionSimpleCase_FormsInputSaturationConstraintsCorrectly)
{
  const int n{2}, m{1}, T{5}, nc{3}, deg{2};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_bounds = ampc::InputBoundMode::Trajectory}};

  Eigen::Vector<double, 1> u_min{-1}, u_max{2};
  base.setInputLimits(u_min, u_max);

  const MatrixXd A = base.getASatU();
  const VectorXd l = base.getLSatU();
  const VectorXd u = base.getUSatU();

  ASSERT_EQ(A.rows(), m * T);
  ASSERT_EQ(l.size(), m * T);
  ASSERT_EQ(u.size(), m * T);

  // this only works for m = 1 and nc = deg+1, otherwise each weight is
  // multiplied by I(m,m) or 0(m,m)
  const MatrixXd A_expected =
      base.getParameterization().band_weights.transpose();
  ASSERT_TRUE(expectEigenNear(A, A_expected, 1e-15));

  VectorXd l_expected = u_min.replicate(T, 1);
  VectorXd u_expected = u_max.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(l, l_expected, 1e-15));
  ASSERT_TRUE(expectEigenNear(u, u_expected, 1e-15));
}

TEST(MPCTester,
     givenInputTrajSatOptionMIMO_FormsInputSaturationConstraintsCorrectly)
{
  const int n{4}, m{2}, T{10}, nc{5}, deg{2};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_bounds = ampc::InputBoundMode::Trajectory}};

  Eigen::Vector<double, m> u_min{-1, -0.1}, u_max{2, 1};
  base.setInputLimits(u_min, u_max);

  const MatrixXd A = base.getASatU();
  const VectorXd l = base.getLSatU();
  const VectorXd u = base.getUSatU();

  ASSERT_EQ(A.rows(), m * T);
  ASSERT_EQ(l.size(), m * T);
  ASSERT_EQ(u.size(), m * T);

  const MatrixXd c = base.getParameterization().band_weights;
  const MatrixXd I = MatrixXd::Identity(m, m);

  MatrixXd A_expected = MatrixXd::Zero(A.rows(), A.cols());
  // clang-format off
  A_expected << c(0,0)*I, c(1,0)*I, c(2,0)*I,      0*I,      0*I,
                c(0,1)*I, c(1,1)*I, c(2,1)*I,      0*I,      0*I,
                c(0,2)*I, c(1,2)*I, c(2,2)*I,      0*I,      0*I,
                     0*I, c(0,3)*I, c(1,3)*I, c(2,3)*I,      0*I,
                     0*I, c(0,4)*I, c(1,4)*I, c(2,4)*I,      0*I,
                     0*I, c(0,5)*I, c(1,5)*I, c(2,5)*I,      0*I,
                     0*I,      0*I, c(0,6)*I, c(1,6)*I, c(2,6)*I,
                     0*I,      0*I, c(0,7)*I, c(1,7)*I, c(2,7)*I,
                     0*I,      0*I, c(0,8)*I, c(1,8)*I, c(2,8)*I,
                     0*I,      0*I, c(0,9)*I, c(1,9)*I, c(2,9)*I;
  // clang-format on
  ASSERT_TRUE(expectEigenNear(A, A_expected, 1e-15));

  VectorXd l_expected = u_min.replicate(T, 1);
  VectorXd u_expected = u_max.replicate(T, 1);
  ASSERT_TRUE(expectEigenNear(l, l_expected, 1e-15));
  ASSERT_TRUE(expectEigenNear(u, u_expected, 1e-15));
}

TEST(MPCTester, givenInitialSlewRate_FormsSlewRateConstraintsCorrectly)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}, {.slew_initial_input = true}};

  Eigen::Vector<double, 1> u0_slew{0.5}, u_prev{0.1};
  base.setSlewRateInitial(u0_slew);
  base.setPreviousInput(u_prev);

  const MatrixXd A = base.getASlew();
  const VectorXd l = base.getLSlew();
  const VectorXd u = base.getUSlew();

  ASSERT_EQ(A.rows(), m);
  ASSERT_EQ(l.size(), m);
  ASSERT_EQ(u.size(), m);

  ASSERT_TRUE(A.isIdentity());

  VectorXd l_expected = u_prev - u0_slew;
  VectorXd u_expected = u_prev + u0_slew;

  ASSERT_TRUE(expectEigenNear(l, l_expected, 1e-15));
  ASSERT_TRUE(expectEigenNear(u, u_expected, 1e-15));
}

TEST(MPCTester, givenSlewRate_FormsSlewRateConstraintsCorrectly)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.slew_bounds = ampc::SlewBoundMode::ControlPoints}};

  Eigen::Vector<double, 1> ctrls_slew{0.5};
  base.setSlewRate(ctrls_slew);

  const MatrixXd A = base.getASlew();
  const VectorXd l = base.getLSlew();
  const VectorXd u = base.getUSlew();

  ASSERT_EQ(A.rows(), m * (nc - 1));
  ASSERT_EQ(l.size(), m * (nc - 1));
  ASSERT_EQ(u.size(), m * (nc - 1));

  MatrixXd A_expected = MatrixXd::Zero(A.rows(), A.cols());
  A_expected.diagonal().setConstant(-1.0);
  A_expected.diagonal(m).setConstant(1.0);
  ASSERT_TRUE(expectEigenNear(A, A_expected, 1e-15));

  // knots 0, 1.5, 3: linear segments of 1.5 samples, |c_i - c_{i-1}| <= 1.5
  // slew
  VectorXd u_expected = 1.5 * ctrls_slew.replicate(m * (nc - 1), 1);
  VectorXd l_expected = -u_expected;

  ASSERT_TRUE(expectEigenNear(l, l_expected, 1e-15));
  ASSERT_TRUE(expectEigenNear(u, u_expected, 1e-15));
}

TEST(MPCTester, givenBothSlewRates_FormsSlewRateConstraintsCorrectly)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  affine_mpc::Options opts{.slew_initial_input = true,
                           .slew_bounds = ampc::SlewBoundMode::ControlPoints};
  MPCTester base{n, m, {T, deg, nc}, opts};

  Eigen::Vector<double, 1> slew{0.5}, u_prev{0.1};
  base.setSlewRate(slew);
  base.setSlewRateInitial(slew);
  base.setPreviousInput(u_prev);

  const MatrixXd A = base.getASlew();
  const VectorXd l = base.getLSlew();
  const VectorXd u = base.getUSlew();

  ASSERT_EQ(A.rows(), m * nc);
  ASSERT_EQ(l.size(), m * nc);
  ASSERT_EQ(u.size(), m * nc);

  MatrixXd A_expected = MatrixXd::Zero(A.rows(), A.cols());
  A_expected.diagonal().setConstant(1.0);
  A_expected.diagonal(-m).setConstant(-1.0);
  ASSERT_TRUE(expectEigenNear(A, A_expected, 1e-15));

  VectorXd u_expected{m * nc}, l_expected{m * nc};
  // the initial slew, then linear segments of 1.5 samples
  u_expected << u_prev(0) + slew(0), 1.5 * slew(0), 1.5 * slew(0);
  l_expected << u_prev(0) - slew(0), -1.5 * slew(0), -1.5 * slew(0);

  ASSERT_TRUE(expectEigenNear(l, l_expected, 1e-15));
  ASSERT_TRUE(expectEigenNear(u, u_expected, 1e-15));
}

TEST(MPCTester, givenModel_PropagatesModelCorrectly)
{
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::Matrix2d A;
  Eigen::Vector2d B, w;
  A << 0, 1, -0.6, -0.1;
  B << 0, 0.2;
  w << 0.01, 0.02;
  base.setModelContinuous2Discrete(A, B, w, 0.1);

  const Eigen::Vector2d x0{1.0, -0.5};
  const Eigen::Vector<double, 1> u{2.0};
  Eigen::Vector2d x_next;
  base.propagateModel(x0, u, x_next);

  const Eigen::Vector2d x_next_expected =
      base.getAd() * x0 + base.getBd() * u + base.getWd();
  ASSERT_TRUE(expectEigenNear(x_next, x_next_expected, 1e-12));
}

TEST(MPCTester, givenModel_PropagateModelAllowsAliasing)
{
  // x_next = x0 is a common pattern in simulation loops
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{n, m, {T, deg, nc}};

  Eigen::Matrix2d A;
  Eigen::Vector2d B, w;
  A << 0, 1, -0.6, -0.1;
  B << 0, 0.2;
  w.setZero();
  base.setModelContinuous2Discrete(A, B, w, 0.1);

  Eigen::Vector2d x{1.0, -0.5};
  const Eigen::Vector<double, 1> u{2.0};
  const Eigen::Vector2d x_expected =
      base.getAd() * x + base.getBd() * u + base.getWd();

  base.propagateModel(x, u, x); // aliased: x_next == x0
  ASSERT_TRUE(expectEigenNear(x, x_expected, 1e-12));
}

TEST(MPCTester, givenInputControlPointsReference_SetsUgoalCorrectly)
{
  const int n{2}, m{2}, T{3}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::ControlPoints}};

  VectorXd u_ctrl_pts{m * nc};
  u_ctrl_pts << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
  base.setReferenceInputControlPoints(u_ctrl_pts);

  // ctrls_ref_ should be set verbatim (no replication, unlike
  // setReferenceInput)
  ASSERT_TRUE(expectEigenNear(base.getReferenceInputControlPoints(), u_ctrl_pts,
                              1e-15));
}

TEST(MPCTester,
     setReferenceInputAndSetReferenceInputControlPoints_ProduceDifferentUref)
{
  // setReferenceInput replicates a single step; setReferenceInputControlPoints
  // sets the full control-point vector directly. Verify they differ for a
  // non-trivial target.
  const int n{2}, m{1}, T{4}, nc{3}, deg{1};
  MPCTester base{
      n, m, {T, deg, nc}, {.input_cost = ampc::InputCostMode::ControlPoints}};

  VectorXd u_step{m};
  u_step << 2.0;
  base.setReferenceInput(u_step);
  VectorXd ctrls_ref_replicated =
      base.getReferenceInputControlPoints(); // [2, 2, 2]

  VectorXd u_ctrl_pts{m * nc};
  u_ctrl_pts << 1.0, 2.0, 3.0; // non-uniform
  base.setReferenceInputControlPoints(u_ctrl_pts);
  VectorXd ctrls_ref_direct =
      base.getReferenceInputControlPoints(); // [1, 2, 3]

  // They should differ
  ASSERT_GT((ctrls_ref_replicated - ctrls_ref_direct).cwiseAbs().maxCoeff(),
            1e-10);
  ASSERT_TRUE(expectEigenNear(ctrls_ref_direct, u_ctrl_pts, 1e-15));
}
