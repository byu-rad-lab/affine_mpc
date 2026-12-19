#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/parameterization.hpp"

#include <Eigen/Core>
#include <functional>
#include <gtest/gtest.h>
#include <limits>
#include <string>
#include <vector>

#include "utils.hpp"

using namespace Eigen;
namespace ampc = affine_mpc;

namespace {

// Exposes the assembled QP (P, A, q, l, u) and the pending change categories,
// and lets tests overwrite the QP matrices held by the MPC object.
class QPInspector : public ampc::MPC
{
public:
  using ampc::MPC::MPC;
  void assemble(const Ref<const VectorXd>& x0)
  {
    ASSERT_TRUE(this->qpUpdateX0(x0));
  }
  ampc::detail::DataChangeSet pending() const { return this->pendingChanges(); }
  MatrixXd P() const { return denseP(this->qp()); }
  MatrixXd A() const { return denseA(this->qp()); }
  const VectorXd& q() const { return this->qp().q; }
  const VectorXd& l() const { return this->qp().l; }
  const VectorXd& u() const { return this->qp().u; }
  // Overwrites the local copies of the QP matrices; OSQP keeps its own copy,
  // so solves are unaffected unless the MPC rebuilds and sends them.
  void poisonMatrices()
  {
    // the QP is only readable from here; the test writes it on purpose
    auto& qp{const_cast<ampc::detail::QP&>(this->qp())};
    const double nan{std::numeric_limits<double>::quiet_NaN()};
    qp.P.setConstant(nan);
    qp.A.setConstant(nan);
    qp.P_csc.coeffs().setConstant(nan);
    qp.A_csc.coeffs().setConstant(nan);
  }
  // Whether every stored value of P (A) is NaN, as poisonMatrices() left it
  bool storedPIsNaN() const
  {
    const ampc::detail::QP& qp{this->qp()};
    return qp.storage == ampc::detail::QPStorage::Dense
               ? qp.P.array().isNaN().all()
               : qp.P_csc.coeffs().isNaN().all();
  }
  bool storedAIsNaN() const
  {
    const ampc::detail::QP& qp{this->qp()};
    return qp.storage == ampc::detail::QPStorage::Dense
               ? qp.A.array().isNaN().all()
               : qp.A_csc.coeffs().isNaN().all();
  }
};

void expectSameQP(const QPInspector& actual, const QPInspector& expected)
{
  // built from the same data with the same operations, so exactly equal
  EXPECT_TRUE(expectEigenNear(actual.P(), expected.P(), 0.0)) << "P";
  EXPECT_TRUE(expectEigenNear(actual.A(), expected.A(), 0.0)) << "A";
  EXPECT_TRUE(expectEigenNear(actual.q(), expected.q(), 0.0)) << "q";
  EXPECT_TRUE(expectEigenNear(actual.l(), expected.l(), 0.0)) << "l";
  EXPECT_TRUE(expectEigenNear(actual.u(), expected.u(), 0.0)) << "u";
}

// One value per setter group, so a single group can be changed
struct Scales
{
  double model{1.0}, offset{1.0}, weights{1.0}, refs{1.0};
  double input_limits{1.0}, state_limits{1.0}, slew{1.0}, slew0{1.0};
  double u_prev{1.0}, constraints{1.0}, constraint_limits{1.0};
};

// SISO system with every entry of Ad and Bd nonzero (stays in the pattern)
void setModel(ampc::MPC& mpc, const Scales& s)
{
  Matrix2d Ad;
  Ad << 0.997, 0.0998, -0.0599, 0.987;
  const Vector2d Bd{0.001, 0.02}, wd{0.002, -0.01};
  mpc.setModelDiscrete(s.model * Ad, s.model * Bd, s.offset * wd);
}

void setOffset(ampc::MPC& mpc, const Scales& s)
{
  mpc.setModelOffsetDiscrete(s.offset * Vector2d{0.002, -0.01});
}

void setWeights(ampc::MPC& mpc, const Scales& s)
{
  mpc.setStateWeights(s.weights * Vector2d{1.0, 0.2},
                      s.weights * Vector2d{3.0, 0.4});
  if (mpc.getOptions().input_cost != ampc::InputCostMode::Off)
    mpc.setInputWeights(VectorXd::Constant(1, s.weights * 0.1));
  if (mpc.getOptions().input_rate_cost != ampc::InputRateCostMode::Off)
    mpc.setInputRateWeights(VectorXd::Constant(1, s.weights * 0.5));
  if (mpc.getOptions().state_bounds == ampc::StateBoundMode::Soft) {
    const auto k{static_cast<Index>(mpc.getBoundedStates().size())};
    mpc.setStateBoundPenalties(VectorXd::Constant(k, s.weights * 10.0),
                               VectorXd::Constant(k, s.weights * 2.0));
  }
  const ampc::Options& opts{mpc.getOptions()};
  if (const int p{opts.num_general_constraints_soft}; p > 0) {
    mpc.setGeneralConstraintPenalties(VectorXd::Constant(p, s.weights * 20.0),
                                      VectorXd::Constant(p, s.weights * 3.0));
  }
  if (const int p{opts.num_terminal_constraints_soft}; p > 0) {
    mpc.setTerminalConstraintPenalties(VectorXd::Constant(p, s.weights * 30.0),
                                       VectorXd::Constant(p, s.weights * 4.0));
  }
}

void setRefs(ampc::MPC& mpc, const Scales& s)
{
  const int T{mpc.getHorizonSteps()}, nc{mpc.getNumControlPoints()};
  mpc.setReferenceStateTrajectory(s.refs
                                  * VectorXd::LinSpaced(2 * T, 0.5, 1.5));
  if (mpc.getOptions().input_cost == ampc::InputCostMode::ControlPoints)
    mpc.setReferenceInputControlPoints(s.refs
                                       * VectorXd::LinSpaced(nc, -0.3, 0.3));
  if (mpc.getOptions().input_cost == ampc::InputCostMode::Trajectory)
    mpc.setReferenceInputTrajectory(s.refs * VectorXd::LinSpaced(T, -0.3, 0.3));
}

void setInputLimits(ampc::MPC& mpc, const Scales& s)
{
  mpc.setInputLimits(VectorXd::Constant(1, -2.0 * s.input_limits),
                     VectorXd::Constant(1, 3.0 * s.input_limits));
}

void setStateLimits(ampc::MPC& mpc, const Scales& s)
{
  if (mpc.getOptions().state_bounds == ampc::StateBoundMode::Off)
    return;
  // one entry per bounded state
  const Vector2d lo{-5.0, -6.0}, hi{7.0, 8.0};
  const std::vector<int>& bounded{mpc.getBoundedStates()};
  VectorXd x_min{static_cast<Index>(bounded.size())}, x_max{x_min.size()};
  for (size_t j{0}; j < bounded.size(); ++j) {
    x_min(j) = s.state_limits * lo(bounded[j]);
    x_max(j) = s.state_limits * hi(bounded[j]);
  }
  mpc.setStateLimits(x_min, x_max);
}

void setSlew(ampc::MPC& mpc, const Scales& s)
{
  if (mpc.getOptions().slew_bounds != ampc::SlewBoundMode::Off)
    mpc.setSlewRate(VectorXd::Constant(1, 0.4 * s.slew));
}

void setSlew0(ampc::MPC& mpc, const Scales& s)
{
  if (mpc.getOptions().slew_initial_input)
    mpc.setSlewRateInitial(VectorXd::Constant(1, 0.5 * s.slew0));
}

void setPreviousInput(ampc::MPC& mpc, const Scales& s)
{
  if (mpc.getOptions().slew_initial_input
      || mpc.getOptions().input_rate_cost != ampc::InputRateCostMode::Off)
    mpc.setPreviousInput(VectorXd::Constant(1, 0.1 * s.u_prev));
}

// Every entry of Hx, Hu, and Hf nonzero (stays in the pattern)
void setConstraints(ampc::MPC& mpc, const Scales& s)
{
  // at most two general constraints: the hard ones take the first rows, the
  // soft ones the rest
  const ampc::Options& o{mpc.getOptions()};
  Matrix2d Hx;
  Hx << 1.0, 0.5, -0.4, 0.8;
  const Matrix2d Hx_s{s.constraints * Hx};
  const Vector2d Hu{s.constraints * Vector2d{0.3, 0.6}};
  const Vector2d h_min{s.constraint_limits * Vector2d{-4.0, -5.0}};
  const Vector2d h_max{s.constraint_limits * Vector2d{6.0, 7.0}};
  const int ph{o.num_general_constraints_hard};
  if (ph > 0)
    mpc.setGeneralConstraintsHard(Hx_s.topRows(ph), Hu.head(ph), h_min.head(ph),
                                  h_max.head(ph));
  if (const int ps{o.num_general_constraints_soft}; ps > 0)
    mpc.setGeneralConstraintsSoft(Hx_s.middleRows(ph, ps), Hu.segment(ph, ps),
                                  h_min.segment(ph, ps), h_max.segment(ph, ps));
  const RowVector2d Hf{s.constraints * RowVector2d{0.7, -0.2}};
  const VectorXd hf_min{VectorXd::Constant(1, -3.0 * s.constraint_limits)};
  const VectorXd hf_max{VectorXd::Constant(1, 2.0 * s.constraint_limits)};
  if (o.num_terminal_constraints_hard > 0)
    mpc.setTerminalConstraintsHard(Hf, hf_min, hf_max);
  if (o.num_terminal_constraints_soft > 0)
    mpc.setTerminalConstraintsSoft(Hf, hf_min, hf_max);
}

void configure(ampc::MPC& mpc, const Scales& s)
{
  setModel(mpc, s);
  setWeights(mpc, s);
  setRefs(mpc, s);
  setInputLimits(mpc, s);
  setStateLimits(mpc, s);
  setSlew(mpc, s);
  setSlew0(mpc, s);
  setPreviousInput(mpc, s);
  setConstraints(mpc, s);
}

struct CategoryCase
{
  std::string name;
  std::function<void(ampc::MPC&, const Scales&)> apply;
  Scales changed;
};

std::vector<CategoryCase> categoryCases()
{
  const double c{1.3};
  // clang-format off
  return {
      {"model", setModel, Scales{.model = c, .offset = c}},
      {"modelOffset", setOffset, Scales{.offset = c}},
      {"weights", setWeights, Scales{.weights = c}},
      {"references", setRefs, Scales{.refs = c}},
      {"inputLimits", setInputLimits, Scales{.input_limits = c}},
      {"stateLimits", setStateLimits, Scales{.state_limits = c}},
      {"slewRate", setSlew, Scales{.slew = c}},
      {"initialSlewRate", setSlew0, Scales{.slew0 = c}},
      {"previousInput", setPreviousInput, Scales{.u_prev = c}},
      {"constraintMatrices", setConstraints, Scales{.constraints = c}},
      {"constraintLimits", setConstraints, Scales{.constraint_limits = c}},
  };
  // clang-format on
}

// Changing one category of an initialized MPC must give exactly the QP of an
// MPC built from scratch with the new values, with or without prepare().
template <ampc::Formulation F>
void checkCategoriesAgainstFreshQP(const ampc::Options& opts)
{
  const int n{2}, m{1};
  const auto param{ampc::Parameterization::bspline(10, 2, 5)};
  const Vector2d x0{0.3, -0.1};

  for (const CategoryCase& c : categoryCases()) {
    for (const bool use_prepare : {false, true}) {
      SCOPED_TRACE(c.name + (use_prepare ? " with prepare()" : ""));
      QPInspector mpc{n, m, param, opts, F};
      configure(mpc, Scales{});
      ASSERT_TRUE(mpc.initializeSolver());
      mpc.assemble(x0);

      c.apply(mpc, c.changed);
      if (use_prepare) {
        ASSERT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
        EXPECT_TRUE(mpc.pending().empty());
      }
      mpc.assemble(x0);

      QPInspector fresh{n, m, param, opts, F};
      configure(fresh, c.changed);
      ASSERT_TRUE(fresh.initializeSolver());
      fresh.assemble(x0);

      expectSameQP(mpc, fresh);
    }
  }
}

const ampc::Options all_options{
    .input_cost = ampc::InputCostMode::ControlPoints,
    .input_rate_cost = ampc::InputRateCostMode::Trajectory,
    .slew_initial_input = true,
    .slew_bounds = ampc::SlewBoundMode::ControlPoints,
    .state_bounds = ampc::StateBoundMode::Hard};

// the rate cost alone (it then needs the previous input by itself)
const ampc::Options rate_cost{.input_rate_cost =
                                  ampc::InputRateCostMode::Trajectory};

// soft limits on the velocity only (slack variables, selected states)
const ampc::Options soft_velocity{.input_cost =
                                      ampc::InputCostMode::ControlPoints,
                                  .state_bounds = ampc::StateBoundMode::Soft,
                                  .bounded_states = {1}};

const ampc::Options sampled_bounds{
    .input_cost = ampc::InputCostMode::ControlPoints,
    .input_bounds = ampc::InputBoundMode::Trajectory};

// general and terminal constraints (with state bounds on the position)
const ampc::Options constraints{.input_cost =
                                    ampc::InputCostMode::ControlPoints,
                                .state_bounds = ampc::StateBoundMode::Hard,
                                .bounded_states = {0},
                                .num_general_constraints_hard = 2,
                                .num_terminal_constraints_hard = 1};

// the same constraints, the second general and the terminal one soft (slack
// variables after the state slacks)
const ampc::Options soft_constraints{.input_cost =
                                         ampc::InputCostMode::ControlPoints,
                                     .state_bounds = ampc::StateBoundMode::Soft,
                                     .bounded_states = {0},
                                     .num_general_constraints_hard = 1,
                                     .num_general_constraints_soft = 1,
                                     .num_terminal_constraints_soft = 1};

// the input cost on the sampled inputs, with the rate cost and initial slew
const ampc::Options trajectory_cost{
    .input_cost = ampc::InputCostMode::Trajectory,
    .input_rate_cost = ampc::InputRateCostMode::Trajectory,
    .slew_initial_input = true};

} // namespace

TEST(ChangeCategoryTester,
     givenEachCategoryChanged_CondensedQPMatchesFreshlyBuiltQP)
{
  for (const ampc::Options& opts :
       {ampc::Options{}, all_options, sampled_bounds, rate_cost, soft_velocity,
        constraints, soft_constraints, trajectory_cost}) {
    checkCategoriesAgainstFreshQP<ampc::Formulation::Condensed>(opts);
  }
}

TEST(ChangeCategoryTester,
     givenEachCategoryChanged_SparseQPMatchesFreshlyBuiltQP)
{
  for (const ampc::Options& opts :
       {ampc::Options{}, all_options, sampled_bounds, rate_cost, soft_velocity,
        constraints, soft_constraints, trajectory_cost}) {
    checkCategoriesAgainstFreshQP<ampc::Formulation::Sparse>(opts);
  }
}

TEST(ChangeCategoryTester, givenSetters_DoNotChangeTheQP)
{
  auto check = [](auto& mpc) {
    configure(mpc, Scales{});
    ASSERT_TRUE(mpc.initializeSolver());
    mpc.assemble(Vector2d{0.3, -0.1});
    const MatrixXd P{mpc.P()}, A{mpc.A()};
    const VectorXd q{mpc.q()}, l{mpc.l()}, u{mpc.u()};

    const Scales changed{.model = 1.3,
                         .offset = 1.3,
                         .weights = 1.3,
                         .refs = 1.3,
                         .input_limits = 1.3,
                         .state_limits = 1.3,
                         .slew = 1.3,
                         .slew0 = 1.3,
                         .u_prev = 1.3,
                         .constraints = 1.3,
                         .constraint_limits = 1.3};
    configure(mpc, changed);
    EXPECT_EQ(mpc.pending(), ampc::detail::DataChangeSet::all());
    EXPECT_TRUE(expectEigenNear(mpc.P(), P, 0.0));
    EXPECT_TRUE(expectEigenNear(mpc.A(), A, 0.0));
    EXPECT_TRUE(expectEigenNear(mpc.q(), q, 0.0));
    EXPECT_TRUE(expectEigenNear(mpc.l(), l, 0.0));
    EXPECT_TRUE(expectEigenNear(mpc.u(), u, 0.0));
  };
  const auto param{ampc::Parameterization::bspline(10, 2, 5)};
  // every setter group, so every category is marked
  ampc::Options every_setter{all_options};
  every_setter.num_general_constraints_hard = 2;
  every_setter.num_terminal_constraints_hard = 1;
  {
    SCOPED_TRACE("condensed");
    QPInspector condensed{2, 1, param, every_setter};
    check(condensed);
  }
  {
    SCOPED_TRACE("sparse");
    QPInspector sparse{2, 1, param, every_setter, ampc::Formulation::Sparse};
    check(sparse);
  }
}

// ---- prepare() --------------------------------------------------------------

TEST(PrepareTester, givenUninitializedSolver_ReturnsNotInitialized)
{
  ampc::MPC condensed{2, 1, 10};
  ampc::MPC sparse{2, 1, 10, ampc::Formulation::Sparse};
  EXPECT_EQ(condensed.prepare(), ampc::SolveStatus::NotInitialized);
  EXPECT_EQ(sparse.prepare(), ampc::SolveStatus::NotInitialized);
  EXPECT_EQ(condensed.getSolveInfo().prepare_time, 0.0);
}

TEST(PrepareTester, givenPrepareCalls_SolveReportsTheirTimeOnce)
{
  const int n{2}, m{1}, T{10};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  ampc::MPC mpc{n, m, param};
  configure(mpc, Scales{});
  ASSERT_TRUE(mpc.initializeSolver());
  const Vector2d x0{0.3, -0.1};
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  EXPECT_EQ(mpc.getSolveInfo().prepare_time, 0.0);

  // a model change makes prepare() rebuild matrices; its time is reported by
  // the next solve, not before
  setModel(mpc, Scales{.model = 1.01});
  ASSERT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
  EXPECT_EQ(mpc.getSolveInfo().prepare_time, 0.0);
  ASSERT_EQ(mpc.prepare(), ampc::SolveStatus::Success); // nothing pending
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  const double prepared{mpc.getSolveInfo().prepare_time};
  EXPECT_GT(prepared, 0.0);
  EXPECT_EQ(mpc.getSolveInfo().prepare_time, prepared); // stable until a solve

  // the next solve without prepare() reports zero again
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  EXPECT_EQ(mpc.getSolveInfo().prepare_time, 0.0);
}

// prepare() followed by solve(x0) must give exactly the solution of solve(x0)
// alone, over a sequence of solves that change every category.
template <ampc::Formulation F>
void checkPrepareMatchesSolveAlone(const ampc::Options& opts)
{
  const int n{2}, m{1}, T{10};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  ampc::MPC prepared{n, m, param, opts, F};
  ampc::MPC direct{n, m, param, opts, F};
  configure(prepared, Scales{});
  configure(direct, Scales{});
  ASSERT_TRUE(prepared.initializeSolver());
  ASSERT_TRUE(direct.initializeSolver());

  Vector2d x0{0.3, -0.1};
  for (int step{0}; step < 6; ++step) {
    SCOPED_TRACE(::testing::Message() << "step " << step);
    // change a different set of categories each step (step 0 only applies the
    // weights pending after initialization)
    const double s{1.0 + 0.1 * step};
    for (ampc::MPC* mpc : {static_cast<ampc::MPC*>(&prepared),
                           static_cast<ampc::MPC*>(&direct)}) {
      if (step == 1 || step == 4)
        setModel(*mpc, Scales{.model = 1.0 + 0.01 * step, .offset = s});
      if (step == 2)
        setWeights(*mpc, Scales{.weights = s});
      if (step == 3) {
        setOffset(*mpc, Scales{.offset = s});
        setRefs(*mpc, Scales{.refs = s});
        setInputLimits(*mpc, Scales{.input_limits = s});
      }
      if (step == 4)
        setWeights(*mpc, Scales{.weights = 1.0 / s});
    }

    ASSERT_EQ(prepared.prepare(), ampc::SolveStatus::Success);
    const ampc::SolveStatus status_prepared{prepared.solve(x0)};
    const ampc::SolveStatus status_direct{direct.solve(x0)};
    ASSERT_EQ(status_prepared, ampc::SolveStatus::Success);
    ASSERT_EQ(status_direct, status_prepared);

    VectorXd z_prepared{m * param.num_control_points};
    VectorXd z_direct{m * param.num_control_points};
    prepared.getInputControlPoints(z_prepared);
    direct.getInputControlPoints(z_direct);
    EXPECT_TRUE(expectEigenNear(z_prepared, z_direct, 0.0));
    EXPECT_EQ(prepared.getSolveInfo().iterations,
              direct.getSolveInfo().iterations);
    // a model change makes prepare() rebuild matrices, so it takes time
    if (step == 1 || step == 4) {
      EXPECT_GT(prepared.getSolveInfo().prepare_time, 0.0);
    }
    EXPECT_EQ(direct.getSolveInfo().prepare_time, 0.0);

    VectorXd u0{m};
    prepared.getNextInput(u0);
    prepared.propagateModel(x0, u0, x0);
  }
}

TEST(PrepareTester, givenPrepareBeforeSolve_CondensedMatchesSolveAlone)
{
  for (const ampc::Options& opts :
       {ampc::Options{}, all_options, trajectory_cost})
    checkPrepareMatchesSolveAlone<ampc::Formulation::Condensed>(opts);
}

TEST(PrepareTester, givenPrepareBeforeSolve_SparseMatchesSolveAlone)
{
  for (const ampc::Options& opts :
       {ampc::Options{}, all_options, trajectory_cost})
    checkPrepareMatchesSolveAlone<ampc::Formulation::Sparse>(opts);
}

// After prepare(), solve(x0) must not rebuild or send QP matrices: overwriting
// the MPC's local copies of P and A with NaN must leave them untouched and the
// solution unchanged (OSQP keeps its own copy of the prepared matrices).
template <ampc::Formulation F> void checkSolveAfterPrepareDoesNoMatrixWork()
{
  const int n{2}, m{1}, T{10};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  QPInspector prepared{n, m, param, all_options, F};
  QPInspector reference{n, m, param, all_options, F};
  configure(prepared, Scales{});
  configure(reference, Scales{});
  ASSERT_TRUE(prepared.initializeSolver());
  ASSERT_TRUE(reference.initializeSolver());
  const Vector2d x0{0.3, -0.1};
  ASSERT_EQ(prepared.solve(x0), ampc::SolveStatus::Success);
  ASSERT_EQ(reference.solve(x0), ampc::SolveStatus::Success);

  // every category, including the matrix ones
  const Scales changed{.model = 1.1, .offset = 1.2, .weights = 1.3};
  configure(prepared, changed);
  configure(reference, changed);

  ASSERT_EQ(prepared.prepare(), ampc::SolveStatus::Success);
  EXPECT_TRUE(prepared.pending().empty());
  prepared.poisonMatrices();
  ASSERT_EQ(prepared.solve(x0), ampc::SolveStatus::Success);
  ASSERT_EQ(reference.solve(x0), ampc::SolveStatus::Success);

  EXPECT_TRUE(prepared.storedPIsNaN()) << "P was rebuilt";
  EXPECT_TRUE(prepared.storedAIsNaN()) << "A was rebuilt";
  VectorXd z_prepared{m * param.num_control_points};
  VectorXd z_reference{m * param.num_control_points};
  prepared.getInputControlPoints(z_prepared);
  reference.getInputControlPoints(z_reference);
  EXPECT_TRUE(expectEigenNear(z_prepared, z_reference, 0.0));

  // control: without prepare(), solve() rebuilds P after a weight change (the
  // solve itself may fail on the other NaN entries)
  setWeights(prepared, Scales{});
  (void)prepared.solve(x0);
  EXPECT_FALSE(prepared.P().diagonal().array().isNaN().any());
}

TEST(PrepareTester, givenPrepare_CondensedSolveDoesNoMatrixWork)
{
  checkSolveAfterPrepareDoesNoMatrixWork<ampc::Formulation::Condensed>();
}

TEST(PrepareTester, givenPrepare_SparseSolveDoesNoMatrixWork)
{
  checkSolveAfterPrepareDoesNoMatrixWork<ampc::Formulation::Sparse>();
}

// A change of the sampled input reference is vector-only: solve() must not
// rebuild or send P or A (their local copies stay NaN), and the solution must
// match an MPC given the new reference from the start.
template <ampc::Formulation F> void checkTrajectoryReferenceIsVectorOnly()
{
  const int n{2}, m{1}, T{10};
  const auto param{ampc::Parameterization::bspline(T, 2, 5)};
  // without the previous input, which every solve() changes
  const ampc::Options opts{.input_cost = ampc::InputCostMode::Trajectory};
  QPInspector mpc{n, m, param, opts, F};
  QPInspector reference{n, m, param, opts, F};
  configure(mpc, Scales{});
  configure(reference, Scales{.refs = 1.3});
  ASSERT_TRUE(mpc.initializeSolver());
  ASSERT_TRUE(reference.initializeSolver());
  const Vector2d x0{0.3, -0.1};
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);

  setRefs(mpc, Scales{.refs = 1.3});
  EXPECT_EQ(mpc.pending(), ampc::detail::DataChange::References);
  mpc.poisonMatrices();
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  EXPECT_TRUE(mpc.storedPIsNaN()) << "P was rebuilt";
  EXPECT_TRUE(mpc.storedAIsNaN()) << "A was rebuilt";

  // two more solves, so both warm starts converge to the same point
  for (int i{0}; i < 2; ++i) {
    ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
    ASSERT_EQ(reference.solve(x0), ampc::SolveStatus::Success);
  }
  VectorXd c{m * param.num_control_points}, c_reference{c.size()};
  mpc.getInputControlPoints(c);
  reference.getInputControlPoints(c_reference);
  EXPECT_TRUE(expectEigenNear(c, c_reference, 1e-4));
}

TEST(ChangeCategoryTester, givenTrajectoryReference_CondensedUpdateIsVectorOnly)
{
  checkTrajectoryReferenceIsVectorOnly<ampc::Formulation::Condensed>();
}

TEST(ChangeCategoryTester, givenTrajectoryReference_SparseUpdateIsVectorOnly)
{
  checkTrajectoryReferenceIsVectorOnly<ampc::Formulation::Sparse>();
}

TEST(PrepareTester, givenNonFiniteUpdate_PrepareReportsUpdateFailed)
{
  auto check = [](ampc::MPC& mpc) {
    configure(mpc, Scales{});
    ASSERT_TRUE(mpc.initializeSolver());
    const Vector2d x0{0.3, -0.1};
    ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);

    // a non-finite model passes the setters (they do not scan it), but OSQP
    // rejects the matrices
    setModel(mpc, Scales{.model = std::numeric_limits<double>::quiet_NaN()});
    EXPECT_EQ(mpc.prepare(), ampc::SolveStatus::UpdateFailed);
    // the failed update stays pending, so solve() retries and reports it
    EXPECT_EQ(mpc.solve(x0), ampc::SolveStatus::UpdateFailed);

    setModel(mpc, Scales{});
    EXPECT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
    EXPECT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);
  };
  const auto param{ampc::Parameterization::bspline(10, 2, 5)};
  {
    SCOPED_TRACE("condensed");
    ampc::MPC condensed{2, 1, param, all_options};
    check(condensed);
  }
  {
    SCOPED_TRACE("sparse");
    ampc::MPC sparse{2, 1, param, all_options, ampc::Formulation::Sparse};
    check(sparse);
  }
}
