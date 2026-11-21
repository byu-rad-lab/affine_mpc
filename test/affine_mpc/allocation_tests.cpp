#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/parameterization.hpp"
#ifdef AFFINE_MPC_WITH_DAQP
#include "affine_mpc/daqp_solver.hpp"
#endif

#include <Eigen/Core>
#include <cstddef>
#include <gtest/gtest.h>
#include <memory>
#include <string>

#include "utils.hpp"

using namespace Eigen;
namespace ampc = affine_mpc;

// Counts heap allocations by interposing the C allocation functions, which
// operator new, Eigen, and OSQP all use. The definitions in this executable
// replace glibc's for every shared library, and forward to glibc's internal
// implementations. Sanitizers interpose these functions themselves, so the
// count is disabled under them.
#if defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)        \
    || __has_feature(memory_sanitizer)
#define AMPC_SANITIZER_MALLOC
#endif
#endif
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define AMPC_SANITIZER_MALLOC
#endif

#if defined(__GLIBC__) && !defined(AMPC_SANITIZER_MALLOC)
#define AMPC_COUNT_ALLOCATIONS
#endif

namespace {
bool counting{false};
std::size_t num_allocations{0};
} // namespace

#ifdef AMPC_COUNT_ALLOCATIONS
extern "C" {
void* __libc_malloc(std::size_t size);
void* __libc_calloc(std::size_t num, std::size_t size);
void* __libc_realloc(void* ptr, std::size_t size);
void* __libc_memalign(std::size_t alignment, std::size_t size);

void* malloc(std::size_t size)
{
  if (counting)
    ++num_allocations;
  return __libc_malloc(size);
}

void* calloc(std::size_t num, std::size_t size)
{
  if (counting)
    ++num_allocations;
  return __libc_calloc(num, size);
}

void* realloc(void* ptr, std::size_t size)
{
  if (counting)
    ++num_allocations;
  return __libc_realloc(ptr, size);
}

void* aligned_alloc(std::size_t alignment, std::size_t size)
{
  if (counting)
    ++num_allocations;
  return __libc_memalign(alignment, size);
}

int posix_memalign(void** ptr, std::size_t alignment, std::size_t size)
{
  if (counting)
    ++num_allocations;
  *ptr = __libc_memalign(alignment, size);
  return *ptr ? 0 : 12; // ENOMEM
}
}
#endif

namespace {

// Number of heap allocations made by fn
template <typename Fn> std::size_t countAllocations(Fn&& fn)
{
  num_allocations = 0;
  counting = true;
  fn();
  counting = false;
  return num_allocations;
}

template <ampc::Formulation F>
void checkNoAllocationsAfterInitialize(const ampc::Parameterization& param,
                                       const ampc::Options& opts,
                                       bool use_prepare,
                                       bool use_daqp = false)
{
#ifndef AMPC_COUNT_ALLOCATIONS
  GTEST_SKIP() << "allocation counting needs glibc and no sanitizer";
#endif
  const int n{2}, m{1};
  ampc::MPC mpc{n, m, param, opts, F};
  Matrix2d Ac;
  Ac << 0, 1, -0.6, -0.1;
  const Vector2d Bc{0, 0.2};
  mpc.setModelContinuous2Discrete(Ac, Bc, Vector2d::Zero(), 0.1);
  mpc.setInputLimits(VectorXd::Constant(m, -3.0), VectorXd::Constant(m, 3.0));
  if (opts.state_cost == ampc::StateCostMode::States)
    mpc.setStateWeights(Vector2d{1.0, 0.1});
  mpc.setReferenceState(Vector2d{1.0, 0.0});
  // the position plus the input (a feedthrough), and the velocity
  Matrix2d C;
  C << 1.0, 0.0, 0.0, 1.0;
  const Vector2d D{0.5, 0.0};
  if (opts.num_outputs > 0)
    mpc.setOutputMatrices(C, D);
  if (opts.input_cost != ampc::InputCostMode::Off) {
    mpc.setInputWeights(VectorXd::Constant(m, 1e-3));
    mpc.setReferenceInput(VectorXd::Zero(m));
  }
  if (opts.slew_initial_input)
    mpc.setSlewRateInitial(VectorXd::Constant(m, 1.0));
  if (opts.slew_bounds != ampc::SlewBoundMode::Off)
    mpc.setSlewRate(VectorXd::Constant(m, 1.0));
  if (opts.state_bounds != ampc::StateBoundMode::Off) {
    const auto k{static_cast<Index>(mpc.getBoundedStates().size())};
    mpc.setStateLimits(VectorXd::Constant(k, -10), VectorXd::Constant(k, 10));
  }
  if (opts.state_bounds == ampc::StateBoundMode::Soft) {
    const auto k{static_cast<Index>(mpc.getBoundedStates().size())};
    mpc.setStateBoundPenalties(VectorXd::Constant(k, 10.0),
                               VectorXd::Constant(k, 100.0));
  }
  // x + 0.1 v + 0.5 u <= 5 at every step, x + v <= 5 at the end
  const RowVector2d Hx{1.0, 0.1}, Hf{1.0, 1.0};
  const VectorXd Hu{VectorXd::Constant(1, 0.5)};
  const VectorXd h_min{VectorXd::Constant(1, -5.0)};
  const VectorXd h_max{VectorXd::Constant(1, 5.0)};
  if (opts.num_general_constraints_hard > 0)
    mpc.setGeneralConstraintsHard(Hx, Hu, h_min, h_max);
  if (opts.num_general_constraints_soft > 0)
    mpc.setGeneralConstraintsSoft(Hx, Hu, h_min, h_max);
  if (opts.num_terminal_constraints_hard > 0)
    mpc.setTerminalConstraintsHard(Hf, h_min, h_max);
  if (opts.num_terminal_constraints_soft > 0)
    mpc.setTerminalConstraintsSoft(Hf, h_min, h_max);
  if (opts.num_general_constraints_soft > 0)
    mpc.setGeneralConstraintPenalties(VectorXd::Constant(1, 10.0),
                                      VectorXd::Constant(1, 100.0));
  if (opts.num_terminal_constraints_soft > 0)
    mpc.setTerminalConstraintPenalties(VectorXd::Constant(1, 10.0),
                                       VectorXd::Constant(1, 100.0));
  if (use_daqp) {
#ifdef AFFINE_MPC_WITH_DAQP
    ASSERT_TRUE(mpc.initializeSolver(std::make_unique<ampc::DAQPSolver>()));
#endif
  } else {
    ASSERT_TRUE(mpc.initializeSolver());
  }

  const Vector2d x0{0.5, -0.2};
  VectorXd u0{m}, u_traj{m * param.horizon_steps};
  VectorXd x_traj{n * param.horizon_steps};
  auto solve = [&]() {
    if (use_prepare) {
      // counted separately below, so only solve() is counted here
      counting = false;
      EXPECT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
      counting = true;
    }
    const ampc::SolveStatus status{mpc.solve(x0)};
    mpc.getNextInput(u0);
    mpc.getInputTrajectory(u_traj);
    mpc.getPredictedStateTrajectory(x_traj);
    return status;
  };

  // the first solve applies the updates pending since initializeSolver()
  ampc::SolveStatus status{};
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u);
  ASSERT_EQ(status, ampc::SolveStatus::Success);
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u);
  ASSERT_EQ(status, ampc::SolveStatus::Success);

  // each change category rebuilds a different part of the QP in prepare() or
  // solve()
  const bool state_cost{opts.state_cost == ampc::StateCostMode::States};
  if (use_prepare) {
    if (state_cost)
      mpc.setStateWeights(Vector2d{1.5, 0.15});
    else
      mpc.setStateWeightsTerminal(Vector2d{1.5, 0.15});
    mpc.setModelOffsetDiscrete(Vector2d{0.0, 0.01});
    EXPECT_EQ(countAllocations([&] { (void)mpc.prepare(); }), 0u) << "prepare";
  }
  if (state_cost)
    mpc.setStateWeights(Vector2d{2.0, 0.2});
  else
    mpc.setStateWeightsTerminal(Vector2d{2.0, 0.2});
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "weights";
  // a diagonal terminal weight, as a vector or a matrix, is set without
  // allocating
  if (state_cost) {
    EXPECT_EQ(countAllocations([&] {
                mpc.setStateWeights(Vector2d{2.0, 0.2}, Vector2d{3, 1});
              }),
              0u)
        << "setStateWeights(Q, Qf)";
  }
  Matrix2d Qf;
  Qf << 3.0, 0.0, 0.0, 1.0;
  EXPECT_EQ(countAllocations([&] { mpc.setStateWeightsTerminal(Qf); }), 0u)
      << "setStateWeightsTerminal() with a diagonal matrix";
  // a dense terminal weight (the setter allocates), kept for the updates below
  Qf << 3.0, 0.5, 0.5, 1.0;
  mpc.setStateWeightsTerminal(Qf);
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
      << "dense terminal weight";
  mpc.setModelContinuous2Discrete(1.1 * Ac, Bc, Vector2d{0.0, 0.01}, 0.1);
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "model";
  mpc.setModelOffsetDiscrete(Vector2d{0.0, 0.02});
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "offset";
  mpc.setReferenceState(Vector2d{0.5, 0.0});
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "references";
  if (opts.use_linear_cost) {
    mpc.setLinearCostState(Vector2d{0.1, 0.0});
    mpc.setLinearCostInputTrajectory(
        VectorXd::LinSpaced(m * param.horizon_steps, -0.1, 0.1));
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "linear cost";
  }
  if (opts.num_outputs > 0) {
    mpc.setReferenceOutput(Vector2d{0.5, 0.0});
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
        << "output references";
    mpc.setOutputWeights(Vector2d{2.0, 0.1});
    mpc.setOutputMatrices(1.1 * C, D);
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "output cost";
  }
  if (opts.input_cost == ampc::InputCostMode::Trajectory) {
    const VectorXd u_ref{
        VectorXd::LinSpaced(m * param.horizon_steps, -0.5, 0.5)};
    mpc.setReferenceInputTrajectory(u_ref);
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
        << "input references";
  }
  if (opts.input_cost != ampc::InputCostMode::Off) {
    mpc.setInputWeights(VectorXd::Constant(m, 2e-3));
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
        << "input weights";
  }
  mpc.setInputLimits(VectorXd::Constant(m, -2.0), VectorXd::Constant(m, 2.0));
  EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "limits";
  if (opts.slew_bounds != ampc::SlewBoundMode::Off) {
    mpc.setSlewRate(VectorXd::Constant(m, 0.8));
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u) << "slew rate";
  }
  if (opts.num_general_constraints_hard > 0) {
    mpc.setGeneralConstraintsHard(1.1 * Hx, Hu, h_min, h_max);
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
        << "hard constraint matrices";
  }
  if (opts.num_general_constraints_soft > 0) {
    mpc.setGeneralConstraintsSoft(1.1 * Hx, Hu, h_min, h_max);
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
        << "soft constraint matrices";
  }
  if (opts.num_terminal_constraints_hard > 0) {
    mpc.setTerminalConstraintsHard(Hf, 2.0 * h_min, 2.0 * h_max);
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
        << "hard constraint limits";
  }
  if (opts.num_terminal_constraints_soft > 0) {
    mpc.setTerminalConstraintsSoft(Hf, 2.0 * h_min, 2.0 * h_max);
    EXPECT_EQ(countAllocations([&] { status = solve(); }), 0u)
        << "soft constraint limits";
  }
  ASSERT_EQ(status, ampc::SolveStatus::Success);
}

struct AllocationCase
{
  std::string name;
  ampc::Parameterization param;
  ampc::Options opts;
};

// Small problems only: for large condensed problems, Eigen's matrix product
// heap-allocates blocking buffers when P is rebuilt after a model or weight
// change, in prepare() or solve() (steady-state solves still do not allocate).
std::vector<AllocationCase> allocationCases()
{
  const ampc::Options all{.input_cost = ampc::InputCostMode::ControlPoints,
                          .use_input_rate_cost = true,
                          .slew_initial_input = true,
                          .slew_bounds = ampc::SlewBoundMode::ControlPoints,
                          .state_bounds = ampc::StateBoundMode::Hard};
  const ampc::Options sampled{.input_cost = ampc::InputCostMode::ControlPoints,
                              .input_bounds = ampc::InputBoundMode::Trajectory};
  const ampc::Options refined{.input_cost = ampc::InputCostMode::ControlPoints,
                              .input_bounds = ampc::InputBoundMode::Refined,
                              .min_refined_intervals = 6};
  const ampc::Options soft{.input_cost = ampc::InputCostMode::ControlPoints,
                           .state_bounds = ampc::StateBoundMode::Soft,
                           .bounded_states = {0}};
  const ampc::Options constraints{.input_cost =
                                      ampc::InputCostMode::ControlPoints,
                                  .num_general_constraints_hard = 1,
                                  .num_terminal_constraints_hard = 1};
  const ampc::Options soft_constraints{.input_cost =
                                           ampc::InputCostMode::ControlPoints,
                                       .num_general_constraints_soft = 1,
                                       .num_terminal_constraints_soft = 1};
  const ampc::Options linear{.state_cost = ampc::StateCostMode::Off,
                             .input_cost = ampc::InputCostMode::Trajectory,
                             .use_linear_cost = true};
  const ampc::Options costs{.state_cost = ampc::StateCostMode::Off,
                            .input_cost = ampc::InputCostMode::Trajectory,
                            .use_linear_cost = true,
                            .output_cost =
                                ampc::OutputCostMode::StatesAndInputs,
                            .num_outputs = 2};
  const ampc::Options slew_exact{.input_cost = ampc::InputCostMode::Trajectory,
                                 .slew_initial_input = true,
                                 .slew_bounds =
                                     ampc::SlewBoundMode::Trajectory};
  const ampc::Options trajectory{.input_cost = ampc::InputCostMode::Trajectory,
                                 .use_input_rate_cost = true,
                                 .slew_initial_input = true};
  return {
      {"trajectoryCost", ampc::Parameterization::bspline(10, 2, 5), trajectory},
      {"trajectoryCostMoveBlocking",
       ampc::Parameterization::moveBlocking(12, 4, 1.3), trajectory},
      {"trajectoryCostCustomBasis",
       ampc::Parameterization::fromBasis(10, laguerreBasis(10, 4, 0.6)),
       trajectory},
      {"defaults", ampc::Parameterization::linearInterp(10, 4), {}},
      {"allOptions", ampc::Parameterization::linearInterp(10, 4), all},
      {"sampledBounds", ampc::Parameterization::bspline(10, 2, 5), sampled},
      {"moveBlocking", ampc::Parameterization::moveBlocking(10, 10), all},
      {"trajectorySlew", ampc::Parameterization::bspline(10, 2, 5), slew_exact},
      {"trajectorySlewCustomBasis",
       ampc::Parameterization::fromBasis(10, laguerreBasis(10, 4, 0.6)),
       slew_exact},
      {"refinedBounds", ampc::Parameterization::bspline(10, 3, 5), refined},
      {"softPosition", ampc::Parameterization::bspline(10, 2, 5), soft},
      {"generalConstraints", ampc::Parameterization::bspline(10, 2, 5),
       constraints},
      {"softConstraints", ampc::Parameterization::bspline(10, 2, 5),
       soft_constraints},
      {"linearCost", ampc::Parameterization::bspline(10, 2, 5), linear},
      {"outputAndLinearCosts", ampc::Parameterization::bspline(10, 2, 5),
       costs},
      {"outputAndLinearCostsCustomBasis",
       ampc::Parameterization::fromBasis(10, laguerreBasis(10, 4, 0.6)), costs},
      // large enough that the condensed state cost uses one matrix-vector
      // product per column (the cases above use dot products)
      {"longHorizon", ampc::Parameterization::bspline(100, 2, 30), {}},
  };
}

class AllocationTester : public ::testing::TestWithParam<AllocationCase>
{};

TEST_P(AllocationTester, givenInitializedCondensedMPC_SolveDoesNotAllocate)
{
  checkNoAllocationsAfterInitialize<ampc::Formulation::Condensed>(
      GetParam().param, GetParam().opts, false);
}

TEST_P(AllocationTester, givenInitializedSparseMPC_SolveDoesNotAllocate)
{
  checkNoAllocationsAfterInitialize<ampc::Formulation::Sparse>(
      GetParam().param, GetParam().opts, false);
}

TEST_P(AllocationTester,
       givenInitializedCondensedMPC_PrepareAndSolveDoNotAllocate)
{
  checkNoAllocationsAfterInitialize<ampc::Formulation::Condensed>(
      GetParam().param, GetParam().opts, true);
}

TEST_P(AllocationTester, givenInitializedSparseMPC_PrepareAndSolveDoNotAllocate)
{
  checkNoAllocationsAfterInitialize<ampc::Formulation::Sparse>(
      GetParam().param, GetParam().opts, true);
}

#ifdef AFFINE_MPC_WITH_DAQP
TEST_P(AllocationTester, givenCondensedMPCWithDAQP_SolveDoesNotAllocate)
{
  checkNoAllocationsAfterInitialize<ampc::Formulation::Condensed>(
      GetParam().param, GetParam().opts, false, true);
}

TEST_P(AllocationTester, givenCondensedMPCWithDAQP_PrepareAndSolveDoNotAllocate)
{
  checkNoAllocationsAfterInitialize<ampc::Formulation::Condensed>(
      GetParam().param, GetParam().opts, true, true);
}
#endif

TEST(AllocationTester, givenLargeCondensedMPCAfterPrepare_SolveDoesNotAllocate)
{
#ifndef AMPC_COUNT_ALLOCATIONS
  GTEST_SKIP() << "allocation counting needs glibc and no sanitizer";
#endif
  // Large enough that Eigen's matrix product for P may heap-allocate its
  // blocking buffers. prepare() does that work, so solve() still does not
  // allocate.
  const int n{4}, m{2}, T{300}, nc{60};
  const ampc::Options opts{.input_cost = ampc::InputCostMode::ControlPoints};
  ampc::MPC mpc{n, m, ampc::Parameterization::bspline(T, 2, nc), opts};
  MatrixXd Ad{MatrixXd::Identity(n, n)};
  Ad.topRightCorner(n - 1, n - 1).diagonal().setConstant(0.01);
  MatrixXd Bd{MatrixXd::Zero(n, m)};
  Bd.bottomRows(m).setConstant(0.01);
  Bd(0, 0) = 0.001;
  mpc.setModelDiscrete(Ad, Bd, VectorXd::Zero(n));
  mpc.setInputLimits(VectorXd::Constant(m, -1.0), VectorXd::Constant(m, 1.0));
  mpc.setReferenceState(VectorXd::Ones(n));
  ASSERT_TRUE(mpc.initializeSolver());
  const VectorXd x0{VectorXd::Zero(n)};
  ASSERT_EQ(mpc.solve(x0), ampc::SolveStatus::Success);

  mpc.setModelDiscrete(1.001 * Ad, Bd, VectorXd::Zero(n));
  ASSERT_EQ(mpc.prepare(), ampc::SolveStatus::Success);
  ampc::SolveStatus status{};
  EXPECT_EQ(countAllocations([&] { status = mpc.solve(x0); }), 0u);
  EXPECT_EQ(status, ampc::SolveStatus::Success);
}

INSTANTIATE_TEST_SUITE_P(
    Cases,
    AllocationTester,
    ::testing::ValuesIn(allocationCases()),
    [](const ::testing::TestParamInfo<AllocationCase>& info) {
      return info.param.name;
    });

TEST(AllocationCounter, givenHeapAllocation_CountsIt)
{
#ifndef AMPC_COUNT_ALLOCATIONS
  GTEST_SKIP() << "allocation counting needs glibc and no sanitizer";
#endif
  // guards against the interposition silently not taking effect
  const std::size_t count{countAllocations([] {
    VectorXd v{1000};
    v.setZero();
  })};
  EXPECT_GE(count, 1u);
}

} // namespace
