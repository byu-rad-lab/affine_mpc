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
