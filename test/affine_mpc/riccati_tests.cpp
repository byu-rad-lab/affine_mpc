#include "affine_mpc/riccati.hpp"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

#include "utils.hpp"

using namespace Eigen;
namespace ampc = affine_mpc;

namespace {

// A^T P A - A^T P B (R + B^T P B)^{-1} B^T P A + Q - P
MatrixXd dareResidual(const MatrixXd& A,
                      const MatrixXd& B,
                      const MatrixXd& Q,
                      const MatrixXd& R,
                      const MatrixXd& P)
{
  const MatrixXd BtPA{B.transpose() * P * A};
  return A.transpose() * P * A
         - BtPA.transpose() * (R + B.transpose() * P * B).lu().solve(BtPA) + Q
         - P;
}

// A discretized mass-spring-damper chain (two masses, 4 states, 1 input)
void chain(MatrixXd& A, MatrixXd& B)
{
  // clang-format off
  A.resize(4, 4);
  A << 0.9900, 0.0997, 0.0050, 0.0002,
      -0.1990, 0.9850, 0.0995, 0.0049,
       0.0050, 0.0002, 0.9950, 0.0998,
       0.0995, 0.0049, -0.0995, 0.9900;
  B.resize(4, 1);
  B << 0.0050, 0.0998, 0.0000, 0.0002;
  // clang-format on
}

} // namespace

TEST(RiccatiTester, givenScalarSystem_MatchesClosedForm)
{
  // p = a^2 p - a^2 b^2 p^2 / (r + b^2 p) + q, a quadratic in p
  const double a{1.2}, b{0.5}, q{2.0}, r{0.3};
  const double c2{b * b}, c1{r - a * a * r - q * b * b}, c0{-q * r};
  const double p{(-c1 + std::sqrt(c1 * c1 - 4 * c2 * c0)) / (2 * c2)};
  const MatrixXd P{ampc::solveDARE(
      MatrixXd::Constant(1, 1, a), MatrixXd::Constant(1, 1, b),
      MatrixXd::Constant(1, 1, q), MatrixXd::Constant(1, 1, r))};
  EXPECT_NEAR(P(0, 0), p, 1e-12 * p);
}

TEST(RiccatiTester, givenChain_SolvesEquationAndMatchesRiccatiRecursion)
{
  MatrixXd A, B;
  chain(A, B);
  const MatrixXd Q{Vector4d{1.0, 0.1, 2.0, 0.1}.asDiagonal()};
  const MatrixXd R{MatrixXd::Constant(1, 1, 0.01)};
  const MatrixXd P{ampc::solveDARE(A, B, Q, R)};

  EXPECT_TRUE(expectEigenNear(P, P.transpose(), 0.0));
  EXPECT_LT(dareResidual(A, B, Q, R, P).cwiseAbs().maxCoeff(),
            1e-10 * P.cwiseAbs().maxCoeff());

  // the cost-to-go of the finite-horizon regulator converges to P
  MatrixXd P_k{Q};
  for (int k{0}; k < 20000; ++k)
    P_k = dareResidual(A, B, Q, R, P_k) + P_k;
  EXPECT_TRUE(expectEigenNear(P, P_k, 1e-8 * P.cwiseAbs().maxCoeff()));

  // the closed loop of the regulator is stable
  const MatrixXd K{
      (R + B.transpose() * P * B).lu().solve(B.transpose() * P * A)};
  const VectorXcd eig{(A - B * K).eigenvalues()};
  EXPECT_LT(eig.cwiseAbs().maxCoeff(), 1.0);
}

TEST(RiccatiTester, givenUndetectableUnstableMode_Throws)
{
  // Q = 0 does not see the unstable first state, so the iteration converges
  // to P = 0, which does not stabilize it
  const MatrixXd A{Vector2d{1.5, 0.5}.asDiagonal()};
  const MatrixXd B{MatrixXd::Ones(2, 1)};
  EXPECT_THROW((void)ampc::solveDARE(A, B, MatrixXd::Zero(2, 2),
                                     MatrixXd::Identity(1, 1)),
               std::invalid_argument);
}

TEST(RiccatiTester, givenUnstabilizableSystem_Throws)
{
  // the unstable first state is not reachable from the input
  const MatrixXd A{Vector2d{1.5, 0.5}.asDiagonal()};
  const MatrixXd B{Vector2d{0.0, 1.0}};
  EXPECT_THROW((void)ampc::solveDARE(A, B, MatrixXd::Identity(2, 2),
                                     MatrixXd::Identity(1, 1)),
               std::invalid_argument);
}

TEST(RiccatiTester, givenInvalidArguments_Throws)
{
  const MatrixXd A{MatrixXd::Identity(2, 2)}, B{MatrixXd::Ones(2, 1)};
  const MatrixXd Q{MatrixXd::Identity(2, 2)}, R{MatrixXd::Identity(1, 1)};
  // sizes
  EXPECT_THROW((void)ampc::solveDARE(MatrixXd::Identity(2, 3), B, Q, R),
               std::invalid_argument);
  EXPECT_THROW((void)ampc::solveDARE(A, MatrixXd::Ones(3, 1), Q, R),
               std::invalid_argument);
  EXPECT_THROW((void)ampc::solveDARE(A, B, MatrixXd::Identity(3, 3), R),
               std::invalid_argument);
  EXPECT_THROW((void)ampc::solveDARE(A, B, Q, MatrixXd::Identity(2, 2)),
               std::invalid_argument);
  // symmetry, definiteness, finiteness
  MatrixXd Q_asym{Q};
  Q_asym(0, 1) = 0.5;
  EXPECT_THROW((void)ampc::solveDARE(A, B, Q_asym, R), std::invalid_argument);
  EXPECT_THROW((void)ampc::solveDARE(A, B, Q, MatrixXd::Zero(1, 1)),
               std::invalid_argument);
  MatrixXd A_nan{A};
  A_nan(1, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((void)ampc::solveDARE(A_nan, B, Q, R), std::invalid_argument);
}
