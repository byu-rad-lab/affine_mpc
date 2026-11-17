#include "affine_mpc/riccati.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <stdexcept>
#include <string>

using namespace Eigen;

namespace affine_mpc {

namespace {

void validateShape(const Ref<const MatrixXd>& M,
                   const Index rows,
                   const Index cols,
                   const char* name)
{
  if (M.rows() != rows || M.cols() != cols)
    throw std::invalid_argument(
        std::string{"[solveDARE] "} + name + " must be " + std::to_string(rows)
        + "x" + std::to_string(cols) + ", got " + std::to_string(M.rows()) + "x"
        + std::to_string(M.cols()) + ".");
  if (!M.allFinite())
    throw std::invalid_argument(std::string{"[solveDARE] "} + name
                                + " must be finite.");
}

void validateSymmetric(const Ref<const MatrixXd>& M, const char* name)
{
  if ((M - M.transpose()).cwiseAbs().maxCoeff()
      > 1e-10 * M.cwiseAbs().maxCoeff())
    throw std::invalid_argument(std::string{"[solveDARE] "} + name
                                + " must be symmetric.");
}

} // namespace

MatrixXd solveDARE(const Ref<const MatrixXd>& A,
                   const Ref<const MatrixXd>& B,
                   const Ref<const MatrixXd>& Q,
                   const Ref<const MatrixXd>& R)
{
  const Index n{A.rows()}, m{B.cols()};
  if (n == 0 || m == 0)
    throw std::invalid_argument("[solveDARE] A and B must not be empty.");
  validateShape(A, n, n, "A");
  validateShape(B, n, m, "B");
  validateShape(Q, n, n, "Q");
  validateShape(R, m, m, "R");
  validateSymmetric(Q, "Q");
  validateSymmetric(R, "R");
  const LLT<MatrixXd> R_llt{0.5 * (R + R.transpose())};
  if (R_llt.info() != Success)
    throw std::invalid_argument("[solveDARE] R must be positive definite.");

  // The structured doubling algorithm (Chu et al. 2004, Sec. 2,
  // doi:10.1080/00207170410001714988): with W = I + G_k H_k,
  //   A_{k+1} = A_k W^{-1} A_k,
  //   G_{k+1} = G_k + A_k W^{-1} G_k A_k^T,
  //   H_{k+1} = H_k + A_k^T H_k W^{-1} A_k,
  // from A_0 = A, G_0 = B R^{-1} B^T, H_0 = Q, and H_k converges
  // quadratically to P when the stabilizing solution exists (H_k is the
  // cost-to-go over 2^k steps). The change of H_k in a step is about the
  // error before it, and the error after it is about that squared, so a
  // loose tolerance on the change gives P to working precision, and does not
  // stall on rounding for ill-conditioned problems.
  MatrixXd Ak{A};
  MatrixXd Gk{B * R_llt.solve(B.transpose())};
  Gk = 0.5 * (Gk + Gk.transpose()).eval();
  MatrixXd Hk{0.5 * (Q + Q.transpose())};
  const MatrixXd I{MatrixXd::Identity(n, n)};
  constexpr int max_iterations{100};
  constexpr double tol{1e-10};
  PartialPivLU<MatrixXd> W_lu{n};
  MatrixXd WiA{n, n}, WiG{n, n}, prod{n, n}, H_next{n, n};
  for (int k{0}; k < max_iterations; ++k) {
    W_lu.compute(I + Gk * Hk);
    WiA = W_lu.solve(Ak);
    WiG = W_lu.solve(Gk);
    prod.noalias() = Hk * WiA;
    H_next = Hk;
    H_next.noalias() += Ak.transpose() * prod;
    H_next = 0.5 * (H_next + H_next.transpose()).eval();
    prod.noalias() = WiG * Ak.transpose();
    Gk.noalias() += Ak * prod;
    Gk = 0.5 * (Gk + Gk.transpose()).eval();
    prod.noalias() = Ak * WiA;
    Ak.swap(prod);
    if (!H_next.allFinite())
      break;
    const double change{(H_next - Hk).lpNorm<1>()};
    Hk.swap(H_next);
    if (change > tol * Hk.lpNorm<1>())
      continue;
    // Without detectability the iteration can converge to a solution that
    // does not stabilize (e.g. P = 0 for Q = 0 and an unstable A), so check
    // the closed loop A - B K, K = (R + B^T P B)^{-1} B^T P A
    const MatrixXd BtP{B.transpose() * Hk};
    const MatrixXd K{(R + BtP * B).llt().solve(BtP * A)};
    const MatrixXd A_cl{A - B * K};
    if (A_cl.eigenvalues().cwiseAbs().maxCoeff() < 1.0)
      return Hk;
    break;
  }
  throw std::invalid_argument(
      "[solveDARE] No stabilizing solution found: check that (A, B) is "
      "stabilizable and (A, Q) is detectable.");
}

} // namespace affine_mpc
