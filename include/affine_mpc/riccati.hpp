#ifndef AFFINE_MPC_RICCATI_HPP
#define AFFINE_MPC_RICCATI_HPP

/**
 * @file riccati.hpp
 * @brief Defines solveDARE(), the stabilizing solution of the discrete
 *   algebraic Riccati equation, for terminal weights.
 */

#include <Eigen/Core>

namespace affine_mpc {

/**
 * @brief Solve the discrete algebraic Riccati equation (DARE)
 *   `P = A^T P A - A^T P B (R + B^T P B)^{-1} B^T P A + Q` for its
 *   stabilizing solution.
 *
 *   P is the cost-to-go `x^T P x` of the infinite-horizon linear-quadratic
 *   regulator with stage cost `x^T Q x + u^T R u`, which makes it a terminal
 *   weight for MPC::setStateWeightsTerminal(): with Q and R the MPC's
 *   weights (R per sampled input, as with InputCostMode::Trajectory), the
 *   terminal cost then accounts for the unconstrained controller after the
 *   horizon.
 *
 *   Solved with the structured doubling algorithm (quadratic convergence),
 *   which allocates; call it at setup or when the operating point changes,
 *   not at every solve.
 * @param A Discrete state matrix (n x n).
 * @param B Discrete input matrix (n x m).
 * @param Q State weight (n x n), symmetric positive semidefinite (only the
 *   symmetry is checked).
 * @param R Input weight (m x m), symmetric positive definite.
 * @return P (n x n), symmetric positive semidefinite.
 * @throws std::invalid_argument if a size is wrong, a matrix is not finite,
 *   Q or R is not symmetric, R is not positive definite, or no stabilizing
 *   solution is found ((A, B) must be stabilizable and (A, Q) detectable).
 */
Eigen::MatrixXd solveDARE(const Eigen::Ref<const Eigen::MatrixXd>& A,
                          const Eigen::Ref<const Eigen::MatrixXd>& B,
                          const Eigen::Ref<const Eigen::MatrixXd>& Q,
                          const Eigen::Ref<const Eigen::MatrixXd>& R);

} // namespace affine_mpc

#endif // AFFINE_MPC_RICCATI_HPP
