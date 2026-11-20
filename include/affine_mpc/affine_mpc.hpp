#ifndef AFFINE_MPC_HPP
#define AFFINE_MPC_HPP

/**
 * @file affine_mpc.hpp
 * @brief Top-level include for the affine_mpc library.
 *
 * Includes all public headers required for Model Predictive Control
 * using affine models (time-invariant or varying along the horizon) and OSQP
 * solver integration.
 *
 * This header provides access to:
 *  - Options configuration
 *  - Input parameterization (B-splines, move-blocking, etc.)
 *  - Model discretization (Discretizer)
 *  - Terminal weights from the discrete Riccati equation (solveDARE)
 *  - Solve status codes and the QP solver interface (OSQPSolver)
 *  - The MPC class and its Formulation
 *  - Logging utilities
 */

#include "affine_mpc/daqp_settings.hpp"
#include "affine_mpc/discretizer.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/osqp_settings.hpp"
#include "affine_mpc/osqp_solver.hpp"
#include "affine_mpc/parameterization.hpp"
#include "affine_mpc/qp_solver.hpp"
#include "affine_mpc/quadratic_program.hpp"
#include "affine_mpc/riccati.hpp"
#include "affine_mpc/solve_status.hpp"

#include "affine_mpc/mpc.hpp"
#include "affine_mpc/mpc_logger.hpp"

#ifdef AFFINE_MPC_WITH_DAQP
#include "affine_mpc/daqp_solver.hpp"
#endif

#endif // AFFINE_MPC_HPP
