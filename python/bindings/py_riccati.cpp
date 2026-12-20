#include "affine_mpc_py_module.hpp"

#include <Eigen/Core>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>

#include "affine_mpc/riccati.hpp"

namespace affine_mpc_py {
namespace ampc = affine_mpc;
namespace py = pybind11;

void moduleAddRiccati(py::module& m)
{
  m.def("solveDARE", &ampc::solveDARE, R"doc(
Solve the discrete algebraic Riccati equation (DARE)
P = A^T P A - A^T P B (R + B^T P B)^{-1} B^T P A + Q for its stabilizing
solution.

P is the cost-to-go x^T P x of the infinite-horizon linear-quadratic regulator
with stage cost x^T Q x + u^T R u, which makes it a terminal weight for
MPC.setStateWeightsTerminal(): with Q and R the MPC's weights (R per
sampled input, as with InputCostMode.Trajectory), the terminal cost then
accounts for the unconstrained controller after the horizon.

Solved with the structured doubling algorithm (quadratic convergence); call it
at setup or when the operating point changes, not at every solve.

Args:
    A: Discrete state matrix (n x n).
    B: Discrete input matrix (n x m).
    Q: State weight (n x n), symmetric positive semidefinite (only the symmetry
        is checked).
    R: Input weight (m x m), symmetric positive definite.

Returns:
    P (n x n), symmetric positive semidefinite.

Raises:
    ValueError: If a size is wrong, a matrix is not finite, Q or R is not
        symmetric, R is not positive definite, or no stabilizing solution is
        found ((A, B) must be stabilizable and (A, Q) detectable).
)doc",
        py::arg("A"), py::arg("B"), py::arg("Q"), py::arg("R"));
}

} // namespace affine_mpc_py
