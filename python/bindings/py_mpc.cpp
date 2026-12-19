#include "affine_mpc_py_module.hpp"

#include <algorithm>
#include <pybind11/eigen.h>
#include <pybind11/native_enum.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "affine_mpc/mpc.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/parameterization.hpp"

namespace affine_mpc_py {
namespace ampc = affine_mpc;
namespace py = pybind11;

using CMatRef = const Eigen::Ref<const Eigen::MatrixXd>&;
using CVecRef = const Eigen::Ref<const Eigen::VectorXd>&;

// The C++ solution getters do not check initialization (hot path), but reading
// the solution before initializeSolver() dereferences a null pointer, so guard
// them here to raise a Python exception instead of crashing the interpreter.
static void requireSolverInitialized(const ampc::MPC& self,
                                     const char* func_name)
{
  if (!self.isSolverInitialized())
    throw std::logic_error(std::string{"[MPC::"} + func_name
                           + "] Solver must be initialized first.");
}

static std::string shapeString(const py::array& arr)
{
  std::ostringstream s;
  s << "(";
  for (py::ssize_t a{0}; a < arr.ndim(); ++a)
    s << (a ? ", " : "") << arr.shape(a);
  s << (arr.ndim() == 1 ? ",)" : ")");
  return s.str();
}

// The steps of a (T, rows, cols) array of blocks, or of a (T, rows) array of
// vectors, side by side (rows x T*cols) as the C++ trajectory setters take
// them; vectors may also be flat (T*rows,), the C++ stacked layout. NumPy's
// default C order keeps each block row-major, so block arrays are usually
// copied once (as pybind11 would copy a C-order matrix); an array already in
// the side-by-side layout (C-order vectors, or blocks that are contiguous and
// column-major) is used in place.
class StepStack
{
public:
  StepStack(const py::array_t<double>& arr,
            const Eigen::Index steps,
            const Eigen::Index rows,
            const Eigen::Index cols,
            const bool vectors,
            const char* func,
            const char* name) :
      rows_{rows}, cols_{steps * cols}
  {
    const bool flat{vectors && arr.ndim() == 1 && arr.shape(0) == steps * rows};
    const py::ssize_t ndim{vectors ? 2 : 3};
    if (!flat
        && (arr.ndim() != ndim || arr.shape(0) != steps || arr.shape(1) != rows
            || (!vectors && arr.shape(2) != cols))) {
      std::ostringstream msg;
      msg << "[MPC::" << func << "] " << name << " must have shape (" << steps
          << ", " << rows;
      if (vectors)
        msg << ") or (" << steps * rows << ",";
      else
        msg << ", " << cols;
      msg << "), got " << shapeString(arr) << ".";
      throw std::invalid_argument(msg.str());
    }
    constexpr auto size{static_cast<py::ssize_t>(sizeof(double))};
    if (flat) {
      if (arr.shape(0) <= 1 || arr.strides(0) == size) {
        data_ = arr.data();
        return;
      }
      const auto r{arr.unchecked<1>()};
      copy_.resize(rows_, cols_);
      for (py::ssize_t i{0}; i < arr.shape(0); ++i)
        copy_.data()[i] = r(i);
      data_ = copy_.data();
      return;
    }
    // the side-by-side layout's strides (only axes longer than one count)
    const py::ssize_t layout_strides[]{rows * cols, 1, rows};
    bool in_place{true};
    for (py::ssize_t a{0}; a < ndim; ++a)
      in_place =
          in_place
          && (arr.shape(a) <= 1 || arr.strides(a) == layout_strides[a] * size);
    if (in_place) {
      data_ = arr.data();
      return;
    }
    copy_.resize(rows_, cols_);
    if (vectors) {
      const auto r{arr.unchecked<2>()};
      for (py::ssize_t k{0}; k < steps; ++k)
        for (py::ssize_t i{0}; i < rows; ++i)
          copy_(i, k) = r(k, i);
    } else {
      const auto r{arr.unchecked<3>()};
      for (py::ssize_t k{0}; k < steps; ++k)
        for (py::ssize_t j{0}; j < cols; ++j)
          for (py::ssize_t i{0}; i < rows; ++i)
            copy_(i, k * cols + j) = r(k, i, j);
    }
    data_ = copy_.data();
  }

  Eigen::Map<const Eigen::MatrixXd> matrix() const
  {
    return {data_, rows_, cols_};
  }
  Eigen::Map<const Eigen::VectorXd> vector() const
  {
    return {data_, rows_ * cols_};
  }

private:
  Eigen::MatrixXd copy_;
  const double* data_;
  Eigen::Index rows_, cols_;
};

using StepArray = const py::array_t<double>&;

// A new (steps, dim) array and the C++ stacked vector it holds (its C-order
// memory), for the getters to write into
static py::array_t<double> stepRows(const Eigen::Index steps,
                                    const Eigen::Index dim)
{
  return py::array_t<double>{std::vector<py::ssize_t>{steps, dim}};
}
// A new zero-filled array with the given shape and element strides
static py::array_t<double> zeros(const std::vector<py::ssize_t>& shape,
                                 std::vector<py::ssize_t> strides)
{
  for (py::ssize_t& s : strides)
    s *= static_cast<py::ssize_t>(sizeof(double));
  py::array_t<double> arr{shape, strides};
  std::fill_n(arr.mutable_data(), arr.size(), 0.0);
  return arr;
}

// The model arrays of emptyModel(): a (rows, cols) Fortran-order matrix, or a
// (T, rows, cols) array whose steps are contiguous and column-major, the C++
// side-by-side layout, so the setters use either in place
static py::array_t<double> modelMatrices(const py::ssize_t steps,
                                         const py::ssize_t rows,
                                         const py::ssize_t cols)
{
  if (steps == 1)
    return zeros({rows, cols}, {1, rows});
  return zeros({steps, rows, cols}, {rows * cols, 1, rows});
}

// A copy of the stored output matrix C or D (side by side with
// ModelVariation::TimeVarying) as a (rows, cols) matrix, or a
// (T, rows, cols) array with step k at index k
static py::array_t<double> outputMatrices(const ampc::MPC& self,
                                          const Eigen::MatrixXd& M,
                                          const py::ssize_t cols)
{
  if (self.getOptions().model != ampc::ModelVariation::TimeVarying)
    return py::cast(M).cast<py::array_t<double>>();
  // T + 1 matrices C_0, ..., C_T, or T matrices D_0, ..., D_{T-1}
  const py::ssize_t rows{M.rows()};
  const py::ssize_t steps{M.cols() / cols};
  py::array_t<double> arr{zeros({steps, rows, cols}, {rows * cols, 1, rows})};
  std::copy_n(M.data(), M.size(), arr.mutable_data());
  return arr;
}

static Eigen::Map<Eigen::VectorXd> stackedView(py::array_t<double>& arr)
{
  return {arr.mutable_data(), static_cast<Eigen::Index>(arr.size())};
}

// The C++ stacked vector inside a caller's array that a getter writes into: a
// writable, C-contiguous float64 array of shape (steps, dim) or (steps*dim,)
static Eigen::Map<Eigen::VectorXd> stackedOutput(py::array& arr,
                                                 const Eigen::Index steps,
                                                 const Eigen::Index dim,
                                                 const char* func,
                                                 const char* name)
{
  const bool shape_ok{
      (arr.ndim() == 2 && arr.shape(0) == steps && arr.shape(1) == dim)
      || (arr.ndim() == 1 && arr.shape(0) == steps * dim)};
  if (!shape_ok || !arr.dtype().is(py::dtype::of<double>())
      || !(arr.flags() & py::array::c_style) || !arr.writeable())
    throw std::invalid_argument(
        std::string{"[MPC::"} + func + "] " + name
        + " must be a writable C-contiguous float64 array of shape ("
        + std::to_string(steps) + ", " + std::to_string(dim) + ") or ("
        + std::to_string(steps * dim) + ",), got shape " + shapeString(arr)
        + " and dtype " + py::str(arr.dtype()).cast<std::string>() + ".");
  return {static_cast<double*>(arr.mutable_data()), steps * dim};
}

void moduleAddMPC(py::module& m)
{
  py::native_enum<ampc::Formulation>(m, "Formulation", "enum.Enum",
                                     R"doc(
How the QP represents the predicted states.

Both formulations solve the same MPC problem and give the same solution (up to
the solver tolerance); they differ in the size and sparsity of the QP, and so
in solve time.
)doc")
      .value("Condensed", ampc::Formulation::Condensed,
             "The states are eliminated with the model, so only the control "
             "points are QP variables: a small, dense QP. Preferred for "
             "shorter horizons and lower-dimensional problems, and the "
             "default.")
      .value("Sparse", ampc::Formulation::Sparse,
             "The predicted states are QP variables too, and the model is a "
             "set of equality constraints: a larger, sparse QP. Preferred for "
             "longer horizons or larger state dimensions.")
      .finalize();

  py::class_<ampc::MPC> base(m, "MPC", R"doc(
Model predictive control of an affine model, solved as a QP with OSQP.

Optimizes the control points of an input trajectory parameterization
(B-splines, move-blocking, or a custom basis) subject to the costs and
constraints enabled in Options. The formulation (condensed or sparse) chooses
how the QP represents the predicted states; it is fixed at construction and
does not change the interface.

Setters only validate and store their values; all QP work happens in solve(),
or earlier in the optional prepare().
)doc");
  base.def(py::init<const int, const int, const ampc::Parameterization&,
                    const ampc::Options&, ampc::Formulation>(),
           R"doc(
Construct an MPC with an input parameterization, options, and formulation.

Args:
    state_dim: State vector dimension.
    input_dim: Input vector dimension.
    param: Input trajectory parameterization.
    opts: Optional MPC configuration features to enable.
    formulation: How the QP represents the predicted states (keyword only).

Raises:
    ValueError: If a dimension is not positive or the options are invalid for
        the dimensions or the parameterization.
           )doc",
           py::arg("state_dim"), py::arg("input_dim"), py::arg("param"),
           py::arg("opts") = ampc::Options{}, py::kw_only(),
           py::arg("formulation") = ampc::Formulation::Condensed);
  base.def(py::init<const int, const int, const int, const ampc::Options&,
                    ampc::Formulation>(),
           R"doc(
Construct an MPC that optimizes every input of the horizon (no
parameterization: move-blocking with one control point per step).

Args:
    state_dim: State vector dimension.
    input_dim: Input vector dimension.
    horizon_steps: Number of discrete time steps in the horizon.
    opts: Optional MPC configuration features to enable.
    formulation: How the QP represents the predicted states (keyword only).
           )doc",
           py::arg("state_dim"), py::arg("input_dim"), py::arg("horizon_steps"),
           py::arg("opts") = ampc::Options{}, py::kw_only(),
           py::arg("formulation") = ampc::Formulation::Condensed);

  base.def("initializeSolver",
           static_cast<bool (ampc::MPC::*)(const ampc::OSQPSettings&,
                                           ampc::ModelSparsity)>(
               &ampc::MPC::initializeSolver),
           R"doc(
Initialize OSQP solver after configuring MPC setup. Calling this method after
a successful initialization returns True and ignores its arguments, so pass the
settings to the first call.

Prior to calling this function, you must have set the model and input limits.
You must also provide parameters for all enabled options before calling this
function. For example, if state saturation is enabled then `setStateLimits()`
must be called beforehand.

Initialization fixes the solver's sparsity pattern; later updates only change
the values of the entries it tracks. `model_sparsity` chooses the tracked
entries of Ad, Bd, and the output matrices C, D: with the default ModelSparsity.InitialNonzeros, the
entries nonzero in the model set at this call, so an entry that may become
nonzero later must be nonzero now (set a representative model before this call
and the actual model after it), and every later model must be zero outside them
(a nonzero outside them is silently dropped; see isWithinSparsityPattern()).
With ModelSparsity.Full, every entry, which costs more per solve when the model
has structural zeros. The condensed formulation supports only
ModelSparsity.InitialNonzeros for now.

Args:
    solver_settings: OSQP solver settings. Defaults to recommended settings.
    model_sparsity: Which entries of Ad, Bd, C, and D the solver tracks.

Returns:
    success: True if initialization succeeds, false otherwise.

Raises:
    RuntimeError: If a setter the solver or the options require has not been
        called.
    ValueError: For ModelSparsity.Full with the condensed formulation.
           )doc",
           py::arg("solver_settings") =
               ampc::OSQPSolver::getRecommendedSettings(),
           py::arg("model_sparsity") = ampc::ModelSparsity::InitialNonzeros);
  base.def("initializeSolver",
           static_cast<bool (ampc::MPC::*)(const ampc::DAQPSettings&,
                                           ampc::ModelSparsity)>(
               &ampc::MPC::initializeSolver),
           R"doc(
Initialize with DAQP, a dense active-set solver, instead of OSQP. The setup it
needs and what initialization fixes are as for the OSQP overload. DAQP solves
the condensed formulation only.

Args:
    solver_settings: DAQP solver settings.
    model_sparsity: Which entries of Ad, Bd, C, and D the solver tracks.

Returns:
    success: True if initialization succeeds, false otherwise.

Raises:
    RuntimeError: If the library was built without DAQP (see hasDAQP()), or if
        a setter the solver or the options require has not been called.
    ValueError: For the sparse formulation, or for ModelSparsity.Full.
           )doc",
           py::arg("solver_settings"),
           py::arg("model_sparsity") = ampc::ModelSparsity::InitialNonzeros);

  base.def("solve", &ampc::MPC::solve,
           R"doc(
Solve optimization problem for the given initial state.

Must have previously called initializeSolver() prior to calling this. Call
getNextInput(), getInputControlPoints(), getInputTrajectory(), or
getPredictedStateTrajectory() after calling this function to access the results.

The setters only store their values, so solve() first applies every change since
the last solve() or prepare() to the QP (rebuilding QP matrices and refactoring
for model or weight changes), then the terms that depend on x0, then runs the
solver.

Args:
    x0: Initial (current) state vector.

Returns:
    solve_status: Result indication. Generally expected to be `Success` unless
        the solver has not been initialized, then `NotInitialized`.
        `UpdateFailed` means the solver rejected a data update (often from
        non-finite model or weight values), so the QP was not solved and the
        getters still return the previous solution. The update is retried at
        the next solve, which usually recovers once the values are valid again
        (infinite weights can leave OSQP unable to recover). After
        `PrimalInfeasible`, `DualInfeasible`, or `OtherFailure` the solver has
        no solution, and the solution getters (getNextInput(),
        getInputControlPoints(), getInputTrajectory(),
        getPredictedStateTrajectory(), and getDualSolution()) return NaN.
        After `MaxIterReached` or `TimeLimitReached` they return the solver's
        last iterate, which may violate the constraints. Verify your problem
        setup and consult the solver's documentation for any other value.

The GIL is released while solving, so other Python threads can run (e.g.
solving several independent MPC objects in parallel threads). Do not modify x0
or this MPC object from another thread during the call.

Raises:
    ValueError: If x0 does not have size state_dim.
           )doc",
           py::arg("x0"), py::call_guard<py::gil_scoped_release>());

  base.def("prepare", &ampc::MPC::prepare,
           R"doc(
Optional: apply every pending change that does not depend on the initial state,
so the next solve() only does the x0-dependent work and the solver iterations.

Setters only store their values; the QP work happens in solve(). For changes of
the model matrices or the weights, that work (rebuilding QP matrices and
refactoring) is most of the cost of a solve. Calling prepare() after these
setters and before the next state measurement (e.g. right after applying the
previous input) moves that work out of the time between measurement and input.
Calling it is never required: solve() applies anything still pending. It saves
little when only the model offset, references, limits, or the previous input
changed (they only update QP vectors), and has nothing to do when nothing
changed (e.g. a time-invariant model with fixed weights).

Its duration is added to the `prepare_time` that the next solve() reports in
getSolveInfo(). The GIL is released during the call.

Returns:
    status: `Success` if the pending changes were applied, `NotInitialized`
        before initializeSolver(), or `UpdateFailed` if the solver rejected a
        data update (the update stays pending, so the next solve() retries it and
        reports `UpdateFailed` again while the data is invalid).
           )doc",
           py::call_guard<py::gil_scoped_release>());

  base.def(
      "getNextInput",
      [](ampc::MPC& self, Eigen::Ref<Eigen::VectorXd> u0) {
        requireSolverInitialized(self, "getNextInput");
        self.getNextInput(u0);
        return u0;
      },
      R"doc(
Get the next input to apply (initial input from optimized trajectory) from the
previous solve.

Args:
    u0: Result will be stored here (equivalent to return value).

Returns:
    u0: Initial input from optimized trajectory (next to apply).

Raises:
    RuntimeError: If the solver has not been initialized.
    ValueError: If u0 has the wrong size.
      )doc",
      py::arg("u0"));
  base.def(
      "getNextInput",
      [](ampc::MPC& self) {
        requireSolverInitialized(self, "getNextInput");
        Eigen::VectorXd u0{self.getInputDim()};
        self.getNextInput(u0);
        return u0;
      },
      R"doc(
Get the next input to apply (initial input from optimized trajectory) from the
previous solve.

returns:
    u0: Initial input from optimized trajectory (next to apply).

Raises:
    RuntimeError: If the solver has not been initialized.
      )doc");

  base.def(
      "getInputControlPoints",
      [](ampc::MPC& self, py::array control_points) {
        requireSolverInitialized(self, "getInputControlPoints");
        self.getInputControlPoints(stackedOutput(
            control_points, self.getNumControlPoints(), self.getInputDim(),
            "getInputControlPoints", "control_points"));
        return control_points;
      },
      R"doc(
Get the control points that parameterize the input trajectory from the previous
solve, writing them into control_points.

Args:
    control_points: Writable C-contiguous float64 array of shape
        (num_control_points, input_dim) or (num_control_points * input_dim,),
        e.g. preallocated once outside the control loop.

Returns:
    control_points: The same array, row j holding control point j.

Raises:
    RuntimeError: If the solver has not been initialized.
    ValueError: If control_points has the wrong shape, dtype, or layout.
      )doc",
      py::arg("control_points"));
  base.def(
      "getInputControlPoints",
      [](ampc::MPC& self) {
        requireSolverInitialized(self, "getInputControlPoints");
        auto control_points{
            stepRows(self.getNumControlPoints(), self.getInputDim())};
        self.getInputControlPoints(stackedView(control_points));
        return control_points;
      },
      R"doc(
Get the control points that parameterize the input trajectory from the previous
solve.

Returns:
    control_points: (num_control_points, input_dim) array, row j holding
        control point j.

Raises:
    RuntimeError: If the solver has not been initialized.
      )doc");

  base.def(
      "getInputTrajectory",
      [](ampc::MPC& self, py::array u_traj) {
        requireSolverInitialized(self, "getInputTrajectory");
        self.getInputTrajectory(stackedOutput(u_traj, self.getHorizonSteps(),
                                              self.getInputDim(),
                                              "getInputTrajectory", "u_traj"));
        return u_traj;
      },
      R"doc(
Get the full input trajectory from the previous solve, writing it into u_traj.

Args:
    u_traj: Writable C-contiguous float64 array of shape
        (horizon_steps, input_dim) or (horizon_steps * input_dim,).

Returns:
    u_traj: The same array, row k holding u_k.

Raises:
    RuntimeError: If the solver has not been initialized.
    ValueError: If u_traj has the wrong shape, dtype, or layout.
      )doc",
      py::arg("u_traj"));
  base.def(
      "getInputTrajectory",
      [](ampc::MPC& self) {
        requireSolverInitialized(self, "getInputTrajectory");
        auto u_traj{stepRows(self.getHorizonSteps(), self.getInputDim())};
        self.getInputTrajectory(stackedView(u_traj));
        return u_traj;
      },
      R"doc(
Get the full input trajectory from the previous solve.

Returns:
    u_traj: (horizon_steps, input_dim) array, row k holding u_k.

Raises:
    RuntimeError: If the solver has not been initialized.
      )doc");

  base.def(
      "getPredictedStateTrajectory",
      [](ampc::MPC& self, py::array x_traj) {
        requireSolverInitialized(self, "getPredictedStateTrajectory");
        self.getPredictedStateTrajectory(
            stackedOutput(x_traj, self.getHorizonSteps(), self.getStateDim(),
                          "getPredictedStateTrajectory", "x_traj"));
        return x_traj;
      },
      R"doc(
Get the predicted state trajectory x_1, ..., x_T from the previous solve,
writing it into x_traj.

Args:
    x_traj: Writable C-contiguous float64 array of shape
        (horizon_steps, state_dim) or (horizon_steps * state_dim,).

Returns:
    x_traj: The same array, row k holding x_{k+1}.

Raises:
    RuntimeError: If the solver has not been initialized.
    ValueError: If x_traj has the wrong shape, dtype, or layout.
      )doc",
      py::arg("x_traj"));
  base.def(
      "getPredictedStateTrajectory",
      [](ampc::MPC& self) {
        requireSolverInitialized(self, "getPredictedStateTrajectory");
        auto x_traj{stepRows(self.getHorizonSteps(), self.getStateDim())};
        self.getPredictedStateTrajectory(stackedView(x_traj));
        return x_traj;
      },
      R"doc(
Get the predicted state trajectory x_1, ..., x_T from the previous solve.

Returns:
    x_traj: (horizon_steps, state_dim) array, row k holding x_{k+1}.

Raises:
    RuntimeError: If the solver has not been initialized.
      )doc");

  base.def(
      "propagateModel",
      [](ampc::MPC& self, const Eigen::Ref<const Eigen::VectorXd>& x,
         const Eigen::Ref<const Eigen::VectorXd>& u,
         Eigen::Ref<Eigen::VectorXd> x_next) {
        self.propagateModel(x, u, x_next);
        return x_next;
      },
      R"doc(
Propagate the internal discrete-time model for one step.

Model must be set prior to calling this method. With a time-varying model or
offset, it uses step 0's model; propagateModel(k, x, u) propagates another
step's.

Args:
    x: Current state vector.
    u: Current input vector.
    x_next (out): Resulting next state vector (equivalent to return value).

Returns:
    x_next : Resulting next state vector.
      )doc",
      py::arg("x"), py::arg("u"), py::arg("x_next"));
  base.def(
      "propagateModel",
      [](ampc::MPC& self, const Eigen::Ref<const Eigen::VectorXd>& x,
         const Eigen::Ref<const Eigen::VectorXd>& u) {
        Eigen::VectorXd x_next{self.getStateDim()};
        self.propagateModel(x, u, x_next);
        return x_next;
      },
      R"doc(
Propagate the internal discrete-time model for one step.

Model must be set prior to calling this method. With a time-varying model or
offset, it uses step 0's model; propagateModel(k, x, u) propagates another
step's.

Args:
    x: Current state vector.
    u: Current input vector.

Returns:
    x_next : Resulting next state vector.
      )doc",
      py::arg("x"), py::arg("u"));

  base.def("setModelDiscrete",
           py::overload_cast<CMatRef, CMatRef, CVecRef>(
               &ampc::MPC::setModelDiscrete),
           R"doc(
Set the internal discrete-time model directly from a discrete model. The model
being `x_next = Ax + Bu + w`.

With a time-varying model or offset (Options.model), this sets the same model at
every horizon step.

Args:
    Ad: Discrete-time state matrix A.
    Bd: Discrete-time input matrix B.
    wd: Discrete-time model offset w.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("Ad"), py::arg("Bd"), py::arg("wd"));
  base.def("setModelContinuous2Discrete",
           py::overload_cast<CMatRef, CMatRef, CVecRef, double, double>(
               &ampc::MPC::setModelContinuous2Discrete),
           R"doc(
Set the internal discrete-time model from a continuous-time model, which will be
discretized. The model being `x_next = Ax + Bu + w`.

The discretization assumes the input u is constant over the time step (true for
discrete controllers like MPC) and uses a matrix exponential, which is an exact
discretization (theoretically).

The discretization runs inside this setter, so its cost is not part of solve()
or prepare() (time it as part of your control loop). The QP matrices are rebuilt
in the next prepare() or solve(). When only the offset changes,
setModelOffsetContinuous2Discrete() is much cheaper. With a time-varying model
or offset (Options.model), this sets the same model at every horizon step.

The matrix exponential is computed with scaling and squaring: the step is halved
`s` times until `||A*h||_1 <= 0.5` (with `h = dt / 2^s`), a Taylor series is
evaluated at `h`, and the result is squared `s` times to recover `dt`. When
`||A*dt||_1 <= 0.5` no squaring is needed. The Taylor series stops once the bound
on the next term, `||A*h||_1^i / i!`, is smaller than `tol`.

Args:
    Ac: Continuous-time state matrix A.
    Bc: Continuous-time input matrix B.
    wc: Continuous-time model offset w.
    dt (seconds): Discretization time step (positive). This usually matches the
        control rate, and the input is held constant for this duration.
    tol: Truncation tolerance for the Taylor series (positive). The actual error
        in the discrete model is typically two to three orders of magnitude
        smaller than `tol`. The default gives results close to machine
        precision. Larger values (e.g., 1e-6) save a few matrix products, which
        can help when the affine approximation is updated every time step.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("Ac"), py::arg("Bc"), py::arg("wc"), py::arg("dt"),
           py::arg("tol") = 1e-10);

  base.def("setModelOffsetDiscrete",
           py::overload_cast<CVecRef>(&ampc::MPC::setModelOffsetDiscrete),
           R"doc(
Set only the model offset wd of the discrete-time model x_next = Ad x + Bd u +
wd, keeping Ad and Bd.

Much cheaper than setModelDiscrete(): the offset only enters vectors of the QP,
so the next solve() does not rebuild the QP matrices and the solver does not
refactor. Use it when only the offset changes between solves, e.g. a disturbance
estimate for offset-free tracking or a measured exogenous input. With a
time-varying model or offset (Options.model), this sets the same offset at every
horizon step.

Args:
    wd: Discrete-time model offset.

Raises:
    ValueError: If wd does not have size state_dim.
    RuntimeError: If the model has not been set.
           )doc",
           py::arg("wd"));

  base.def(
      "setModelOffsetContinuous2Discrete",
      py::overload_cast<CVecRef>(&ampc::MPC::setModelOffsetContinuous2Discrete),
      R"doc(
Set only the model offset from a continuous-time offset wc, discretized with the
state matrix and time step of the last setModelContinuous2Discrete() call
(wd = G wc, see Discretizer).

Costs one matrix-vector product (no matrix exponential), and like
setModelOffsetDiscrete() does not cause a QP matrix rebuild.

Args:
    wc: Continuous-time model offset.

With ModelVariation.TimeVaryingOffset, this sets the same offset at every
horizon step.

Raises:
    ValueError: If wc does not have size state_dim.
    RuntimeError: If the model was not last set with
        setModelContinuous2Discrete(), or with ModelVariation.TimeVarying (each
        step has its own discretization).
           )doc",
      py::arg("wc"));

  base.def(
      "propagateModel",
      [](ampc::MPC& self, const int k, CVecRef x, CVecRef u) {
        Eigen::VectorXd x_next{self.getStateDim()};
        self.propagateModel(k, x, u, x_next);
        return x_next;
      },
      R"doc(
Propagate the model of horizon step k for one step,
x_next = A_k x + B_k u + w_k (the shared model with a time-invariant model or
offset).

Model must be set prior to calling this method.

Args:
    k: Horizon step (0 <= k < horizon_steps).
    x: State at step k.
    u: Input at step k.

Returns:
    x_next : State at step k + 1.

Raises:
    ValueError: If k is out of range or a size is wrong.
    RuntimeError: If the model has not been set.
      )doc",
      py::arg("k"), py::arg("x"), py::arg("u"));

  base.def(
      "getModelDiscrete",
      [](const ampc::MPC& self, const int k) {
        const int n{self.getStateDim()};
        Eigen::MatrixXd Ad{n, n};
        Eigen::MatrixXd Bd{n, self.getInputDim()};
        Eigen::VectorXd wd{n};
        self.getModelDiscrete(k, Ad, Bd, wd);
        return py::make_tuple(Ad, Bd, wd);
      },
      R"doc(
Get the discrete model of horizon step k, x_{k+1} = A_k x_k + B_k u_k + w_k, as
last set (the shared model with a time-invariant model or offset; zero before
any model setter).

Args:
    k: Horizon step (0 <= k < horizon_steps).

Returns:
    (Ad, Bd, wd): A_k, B_k, and w_k.

Raises:
    ValueError: If k is out of range.
      )doc",
      py::arg("k"));

  base.def(
      "emptyModel",
      [](const ampc::MPC& self) {
        const py::ssize_t n{self.getStateDim()}, m{self.getInputDim()},
            T{self.getHorizonSteps()};
        const ampc::ModelVariation model{self.getOptions().model};
        const py::ssize_t matrix_steps{
            model == ampc::ModelVariation::TimeVarying ? T : 1};
        const py::array_t<double> w{model == ampc::ModelVariation::TimeInvariant
                                        ? zeros({n}, {1})
                                        : zeros({T, n}, {n, 1})};
        return py::make_tuple(modelMatrices(matrix_steps, n, n),
                              modelMatrices(matrix_steps, n, m), w);
      },
      R"doc(
Allocate zero-filled model arrays (unlike numpy.empty) shaped for this MPC's
Options.model, in the memory layouts the model setters use without a copy.
Allocate them once and write each new model into them in place (e.g. the
entries of A, or A[k] = A_k for step k of a trajectory), not by rebinding
A = A_new, which replaces the array; entries you never write stay zero, e.g.
the structural zeros of a Jacobian. Any other array still works, but matrices
are then copied on every call. Copying a new single model into these arrays
costs about as much as that copy, so pass new single-model arrays directly; a
trajectory gains either way, since filling its steps here replaces the copy of
the whole trajectory the setter would otherwise make.

The shapes follow the model the MPC stores:

- ModelVariation.TimeInvariant: A (n, n), B (n, m), w (n,), for
  setModelDiscrete(A, B, w) or setModelContinuous2Discrete(A, B, w, dt).
- ModelVariation.TimeVaryingOffset: A (n, n), B (n, m), w (T, n), for
  setModelDiscrete(A, B, w[0]) and setModelOffsetTrajectoryDiscrete(w).
- ModelVariation.TimeVarying: A (T, n, n), B (T, n, m), w (T, n), for
  setModelTrajectoryDiscrete(A, B, w) or the per-step
  setModelDiscrete(k, A[k], B[k], w[k]) (and their continuous versions).

Each matrix (A, B, or a step A[k], B[k]) is Fortran-ordered; the (T, n, n)
arrays keep each step contiguous, as the MPC stores them.

Returns:
    (A, B, w): The zero-filled arrays.
      )doc");

  base.def("setModelDiscrete",
           py::overload_cast<int, CMatRef, CMatRef, CVecRef>(
               &ampc::MPC::setModelDiscrete),
           R"doc(
Set the discrete model of horizon step k, x_{k+1} = A_k x_k + B_k u_k + w_k
(ModelVariation.TimeVarying).

Changing the model of any step rebuilds the QP matrices (and refactors) in the
next prepare() or solve(), as for a time-invariant model.

Args:
    k: Horizon step (0 <= k < horizon_steps).
    Ad: Discrete-time state matrix A_k (state_dim x state_dim).
    Bd: Discrete-time input matrix B_k (state_dim x input_dim).
    wd: Discrete-time model offset w_k (state_dim).

Raises:
    ValueError: If k is out of range or a size is wrong.
    RuntimeError: Unless Options.model is ModelVariation.TimeVarying.
           )doc",
           py::arg("k"), py::arg("Ad"), py::arg("Bd"), py::arg("wd"));

  base.def("setModelContinuous2Discrete",
           py::overload_cast<int, CMatRef, CMatRef, CVecRef, double, double>(
               &ampc::MPC::setModelContinuous2Discrete),
           R"doc(
Set the model of horizon step k from a continuous-time model, discretized as in
setModelContinuous2Discrete(Ac, Bc, wc, dt) (ModelVariation.TimeVarying).

Args:
    k: Horizon step (0 <= k < horizon_steps).
    Ac: Continuous-time state matrix (state_dim x state_dim).
    Bc: Continuous-time input matrix (state_dim x input_dim).
    wc: Continuous-time model offset (state_dim).
    dt (seconds): Discretization time step (positive).
    tol: Truncation tolerance for the Taylor series (positive).

Raises:
    ValueError: If k is out of range or an argument is invalid.
    RuntimeError: Unless Options.model is ModelVariation.TimeVarying.
           )doc",
           py::arg("k"), py::arg("Ac"), py::arg("Bc"), py::arg("wc"),
           py::arg("dt"), py::arg("tol") = 1e-10);

  base.def("setModelOffsetDiscrete",
           py::overload_cast<int, CVecRef>(&ampc::MPC::setModelOffsetDiscrete),
           R"doc(
Set the discrete model offset w_k of horizon step k, keeping the model matrices
(ModelVariation.TimeVaryingOffset or TimeVarying). Only updates QP vectors, as
setModelOffsetDiscrete(wd).

Args:
    k: Horizon step (0 <= k < horizon_steps).
    wd: Discrete-time model offset w_k (state_dim).

Raises:
    ValueError: If k is out of range or wd has the wrong size.
    RuntimeError: With ModelVariation.TimeInvariant, or if the model has not
        been set.
           )doc",
           py::arg("k"), py::arg("wd"));

  base.def("setModelOffsetContinuous2Discrete",
           py::overload_cast<int, CVecRef>(
               &ampc::MPC::setModelOffsetContinuous2Discrete),
           R"doc(
Set the model offset w_k of horizon step k from a continuous-time offset,
discretized with the state matrix and time step of the last
setModelContinuous2Discrete() call (ModelVariation.TimeVaryingOffset, whose A
and B are shared by every step).

Args:
    k: Horizon step (0 <= k < horizon_steps).
    wc: Continuous-time model offset (state_dim).

Raises:
    ValueError: If k is out of range or wc has the wrong size.
    RuntimeError: Unless Options.model is ModelVariation.TimeVaryingOffset, or
        if the model was not last set with setModelContinuous2Discrete().
           )doc",
           py::arg("k"), py::arg("wc"));

  base.def(
      "setModelTrajectoryDiscrete",
      [](ampc::MPC& self, StepArray Ad_traj, StepArray Bd_traj,
         StepArray wd_traj) {
        const char* func{"setModelTrajectoryDiscrete"};
        const int n{self.getStateDim()}, m{self.getInputDim()},
            T{self.getHorizonSteps()};
        const StepStack A{Ad_traj, T, n, n, false, func, "Ad_traj"};
        const StepStack B{Bd_traj, T, n, m, false, func, "Bd_traj"};
        const StepStack w{wd_traj, T, n, 1, true, func, "wd_traj"};
        self.setModelTrajectoryDiscrete(A.matrix(), B.matrix(), w.matrix());
      },
      R"doc(
Set the discrete model of every horizon step (ModelVariation.TimeVarying), with
step k at index k: Ad_traj[k] is A_k.

Allocate the arrays once with emptyModel(), in the layout this setter uses
without a copy, and fill them in place each update (Ad_traj[k] = ...); other
arrays, such as numpy.empty((T, n, n)) or a list of arrays, also work but are
copied on every call.

Args:
    Ad_traj: A_0, ..., A_{T-1} (T x state_dim x state_dim).
    Bd_traj: B_0, ..., B_{T-1} (T x state_dim x input_dim).
    wd_traj: w_0, ..., w_{T-1} (T x state_dim), or flat (T * state_dim) as
        in C++.

Raises:
    ValueError: If a shape is wrong.
    RuntimeError: Unless Options.model is ModelVariation.TimeVarying.
      )doc",
      py::arg("Ad_traj"), py::arg("Bd_traj"), py::arg("wd_traj"));

  base.def(
      "setModelTrajectoryContinuous2Discrete",
      [](ampc::MPC& self, StepArray Ac_traj, StepArray Bc_traj,
         StepArray wc_traj, const double dt, const double tol) {
        const char* func{"setModelTrajectoryContinuous2Discrete"};
        const int n{self.getStateDim()}, m{self.getInputDim()},
            T{self.getHorizonSteps()};
        const StepStack A{Ac_traj, T, n, n, false, func, "Ac_traj"};
        const StepStack B{Bc_traj, T, n, m, false, func, "Bc_traj"};
        const StepStack w{wc_traj, T, n, 1, true, func, "wc_traj"};
        self.setModelTrajectoryContinuous2Discrete(A.matrix(), B.matrix(),
                                                   w.matrix(), dt, tol);
      },
      R"doc(
Set the model of every horizon step from continuous-time models, each
discretized as in setModelContinuous2Discrete() with the same time step
(ModelVariation.TimeVarying), with step k at index k: Ac_traj[k] is step k's
state matrix. Computes one matrix exponential per step.

Args:
    Ac_traj: Continuous-time state matrices (T x state_dim x state_dim).
    Bc_traj: Continuous-time input matrices (T x state_dim x input_dim).
    wc_traj: Continuous-time offsets (T x state_dim), or flat
        (T * state_dim).
    dt (seconds): Discretization time step (positive).
    tol: Truncation tolerance for the Taylor series (positive).

Raises:
    ValueError: If a shape or argument is invalid (the steps before the
        invalid one may already be set).
    RuntimeError: Unless Options.model is ModelVariation.TimeVarying.
      )doc",
      py::arg("Ac_traj"), py::arg("Bc_traj"), py::arg("wc_traj"), py::arg("dt"),
      py::arg("tol") = 1e-10);

  base.def(
      "setModelOffsetTrajectoryDiscrete",
      [](ampc::MPC& self, StepArray wd_traj) {
        const StepStack w{wd_traj,
                          self.getHorizonSteps(),
                          self.getStateDim(),
                          1,
                          true,
                          "setModelOffsetTrajectoryDiscrete",
                          "wd_traj"};
        self.setModelOffsetTrajectoryDiscrete(w.matrix());
      },
      R"doc(
Set the discrete model offset of every horizon step, keeping the model matrices
(ModelVariation.TimeVaryingOffset or TimeVarying). Only updates QP vectors, as
setModelOffsetDiscrete().

Args:
    wd_traj: w_0, ..., w_{T-1} (T x state_dim), wd_traj[k] is w_k, or flat
        (T * state_dim) as in C++.

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: With ModelVariation.TimeInvariant, or if the model has not
        been set.
      )doc",
      py::arg("wd_traj"));

  base.def(
      "setModelOffsetTrajectoryContinuous2Discrete",
      [](ampc::MPC& self, StepArray wc_traj) {
        const StepStack w{wc_traj,
                          self.getHorizonSteps(),
                          self.getStateDim(),
                          1,
                          true,
                          "setModelOffsetTrajectoryContinuous2Discrete",
                          "wc_traj"};
        self.setModelOffsetTrajectoryContinuous2Discrete(w.matrix());
      },
      R"doc(
Set the model offset of every horizon step from continuous-time offsets,
discretized with the state matrix and time step of the last
setModelContinuous2Discrete() call (ModelVariation.TimeVaryingOffset).

Args:
    wc_traj: Continuous-time offsets (T x state_dim), wc_traj[k] is step k's,
        or flat (T * state_dim).

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: Unless Options.model is ModelVariation.TimeVaryingOffset, or
        if the model was not last set with setModelContinuous2Discrete().
      )doc",
      py::arg("wc_traj"));

  base.def("setStateWeights",
           py::overload_cast<const Eigen::Ref<const Eigen::VectorXd>&>(
               &ampc::MPC::setStateWeights),
           R"doc(
Set the state weights Q of the state cost.

The terminal state weight is also set to Q_diag, replacing one set before, so
call setStateWeightsTerminal() after this one for a different terminal weight.
This method can only be called if the states are tracked (`state_output_cost`
is States or StatesAndOutputs); otherwise set only the terminal weight, with
setStateWeightsTerminal().

Args:
    Q_diag: Vector for diagonal of state weight matrix (finite, non-negative).

Raises:
    RuntimeError: If the states are not tracked.
      )doc",
           py::arg("Q_diag"));
  base.def("setStateWeights",
           py::overload_cast<const Eigen::Ref<const Eigen::VectorXd>&,
                             const Eigen::Ref<const Eigen::MatrixXd>&>(
               &ampc::MPC::setStateWeights),
           R"doc(
Set the state weights Q and the terminal state weight Q_f.

Args:
    Q_diag: Vector for diagonal of state weight matrix (finite, non-negative).
    Qf: Terminal state weight, its diagonal or the full matrix (see
        setStateWeightsTerminal()).

Raises:
    RuntimeError: If the states are not tracked.
      )doc",
           py::arg("Q_diag"), py::arg("Qf"));

  base.def("setStateWeightsTerminal", &ampc::MPC::setStateWeightsTerminal,
           R"doc(
Set only the terminal state weight Q_f; the stage weights Q are unchanged.

The terminal cost is (x_ref,T - x_T)^T Q_f (x_ref,T - x_T). It replaces the
stage state cost at k = T and exists for every `state_output_cost` (Q_f defaults
to the identity when the states are tracked and to zero otherwise). Unlike Q and
R, Q_f may be dense, since its off-diagonal terms enter only the last step. A
common dense choice is the solution of the discrete algebraic Riccati equation
(see solveDARE()), the cost-to-go of the unconstrained infinite-horizon
controller after the horizon. That cost-to-go already includes the stage cost
at k = T, so with tracked outputs set the terminal output weight to zero
(setOutputWeightsTerminal()), or the last step is counted twice.

A dense Q_f costs one product with the terminal rows of the prediction matrix
per weight or model update in the condensed formulation, and the entries of
the terminal state block above its diagonal in the sparse formulation. In both,
its off-diagonal entries follow the initial-nonzeros rule of the QP's P (see
initializeSolver()), so set a representative dense Q_f before
initializeSolver() if one will be set later.
Checking a dense Q_f takes an eigenvalue decomposition, so set it when the
operating region changes, not at every solve. A diagonal Q_f, as a vector or a
matrix, is checked without allocating and gives the same QP as its diagonal.

Args:
    Qf: Terminal state weight: its diagonal (size state_dim, finite, non-negative) or
        the full matrix (state_dim x state_dim, positive semidefinite, and
        symmetric up to a relative tolerance of 1e-10; its symmetric part is
        used).

Raises:
    ValueError: If Qf has the wrong shape, is not finite, has a negative
        diagonal entry, or has off-diagonal entries and is not symmetric or not
        positive semidefinite.
      )doc",
           py::arg("Qf"));

  base.def("setInputWeights", &ampc::MPC::setInputWeights,
           R"doc(
Set the input weights R of the input cost.

This method can only be called if `input_cost` is not Off. The same R weights
every control point (InputCostMode.ControlPoints) or every sampled input
(InputCostMode.Trajectory). Defaults to ones.

Args:
    R_diag: Vector for diagonal of input weight matrix (finite, non-negative).
           )doc",
           py::arg("R_diag"));

  base.def("setInputRateWeights", &ampc::MPC::setInputRateWeights,
           R"doc(
Set the weights of the input rate cost, e.g.
sum_k (u_k - u_{k-1})^T R_rate (u_k - u_{k-1}) over the sampled inputs
(InputRateCostMode.Trajectory), where u_{-1} is the previous input (see
setPreviousInput()). Defaults to ones.

This method can only be called if `input_rate_cost` is not Off. With
InputRateCostMode.Trajectory the rate cost acts on the sampled inputs, so it
penalizes the same input change equally for every basis; with ControlPoints it
acts on the knot-scaled control point differences (see InputRateCostMode).

Args:
    R_rate_diag: Diagonal of the input rate weight matrix (size input_dim,
        finite, non-negative).
           )doc",
           py::arg("R_rate_diag"));

  base.def("setReferenceState", &ampc::MPC::setReferenceState,
           R"doc(
Set reference state trajectory as a step command.

Args:
    x_step: Reference state vector to use for entire trajectory.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("x_step"));

  base.def(
      "setReferenceStateTrajectory",
      [](ampc::MPC& self, StepArray x_traj) {
        const StepStack x{x_traj,
                          self.getHorizonSteps(),
                          self.getStateDim(),
                          1,
                          true,
                          "setReferenceStateTrajectory",
                          "x_traj"};
        self.setReferenceStateTrajectory(x.vector());
      },
      R"doc(
Set reference state trajectory.

Args:
    x_traj: Reference states x_ref,1, ..., x_ref,T, as a
        (horizon_steps, state_dim) array with row k holding x_ref,k+1, or
        flat (horizon_steps * state_dim,) as in C++.

Raises:
    ValueError: If the shape is wrong.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
      )doc",
      py::arg("x_traj"));

  base.def("setReferenceStateTerminal", &ampc::MPC::setReferenceStateTerminal,
           R"doc(
Set only the terminal reference state x_ref,T of the terminal state cost,
keeping x_ref,1, ..., x_ref,T-1 (e.g. with untracked states, where only x_ref,T
is used).

Args:
    x_T: Terminal reference state (size state_dim).

Raises:
    ValueError: If x_T has the wrong size.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("x_T"));

  base.def("setReferenceInput", &ampc::MPC::setReferenceInput,
           R"doc(
Set reference input trajectory as a step command: every reference control point
(InputCostMode.ControlPoints) or every reference sampled input
(InputCostMode.Trajectory) is set to this value.

This method can only be called if `input_cost` is not Off. With
InputCostMode.ControlPoints it can not be used with a custom basis
(Parameterization.fromBasis()), whose coefficients do not represent a constant
input; use setReferenceInputControlPoints() or InputCostMode.Trajectory there.

Args:
    u_step: Reference input vector to use for entire trajectory.

Raises:
    RuntimeError: If `input_cost` is Off, or is ControlPoints with a custom
        basis.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("u_step"));

  base.def(
      "setReferenceInputControlPoints",
      [](ampc::MPC& self, StepArray control_points) {
        const StepStack c{control_points,
                          self.getNumControlPoints(),
                          self.getInputDim(),
                          1,
                          true,
                          "setReferenceInputControlPoints",
                          "control_points"};
        self.setReferenceInputControlPoints(c.vector());
      },
      R"doc(
Set reference control points that parameterize the reference input trajectory.

This method can only be called if `input_cost` is InputCostMode.ControlPoints.

Args:
    control_points: Reference input control points, as a
        (num_control_points, input_dim) array with row j holding control
        point j, or flat (num_control_points * input_dim,) as in C++.

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: If `input_cost` is not ControlPoints.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
      )doc",
      py::arg("control_points"));

  base.def(
      "setReferenceInputTrajectory",
      [](ampc::MPC& self, StepArray u_traj) {
        const StepStack u{u_traj,
                          self.getHorizonSteps(),
                          self.getInputDim(),
                          1,
                          true,
                          "setReferenceInputTrajectory",
                          "u_traj"};
        self.setReferenceInputTrajectory(u.vector());
      },
      R"doc(
Set the reference sampled input trajectory for the input cost on the sampled
inputs.

This method can only be called if `input_cost` is InputCostMode.Trajectory. The
reference need not lie in the span of the basis (e.g. a feedforward input from a
model).

Args:
    u_traj: Reference inputs u_ref,0, ..., u_ref,T-1, as a
        (horizon_steps, input_dim) array with row k holding u_ref,k, or flat
        (horizon_steps * input_dim,) as in C++.

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: If `input_cost` is not Trajectory.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
      )doc",
      py::arg("u_traj"));

  base.def("setLinearCostState", &ampc::MPC::setLinearCostState,
           R"doc(
Set a constant linear cost q_x^T x_k on every predicted state x_1, ..., x_T.

This method can only be called if `use_linear_cost` is enabled. A linear cost
pulls in one direction (e.g. to minimize fuel or energy, or to maximize
progress) instead of toward a reference. A direction with only a linear cost
must be bounded by constraints, or the QP is unbounded, and OSQP converges
slowly on such directions, so a small quadratic weight on them helps. It only
changes the cost vector, so it never makes the solver refactor. Defaults to
zero.

Args:
    q_x: Linear cost per state (size state_dim).

Raises:
    RuntimeError: If `use_linear_cost` is False.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("q_x"));
  base.def(
      "setLinearCostStateTrajectory",
      [](ampc::MPC& self, StepArray q_x_traj) {
        const StepStack v{
            q_x_traj, self.getHorizonSteps(),         self.getStateDim(), 1,
            true,     "setLinearCostStateTrajectory", "q_x_traj"};
        self.setLinearCostStateTrajectory(v.vector());
      },
      R"doc(
Set the linear cost sum_k q_x,k^T x_k on the predicted states, one vector per
step (see setLinearCostState()).

Args:
    q_x_traj: q_x,1, ..., q_x,T, as a (horizon_steps, state_dim) array with row k
        holding q_x,k+1, or flat (horizon_steps * state_dim,) as in C++.

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: If `use_linear_cost` is False.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
      )doc",
      py::arg("q_x_traj"));
  base.def("setLinearCostInput", &ampc::MPC::setLinearCostInput,
           R"doc(
Set a constant linear cost q_u^T u_k on every sampled input u_0, ..., u_{T-1}
(see setLinearCostState()).

Args:
    q_u: Linear cost per input (size input_dim).

Raises:
    RuntimeError: If `use_linear_cost` is False.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("q_u"));
  base.def(
      "setLinearCostInputTrajectory",
      [](ampc::MPC& self, StepArray q_u_traj) {
        const StepStack v{
            q_u_traj, self.getHorizonSteps(),         self.getInputDim(), 1,
            true,     "setLinearCostInputTrajectory", "q_u_traj"};
        self.setLinearCostInputTrajectory(v.vector());
      },
      R"doc(
Set the linear cost sum_k q_u,k^T u_k on the sampled inputs, one vector per
step (see setLinearCostState()), e.g. a price forecast.

Args:
    q_u_traj: q_u,0, ..., q_u,T-1, as a (horizon_steps, input_dim) array with row k
        holding q_u,k, or flat (horizon_steps * input_dim,) as in C++.

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: If `use_linear_cost` is False.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
      )doc",
      py::arg("q_u_traj"));
  base.def("setOutputMatrices",
           py::overload_cast<const Eigen::Ref<const Eigen::MatrixXd>&>(
               &ampc::MPC::setOutputMatrices),
           R"doc(
Set the outputs y_k = C x_k of the output cost (D = 0 with
`use_output_feedthrough`).

This method can only be called if the outputs are tracked (`state_output_cost`
is Outputs or StatesAndOutputs), and must be called prior to
`initializeSolver()`. The output cost is
sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k) for k = 0, ..., T-1 plus the
terminal output cost (y_ref,T - y_T)^T diag(W_f) (y_ref,T - y_T) with
y_T = C x_T (no input at T). With StatesAndOutputs it adds to the state cost;
with Outputs it replaces it. x_0 is the measured state, so the k = 0 term only
acts through u_0 (see the overload with D).

Changing C or D rebuilds QP matrices and makes the solver refactor (like a
weight change). C and D are part of the model, so they follow ModelSparsity like
Ad and Bd: with the default ModelSparsity.InitialNonzeros, an entry of C or D
that may become nonzero later must be nonzero when initializeSolver() is called
(set a representative C and D before it, e.g. for Jacobians of a nonlinear
output updated with the model). An output offset, as in an affine approximation
C x + D u + w_y, is tracked by subtracting w_y from the references. With
ModelVariation.TimeVarying, this sets the same C at every horizon step and C_T,
and the same D at every step.

Args:
    C: Output state matrix (num_outputs x state_dim).

Raises:
    RuntimeError: If the outputs are not tracked.
    ValueError: If C has the wrong shape.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("C"));
  base.def("setOutputMatrices",
           py::overload_cast<const Eigen::Ref<const Eigen::MatrixXd>&,
                             const Eigen::Ref<const Eigen::MatrixXd>&>(
               &ampc::MPC::setOutputMatrices),
           R"doc(
Set the outputs y_k = C x_k + D u_k of the output cost (see the overload without
D).

With D, an output can depend on the input directly (e.g. an acceleration or a
force), and the cost includes state-input cross terms and combinations of
inputs, which a change of state coordinates can not give. The terminal output
y_T = C x_T has no input. Requires `use_output_feedthrough`.

Args:
    C: Output state matrix (num_outputs x state_dim).
    D: Output input matrix (num_outputs x input_dim).

Raises:
    RuntimeError: If `use_output_feedthrough` is False.
    ValueError: If C or D has the wrong shape.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("C"), py::arg("D"));
  base.def("setOutputMatrices",
           py::overload_cast<int, CMatRef>(&ampc::MPC::setOutputMatrices),
           R"doc(
Set the output state matrix C_k of horizon step k, with D_k = 0 with
`use_output_feedthrough` (ModelVariation.TimeVarying). k = T sets the terminal
output matrix C_T.

As for the model, with ModelSparsity.InitialNonzeros, set the same
representative C and D at every step before initializeSolver(): the sparse
formulation tracks the union of every step's nonzero entries at every step, but
the condensed formulation only the products at initialization. Changing any step
rebuilds the QP matrices in the next prepare() or solve().

Args:
    k: Horizon step (0 <= k <= horizon_steps).
    C: Output state matrix C_k (num_outputs x state_dim).

Raises:
    ValueError: If k is out of range or C has the wrong shape.
    RuntimeError: If the outputs are not tracked, or unless Options.model is
        ModelVariation.TimeVarying.
           )doc",
           py::arg("k"), py::arg("C"));
  base.def(
      "setOutputMatrices",
      py::overload_cast<int, CMatRef, CMatRef>(&ampc::MPC::setOutputMatrices),
      R"doc(
Set the output matrices C_k and D_k of horizon step k
(ModelVariation.TimeVarying; see the overload without D).

Args:
    k: Horizon step (0 <= k < horizon_steps; the terminal output has no D, so
        set C_T with the overload without D).
    C: Output state matrix C_k (num_outputs x state_dim).
    D: Output input matrix D_k (num_outputs x input_dim).

Raises:
    ValueError: If k is out of range or a shape is wrong.
    RuntimeError: Unless `use_output_feedthrough` is True and Options.model is
        ModelVariation.TimeVarying.
           )doc",
      py::arg("k"), py::arg("C"), py::arg("D"));
  base.def(
      "setOutputMatricesTrajectory",
      [](ampc::MPC& self, StepArray C_traj) {
        const char* func{"setOutputMatricesTrajectory"};
        const int p{self.getOptions().num_outputs}, n{self.getStateDim()},
            T{self.getHorizonSteps()};
        const StepStack C{C_traj, T + 1, p, n, false, func, "C_traj"};
        self.setOutputMatricesTrajectory(C.matrix());
      },
      R"doc(
Set the output state matrix of every horizon step and C_T, with every D_k = 0
with `use_output_feedthrough` (ModelVariation.TimeVarying), with step k at
index k: C_traj[k] is C_k.

Args:
    C_traj: C_0, ..., C_T (T + 1 x num_outputs x state_dim).

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: If the outputs are not tracked, or unless Options.model is
        ModelVariation.TimeVarying.
      )doc",
      py::arg("C_traj"));
  base.def(
      "setOutputMatricesTrajectory",
      [](ampc::MPC& self, StepArray C_traj, StepArray D_traj) {
        const char* func{"setOutputMatricesTrajectory"};
        const int p{self.getOptions().num_outputs}, n{self.getStateDim()},
            m{self.getInputDim()}, T{self.getHorizonSteps()};
        const StepStack C{C_traj, T + 1, p, n, false, func, "C_traj"};
        const StepStack D{D_traj, T, p, m, false, func, "D_traj"};
        self.setOutputMatricesTrajectory(C.matrix(), D.matrix());
      },
      R"doc(
Set the output matrices of every horizon step (ModelVariation.TimeVarying), with
step k at index k: C_traj[k] is C_k and D_traj[k] is D_k.

Args:
    C_traj: C_0, ..., C_T (T + 1 x num_outputs x state_dim).
    D_traj: D_0, ..., D_{T-1} (T x num_outputs x input_dim).

Raises:
    ValueError: If a shape is wrong.
    RuntimeError: Unless `use_output_feedthrough` is True and Options.model is
        ModelVariation.TimeVarying.
      )doc",
      py::arg("C_traj"), py::arg("D_traj"));
  base.def("setOutputWeights", &ampc::MPC::setOutputWeights,
           R"doc(
Set the weights W of the output cost, one per output, and the terminal output
weights W_f to the same values. Defaults to ones.

W_f is replaced, so call setOutputWeightsTerminal() after this one for a
different terminal weight (e.g. zero with a terminal state weight from
solveDARE()). A dense weight W = L L^T needs no special support: use the
outputs L^T C and L^T D with unit weights.

Args:
    W_diag: Diagonal of the output weight matrix (size num_outputs,
        finite, non-negative).

Raises:
    RuntimeError: If the outputs are not tracked.
    ValueError: If W_diag has the wrong size or a negative or non-finite entry.
           )doc",
           py::arg("W_diag"));
  base.def("setOutputWeightsTerminal", &ampc::MPC::setOutputWeightsTerminal,
           R"doc(
Set only the terminal output weights W_f of the terminal output cost
(y_ref,T - y_T)^T diag(W_f) (y_ref,T - y_T), y_T = C_T x_T, which replaces the
stage output cost at k = T. Defaults to the stage weights W.

A larger W_f weights arriving at the reference at the end of the horizon more.
With a terminal state weight from solveDARE(), which already includes the stage
cost at k = T, set W_f to zero.

Args:
    Wf_diag: Diagonal of the terminal output weight matrix (size num_outputs,
        finite, non-negative).

Raises:
    RuntimeError: If the outputs are not tracked.
    ValueError: If Wf_diag has the wrong size or a negative or non-finite entry.
           )doc",
           py::arg("Wf_diag"));
  base.def("setReferenceOutput", &ampc::MPC::setReferenceOutput,
           R"doc(
Set the reference output for every step y_ref,0, ..., y_ref,T.

Args:
    y_step: Reference output (size num_outputs).

Raises:
    RuntimeError: If the outputs are not tracked.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("y_step"));
  base.def(
      "setReferenceOutputTrajectory",
      [](ampc::MPC& self, StepArray y_traj) {
        const StepStack v{y_traj,
                          self.getHorizonSteps() + 1,
                          self.getOptions().num_outputs,
                          1,
                          true,
                          "setReferenceOutputTrajectory",
                          "y_traj"};
        self.setReferenceOutputTrajectory(v.vector());
      },
      R"doc(
Set the reference output trajectory for the output cost.

Args:
    y_traj: Reference outputs y_ref,0, ..., y_ref,T, as a
        (horizon_steps + 1, num_outputs) array with row k holding y_ref,k, or
        flat ((horizon_steps + 1) * num_outputs,) as in C++.

Raises:
    ValueError: If the shape is wrong.
    RuntimeError: If the outputs are not tracked.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
      )doc",
      py::arg("y_traj"));

  base.def("setInputLimits", &ampc::MPC::setInputLimits,
           R"doc(
Set input saturation limits.

This function must be called prior to `initializeSolver()`, but can also be
called after if limits change between solves.

Args:
    u_min: Lower bound on input vector.
    u_max: Upper bound on input vector.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("u_min"), py::arg("u_max"));
  base.def("setStateLimits", &ampc::MPC::setStateLimits,
           R"doc(
Set the state limits.

This function can only be called with state bounds (Options.state_bounds Hard
or Soft). Must be called prior to `initializeSolver()`, but can also be called after if limits
change between solves. The limits have one entry per bounded state
(Options.bounded_states, all states by default); pass `-inf` or `inf` for a side
without a limit.

Args:
    x_min: Lower limits of the bounded states.
    x_max: Upper limits of the bounded states.

Raises:
    RuntimeError: If Options.state_bounds is Off.
    ValueError: If a size is not the number of bounded states or x_min > x_max.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("x_min"), py::arg("x_max"));

  base.def("setStateBoundPenalties", &ampc::MPC::setStateBoundPenalties,
           R"doc(
Set the penalties of the soft state limits: the cost gains
l1^T s + s^T diag(l2) s, where s >= 0 holds one slack per bounded state (shared
over the horizon) that may widen both of its limits.

This function can only be called with StateBoundMode.Soft, and must be called
prior to `initializeSolver()`. The L1 penalty is exact: when it exceeds
the limit's Lagrange multiplier, the limits are only violated when they can not
be met. The L2 penalty alone always allows a small violation; with the L1
penalty it does not change the solution while the limits can be met. OSQP
converges much faster with an L2 penalty on the scale of the state weights or
larger (with a tiny one, soft limits can take 10 to 30 times the iterations of
hard limits), and slower with a very large L1 penalty. There is no default: a
large enough L1 penalty depends on the problem.

Args:
    l1: Linear penalties, one per bounded state (finite, non-negative).
    l2: Quadratic penalties, one per bounded state (finite, non-negative).

Raises:
    RuntimeError: If Options.state_bounds is not Soft.
    ValueError: If a size is not the number of bounded states or a penalty is
        negative or not finite.
           )doc",
           py::arg("l1"), py::arg("l2"));
  base.def("setGeneralConstraintsHard", &ampc::MPC::setGeneralConstraintsHard,
           R"doc(
Set the hard general linear constraints h_min <= Hx x_k + Hu u_k <= h_max,
applied at every step k = 0, ..., T-1.

This function can only be called with hard general constraints
(`num_general_constraints_hard` positive). Must be called prior to
`initializeSolver()`, but can also be called after if the constraints change
between solves. x_0 is the measured state passed to solve(), so the k = 0
constraints act on u_0 given x_0; a constraint without an input part (a zero row
of Hu) is not applied at k = 0, since it could not change u_0, so like the state
limits it does not constrain x_0. The predicted states x_1, ..., x_{T-1} are
paired with the inputs u_1, ..., u_{T-1}; constrain the final state x_T with
setTerminalConstraintsHard(). Pass `-inf` or `inf` for a side without a bound.
Hard constraints make the QP infeasible when they can not be met;
setGeneralConstraintsSoft() sets constraints that may be violated at a cost
instead.

Changing Hx or Hu rebuilds QP matrices and makes the solver refactor (like a
model change), while changing only the bounds updates QP vectors: Hx and Hu
count as changed only when a value differs from the stored one. With the
condensed formulation, as with the model, an entry of Hx or Hu that may become
nonzero later must be nonzero when initializeSolver() is called, since that
fixes the solver's sparsity pattern; the sparse formulation keeps every entry of
Hx and Hu in its pattern.

Args:
    Hx: State matrix (p x state_dim, p = num_general_constraints_hard).
    Hu: Input matrix (p x input_dim).
    h_min: Lower bounds (size p).
    h_max: Upper bounds (size p).

Raises:
    RuntimeError: If `num_general_constraints_hard` is zero.
    ValueError: If a shape is wrong or h_min > h_max.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("Hx"), py::arg("Hu"), py::arg("h_min"), py::arg("h_max"));
  base.def("setGeneralConstraintsSoft", &ampc::MPC::setGeneralConstraintsSoft,
           R"doc(
Set the soft general linear constraints h_min <= Hx x_k + Hu u_k <= h_max,
applied at every step k = 0, ..., T-1.

This function can only be called with soft general constraints
(`num_general_constraints_soft` positive). Constraint i has a slack s_i >= 0,
shared over the horizon, that may widen both of its bounds,
h_min,i - s_i <= (Hx x_k + Hu u_k)_i <= h_max,i + s_i, at the cost set with
setGeneralConstraintPenalties(), so the QP stays feasible when the constraints
can not be met. Otherwise the constraints are applied and updated as in
setGeneralConstraintsHard().

Args:
    Hx: State matrix (p x state_dim, p = num_general_constraints_soft).
    Hu: Input matrix (p x input_dim).
    h_min: Lower bounds (size p).
    h_max: Upper bounds (size p).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
    ValueError: If a shape is wrong or h_min > h_max.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("Hx"), py::arg("Hu"), py::arg("h_min"), py::arg("h_max"));
  base.def("setTerminalConstraintsHard", &ampc::MPC::setTerminalConstraintsHard,
           R"doc(
Set the hard terminal constraints hf_min <= Hf x_T <= hf_max on the final
predicted state.

This function can only be called with hard terminal constraints
(`num_terminal_constraints_hard` positive). Must be called prior to
`initializeSolver()`, but can also be called after if the constraints change
between solves. Pass `-inf` or `inf` for a side without a bound. As with
setGeneralConstraintsHard(), changing Hf rebuilds QP matrices and makes the
solver refactor, changing only the bounds updates QP vectors, and with the
condensed formulation an entry of Hf that may become nonzero later must be
nonzero when initializeSolver() is called (the sparse formulation keeps every
entry of Hf in its pattern).

Args:
    Hf: State matrix (p x state_dim, p = num_terminal_constraints_hard).
    hf_min: Lower bounds (size p).
    hf_max: Upper bounds (size p).

Raises:
    RuntimeError: If `num_terminal_constraints_hard` is zero.
    ValueError: If a shape is wrong or hf_min > hf_max.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("Hf"), py::arg("hf_min"), py::arg("hf_max"));
  base.def("setTerminalConstraintsSoft", &ampc::MPC::setTerminalConstraintsSoft,
           R"doc(
Set the soft terminal constraints hf_min <= Hf x_T <= hf_max on the final
predicted state.

This function can only be called with soft terminal constraints
(`num_terminal_constraints_soft` positive). Constraint i has a slack s_i >= 0
that may widen both of its bounds, hf_min,i - s_i <= (Hf x_T)_i <= hf_max,i + s_i,
at the cost set with setTerminalConstraintPenalties(). Otherwise the constraints
are applied and updated as in setTerminalConstraintsHard().

Args:
    Hf: State matrix (p x state_dim, p = num_terminal_constraints_soft).
    hf_min: Lower bounds (size p).
    hf_max: Upper bounds (size p).

Raises:
    RuntimeError: If `num_terminal_constraints_soft` is zero.
    ValueError: If a shape is wrong or hf_min > hf_max.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("Hf"), py::arg("hf_min"), py::arg("hf_max"));
  base.def("setGeneralConstraintPenalties",
           &ampc::MPC::setGeneralConstraintPenalties,
           R"doc(
Set the penalties of the soft general constraints: the cost gains
l1^T s + s^T diag(l2) s, where s >= 0 holds one slack per soft constraint
(shared over the horizon) that may widen both of its bounds.

This function can only be called with soft general constraints
(`num_general_constraints_soft` positive), and must be called prior to
`initializeSolver()`. Entry i is the penalty of row i of
setGeneralConstraintsSoft(). The penalties act as for the soft state limits
(see setStateBoundPenalties()): a large enough L1 penalty keeps the constraints
exact while they can be met, and an L2 penalty on the scale of the state weights
or larger helps OSQP converge.

Args:
    l1: Linear penalties, one per soft constraint (finite, non-negative).
    l2: Quadratic penalties, one per soft constraint (finite, non-negative).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
    ValueError: If a size is not `num_general_constraints_soft` or a penalty is
        negative or not finite.
           )doc",
           py::arg("l1"), py::arg("l2"));
  base.def("setTerminalConstraintPenalties",
           &ampc::MPC::setTerminalConstraintPenalties,
           R"doc(
Set the penalties of the soft terminal constraints: the cost gains
l1^T s + s^T diag(l2) s, where s >= 0 holds one slack per soft constraint that
may widen both of its bounds.

This function can only be called with soft terminal constraints
(`num_terminal_constraints_soft` positive), and must be called prior to
`initializeSolver()`. Entry i is the penalty of row i of
setTerminalConstraintsSoft(). The penalties act as for the soft state limits (see setStateBoundPenalties()).

Args:
    l1: Linear penalties, one per soft constraint (finite, non-negative).
    l2: Quadratic penalties, one per soft constraint (finite, non-negative).

Raises:
    RuntimeError: If `num_terminal_constraints_soft` is zero.
    ValueError: If a size is not `num_terminal_constraints_soft` or a penalty is
        negative or not finite.
           )doc",
           py::arg("l1"), py::arg("l2"));
  base.def("setSlewRate", &ampc::MPC::setSlewRate,
           R"doc(
Set the slew-rate limits |u_k - u_{k-1}| <= slew_rate for k = 1, ..., T-1, the
largest change of each input from one sample step to the next (units of the
input per sample step, not per second).

The limit means the same in every SlewBoundMode; the mode only decides how it
is enforced (Options.slew_bounds). The change from the previous input,
u_0 - u_prev, has its own limit (setSlewRateInitial()). This function can only
be called if `slew_bounds` is not Off. Must be called prior to
`initializeSolver()`, but can also be called after if limits change between
solves (which only updates QP vectors). Pass `inf` for an input without a
limit.

Args:
    slew_rate: Slew-rate limit per input (size input_dim, non-negative).

Raises:
    RuntimeError: If `slew_bounds` is Off.
    ValueError: If the size is wrong or a value is negative.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("slew_rate"));

  base.def("setSlewRateInitial", &ampc::MPC::setSlewRateInitial,
           R"doc(
Set the initial slew-rate limits |u_0 - u_prev| <= u0_slew, the largest change
of the first sampled input from the previous input (see `setPreviousInput()`).

This function can only be called if `slew_initial_input` is enabled. Must be
called prior to `initializeSolver()`, but can also be called after if limits
change between solves.

Args:
    u0_slew: Initial slew-rate limit per input (size input_dim, non-negative).

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("u0_slew"));

  base.def("setPreviousInput", &ampc::MPC::setPreviousInput,
           R"doc(
Set the previous input, which is used by the `slew_initial_input` constraint
and the input rate cost (`input_rate_cost`). Defaults to zeros, but should be
set prior to first solve if a different value is desired.

This value is automatically set to the next input after each solve that returns
`Success` or `SolvedInaccurate`, so you really only need to call this function
once before the first solve, or after a failed solve (which leaves it unchanged)
if you apply an input other than the stored one.

This function can only be called if `slew_initial_input` is enabled or
`input_rate_cost` is not Off.

Args:
    u_prev: Previous input vector.

Note:
    The QP is updated in the next prepare() or solve(), which report update
    failures.
           )doc",
           py::arg("u_prev"));

  base.def("getQPCostMatrix", &ampc::MPC::getQPCostMatrix,
           py::return_value_policy::copy,
           R"doc(
Get a copy of the QP cost matrix P (the Hessian of the QP objective), for
analysis and debugging.

Reflects the matrix used by the last solve() or prepare(): setters do not change
it, and model or weight changes are applied by the next prepare() or solve().

The sparse formulation stores P in sparse form, so each call also builds the
dense matrix; not intended for the control loop.

The solver reads only the upper triangle. For the condensed formulation this is
the stored P, built by matrix products and so symmetric only up to round-off;
for the sparse formulation the lower triangle is mirrored from the upper one,
so it is exactly symmetric.
getQP() returns an exactly symmetric P for both.

Returns:
    P (matrix): Copy of the full QP cost matrix.
           )doc");

  base.def("getQP", &ampc::MPC::getQP,
           R"doc(
Analysis aid: get the QP as last written by solve(), prepare(), or assembleQP(),
for analysis, debugging, or handing to another solver.

Setters do not change it; to get the QP for the current settings and a given
initial state without solving, use assembleQP(). Copies the QP, so not intended
for the control loop.

Returns:
    qp (QuadraticProgram): The QP; reading its P or A needs SciPy.
           )doc");

  base.def("assembleQP", &ampc::MPC::assembleQP,
           R"doc(
Analysis aid: assemble the QP for the current settings and the initial state x0
without solving it, for analysis, debugging, or handing to another solver.

Works before or after initializeSolver() and needs the same setup (model, input
limits, and the setters the options require). It does not send anything to the
solver: the parts it writes are sent by the next prepare() or solve(), which
therefore repeats the matrix work once. Not intended for the control loop.

Args:
    x0 (vector): Initial state (state_dim).
    qp (QuadraticProgram): Output QP, e.g. QuadraticProgram(); filled in place.

Raises:
    RuntimeError: If the setup required by initializeSolver() is missing.
           )doc",
           py::arg("x0"), py::arg("qp"));

  base.def("getQPVariableBlocks", &ampc::MPC::getQPVariableBlocks,
           R"doc(
Get the blocks of QP variables z, in order: "control_points" (input
coefficients), then for the sparse formulation "states" (x_1, ..., x_T,
state_dim each), then the slacks of the soft constraints: "state_slacks" (one
per bounded state), "general_slacks", and "terminal_slacks" (one per soft
constraint). Together they cover every variable. For analysis; allocates the
list, so not intended for the control loop.

Returns:
    blocks (list[QPBlock]): The variable blocks in order.
           )doc");

  base.def("getQPConstraintBlocks", &ampc::MPC::getQPConstraintBlocks,
           R"doc(
Get the blocks of constraint rows of A, in order, listing only the blocks the
options enable: "dynamics" (the sparse formulation's model rows),
"input_bounds", "initial_slew", "slew_bounds", "state_bounds",
"general_constraints" (the hard ones, rows per step, steps in order),
"soft_general_constraints", "terminal_constraints" (the hard ones), and
"soft_terminal_constraints". A soft block holds the upper rows, the lower rows,
then the slack rows s >= 0. Together they cover every row. For analysis; allocates
the list, so not intended for the control loop.

Returns:
    blocks (list[QPBlock]): The constraint row blocks in order.
           )doc");

  base.def("getNumQPVariables", &ampc::MPC::getNumQPVariables,
           "Get the number of QP variables (the size of z).");
  base.def("getNumQPConstraints", &ampc::MPC::getNumQPConstraints,
           "Get the number of QP constraint rows (the rows of A).");

  base.def("getModelSparsity", &ampc::MPC::getModelSparsity,
           "The model sparsity passed to initializeSolver() (the default, "
           "ModelSparsity.InitialNonzeros, before it is called).");
  base.def("isSolverInitialized", &ampc::MPC::isSolverInitialized,
           "Whether initializeSolver() has succeeded.");

  // Configuration getters return copies so Python never holds a reference into
  // the MPC object.
  const auto copy{py::return_value_policy::copy};
  base.def("getParameterization", &ampc::MPC::getParameterization, copy,
           "Get a copy of the input trajectory parameterization.");
  base.def("getOptions", &ampc::MPC::getOptions, copy,
           "Get a copy of the options enabled at construction.");
  base.def("getStateWeights", &ampc::MPC::getStateWeights,
           "Get the diagonal of the state weight matrix Q (size state_dim).");
  base.def("getStateWeightsTerminal", &ampc::MPC::getStateWeightsTerminal,
           "Get the terminal state weight matrix Q_f (state_dim x state_dim), "
           "diagonal or dense (see setStateWeightsTerminal()).");
  base.def("getInputWeights", &ampc::MPC::getInputWeights,
           R"doc(
Get the diagonal of the input weight matrix R (size input_dim).

Raises:
    RuntimeError: If `input_cost` is InputCostMode.Off.
           )doc");
  base.def("getInputRateWeights", &ampc::MPC::getInputRateWeights, copy,
           R"doc(
Get the diagonal of the input rate weight matrix R_rate (size input_dim).

Raises:
    RuntimeError: If `input_rate_cost` is Off.
           )doc");
  base.def("getInputMin", &ampc::MPC::getInputMin, copy,
           "Get the lower input limit (-inf until setInputLimits()).");
  base.def("getInputMax", &ampc::MPC::getInputMax, copy,
           "Get the upper input limit (+inf until setInputLimits()).");
  base.def("getStateMin", &ampc::MPC::getStateMin, copy,
           R"doc(
Get the lower limits of the bounded states (-inf until setStateLimits()).

Raises:
    RuntimeError: If Options.state_bounds is Off.
           )doc");
  base.def("getStateMax", &ampc::MPC::getStateMax, copy,
           R"doc(
Get the upper limits of the bounded states (+inf until setStateLimits()).

Raises:
    RuntimeError: If Options.state_bounds is Off.
           )doc");
  base.def("getBoundedStates", &ampc::MPC::getBoundedStates,
           R"doc(
Get the indices of the bounded states (Options.bounded_states, or every state
when it is empty; none with StateBoundMode.Off).
           )doc");
  base.def("getStateBoundL1Penalties", &ampc::MPC::getStateBoundL1Penalties,
           copy,
           R"doc(
Get the L1 penalties of the soft state limits (zero until
setStateBoundPenalties()).

Raises:
    RuntimeError: If Options.state_bounds is not Soft.
           )doc");
  base.def("getStateBoundL2Penalties", &ampc::MPC::getStateBoundL2Penalties,
           copy,
           R"doc(
Get the L2 penalties of the soft state limits (zero until
setStateBoundPenalties()).

Raises:
    RuntimeError: If Options.state_bounds is not Soft.
           )doc");
  base.def("getGeneralConstraintStateMatrixHard",
           &ampc::MPC::getGeneralConstraintStateMatrixHard, copy,
           R"doc(
Get the state matrix Hx of the hard general constraints (zero until
setGeneralConstraintsHard()).

Raises:
    RuntimeError: If `num_general_constraints_hard` is zero.
           )doc");
  base.def("getGeneralConstraintStateMatrixSoft",
           &ampc::MPC::getGeneralConstraintStateMatrixSoft, copy,
           R"doc(
Get the state matrix Hx of the soft general constraints (zero until
setGeneralConstraintsSoft()).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
           )doc");
  base.def("getGeneralConstraintInputMatrixHard",
           &ampc::MPC::getGeneralConstraintInputMatrixHard, copy,
           R"doc(
Get the input matrix Hu of the hard general constraints (zero until
setGeneralConstraintsHard()).

Raises:
    RuntimeError: If `num_general_constraints_hard` is zero.
           )doc");
  base.def("getGeneralConstraintInputMatrixSoft",
           &ampc::MPC::getGeneralConstraintInputMatrixSoft, copy,
           R"doc(
Get the input matrix Hu of the soft general constraints (zero until
setGeneralConstraintsSoft()).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
           )doc");
  base.def("getGeneralConstraintMinHard",
           &ampc::MPC::getGeneralConstraintMinHard, copy,
           R"doc(
Get the lower bounds of the hard general constraints (-inf until
setGeneralConstraintsHard()).

Raises:
    RuntimeError: If `num_general_constraints_hard` is zero.
           )doc");
  base.def("getGeneralConstraintMinSoft",
           &ampc::MPC::getGeneralConstraintMinSoft, copy,
           R"doc(
Get the lower bounds of the soft general constraints (-inf until
setGeneralConstraintsSoft()).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
           )doc");
  base.def("getGeneralConstraintMaxHard",
           &ampc::MPC::getGeneralConstraintMaxHard, copy,
           R"doc(
Get the upper bounds of the hard general constraints (+inf until
setGeneralConstraintsHard()).

Raises:
    RuntimeError: If `num_general_constraints_hard` is zero.
           )doc");
  base.def("getGeneralConstraintMaxSoft",
           &ampc::MPC::getGeneralConstraintMaxSoft, copy,
           R"doc(
Get the upper bounds of the soft general constraints (+inf until
setGeneralConstraintsSoft()).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
           )doc");
  base.def("getGeneralConstraintL1Penalties",
           &ampc::MPC::getGeneralConstraintL1Penalties, copy,
           R"doc(
Get the L1 penalties of the soft general constraints (zero until
setGeneralConstraintPenalties()).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
           )doc");
  base.def("getGeneralConstraintL2Penalties",
           &ampc::MPC::getGeneralConstraintL2Penalties, copy,
           R"doc(
Get the L2 penalties of the soft general constraints (zero until
setGeneralConstraintPenalties()).

Raises:
    RuntimeError: If `num_general_constraints_soft` is zero.
           )doc");
  base.def("getTerminalConstraintMatrixHard",
           &ampc::MPC::getTerminalConstraintMatrixHard, copy,
           R"doc(
Get the state matrix Hf of the hard terminal constraints (zero until
setTerminalConstraintsHard()).

Raises:
    RuntimeError: If `num_terminal_constraints_hard` is zero.
           )doc");
  base.def("getTerminalConstraintMatrixSoft",
           &ampc::MPC::getTerminalConstraintMatrixSoft, copy,
           R"doc(
Get the state matrix Hf of the soft terminal constraints (zero until
setTerminalConstraintsSoft()).

Raises:
    RuntimeError: If `num_terminal_constraints_soft` is zero.
           )doc");
  base.def("getTerminalConstraintMinHard",
           &ampc::MPC::getTerminalConstraintMinHard, copy,
           R"doc(
Get the lower bounds of the hard terminal constraints (-inf until
setTerminalConstraintsHard()).

Raises:
    RuntimeError: If `num_terminal_constraints_hard` is zero.
           )doc");
  base.def("getTerminalConstraintMinSoft",
           &ampc::MPC::getTerminalConstraintMinSoft, copy,
           R"doc(
Get the lower bounds of the soft terminal constraints (-inf until
setTerminalConstraintsSoft()).

Raises:
    RuntimeError: If `num_terminal_constraints_soft` is zero.
           )doc");
  base.def("getTerminalConstraintMaxHard",
           &ampc::MPC::getTerminalConstraintMaxHard, copy,
           R"doc(
Get the upper bounds of the hard terminal constraints (+inf until
setTerminalConstraintsHard()).

Raises:
    RuntimeError: If `num_terminal_constraints_hard` is zero.
           )doc");
  base.def("getTerminalConstraintMaxSoft",
           &ampc::MPC::getTerminalConstraintMaxSoft, copy,
           R"doc(
Get the upper bounds of the soft terminal constraints (+inf until
setTerminalConstraintsSoft()).

Raises:
    RuntimeError: If `num_terminal_constraints_soft` is zero.
           )doc");
  base.def("getTerminalConstraintL1Penalties",
           &ampc::MPC::getTerminalConstraintL1Penalties, copy,
           R"doc(
Get the L1 penalties of the soft terminal constraints (zero until
setTerminalConstraintPenalties()).

Raises:
    RuntimeError: If `num_terminal_constraints_soft` is zero.
           )doc");
  base.def("getTerminalConstraintL2Penalties",
           &ampc::MPC::getTerminalConstraintL2Penalties, copy,
           R"doc(
Get the L2 penalties of the soft terminal constraints (zero until
setTerminalConstraintPenalties()).

Raises:
    RuntimeError: If `num_terminal_constraints_soft` is zero.
           )doc");
  base.def("getSlewRate", &ampc::MPC::getSlewRate, copy,
           R"doc(
Get the slew-rate limit per sample step (+inf until setSlewRate()).

Raises:
    RuntimeError: If `slew_bounds` is Off.
           )doc");
  base.def("getSlewRateInitial", &ampc::MPC::getSlewRateInitial, copy,
           R"doc(
Get the initial input slew rate (+inf until setSlewRateInitial()).

Raises:
    RuntimeError: If `slew_initial_input` is not enabled.
           )doc");
  base.def("getPreviousInput", &ampc::MPC::getPreviousInput, copy,
           R"doc(
Get the previous input used by the initial slew rate constraint and the input
rate cost. Updated automatically after each solve that returns `Success` or
`SolvedInaccurate`.

Raises:
    RuntimeError: If `slew_initial_input` is disabled and `input_rate_cost` is
        Off.
           )doc");
  base.def(
      "getReferenceStateTrajectory",
      [](const ampc::MPC& self) {
        auto x_traj{stepRows(self.getHorizonSteps(), self.getStateDim())};
        stackedView(x_traj) = self.getReferenceStateTrajectory();
        return x_traj;
      },
      "Get the reference state trajectory as a (horizon_steps, state_dim) "
      "array, row k holding x_ref,k+1.");
  base.def(
      "getReferenceInputControlPoints",
      [](const ampc::MPC& self) {
        const Eigen::VectorXd& ref{self.getReferenceInputControlPoints()};
        auto control_points{
            stepRows(self.getNumControlPoints(), self.getInputDim())};
        stackedView(control_points) = ref;
        return control_points;
      },
      R"doc(
Get the reference input control points as a
(num_control_points, input_dim) array, row j holding control point j.

Raises:
    RuntimeError: If `input_cost` is not InputCostMode.ControlPoints.
      )doc");
  base.def(
      "getReferenceInputTrajectory",
      [](const ampc::MPC& self) {
        const Eigen::VectorXd& ref{self.getReferenceInputTrajectory()};
        auto u_traj{stepRows(self.getHorizonSteps(), self.getInputDim())};
        stackedView(u_traj) = ref;
        return u_traj;
      },
      R"doc(
Get the reference sampled input trajectory as a (horizon_steps, input_dim)
array, row k holding u_ref,k.

Raises:
    RuntimeError: If `input_cost` is not InputCostMode.Trajectory.
      )doc");

  base.def(
      "getLinearCostStateTrajectory",
      [](const ampc::MPC& self) {
        const Eigen::VectorXd& stacked{self.getLinearCostStateTrajectory()};
        auto traj{stepRows(self.getHorizonSteps(), self.getStateDim())};
        stackedView(traj) = stacked;
        return traj;
      },
      R"doc(
Get the linear state cost as a (horizon_steps, state_dim) array, row k holding
q_x,k+1 (zero until set).

Raises:
    RuntimeError: If `use_linear_cost` is False.
      )doc");
  base.def(
      "getLinearCostInputTrajectory",
      [](const ampc::MPC& self) {
        const Eigen::VectorXd& stacked{self.getLinearCostInputTrajectory()};
        auto traj{stepRows(self.getHorizonSteps(), self.getInputDim())};
        stackedView(traj) = stacked;
        return traj;
      },
      R"doc(
Get the linear input cost as a (horizon_steps, input_dim) array, row k holding
q_u,k (zero until set).

Raises:
    RuntimeError: If `use_linear_cost` is False.
      )doc");
  base.def(
      "getOutputStateMatrix",
      [](const ampc::MPC& self) {
        return outputMatrices(self, self.getOutputStateMatrix(),
                              self.getStateDim());
      },
      R"doc(
Get the output state matrix C (zero until setOutputMatrices()), or C_0, ...,
C_T as a (T + 1, num_outputs, state_dim) array with ModelVariation.TimeVarying.

Raises:
    RuntimeError: If the outputs are not tracked.
      )doc");
  base.def(
      "getOutputInputMatrix",
      [](const ampc::MPC& self) {
        return outputMatrices(self, self.getOutputInputMatrix(),
                              self.getInputDim());
      },
      R"doc(
Get the output input matrix D (zero unless set with setOutputMatrices()), or
D_0, ..., D_{T-1} as a (T, num_outputs, input_dim) array with
ModelVariation.TimeVarying.

Raises:
    RuntimeError: If `use_output_feedthrough` is False.
      )doc");
  base.def(
      "getOutputMatrices",
      [](const ampc::MPC& self, const int k) -> py::tuple {
        const int p{self.getOptions().num_outputs};
        Eigen::MatrixXd C{p, self.getStateDim()};
        if (!self.getOptions().use_output_feedthrough
            || k == self.getHorizonSteps()) {
          self.getOutputMatrices(k, C);
          return py::make_tuple(C, py::none());
        }
        Eigen::MatrixXd D{p, self.getInputDim()};
        self.getOutputMatrices(k, C, D);
        return py::make_tuple(C, D);
      },
      R"doc(
Get the output matrices C_k and D_k of horizon step k, as last set (the shared C
and D unless ModelVariation.TimeVarying).

Args:
    k: Horizon step (0 <= k <= horizon_steps; k = T gives the terminal C_T).

Returns:
    (C, D): C_k and D_k (D is None without `use_output_feedthrough` and at
    k = T).

Raises:
    RuntimeError: If the outputs are not tracked.
    ValueError: If k is out of range.
      )doc",
      py::arg("k"));
  base.def("getOutputWeights", &ampc::MPC::getOutputWeights,
           py::return_value_policy::copy,
           R"doc(
Get the output weights W (ones until setOutputWeights()).

Raises:
    RuntimeError: If the outputs are not tracked.
           )doc");
  base.def("getOutputWeightsTerminal", &ampc::MPC::getOutputWeightsTerminal,
           py::return_value_policy::copy,
           R"doc(
Get the terminal output weights W_f (W unless set with
setOutputWeightsTerminal()).

Raises:
    RuntimeError: If the outputs are not tracked.
           )doc");
  base.def(
      "getReferenceOutputTrajectory",
      [](const ampc::MPC& self) {
        const Eigen::VectorXd& stacked{self.getReferenceOutputTrajectory()};
        auto traj{stepRows(self.getHorizonSteps() + 1,
                           self.getOptions().num_outputs)};
        stackedView(traj) = stacked;
        return traj;
      },
      R"doc(
Get the reference outputs as a (horizon_steps + 1, num_outputs) array, row k
holding y_ref,k (zero until set).

Raises:
    RuntimeError: If the outputs are not tracked.
      )doc");

  base.def(
      "getDualSolution",
      [](ampc::MPC& self, Eigen::Ref<Eigen::VectorXd> y) {
        requireSolverInitialized(self, "getDualSolution");
        if (!self.getDualSolution(y))
          throw std::runtime_error(
              "[MPC::getDualSolution] The solver does not provide a dual "
              "solution.");
        return y;
      },
      R"doc(
Get the dual solution (Lagrange multipliers) of the QP from the previous
solve: one value per row of the QP's constraint matrix A, in the order of
getQPConstraintBlocks().

The values satisfy P z + q + A^T y = 0 at a solution (see getQP()), so y[i] is
positive when row i is at its upper bound, negative at its lower bound, and
zero when inactive. They are the multipliers of the QP's cost, which is half
the MPC cost. OSQP's are approximate; getSolveInfo().dual_residual says how
closely they satisfy the equation above. After a failed solve they are NaN or
the solver's last iterate, like the primal solution (see solve()).

Args:
    y: Result will be stored here (equivalent to return value), of size
        getNumQPConstraints().

Returns:
    y: The dual solution.

Raises:
    RuntimeError: If the solver has not been initialized.
    ValueError: If y has the wrong size.
      )doc",
      py::arg("y"));
  base.def(
      "getDualSolution",
      [](ampc::MPC& self) {
        requireSolverInitialized(self, "getDualSolution");
        Eigen::VectorXd y{self.getNumQPConstraints()};
        if (!self.getDualSolution(y))
          throw std::runtime_error(
              "[MPC::getDualSolution] The solver does not provide a dual "
              "solution.");
        return y;
      },
      R"doc(
Get the dual solution (Lagrange multipliers) of the QP from the previous
solve: one value per row of the QP's constraint matrix A, in the order of
getQPConstraintBlocks().

The values satisfy P z + q + A^T y = 0 at a solution (see getQP()), so y[i] is
positive when row i is at its upper bound, negative at its lower bound, and
zero when inactive. They are the multipliers of the QP's cost, which is half
the MPC cost. OSQP's are approximate; getSolveInfo().dual_residual says how
closely they satisfy the equation above. After a failed solve they are NaN or
the solver's last iterate, like the primal solution (see solve()).

Returns:
    y: The dual solution, of size getNumQPConstraints().

Raises:
    RuntimeError: If the solver has not been initialized.
      )doc");

  base.def("getSolveInfo", &ampc::MPC::getSolveInfo,
           R"doc(
Get solver diagnostics from the last solve() (status, iterations, objective,
residuals, and timing).

After a solve() that returned `UpdateFailed`, the solver fields still describe
the previous solve, while `mpc_solve_time` covers the failed call.
`prepare_time` covers the prepare() calls between the previous solve() and
the last one.

Returns:
    info (SolveInfo): Default values (status `NotInitialized`) before
        initializeSolver().
           )doc");

  base.def("resetWarmStart", &ampc::MPC::resetWarmStart,
           R"doc(
Make the next solve() start from zero instead of warm starting from the previous
solution (an OSQP cold start).

Useful after a solve that stopped early (`MaxIterReached` or
`TimeLimitReached`), whose iterate may be far from the solution and would slow
down the next solve. After a solve without a solution (`PrimalInfeasible`,
`DualInfeasible`), OSQP already starts the next solve from zero. Does not change the problem data,
the previous input used by `slew_initial_input`, or the results returned by the
solution getters. No-op before initializeSolver().
           )doc");

  base.def("isWithinSparsityPattern", &ampc::MPC::isWithinSparsityPattern,
           R"doc(
Debugging aid: check whether the current QP matrices fit the sparsity pattern
fixed by initializeSolver().

Model, weight, or constraint matrix updates that add nonzeros outside that
pattern are silently dropped by the solver, so the MPC solves a different
problem than the one you set. Call this after prepare() or solve() (setters do
not update the QP) to detect that. The sparse formulation's QP holds only the
entries it tracks, so it always fits OSQP's pattern; instead, the model must be
zero outside the tracked entries of Ad, Bd, C, and D (see ModelSparsity), which this
also checks. It scans the QP matrices, so avoid calling it in time-critical loops.

Returns:
    within_pattern (bool): True if the model and the QP matrices fit the
        pattern, or if the solver is not initialized yet. False otherwise.
           )doc");

  base.def("getFormulation", &ampc::MPC::getFormulation,
           "Get the formulation chosen at construction.");

  base.def_property_readonly("state_dim", &ampc::MPC::getStateDim);
  base.def_property_readonly("input_dim", &ampc::MPC::getInputDim);
  base.def_property_readonly("horizon_steps", &ampc::MPC::getHorizonSteps);
  base.def_property_readonly("num_control_points",
                             &ampc::MPC::getNumControlPoints);

  base.def("__str__", [](const ampc::MPC& self) {
    std::ostringstream oss;
    const bool capitalize_bools{true};
    ampc::print(oss, self, capitalize_bools);
    return oss.str();
  });

  base.def("__repr__", [](const ampc::MPC& self) {
    std::ostringstream oss;
    const bool capitalize_bools{true};
    ampc::printInline(oss, self, capitalize_bools);
    return oss.str();
  });
}

} // namespace affine_mpc_py
