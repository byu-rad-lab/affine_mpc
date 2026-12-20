---
title: Usage
---

# Usage

This page shows the intended workflow for both the C++ and Python interfaces.
The solver concepts and setup order are the same in both languages; the tabs below only change the interface syntax.

For the shared mathematical background, see [Concepts](concepts/index.md).

## Main Types

=== "Python"

    The most important names exported by `affine_mpc` are:

    - `Parameterization`
    - `Discretizer`
    - `Options`
    - `OSQPSettings` and `DAQPSettings`
    - `MPC` and `Formulation`
    - `MPCLogger`
    - `SolveStatus`
    - `SolveInfo`

=== "C++"

    Public headers are in `include/affine_mpc/`.

    The most important types in the `affine_mpc` namespace are:

    - `Parameterization`
    - `Discretizer`
    - `Options`
    - `OSQPSettings` (`affine_mpc/osqp_settings.hpp`) and `DAQPSettings`
    - `MPC` and `Formulation` (`affine_mpc/mpc.hpp`)
    - `MPCLogger`
    - `SolveStatus`
    - `SolveInfo`

    `affine_mpc::OSQPSettings` mirrors OSQP's own settings struct, with the same field names and OSQP's defaults, so the public headers do not include OSQP's.

## Typical Workflow

### 1. Choose a parameterization

Factory methods are provided for

- Move-blocking (`moveBlocking()`)
- Linear interpolation (`linearInterp()`)
- Clamped B-splines (`bspline()`)

When creating a `Parameterization` object, you can either specify how many control points to use (uniform knots by default, or geometrically spaced knots with `knot_ratio`) or you can supply a custom knot vector.
For unclamped splines, you must use the regular constructor directly.
Other bases, such as Laguerre functions, can be supplied as a sampled basis matrix with `fromBasis()` (see [Custom Bases](concepts/input-parameterization.md#custom-bases)).

If you are unsure what to use, linear interpolation is a good default:

=== "Python"

    ```python
    param = affine_mpc.Parameterization.linearInterp(horizon_steps, num_control_points)
    ```

=== "C++"

    ```cpp
    auto param = affine_mpc::Parameterization::linearInterp(horizon_steps, num_control_points);
    ```

See [Input Parameterization](concepts/input-parameterization.md#provided-factory-methods) for more details.

### 2. Configure options if needed

=== "Python"

    ```python
    opts = affine_mpc.Options(
        input_cost=affine_mpc.InputCostMode.ControlPoints,
        input_bounds=affine_mpc.InputBoundMode.ControlPoints,
        slew_initial_input=False,
        slew_bounds=affine_mpc.SlewBoundMode.ControlPoints,
        state_bounds=affine_mpc.StateBoundMode.Off,
    )
    ```

=== "C++"

    ```cpp
    affine_mpc::Options opts;
    opts.input_cost = affine_mpc::InputCostMode::ControlPoints;
    opts.input_bounds = affine_mpc::InputBoundMode::ControlPoints;
    opts.slew_initial_input = false;
    opts.slew_bounds = affine_mpc::SlewBoundMode::ControlPoints;
    opts.state_bounds = affine_mpc::StateBoundMode::Off;
    ```

The options are grouped into costs (`state_output_cost`, `num_outputs`, `use_output_feedthrough`, `input_cost`, `input_rate_cost`, `use_linear_cost`), input constraints (`input_bounds`, `min_refined_intervals`, `slew_initial_input`, `slew_bounds`), state constraints (`state_bounds`, `bounded_states`), and general constraints (`num_general_constraints_hard`, `num_general_constraints_soft`, `num_terminal_constraints_hard`, `num_terminal_constraints_soft`), and the model (`model`), in this order.
In Python they are keyword arguments; in C++20, designated initializers must follow this order.
`input_bounds` chooses how the input limits are enforced: on the control points (`ControlPoints`, the default), on the sampled inputs (`Trajectory`), or on the control points after knot insertion (`Refined`, with at least `min_refined_intervals` refined knot intervals across the horizon); see [Input Bounds](concepts/input-parameterization.md#input-bounds).
See [Concepts](concepts/index.md) for more details on options.

### 3. Construct the MPC object

The formulation chooses how the QP represents the predicted states; the interface is the same for both, and so is the solution (up to the solver tolerance).

- Condensed (`Formulation.Condensed` in Python, `Formulation::Condensed` in C++, the default): the states are eliminated with the model, so only the control points are QP variables; usually the best starting point, especially for shorter horizons and moderate dimensions
- Sparse (`Formulation.Sparse`, `Formulation::Sparse`): the predicted states are QP variables too, and the model is a set of equality constraints; useful when you want to preserve more explicit sparsity structure or work with larger problems, such as many control points over a long horizon

The best way to know which is faster for your problem is to try them both.
In Python, `formulation` is a keyword-only argument.

**With Parameterization:**

=== "Python"

    ```python
    mpc = affine_mpc.MPC(state_dim=n, input_dim=m, param=param, opts=opts)
    # mpc = affine_mpc.MPC(n, m, param, opts, formulation=affine_mpc.Formulation.Sparse)
    ```

=== "C++"

    ```cpp
    affine_mpc::MPC mpc(state_dim, input_dim, param, opts);
    // affine_mpc::MPC mpc(state_dim, input_dim, param, opts, affine_mpc::Formulation::Sparse);
    // affine_mpc::MPC mpc(state_dim, input_dim, param, affine_mpc::Formulation::Sparse);  // default options
    ```

**No Parameterization:**

=== "Python"

    ```python
    mpc = affine_mpc.MPC(state_dim, input_dim, horizon_steps, opts)
    # mpc = affine_mpc.MPC(state_dim, input_dim, horizon_steps, opts, formulation=affine_mpc.Formulation.Sparse)
    ```

=== "C++"

    ```cpp
    affine_mpc::MPC mpc(state_dim, input_dim, horizon_steps, opts);
    // affine_mpc::MPC mpc(state_dim, input_dim, horizon_steps, opts, affine_mpc::Formulation::Sparse);
    ```

### 4. Configure the MPC object

The order of these steps does not matter, but they all must happen before initializing the solver.

#### Set the model

**Discrete:**

=== "Python"

    ```python
    mpc.setModelDiscrete(Ad, Bd, wd)
    ```

=== "C++"

    ```cpp
    mpc.setModelDiscrete(Ad, Bd, wd);
    ```

**Continuous:**

=== "Python"

    ```python
    mpc.setModelContinuous2Discrete(Ac, Bc, wc, dt)
    ```

=== "C++"

    ```cpp
    mpc.setModelContinuous2Discrete(Ac, Bc, wc, dt);
    ```

The continuous model is discretized exactly under a zero-order hold on the input (the input is constant over each step of length `dt`).
The matrix exponential is computed with scaling and squaring, so the result stays accurate even when the dynamics are fast relative to `dt`.
An optional fifth argument, `tol` (default `1e-10`), sets the truncation tolerance of the underlying Taylor series.
The default gives results close to machine precision.
If you update the affine approximation and rediscretize the model every time step, a looser value such as `1e-6` saves a few matrix products while keeping errors far below typical model error.
If only the model offset changes between solves (with $A$ and $B$ fixed), set it with `setModelOffsetDiscrete(wd)` or `setModelOffsetContinuous2Discrete(wc)` instead, which avoids rebuilding and refactoring the QP (see [Runtime Updates](concepts/runtime-updates.md#what-can-change-between-solves)).
In Python, model arrays from `mpc.emptyModel()`, written in place, avoid a copy on every call (see [Interface Notes](#interface-notes)).

**Time-varying models:**

By default the model is time-invariant: the same $A$, $B$, $\bm{w}$ at every horizon step.
To give each step $k = 0, \dots, T-1$ its own model, $\bm{x}_{k+1} = A_k \bm{x}_k + B_k \bm{u}_k + \bm{w}_k$, choose `Options.model` at construction:

- `ModelVariation.TimeInvariant` (the default): one model, as above.
- `ModelVariation.TimeVaryingOffset`: fixed $A$ and $B$, one offset $\bm{w}_k$ per step; offset changes stay vector-only updates.
- `ModelVariation.TimeVarying`: one model $A_k$, $B_k$, $\bm{w}_k$ per step.

The varying modes allocate the per-step storage at construction; the time-invariant default keeps a single model.
The setters without a step index set the same model at every step in every mode.
The per-step setters take a step index `k`, and the whole-trajectory setters take every step at once.
In Python, the trajectories are arrays with step $k$ at index `k`: `A_traj[k]` is $A_k$, so they have shapes `(T, n, n)`, `(T, n, m)`, and `(T, n)` (the offsets may also be flat, as in C++).
Allocate them once with `mpc.emptyModel()`, which returns zero-filled arrays (unlike `numpy.empty`) shaped for `Options.model` in the layout the setters use without a copy, and copy each step's model into them at each update (`A_traj[k] = A_k`; `A_traj = ...` would replace the array), which replaces the copy of the whole trajectory the setter would otherwise make.
Any other array or a list of arrays also works, but is copied (or converted) on every call.
In C++, they are matrices with the steps side by side: $A_0, \dots, A_{T-1}$ (`n x nT`), $B_0, \dots, B_{T-1}$ (`n x mT`), and $\bm{w}_0, \dots, \bm{w}_{T-1}$ as columns (`n x T`) or stacked (`nT`).

=== "Python"

    ```python
    opts = affine_mpc.Options(model=affine_mpc.ModelVariation.TimeVarying)
    mpc = affine_mpc.MPC(state_dim, input_dim, param, opts)
    A_traj, B_traj, w_traj = mpc.emptyModel()  # allocate once: (T, n, n), (T, n, m), (T, n)
    # each update: fill A_traj[k], B_traj[k], w_traj[k] for k in range(T), then
    mpc.setModelTrajectoryDiscrete(A_traj, B_traj, w_traj)
    mpc.setModelDiscrete(k, Ad_k, Bd_k, wd_k)  # one step
    mpc.setModelTrajectoryContinuous2Discrete(Ac_traj, Bc_traj, wc_traj, dt)
    Ad_k, Bd_k, wd_k = mpc.getModelDiscrete(k)
    ```

=== "C++"

    ```cpp
    affine_mpc::Options opts;
    opts.model = affine_mpc::ModelVariation::TimeVarying;
    affine_mpc::MPC mpc{state_dim, input_dim, param, opts};
    mpc.setModelTrajectoryDiscrete(Ad_traj, Bd_traj, wd_traj); // n x nT, n x mT, n x T
    mpc.setModelDiscrete(k, Ad_k, Bd_k, wd_k); // one step
    mpc.setModelTrajectoryContinuous2Discrete(Ac_traj, Bc_traj, wc_traj, dt);
    mpc.getModelDiscrete(k, Ad_k, Bd_k, wd_k); // writes into the arguments
    ```

| Setter | `TimeInvariant` | `TimeVaryingOffset` | `TimeVarying` |
| --- | --- | --- | --- |
| `setModelDiscrete(Ad, Bd, wd)`, `setModelContinuous2Discrete(Ac, Bc, wc, dt)`, `setModelOffsetDiscrete(wd)` | yes | yes (every step) | yes (every step) |
| `setModelOffsetContinuous2Discrete(wc)` | yes | yes (every step) | no |
| `setModelDiscrete(k, ...)`, `setModelContinuous2Discrete(k, ...)`, `setModelTrajectoryDiscrete(...)`, `setModelTrajectoryContinuous2Discrete(...)` | no | no | yes |
| `setModelOffsetDiscrete(k, wd)`, `setModelOffsetTrajectoryDiscrete(wd_traj)` | no | yes | yes |
| `setModelOffsetContinuous2Discrete(k, wc)`, `setModelOffsetTrajectoryContinuous2Discrete(wc_traj)` | no | yes | no |

A setter used in a mode that does not allow it raises `std::logic_error` (`RuntimeError` in Python).
The continuous offset setters reuse the discretization of the last `setModelContinuous2Discrete()` call, which only exists once when every step shares $A$ and $B$.
`setModelTrajectoryContinuous2Discrete()` computes one matrix exponential per step with a shared `dt`.
As with a time-invariant model, entries of $A_k$ and $B_k$ that may become nonzero later must be nonzero when `initializeSolver()` is called, so set the same representative model at every step before initializing (or use `ModelSparsity::Full` with the sparse formulation); the sparse formulation also accepts a representative model trajectory, since it tracks the union of the nonzeros over every step at every step, but the condensed formulation does not (see [Model Entries](concepts/runtime-updates.md#model-entries-initial-nonzeros-or-full)).
With tracked outputs, `TimeVarying` also gives each step its own output matrices $C_k$, $D_k$ and the terminal output its own $C_T$, set with `setOutputMatrices(k, C[, D])` or `setOutputMatricesTrajectory(C_traj[, D_traj])` (`(T + 1, n_y, n)` and `(T, n_y, m)` arrays in Python, side by side in C++; $D_k$ with `use_output_feedthrough`), and they follow the same rule (see [Output Cost](concepts/problem-formulation.md#output-cost)).
[Model Update Strategies](concepts/model-updates.md#time-varying-models) shows where a time-varying model fits in the control loop.

The same discretization is available on its own as `Discretizer`, e.g. to simulate the plant or to discretize a model before passing it to several MPC objects:

=== "Python"

    ```python
    disc = affine_mpc.Discretizer(state_dim, input_dim)
    Ad, Bd, wd = disc.discretize(Ac, Bc, wc, dt)
    ```

=== "C++"

    ```cpp
    affine_mpc::Discretizer disc{state_dim, input_dim};
    disc.discretize(Ac, Bc, wc, dt, Ad, Bd, wd); // writes into Ad, Bd, wd
    ```

#### Set input limits

=== "Python"

    ```python
    mpc.setInputLimits(u_min, u_max)
    ```

=== "C++"

    ```cpp
    mpc.setInputLimits(u_min, u_max);
    ```

#### Set enabled optional parameters

=== "Python"

    ```python
    if opts.slew_initial_input:
        mpc.setSlewRateInitial(u0_slew)
    if opts.slew_initial_input or opts.input_rate_cost != affine_mpc.InputRateCostMode.Off:
        mpc.setPreviousInput(u_prev)  # defaults to zeros
    if opts.slew_bounds != affine_mpc.SlewBoundMode.Off:
        mpc.setSlewRate(u_slew)  # largest change per sample step
    if opts.state_bounds != affine_mpc.StateBoundMode.Off:
        mpc.setStateLimits(x_min, x_max)  # one entry per bounded state
    if opts.state_bounds == affine_mpc.StateBoundMode.Soft:
        mpc.setStateBoundPenalties(l1, l2)  # one entry per bounded state
    if opts.num_general_constraints_hard > 0:
        # h_min <= Hx x_k + Hu u_k <= h_max
        mpc.setGeneralConstraintsHard(Hx, Hu, h_min, h_max)
    if opts.num_general_constraints_soft > 0:
        mpc.setGeneralConstraintsSoft(Hx_s, Hu_s, h_min_s, h_max_s)
        mpc.setGeneralConstraintPenalties(l1_h, l2_h)  # one entry per soft constraint
    if opts.num_terminal_constraints_hard > 0:
        # hf_min <= Hf x_T <= hf_max
        mpc.setTerminalConstraintsHard(Hf, hf_min, hf_max)
    if opts.num_terminal_constraints_soft > 0:
        mpc.setTerminalConstraintsSoft(Hf_s, hf_min_s, hf_max_s)
        mpc.setTerminalConstraintPenalties(l1_hf, l2_hf)  # one entry per soft constraint
    if opts.use_linear_cost:
        mpc.setLinearCostInput(q_u)  # defaults to zero; also setLinearCostState()
    if opts.num_outputs > 0:  # tracked outputs
        if opts.use_output_feedthrough:
            mpc.setOutputMatrices(C, D)  # y_k = C x_k + D u_k
        else:
            mpc.setOutputMatrices(C)  # y_k = C x_k
        mpc.setOutputWeights(W_diag)  # defaults to ones; also sets W_f
        mpc.setReferenceOutput(y_ref)  # defaults to zeros
    ```

=== "C++"

    ```cpp
    if (opts.slew_initial_input) {
      mpc.setSlewRateInitial(u0_slew);
    }
    if (opts.slew_initial_input
        || opts.input_rate_cost != affine_mpc::InputRateCostMode::Off) {
      mpc.setPreviousInput(u_prev); // defaults to zeros
    }
    if (opts.slew_bounds != affine_mpc::SlewBoundMode::Off) {
      mpc.setSlewRate(u_slew); // largest change per sample step
    }
    if (opts.state_bounds != affine_mpc::StateBoundMode::Off) {
      mpc.setStateLimits(x_min, x_max); // one entry per bounded state
    }
    if (opts.state_bounds == affine_mpc::StateBoundMode::Soft) {
      mpc.setStateBoundPenalties(l1, l2); // one entry per bounded state
    }
    if (opts.num_general_constraints_hard > 0) {
      // h_min <= Hx x_k + Hu u_k <= h_max
      mpc.setGeneralConstraintsHard(Hx, Hu, h_min, h_max);
    }
    if (opts.num_general_constraints_soft > 0) {
      mpc.setGeneralConstraintsSoft(Hx_s, Hu_s, h_min_s, h_max_s);
      mpc.setGeneralConstraintPenalties(l1_h, l2_h); // one entry per soft constraint
    }
    if (opts.num_terminal_constraints_hard > 0) {
      // hf_min <= Hf x_T <= hf_max
      mpc.setTerminalConstraintsHard(Hf, hf_min, hf_max);
    }
    if (opts.num_terminal_constraints_soft > 0) {
      mpc.setTerminalConstraintsSoft(Hf_s, hf_min_s, hf_max_s);
      mpc.setTerminalConstraintPenalties(l1_hf, l2_hf); // one entry per soft constraint
    }
    if (opts.use_linear_cost) {
      mpc.setLinearCostInput(q_u); // defaults to zero; also setLinearCostState()
    }
    if (opts.num_outputs > 0) { // tracked outputs
      if (opts.use_output_feedthrough)
        mpc.setOutputMatrices(C, D); // y_k = C x_k + D u_k
      else
        mpc.setOutputMatrices(C); // y_k = C x_k
      mpc.setOutputWeights(W_diag); // defaults to ones; also sets W_f
      mpc.setReferenceOutput(y_ref); // defaults to zeros
    }
    ```

To limit only some states, list them in the options, e.g. `bounded_states=[3, 4]` in Python or `opts.bounded_states = {3, 4};` in C++ (see [State Saturation](concepts/problem-formulation.md#state-saturation-constraint)).

For linear constraints on combinations of states and inputs, set the numbers of hard and soft constraints in the options, e.g. `num_general_constraints_hard=2` in Python or `opts.num_general_constraints_hard = 2;` in C++, and pass $H_x$ ($2 \times n$) and $H_u$ ($2 \times m$) to `setGeneralConstraintsHard()` (see [General Linear Constraints](concepts/problem-formulation.md#general-linear-constraints)).
Soft constraints, e.g. `num_general_constraints_soft=1`, have their own matrices and bounds ($1 \times n$ and $1 \times m$ here), set with `setGeneralConstraintsSoft()`, and each one gets a slack priced by `setGeneralConstraintPenalties()`; the terminal constraints work the same way with `setTerminalConstraintsHard()`, `setTerminalConstraintsSoft()`, and `setTerminalConstraintPenalties()`.

`state_output_cost` chooses what is tracked (see [State and Output Tracking](concepts/problem-formulation.md#state-and-output-tracking)): the states (`StateOutputCostMode.States`, the default; `StateOutputCostMode::States` in C++), the outputs (`Outputs`), both (`StatesAndOutputs`), or neither (`Off`, keeping only a terminal state cost, zero unless set).
To track outputs $\bm{y}_k = C \bm{x}_k$, choose `Outputs` or `StatesAndOutputs`, set `num_outputs` and the output matrices, and add `use_output_feedthrough` for $\bm{y}_k = C \bm{x}_k + D \bm{u}_k$ (see [Output Cost](concepts/problem-formulation.md#output-cost)).
Each tracked kind has a terminal cost at $\bm{x}_T$ whose weight defaults to its stage weight; with a terminal state weight from `solveDARE()`, set the terminal output weight to zero with `setOutputWeightsTerminal()`.
A [linear cost](concepts/problem-formulation.md#linear-cost) (`use_linear_cost`) adds $\bm{q}_{x,k}^\T \bm{x}_k + \bm{q}_{u,k}^\T \bm{u}_k$, e.g. to minimize fuel or energy.

#### Set weights

Without input cost:

=== "Python"

    ```python
    mpc.setStateWeights(Q_diag, Qf)
    mpc.setStateWeights(Q_diag)  # Qf = Q
    ```

=== "C++"

    ```cpp
    mpc.setStateWeights(Q_diag, Qf);
    mpc.setStateWeights(Q_diag); // Qf = Q
    ```

With input cost:

=== "Python"

    ```python
    mpc.setStateWeights(Q_diag, Qf)  # or setStateWeights(Q_diag): Qf = Q
    mpc.setInputWeights(R_diag)
    ```

=== "C++"

    ```cpp
    mpc.setStateWeights(Q_diag, Qf); // or setStateWeights(Q_diag): Qf = Q
    mpc.setInputWeights(R_diag);
    ```

The terminal weight `Qf` is either its diagonal (a vector of size $n$) or the full $n \times n$ matrix, which may be dense, such as the solution of the discrete algebraic Riccati equation (see [Terminal Cost](concepts/problem-formulation.md#terminal-cost)).
`setStateWeightsTerminal()` sets it alone, keeping $Q$.
`setStateWeights(Q_diag)` resets it to $Q$, so call `setStateWeightsTerminal()` after it:

=== "Python"

    ```python
    Qf = ampc.solveDARE(Ad, Bd, np.diag(Q_diag), np.diag(R_diag))
    mpc.setStateWeightsTerminal(Qf)
    ```

=== "C++"

    ```cpp
    const Eigen::MatrixXd Qf{affine_mpc::solveDARE(
        Ad, Bd, Q_diag.asDiagonal().toDenseMatrix(),
        R_diag.asDiagonal().toDenseMatrix())};
    mpc.setStateWeightsTerminal(Qf);
    ```

With `InputCostMode::ControlPoints`, the input weight `R` weights the control points, not the sampled inputs (`InputCostMode::Trajectory` weights the sampled inputs).
With non-uniform knots, a control point on a short early interval is weighted the same as one on a long late interval, even though it affects fewer samples.
Keep this in mind when comparing input penalties across parameterizations.

With an input rate cost (`input_rate_cost`), which penalizes changes of the sampled inputs (`Trajectory`) or the knot-scaled control point differences (`ControlPoints`) instead:

=== "Python"

    ```python
    mpc.setInputRateWeights(R_rate_diag)  # defaults to ones
    ```

=== "C++"

    ```cpp
    mpc.setInputRateWeights(R_rate_diag); // defaults to ones
    ```

#### Set references

State step reference:

=== "Python"

    ```python
    mpc.setReferenceState(x_step)
    ```

=== "C++"

    ```cpp
    mpc.setReferenceState(x_step);
    ```

State trajectory reference:
In Python, trajectories are arrays with one row per step, e.g. `x_traj[k]` is the reference for $\bm{x}_{k+1}$ in a `(horizon_steps, state_dim)` array.
In C++, they are matrices with one column per step, e.g. `x_traj.col(k)` in a `state_dim x horizon_steps` matrix.
Both also accept the stacked layout (`horizon_steps * state_dim` values, step after step), which has the same memory as either one, so a whole matrix or array is copied in one pass.

=== "Python"

    ```python
    mpc.setReferenceStateTrajectory(x_traj)  # (horizon_steps, state_dim) or flat
    ```

=== "C++"

    ```cpp
    mpc.setReferenceStateTrajectory(x_traj); // state_dim x horizon_steps, or stacked
    ```

If input cost is enabled, input references can also be configured.
`setReferenceInput()` sets a constant reference in both modes (with `InputCostMode::ControlPoints` and a [custom basis](concepts/input-parameterization.md#custom-bases) it throws; use `setReferenceInputControlPoints()` there).
`setReferenceInputControlPoints()` works only with `InputCostMode::ControlPoints`, and `setReferenceInputTrajectory()` only with `InputCostMode::Trajectory` (see [Input Cost](concepts/problem-formulation.md#input-cost)):

=== "Python"

    ```python
    mpc.setReferenceInput(u_step)
    # OR, with InputCostMode.ControlPoints, (num_control_points, input_dim)
    mpc.setReferenceInputControlPoints(control_points)
    # OR, with InputCostMode.Trajectory, (horizon_steps, input_dim)
    mpc.setReferenceInputTrajectory(u_traj)
    ```

=== "C++"

    ```cpp
    mpc.setReferenceInput(u_step);
    // OR, with InputCostMode::ControlPoints, input_dim x num_control_points
    mpc.setReferenceInputControlPoints(control_points);
    // OR, with InputCostMode::Trajectory, input_dim x horizon_steps
    mpc.setReferenceInputTrajectory(u_traj);
    ```

### 5. Initialize the solver

=== "Python"

    ```python
    if not mpc.initializeSolver():
        raise RuntimeError("Failed to initialize solver")
    ```

=== "C++"

    ```cpp
    if (!mpc.initializeSolver()) {
      throw std::runtime_error("Failed to initialize MPC solver");
    }
    ```

You can pass an `OSQPSettings` object into `initializeSolver()` if you want to customize the default solver settings.
It has the fields of OSQP's settings (see [OSQP's documentation](https://osqp.org/docs/interfaces/solver_settings.html)).
In Python, `OSQPSettings()` gives the recommended settings and `OSQPSettings.fromOSQPDefaults()` OSQP's defaults; in C++, `OSQPSolver::getRecommendedSettings()` gives the recommended settings and `OSQPSettings{}` (or `OSQPSolver::getDefaultSettings()`) OSQP's defaults.
`getRecommendedSettings()` leaves `max_iter` at OSQP's default (4000).
Long horizons solved from a cold start (e.g. $T = 500$ with degree 2) can need more, so raise it if you see `MaxIterReached`:

=== "Python"

    ```python
    settings = affine_mpc.OSQPSettings()  # recommended settings
    settings.max_iter = 20000
    mpc.initializeSolver(settings)
    ```

=== "C++"

    ```cpp
    affine_mpc::OSQPSettings settings =
        affine_mpc::OSQPSolver::getRecommendedSettings();
    settings.max_iter = 20000;
    if (!mpc.initializeSolver(settings)) { /* handle the error */ }
    ```

With `scaling` on (the default), OSQP computes its problem scaling in `initializeSolver()` and again whenever $P$ or $A_{\mathrm{qp}}$ change (a model, weight, or constraint matrix update).
At those times the library gives OSQP a cost vector $\bm{q}$ too small to affect the cost scaling, so that scaling depends only on $P$, not on any particular $x_0$ or reference.
(OSQP treats $\bm{q} = 0$ as $\|\bm{q}\|_\infty = 1$, which would cap the cost scaling at 1 and slow OSQP down when the weights are small.)

#### Choosing the QP solver

OSQP is the default solver for both formulations.
For the condensed formulation, you can use [DAQP](https://github.com/darnstrom/daqp) instead, a dense dual active-set solver, by passing `DAQPSettings` to `initializeSolver()`:

=== "Python"

    ```python
    settings = affine_mpc.DAQPSettings()  # DAQP's defaults
    if not mpc.initializeSolver(settings):
        raise RuntimeError("Failed to initialize solver")
    ```

=== "C++"

    ```cpp
    affine_mpc::DAQPSettings settings; // DAQP's defaults
    if (!mpc.initializeSolver(settings)) { /* handle the error */ }
    ```

The Python wheels include DAQP.
In C++ it is optional: build the library with `-DAFFINE_MPC_WITH_DAQP=ON` (an installed DAQP is used if CMake finds one, otherwise it is downloaded and built with the library).
`DAQPSettings` and the `initializeSolver()` overload exist in every build, but without DAQP the overload throws `std::logic_error` (`RuntimeError` in Python); `hasDAQP()` tells whether the library has it.
With the sparse formulation it throws `std::invalid_argument` (`ValueError`).

In C++, `initializeSolver(std::unique_ptr<QPSolver>)` also takes a solver object, such as `std::make_unique<DAQPSolver>(settings)` (from `affine_mpc/daqp_solver.hpp`) or any other implementation of the `QPSolver` interface.

!!! warning "Experimental interface"
    Writing your own `QPSolver` is experimental: the interface passes the library's internal QP type and may change in any minor release.
    Passing `OSQPSolver` or `DAQPSolver` to `initializeSolver()` is stable.

Prefer DAQP for condensed problems of moderate size, where its active-set iterations return the solution to its tolerance (1e-6 on the constraints by default) instead of the approximate solution of OSQP's first-order iterations.
In our measurements on this library's mass-spring-damper example (`examples/sim.cpp`), a `solve()` call with DAQP was more than ten times faster than with OSQP.
DAQP's work grows with the cube of the number of QP variables (control points and slacks) and with the number of active constraints, so OSQP, or the sparse formulation, remains the choice for long horizons with many control points.

DAQP needs a positive definite cost matrix `P` for its standard iterations.
When `P` is only positive semidefinite (for example with `InputCostMode::Off` and some states unweighted, or soft state bounds or constraints with only an L1 penalty), DAQP detects this while factorizing `P` and switches to proximal-point iterations, which still find a minimizer.
`DAQPSettings::eps_prox` controls this: negative (the default) uses them only when needed, positive always, and zero never, in which case a singular `P` makes `initializeSolver()` return false (or `solve()` return `UpdateFailed` after a weight or model change).

`resetWarmStart()` empties DAQP's working set (the constraints it starts from), and `SolveInfo::qp_solve_time` is DAQP's own solve time, which excludes factorizing `P` after a weight or model change.

### 6. Solve in the control loop

Configuration misuse tends to throw exceptions, but `solve()` returns a `SolveStatus` type rather than throwing since it
is in the main runtime loop. Common cases include:

- `Success`
- `NotInitialized` (`solve()` was called prior to `initializeSolver()`)
- `UpdateFailed` (the solver rejected an update to the QP data, often from non-finite model or weight values; the QP was not solved, and the update is retried at the next solve, which usually recovers once the values are valid again)
- OSQP-derived failure conditions (see [OSQP documentation](https://osqp.org/docs/interfaces/status_values.html#status-values))

How to respond to a failed solve depends on the application.
For example, you could reuse the previously applied input or have a fallback control law like LQR.
Check the returned status: after `PrimalInfeasible`, `DualInfeasible`, or `OtherFailure` the solver has no solution, and the result getters such as `getNextInput()` return NaN.
After `MaxIterReached` or `TimeLimitReached` they return the solver's last iterate, which is not a solution and may violate the constraints, and after `UpdateFailed` they still return the previous solution.
To fall back on the previous plan instead, copy the results you need after each successful solve.
The previous input used by `slew_initial_input` and the input rate cost is only updated after `Success` or `SolvedInaccurate`, so after a failure call `setPreviousInput()` with the input you actually applied.
An iterate that stopped early may also be far from the solution, which would slow down the next solve since the solver warm starts from it,
so call `resetWarmStart()` to start the next solve from zero (after a solve without a solution, OSQP already does).

`MaxIterReached` is a partial exception.
With B-spline parameterizations its iterate is often close to the solution, but it is not guaranteed to satisfy the constraints.
Applying `getNextInput()` (clamped to the input limits) can then be a reasonable fallback, but check it for your problem, and still call `setPreviousInput()` with the applied input.

With OSQP, `SolvedInaccurate` means it stopped at `max_iter` or its time limit with residuals within 10 times `eps_abs` and `eps_rel`, so treat it as a solve with looser tolerances; `SolveInfo`'s residuals say how loose.

OSQP's first-order iterations are also less accurate when $P$ is badly conditioned (its largest eigenvalue many orders of magnitude above its smallest), for example with nearly dependent custom basis functions, no input weight, or slow dynamics over a long horizon.
Directions in which the cost barely changes are then weakly determined, so OSQP can stop with a first input that is noticeably off even when it reports `Success`, and warm starting can carry that error from step to step, which shows up in closed loop as input chatter or a small limit cycle.
Tightening `eps_abs` and `eps_rel`, adding an input or input-rate weight, or using DAQP for a condensed problem fixes this; polishing does not help when no constraints are active.
To check, compute the condition number of $P$ from `getQP()` (e.g. `np.linalg.cond(mpc.getQP().P.toarray())`, outside the control loop).
A badly conditioned $P$ can also make OSQP report `DualInfeasible`, which says the QP is unbounded.
An MPC cost is a sum of weighted squares, so the QP is never unbounded, and this status always comes from the conditioning.
The recommended settings use `eps_dual_inf = 1e-6` (OSQP's default is `1e-4`), which usually avoids it, at the cost of more iterations on those QPs.
For real-time use, bound the worst case with `max_iter` or `time_limit` (in seconds).

=== "Python"

    ```python
    status = mpc.solve(xk)
    if status == affine_mpc.SolveStatus.Success:
        uk = mpc.getNextInput()
    else:
        uk = u_fallback
        mpc.setPreviousInput(uk)  # with slew_initial_input or an input rate cost
        mpc.resetWarmStart()
    ```

=== "C++"

    ```cpp
    affine_mpc::SolveStatus status = mpc.solve(xk);
    if (status == affine_mpc::SolveStatus::Success) {
      mpc.getNextInput(uk);
    } else {
      uk = u_fallback;
      mpc.setPreviousInput(uk); // with slew_initial_input or an input rate cost
      mpc.resetWarmStart();
    }
    ```

### 7. Retrieve results in the control loop

To get the first optimized input (the next to apply):

=== "Python"

    ```python
    uk = mpc.getNextInput()
    ```

=== "C++"

    ```cpp
    Eigen::VectorXd uk(input_dim);
    mpc.getNextInput(uk);
    ```

You can also access the full input and predicted state trajectories:

=== "Python"

    ```python
    u_traj = mpc.getInputTrajectory()  # (horizon_steps, input_dim)
    u_control_points = mpc.getInputControlPoints()  # (num_control_points, input_dim)
    x_pred = mpc.getPredictedStateTrajectory()  # (horizon_steps, state_dim), x_1 first
    ```

=== "C++"

    ```cpp
    Eigen::MatrixXd u_traj(input_dim, horizon_steps); // column k is u_k
    mpc.getInputTrajectory(u_traj);

    Eigen::MatrixXd u_control_points(input_dim, num_control_points);
    mpc.getInputControlPoints(u_control_points);

    Eigen::MatrixXd x_pred(state_dim, horizon_steps); // column k is x_{k+1}
    mpc.getPredictedStateTrajectory(x_pred);
    ```

    A stacked `Eigen::VectorXd` (e.g. `state_dim * horizon_steps`) works as well, and so do whole columns of a larger matrix (`X.middleCols(j, horizon_steps)`); a block with fewer rows than its matrix is rejected, since the getters write in place.

Solver diagnostics from the last solve (status, iterations, objective, residuals, and timing) are available as a `SolveInfo`:

=== "Python"

    ```python
    info = mpc.getSolveInfo()
    print(info.iterations, info.qp_solve_time, info.mpc_solve_time)
    ```

=== "C++"

    ```cpp
    const affine_mpc::SolveInfo info = mpc.getSolveInfo();
    std::cout << info.iterations << ' ' << info.qp_solve_time << ' '
              << info.mpc_solve_time << '\n';
    ```

`objective` is the QP objective, which omits constant terms of the MPC cost, so use it to compare solves with the same initial state and references rather than as the absolute MPC cost.
`qp_solve_time` is the time the QP solver spent solving (for OSQP zero if it is built without profiling), and `mpc_solve_time` is the whole `solve()` call, so `mpc_solve_time - qp_solve_time` is the library's own overhead (QP assembly, data updates, and refactorization).
Setters only store their values and the QP is updated in `solve()`, so `mpc_solve_time` covers essentially all of the MPC's work.
The exception is `setModelContinuous2Discrete()`, which computes a matrix exponential inside the setter, so time it yourself if the model changes every step.
If the model or weights change every step, the optional `prepare()` can do the matrix work before the next measurement (see [Runtime Updates](concepts/runtime-updates.md#preparing-before-the-measurement)).
`prepare_time` is the total time of the `prepare()` calls since the previous solve (zero if there were none), so `prepare_time + mpc_solve_time` is the MPC's work for the step while `mpc_solve_time` alone is its latency.
`primal_residual` and `dual_residual` are the solver's absolute residuals (NaN when it does not report them, as with DAQP); for example, they tell how far a `SolvedInaccurate` solution is from optimal (see [Accessing the QP](concepts/qp-formulation.md#accessing-the-qp)).

### 8. (Optional) Logging

Create a logger bound to one MPC object:

=== "Python"

    ```python
    logger = affine_mpc.MPCLogger(
        mpc,
        save_dir,
        ts,
        prediction_stride=1,
        mode=affine_mpc.MPCLogger.Mode.NpzCompressed,
    )
    ```

=== "C++"

    ```cpp
    affine_mpc::MPCLogger logger{&mpc, "/tmp/affine_mpc_example", dt, 1, false,
                                 "log",
                                 affine_mpc::MPCLogger::Mode::NpzCompressed};
    ```

Inside the control loop:

=== "Python"

    ```python
    logger.logStep(t, xk)  # or logStep(t, xk, loop_time) to log your own timing
    ```

=== "C++"

    ```cpp
    logger.logStep(t, xk); // or logStep(t, xk, loop_time) for your own timing
    ```

See [Logging](logging.md) for output format and workflow details.

### 9. (Optional) Inspect the QP

`getQP()` returns the QP the last solve used, and `assembleQP(x0, qp)` assembles it for a given initial state without solving, for analysis or for handing to another solver.
`getQPVariableBlocks()` and `getQPConstraintBlocks()` say which variables and constraint rows are which.
These are analysis and debugging tools: they copy or allocate, so keep them out of the control loop.
`getDualSolution()` gives the multipliers of the constraint rows from the last solve; it only fills the vector you pass in C++.
See [Accessing the QP](concepts/qp-formulation.md#accessing-the-qp).

## Interface Notes

=== "Python"

    Many getters support two styles.

    Return a new array:

    ```python
    uk = mpc.getNextInput()  # most common
    u_traj = mpc.getInputTrajectory()
    u_control_points = mpc.getInputControlPoints()
    x_pred = mpc.getPredictedStateTrajectory()
    ```

    Or write into an existing array:

    ```python
    uk = np.empty(m)
    mpc.getNextInput(uk)  # uk is also returned
    x_pred = np.empty((T, n))  # or flat np.empty(T * n)
    mpc.getPredictedStateTrajectory(x_pred)
    ```

    The trajectory getters write in place, so their array must be a writable, C-contiguous `float64` array of the right shape (they raise `ValueError` otherwise, instead of converting it).

    The in-place form can be useful if you want to reuse arrays in tight loops for extra performance.

    Vectors and per-step trajectories of vectors (e.g. `x_traj` of shape `(T, n)`) in NumPy's default C order are passed without a copy.
    Matrix arguments are different: Eigen stores matrices column-major, and NumPy arrays are row-major (C order) by default, so a matrix such as `Ad`, `Bd`, `Ac`, `Bc`, `Hx`, `Hu`, `Hf`, or a basis is copied into a temporary on each call.
    If your code writes a model into existing arrays at every control update, allocate them once with `mpc.emptyModel()` (zero-filled, shaped for `Options.model`, in the layout the MPC stores), so they are used without that copy:

    ```python
    Ad, Bd, wd = mpc.emptyModel()  # allocate once, outside the loop
    while running:
        affine_model(x, u, Ad, Bd, wd)  # your code writes the entries in place, e.g. Ad[1, 0] = -k / mass
        mpc.setModelDiscrete(Ad, Bd, wd)
    ```

    If your code returns a new single model (e.g. from JAX or CasADi), pass it to the setter directly: copying it into these arrays costs about as much as the copy it avoids.
    A time-varying model is different: its `(T, n, n)` arrays keep each step contiguous and column-major, which a Fortran-order array does not, so filling their steps (`A_traj[k] = A_k`) replaces the copy of the whole trajectory the setter would otherwise make.
    For any other matrix, such as one passed to `Discretizer.discretize()`, allocating it once with `np.zeros((n, n), order="F")` and writing into it has the same effect.
    The copy is small next to a solve (about a microsecond for a 12-state model), so this only matters when you time a Python loop.

=== "C++"

    The C++ API commonly writes results into preallocated Eigen buffers.

    ```cpp
    Eigen::VectorXd uk(input_dim);
    mpc.getNextInput(uk);
    ```

    This is the natural pattern for tight loops where you want to avoid repeated allocations.

## Model Propagation Helper

You can propagate the internal model one step with:

=== "Python"

    ```python
    x_next = mpc.propagateModel(xk, uk, x_next)
    x_next = mpc.propagateModel(k, xk, uk)  # the model of horizon step k
    ```

=== "C++"

    ```cpp
    mpc.propagateModel(xk, uk, x_next);
    mpc.propagateModel(k, xk, uk, x_next); // the model of horizon step k
    ```

Without a step index it uses the model of step 0.

## Practical Guidance

- Do not call `solve()` before `initializeSolver()`.
- If an option enables a constraint, call the corresponding setter before initialization.
- Fully configure the model, limits, weights, and references before calling `initializeSolver()`.
- QP matrix sparsity is fixed after initialization, so later updates must not introduce new nonzero structure.
- Runtime updates to model terms and weights must preserve the initialized QP sparsity pattern.
- If a model coefficient may become nonzero later, initialize with that structure already present, e.g. with a representative model set before `initializeSolver()`; with the sparse formulation you can instead pass `ModelSparsity::Full` (see [Model Entries](concepts/runtime-updates.md#model-entries-initial-nonzeros-or-full)).
- With the condensed formulation, the same holds for cost weights and constraint matrix entries (the sparse formulation tracks every one of them).
- To debug a suspected sparsity problem, call `isWithinSparsityPattern()` after `solve()` or `prepare()`.
- If you enable `slew_initial_input` or an input rate cost (`input_rate_cost`), provide the previous input before solving; after each successful solve, it is automatically set to the next input.
