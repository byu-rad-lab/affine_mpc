# Problem Formulation

This page defines the finite-horizon MPC problem solved by `affine_mpc`.

## Discrete-Time Affine Model

The system model is assumed to be discrete-time, affine, and time-invariant:

$$
\bm{x}_{k+1} = A \bm{x}_k + B \bm{u}_k + \bm{w},
$$

where $\bm{w}$ is the model offset.
It holds everything that does not depend on the state or input, such as gravity, the operating point of an affine approximation, or a disturbance estimate (see [Modeling Patterns](modeling-patterns.md)).

This is the default (`ModelVariation::TimeInvariant`).
With `Options::model`, each horizon step can instead have its own offset $\bm{w}_k$ (`TimeVaryingOffset`) or its own model (`TimeVarying`), $\bm{x}_{k+1} = A_k \bm{x}_k + B_k \bm{u}_k + \bm{w}_k$ for $k = 0, \dots, T-1$; the rest of this page is unchanged with $A_k$, $B_k$, $\bm{w}_k$ in place of $A$, $B$, $\bm{w}$ (see [QP Formulation](qp-formulation.md)), and with `TimeVarying` the output cost's $C_k$, $D_k$ in place of $C$, $D$ (see [Output Cost](#output-cost)).

## Base Problem

$$
\begin{align}
\min_{\bm{c}}
    &\quad J_x = \left\lVert \bm{x}_{\mathrm{ref},T} - \bm{x}_T \right\rVert^2_{Q_{\mathrm{f}}}
    + \sum_{k=1}^{T-1} \left\lVert \bm{x}_{\mathrm{ref},k} - \bm{x}_k \right\rVert^2_Q
    \\
\text{s.t.}
    &\quad \bm{x}_{k+1} = A \bm{x}_k + B \bm{u}_k + \bm{w} \\
    &\quad \bm{u}_k = g_k(\bm{c}_0, \dots, \bm{c}_{\eta-1}) \\
    &\quad \bm{u}_{\min} \leq \bm{c}_i \leq \bm{u}_{\max} \quad \\
\end{align}
$$

This generates a dynamically feasible input trajectory by minimizing state tracking error while respecting input limits.
$Q$ is diagonal; to weight combinations of states, use the [output cost](#output-cost) or change the state coordinates (see [Change of State Coordinates](modeling-patterns.md#change-of-state-coordinates)).
In `affine_mpc`, the parameterization mapping function $g_k$ is implemented with B-splines,
so saturating the control points saturates the entire input trajectory as well
(due to the convex hull property of B-splines).
A [custom basis](input-parameterization.md#custom-bases) has no such property, so its sampled inputs are always saturated instead.

#### Nomenclature

--8<-- "concepts/nomenclature.md:mpc-terms"

## Optional Terms

### Input Cost

The input cost is chosen with `Options::input_cost` (`InputCostMode`): `Off` (the default), `ControlPoints`, or `Trajectory`.
Both modes use the same diagonal weight $R$, set with `setInputWeights()` (it defaults to ones), and differ in where it is evaluated.

`InputCostMode::ControlPoints` weights the control points:

$$
J_u = \sum_{i=0}^{\eta-1} \left\lVert \bm{c}_{\mathrm{ref},i} - \bm{c}_i \right\rVert^2_R
$$

`InputCostMode::Trajectory` weights the sampled inputs $\bm{u}_k$ over the horizon:

$$
J_u = \sum_{k=0}^{T-1} \left\lVert \bm{u}_{\mathrm{ref},k} - \bm{u}_k \right\rVert^2_R
$$

In unconstrained LQR-style formulations,
an input penalty is typically used to regularize control effort,
whereas MPC can also enforce hard input limits directly without an input regularizing term.

**When you may want to use it:**

- You specifically want to minimize control effort or energy (a zero reference, the default)
- You want to stay near an equilibrium value $\bm{u}_e$ (`setReferenceInput()`)
- You have a reference input trajectory, perhaps from using differential flatness (`setReferenceInputTrajectory()` with `Trajectory`)

**Which mode to choose:**

The two modes are the same up to a scale when every control point influences the same number of samples (e.g. move-blocking with equal blocks of length $L$, where `Trajectory` with $R$ equals `ControlPoints` with $L R$).
They differ when control points influence different numbers of samples: move-blocking with unequal blocks (`Trajectory` weights each block by its length), geometric knots, and custom bases, whose coefficients may have no physical meaning.

- `ControlPoints` is the cheaper choice: it only adds to the diagonal of the cost matrix.
  Its reference is a set of control points (`setReferenceInputControlPoints()`), or a constant input (`setReferenceInput()`, B-splines only).
- `Trajectory` weights the input trajectory itself, so $R$ means the same thing for every parameterization, including a [custom basis](input-parameterization.md#custom-bases).
  Its reference is a sampled trajectory (`setReferenceInputTrajectory()`), which need not lie in the span of the basis, or a constant input (`setReferenceInput()`, for any basis).
  It adds a banded block to the cost matrix (dense for a custom basis), which costs a little more per solve.

Each mode keeps its own reference form, so the reference setter of the other mode throws `std::logic_error` (`RuntimeError` in Python).
Changing a reference only updates the QP vector $\bm{q}$; changing $R$ updates the cost matrix.

### Input Rate Cost

$$
J_{\Delta u} = \sum_{k=0}^{T-1} \left\lVert \bm{u}_k - \bm{u}_{k-1} \right\rVert^2_{R_\Delta}
$$

This penalizes changes of the sampled inputs, starting from the previous input $\bm{u}_{-1}$.
`Options::input_rate_cost` (`InputRateCostMode`) enables it on the sampled inputs as above (`Trajectory`) or on the control points (`ControlPoints`, below); set $R_\Delta$ with `setInputRateWeights()` (it defaults to ones).

With `ControlPoints`, a B-spline's control point differences take the place of the sampled changes:

$$
J_{\Delta c} = \left\lVert \bm{c}_0 - \bm{u}_{-1} \right\rVert^2_{R_\Delta}
    + \sum_{i=1}^{\eta-1} w_i \left\lVert \bm{c}_i - \bm{c}_{i-1} \right\rVert^2_{R_\Delta},
\qquad w_i = \frac{p}{t_{i+p} - t_i},
$$

with knots in samples, and $w_i = 1$ for degree 0 and for a jump (a knot of multiplicity $p + 1$).
The first term is the same as in `Trajectory`, since $\bm{c}_0 = \bm{u}_0$ for the clamped B-splines of the library.
The other terms are the control points of the derivative, $p (\bm{c}_i - \bm{c}_{i-1}) / (t_{i+p} - t_i)$, squared and weighted by their knot spans, a smoothing penalty on the spline as in P-splines.
So $R_\Delta$ means the same in both modes: without jumps, $J_{\Delta c} \geq J_{\Delta u}$, with equality for degree 0, and for degree 1 when every knot interval contains whole sample steps (e.g. integer knots).
It adds a tridiagonal block to the cost matrix instead of a banded one, and requires a B-spline (it throws `std::invalid_argument`, `ValueError` in Python, for a custom basis).
The previous input is stored after every solve that returns `Success` or `SolvedInaccurate`; call `setPreviousInput()` before the first solve, or after a failed solve if you applied a different input.

**When you may want to use it:**

- You want smooth inputs, e.g. to limit actuator wear or excite fewer high-frequency modes, without the hard limit of a slew rate constraint
- You compare parameterizations: like $R$ with `InputCostMode::Trajectory`, $R_\Delta$ with `Trajectory` acts on the sampled inputs, so it penalizes the same input change equally for every basis, including a [custom basis](input-parameterization.md#custom-bases)
- You want a smoothing penalty on the spline itself (`ControlPoints`), which also bounds the sampled cost from above

### State and Output Tracking

`Options::state_output_cost` (`StateOutputCostMode`) chooses what the problem tracks: the states (`States`, the default), the [outputs](#output-cost) (`Outputs`), both (`StatesAndOutputs`), or neither (`Off`).
Each tracked kind has a stage cost and a terminal cost at $k = T$ that replaces the stage cost there:

| Mode               | Stage costs                         | Terminal weights (defaults)                                     |
| ------------------ | ----------------------------------- | --------------------------------------------------------------- |
| `States`           | $Q$ on $\bm{x}_1, \dots, \bm{x}_{T-1}$ | $Q_{\mathrm{f}} = Q$                                             |
| `Outputs`          | $W$ on $\bm{y}_0, \dots, \bm{y}_{T-1}$ | $W_{\mathrm{f}} = W$, $Q_{\mathrm{f}} = 0$                        |
| `StatesAndOutputs` | both                                | $Q_{\mathrm{f}} = Q$, $W_{\mathrm{f}} = W$                        |
| `Off`              | none                                | $Q_{\mathrm{f}} = 0$                                             |

The terminal state cost exists in every mode, so `setStateWeightsTerminal()` and the state references work in every mode; without tracked states, only $\bm{x}_{\mathrm{ref},T}$ is used (set it alone with `setReferenceStateTerminal()`).
`setStateWeights()` throws unless the states are tracked, and the output setters throw unless the outputs are.
`setStateWeights()` also sets $Q_{\mathrm{f}} = Q$, and `setOutputWeights()` also sets $W_{\mathrm{f}} = W$, so set a different terminal weight after them.
Without tracked states, the stage state cost's work is skipped rather than computed with zero weights.
`num_outputs` must be positive exactly when the outputs are tracked, so turning on outputs means choosing whether the states stay tracked.

**When you may want each mode:**

- `Outputs`: you track a combination of states, such as a position, and leave the rest free
- `StatesAndOutputs`: you track outputs and keep the states near an operating point with a small $Q$
- `Off`: your objective is only a [linear cost](#linear-cost), an input cost, or a terminal cost (e.g. reach a target set by $Q_{\mathrm{f}}$ with little input), with constraints

### Linear Cost

$$
J_\ell = \sum_{k=1}^{T} \bm{q}_{x,k}^\T \bm{x}_k + \sum_{k=0}^{T-1} \bm{q}_{u,k}^\T \bm{u}_k
$$

Enable it with `use_linear_cost` and set it with `setLinearCostState()` and `setLinearCostInput()` (constant over the horizon) or `setLinearCostStateTrajectory()` and `setLinearCostInputTrajectory()` (one vector per step); it defaults to zero.
A linear cost pulls in one direction instead of toward a reference: it only changes the QP vector $\bm{q}$, so updating it never makes the solver refactor, even at every solve.
It adds to the quadratic terms as written: with a scalar state, $Q x^2 + q x$ is smallest at $x = -q / (2 Q)$, and approximating a cost by its gradient $\bm{g}$ at an operating point uses $\bm{q} = \bm{g}$.

**When you may want to use it:**

- You want to minimize a resource that is linear in the inputs, such as fuel or energy for an input that keeps one sign, possibly with a price that changes over the horizon
- You want to maximize progress or a state within its limits, e.g. a speed or the distance along a path, alongside the tracking terms
- You approximate a nonlinear cost by its gradient at the operating point

!!! warning

    A direction with only a linear cost must be bounded by constraints, or the QP is unbounded.
    OSQP also converges slowly on such directions, so add a small quadratic term on them, such as an input rate cost, which also avoids inputs that jump between their limits.

### Output Cost

$$
J_y = \sum_{k=0}^{T-1} \left\lVert \bm{y}_{\mathrm{ref},k} - \bm{y}_k \right\rVert^2_W
+ \left\lVert \bm{y}_{\mathrm{ref},T} - \bm{y}_T \right\rVert^2_{W_{\mathrm{f}}},
\qquad
\bm{y}_k = C \bm{x}_k + D \bm{u}_k,
\quad
\bm{y}_T = C \bm{x}_T
$$

Track the outputs with `state_output_cost` (`Outputs` or `StatesAndOutputs`, see [State and Output Tracking](#state-and-output-tracking)), set `num_outputs` ($n_y$), and set the outputs with `setOutputMatrices(C)`.
With `use_output_feedthrough`, the outputs also have a direct feedthrough $D$ of the inputs, set with `setOutputMatrices(C, D)`.
Most outputs depend on the states alone, and without `use_output_feedthrough` no entries for $D$ are added to the QP, which `ModelSparsity::Full` would otherwise track (and OSQP pay for) although they stay zero.
Set the diagonal weight $W$ with `setOutputWeights()` (it defaults to ones, and also sets $W_{\mathrm{f}}$), the terminal weight $W_{\mathrm{f}}$ with `setOutputWeightsTerminal()`, and the references $\bm{y}_{\mathrm{ref},0}, \dots, \bm{y}_{\mathrm{ref},T}$ with `setReferenceOutput()` or `setReferenceOutputTrajectory()`.
$\bm{x}_0$ is the measured state, so the $k = 0$ term acts only through $D \bm{u}_0$, and the terminal output $\bm{y}_T$ has no input.
The terminal output cost keeps $\bm{u}_{T-1}$, which reaches only $\bm{x}_T$, from being free when nothing else weights $\bm{x}_T$.
A larger $W_{\mathrm{f}}$ weights arriving at the reference at the end of the horizon more.
A dense output weight $W = L L^\T$ needs no special support: use the outputs $L^\T C$ and $L^\T D$ with unit weights.

!!! note "A terminal weight from the DARE"

    The solution $P$ of the DARE for the output stage cost (`solveDARE(A, B, C^T diag(W) C, R)` when $D = 0$) is the cost after the horizon, including the stage cost at $k = T$.
    To use it, set $Q_{\mathrm{f}} = P$ with `setStateWeightsTerminal()` and $W_{\mathrm{f}} = 0$ with `setOutputWeightsTerminal()`; with the default $W_{\mathrm{f}} = W$, the last step is counted twice.

**When you may want to use it:**

- You track a quantity that is a combination of states, such as an end-effector position or a look-ahead point, without changing the state coordinates (which would also change the model, references, and limits)
- An output depends on the input directly ($D \neq 0$, `use_output_feedthrough`): an acceleration, a force, or a power, which no change of state coordinates gives
- You want to weight combinations of inputs (rows of $D$ with $C = 0$), such as the total and differential thrust of two actuators, or reproduce an LQR cost with state-input cross terms

$C$ and $D$ are part of the model, so they follow the same sparsity rule as $A$ and $B$ (`ModelSparsity`, see [Runtime Updates](runtime-updates.md#model-entries-initial-nonzeros-or-full)): with the default `InitialNonzeros`, an entry that may become nonzero later must be nonzero when the solver is initialized.
In the sparse formulation, the output cost then adds only the entries its nonzero columns reach, e.g. one entry per step for the stretch $x_1 - x_2$; with `ModelSparsity::Full` it tracks a dense $n \times n$ block per step, and with `use_output_feedthrough` the input blocks of every entry of $D$.
Changing $C$, $D$, or $W$ updates the cost matrix and makes OSQP refactor, like a weight change; changing a reference only updates $\bm{q}$.

**Outputs of a nonlinear model.**
For an output $\bm{y} = h(\bm{x}, \bm{u})$ (e.g. an end-effector position whose Jacobian changes with the joint angles), use its affine approximation at the operating point $(\bm{x}_{\mathrm{p}}, \bm{u}_{\mathrm{p}})$, like the model:

$$
\bm{y} \approx C \bm{x} + D \bm{u} + \bm{w}_y,
\qquad
C = \frac{\partial h}{\partial \bm{x}},
\quad
D = \frac{\partial h}{\partial \bm{u}},
\quad
\bm{w}_y = h(\bm{x}_{\mathrm{p}}, \bm{u}_{\mathrm{p}}) - C \bm{x}_{\mathrm{p}} - D \bm{u}_{\mathrm{p}}
$$

The states, inputs, and the model stay in absolute coordinates, as with the model offset $\bm{w}$.
The output offset $\bm{w}_y$ only shifts the reference, since $\bm{y}_{\mathrm{ref}} - (C \bm{x} + D \bm{u} + \bm{w}_y) = (\bm{y}_{\mathrm{ref}} - \bm{w}_y) - (C \bm{x} + D \bm{u})$, so the output cost has no offset term: pass $\bm{y}_{\mathrm{ref}} - \bm{w}_y$ to `setReferenceOutput()`, or $\bm{y}_{\mathrm{ref},k} - \bm{w}_{y,k}$ for each step to `setReferenceOutputTrajectory()`, which only updates $\bm{q}$.
With $D = 0$ (no `use_output_feedthrough`), drop the $D$ terms.
Update $C$ and $D$ with the model when the operating point changes, and initialize with a representative $C$ and $D$ whose entries are nonzero wherever they may become nonzero later (e.g. a Jacobian entry that is zero at some angle).

**Time-varying outputs.**
With a time-varying model (`ModelVariation::TimeVarying`), each step also has its own outputs, $\bm{y}_k = C_k \bm{x}_k + D_k \bm{u}_k$ and $\bm{y}_T = C_T \bm{x}_T$, e.g. the Jacobians of $h$ along the same predicted trajectory as $A_k$ and $B_k$.
Set them with `setOutputMatrices(k, C)` ($k = 0, \dots, T$) or `setOutputMatricesTrajectory(C_traj)` ($C_0, \dots, C_T$), or with a feedthrough with `setOutputMatrices(k, C, D)` ($k < T$) or `setOutputMatricesTrajectory(C_traj, D_traj)`; the setters without `k` set the same matrices at every step.
Each step's offset $\bm{w}_{y,k}$ goes into its reference, $\bm{y}_{\mathrm{ref},k} - \bm{w}_{y,k}$.
As for the model, set the same representative $C$ and $D$ at every step before initialization (the sparse formulation tracks the union over every step at every step, the condensed formulation only the products at initialization; see [Model Entries](runtime-updates.md#model-entries-initial-nonzeros-or-full)), and a change of any step rebuilds the cost matrix.


### Input Trajectory Saturation Constraint

$$
\bm{u}_{\min} \leq \bm{u}_k \leq \bm{u}_{\max} \quad k=0,\dots,T-1
$$

The input limits are always enforced, and `input_bounds` chooses how.
The default, `InputBoundMode::ControlPoints` (`InputBoundMode.ControlPoints` in Python), saturates the control points only, which saturates the entire input trajectory due to the convex hull property of B-splines.
However, when the spline does not pass through its control points at the sample times, it becomes harder for the parameterization to utilize the full input range (it essentially becomes flattened).
This happens for any degree higher than 1, and for degree 1 when an active knot is not an integer.
`InputBoundMode::Trajectory` saturates the evaluated inputs instead, which adds more optimization constraints, but it lets the control points leave the input saturation range while the evaluated inputs remain saturated.
`InputBoundMode::Refined` lies between the two: it saturates the control points of a refined representation of the same input curve (after knot insertion), which still saturates the entire input trajectory but stays much closer to the limits than the original control points.

![Cubic spline with the same shape scaled to fit input limits [0, 1] two ways. When the control points are saturated the sampled inputs stay well inside the limits, and when every sample is saturated the control points leave the limits while the samples reach them.](../assets/input-parameterization/degree3-saturation.svg)
Saturating the control points (left) versus every sample (right) of a cubic spline.
Only the samples are constrained, so the continuous spline may cross a limit between samples.

Each constraint bounds one quantity from both sides (a lower and an upper limit), so it is one row of the QP's constraint matrix.
How many constraints are added depends on the degree $p$:

- $p = 0$: `Trajectory` is the same as `ControlPoints`, since the control points are the evaluated inputs.
- $p = 1$: the spline is linear between knots, so only the samples $\lfloor t \rfloor$ and $\lceil t \rceil$ adjacent to each active knot $t$ are constrained (duplicates removed).
  This is exactly equivalent to constraining every sample and adds at most $\min(T, 2\eta - 2)$ constraints per input.
  With integer knots it is the same as saturating the control points.
- $p > 1$: every sample $k = 0, \dots, T-1$ is constrained.
- A [custom basis](input-parameterization.md#custom-bases) always constrains every sample, whatever `input_bounds` is.

With $p > 1$, `Trajectory` adds a constraint for every sample, so it can make OSQP slower on long horizons.
`Refined` adds about $\max(K, 2(\eta - p)) + p$ constraints per input instead, where $K$ is `min_refined_intervals`, the minimum number of knot intervals across the horizon in the refined representation, and it uses the `Trajectory` constraints whenever those are not more; for $p \le 1$ it is the same as `Trajectory`, and a custom basis constrains every sample.
See [Input Bounds](input-parameterization.md#input-bounds) for how the refined control points are built and how to choose $K$.

![Degree 1 spline with active knots at 0, 2.5, 6.5, and 12 and input limits [0, 1]. Saturating the control points keeps the samples next to the non-integer knots off the limits, while saturating only the knot-adjacent samples lets the control points leave the limits so the samples reach them.](../assets/input-parameterization/degree1-saturation.svg)
Saturating the control points (left) versus the knot-adjacent samples (right) of a degree 1 spline with non-integer knots.

**When you may want to use it:**

- When using a spline with degree higher than 1 to prevent input trajectory flattening
- When using a linear spline (degree 1) with non-integer knots

See [Input Parameterization](input-parameterization.md) for more details on B-splines.

### State Saturation Constraint

$$
\begin{gather}
\underbrace{\bm{x}_{\min} \leq \bm{x}_k \leq \bm{x}_{\max}}_{\text{hard}}
\quad \text{OR} \quad
\underbrace{\bm{x}_{\min} - \bm{s}_x \leq \bm{x}_k \leq \bm{x}_{\max} + \bm{s}_x, \quad \bm{s}_x \geq \mathbf{0}}_{\text{soft}}
\quad k=1,\dots,T \\
J_s = \bm{\rho}_{x,1}^\T \bm{s}_x + \left\lVert \bm{s}_x \right\rVert^2_{\diag(\bm{\rho}_{x,2})} \quad \text{(soft only)}
\end{gather}
$$

`state_bounds` chooses whether and how the states are bounded: `StateBoundMode::Off` (the default), `Hard`, or `Soft` (`StateBoundMode.Hard` and so on in Python).
Set the limits with `setStateLimits(x_min, x_max)`.

Often only a few states need limits (e.g. roll and pitch of a quadrotor with 12 states).
List them in `bounded_states`; the limits then have one entry per listed state.
Every bounded state adds one constraint per horizon step, and with the condensed formulation each is dense, so bounding only the states that need it keeps the QP much smaller (in one 12-state example, bounding 2 states through infinite limits on the other 10 made the condensed solves 12 to 14 times slower than no state bounds at all).

#### Hard

**When you may want to use it:**

- Your system has physical state limits
- You want to provide extra stability (e.g., setting roll limits for an aircraft)

!!! danger

    If your current state starts outside of the state limits,
    perhaps due to a disturbance,
    then hard bounds can cause the solver to immediately fail.
    Soft bounds avoid this.

#### Soft

One slack per bounded state, shared over the horizon, may widen both of its limits at the cost $J_s$, set with `setStateBoundPenalties(l1, l2)` (there is no default).
The slack is the largest violation of its state over the horizon.

- The L1 penalty $\bm{\rho}_{x,1}$ is exact: when it exceeds the bound's Lagrange multiplier, the solution equals the hard-bound solution whenever the limits can be met, and the limits are only violated when they can not.
- The L2 penalty $\bm{\rho}_{x,2}$ alone always allows a small violation of an active limit (smaller for a larger penalty).
  With the L1 penalty it does not change the solution while the limits can be met.
- OSQP converges much faster with an L2 penalty on the scale of the state weights or larger: in one condensed example, an L1 penalty of 10 with an L2 penalty of 0.01 took about 1750 iterations, and with an L2 penalty of 100 it took about 500, against about 400 with hard bounds.
  A very large L1 penalty also slows OSQP.
- Polishing (in the solver settings) makes the solution match the hard-bound solution to round-off when the limits can be met.

**When you may want to use it:**

- Disturbances or model error can push the state past a limit, where hard bounds would make the problem infeasible
- Some limits are preferences rather than physical boundaries

### Initial Input Slew Rate Constraint

$$
|\bm{u}_0 - \bm{u}_{{-}1}| \leq \bm{u}_{0,\mathrm{slew}}
$$

This constrains the difference between the previous input and the first input in the horizon $\bm{u}_0$
(which is the next to apply).

**When you may want to use it:**

- Your system is physically limited in how fast it can change inputs

### Slew Rate Constraint

$$
|\bm{u}_k - \bm{u}_{k-1}| \leq \bm{u}_{\mathrm{slew}} \quad k=1,\dots,T-1
$$

This limits how much each input may change from one sample step to the next over the horizon.
The limit $\bm{u}_{\mathrm{slew}}$ (`setSlewRate()`) is in units of the input per sample step, not per second, so multiply a rate per second by the sample time.
The change from the previous input, $\bm{u}_0 - \bm{u}_{-1}$, has its own limit (see [above](#initial-input-slew-rate-constraint)); enable both for a limit on every change.

`slew_bounds` chooses whether and how the limit is enforced: `SlewBoundMode::Off` (the default), `ControlPoints`, or `Trajectory` (`SlewBoundMode.ControlPoints` and so on in Python).
The limit means the same in both modes, as the input limits do with `input_bounds`.

- `ControlPoints` bounds the differences of consecutive control points, one constraint per difference, as

    $$
    |\bm{c}_i - \bm{c}_{i-1}| \leq \lambda_i \bm{u}_{\mathrm{slew}} \quad i=1,\dots,\eta-1,
    \qquad
    \lambda_i = \frac{\tau_{i+p} - \tau_i}{p} \quad (\lambda_i = 1 \text{ for } p = 0),
    $$

    with the knots in samples.
    The derivative of a degree $p$ B-spline is a degree $p-1$ B-spline with control points $(\bm{c}_i - \bm{c}_{i-1}) / \lambda_i$, so by the convex hull property these bounds keep the slope, and so every sampled change, within the limit.
    They are exact for $p = 0$ (each change is zero or one difference) and for $p = 1$ when every knot interval contains a whole sample step, e.g. integer knots one or more samples apart.
    Otherwise they are sufficient but conservative: the sampled changes stay inside the limit, but may not reach it.
    Where $p + 1$ knots coincide (a jump, e.g. a double knot for $p = 1$), $\lambda_i = 0$, which forbids the jump; fewer repeated knots (a kink for $p \geq 2$) keep $\lambda_i > 0$.
    It requires a B-spline parameterization: with a [custom basis](input-parameterization.md#custom-bases), differences of the coefficients do not bound input changes, so the MPC rejects it at construction.

- `Trajectory` bounds every sampled change $\bm{u}_k - \bm{u}_{k-1}$, $T-1$ constraints per input, banded for B-splines and dense for a custom basis.
  Where the `ControlPoints` constraints are already exact ($p = 0$, and $p = 1$ with a whole sample step in every knot interval), it uses them instead.
  It is the only mode for a custom basis, and it omits the changes whose basis row norm is at most $10^{-9}$ times the largest.
  As with `Trajectory` input bounds, its many constraints can make OSQP slower on long horizons.

**When you may want to use it:**

- Your system is physically limited in how fast it can change inputs
- You want to smooth the input trajectory or avoid large input steps

### General Linear Constraints

$$
\bm{h}_{\min} \leq H_x \bm{x}_k + H_u \bm{u}_k \leq \bm{h}_{\max} \quad k=0,\dots,T-1,
\qquad
\bm{h}_{\mathrm{f},\min} \leq H_{\mathrm{f}} \bm{x}_T \leq \bm{h}_{\mathrm{f},\max}
$$

Set `num_general_constraints_hard` and `num_general_constraints_soft` to constrain linear combinations of the state and input at every step, with `setGeneralConstraintsHard(Hx, Hu, h_min, h_max)` and `setGeneralConstraintsSoft(Hx, Hu, h_min, h_max)`, and `num_terminal_constraints_hard` and `num_terminal_constraints_soft` to constrain the final predicted state, with `setTerminalConstraintsHard(Hf, hf_min, hf_max)` and `setTerminalConstraintsSoft(Hf, hf_min, hf_max)`.
This is the usual stage and terminal split: $\bm{x}_0$ is the measured state passed to `solve()`, so the $k = 0$ constraints limit $\bm{u}_0$ given $\bm{x}_0$, each predicted state $\bm{x}_k$ with $k \geq 1$ is paired with $\bm{u}_k$, and $\bm{x}_T$ (which has no input) is covered by the terminal constraints.
Pass `-inf` or `inf` for a side without a bound.
Rows of the identity in $H_x$ with $H_u = 0$ (plus the same terminal rows) give state limits, and $H_x = 0$, $H_u = I$ limits every sampled input.

The soft constraints are softened as `StateBoundMode::Soft` softens the state bounds.
The soft constraints have their own matrices and bounds, marked with a breve: $\breve{H}_x$, $\breve{H}_u$, $\breve{\bm{h}}_{\min}$, $\breve{\bm{h}}_{\max}$, $\breve{H}_{\mathrm{f}}$, $\breve{\bm{h}}_{\mathrm{f},\min}$, and $\breve{\bm{h}}_{\mathrm{f},\max}$, and are used alongside the hard ones.
Each soft constraint $i$ has a slack, $s_{h,i}$ shared over the horizon or $s_{\mathrm{f},i}$, that may widen both of its bounds,

$$
\breve{h}_{\min,i} - s_{h,i} \leq (\breve{H}_x \bm{x}_k + \breve{H}_u \bm{u}_k)_i \leq \breve{h}_{\max,i} + s_{h,i},
\qquad
\breve{h}_{\mathrm{f},\min,i} - s_{\mathrm{f},i} \leq (\breve{H}_{\mathrm{f}} \bm{x}_T)_i \leq \breve{h}_{\mathrm{f},\max,i} + s_{\mathrm{f},i},
\qquad
s_{h,i}, s_{\mathrm{f},i} \geq 0,
$$

at the cost $\bm{\rho}_{h,1}^\T \bm{s}_h + \lVert \bm{s}_h \rVert^2_{\diag(\bm{\rho}_{h,2})}$ over the soft general constraints, and likewise for $\bm{s}_{\mathrm{f}}$.
Set the penalties with `setGeneralConstraintPenalties(l1, l2)` and `setTerminalConstraintPenalties(l1, l2)`, one entry per soft constraint (there is no default).
They act as for the [soft state bounds](#soft): a large enough L1 penalty keeps the constraints exact while they can be met, and an L2 penalty helps OSQP converge.
Both counts default to zero, so constraints are hard unless you choose otherwise.
Soften the constraints that involve the states and can become impossible to meet; a constraint on the inputs only does not depend on the state, but it can still conflict with the input limits, another input constraint, or the slew rates (the initial slew rate depends on the previous input), so soften it only if such a conflict is possible, since softening adds rows.

Changing a constraint matrix ($H_x$, $H_u$, $H_{\mathrm{f}}$, or their soft counterparts) rebuilds QP matrices and makes OSQP refactor, like a model change; changing only the bounds is cheap.
With the condensed formulation, as with the model, an entry of these matrices that may become nonzero later must be nonzero when the solver is initialized; the sparse formulation keeps every entry in its sparsity pattern (see [Runtime Updates](runtime-updates.md)).

**When you may want to use it:**

- Limits on outputs or combinations of states, e.g. $y = C\bm{x}$ within bounds
- Constraints that couple states and inputs, e.g. a power or friction-cone limit linearized at the operating point
- Terminal constraints, e.g. reaching a target set at the end of the horizon
- Soft constraints, when disturbances or model error can make a hard constraint impossible to meet (terminal constraints are the most exposed, since they must hold after the whole horizon)

!!! danger

    A constraint without an input part (a zero row of $H_u$) is not applied at $k = 0$, so it does not constrain the measured state $\bm{x}_0$,
    but it applies to $\bm{x}_1$, which $\bm{u}_0$ may not be able to bring within its limits, as with hard state bounds.
    Softening it avoids this.
    OSQP can also need many iterations when more constraints are active than there are control points.

### Terminal Cost

$$
\left\lVert \bm{x}_{\mathrm{ref},T} - \bm{x}_T \right\rVert^2_{Q_{\mathrm{f}}},
\qquad
Q_{\mathrm{f}} = P_\infty
$$

The terminal weight $Q_{\mathrm{f}}$ equals $Q$ by default (zero without tracked states) and can be set as its diagonal or as any symmetric positive semidefinite matrix with `setStateWeightsTerminal(Qf)` (or `setStateWeights(Q_diag, Qf)`), in every `StateOutputCostMode`.
The usual dense choice is the solution $P_\infty$ of the discrete algebraic Riccati equation (DARE),

$$
P_\infty = A^\T P_\infty A - A^\T P_\infty B \left(R + B^\T P_\infty B\right)^{-1} B^\T P_\infty A + Q,
$$

which `solveDARE(A, B, Q, R)` computes.
$\bm{x}^\T P_\infty \bm{x}$ is the cost-to-go of the unconstrained infinite-horizon regulator with the same weights,
so the terminal cost stands in for the cost after the horizon, which a diagonal $Q_{\mathrm{f}}$ (e.g. $Q_{\mathrm{f}} = Q$) ignores.
The equation weights every sampled input with $R$, as `InputCostMode::Trajectory` does; with `ControlPoints`, pass the per-sample equivalent of the control point weight, roughly $R \, \eta / T$ for $\eta$ control points spread evenly over $T$ steps.
$R$ must be positive definite, so without an input cost use a small $R$ that reflects how cheap the input is.
$P_\infty$ includes the stage cost at $k = T$, so it replaces the terminal output cost too: with tracked outputs, set $W_{\mathrm{f}} = 0$ (see [Output Cost](#output-cost)).

**When you may want to use it:**

- The horizon ends before the state settles, so the predicted trajectory is cut off mid-transient
- You want a shorter horizon (less work per step) without the loss of tracking that a shorter horizon with $Q_{\mathrm{f}} = Q$ brings
- The weights should account for how the states are coupled near the reference (the off-diagonal entries of $P_\infty$)

!!! warning

    $P_\infty$ assumes the controller after the horizon is unconstrained.
    When constraints are active through the horizon (e.g. inputs saturating through a large step),
    the terminal cost underestimates the remaining cost, and a short horizon with $Q_{\mathrm{f}} = P_\infty$ can plan maneuvers the limits can not recover from and destabilize the system.
    Choose the horizon long enough to cover the part of the transient with active constraints, and shorten it only where the constraints are inactive near its end.
    Without a terminal constraint, neither choice of $Q_{\mathrm{f}}$ guarantees stability.

The model is an affine approximation that changes with the operating point, but $P_\infty$ need not follow it:
compute it at a representative operating point, prefer the larger cost-to-go when the operating envelope is wide (stability arguments need the terminal cost to be at least the cost-to-go near the reference), and recompute it when the operating region or the weights change, not at every step.
With a time-varying model, the cost after the horizon follows the model near its end, so compute $P_\infty$ from the last step's $A_{T-1}$ and $B_{T-1}$ (or a representative model there); the library does not update $Q_{\mathrm{f}}$ when the model changes.
`solveDARE()` and the validation of a dense $Q_{\mathrm{f}}$ allocate.

A dense $Q_{\mathrm{f}}$ costs little: in the condensed formulation, one more product with the $n$ rows of $S$ for $\bm{x}_T$ whenever the weights or the model change, and in the sparse formulation the entries of the terminal state block of $P$ above its diagonal.
In both formulations, the off-diagonal entries of $Q_{\mathrm{f}}$ follow the initial nonzeros of $P$, so set a representative dense $Q_{\mathrm{f}}$ before `initializeSolver()` if one will be set later (see [Runtime Updates](runtime-updates.md)).
The sparse formulation leaves the terminal block out with a diagonal $Q_{\mathrm{f}}$, since its tracked zeros would cost the solver's factorization fill in that block.

## From MPC to QP

The next two pages provide the missing steps:

1. [Input Parameterization](input-parameterization.md) derives the parameterization basis matrix $\Psi^p(\bm{\tau})$.
1. [QP Formulation](qp-formulation.md) stacks the prediction model and converts the full MPC problem into quadratic-program form.
