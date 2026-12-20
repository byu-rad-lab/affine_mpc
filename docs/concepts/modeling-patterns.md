# Modeling Patterns

`affine_mpc` takes an affine model $\bm{x}_{k+1} = A \bm{x}_k + B \bm{u}_k + \bm{w}$ and absolute inputs, states, limits, and references.
Several common control problems fit this form without any special library support.
This page collects those patterns.

## Operating Points

To control a nonlinear plant $\bm{x}_{k+1} = f(\bm{x}_k, \bm{u}_k)$ near an operating point $(\bm{x}_{\mathrm{p}}, \bm{u}_{\mathrm{p}})$, approximate it there with its first-order (affine) Taylor expansion:

$$
\begin{align}
\bm{x}_{k+1} &\approx f(\bm{x}_{\mathrm{p}}, \bm{u}_{\mathrm{p}}) + A (\bm{x}_k - \bm{x}_{\mathrm{p}}) + B (\bm{u}_k - \bm{u}_{\mathrm{p}}) \\
&= A \bm{x}_k + B \bm{u}_k + \underbrace{f(\bm{x}_{\mathrm{p}}, \bm{u}_{\mathrm{p}}) - A \bm{x}_{\mathrm{p}} - B \bm{u}_{\mathrm{p}}}_{\bm{w}},
\end{align}
$$

with $A = \partial f / \partial \bm{x}$ and $B = \partial f / \partial \bm{u}$ evaluated at $(\bm{x}_{\mathrm{p}}, \bm{u}_{\mathrm{p}})$.
All of the operating point goes into the model offset $\bm{w}$.
Inputs, input and state limits, and references stay in absolute coordinates, so there is nothing else to shift.
For a continuous-time model $\dot{\bm{x}} = f_{\mathrm{c}}(\bm{x}, \bm{u})$, compute $\bm{w}_{\mathrm{c}} = f_{\mathrm{c}}(\bm{x}_{\mathrm{p}}, \bm{u}_{\mathrm{p}}) - A_{\mathrm{c}} \bm{x}_{\mathrm{p}} - B_{\mathrm{c}} \bm{u}_{\mathrm{p}}$ the same way and pass it to `setModelContinuous2Discrete()`.

To update the approximation about a new operating point (e.g. the current state and the last applied input), set the new model before each solve.
This changes $A$ and $B$, so the QP matrices are rebuilt and refactored at the next solve (see [Runtime Updates](runtime-updates.md)).
[Model Update Strategies](model-updates.md) compares updating the model about the measured state after the measurement with updating it about a predicted state before the measurement, which lets `prepare()` do the rebuild ahead of time.

B-splines are a partition of unity, so a constant trim input $\bm{u}_{\mathrm{p}}$ is represented exactly by setting every control point to $\bm{u}_{\mathrm{p}}$, e.g. with `setReferenceInput(u_p)` (which requires an `input_cost` other than `Off`).

## Offset-Free Tracking

A constant model error or unmeasured disturbance causes steady-state tracking error.
The standard remedy is a disturbance model,

$$
\bm{x}_{k+1} = A \bm{x}_k + B \bm{u}_k + \bm{w}_{\mathrm{nom}} + B_{\mathrm{d}} \bm{d}_k,
$$

where an observer (your own, e.g. a Kalman filter on the state augmented with $\bm{d}$) estimates $\hat{\bm{d}}_k$ from measurements.
Before each solve, set the model offset to $\bm{w} = \bm{w}_{\mathrm{nom}} + B_{\mathrm{d}} \hat{\bm{d}}_k$ with `setModelOffsetDiscrete()` (or `setModelOffsetContinuous2Discrete()` for a continuous-time offset), which keeps $A$ and $B$ and so does not rebuild the QP matrices.
The MPC then predicts with the current disturbance estimate and removes the offset at steady state.
For an input disturbance, $B_{\mathrm{d}} = B$.

## Input Delay

If the plant applies each input $d$ steps after it is computed, augment the state with the inputs still in flight.
For a one-step delay, $\bm{x}_{k+1} = A \bm{x}_k + B \bm{u}_{k-1} + \bm{w}$, use the state $\bm{z}_k = (\bm{x}_k, \bm{u}_{k-1})$:

$$
\bm{z}_{k+1} =
\begin{bmatrix} A & B \\ 0 & 0 \end{bmatrix} \bm{z}_k
+ \begin{bmatrix} 0 \\ I \end{bmatrix} \bm{u}_k
+ \begin{bmatrix} \bm{w} \\ 0 \end{bmatrix}.
$$

Longer delays add one block of past inputs per step.
Pass the augmented state (the measured state and the inputs already sent) to `solve()`.
Give the input part of the state zero weight in `Q` (weights only need to be non-negative), and use the input limits as usual since $\bm{u}_k$ is still the decision.

## Change of State Coordinates

Weighting a combination of states, such as the stretch of a spring between two masses or an output $\bm{y} = C \bm{x}$, would take off-diagonal entries in the state weight $Q$.
The library keeps $Q$ diagonal, since off-diagonal entries make $P$ more work to build in the condensed formulation and add nonzeros to $P$ in the sparse formulation.
The [output cost](problem-formulation.md#output-cost) weights such combinations directly, at that cost; a change of state coordinates keeps the diagonal $Q$ instead.
Instead, change the state coordinates so that the combination is a state.

Choose a new state $\bm{z}$ whose coordinates include the combinations to weight, and form the invertible matrix $T$ with $\bm{z} = T \bm{x}$.
The model in $\bm{z}$ is

$$
\bm{z}_{k+1} = A_z \bm{z}_k + B_z \bm{u}_k + \bm{w}_z,
\qquad
A_z = T A T^{-1}, \quad B_z = T B, \quad \bm{w}_z = T \bm{w}.
$$

For a continuous-time model, transform $A_{\mathrm{c}}$, $B_{\mathrm{c}}$, and $\bm{w}_{\mathrm{c}}$ the same way before discretizing.
Then use $\bm{z}$ wherever the library takes a state:

1. Set the model $(A_z, B_z, \bm{w}_z)$, $Q$ for $\bm{z}$, the reference $T \bm{x}_{\mathrm{ref}}$, and the state limits for $\bm{z}$.
1. Pass $T \bm{x}_0$ to `solve()`.
1. Convert predicted states back with $\bm{x}_k = T^{-1} \bm{z}_k$ if you need them.
   Inputs are unchanged, and the logger records $\bm{z}$.

**Example.**
Two masses on a spring have the state $\bm{x} = (p_1, p_2, v_1, v_2)$.
To weight the stretch $p_1 - p_2$ and the position $p_2$, use $\bm{z} = (p_1 - p_2, p_2, v_1, v_2)$:

$$
T = \begin{bmatrix}
1 & -1 & 0 & 0 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}.
$$

**State limits.**
State limits apply to the coordinates of $\bm{z}$, such as the stretch and $p_2$ in the example, so where possible, choose $\bm{z}$ to include the quantities you need to limit.
To limit a quantity that is not a coordinate of $\bm{z}$, such as $p_1 = z_1 + z_2$, use [general and terminal constraints](problem-formulation.md#general-linear-constraints).
Hard constraints make the QP infeasible when the inputs can not keep the predicted states within them, for example when $\bm{u}_0$ can not bring $\bm{x}_1$ within them (see the warning there); make those soft (`num_general_constraints_soft` and `num_terminal_constraints_soft`) where that can happen.

**Terminal weight.**
A terminal weight $Q_{\mathrm{f}}$ for $\bm{x}$ becomes $T^{-\T} Q_{\mathrm{f}} T^{-1}$ for $\bm{z}$, which is dense in general (see [Terminal Cost](problem-formulation.md#terminal-cost)).
`solveDARE(A_z, B_z, Q, R)` with the weight $Q$ for $\bm{z}$ gives the terminal weight for $\bm{z}$ directly.

**Limitations:**

- $A_z$ and $B_z$ can have more nonzeros than $A$ and $B$, and in the sparse formulation the model entries are entries of the QP's constraint matrix (see [Runtime Updates](runtime-updates.md)).
- A change of state coordinates does not cover outputs that depend on the input, $\bm{y} = C \bm{x} + D \bm{u}$ with $D \neq 0$; use the [output cost](problem-formulation.md#output-cost) for those.

## Deviation Form for Other Bases

The patterns above use absolute inputs, which works because every built-in parameterization can hold a constant input.
A basis that decays to zero (e.g. Laguerre functions through `Parameterization.fromBasis()`, see [Custom Bases](input-parameterization.md#custom-bases)) can not, and is better used in deviation form $\tilde{\bm{u}} = \bm{u} - \bm{u}_{\mathrm{ss}}$, where $\bm{u}_{\mathrm{ss}}$ is the input that holds the plant at the reference in steady state.
The input settles to $\bm{u}_{\mathrm{ss}}$ as the basis decays, so this choice lets the prediction end at the reference.
This is a change of variables you can apply yourself:

1. Use the model offset $\bm{w} + B \bm{u}_{\mathrm{ss}}$ (or $\bm{w}_{\mathrm{c}} + B_{\mathrm{c}} \bm{u}_{\mathrm{ss}}$ before discretizing).
1. Use the input limits $\bm{u}_{\min} - \bm{u}_{\mathrm{ss}}$ and $\bm{u}_{\max} - \bm{u}_{\mathrm{ss}}$, and the input reference $\bm{u}_{\mathrm{ref}} - \bm{u}_{\mathrm{ss}}$.
   With general constraints, use the bounds $\bm{h}_{\min} - H_u \bm{u}_{\mathrm{ss}}$ and $\bm{h}_{\max} - H_u \bm{u}_{\mathrm{ss}}$.
   With a custom basis and `InputCostMode::ControlPoints`, `setReferenceInput()` is not available; the default zero coefficient reference corresponds to $\bm{u}_{\mathrm{ref}} = \bm{u}_{\mathrm{ss}}$.
1. Keep the slew rate unchanged, and pass $\bm{u}_{-1} - \bm{u}_{\mathrm{ss}}$ to `setPreviousInput()` for the initial slew rate and the input rate cost.
1. Keep the states, state limits, and `Q` unchanged.
1. Add $\bm{u}_{\mathrm{ss}}$ back to the results of `getNextInput()` and `getInputTrajectory()`.

Caveats:

- If $\bm{u}_{\mathrm{ss}}$ changes between solves (e.g. with the reference), redo steps 1 to 3 with the new value.
  For step 3, `solve()` stored the previous input relative to the old value, so call `setPreviousInput(u_applied - u_ss_new)`.
- The logger records $\tilde{\bm{u}}$, not $\bm{u}$.
- A reference that changes along the horizon would need a time-varying $\bm{u}_{\mathrm{ss},k}$, and so per-step offsets $\bm{w}_k$ (`ModelVariation::TimeVaryingOffset`, see [Usage](../usage.md#set-the-model)), and a time-varying shift of the inputs and their limits, which this pattern does not cover.
