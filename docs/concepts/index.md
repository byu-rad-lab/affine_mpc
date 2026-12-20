# Concepts

This section documents the mathematical structure behind `affine_mpc`.
It is shared between the C++ and Python interfaces.

## Supported Optimization Problem

`affine_mpc` assumes a discrete-time affine model, time-invariant by default

$$
\bm{x}_{k+1} = A \bm{x}_k + B \bm{u}_k + \bm{w},
$$

(or one model $A_k$, $B_k$, $\bm{w}_k$ per horizon step, chosen with `Options::model`), and solves a finite-horizon tracking MPC problem in which the dense input trajectory is parameterized by control points through some mapping
$\bm{u}_k = g_k(\bm{c}_0, \dots, \bm{c}_{\eta-1})$.
The same mathematical problem supports both library formulations, chosen with the `Formulation` argument of `MPC`:
the condensed formulation (the default) optimizes only the control points,
while the sparse formulation keeps the predicted states in the QP decision vector as well.

The library supports the following cost and constraint structure,
with several optional terms controlled by `Options` (labeled in $\textcolor{red}{\text{red}}$ below):

$$
\begin{align}
\min
    &\quad J =
        \left\lVert \bm{x}_{\mathrm{ref},T} - \bm{x}_T \right\rVert^2_{Q_{\mathrm{f}}} % terminal cost
        + \underbrace{
            \sum_{k=1}^{T-1} \left\lVert \bm{x}_{\mathrm{ref},k} - \bm{x}_k \right\rVert^2_Q
        }_{ \textcolor{red}{\text{state cost}} } \\
    &\qquad\quad + \:
        \underbrace{
            \sum_{i=0}^{\eta-1} \lVert \bm{c}_{\mathrm{ref},i} - \bm{c}_i \rVert^2_R
        }_{ \textcolor{red}{\text{control point cost}} }
        \quad \text{OR} \quad
        \underbrace{
            \sum_{k=0}^{T-1} \lVert \bm{u}_{\mathrm{ref},k} - \bm{u}_k \rVert^2_R
        }_{ \textcolor{red}{\text{input trajectory cost}} } \\
    &\qquad\quad + \:
        \underbrace{
            \lVert \bm{c}_0 - \bm{u}_{-1} \rVert^2_{R_\Delta}
            + \sum_{i=1}^{\eta-1} w_i \lVert \bm{c}_i - \bm{c}_{i-1} \rVert^2_{R_\Delta}
        }_{ \textcolor{red}{\text{control point rate cost}} }
        \quad \text{OR} \quad
        \underbrace{
            \sum_{k=0}^{T-1} \lVert \bm{u}_k - \bm{u}_{k-1} \rVert^2_{R_\Delta}
        }_{ \textcolor{red}{\text{input rate cost}} } \\
    &\qquad\quad + \:
        \underbrace{
            \sum_{k=0}^{T-1} \lVert \bm{y}_{\mathrm{ref},k} - (C \bm{x}_k + D \bm{u}_k) \rVert^2_W
            + \lVert \bm{y}_{\mathrm{ref},T} - C \bm{x}_T \rVert^2_{W_{\mathrm{f}}}
        }_{ \textcolor{red}{\text{output cost}} } \\
    &\qquad\quad + \:
        \underbrace{
            \sum_{k=1}^{T} \bm{q}_{x,k}^\T \bm{x}_k + \sum_{k=0}^{T-1} \bm{q}_{u,k}^\T \bm{u}_k
        }_{ \textcolor{red}{\text{linear cost}} } \\
    &\qquad\quad + \:
        \underbrace{
            \bm{\rho}_{x,1}^\T \bm{s}_x + \lVert \bm{s}_x \rVert^2_{\diag(\bm{\rho}_{x,2})}
        }_{ \textcolor{red}{\text{soft state bounds}} }
        + \underbrace{
            \bm{\rho}_{h,1}^\T \bm{s}_h + \lVert \bm{s}_h \rVert^2_{\diag(\bm{\rho}_{h,2})}
        }_{ \textcolor{red}{\text{soft general constraints}} } \\
    &\qquad\quad + \:
        \underbrace{
            \bm{\rho}_{\mathrm{f},1}^\T \bm{s}_{\mathrm{f}} + \lVert \bm{s}_{\mathrm{f}} \rVert^2_{\diag(\bm{\rho}_{\mathrm{f},2})}
        }_{ \textcolor{red}{\text{soft terminal constraints}} } \\
\text{w.r.t.}
    &\quad \bm{c}_0, \dots ,\bm{c}_{\eta-1},
        \quad
        \underbrace{
            \bm{x}_1, \dots, \bm{x}_T,
        }_{ \textcolor{magenta}{\text{sparse only}} } \\
    &\qquad\quad
        \underbrace{
            \bm{s}_x,
        }_{ \textcolor{red}{\text{soft state bounds}} }
        \quad
        \underbrace{
            \bm{s}_h,
        }_{ \textcolor{red}{\text{soft general constraints}} }
        \quad
        \underbrace{
            \bm{s}_{\mathrm{f}}
        }_{ \textcolor{red}{\text{soft terminal constraints}} } \\
\text{s.t.}
    &\quad \bm{x}_{k+1} = A \bm{x}_k + B \bm{u}_k + \bm{w} \\
    &\quad \bm{u}_k = g_k(\bm{c}_0, \dots, \bm{c}_{\eta-1}) \\
    &\quad \bm{u}_{\min} \leq \bm{c}_i \leq \bm{u}_{\max}
        \quad \text{OR} \quad
        \underbrace{
            \bm{u}_{\min} \leq \Omega \bm{c} \leq \bm{u}_{\max}
        }_{ \textcolor{red}{\text{refined input bounds}} }
        \quad \text{OR} \quad
        \underbrace{
            \bm{u}_{\min} \leq \bm{u}_k \leq \bm{u}_{\max}
        }_{ \textcolor{red}{\text{trajectory input bounds}} } \\
    &\quad \underbrace{
            \bm{x}_{\min} \leq \bm{x}_k \leq \bm{x}_{\max}
        }_{ \textcolor{red}{\text{hard state bounds}} }
        \quad \text{OR} \quad
        \underbrace{
            \bm{x}_{\min} - \bm{s}_x \leq \bm{x}_k \leq \bm{x}_{\max} + \bm{s}_x
        }_{ \textcolor{red}{\text{soft state bounds}} } \\
    &\quad \underbrace{
            |\bm{u}_0 - \bm{u}_{{-}1}| \leq \bm{u}_{0,\mathrm{slew}}
        }_{ \textcolor{red}{\text{initial slew rate}} } \\
    &\quad \underbrace{
            |\bm{c}_i - \bm{c}_{i-1}| \leq \lambda_i \bm{u}_{\mathrm{slew}}
        }_{ \textcolor{red}{\text{control point slew bounds}} }
        \quad \text{OR} \quad
        \underbrace{
            |\bm{u}_k - \bm{u}_{k-1}| \leq \bm{u}_{\mathrm{slew}}
        }_{ \textcolor{red}{\text{trajectory slew bounds}} } \\
    &\quad \underbrace{
            \bm{h}_{\min} \leq H_x \bm{x}_k + H_u \bm{u}_k \leq \bm{h}_{\max}
        }_{ \textcolor{red}{\text{hard general constraints}} } \\
    &\quad \underbrace{
            \breve{\bm{h}}_{\min} - \bm{s}_h \leq \breve{H}_x \bm{x}_k + \breve{H}_u \bm{u}_k \leq \breve{\bm{h}}_{\max} + \bm{s}_h
        }_{ \textcolor{red}{\text{soft general constraints}} } \\
    &\quad \underbrace{
            \bm{h}_{\mathrm{f},\min} \leq H_{\mathrm{f}} \bm{x}_T \leq \bm{h}_{\mathrm{f},\max}
        }_{ \textcolor{red}{\text{hard terminal constraints}} } \\
    &\quad \underbrace{
            \breve{\bm{h}}_{\mathrm{f},\min} - \bm{s}_{\mathrm{f}} \leq \breve{H}_{\mathrm{f}} \bm{x}_T \leq \breve{\bm{h}}_{\mathrm{f},\max} + \bm{s}_{\mathrm{f}}
        }_{ \textcolor{red}{\text{soft terminal constraints}} }
\end{align}
$$

The weighted norm used above is defined as $\: \left\lVert \bm{y} \right\rVert^2_M = \bm{y}^\T M \bm{y}$.
A breve marks the matrices and bounds of the soft constraints ($\breve{H}_x$ is `Hx` of `setGeneralConstraintsSoft()`).

??? info "How to enable each labeled term in code"

    Unlabeled terms are always present; each labeled term is enabled at construction by a field of `Options` (values are enum members in both interfaces, e.g. `InputCostMode::Trajectory` in C++ and `InputCostMode.Trajectory` in Python).
    The terminal cost is always present, but its weight $Q_{\mathrm{f}}$ defaults to $Q$ only when the states are tracked (zero with `Outputs` or `Off`); `setStateWeightsTerminal()` sets it in every mode.

    | `Options` field                 | Type                  | Choices                                                                                                                                                     |
    | ------------------------------- | --------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
    | `state_output_cost`             | `StateOutputCostMode` | `States` (default) → $\textcolor{red}{\text{state cost}}$<br>`Outputs` → $\textcolor{red}{\text{output cost}}$<br>`StatesAndOutputs` → both<br>`Off` → neither |
    | `num_outputs`                   | `int`                 | `0` (default), positive exactly when the outputs are tracked                                                                                                |
    | `use_output_feedthrough`        | `bool`                | `false` (default) → $D = 0$<br>`true` → $D$ in the $\textcolor{red}{\text{output cost}}$                                                                    |
    | `input_cost`                    | `InputCostMode`       | `Off` (default)<br>`ControlPoints` → $\textcolor{red}{\text{control point cost}}$<br>`Trajectory` → $\textcolor{red}{\text{input trajectory cost}}$         |
    | `input_rate_cost`               | `InputRateCostMode`   | `Off` (default)<br>`ControlPoints` → $\textcolor{red}{\text{control point rate cost}}$<br>`Trajectory` → $\textcolor{red}{\text{input rate cost}}$     |
    | `use_linear_cost`               | `bool`                | `false` (default)<br>`true` → $\textcolor{red}{\text{linear cost}}$                                                                                         |
    | `input_bounds`                  | `InputBoundMode`      | `ControlPoints` (default)<br>`Refined` → $\textcolor{red}{\text{refined input bounds}}$<br>`Trajectory` → $\textcolor{red}{\text{trajectory input bounds}}$ |
    | `slew_initial_input`            | `bool`                | `false` (default)<br>`true` → $\textcolor{red}{\text{initial slew rate}}$                                                                                   |
    | `slew_bounds`                   | `SlewBoundMode`       | `Off` (default)<br>`ControlPoints` → $\textcolor{red}{\text{control point slew bounds}}$<br>`Trajectory` → $\textcolor{red}{\text{trajectory slew bounds}}$ |
    | `state_bounds`                  | `StateBoundMode`      | `Off` (default)<br>`Hard` → $\textcolor{red}{\text{hard state bounds}}$<br>`Soft` → $\textcolor{red}{\text{soft state bounds}}$                             |
    | `num_general_constraints_hard`  | `int`                 | `0` (default)<br>`> 0` → $\textcolor{red}{\text{hard general constraints}}$                                                                                 |
    | `num_general_constraints_soft`  | `int`                 | `0` (default)<br>`> 0` → $\textcolor{red}{\text{soft general constraints}}$                                                                                 |
    | `num_terminal_constraints_hard` | `int`                 | `0` (default)<br>`> 0` → $\textcolor{red}{\text{hard terminal constraints}}$                                                                                |
    | `num_terminal_constraints_soft` | `int`                 | `0` (default)<br>`> 0` → $\textcolor{red}{\text{soft terminal constraints}}$                                                                                |

    The last field, `model` (`ModelVariation`), labels no term: it chooses one model at every step (`TimeInvariant`, the default), one offset $\bm{w}_k$ per step (`TimeVaryingOffset`), or one model $A_k$, $B_k$, $\bm{w}_k$ per step (`TimeVarying`); see [Usage](../usage.md#set-the-model).

--8<-- "concepts/nomenclature.md:mpc-terms"

## Section Guide

- [Problem Formulation](problem-formulation.md): explanation of cost and constraint functions and when to use them.
- [Input Parameterization](input-parameterization.md): supported parameterizations and how they are implemented through B-splines.
- [QP Formulation](qp-formulation.md): conversion from MPC to QP.
- [Runtime Updates](runtime-updates.md): OSQP sparsity rules and what may change between solves.
- [Modeling Patterns](modeling-patterns.md): operating points, offset-free tracking, input delay, changes of state coordinates, and deviation form.
- [Model Update Strategies](model-updates.md): when to update the model of a nonlinear plant relative to the state measurement, and where the library work goes in each case.

<!-- ## Practical Takeaway -->
<!---->
<!-- For day-to-day use, -->
<!-- the most important rules are: -->
<!---->
<!-- 1. Choose a parameterization and `Options` before constructing the MPC object. -->
<!-- 1. Set model, limits, weights, and references before calling `initializeSolver()`. -->
<!-- 1. After initialization, updates may change values but must not introduce new nonzero entries into the QP matrices tracked by OSQP. -->
<!---->
<!-- The deeper derivations on the following pages explain why these rules exist and how they map to the implementation. -->
