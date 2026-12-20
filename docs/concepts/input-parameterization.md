# Input Parameterization

## Motivation

We parameterize the input trajectory with a B-spline, which reduces the number of design variables in the MPC optimization.
For a fixed number of control points, the number of design variables contributed by the input trajectory is independent of the horizon length.

This can significantly reduce solve time for long horizons.
There is still computational cost in lengthening the horizon,
since the model must still be propagated across all horizon steps,
but the optimization search space can be much smaller than it would be without parameterization.

For example, a non-parameterized horizon with $T = 100$ steps and input dimension $m = 4$ yields at least $mT = 400$ input design variables.
If the same horizon is parameterized with only $\eta = 5$ control points,
that number drops to $m\eta = 20$.

Parameterization constrains how the input can vary over time, so the optimizer is solving over a smaller and more structured family of trajectories.
That is not necessarily a drawback.
B-splines are built from continuous polynomial segments, so they can produce smoother input trajectories and may reduce or eliminate the need for explicit slew-rate constraints in some applications.

This page gives the mathematical definition of the parameterization,
its sampled matrix form,
and the API-level factory methods provided by `Parameterization`.
Other bases, such as Laguerre functions, can be used through a sampled basis matrix (see [Custom Bases](#custom-bases)).

--8<-- "concepts/nomenclature.md"

## B-Splines

B-splines are continuous in nature, but the MPC input trajectory $\{\bm{u}_k\}_{k=0}^{T-1}$ is discrete.
We therefore define a spline over the interval $t \in [0, T-1]$ and evaluate it at the integer horizon indices.
We call the spline evaluated at every $t$ the input curve; the input trajectory samples it at the integer horizon indices.
The parameterized input trajectory is given by

$$
\bm{u}_k = \sum_{i=0}^{\eta-1}  \bm{c}_i \, b_i^p(k, \bm{\tau}),
$$

where $\bm{\tau}$ is a non-decreasing knot vector.
The spline is valid on the active interval $[\tau_p, \tau_{\mu-p-1}]$.
These two knots are called the boundary knots,
while the knots between them (excluding the boundary knots) are called interior knots.
We refer to the set of boundary and interior knots as the active knots since the valid evaluation interval includes the boundaries.
For MPC, we match the boundary knots with the boundary horizon indices so that the spline is defined at each horizon index $k$:

$$
\tau_p = 0,
\qquad
\tau_{\mu-p-1} = T-1.
$$

The basis functions are defined by the Cox-de Boor recursion formula.

For $p=0$

$$
b_i^0(k, \bm{\tau}) =
\begin{cases}
1 & \tau_i \le k < \tau_{i+1}, \\
0 & \text{otherwise},
\end{cases}
$$

and for $p>0$

$$
b_i^p(k, \bm{\tau}) =
\frac{k - \tau_i}{\tau_{i+p} - \tau_i} b_i^{p-1}(k, \bm{\tau})
+ \frac{\tau_{i+p+1} - k}{\tau_{i+p+1} - \tau_{i+1}} b_{i+1}^{p-1}(k, \bm{\tau}),
$$

with the convention that terms with zero denominators are treated as zero.

### Matrix Representation

The B-spline basis functions can be represented as a matrix $\Psi$ to conveniently convert from a stacked vector of
control points to a stacked input trajectory:

$$
\bm{u} = \Psi^p(\bm{\tau}) \, \bm{c}.
$$

What is especially convenient about the matrix representation is that the matrix is constant for a given degree and knot vector.
This library fixes the degree and knot vector upon construction of an MPC object, so the weights in $\Psi$ are computed once at construction and stored for faster evaluation.
This matrix form is the bridge from spline parameterization to the QP derivation.
The next concepts page uses it to write the predicted state trajectory and cost in quadratic form.

## Provided Factory Methods

![Comparison of move-blocking, linear interpolation, and clamped B-spline input parameterizations. Filled circles mark sampled horizon inputs, diamonds mark control points, and dashed vertical lines mark active knots.](../assets/input-parameterization/factory-methods.svg)
Comparison of the built-in parameterization factory methods for the same horizon and similar control-point values.
`moveBlocking()` produces piecewise-constant inputs,
`linearInterp()` produces piecewise-linear inputs,
and higher-degree `bspline()` produces smoother trajectories.
In all three cases, the optimizer chooses control points,
and the dense MPC input trajectory is obtained by evaluating the parameterization at the integer horizon indices.

### Move-Blocking

Move-blocking holds the input constant over the intervals between the change points.
It is the degree-zero special case of the B-spline framework.
The `Parameterization` class provides `moveBlocking()` for this purpose.

The two overloads are:

=== "Python"

    ```python
    param = Parameterization.moveBlocking(horizon_steps, num_control_points)
    param = Parameterization.moveBlocking(horizon_steps, change_points)
    ```

=== "C++"

    ```cpp
    auto param = Parameterization::moveBlocking(horizon_steps, num_control_points)
    auto param = Parameterization::moveBlocking(horizon_steps, change_points)
    ```

The first creates a uniform parameterization with equally sized blocks.
The second uses explicitly specified change points and therefore allows variable block widths.
The first change point must be $0$ and the minimum number of change points is 1, where the input trajectory would be constant.
When using the move-blocking factory method, the right boundary knot is internally appended to the list of change points to create the full knot vector.
The change points are the start indices of the blocks, so each one may be any sample from $0$ to $T-1$.
For example, `moveBlocking(10, [0, 1, 2])` gives one free input for each of the first three steps and holds the third until the end of the horizon, and change points $0, 1, \dots, T-1$ give one free input per step.

### Linear Interpolation

Linear interpolation is the degree-one special case.
The input becomes piecewise linear over the horizon.
The `Parameterization` class provides `linearInterp()` for this purpose.

The two overloads are:

=== "Python"

    ```python
    param = Parameterization.linearInterp(horizon_steps, num_control_points)
    param = Parameterization.linearInterp(horizon_steps, endpoints)
    ```

=== "C++"

    ```cpp
    auto param = Parameterization::linearInterp(horizon_steps, num_control_points)
    auto param = Parameterization::linearInterp(horizon_steps, endpoints)
    ```

The first creates equally spaced segment endpoints.
The second accepts custom endpoints, which allows variable segment lengths.
The first endpoint must be $0$ and the last $T-1$ to properly set the boundary knots.
The minimum number of endpoints is 2, being the boundaries of a single line segment.

### Clamped B-Spline

The general `bspline()` factory method creates clamped B-splines of the specified degree.
In the full knot vector, the first and last knots have multiplicity $p+1$, so the trajectory starts at the first control point and ends at the last.

The two overloads are:

=== "Python"

    ```python
    param = Parameterization.bspline(horizon_steps, degree, num_control_points)
    param = Parameterization.bspline(horizon_steps, degree, active_knots)
    ```

=== "C++"

    ```cpp
    auto param = Parameterization::bspline(horizon_steps, degree, num_control_points)
    auto param = Parameterization::bspline(horizon_steps, degree, active_knots)
    ```

The first creates a uniform clamped spline.
The second accepts custom active knots, which allows nonuniform knot spacing.
The active knot vector must include at least the two boundary entries $0$ and $T-1$ so that the spline is valid over the MPC horizon.
Boundary knots within $10^{-9} T$ of $0$ or $T-1$ (round-off from computing the knots) are snapped to those values.

### Geometric Knots

The factories that take a number of control points (`moveBlocking()`, `linearInterp()`, and `bspline()`) accept an optional `knot_ratio` $g > 0$.
The knot intervals then have lengths proportional to $1, g, g^2, \dots$, scaled so the active knots span $[0, T-1]$.

=== "Python"

    ```python
    param = Parameterization.bspline(horizon_steps, degree, num_control_points, knot_ratio=1.5)
    param = Parameterization.moveBlocking(horizon_steps, num_control_points, knot_ratio=1.5)
    ```

=== "C++"

    ```cpp
    auto param = Parameterization::bspline(horizon_steps, degree, num_control_points, 1.5)
    auto param = Parameterization::moveBlocking(horizon_steps, num_control_points, 1.5)
    ```

With $g > 1$, the short intervals (and so the most flexibility) are at the start of the horizon, whose inputs are applied first, and the long intervals are at the end.
$g < 1$ does the opposite, and the default $g = 1$ gives uniform knots.
With `moveBlocking()`, this gives geometric move blocking.
A good ratio depends on the horizon, the number of control points, and the system; compare a few values in closed loop, as when choosing the number of control points.
Intervals shorter than one sample are fine as long as the sampled basis keeps full column rank (see [Accepted Knot Vectors](#accepted-knot-vectors)).
Otherwise the factory throws and suggests a ratio closer to 1 or fewer control points, which limits $g$ for a given horizon and number of control points.
`makeClampedKnots(horizon_steps, degree, num_control_points, knot_ratio)` returns the same knot vector, as a starting point for custom knots.

## Tradeoffs and Interpretation

### Number of Control Points $\eta$

- Smaller $\eta$ reduces the optimization dimension and can significantly improve solve time.
- Larger $\eta$ gives the optimizer more freedom to shape the input trajectory.

### Degree $p$

- Lower degree gives a more local and less smooth trajectory representation.
- Higher degree gives smoother trajectories and broader basis support, but can somewhat flatten the input trajectory if
  the control points are saturated by the input limits since splines generally do not pass through control points.
  This can be remedied by bounding the sampled inputs (`InputBoundMode::Trajectory`) or the refined control points (`InputBoundMode::Refined`) instead (when $p>1$, or $p=1$ with non-integer knots; see [Input Bounds](#input-bounds)).

### Knot Placement

![Effect of uniform and custom active-knot placement on a clamped B-spline input trajectory.](../assets/input-parameterization/knot-placement.svg)
Effect of active-knot placement on the same clamped spline degree and control-point values.
Changing the active-knot locations redistributes where the trajectory can vary more rapidly.

- Uniform knots distribute flexibility evenly across the horizon.
- Custom knots or change points concentrate flexibility where it is most needed.

### Accepted Knot Vectors

The sampled basis $\Phi$ ($T \times \eta$) must have full column rank.
Otherwise some combination of control points has no effect on any sampled input, the cost is flat in that direction, and the QP has no unique solution.
By the Schoenberg-Whitney theorem, $\Phi$ has full column rank if and only if every control point $j$ can be given its own sample $k_j$, with $k_0 < k_1 < \dots < k_{\eta-1}$, at which its basis function is nonzero, $b_j^p(k_j, \bm{\tau}) \neq 0$.
Construction checks this condition exactly on the sampled basis and throws `std::invalid_argument` (`ValueError` in Python) otherwise; the message names the first control point without a sample, its support, and the samples it would need.

- Knots do not have to be integers or at least one sample apart.
  For example, geometric knots whose first interval is shorter than one sample are accepted as long as every control point still gets its own sample.
- Repeated knots are allowed.
  Each repeat lowers the continuity of the input at that knot by one, so a double knot in a quadratic spline gives a kink and multiplicity $p+1$ gives a jump, which can be what you want (e.g., a planned step in the input).
  For example, `linearInterp(5, [0, 2, 2, 4])` is piecewise linear with a jump at $k = 2$.
  With `InputBoundMode::Trajectory` and $p = 1$, the samples on both sides of a repeated knot are bounded.
- A basis function that is zero at every sample is rejected.
  For example, in `bspline(10, 1, [0, 3.2, 3.21, 3.22, 9])` control point 2 is only nonzero on $(3.2, 3.22)$, a knot multiplicity above $p+1$ leaves a basis function supported on a single point, and with move blocking every block $[\tau_i, \tau_{i+1})$ must contain an integer.
- Basis functions that are each nonzero somewhere but share too few samples are rejected too.
  For example, in `bspline(10, 1, [0, 2, 3.5, 3.9, 4.2, 4.6, 9])` the hat functions of control points 3 and 4 are both nonzero only at $k = 4$.
- An interior knot equal to the first active knot $0$, or for $p > 0$ to the last active knot $T-1$, is rejected.
  The spline is evaluated from the right at $0$ and from the left at $T-1$, so that basis function is zero at every sample.
  For $p = 0$, a change point at $T-1$ is a valid one-sample block.

Near-coincident knots pass this check, since the rank is still full, but they make the QP ill conditioned.
Clustered or very short knot intervals make the QP worse conditioned in general, because nearby control points affect almost the same samples, and the condition number can grow by orders of magnitude compared with uniform or geometric knots.
OSQP then needs more iterations and may stop at `MaxIterReached`.
A small input weight `R` (with `input_cost`) improves the conditioning, as does spreading the knots.

Parameterization is therefore both a dimensionality-reduction tool and a way to shape the family of trajectories the optimizer may select.

## Input Bounds

The input limits $\bm{u}_{\min} \le \bm{u}_k \le \bm{u}_{\max}$ are always enforced, and `Options::input_bounds` (`Options.input_bounds` in Python) chooses the constraints that enforce them (see [Input Trajectory Saturation Constraint](problem-formulation.md#input-trajectory-saturation-constraint)).

- `InputBoundMode::ControlPoints` (the default) bounds the control points, one constraint per control point.
  B-spline basis functions are non-negative and sum to one, so every sampled input is a convex combination of control points and stays inside the limits (the convex hull property).
  For $p \ge 2$, and for $p = 1$ with non-integer knots, the spline does not pass through its control points, so whenever the input changes the bound keeps the sampled inputs away from the limits and part of the input range is unusable.
- `InputBoundMode::Trajectory` bounds the sampled inputs.
  For $p = 1$ only the samples next to each knot are needed (at most $2\eta - 2$ constraints per input), but for $p \ge 2$ every sample is bounded ($T$ constraints per input), which can make OSQP slower and less reliable on long horizons.
- `InputBoundMode::Refined` bounds the control points of a refined representation of the same input curve, described below.
  It uses much of the range that `ControlPoints` loses, with far fewer constraints than `Trajectory`.

### Refined Bounds

Inserting knots gives a second representation of the same input curve: a longer knot vector and more control points, which are fixed convex combinations of the original ones (Boehm's knot insertion, or the Oslo algorithm for many knots at once).
The input curve itself does not change: on each original knot interval it is the same polynomial, now split across several refined knot intervals.
Per input channel, the refined control points are $\Omega \bm{c}$, where $\Omega$ depends only on the knots and is banded (each refined control point combines at most $p+1$ consecutive control points).
They are not decision variables: the QP still optimizes the original control points $\bm{c}$, and $\Omega \bm{c}$ only appears in the bound constraints.
The refined control points lie closer to the input curve and converge to it as the refined knot intervals shrink, so bounding them is tighter than bounding the original control points, while every sampled input still stays inside the limits by the convex hull property of the refined representation.

`Refined` splits every active knot interval into $\max(2, \lceil K \ell / (T-1) \rceil)$ equal parts, where $\ell$ is its length and $K$ is `min_refined_intervals` (`Options::min_refined_intervals`, default 16), so every interval is split at least once and the horizon has at least $K$ refined intervals.
It then bounds the refined control points that some sample depends on, about $\max(K, 2(\eta - p)) + p$ constraints per input, independent of $T$.
$K = 0$ splits every interval exactly once, about $2(\eta - p) + p$ constraints per input.
If the refined constraints are not fewer than the $T$ constraints of `Trajectory` (short horizons or a large $K$), `Refined` uses the `Trajectory` constraints instead, which are exact and fewer; this is decided once at construction.
For example, a quadratic spline with $T = 500$ and $\eta = 6$ uniform control points has 4 knot intervals, so $K = 16$ splits each into 4 and bounds 18 refined control points per input, against 6 constraints for `ControlPoints` and 500 for `Trajectory`.
$\Omega$ is computed once at construction, so the refined constraints add no work to updates or solves beyond their number.

The gap between the refined control points and the input curve shrinks about four times each time the refined intervals are halved, so a larger $K$ generally bounds the sampled inputs more tightly with more constraints.
It is guaranteed never to be looser when the refinements are nested, i.e. when each interval's part count for the smaller $K$ divides the one for the larger $K$ (e.g. $K = 8, 16, 32$ for uniform knots whose intervals split into 2, 4, and 8 parts).
Otherwise, e.g. 2 parts against 3, which share no inserted knot, the larger $K$ can be slightly looser in places.
The gap matters most when the inputs stay at their limits much of the time; a larger $K$, such as 32, then recovers more of the range, while for inputs that reach their limits only briefly, splitting every interval once ($K = 0$) is usually as good.
Very large values approach the constraint count of `Trajectory` (and fall back to its constraints), and many nearly parallel constraints can make OSQP need many more iterations, as with `Trajectory`.
Inserting knots never loosens the bound, so `Refined` is never looser than `ControlPoints`, for every $K$.
The bound holds for the continuous input, not only at the samples, so it stays slightly conservative compared with `Trajectory`, most on short horizons with few samples per knot interval.

Degrees 0 and 1 already have exact bounds with few constraints, so `Refined` uses them: for $p = 0$ it is the same as `ControlPoints` (the control points are the sampled inputs), and for $p = 1$ the same as `Trajectory` (the samples next to each knot).
A [custom basis](#custom-bases) always bounds the sampled inputs, whatever the mode (omitting samples where the basis has decayed).

## Custom Bases

`fromBasis()` takes any basis sampled at $k = 0, \dots, T-1$ as a $T \times \eta$ matrix $\Phi$ with one column per coefficient, so $\bm{u}_k = \sum_i \Phi_{k,i} \bm{c}_i$, where the coefficients $\bm{c}_i$ take the place of the control points.

=== "Python"

    ```python
    param = Parameterization.fromBasis(horizon_steps, basis)  # basis.shape == (horizon_steps, num_control_points)
    ```

=== "C++"

    ```cpp
    auto param = Parameterization::fromBasis(horizon_steps, basis)  // Eigen::MatrixXd, horizon_steps x num_control_points
    ```

`getBasisMatrix()` returns $\Phi$ for any parameterization, B-splines included, e.g. to plot the basis functions or compare bases.

The basis must have finite entries and full column rank, tested by its singular values: the smallest must exceed $10^{-9}$ times the largest.
Full rank does not make the QP well conditioned, since the condition number of the QP Hessian grows like the square of that of $\Phi$.
For example, many Laguerre functions with a pole close to 1 pass the rank test, yet can make the QP so badly conditioned that OSQP fails to converge.
Orthonormalizing the columns (e.g. `numpy.linalg.qr`) spans the same input trajectories and improves the conditioning by many orders of magnitude.
That fixes columns that are badly scaled, but not columns that are nearly dependent, such as long Laguerre bases with a slow pole: for those, orthonormalizing turns the dependent direction into a column of round-off.
Drop that direction instead with a truncated SVD, which keeps the input trajectories the basis can actually produce:

```python
U, s, _ = np.linalg.svd(basis, full_matrices=False)
basis = U[:, s > 1e-6 * s[0]]  # fewer columns if some were nearly dependent
```

The coefficients then refer to the new columns, so set coefficient references (`setReferenceInputControlPoints()`) in terms of them.
B-splines are well conditioned without this, and orthonormalizing would destroy their banded structure and their convex hull property.

A custom basis has `type` `Custom`, `degree` $-1$, and empty `knots`, and it is treated as dense: every coefficient can affect every sample, so the constraint of each sampled input involves every coefficient.
B-spline properties that the MPC relies on do not hold, which changes three features:

- **Input limits.**
  B-spline basis functions are non-negative and sum to one, so bounding the control points bounds every sampled input (the convex hull property), and `InputBoundMode::Trajectory` is optional.
  A custom basis has no such property, so the MPC bounds every sampled input (up to $T$ constraints per input channel), whatever `input_bounds` is.
  It omits the constraints of samples whose basis row norm is at most $10^{-9}$ times the largest, e.g. where a Laguerre basis has decayed late in a long horizon: such a sample can only leave the limits if the coefficients exceed them by about $10^9$, and rows many orders of magnitude below the others hurt OSQP's scaling.
  This is a numerical threshold on the basis, not a constraint horizon chosen from the plant, so the feasible set is that of all $T$ samples to within that tolerance.
- **Input cost.**
  With `InputCostMode::ControlPoints`, `R` weights the coefficients, $\sum_i (\bm{c}_i - \bm{c}_{\mathrm{ref},i})^\T R \, (\bm{c}_i - \bm{c}_{\mathrm{ref},i})$, not the sampled inputs.
  With orthonormal columns and a zero reference, $\lVert \Psi \bm{c} \rVert = \lVert \bm{c} \rVert$ for each channel, so this equals `R` on the sampled inputs summed over the horizon.
  No coefficients represent a constant input in general, so in this mode `setReferenceInput()` throws `std::logic_error` (`RuntimeError` in Python) for a custom basis; the coefficient reference defaults to zero, and `setReferenceInputControlPoints()` sets it directly.
  `InputCostMode::Trajectory` weights the sampled inputs for any basis, and accepts a constant reference (`setReferenceInput()`) or a sampled one (`setReferenceInputTrajectory()`); see [Input Cost](problem-formulation.md#input-cost).
- **Slew rates.**
  Differences of coefficients do not bound input changes, so `SlewBoundMode::ControlPoints` throws `std::invalid_argument` (`ValueError` in Python) at construction.
  `SlewBoundMode::Trajectory` bounds the sampled changes $\bm{u}_k - \bm{u}_{k-1}$ directly (up to $T-1$ dense constraints per input channel, omitting changes whose basis row norm is at most $10^{-9}$ times the largest), and `slew_initial_input` still works, since it bounds the first sampled input.

The input rate cost with `InputRateCostMode::Trajectory` and the general constraints act on the sampled inputs, so they mean the same for a custom basis as for a B-spline; `InputRateCostMode::ControlPoints`, like `SlewBoundMode::ControlPoints`, throws for a custom basis.

The logger records the basis (`meta_basis`, row by row) instead of the degree and knots.

### Example: Laguerre Functions

Discrete Laguerre functions decay like $a^k$ for a pole $0 \le a < 1$, so a few of them can describe a long input transient.
Used directly, $\bm{u} = \Psi \bm{c}$, the predicted input decays to zero and can not hold the steady input that keeps a plant at a nonzero reference, so the direct form is not suited to setpoint tracking on its own.

The deviation form $\bm{u} = \bm{u}_{\mathrm{ss}} + \Psi \bm{c}$ plans the deviation from the steady-state input $\bm{u}_{\mathrm{ss}}$ that holds the reference, which enters through the model offset $\bm{w}$ (see [Deviation Form for Other Bases](modeling-patterns.md#deviation-form-for-other-bases) for the full recipe).
For the [mass-spring-damper example](../examples/mass-spring-damper.md), with the limits $0 \le u \le 4$:

```python
import numpy as np
import affine_mpc as ampc


def laguerre_basis(horizon_steps, num_functions, pole):
    """Discrete Laguerre functions (Wang, 2004): row k of the result is L(k)."""
    a, beta = pole, 1.0 - pole**2
    omega = np.zeros((num_functions, num_functions))
    for i in range(num_functions):
        omega[i, i] = a
        for j in range(i):
            omega[i, j] = beta * (-a) ** (i - j - 1)
    L = np.sqrt(beta) * (-a) ** np.arange(num_functions)
    basis = np.zeros((horizon_steps, num_functions))
    for k in range(horizon_steps):
        basis[k] = L
        L = omega @ L
    return basis


T, ts = 40, 0.1
basis, _ = np.linalg.qr(laguerre_basis(T, 4, 0.8))  # orthonormal columns
param = ampc.Parameterization.fromBasis(T, basis)
mpc = ampc.MPC(2, 1, param, ampc.Options(input_cost=ampc.InputCostMode.ControlPoints))

A = np.array([[0.0, 1.0], [-0.6, -0.1]])
B = np.array([0.0, 0.2])
w = np.zeros(2)
x_ref = np.array([1.0, 0.0])
u_min, u_max = np.array([0.0]), np.array([4.0])

# steady-state input that holds x_ref: 0 = A x_ref + B u_ss + w
u_ss = np.linalg.lstsq(B[:, None], -(A @ x_ref + w), rcond=None)[0]  # [3.0]

mpc.setModelContinuous2Discrete(A, B, w + B * u_ss[0], ts)  # offset w + B u_ss
mpc.setInputLimits(u_min - u_ss, u_max - u_ss)  # limits on u - u_ss
mpc.setStateWeights(np.array([1.0, 0.1]))
mpc.setInputWeights(np.array([1e-3]))  # R weights the coefficients
mpc.setReferenceState(x_ref)  # coefficient reference stays at zero
mpc.initializeSolver()

xk = np.zeros(2)
for _ in range(100):
    mpc.solve(xk)
    u_tilde = mpc.getNextInput()
    uk = u_ss + u_tilde  # input for the plant
    xk = mpc.propagateModel(xk, u_tilde)  # the model includes B u_ss
```

Without $\bm{u}_{\mathrm{ss}}$ (the direct form), the same controller settles at a position of about 0.87 instead of 1.
`examples/laguerre.py` runs both forms and compares their closed-loop cost (see [Laguerre Basis](../examples/laguerre.md)).
It orthonormalizes $\Phi$ with a QR decomposition; the samples where the basis has decayed (frozen at $\bm{u}_{\mathrm{ss}}$, many orders of magnitude below round-off for long horizons) need no special handling, since the MPC omits their input bound rows.

## Next Step

The next step is to see how input parameterization affects the [QP Formulation](qp-formulation.md).
