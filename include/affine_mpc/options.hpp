#ifndef AFFINE_MPC_MPC_OPTIONS_HPP
#define AFFINE_MPC_MPC_OPTIONS_HPP

/**
 * @file options.hpp
 * @brief Defines the Options struct for configuring the MPC problem, its
 *   bound modes, and the ModelSparsity choice of initializeSolver().
 */

#include <iosfwd>
#include <vector>

namespace affine_mpc {

/**
 * @enum StateCostMode
 * @brief Whether the MPC has the state tracking cost with weight Q on the
 *   predicted states x_1, ..., x_{T-1}, chosen with Options::state_cost.
 *
 * The terminal cost with weight Q_f on x_T is kept in every mode.
 */
enum class StateCostMode
{
  /// No state cost on x_1, ..., x_{T-1}, e.g. when an output cost
  /// (Options::output_cost) replaces it.
  Off,
  /// The cost sum_k (x_ref,k - x_k)^T Q (x_ref,k - x_k) for
  /// k = 1, ..., T-1 (the default; weights set with MPC::setStateWeights(),
  /// references with MPC::setReferenceState()).
  States,
};

/**
 * @enum InputCostMode
 * @brief Whether and where the MPC evaluates the input cost with weight R,
 *   chosen with Options::input_cost.
 *
 * The two costs differ whenever control points influence different numbers
 * of samples (e.g. move-blocking with unequal blocks, geometric knots, or a
 * custom basis, whose coefficients may have no physical meaning).
 */
enum class InputCostMode
{
  /// No input cost (the default).
  Off,
  /// The cost sum_i (c_ref,i - c_i)^T R (c_ref,i - c_i) on the control points
  /// c_i, which weights every control point equally (references set with
  /// MPC::setReferenceInput() or MPC::setReferenceInputControlPoints()).
  ControlPoints,
  /// The cost sum_k (u_ref,k - u_k)^T R (u_ref,k - u_k) on the sampled inputs
  /// u_k, k = 0, ..., T-1, which weights the input trajectory itself
  /// (references set with MPC::setReferenceInput() or
  /// MPC::setReferenceInputTrajectory()). Adds a banded block to the cost
  /// matrix (bandwidth 2 degree + 1 for B-splines, dense for custom bases).
  Trajectory,
};

/**
 * @enum OutputCostMode
 * @brief Whether the MPC has the output cost
 *   sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k), k = 0, ..., T-1, and
 *   whether its outputs depend on the inputs, chosen with
 *   Options::output_cost (with Options::num_outputs outputs).
 *
 * Most outputs depend on the states alone (D = 0). States then stores no D
 * and never adds its entries to the QP, which ModelSparsity::Full would
 * otherwise track (and the solver pay for) even though they stay zero.
 */
enum class OutputCostMode
{
  /// No output cost (the default).
  Off,
  /// Outputs y_k = C x_k of the states (set with MPC::setOutputMatrices(C)).
  States,
  /// Outputs y_k = C x_k + D u_k with a direct feedthrough D of the sampled
  /// inputs (set with MPC::setOutputMatrices(C, D)).
  StatesAndInputs,
};

/**
 * @enum StateBoundMode
 * @brief Whether and how the MPC bounds the predicted states, chosen with
 *   Options::state_bounds.
 */
enum class StateBoundMode
{
  /// No state bounds (the default).
  Off,
  /// Hard bounds x_min <= x_k <= x_max on the bounded states at every step
  /// k = 1, ..., T (set with MPC::setStateLimits()).
  Hard,
  /// Soft bounds: one slack s >= 0 per bounded state, shared over the horizon,
  /// may widen both of its limits, x_min - s <= x_k <= x_max + s, at the cost
  /// l1^T s + s^T diag(l2) s (set with MPC::setStateLimits() and
  /// MPC::setStateBoundPenalties()).
  Soft,
};

/**
 * @enum InputBoundMode
 * @brief How the MPC enforces the input limits u_min <= u_k <= u_max, chosen
 *   with Options::input_bounds.
 *
 * Bounding the control points of a B-spline bounds every sampled input (the
 * convex hull property), but for degree > 1, or degree 1 with non-integer
 * knots, it can keep the samples away from the limits, so the inputs do not
 * use the full range. A custom basis (Parameterization::fromBasis()) has no
 * such property, so its sampled inputs are always bounded, whatever the mode.
 * Refined bounds lie between the two in number of constraints and accuracy.
 */
enum class InputBoundMode
{
  /// Bound the control points (the default): one constraint per control point,
  /// and the sampled inputs stay inside the limits.
  ControlPoints,
  /// Bound the sampled inputs u_k (the input trajectory) exactly, which lets
  /// the control points leave the limits. Degree 0: the same as ControlPoints
  /// (the control points are the sampled inputs). Degree 1: only the samples
  /// adjacent to each knot (at most 2*num_control_points-2 constraints), which
  /// is exact. Degree > 1: every sample (T constraints per input), which can
  /// make OSQP slower on long horizons.
  Trajectory,
  /// Bound the control points of a refined representation of the same input
  /// curve: knot insertion splits every knot interval of length l into
  /// max(2, ceil(K l / (T - 1))) equal parts, with
  /// K = Options::min_refined_intervals, and the refined control points that
  /// some sample depends on are bounded. By the convex
  /// hull property of the refined control points, every sampled input stays
  /// inside the limits, with less of the range lost than with ControlPoints
  /// and far fewer constraints than Trajectory on long horizons (about
  /// max(K, 2 (num_control_points - degree)) + degree constraints per input,
  /// independent of T).
  /// If that is not fewer than the constraints of Trajectory (T per input),
  /// the constraints of Trajectory are used instead. Degree 0: the same as
  /// ControlPoints; degree 1: the same as Trajectory (both are already exact
  /// and cheap).
  Refined,
};

/**
 * @enum SlewBoundMode
 * @brief Whether and how the MPC enforces the slew-rate limits
 *   |u_k - u_{k-1}| <= du_max for k = 1, ..., T-1 (set with
 *   MPC::setSlewRate(), per sample step), chosen with Options::slew_bounds.
 *
 * The limit is the same in every mode; the mode only decides how it is
 * enforced. The change from the previous input, u_0 - u_prev, has its own
 * limit (Options::slew_initial_input).
 */
enum class SlewBoundMode
{
  /// No slew-rate bounds (the default).
  Off,
  /// Bound the differences of consecutive control points, c_i - c_{i-1}, one
  /// constraint per difference, with the limit scaled by the knots: a degree-p
  /// B-spline changes by at most du_max per sample if
  /// |c_i - c_{i-1}| <= (t_{i+p} - t_i) du_max / p (knots in samples), or
  /// |c_i - c_{i-1}| <= du_max for degree 0. Exact for degree 0, and for
  /// degree 1 when every knot interval contains a whole sample step (e.g.
  /// integer knots at least one sample apart); otherwise sufficient (the
  /// sampled changes stay inside the limits, but may not reach them).
  /// Requires a B-spline parameterization.
  ControlPoints,
  /// Bound the changes u_k - u_{k-1} of the input trajectory exactly. Degree 0,
  /// and degree 1 when ControlPoints is exact: the constraints of
  /// ControlPoints. Otherwise one constraint per sampled change (T-1 per
  /// input; banded for B-splines, dense for a custom basis), omitting changes
  /// whose basis row has a norm of at most 1e-9 times the largest. The only
  /// mode for a custom basis.
  Trajectory,
};

/**
 * @enum ModelVariation
 * @brief Whether the affine model x_{k+1} = A_k x_k + B_k u_k + w_k may change
 *   along the horizon (k = 0, ..., T-1), chosen with Options::model.
 *
 * The varying modes allocate one offset (TimeVaryingOffset) or one model
 * (TimeVarying) per horizon step at construction; the time-invariant default
 * stores a single model. The model setters without a step index set the same
 * model at every step in every mode.
 */
enum class ModelVariation
{
  /// One model A, B, w at every step (the default).
  TimeInvariant,
  /// Fixed A and B, and one offset w_k per step (set with
  /// MPC::setModelOffsetDiscrete(int, ...) or
  /// MPC::setModelOffsetTrajectoryDiscrete()). Offset changes only update QP
  /// vectors, as with a time-invariant model.
  TimeVaryingOffset,
  /// One model A_k, B_k, w_k per step (set with MPC::setModelDiscrete(int,
  /// ...) or MPC::setModelTrajectoryDiscrete()), e.g. affine approximations
  /// along a predicted trajectory, and with an output cost one C_k, D_k per
  /// step (MPC::setOutputMatrices(int, ...)).
  TimeVarying,
};

/**
 * @struct Options
 * @brief The optional costs and constraints of the MPC problem, chosen at
 *   construction.
 *
 * Every optional cost and constraint is off by default (the state cost is on).
 * The options fix the layout of the QP, so they can not be changed after
 * constructing an MPC instance. The fields are grouped as follows; their
 * order is not part of the API, so set them by name (designated initializers
 * or member assignment), not by position.
 *
 * Costs:
 * - state_cost: The state cost on x_1, ..., x_{T-1} (States, the default) or
 *     none (Off) (see StateCostMode). The terminal cost on x_T is kept.
 * - input_cost: Off (the default), the input cost on the control points
 *     (ControlPoints), or on the sampled inputs (Trajectory) (see
 *     InputCostMode).
 * - use_input_rate_cost: Enables a cost on the change of the sampled inputs
 *     ((u_k - u_{k-1})^T R_rate (u_k - u_{k-1}) with u_{-1} = u_prev).
 * - use_linear_cost: Enables the linear cost
 *     sum_k q_x,k^T x_k + q_u,k^T u_k on the predicted states and sampled
 *     inputs (set with MPC::setLinearCostState() and
 *     MPC::setLinearCostInput()).
 * - output_cost: Off (the default), or the output cost
 *     sum_k (y_ref,k - y_k)^T W (y_ref,k - y_k), k = 0, ..., T-1, with outputs
 *     y_k = C x_k (States) or y_k = C x_k + D u_k (StatesAndInputs) (see
 *     OutputCostMode). It adds to the other costs.
 * - num_outputs: Number of outputs of the output cost (positive exactly when
 *     output_cost is not Off).
 *
 * Input constraints (the input limits are always enforced):
 * - input_bounds: Bound the control points (ControlPoints, the default), the
 *     sampled inputs (Trajectory), or the control points after knot insertion
 *     (Refined) (see InputBoundMode).
 * - min_refined_intervals: Minimum number of knot intervals across the horizon
 *     in the refined representation of InputBoundMode::Refined, which splits
 *     every interval at least once (non-negative; 0 splits every interval
 *     once; if this gives at least T constraints per input, Trajectory's
 *     exact constraints are used instead).
 * - slew_initial_input: Slew-rate constraint on the initial input
 *     (|u0 - u_prev| <= u0_slew).
 * - slew_bounds: Off (the default), or slew-rate bounds
 *     |u_k - u_{k-1}| <= du_max for k = 1, ..., T-1 enforced on the control
 *     points (ControlPoints) or the sampled inputs (Trajectory) (see
 *     SlewBoundMode).
 *
 * State constraints:
 * - state_bounds: Off (the default), Hard, or Soft state bounds (see
 *     StateBoundMode).
 * - bounded_states: Indices of the states with limits (requires state_bounds
 *     other than Off). Empty (the default) bounds every state.
 *
 * General constraints:
 * - num_general_constraints_hard, num_general_constraints_soft: Numbers of
 *     hard and soft general linear constraints
 *     h_min <= Hx x_k + Hu u_k <= h_max at every step k = 0, ..., T-1 (x_0 is
 *     the measured state), set with MPC::setGeneralConstraintsHard() and
 *     MPC::setGeneralConstraintsSoft(). Zero (the default) disables each.
 * - num_terminal_constraints_hard, num_terminal_constraints_soft: Numbers of
 *     hard and soft terminal constraints hf_min <= Hf x_T <= hf_max, set with
 *     MPC::setTerminalConstraintsHard() and MPC::setTerminalConstraintsSoft().
 *     Zero (the default) disables each.
 *
 * Model:
 * - model: One model at every step (TimeInvariant, the default), one offset
 *     per step (TimeVaryingOffset), or one model per step (TimeVarying) (see
 *     ModelVariation).
 */
struct Options
{
  /// @name Costs
  /// @{

  /// Whether the state cost on x_1, ..., x_{T-1} is used (see StateCostMode)
  StateCostMode state_cost{StateCostMode::States};

  /// Whether and where the input cost is evaluated (see InputCostMode)
  InputCostMode input_cost{InputCostMode::Off};

  /// Enables a cost on the change of the sampled inputs (u_k - u_{k-1}),
  /// starting from the previous input (i.e. u_0 - u_prev)
  bool use_input_rate_cost = false;

  /// Enables the linear cost sum_k q_x,k^T x_k + q_u,k^T u_k on the predicted
  /// states x_1, ..., x_T and the sampled inputs u_0, ..., u_{T-1} (set with
  /// MPC::setLinearCostState() and MPC::setLinearCostInput(); zero until
  /// set). It only changes the cost vector, so updating it never makes the
  /// solver refactor.
  bool use_linear_cost = false;

  /// Whether the output cost
  /// sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k), k = 0, ..., T-1, is
  /// used and whether its outputs depend on the inputs (see OutputCostMode;
  /// set with MPC::setOutputMatrices(), MPC::setOutputWeights(), and
  /// MPC::setReferenceOutput()). It adds to the other costs; use
  /// StateCostMode::Off to track outputs instead of states.
  OutputCostMode output_cost{OutputCostMode::Off};

  /// Number of outputs of the output cost: positive exactly when output_cost
  /// is not Off (zero, the default, otherwise)
  int num_outputs = 0;

  /// @}
  /// @name Input constraints
  /// @{

  /// Whether the input limits bound the control points or the sampled inputs
  /// (see InputBoundMode)
  InputBoundMode input_bounds{InputBoundMode::ControlPoints};

  /// Minimum number of knot intervals across the horizon in the refined
  /// representation of InputBoundMode::Refined, which also splits every
  /// interval at least once (non-negative; 0 splits every interval once;
  /// unused by the other modes). Doubling it shrinks the gap between the
  /// refined control points and the input curve about 4x and about doubles its
  /// constraints. If this gives at least T constraints per input, the T exact
  /// constraints of Trajectory are used instead.
  int min_refined_intervals = 16;

  /// Enables slew rate constraint on initial input (i.e. between u0 and u_prev)
  bool slew_initial_input = false;

  /// Whether and how the slew-rate limits |u_k - u_{k-1}| <= du_max for
  /// k = 1, ..., T-1 are enforced (see SlewBoundMode)
  SlewBoundMode slew_bounds{SlewBoundMode::Off};

  /// @}
  /// @name State constraints
  /// @{

  /// Whether and how the states are bounded (see StateBoundMode)
  StateBoundMode state_bounds{StateBoundMode::Off};

  /// Indices of the states that have limits (requires state_bounds other than
  /// Off; strictly increasing, in [0, state_dim)). Empty bounds every state.
  /// Each bounded state adds a constraint per horizon step, so bounding only
  /// the states that need it keeps the QP small.
  std::vector<int> bounded_states{};

  /// @}
  /// @name General constraints
  /// @{

  /// Number of hard general linear constraints
  /// h_min <= Hx x_k + Hu u_k <= h_max per step (k = 0, ..., T-1, set with
  /// MPC::setGeneralConstraintsHard()). Each one adds a constraint per horizon
  /// step.
  int num_general_constraints_hard = 0;

  /// Number of soft general constraints (set with
  /// MPC::setGeneralConstraintsSoft()). A soft constraint i has a slack
  /// s_i >= 0, shared over the horizon, that may widen both of its bounds,
  /// h_min,i - s_i <= (Hx x_k + Hu u_k)_i <= h_max,i + s_i, at the cost
  /// l1^T s + s^T diag(l2) s (set with MPC::setGeneralConstraintPenalties()).
  int num_general_constraints_soft = 0;

  /// Number of hard terminal constraints hf_min <= Hf x_T <= hf_max (set with
  /// MPC::setTerminalConstraintsHard()).
  int num_terminal_constraints_hard = 0;

  /// Number of soft terminal constraints (set with
  /// MPC::setTerminalConstraintsSoft()). A soft constraint i has a slack
  /// s_i >= 0 that may widen both of its bounds,
  /// hf_min,i - s_i <= (Hf x_T)_i <= hf_max,i + s_i, at the cost
  /// l1^T s + s^T diag(l2) s (set with MPC::setTerminalConstraintPenalties()).
  int num_terminal_constraints_soft = 0;

  /// @}
  /// @name Model
  /// @{

  /// Whether the model may change along the horizon (see ModelVariation)
  ModelVariation model{ModelVariation::TimeInvariant};

  /// @}
};

/**
 * @enum ModelSparsity
 * @brief Which entries of the model matrices Ad, Bd and, with an output cost,
 *   the output matrices C, D the solver tracks, chosen with
 *   MPC::initializeSolver().
 *
 * OSQP fixes the sparsity pattern of the QP at initialization, and later
 * updates only change the values of the tracked entries: a model entry outside
 * them must stay zero (a nonzero one is silently dropped). Tracking fewer
 * entries makes each solve cheaper when the model has structural zeros.
 */
enum class ModelSparsity
{
  /// Track the entries of Ad, Bd, C, and D that are nonzero when
  /// initializeSolver() is called (the default). Entries that may become
  /// nonzero later must be nonzero at initializeSolver(), e.g. by setting a
  /// representative model before it and the actual model after it.
  InitialNonzeros,
  /// Track every entry of Ad, Bd, C, and D (full blocks), so any entry may
  /// change between zero and nonzero later. Costs more per solve when the model
  /// has structural zeros. Supported by the sparse formulation only for now.
  Full,
};

/**
 * @brief Stream a one-line summary of every option.
 * @param os Output stream.
 * @param opts Options to print.
 * @param capitalize_bools Print `True`/`False` (Python style) instead of
 *   `true`/`false`.
 * @return Reference to the output stream.
 */
std::ostream&
print(std::ostream& os, const Options& opts, bool capitalize_bools);

/**
 * @brief Stream a human-readable one-line summary of the enabled options.
 * @param os Output stream.
 * @param opts Options to print.
 * @return Reference to the output stream.
 */
std::ostream& operator<<(std::ostream& os, const Options& opts);

/// @brief Stream the name of a state cost mode (e.g. `Off`).
std::ostream& operator<<(std::ostream& os, StateCostMode mode);

/// @brief Stream the name of an input cost mode (e.g. `Trajectory`).
std::ostream& operator<<(std::ostream& os, InputCostMode mode);

/// @brief Stream the name of an output cost mode (e.g. `States`).
std::ostream& operator<<(std::ostream& os, OutputCostMode mode);

/// @brief Stream the name of a state bound mode (e.g. `Hard`).
std::ostream& operator<<(std::ostream& os, StateBoundMode mode);

/// @brief Stream the name of an input bound mode (e.g. `Trajectory`).
std::ostream& operator<<(std::ostream& os, InputBoundMode mode);

/// @brief Stream the name of a slew bound mode (e.g. `ControlPoints`).
std::ostream& operator<<(std::ostream& os, SlewBoundMode mode);

/// @brief Stream the name of a model variation (e.g. `TimeVarying`).
std::ostream& operator<<(std::ostream& os, ModelVariation variation);

} // namespace affine_mpc

#endif // AFFINE_MPC_MPC_OPTIONS_HPP
