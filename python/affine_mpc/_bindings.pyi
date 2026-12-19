"""
Affine MPC module
"""

import collections.abc
import enum
import numpy
import numpy.typing
import os
import scipy.sparse
import typing

__all__: list[str] = [
    "DAQPSettings",
    "Discretizer",
    "Formulation",
    "InputBoundMode",
    "InputCostMode",
    "InputRateCostMode",
    "MPC",
    "MPCLogger",
    "ModelSparsity",
    "ModelVariation",
    "OSQPSettings",
    "Options",
    "Parameterization",
    "QPBlock",
    "QuadraticProgram",
    "SlewBoundMode",
    "SolveInfo",
    "SolveStatus",
    "StateBoundMode",
    "StateOutputCostMode",
    "hasDAQP",
    "solveDARE",
]

class StateOutputCostMode(enum.Enum):
    """
    Whether the MPC tracks references of the states, the outputs, both, or
    neither, chosen with Options.state_output_cost.

    The stage costs are sum_k (x_ref,k - x_k)^T diag(Q) (x_ref,k - x_k) for
    k = 1, ..., T-1 (states) and sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k)
    for k = 0, ..., T-1 (outputs, with Options.num_outputs outputs
    y_k = C_k x_k + D_k u_k). Each tracked kind also has a terminal cost at k = T
    that replaces its stage cost there: Q_f on x_T and diag(W_f) on y_T = C_T x_T
    (no input at T). The terminal weights default to the stage weights. The
    terminal state cost exists in every mode (Q_f = 0 unless the states are
    tracked), e.g. for a terminal weight from solveDARE(). The input costs are
    chosen separately (Options.input_cost, Options.input_rate_cost).
    """

    Off: typing.ClassVar[StateOutputCostMode]
    Outputs: typing.ClassVar[StateOutputCostMode]
    States: typing.ClassVar[StateOutputCostMode]
    StatesAndOutputs: typing.ClassVar[StateOutputCostMode]

class InputCostMode(enum.Enum):
    """
    Whether and where the MPC evaluates the input cost with weight R, chosen with
    Options.input_cost.

    The two costs differ whenever control points influence different numbers of
    samples (e.g. move-blocking with unequal blocks, geometric knots, or a custom
    basis, whose coefficients may have no physical meaning).
    """

    ControlPoints: typing.ClassVar[InputCostMode]
    Off: typing.ClassVar[InputCostMode]
    Trajectory: typing.ClassVar[InputCostMode]

class InputRateCostMode(enum.Enum):
    """
    Whether and where the MPC evaluates the input rate cost with weight R_rate,
    chosen with Options.input_rate_cost.

    Both modes include the change from the previous input,
    (u_0 - u_prev)^T R_rate (u_0 - u_prev), and weight a rate per sample step, so
    the same R_rate means the same in both.
    """

    ControlPoints: typing.ClassVar[InputRateCostMode]
    Off: typing.ClassVar[InputRateCostMode]
    Trajectory: typing.ClassVar[InputRateCostMode]

class StateBoundMode(enum.Enum):
    """
    Whether and how the MPC bounds the predicted states, chosen with Options.state_bounds.
    """

    Hard: typing.ClassVar[StateBoundMode]
    Off: typing.ClassVar[StateBoundMode]
    Soft: typing.ClassVar[StateBoundMode]

class InputBoundMode(enum.Enum):
    """
    How the MPC enforces the input limits u_min <= u_k <= u_max, chosen with
    Options.input_bounds.

    Bounding the control points of a B-spline bounds every sampled input (the convex
    hull property), but for degree > 1, or degree 1 with non-integer knots, it can
    keep the samples away from the limits, so the inputs do not use the full range.
    A custom basis (Parameterization.fromBasis()) has no such property, so its sampled
    inputs are always bounded, whatever the mode. Refined bounds lie between the two
    in number of constraints and accuracy.
    """

    ControlPoints: typing.ClassVar[InputBoundMode]
    Refined: typing.ClassVar[InputBoundMode]
    Trajectory: typing.ClassVar[InputBoundMode]

class SlewBoundMode(enum.Enum):
    """
    Whether and how the MPC enforces the slew-rate limits |u_k - u_{k-1}| <= du_max
    for k = 1, ..., T-1 (set with MPC.setSlewRate(), per sample step), chosen with
    Options.slew_bounds.

    The limit is the same in every mode; the mode only decides how it is enforced.
    The change from the previous input, u_0 - u_prev, has its own limit
    (Options.slew_initial_input).
    """

    ControlPoints: typing.ClassVar[SlewBoundMode]
    Off: typing.ClassVar[SlewBoundMode]
    Trajectory: typing.ClassVar[SlewBoundMode]

class ModelVariation(enum.Enum):
    """
    Whether the affine model x_{k+1} = A_k x_k + B_k u_k + w_k may change along the
    horizon (k = 0, ..., T-1), chosen with Options.model.

    The varying modes allocate one offset (TimeVaryingOffset) or one model
    (TimeVarying) per horizon step at construction; the time-invariant default
    stores a single model. The model setters without a step index set the same
    model at every step in every mode.
    """

    TimeInvariant: typing.ClassVar[ModelVariation]
    TimeVarying: typing.ClassVar[ModelVariation]
    TimeVaryingOffset: typing.ClassVar[ModelVariation]

class Options:
    """
    The optional costs and constraints of the MPC problem, chosen at construction.

    Every optional cost and constraint is off by default (the states are
    tracked).
    The options fix the layout of the QP, so they can not be changed after
    constructing an MPC instance. The fields are grouped as follows.

    Costs:
        state_output_cost: Track the states (StateOutputCostMode.States, the
            default), the outputs (Outputs), both (StatesAndOutputs), or neither
            (Off), each with a stage and a terminal cost.
        num_outputs: Number of outputs (positive exactly when the outputs are
            tracked).
        use_output_feedthrough: Outputs y_k = C_k x_k + D_k u_k with a direct
            feedthrough D of the sampled inputs, instead of y_k = C_k x_k
            (requires tracked outputs).
        input_cost: InputCostMode.Off (the default), the input cost on the
            control points (ControlPoints), or on the sampled inputs (Trajectory).
        input_rate_cost: InputRateCostMode.Off (the default), the input rate cost
            on the control point differences (ControlPoints), or on the changes of
            the sampled inputs (Trajectory), both from u_{-1} = u_prev.
        use_linear_cost: Enables the linear cost sum_k q_x,k^T x_k + q_u,k^T u_k
            (set with setLinearCostState() and setLinearCostInput()).

    Input constraints (the input limits are always enforced):
        input_bounds: Bound the control points (InputBoundMode.ControlPoints, the
            default), the sampled inputs (InputBoundMode.Trajectory), or the control
            points after knot insertion (InputBoundMode.Refined).
        min_refined_intervals: Minimum number of knot intervals across the horizon
            in the refined representation of InputBoundMode.Refined, which splits
            every interval at least once (non-negative, default 16; 0 splits every
            interval once; if this gives at least T constraints per input,
            InputBoundMode.Trajectory's exact constraints are used instead).
        slew_initial_input: Slew-rate constraint on the initial input
            (|u0 - u_prev| <= u0_slew).
        slew_bounds: SlewBoundMode.Off (the default), or slew-rate bounds
            |u_k - u_{k-1}| <= du_max for k = 1, ..., T-1 enforced on the control
            points (ControlPoints) or the sampled inputs (Trajectory).

    State constraints:
        state_bounds: StateBoundMode.Off (the default), Hard, or Soft state bounds.
        bounded_states: Indices of the states with limits (requires state_bounds
            other than Off). Empty (the default) bounds every state.

    General constraints:
        num_general_constraints_hard: Number of hard general linear constraints
            h_min <= Hx x_k + Hu u_k <= h_max at every step k = 0, ..., T-1 (x_0 is
            the measured state), set with setGeneralConstraintsHard(). Zero (the
            default) disables them.
        num_general_constraints_soft: Number of soft general constraints, each
            with one slack shared over the horizon, set with
            setGeneralConstraintsSoft(). Zero (the default) disables them.
        num_terminal_constraints_hard: Number of hard terminal constraints
            hf_min <= Hf x_T <= hf_max, set with setTerminalConstraintsHard(). Zero
            (the default) disables them.
        num_terminal_constraints_soft: Number of soft terminal constraints, each
            with one slack, set with setTerminalConstraintsSoft(). Zero (the
            default) disables them.

    Model:
        model: One model at every step (ModelVariation.TimeInvariant, the
            default), one offset per step (TimeVaryingOffset), or one model per
            step (TimeVarying).

    """

    input_bounds: InputBoundMode
    input_cost: InputCostMode
    input_rate_cost: InputRateCostMode
    model: ModelVariation
    slew_bounds: SlewBoundMode
    slew_initial_input: bool
    state_bounds: StateBoundMode
    state_output_cost: StateOutputCostMode
    use_linear_cost: bool
    use_output_feedthrough: bool
    def __init__(
        self,
        *,
        state_output_cost: StateOutputCostMode = StateOutputCostMode.States,
        num_outputs: int = 0,
        use_output_feedthrough: bool = False,
        input_cost: InputCostMode = InputCostMode.Off,
        input_rate_cost: InputRateCostMode = InputRateCostMode.Off,
        use_linear_cost: bool = False,
        input_bounds: InputBoundMode = InputBoundMode.ControlPoints,
        min_refined_intervals: int = 16,
        slew_initial_input: bool = False,
        slew_bounds: SlewBoundMode = SlewBoundMode.Off,
        state_bounds: StateBoundMode = StateBoundMode.Off,
        bounded_states: collections.abc.Sequence[int] = [],
        num_general_constraints_hard: int = 0,
        num_general_constraints_soft: int = 0,
        num_terminal_constraints_hard: int = 0,
        num_terminal_constraints_soft: int = 0,
        model: ModelVariation = ModelVariation.TimeInvariant,
    ) -> None:
        """
        Construct an Options struct defining optional MPC configuration features. All
        arguments are keyword-only.

        Args:
            state_output_cost: Track the states (StateOutputCostMode.States, the
                default), the outputs (Outputs), both (StatesAndOutputs), or neither
                (Off), each with a stage and a terminal cost.
            num_outputs: Number of outputs (positive exactly when the outputs are
                tracked).
            use_output_feedthrough: Outputs y_k = C_k x_k + D_k u_k with a direct
                feedthrough D of the sampled inputs, instead of y_k = C_k x_k
                (requires tracked outputs).
            input_cost: InputCostMode.Off (the default), the input cost on the
                control points (ControlPoints), or on the sampled inputs (Trajectory).
            input_rate_cost: InputRateCostMode.Off (the default), the input rate cost
                on the control point differences (ControlPoints), or on the changes of
                the sampled inputs (Trajectory), both from u_{-1} = u_prev.
            use_linear_cost: Enables the linear cost sum_k q_x,k^T x_k + q_u,k^T u_k
                (set with setLinearCostState() and setLinearCostInput()).
            input_bounds: Bound the control points (InputBoundMode.ControlPoints, the
                default), the sampled inputs (InputBoundMode.Trajectory), or the control
                points after knot insertion (InputBoundMode.Refined).
            min_refined_intervals: Minimum number of knot intervals across the horizon
                in the refined representation of InputBoundMode.Refined, which splits
                every interval at least once (non-negative, default 16; 0 splits every
                interval once; if this gives at least T constraints per input,
                InputBoundMode.Trajectory's exact constraints are used instead).
            slew_initial_input: Slew-rate constraint on the initial input
                (|u0 - u_prev| <= u0_slew).
            slew_bounds: SlewBoundMode.Off (the default), or slew-rate bounds
                |u_k - u_{k-1}| <= du_max for k = 1, ..., T-1 enforced on the control
                points (ControlPoints) or the sampled inputs (Trajectory).
            state_bounds: StateBoundMode.Off (the default), Hard, or Soft state bounds.
            bounded_states: Indices of the states with limits (requires state_bounds
                other than Off). Empty (the default) bounds every state.
            num_general_constraints_hard: Number of hard general linear constraints
                h_min <= Hx x_k + Hu u_k <= h_max at every step k = 0, ..., T-1 (x_0 is
                the measured state), set with setGeneralConstraintsHard(). Zero (the
                default) disables them.
            num_general_constraints_soft: Number of soft general constraints, each
                with one slack shared over the horizon, set with
                setGeneralConstraintsSoft(). Zero (the default) disables them.
            num_terminal_constraints_hard: Number of hard terminal constraints
                hf_min <= Hf x_T <= hf_max, set with setTerminalConstraintsHard(). Zero
                (the default) disables them.
            num_terminal_constraints_soft: Number of soft terminal constraints, each
                with one slack, set with setTerminalConstraintsSoft(). Zero (the
                default) disables them.
            model: One model at every step (ModelVariation.TimeInvariant, the
                default), one offset per step (TimeVaryingOffset), or one model per
                step (TimeVarying).
        """

    def __repr__(self) -> str: ...
    def __str__(self) -> str: ...
    @property
    def bounded_states(self) -> list[int]: ...
    @bounded_states.setter
    def bounded_states(self, arg0: collections.abc.Sequence[int]) -> None: ...
    @property
    def min_refined_intervals(self) -> int: ...
    @min_refined_intervals.setter
    def min_refined_intervals(self, arg0: int) -> None: ...
    @property
    def num_general_constraints_hard(self) -> int: ...
    @num_general_constraints_hard.setter
    def num_general_constraints_hard(self, arg0: int) -> None: ...
    @property
    def num_general_constraints_soft(self) -> int: ...
    @num_general_constraints_soft.setter
    def num_general_constraints_soft(self, arg0: int) -> None: ...
    @property
    def num_outputs(self) -> int: ...
    @num_outputs.setter
    def num_outputs(self, arg0: int) -> None: ...
    @property
    def num_terminal_constraints_hard(self) -> int: ...
    @num_terminal_constraints_hard.setter
    def num_terminal_constraints_hard(self, arg0: int) -> None: ...
    @property
    def num_terminal_constraints_soft(self) -> int: ...
    @num_terminal_constraints_soft.setter
    def num_terminal_constraints_soft(self, arg0: int) -> None: ...

class ModelSparsity(enum.Enum):
    """
    Which entries of the model matrices Ad, Bd and, with an output cost, the output matrices C, D the solver tracks, chosen with MPC.initializeSolver(). OSQP fixes the sparsity pattern at initialization, and later updates only change the values of the tracked entries: a model entry outside them must stay zero (a nonzero one is silently dropped). Tracking fewer entries makes each solve cheaper when the model has structural zeros.
    """

    Full: typing.ClassVar[ModelSparsity]
    InitialNonzeros: typing.ClassVar[ModelSparsity]

class Parameterization:
    """
    Encapsulates B-spline input trajectory parameterization for MPC.

    Provides constructors and factory methods for generating knot vectors and
    metadata to map control points to per-step input trajectories over the
    prediction horizon. fromBasis() instead takes any sampled basis matrix (e.g.
    Laguerre functions), whose coefficients play the role of the control points.

    The preferred usage is via the static factory methods for common
    parameterizations.

    Attributes:
        horizon_steps: Number of discrete steps in the MPC horizon.
        degree: Degree of B-spline polynomials (-1 for a custom basis).
        num_control_points: Number of B-spline control points (basis coefficients
            for a custom basis).
        knots: Full knot vector of size num_control_points + degree + 1 (empty for
            a custom basis).
        type: Kind of basis (Parameterization.Type).

    Static Methods:
        makeClampedKnots: Generate a uniform or geometric knot vector to modify.
        makeUniformClampedKnots: Generate a knot vector that can be modified.
        moveBlocking: Factory method for move-blocking parameterization.
        linearInterp: Factory method for linear interpolation parameterization.
        bspline: Factory method for clamped B-spline parameterization.
        fromBasis: Factory method for a custom sampled basis.

    """

    class Type(enum.Enum):
        """
        Kind of basis. Some MPC features rely on B-spline properties (see fromBasis()).
        """

        BSpline: typing.ClassVar[Parameterization.Type]
        Custom: typing.ClassVar[Parameterization.Type]

    @staticmethod
    @typing.overload
    def bspline(
        horizon_steps: int,
        degree: int,
        num_control_points: int,
        knot_ratio: float = 1.0,
    ) -> Parameterization:
        """
        Factory method for clamped B-spline parameterization with uniform or
        geometrically spaced active knots.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            degree: Degree of B-spline polynomials. Must be less than num_control_points.
            num_control_points: Number of B-spline control points. Cannot be greater
                than horizon_steps.
            knot_ratio: Ratio of consecutive knot interval lengths (positive): the
                intervals are proportional to 1, knot_ratio, knot_ratio^2, ... and
                span [0, horizon_steps - 1]. The default of 1 gives uniform knots. A
                ratio above 1 puts short intervals (more flexibility) at the start of
                the horizon and a ratio below 1 puts them at the end.

        Raises:
            ValueError: If the knot intervals are so short that the sampled basis
                does not have full column rank, or if any argument is invalid.

        returns:
            out: Parameterization instance with clamped B-spline structure.
        """

    @staticmethod
    @typing.overload
    def bspline(
        horizon_steps: int,
        degree: int,
        active_knots: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> Parameterization:
        """
        Factory method for clamped B-spline parameterization with custom active knots.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            degree: Degree of B-spline polynomials. Must be less than horizon_steps.
            active_knots: Vector of active knots (need at least deg+1).

        returns:
            out: Parameterization instance with clamped B-spline structure.
        """

    @staticmethod
    def fromBasis(
        horizon_steps: int,
        basis: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
    ) -> Parameterization:
        """
        Factory method for a custom basis given by its samples, e.g. Laguerre
        functions. The input at step k is sum_i basis[k, i] * control_point[i], where
        the control points are the basis coefficients.

        A custom basis is treated as dense (every coefficient can affect every sample:
        band_width = num_control_points, band_start = 0, band_weights = basis
        transposed), and type is Type.Custom, with degree = -1 and empty knots. Since
        the B-spline convex hull property does not hold, an MPC with a custom basis
        bounds every sampled input (whatever Options.input_bounds is) and rejects
        SlewBoundMode.ControlPoints (SlewBoundMode.Trajectory bounds the sampled changes).
        It omits the bounds of samples whose basis row has a norm of at most 1e-9 times
        the largest row norm (e.g. where a Laguerre basis has
        decayed): such a sample can only leave the limits if the coefficients exceed
        them by about 1e9, and its tiny row would hurt the solver's scaling.
        InputCostMode.ControlPoints weights the coefficients (and
        rejects setReferenceInput()); InputCostMode.Trajectory weights the sampled
        inputs.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            basis: Basis sampled at k = 0, ..., horizon_steps-1, of shape
                (horizon_steps, num_control_points) (one column per coefficient), with
                finite entries and full column rank: its smallest singular value must
                exceed 1e-9 times its largest. Full rank does not make the QP well
                conditioned; orthonormalizing the columns (e.g. by numpy.linalg.qr)
                helps for bases such as slowly decaying Laguerre functions. For nearly
                dependent columns, pass instead the left singular vectors whose
                singular values exceed a tolerance (a truncated SVD).

        Raises:
            ValueError: If the shape is wrong, an entry is not finite, or the basis
                does not have full column rank.

        returns:
            out: Parameterization instance with a custom basis.
        """

    @staticmethod
    @typing.overload
    def linearInterp(
        horizon_steps: int, num_control_points: int, knot_ratio: float = 1.0
    ) -> Parameterization:
        """
        Factory method for linear interpolation parameterization with uniform or
        geometrically spaced endpoints.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            num_control_points: Number of B-spline control points. Cannot be greater
                than horizon_steps.
            knot_ratio: Ratio of consecutive knot interval lengths (positive): the
                intervals are proportional to 1, knot_ratio, knot_ratio^2, ... and
                span [0, horizon_steps - 1]. The default of 1 gives uniform knots. A
                ratio above 1 puts short intervals (more flexibility) at the start of
                the horizon and a ratio below 1 puts them at the end.

        Raises:
            ValueError: If the segments are so short that the sampled basis does not
                have full column rank, or if any argument is invalid.

        returns:
            out: Parameterization instance with linear interpolation structure.
        """

    @staticmethod
    @typing.overload
    def linearInterp(
        horizon_steps: int,
        endpoints: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> Parameterization:
        """
        Factory method for linear interpolation parameterization with custom endpoints.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            endpoints: Vector of linear segment endpoint locations. Must include 0 and
                horizon_steps - 1.

        returns:
            out: Parameterization instance with linear interpolation structure.
        """

    @staticmethod
    def makeClampedKnots(
        horizon_steps: int,
        degree: int,
        num_control_points: int,
        knot_ratio: float = 1.0,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Static method for generating a clamped knot vector with uniform or
        geometrically spaced active knots (the knots used by the factories). Useful for
        generating a starting point that can be modified for custom parameterizations.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            degree: Degree of B-spline polynomials. Must be less than num_control_points.
            num_control_points: Number of B-spline control points. Cannot be greater
                than horizon_steps.
            knot_ratio: Ratio of consecutive knot interval lengths (positive): the
                intervals are proportional to 1, knot_ratio, knot_ratio^2, ... and
                span [0, horizon_steps - 1]. The default of 1 gives uniform knots. A
                ratio above 1 puts short intervals (more flexibility) at the start of
                the horizon and a ratio below 1 puts them at the end.

        Raises:
            ValueError: If the knot intervals are so short that the sampled basis
                does not have full column rank, or if any argument is invalid.

        Returns:
            knots: The clamped knot vector.
        """

    @staticmethod
    def makeUniformClampedKnots(
        horizon_steps: int, degree: int, num_control_points: int
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Static method for generating a uniform clamped knot vector. Useful for
        generating a starting point that can be modified for custom parameterizations.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            degree: Degree of B-spline polynomials. Must be less than num_control_points.
            num_control_points: Number of B-spline control points. Cannot be greater
                than horizon_steps.

        Returns:
            knots: The uniform clamped knot vector.
        """

    @staticmethod
    @typing.overload
    def moveBlocking(
        horizon_steps: int, num_control_points: int, knot_ratio: float = 1.0
    ) -> Parameterization:
        """
        Factory method for move-blocking parameterization with uniform or
        geometrically spaced blocks.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            num_control_points: Number of B-spline control points. Cannot be greater
                than horizon_steps.
            knot_ratio: Ratio of consecutive knot interval lengths (positive): the
                intervals are proportional to 1, knot_ratio, knot_ratio^2, ... and
                span [0, horizon_steps - 1]. The default of 1 gives uniform knots. A
                ratio above 1 puts short intervals (more flexibility) at the start of
                the horizon and a ratio below 1 puts them at the end.

        Raises:
            ValueError: If the blocks are so short that some block has no sample of
                its own (the sampled basis would not have full column rank), or if
                any argument is invalid.

        returns:
            out: Parameterization instance with move-blocking structure.
        """

    @staticmethod
    @typing.overload
    def moveBlocking(
        horizon_steps: int,
        change_points: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> Parameterization:
        """
        Factory method for move-blocking parameterization with custom change points.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            change_points: Increasing start times of the blocks. The first must be 0
                and the last at most horizon_steps - 1. horizon_steps - 1 is appended
                to close the last block, so 0, 1, ..., horizon_steps - 1 gives one
                control point per step.

        returns:
            out: Parameterization instance with move-blocking structure.
        """

    @typing.overload
    def __init__(
        self, horizon_steps: int, degree: int, num_control_points: int
    ) -> None:
        """
        Direct constructor for uniform clamped B-spline parameterization.

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            degree: Degree of B-spline polynomials. Must be less than num_control_points.
            num_control_points: Number of B-spline control points. Cannot be greater
                than horizon_steps.
        """

    @typing.overload
    def __init__(
        self,
        horizon_steps: int,
        degree: int,
        knots: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
        Direct constructor for advanced use cases with custom knot vector
        (e.g. unclamped B-splines).

        Args:
            horizon_steps: Number of discrete steps in the MPC horizon.
            degree: Degree of B-spline polynomials. Must be less than horizon_steps.
            knots: Full knot vector with size in the range [2*(degree+1),
                horizon_steps+degree+1]. Must be non-decreasing. The first active
                knot (index degree) must be 0 and the last active knot (index
                len(knots)-degree-1) must be horizon_steps-1; for unclamped splines
                the knots outside them extend beyond [0, horizon_steps-1]. Knots
                among the first and last degree+1 are snapped to 0 and
                horizon_steps-1 when within 1e-9 * horizon_steps (round-off). The
                basis sampled at k = 0, ..., horizon_steps-1 must have full column
                rank: every control point needs its own sample, in increasing order,
                at which its basis function is nonzero (Schoenberg-Whitney). Repeated
                knots are allowed, except an interior knot equal to the first active
                knot or, for degree > 0, the last.
        """

    def __repr__(self) -> str: ...
    def __str__(self) -> str: ...
    def evaluate(
        self,
        input_dim: int,
        control_points: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Evaluate an input trajectory from provided control_points.

        Args:
            input_dim: Dimension of input vector.
            control_points (vector): Parameterized input trajectory as a vector of size
                input_dim*num_control_points.

        Returns:
            input_traj (vector): The evaluated input trajectory.
        """

    def getBasisMatrix(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Dense sampled basis, the matrix fromBasis() takes.

        Entry (k, i) is the weight of control point i in the input at step k, so for one
        input the trajectory is the basis times the control points. Assembled from the
        band (see band_weights) on each call, so it allocates; keep it out of control
        loops.

        Returns:
            basis (matrix): Basis of size horizon_steps x num_control_points.
        """

    @property
    def band_start(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.int32], "[m, 1]"]:
        """
        Index of the first control point that affects the input at each step k (size horizon_steps).
        """

    @property
    def band_weights(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Basis weights in banded form (band_width x horizon_steps). The input at step k is sum_i band_weights[i, k] * control_point[band_start[k] + i].
        """

    @property
    def band_width(self) -> int:
        """
        Number of consecutive control points that can affect one sampled input (degree + 1 for B-splines).
        """

    @property
    def degree(self) -> int: ...
    @property
    def horizon_steps(self) -> int: ...
    @property
    def knots(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]: ...
    @property
    def num_control_points(self) -> int: ...
    @property
    def type(self) -> Parameterization.Type:
        """
        Kind of basis.
        """

class Discretizer:
    """
    Discretizes a continuous-time affine model dx/dt = Ac x + Bc u + wc into
    x_next = Ad x + Bd u + wd, assuming the input is held constant over each time
    step (zero-order hold).

    The result is exact up to the truncation tolerance: Ad = exp(Ac dt),
    Bd = G Bc, and wd = G wc with G = integral_0^dt exp(Ac s) ds. The matrix
    exponential is computed with scaling and squaring. The last G is kept, so a new
    model offset can be discretized without recomputing the matrix exponential
    (see discretizeOffset()). Useful on its own for simulation and for
    updating the affine approximation of a nonlinear model.
    """

    def __init__(self, state_dim: int, input_dim: int) -> None:
        """
        Construct a Discretizer for models of the given dimensions.

        Args:
            state_dim: State vector dimension (positive).
            input_dim: Input vector dimension (positive).

        Raises:
            ValueError: If a dimension is not positive.
        """

    def __repr__(self) -> str: ...
    def discretize(
        self,
        Ac: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        Bc: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        wc: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        dt: float,
        tol: float = 1e-10,
    ) -> tuple[
        typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"],
        typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"],
        typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ]:
        """
        Discretize a continuous-time affine model.

        Args:
            Ac: Continuous-time state matrix (state_dim x state_dim).
            Bc: Continuous-time input matrix (state_dim x input_dim).
            wc: Continuous-time model offset (size state_dim).
            dt: Time step in seconds (positive).
            tol: Truncation tolerance for the Taylor series (positive). The actual
                error is typically two to three orders of magnitude smaller than tol.
                The default gives results close to machine precision; larger values
                (e.g., 1e-6) save a few matrix products.

        Returns:
            (Ad, Bd, wd): Discrete-time state matrix, input matrix, and model offset.

        Raises:
            ValueError: If a size is wrong, dt or tol is not positive, or Ac*dt is not
                finite.
        """

    def discretizeOffset(
        self, wc: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Discretize only a model offset with the state matrix and time step of the last
        discretize() call: wd = G wc. Costs one matrix-vector product, with no matrix
        exponential.

        Args:
            wc: Continuous-time model offset (size state_dim).

        Returns:
            wd: Discrete-time model offset.

        Raises:
            ValueError: If wc has the wrong size.
            RuntimeError: If discretize() has not been called.
        """

    def getExponentialIntegral(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get a copy of G = integral_0^dt exp(Ac s) ds from the last discretize() call
        (Bd = G Bc, wd = G wc).

        Raises:
            RuntimeError: If discretize() has not been called.
        """

    def getInputDim(self) -> int:
        """
        Get the input dimension.
        """

    def getStateDim(self) -> int:
        """
        Get the state dimension.
        """

    def hasDiscretized(self) -> bool:
        """
        Whether discretize() has been called.
        """

class OSQPSettings:
    """
    OSQP solver settings.

    Most users will likely not need to modify the default settings, but they are
    exposed here for advanced use cases. See OSQP documentation for details on each
    setting: https://osqp.org/docs/interfaces/solver_settings.html.

    Note: `eps_abs` and `eps_rel` are the main tolerances for convergence.
    Tightening these can improve solution accuracy but may increase solve time.
    Defaults are usually sufficient for MPC applications, but can be adjusted if
    convergence is an issue. OSQP default is 1e-3 while affine_mpc defaults to 1e-6.
    affine_mpc also tightens `eps_dual_inf` to 1e-6 (OSQP: 1e-4), since a looser
    value can report a badly conditioned but solvable QP as DualInfeasible.

    Attributes:
        adaptive_rho: When rho is adapted (AdaptiveRhoType): Disabled, every
            adaptive_rho_interval iterations (Iterations), after a fraction of
            the setup time (Time, needs OSQP built with profiling), or when the
            KKT error has decreased to adaptive_rho_fraction of its value at the
            last adaptation (KKTError).
        adaptive_rho_fraction: Fraction of the setup time (Time) or of the KKT
            error at the last adaptation (KKTError) at which rho is adapted.
        adaptive_rho_interval: Iterations between rho adaptations (Iterations);
            zero chooses it from check_termination.
        adaptive_rho_tolerance: Minimum ratio between a new rho and the current
            one to change it.
        alpha: Relaxation parameter. Default for QP solvers is 1.6.
            =1: no relaxation (standard ADMM).
            >1: over-relaxation (can improve convergence in some cases).
            <1: under-relaxation (rarely useful).

            If iters is high, consider increasing to 1.6-1.8. If oscillations occur,
            consider decreasing to 1.4-1.5. Can also try 1.0 for standard ADMM if
            convergence is an issue.
        cg_max_iter: Maximum iterations for conjugate gradient linear system solver.
        cg_precond: Preconditioner type for conjugate gradient solver.
        cg_tol_fraction: Conjugate gradient tolerance as fraction of initial residual.
        cg_tol_reduction: Number of conjugate gradient iterations before tol is halved.
        check_dualgap: Check duality gap at each iteration for termination.
        check_termination: Check termination interval.
        delta: Regularization parameter for linear system solver.
        eps_abs: Absolute tolerance for termination.
        eps_dual_inf: Dual infeasibility tolerance for termination.
        eps_prim_inf: Primal infeasibility tolerance for termination.
        eps_rel: Relative tolerance for termination.
        linsys_solver: Linear system solver to use (direct, indirect, or unknown).
        max_iter: Maximum number of iterations.
        polishing: Enable polishing of the solution, which performs an additional
            solve after convergence to polish the solution. This can improve
            accuracy near,constraint limits, but adds computation time. For example,
            if the solution is at input saturation, tolerances may cause the
            solution to be slightly outside the limits, and polishing can help
            ensure the final solution respects the limits more accurately.
            An alternative to polishing is to saturate the solution after solving.
        polish_refine_iter: Number of refinement iterations for polishing.
        profiler_level: Level of detail for profiler annotations.
        rho: ADMM step size.
        rho_is_vec: Whether rho is a scalar or vector.
        scaled_termination: Check termination conditions on scaled residuals.
        scaling: Enable problem data scaling.
        sigma: ADMM regularization parameter.
        time_limit: Time limit for solver in seconds.
        verbose: Enable verbose output from OSQP for each solve, which may be useful
            for debugging. For general MPC usage, this should be false.
        warm_starting: Enable warm starting with previous solution.

    """

    class LinsysSolverType(enum.Enum):
        """
        Enum for linear system solver type.
        """

        DirectSolver: typing.ClassVar[OSQPSettings.LinsysSolverType]
        IndirectSolver: typing.ClassVar[OSQPSettings.LinsysSolverType]
        UnknownSolver: typing.ClassVar[OSQPSettings.LinsysSolverType]

    class PreconditionerType(enum.Enum):
        """
        Enum for preconditioner type.
        """

        DiagonalPreconditioner: typing.ClassVar[OSQPSettings.PreconditionerType]
        NoPreconditioner: typing.ClassVar[OSQPSettings.PreconditionerType]

    class AdaptiveRhoType(enum.Enum):
        """
        When OSQP adapts rho.
        """

        Disabled: typing.ClassVar[OSQPSettings.AdaptiveRhoType]
        Iterations: typing.ClassVar[OSQPSettings.AdaptiveRhoType]
        KKTError: typing.ClassVar[OSQPSettings.AdaptiveRhoType]
        Time: typing.ClassVar[OSQPSettings.AdaptiveRhoType]

    adaptive_rho: OSQPSettings.AdaptiveRhoType
    cg_precond: OSQPSettings.PreconditionerType
    check_dualgap: bool
    linsys_solver: OSQPSettings.LinsysSolverType
    polishing: bool
    rho_is_vec: bool
    scaled_termination: bool
    verbose: bool
    warm_starting: bool
    @staticmethod
    def fromOSQPDefaults() -> OSQPSettings:
        """
        Factory method to create OSQPSettings with OSQP default values.
        """

    def __init__(self) -> None:
        """
        Constructor sets affine_mpc recommended values.
        """

    def __repr__(self) -> str: ...
    def __str__(self) -> str: ...
    @property
    def adaptive_rho_fraction(self) -> float: ...
    @adaptive_rho_fraction.setter
    def adaptive_rho_fraction(self, arg0: float) -> None: ...
    @property
    def adaptive_rho_interval(self) -> int: ...
    @adaptive_rho_interval.setter
    def adaptive_rho_interval(self, arg0: int) -> None: ...
    @property
    def adaptive_rho_tolerance(self) -> float: ...
    @adaptive_rho_tolerance.setter
    def adaptive_rho_tolerance(self, arg0: float) -> None: ...
    @property
    def alpha(self) -> float: ...
    @alpha.setter
    def alpha(self, arg0: float) -> None: ...
    @property
    def cg_max_iter(self) -> int: ...
    @cg_max_iter.setter
    def cg_max_iter(self, arg0: int) -> None: ...
    @property
    def cg_tol_fraction(self) -> float: ...
    @cg_tol_fraction.setter
    def cg_tol_fraction(self, arg0: float) -> None: ...
    @property
    def cg_tol_reduction(self) -> int: ...
    @cg_tol_reduction.setter
    def cg_tol_reduction(self, arg0: int) -> None: ...
    @property
    def check_termination(self) -> int: ...
    @check_termination.setter
    def check_termination(self, arg0: int) -> None: ...
    @property
    def delta(self) -> float: ...
    @delta.setter
    def delta(self, arg0: float) -> None: ...
    @property
    def eps_abs(self) -> float: ...
    @eps_abs.setter
    def eps_abs(self, arg0: float) -> None: ...
    @property
    def eps_dual_inf(self) -> float: ...
    @eps_dual_inf.setter
    def eps_dual_inf(self, arg0: float) -> None: ...
    @property
    def eps_prim_inf(self) -> float: ...
    @eps_prim_inf.setter
    def eps_prim_inf(self, arg0: float) -> None: ...
    @property
    def eps_rel(self) -> float: ...
    @eps_rel.setter
    def eps_rel(self, arg0: float) -> None: ...
    @property
    def max_iter(self) -> int: ...
    @max_iter.setter
    def max_iter(self, arg0: int) -> None: ...
    @property
    def polish_refine_iter(self) -> int: ...
    @polish_refine_iter.setter
    def polish_refine_iter(self, arg0: int) -> None: ...
    @property
    def profiler_level(self) -> int: ...
    @profiler_level.setter
    def profiler_level(self, arg0: int) -> None: ...
    @property
    def rho(self) -> float: ...
    @rho.setter
    def rho(self, arg0: float) -> None: ...
    @property
    def scaling(self) -> int: ...
    @scaling.setter
    def scaling(self, arg0: int) -> None: ...
    @property
    def sigma(self) -> float: ...
    @sigma.setter
    def sigma(self, arg0: float) -> None: ...
    @property
    def time_limit(self) -> float: ...
    @time_limit.setter
    def time_limit(self, arg0: float) -> None: ...

class DAQPSettings:
    """
    DAQP solver settings; the defaults are DAQP's.

    Pass them to MPC.initializeSolver() to solve with DAQP, a dense active-set
    solver, instead of OSQP (condensed formulation only). The class exists in every
    build, but initializing with it needs a library built with DAQP; check with
    hasDAQP().

    Attributes:
        primal_tol: Tolerance for primal infeasibility: constraints may be violated
            by up to this much.
        dual_tol: Tolerance for dual infeasibility (the sign of the multipliers).
        iter_limit: Maximum number of active-set iterations.
        time_limit: Time limit for a solve (seconds); zero or negative for none.
        eps_prox: Proximal-point regularization, which lets DAQP solve QPs whose
            cost matrix P is only positive semidefinite (singular). Negative (the
            default, -1e-6): automatic, used only when P is singular or too
            ill-conditioned to factorize, starting from |eps_prox|. Positive: always
            used, with this eps. Zero: never used, so a singular P makes
            initializeSolver() return False (or, after a weight or model change,
            the next solve return UpdateFailed).
    """

    def __init__(self) -> None:
        """
        Constructor sets DAQP's default values.
        """

    def __repr__(self) -> str: ...
    @property
    def dual_tol(self) -> float: ...
    @dual_tol.setter
    def dual_tol(self, arg0: float) -> None: ...
    @property
    def eps_prox(self) -> float: ...
    @eps_prox.setter
    def eps_prox(self, arg0: float) -> None: ...
    @property
    def iter_limit(self) -> int: ...
    @iter_limit.setter
    def iter_limit(self, arg0: int) -> None: ...
    @property
    def primal_tol(self) -> float: ...
    @primal_tol.setter
    def primal_tol(self, arg0: float) -> None: ...
    @property
    def time_limit(self) -> float: ...
    @time_limit.setter
    def time_limit(self, arg0: float) -> None: ...

class SolveStatus(enum.Enum):
    """
    Enum for reporting the status of an MPC solve.

    After PrimalInfeasible, DualInfeasible, or OtherFailure the solver has no solution, and the solution getters of MPC return NaN. After MaxIterReached or TimeLimitReached they return the solver's last iterate, which is finite but may violate the constraints.
    """

    DualInfeasible: typing.ClassVar[SolveStatus]
    MaxIterReached: typing.ClassVar[SolveStatus]
    NotInitialized: typing.ClassVar[SolveStatus]
    OtherFailure: typing.ClassVar[SolveStatus]
    PrimalInfeasible: typing.ClassVar[SolveStatus]
    SolvedInaccurate: typing.ClassVar[SolveStatus]
    Success: typing.ClassVar[SolveStatus]
    TimeLimitReached: typing.ClassVar[SolveStatus]
    UpdateFailed: typing.ClassVar[SolveStatus]

class SolveInfo:
    """
    Solver diagnostics from the most recent solve. Obtain with
    MPC.getSolveInfo(). mpc_solve_time - qp_solve_time is the time spent
    outside the QP solver (QP assembly, data updates, and refactorization). Work
    done in MPC.prepare() is reported separately in prepare_time.
    """

    def __repr__(self) -> str: ...
    @property
    def dual_residual(self) -> float:
        """
        Dual residual of the solution: max norm of P z + q + A^T y, with y from MPC.getDualSolution(), as the solver reports it. NaN if the solver does not report it, or before the first solve. Both residuals are absolute: compare them with your own tolerance rather than reading them as pass or fail.
        """

    @property
    def iterations(self) -> int:
        """
        Number of solver iterations.
        """

    @property
    def mpc_solve_time(self) -> float:
        """
        Duration of the whole last solve() call after initialization, including QP assembly, data updates, refactorization, and the solver (seconds). Does not depend on OSQP profiling.
        """

    @property
    def objective(self) -> float:
        """
        QP objective value 1/2 z^T P z + q^T z at the solution. Omits constant terms of the MPC cost, so it is not the full MPC cost. NaN when the solve has no solution (see SolveStatus).
        """

    @property
    def prepare_time(self) -> float:
        """
        Total duration of the prepare() calls between the previous solve() and this one (seconds), zero if there were none. prepare_time + mpc_solve_time is the MPC's work for the step; mpc_solve_time alone is its latency.
        """

    @property
    def primal_residual(self) -> float:
        """
        Primal residual of the solution: the largest violation of l <= A z <= u (max norm), as the solver reports it. NaN if the solver does not report it, or before the first solve.
        """

    @property
    def qp_solve_time(self) -> float:
        """
        Time the QP solver spent solving, including polishing (seconds). Zero when OSQP is built without profiling.
        """

    @property
    def status(self) -> SolveStatus:
        """
        Result of the solve. NotInitialized before initializeSolver(), and OtherFailure after initialization but before the first solve.
        """

class QuadraticProgram:
    """
    The QP an MPC solves,
    minimize 1/2 z^T P z + q^T z subject to l <= A z <= u,
    for analysis or for handing to another solver. Obtain with MPC.getQP() or
    MPC.assembleQP().

    P and A are scipy.sparse.csc_matrix objects holding the nonzero entries of the
    QP, in the same form for every formulation; P is full symmetric (both
    triangles). Reading P or A needs SciPy (pip install "affine-mpc[sparse]").
    The cost omits the constant terms of the MPC cost, so its value at the solution
    is not the full MPC cost. Equality rows have l = u, and unbounded sides are
    +-inf. The order of the variables z and of the rows of A is given by
    MPC.getQPVariableBlocks() and MPC.getQPConstraintBlocks().
    """

    def __init__(self) -> None:
        """
        Empty QP, to pass to MPC.assembleQP().
        """

    @property
    def A(self) -> scipy.sparse.csc_matrix:
        """
        Constraint matrix (scipy.sparse.csc_matrix).
        """

    @A.setter
    def A(self, arg0: scipy.sparse.csc_matrix) -> None: ...
    @property
    def P(self) -> scipy.sparse.csc_matrix:
        """
        Cost matrix (full symmetric, scipy.sparse.csc_matrix).
        """

    @P.setter
    def P(self, arg0: scipy.sparse.csc_matrix) -> None: ...
    @property
    def l(self) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Constraint lower bounds.
        """

    @l.setter
    def l(
        self, arg0: typing.Annotated[numpy.typing.ArrayLike, numpy.float64, "[m, 1]"]
    ) -> None: ...
    @property
    def q(self) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Cost vector.
        """

    @q.setter
    def q(
        self, arg0: typing.Annotated[numpy.typing.ArrayLike, numpy.float64, "[m, 1]"]
    ) -> None: ...
    @property
    def u(self) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Constraint upper bounds.
        """

    @u.setter
    def u(
        self, arg0: typing.Annotated[numpy.typing.ArrayLike, numpy.float64, "[m, 1]"]
    ) -> None: ...

class QPBlock:
    """
    A named block of QP variables or constraint rows: indices offset, ...,
    offset + size - 1. Returned by MPC.getQPVariableBlocks() and
    MPC.getQPConstraintBlocks().
    """

    def __repr__(self) -> str: ...
    @property
    def name(self) -> str:
        """
        Block name, e.g. 'control_points' or 'input_bounds'.
        """

    @property
    def offset(self) -> int:
        """
        Index of the first variable or row.
        """

    @property
    def size(self) -> int:
        """
        Number of variables or rows.
        """

class Formulation(enum.Enum):
    """
    How the QP represents the predicted states.

    Both formulations solve the same MPC problem and give the same solution (up to
    the solver tolerance); they differ in the size and sparsity of the QP, and so
    in solve time.
    """

    Condensed: typing.ClassVar[Formulation]
    Sparse: typing.ClassVar[Formulation]

class MPC:
    """
    Model predictive control of an affine model, solved as a QP with OSQP.

    Optimizes the control points of an input trajectory parameterization
    (B-splines, move-blocking, or a custom basis) subject to the costs and
    constraints enabled in Options. The formulation (condensed or sparse) chooses
    how the QP represents the predicted states; it is fixed at construction and
    does not change the interface.

    Setters only validate and store their values; all QP work happens in solve(),
    or earlier in the optional prepare().
    """

    @typing.overload
    def __init__(
        self,
        state_dim: int,
        input_dim: int,
        param: Parameterization,
        opts: Options = Options(),
        *,
        formulation: Formulation = Formulation.Condensed,
    ) -> None:
        """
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
        """

    @typing.overload
    def __init__(
        self,
        state_dim: int,
        input_dim: int,
        horizon_steps: int,
        opts: Options = Options(),
        *,
        formulation: Formulation = Formulation.Condensed,
    ) -> None:
        """
        Construct an MPC that optimizes every input of the horizon (no
        parameterization: move-blocking with one control point per step).

        Args:
            state_dim: State vector dimension.
            input_dim: Input vector dimension.
            horizon_steps: Number of discrete time steps in the horizon.
            opts: Optional MPC configuration features to enable.
            formulation: How the QP represents the predicted states (keyword only).
        """

    def __repr__(self) -> str: ...
    def __str__(self) -> str: ...
    def assembleQP(
        self,
        x0: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        qp: QuadraticProgram,
    ) -> None:
        """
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
        """

    def emptyModel(
        self,
    ) -> tuple[
        numpy.typing.NDArray[numpy.float64],
        numpy.typing.NDArray[numpy.float64],
        numpy.typing.NDArray[numpy.float64],
    ]:
        """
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
        """

    def getBoundedStates(self) -> list[int]:
        """
        Get the indices of the bounded states (Options.bounded_states, or every state
        when it is empty; none with StateBoundMode.Off).
        """

    @typing.overload
    def getDualSolution(
        self,
        y: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, 1]", "flags.writeable"
        ],
    ) -> typing.Annotated[
        numpy.typing.NDArray[numpy.float64], "[m, 1]", "flags.writeable"
    ]:
        """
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
        """

    @typing.overload
    def getDualSolution(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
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
        """

    def getFormulation(self) -> Formulation:
        """
        Get the formulation chosen at construction.
        """

    def getGeneralConstraintInputMatrixHard(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get the input matrix Hu of the hard general constraints (zero until
        setGeneralConstraintsHard()).

        Raises:
            RuntimeError: If `num_general_constraints_hard` is zero.
        """

    def getGeneralConstraintInputMatrixSoft(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get the input matrix Hu of the soft general constraints (zero until
        setGeneralConstraintsSoft()).

        Raises:
            RuntimeError: If `num_general_constraints_soft` is zero.
        """

    def getGeneralConstraintL1Penalties(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the L1 penalties of the soft general constraints (zero until
        setGeneralConstraintPenalties()).

        Raises:
            RuntimeError: If `num_general_constraints_soft` is zero.
        """

    def getGeneralConstraintL2Penalties(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the L2 penalties of the soft general constraints (zero until
        setGeneralConstraintPenalties()).

        Raises:
            RuntimeError: If `num_general_constraints_soft` is zero.
        """

    def getGeneralConstraintMaxHard(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the upper bounds of the hard general constraints (+inf until
        setGeneralConstraintsHard()).

        Raises:
            RuntimeError: If `num_general_constraints_hard` is zero.
        """

    def getGeneralConstraintMaxSoft(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the upper bounds of the soft general constraints (+inf until
        setGeneralConstraintsSoft()).

        Raises:
            RuntimeError: If `num_general_constraints_soft` is zero.
        """

    def getGeneralConstraintMinHard(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the lower bounds of the hard general constraints (-inf until
        setGeneralConstraintsHard()).

        Raises:
            RuntimeError: If `num_general_constraints_hard` is zero.
        """

    def getGeneralConstraintMinSoft(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the lower bounds of the soft general constraints (-inf until
        setGeneralConstraintsSoft()).

        Raises:
            RuntimeError: If `num_general_constraints_soft` is zero.
        """

    def getGeneralConstraintStateMatrixHard(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get the state matrix Hx of the hard general constraints (zero until
        setGeneralConstraintsHard()).

        Raises:
            RuntimeError: If `num_general_constraints_hard` is zero.
        """

    def getGeneralConstraintStateMatrixSoft(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get the state matrix Hx of the soft general constraints (zero until
        setGeneralConstraintsSoft()).

        Raises:
            RuntimeError: If `num_general_constraints_soft` is zero.
        """

    @typing.overload
    def getInputControlPoints(
        self, control_points: numpy.ndarray[typing.Any, numpy.dtype[typing.Any]]
    ) -> numpy.ndarray[typing.Any, numpy.dtype[typing.Any]]:
        """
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
        """

    @typing.overload
    def getInputControlPoints(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the control points that parameterize the input trajectory from the previous
        solve.

        Returns:
            control_points: (num_control_points, input_dim) array, row j holding
                control point j.

        Raises:
            RuntimeError: If the solver has not been initialized.
        """

    def getInputMax(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the upper input limit (+inf until setInputLimits()).
        """

    def getInputMin(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the lower input limit (-inf until setInputLimits()).
        """

    def getInputRateWeights(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the diagonal of the input rate weight matrix R_rate (size input_dim).

        Raises:
            RuntimeError: If `input_rate_cost` is Off.
        """

    @typing.overload
    def getInputTrajectory(
        self, u_traj: numpy.ndarray[typing.Any, numpy.dtype[typing.Any]]
    ) -> numpy.ndarray[typing.Any, numpy.dtype[typing.Any]]:
        """
        Get the full input trajectory from the previous solve, writing it into u_traj.

        Args:
            u_traj: Writable C-contiguous float64 array of shape
                (horizon_steps, input_dim) or (horizon_steps * input_dim,).

        Returns:
            u_traj: The same array, row k holding u_k.

        Raises:
            RuntimeError: If the solver has not been initialized.
            ValueError: If u_traj has the wrong shape, dtype, or layout.
        """

    @typing.overload
    def getInputTrajectory(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the full input trajectory from the previous solve.

        Returns:
            u_traj: (horizon_steps, input_dim) array, row k holding u_k.

        Raises:
            RuntimeError: If the solver has not been initialized.
        """

    def getInputWeights(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the diagonal of the input weight matrix R (size input_dim).

        Raises:
            RuntimeError: If `input_cost` is InputCostMode.Off.
        """

    def getLinearCostInputTrajectory(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the linear input cost as a (horizon_steps, input_dim) array, row k holding
        q_u,k (zero until set).

        Raises:
            RuntimeError: If `use_linear_cost` is False.
        """

    def getLinearCostStateTrajectory(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the linear state cost as a (horizon_steps, state_dim) array, row k holding
        q_x,k+1 (zero until set).

        Raises:
            RuntimeError: If `use_linear_cost` is False.
        """

    def getModelDiscrete(self, k: int) -> tuple[
        typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"],
        typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"],
        typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ]:
        """
        Get the discrete model of horizon step k, x_{k+1} = A_k x_k + B_k u_k + w_k, as
        last set (the shared model with a time-invariant model or offset; zero before
        any model setter).

        Args:
            k: Horizon step (0 <= k < horizon_steps).

        Returns:
            (Ad, Bd, wd): A_k, B_k, and w_k.

        Raises:
            ValueError: If k is out of range.
        """

    def getModelSparsity(self) -> ModelSparsity:
        """
        The model sparsity passed to initializeSolver() (the default, ModelSparsity.InitialNonzeros, before it is called).
        """

    @typing.overload
    def getNextInput(
        self,
        u0: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, 1]", "flags.writeable"
        ],
    ) -> typing.Annotated[
        numpy.typing.NDArray[numpy.float64], "[m, 1]", "flags.writeable"
    ]:
        """
        Get the next input to apply (initial input from optimized trajectory) from the
        previous solve.

        Args:
            u0: Result will be stored here (equivalent to return value).

        Returns:
            u0: Initial input from optimized trajectory (next to apply).

        Raises:
            RuntimeError: If the solver has not been initialized.
            ValueError: If u0 has the wrong size.
        """

    @typing.overload
    def getNextInput(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the next input to apply (initial input from optimized trajectory) from the
        previous solve.

        returns:
            u0: Initial input from optimized trajectory (next to apply).

        Raises:
            RuntimeError: If the solver has not been initialized.
        """

    def getNumQPConstraints(self) -> int:
        """
        Get the number of QP constraint rows (the rows of A).
        """

    def getNumQPVariables(self) -> int:
        """
        Get the number of QP variables (the size of z).
        """

    def getOptions(self) -> Options:
        """
        Get a copy of the options enabled at construction.
        """

    def getOutputInputMatrix(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the output input matrix D (zero unless set with setOutputMatrices()), or
        D_0, ..., D_{T-1} as a (T, num_outputs, input_dim) array with
        ModelVariation.TimeVarying.

        Raises:
            RuntimeError: If `use_output_feedthrough` is False.
        """

    def getOutputMatrices(self, k: int) -> tuple:
        """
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
        """

    def getOutputStateMatrix(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the output state matrix C (zero until setOutputMatrices()), or C_0, ...,
        C_T as a (T + 1, num_outputs, state_dim) array with ModelVariation.TimeVarying.

        Raises:
            RuntimeError: If the outputs are not tracked.
        """

    def getOutputWeights(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the output weights W (ones until setOutputWeights()).

        Raises:
            RuntimeError: If the outputs are not tracked.
        """

    def getOutputWeightsTerminal(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the terminal output weights W_f (W unless set with
        setOutputWeightsTerminal()).

        Raises:
            RuntimeError: If the outputs are not tracked.
        """

    def getParameterization(self) -> Parameterization:
        """
        Get a copy of the input trajectory parameterization.
        """

    @typing.overload
    def getPredictedStateTrajectory(
        self, x_traj: numpy.ndarray[typing.Any, numpy.dtype[typing.Any]]
    ) -> numpy.ndarray[typing.Any, numpy.dtype[typing.Any]]:
        """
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
        """

    @typing.overload
    def getPredictedStateTrajectory(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the predicted state trajectory x_1, ..., x_T from the previous solve.

        Returns:
            x_traj: (horizon_steps, state_dim) array, row k holding x_{k+1}.

        Raises:
            RuntimeError: If the solver has not been initialized.
        """

    def getPreviousInput(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the previous input used by the initial slew rate constraint and the input
        rate cost. Updated automatically after each solve that returns `Success` or
        `SolvedInaccurate`.

        Raises:
            RuntimeError: If `slew_initial_input` is disabled and `input_rate_cost` is
                Off.
        """

    def getQP(self) -> QuadraticProgram:
        """
        Analysis aid: get the QP as last written by solve(), prepare(), or assembleQP(),
        for analysis, debugging, or handing to another solver.

        Setters do not change it; to get the QP for the current settings and a given
        initial state without solving, use assembleQP(). Copies the QP, so not intended
        for the control loop.

        Returns:
            qp (QuadraticProgram): The QP; reading its P or A needs SciPy.
        """

    def getQPConstraintBlocks(self) -> list[QPBlock]:
        """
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
        """

    def getQPCostMatrix(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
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
        """

    def getQPVariableBlocks(self) -> list[QPBlock]:
        """
        Get the blocks of QP variables z, in order: "control_points" (input
        coefficients), then for the sparse formulation "states" (x_1, ..., x_T,
        state_dim each), then the slacks of the soft constraints: "state_slacks" (one
        per bounded state), "general_slacks", and "terminal_slacks" (one per soft
        constraint). Together they cover every variable. For analysis; allocates the
        list, so not intended for the control loop.

        Returns:
            blocks (list[QPBlock]): The variable blocks in order.
        """

    def getReferenceInputControlPoints(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the reference input control points as a
        (num_control_points, input_dim) array, row j holding control point j.

        Raises:
            RuntimeError: If `input_cost` is not InputCostMode.ControlPoints.
        """

    def getReferenceInputTrajectory(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the reference sampled input trajectory as a (horizon_steps, input_dim)
        array, row k holding u_ref,k.

        Raises:
            RuntimeError: If `input_cost` is not InputCostMode.Trajectory.
        """

    def getReferenceOutputTrajectory(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the reference outputs as a (horizon_steps + 1, num_outputs) array, row k
        holding y_ref,k (zero until set).

        Raises:
            RuntimeError: If the outputs are not tracked.
        """

    def getReferenceStateTrajectory(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Get the reference state trajectory as a (horizon_steps, state_dim) array, row k holding x_ref,k+1.
        """

    def getSlewRate(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the slew-rate limit per sample step (+inf until setSlewRate()).

        Raises:
            RuntimeError: If `slew_bounds` is Off.
        """

    def getSlewRateInitial(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the initial input slew rate (+inf until setSlewRateInitial()).

        Raises:
            RuntimeError: If `slew_initial_input` is not enabled.
        """

    def getSolveInfo(self) -> SolveInfo:
        """
        Get solver diagnostics from the last solve() (status, iterations, objective,
        residuals, and timing).

        After a solve() that returned `UpdateFailed`, the solver fields still describe
        the previous solve, while `mpc_solve_time` covers the failed call.
        `prepare_time` covers the prepare() calls between the previous solve() and
        the last one.

        Returns:
            info (SolveInfo): Default values (status `NotInitialized`) before
                initializeSolver().
        """

    def getStateBoundL1Penalties(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the L1 penalties of the soft state limits (zero until
        setStateBoundPenalties()).

        Raises:
            RuntimeError: If Options.state_bounds is not Soft.
        """

    def getStateBoundL2Penalties(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the L2 penalties of the soft state limits (zero until
        setStateBoundPenalties()).

        Raises:
            RuntimeError: If Options.state_bounds is not Soft.
        """

    def getStateMax(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the upper limits of the bounded states (+inf until setStateLimits()).

        Raises:
            RuntimeError: If Options.state_bounds is Off.
        """

    def getStateMin(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the lower limits of the bounded states (-inf until setStateLimits()).

        Raises:
            RuntimeError: If Options.state_bounds is Off.
        """

    def getStateWeights(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the diagonal of the state weight matrix Q (size state_dim).
        """

    def getStateWeightsTerminal(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get the terminal state weight matrix Q_f (state_dim x state_dim), diagonal or dense (see setStateWeightsTerminal()).
        """

    def getTerminalConstraintL1Penalties(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the L1 penalties of the soft terminal constraints (zero until
        setTerminalConstraintPenalties()).

        Raises:
            RuntimeError: If `num_terminal_constraints_soft` is zero.
        """

    def getTerminalConstraintL2Penalties(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the L2 penalties of the soft terminal constraints (zero until
        setTerminalConstraintPenalties()).

        Raises:
            RuntimeError: If `num_terminal_constraints_soft` is zero.
        """

    def getTerminalConstraintMatrixHard(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get the state matrix Hf of the hard terminal constraints (zero until
        setTerminalConstraintsHard()).

        Raises:
            RuntimeError: If `num_terminal_constraints_hard` is zero.
        """

    def getTerminalConstraintMatrixSoft(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
        """
        Get the state matrix Hf of the soft terminal constraints (zero until
        setTerminalConstraintsSoft()).

        Raises:
            RuntimeError: If `num_terminal_constraints_soft` is zero.
        """

    def getTerminalConstraintMaxHard(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the upper bounds of the hard terminal constraints (+inf until
        setTerminalConstraintsHard()).

        Raises:
            RuntimeError: If `num_terminal_constraints_hard` is zero.
        """

    def getTerminalConstraintMaxSoft(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the upper bounds of the soft terminal constraints (+inf until
        setTerminalConstraintsSoft()).

        Raises:
            RuntimeError: If `num_terminal_constraints_soft` is zero.
        """

    def getTerminalConstraintMinHard(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the lower bounds of the hard terminal constraints (-inf until
        setTerminalConstraintsHard()).

        Raises:
            RuntimeError: If `num_terminal_constraints_hard` is zero.
        """

    def getTerminalConstraintMinSoft(
        self,
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Get the lower bounds of the soft terminal constraints (-inf until
        setTerminalConstraintsSoft()).

        Raises:
            RuntimeError: If `num_terminal_constraints_soft` is zero.
        """

    @typing.overload
    def initializeSolver(
        self,
        solver_settings: OSQPSettings = OSQPSettings(),
        model_sparsity: ModelSparsity = ModelSparsity.InitialNonzeros,
    ) -> bool:
        """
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
        """

    @typing.overload
    def initializeSolver(
        self,
        solver_settings: DAQPSettings,
        model_sparsity: ModelSparsity = ModelSparsity.InitialNonzeros,
    ) -> bool:
        """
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
        """

    def isSolverInitialized(self) -> bool:
        """
        Whether initializeSolver() has succeeded.
        """

    def isWithinSparsityPattern(self) -> bool:
        """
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
        """

    def prepare(self) -> SolveStatus:
        """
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
        """

    @typing.overload
    def propagateModel(
        self,
        x: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        u: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        x_next: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, 1]", "flags.writeable"
        ],
    ) -> typing.Annotated[
        numpy.typing.NDArray[numpy.float64], "[m, 1]", "flags.writeable"
    ]:
        """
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
        """

    @typing.overload
    def propagateModel(
        self,
        x: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        u: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
        Propagate the internal discrete-time model for one step.

        Model must be set prior to calling this method. With a time-varying model or
        offset, it uses step 0's model; propagateModel(k, x, u) propagates another
        step's.

        Args:
            x: Current state vector.
            u: Current input vector.

        Returns:
            x_next : Resulting next state vector.
        """

    @typing.overload
    def propagateModel(
        self,
        k: int,
        x: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        u: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]:
        """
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
        """

    def resetWarmStart(self) -> None:
        """
        Make the next solve() start from zero instead of warm starting from the previous
        solution (an OSQP cold start).

        Useful after a solve that stopped early (`MaxIterReached` or
        `TimeLimitReached`), whose iterate may be far from the solution and would slow
        down the next solve. After a solve without a solution (`PrimalInfeasible`,
        `DualInfeasible`), OSQP already starts the next solve from zero. Does not change the problem data,
        the previous input used by `slew_initial_input`, or the results returned by the
        solution getters. No-op before initializeSolver().
        """

    def setGeneralConstraintPenalties(
        self,
        l1: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        l2: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setGeneralConstraintsHard(
        self,
        Hx: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        Hu: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        h_min: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        h_max: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setGeneralConstraintsSoft(
        self,
        Hx: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        Hu: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        h_min: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        h_max: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setInputLimits(
        self,
        u_min: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        u_max: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
        Set input saturation limits.

        This function must be called prior to `initializeSolver()`, but can also be
        called after if limits change between solves.

        Args:
            u_min: Lower bound on input vector.
            u_max: Upper bound on input vector.

        Note:
            The QP is updated in the next prepare() or solve(), which report update
            failures.
        """

    def setInputRateWeights(
        self,
        R_rate_diag: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setInputWeights(
        self, R_diag: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
        Set the input weights R of the input cost.

        This method can only be called if `input_cost` is not Off. The same R weights
        every control point (InputCostMode.ControlPoints) or every sampled input
        (InputCostMode.Trajectory). Defaults to ones.

        Args:
            R_diag: Vector for diagonal of input weight matrix (finite, non-negative).
        """

    def setLinearCostInput(
        self, q_u: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
        Set a constant linear cost q_u^T u_k on every sampled input u_0, ..., u_{T-1}
        (see setLinearCostState()).

        Args:
            q_u: Linear cost per input (size input_dim).

        Raises:
            RuntimeError: If `use_linear_cost` is False.

        Note:
            The QP is updated in the next prepare() or solve(), which report update
            failures.
        """

    def setLinearCostInputTrajectory(
        self, q_u_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    def setLinearCostState(
        self, q_x: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setLinearCostStateTrajectory(
        self, q_x_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelContinuous2Discrete(
        self,
        Ac: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        Bc: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        wc: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        dt: float,
        tol: float = 1e-10,
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelContinuous2Discrete(
        self,
        k: int,
        Ac: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        Bc: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        wc: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        dt: float,
        tol: float = 1e-10,
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelDiscrete(
        self,
        Ad: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        Bd: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        wd: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelDiscrete(
        self,
        k: int,
        Ad: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        Bd: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        wd: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelOffsetContinuous2Discrete(
        self, wc: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelOffsetContinuous2Discrete(
        self,
        k: int,
        wc: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelOffsetDiscrete(
        self, wd: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    @typing.overload
    def setModelOffsetDiscrete(
        self,
        k: int,
        wd: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setModelOffsetTrajectoryContinuous2Discrete(
        self, wc_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    def setModelOffsetTrajectoryDiscrete(
        self, wd_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    def setModelTrajectoryContinuous2Discrete(
        self,
        Ac_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
        Bc_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
        wc_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
        dt: float,
        tol: float = 1e-10,
    ) -> None:
        """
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
        """

    def setModelTrajectoryDiscrete(
        self,
        Ad_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
        Bd_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
        wd_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
    ) -> None:
        """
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
        """

    @typing.overload
    def setOutputMatrices(
        self,
        C: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
    ) -> None:
        """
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
        """

    @typing.overload
    def setOutputMatrices(
        self,
        C: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        D: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
    ) -> None:
        """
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
        """

    @typing.overload
    def setOutputMatrices(
        self,
        k: int,
        C: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
    ) -> None:
        """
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
        """

    @typing.overload
    def setOutputMatrices(
        self,
        k: int,
        C: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        D: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
    ) -> None:
        """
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
        """

    @typing.overload
    def setOutputMatricesTrajectory(
        self, C_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
        Set the output state matrix of every horizon step and C_T, with every D_k = 0
        with `use_output_feedthrough` (ModelVariation.TimeVarying), with step k at
        index k: C_traj[k] is C_k.

        Args:
            C_traj: C_0, ..., C_T (T + 1 x num_outputs x state_dim).

        Raises:
            ValueError: If the shape is wrong.
            RuntimeError: If the outputs are not tracked, or unless Options.model is
                ModelVariation.TimeVarying.
        """

    @typing.overload
    def setOutputMatricesTrajectory(
        self,
        C_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
        D_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
    ) -> None:
        """
        Set the output matrices of every horizon step (ModelVariation.TimeVarying), with
        step k at index k: C_traj[k] is C_k and D_traj[k] is D_k.

        Args:
            C_traj: C_0, ..., C_T (T + 1 x num_outputs x state_dim).
            D_traj: D_0, ..., D_{T-1} (T x num_outputs x input_dim).

        Raises:
            ValueError: If a shape is wrong.
            RuntimeError: Unless `use_output_feedthrough` is True and Options.model is
                ModelVariation.TimeVarying.
        """

    def setOutputWeights(
        self, W_diag: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setOutputWeightsTerminal(
        self, Wf_diag: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setPreviousInput(
        self, u_prev: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setReferenceInput(
        self, u_step: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setReferenceInputControlPoints(
        self, control_points: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    def setReferenceInputTrajectory(
        self, u_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    def setReferenceOutput(
        self, y_step: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
        Set the reference output for every step y_ref,0, ..., y_ref,T.

        Args:
            y_step: Reference output (size num_outputs).

        Raises:
            RuntimeError: If the outputs are not tracked.

        Note:
            The QP is updated in the next prepare() or solve(), which report update
            failures.
        """

    def setReferenceOutputTrajectory(
        self, y_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    def setReferenceState(
        self, x_step: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
        Set reference state trajectory as a step command.

        Args:
            x_step: Reference state vector to use for entire trajectory.

        Note:
            The QP is updated in the next prepare() or solve(), which report update
            failures.
        """

    def setReferenceStateTerminal(
        self, x_T: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setReferenceStateTrajectory(
        self, x_traj: typing.Annotated[numpy.typing.ArrayLike, numpy.float64]
    ) -> None:
        """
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
        """

    def setSlewRate(
        self, slew_rate: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setSlewRateInitial(
        self, u0_slew: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    def setStateBoundPenalties(
        self,
        l1: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        l2: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setStateLimits(
        self,
        x_min: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        x_max: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    @typing.overload
    def setStateWeights(
        self, Q_diag: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> None:
        """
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
        """

    @typing.overload
    def setStateWeights(
        self,
        Q_diag: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        Qf: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
    ) -> None:
        """
        Set the state weights Q and the terminal state weight Q_f.

        Args:
            Q_diag: Vector for diagonal of state weight matrix (finite, non-negative).
            Qf: Terminal state weight, its diagonal or the full matrix (see
                setStateWeightsTerminal()).

        Raises:
            RuntimeError: If the states are not tracked.
        """

    def setStateWeightsTerminal(
        self,
        Qf: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
    ) -> None:
        """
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
        """

    def setTerminalConstraintPenalties(
        self,
        l1: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        l2: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setTerminalConstraintsHard(
        self,
        Hf: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        hf_min: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        hf_max: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def setTerminalConstraintsSoft(
        self,
        Hf: typing.Annotated[
            numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
        ],
        hf_min: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        hf_max: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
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
        """

    def solve(
        self, x0: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"]
    ) -> SolveStatus:
        """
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
        """

    @property
    def horizon_steps(self) -> int: ...
    @property
    def input_dim(self) -> int: ...
    @property
    def num_control_points(self) -> int: ...
    @property
    def state_dim(self) -> int: ...

class MPCLogger:
    """
    High-performance binary logger for MPC data and metadata.

    Uses a "write-raw, pack-later" strategy to support high logging frequencies.
    Per-step data is always written to raw binary payload files during logging.
    Finalization then either keeps those raw payloads with recovery metadata,
    converts them to standalone `.npy` files, or packages them into a single `.npz`
    archive. Metadata is stored in a YAML file.

    The logger is designed to be used within a simulation or control loop. It
    provides a convenience method to automatically extract and stride trajectories
    from an MPC object.

    """

    class Mode(enum.Enum):
        """
        Controls how logged payloads are finalized after raw binary capture.
        """

        Npy: typing.ClassVar[MPCLogger.Mode]
        NpzCompressed: typing.ClassVar[MPCLogger.Mode]
        NpzUncompressed: typing.ClassVar[MPCLogger.Mode]
        RawRecoverable: typing.ClassVar[MPCLogger.Mode]

    class StreamType(enum.Enum):
        """
        The element type of a custom stream (see addStream()).
        """

        Float64: typing.ClassVar[MPCLogger.StreamType]
        Int64: typing.ClassVar[MPCLogger.StreamType]

    def __init__(
        self,
        mpc: MPC,
        save_dir: os.PathLike[str] | str | bytes,
        ts: float,
        prediction_stride: int = 1,
        log_control_points: bool = False,
        save_name: str = "log",
        mode: MPCLogger.Mode = MPCLogger.Mode.NpzCompressed,
    ) -> None:
        """
        Construct an MPCLogger for a given MPC instance; the logger is linked to this
        single MPC instance.

        IMPORTANT: The logger does not own the MPC object; the MPC instance must outlive
        the logger.

        The logger automatically captures a snapshot of the MPC object's current
        parameters (dimensions, options, parameterization, and limits) at
        construction. If the limits change later, call captureMPCSnapshot(). Weights
        and other settings are not logged; record them with addMetadata() if needed.

        The destructor calls finalize() if it has not been manually called.

        Args:
            mpc: The MPC object from which to log parameters.
            save_dir: Directory to save log files. Created if it doesn't exist.
            ts: Model propagation time step used to align predicted trajectories in time.
            prediction_stride: Factor to downsample predicted trajectories.
                - 0: Log only the current step (minimal mode).
                - 1: Log every step of the horizon.
                - K: Log every K-th step of the horizon.
                Note: The terminal state (T) is always included if prediction_stride > 0.
            log_control_points: If true, logs control points of the parameterized input
                trajectory instead of the evaluated dense input trajectory.
            save_name: Base name for the output artifact(s) (default: "log").
            mode: Finalization output mode. Raw payload files are always staged under
                `<save_name>_raw/` during logging, next to `params.yaml`, `meta.npz`,
                and `staging_info.yaml`, which are written at construction so a log
                that is never finalized can still be loaded.
                - RawRecoverable: saves data arrays as `*.npyh` + `*.bin` plus
                  `data_info.yaml`, `meta.npz`, and `params.yaml` to
                  `<save_name>_raw/`.
                - Npy: saves data arrays and `meta.npz` to `<save_name>_npy/`.
                - NpzUncompressed: saves all data into an uncompressed `<save_name>.npz`.
                - NpzCompressed: saves all data into a compressed `<save_name>.npz`.

                The NPY and NPZ modes also write the metadata to
                `<save_name>_params.yaml` in save_dir.

                NPZ output is limited by ZIP32 size bounds of about 4 GiB. If NPZ
                finalization exceeds those limits, the logger falls back to NPY output
                and preserves raw recoverable payloads on failure.
        """

    def addMetadata(self, key: str, value: typing.Any, precision: int = -1) -> None:
        """
        Add or overwrite custom metadata to be saved in both the binary output and the
        YAML metadata file.

        User-added metadata is preserved in the order it was added and appears after the
        automatic MPC snapshot in the output files.

        Args:
            key: Unique identifier for the metadata entry.
            value: The value to store (int, float, string, 1D NDArray, list[float]).
            precision: Optional decimal precision for floating point output in YAML.
                -1 uses default precision (6 significant digits); the binary output is
                always exact.

        Raises:
            ValueError: If key is one the logger writes itself (such as ts, u_max, or
                opt_input_cost).
        """

    def addStream(
        self,
        name: str,
        size: int,
        type: MPCLogger.StreamType = MPCLogger.StreamType.Float64,
    ) -> int:
        """
        Register a custom stream: `size` values per logged step, saved next to the
        built-in arrays as `stream_<name>`, shape (N, size).

        A stream holds per-step values the logger can not know, e.g. the true plant
        state, a disturbance, an estimate, or a timing of your own. Register every
        stream before the first logStep(), then set each one with setStream() before
        every logStep(), which writes them with the step, so they stay aligned with
        `time`. load_log() reads them into `MPCLog.streams[name]`.

        Args:
            name: Stream name: letters, digits, and underscores, unique among the
                streams.
            size: Number of values per step (positive).
            type: Element type (setStream() rounds StreamType.Int64 values to the
                nearest integer).

        Returns:
            The handle to pass to setStream().

        Raises:
            ValueError: If the name is invalid or taken, or size is not positive.
            RuntimeError: After the first logStep() or after finalize().
        """

    def captureMPCSnapshot(self) -> None:
        """
        Manually capture a snapshot of an MPC object's current parameters.

        This is called automatically in the constructor, but can be re-called if the
        limits are updated during the simulation.
        """

    def finalize(self) -> None:
        """
        Finalize the logger output according to the configured logging mode.

        This operation involves file I/O and should be called after the simulation
        loop ends. Raw payloads are preserved on failure to support recovery.
        """

    def logStep(
        self,
        t: float,
        x0: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
        loop_time: float = -1.0,
    ) -> None:
        """
        Log a single step of data, automatically fetching trajectories and references
        from the provided MPC object with applied striding logic.

        Args:
            t: Current simulation time (time of solve).
            x0: Current state at time t (same as provided to solve() since MPC does
                not store this).
            loop_time: Optional user-measured time (seconds), e.g. of the whole control
                loop iteration on hardware. Logged as `loop_time` (-1 when not
                provided). The `mpc_solve_time`, `qp_solve_time`, `prepare_time`,
                `status`, and `iterations` of the last solve (see SolveInfo) are logged
                automatically. With tracked outputs, the predicted outputs
                (y_k = C_k x_k + D_k u_k, and y_T = C_T x_T) and their references are
                logged as `outputs` and `ref_outputs` at the logged prediction steps.
                The custom streams (see addStream()) are written with the step.

        Raises:
            RuntimeError: If the MPC solver has not been initialized, or if a stream
                was not set with setStream() since the last logStep() (nothing is
                written then).
            ValueError: If x0 does not have size state_dim.
        """

    @typing.overload
    def setStream(
        self,
        stream: int,
        values: typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, 1]"],
    ) -> None:
        """
        Set a stream's values for the next logStep().

        Args:
            stream: Handle returned by addStream().
            values: The stream's `size` values (a 1D array), or a number for a stream
                of size 1.

        Raises:
            ValueError: If the handle or the size is wrong, or an Int64 value is not
                finite or out of the int64 range.
        """

    @typing.overload
    def setStream(self, stream: int, values: float) -> None:
        """
        Set the value of a stream of size 1 (see the overload above).
        """

    def writeParamFile(self, filename: os.PathLike[str] | str | bytes = "") -> None:
        """
        Write the internal metadata map to a YAML file within save_dir.

        Args:
            filename: Output filename (should end with .yaml or .yml); empty (the
                default) writes <save_name>_params.yaml, the file finalize() writes.
        """

def hasDAQP() -> bool:
    """
    Whether the library was built with DAQP, so that MPC.initializeSolver() accepts
    DAQPSettings. The wheels on PyPI are built with it.
    """

def solveDARE(
    A: typing.Annotated[
        numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
    ],
    B: typing.Annotated[
        numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
    ],
    Q: typing.Annotated[
        numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
    ],
    R: typing.Annotated[
        numpy.typing.NDArray[numpy.float64], "[m, n]", "flags.f_contiguous"
    ],
) -> typing.Annotated[numpy.typing.NDArray[numpy.float64], "[m, n]"]:
    """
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
    """
