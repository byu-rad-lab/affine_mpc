#include "affine_mpc_py_module.hpp"

#include <pybind11/native_enum.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <sstream>

#include "affine_mpc/options.hpp"

namespace affine_mpc_py {
namespace ampc = affine_mpc;
namespace py = pybind11;

void moduleAddOptions(py::module& m)
{
  py::native_enum<ampc::StateCostMode>(
      m, "StateCostMode", "enum.Enum",
      "Whether the MPC has the state tracking cost with weight Q on the "
      "predicted states x_1, ..., x_{T-1}, chosen with Options.state_cost. The "
      "terminal cost with weight Q_f on x_T is kept in every mode.")
      .value("Off", ampc::StateCostMode::Off,
             "No state cost on x_1, ..., x_{T-1}, e.g. when an output cost "
             "(Options.output_cost) replaces it.")
      .value("States", ampc::StateCostMode::States,
             "The cost sum_k (x_ref,k - x_k)^T Q (x_ref,k - x_k) for "
             "k = 1, ..., T-1 (the default; weights set with "
             "MPC.setStateWeights(), references with MPC.setReferenceState()).")
      .finalize();

  py::native_enum<ampc::InputCostMode>(m, "InputCostMode", "enum.Enum",
                                       R"doc(
Whether and where the MPC evaluates the input cost with weight R, chosen with
Options.input_cost.

The two costs differ whenever control points influence different numbers of
samples (e.g. move-blocking with unequal blocks, geometric knots, or a custom
basis, whose coefficients may have no physical meaning).
)doc")
      .value("Off", ampc::InputCostMode::Off, "No input cost (the default).")
      .value("ControlPoints", ampc::InputCostMode::ControlPoints,
             "The cost sum_i (c_ref,i - c_i)^T R (c_ref,i - c_i) on the "
             "control points c_i, which weights every control point equally "
             "(references set with MPC.setReferenceInput() or "
             "MPC.setReferenceInputControlPoints()).")
      .value("Trajectory", ampc::InputCostMode::Trajectory,
             "The cost sum_k (u_ref,k - u_k)^T R (u_ref,k - u_k) on the "
             "sampled inputs u_k, k = 0, ..., T-1, which weights the input "
             "trajectory itself (references set with MPC.setReferenceInput() "
             "or MPC.setReferenceInputTrajectory()). Adds a banded block to "
             "the cost matrix (bandwidth 2 degree + 1 for B-splines, dense "
             "for custom bases).")
      .finalize();

  py::native_enum<ampc::OutputCostMode>(m, "OutputCostMode", "enum.Enum",
                                        R"doc(
Whether the MPC has the output cost
sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k), k = 0, ..., T-1, and whether
its outputs depend on the inputs, chosen with Options.output_cost (with
Options.num_outputs outputs).

Most outputs depend on the states alone (D = 0). States then stores no D and
never adds its entries to the QP, which ModelSparsity.Full would otherwise
track (and the solver pay for) even though they stay zero.
)doc")
      .value("Off", ampc::OutputCostMode::Off, "No output cost (the default).")
      .value("States", ampc::OutputCostMode::States,
             "Outputs y_k = C x_k of the states (set with "
             "MPC.setOutputMatrices(C)).")
      .value("StatesAndInputs", ampc::OutputCostMode::StatesAndInputs,
             "Outputs y_k = C x_k + D u_k with a direct feedthrough D of the "
             "sampled inputs (set with MPC.setOutputMatrices(C, D)).")
      .finalize();

  py::native_enum<ampc::StateBoundMode>(m, "StateBoundMode", "enum.Enum",
                                        "Whether and how the MPC bounds the "
                                        "predicted states, chosen with "
                                        "Options.state_bounds.")
      .value("Off", ampc::StateBoundMode::Off, "No state bounds (the default).")
      .value("Hard", ampc::StateBoundMode::Hard,
             "Hard bounds x_min <= x_k <= x_max on the bounded states at every "
             "step k = 1, ..., T (set with MPC.setStateLimits()).")
      .value("Soft", ampc::StateBoundMode::Soft,
             "Soft bounds: one slack s >= 0 per bounded state, shared over the "
             "horizon, may widen both of its limits, "
             "x_min - s <= x_k <= x_max + s, at the cost "
             "l1^T s + s^T diag(l2) s (set with MPC.setStateLimits() and "
             "MPC.setStateBoundPenalties()).")
      .finalize();

  py::native_enum<ampc::InputBoundMode>(m, "InputBoundMode", "enum.Enum",
                                        R"doc(
How the MPC enforces the input limits u_min <= u_k <= u_max, chosen with
Options.input_bounds.

Bounding the control points of a B-spline bounds every sampled input (the convex
hull property), but for degree > 1, or degree 1 with non-integer knots, it can
keep the samples away from the limits, so the inputs do not use the full range.
A custom basis (Parameterization.fromBasis()) has no such property, so its sampled
inputs are always bounded, whatever the mode. Refined bounds lie between the two
in number of constraints and accuracy.
)doc")
      .value("ControlPoints", ampc::InputBoundMode::ControlPoints,
             "Bound the control points (the default): one constraint per "
             "control point, and the sampled inputs stay inside the limits.")
      .value("Trajectory", ampc::InputBoundMode::Trajectory,
             "Bound the sampled inputs u_k (the input trajectory) exactly, "
             "which lets the control points leave the limits. Degree 0: the "
             "same as ControlPoints (the "
             "control points are the sampled inputs). Degree 1: only the "
             "samples adjacent to each knot (at most 2*num_control_points-2 "
             "constraints), which is exact. Degree > 1: every sample (T "
             "constraints per "
             "input), which can make OSQP slower on long horizons.")
      .value("Refined", ampc::InputBoundMode::Refined,
             "Bound the control points of a refined representation of the "
             "same input curve: knot insertion splits every knot interval of "
             "length l into max(2, ceil(K l / (T - 1))) equal parts, with K = "
             "Options.min_refined_intervals, and the refined control "
             "points that some sample depends on are bounded. By the convex "
             "hull property of the refined control points, every sampled "
             "input stays inside the limits, with less of the range lost than "
             "with ControlPoints and far fewer constraints than Trajectory on "
             "long horizons (about max(K, 2 (num_control_points - degree)) + "
             "degree constraints per input, independent of T). If that is not "
             "fewer than the constraints of Trajectory (T per input), the "
             "constraints of Trajectory are used "
             "instead. Degree "
             "0: the same as ControlPoints; degree 1: the same as Trajectory "
             "(both "
             "are already exact and cheap).")
      .finalize();

  py::native_enum<ampc::SlewBoundMode>(m, "SlewBoundMode", "enum.Enum",
                                       R"doc(
Whether and how the MPC enforces the slew-rate limits |u_k - u_{k-1}| <= du_max
for k = 1, ..., T-1 (set with MPC.setSlewRate(), per sample step), chosen with
Options.slew_bounds.

The limit is the same in every mode; the mode only decides how it is enforced.
The change from the previous input, u_0 - u_prev, has its own limit
(Options.slew_initial_input).
)doc")
      .value("Off", ampc::SlewBoundMode::Off,
             "No slew-rate bounds (the default).")
      .value("ControlPoints", ampc::SlewBoundMode::ControlPoints,
             "Bound the differences of consecutive control points, "
             "c_i - c_{i-1}, one constraint per difference, with the limit "
             "scaled by "
             "the knots: a degree-p B-spline changes by at most du_max per "
             "sample if |c_i - c_{i-1}| <= (t_{i+p} - t_i) du_max / p (knots "
             "in samples), or |c_i - c_{i-1}| <= du_max for degree 0. Exact "
             "for degree 0, and for degree 1 when every knot interval contains "
             "a whole sample step (e.g. integer knots at least one sample "
             "apart); otherwise sufficient (the sampled changes stay inside "
             "the limits, but may not reach them). Requires a B-spline "
             "parameterization.")
      .value("Trajectory", ampc::SlewBoundMode::Trajectory,
             "Bound the changes u_k - u_{k-1} of the input trajectory exactly. "
             "Degree 0, and "
             "degree 1 when ControlPoints is exact: the constraints of "
             "ControlPoints. Otherwise one constraint per sampled change (T-1 "
             "per input; "
             "banded for B-splines, dense for a custom basis), omitting "
             "changes whose basis row has a norm of at most 1e-9 times the "
             "largest. The only mode for a custom basis.")
      .finalize();

  py::native_enum<ampc::ModelVariation>(m, "ModelVariation", "enum.Enum",
                                        R"doc(
Whether the affine model x_{k+1} = A_k x_k + B_k u_k + w_k may change along the
horizon (k = 0, ..., T-1), chosen with Options.model.

The varying modes allocate one offset (TimeVaryingOffset) or one model
(TimeVarying) per horizon step at construction; the time-invariant default
stores a single model. The model setters without a step index set the same
model at every step in every mode.
)doc")
      .value("TimeInvariant", ampc::ModelVariation::TimeInvariant,
             "One model A, B, w at every step (the default).")
      .value("TimeVaryingOffset", ampc::ModelVariation::TimeVaryingOffset,
             "Fixed A and B, and one offset w_k per step (set with "
             "MPC.setModelOffsetDiscrete(k, wd) or "
             "MPC.setModelOffsetTrajectoryDiscrete()). Offset changes only "
             "update QP vectors, as with a time-invariant model.")
      .value("TimeVarying", ampc::ModelVariation::TimeVarying,
             "One model A_k, B_k, w_k per step (set with "
             "MPC.setModelDiscrete(k, Ad, Bd, wd) or "
             "MPC.setModelTrajectoryDiscrete()), e.g. affine approximations "
             "along a predicted trajectory, and with an output cost one C_k, "
             "D_k per step (MPC.setOutputMatrices(k, C, D)).")
      .finalize();

  py::class_<ampc::Options> opt(m, "Options", R"doc(
The optional costs and constraints of the MPC problem, chosen at construction.

Every optional cost and constraint is off by default (the state cost is on).
The options fix the layout of the QP, so they can not be changed after
constructing an MPC instance. The fields are grouped as follows.

Costs:
    state_cost: StateCostMode.States (the default), the state cost on
        x_1, ..., x_{T-1}, or none (Off). The terminal cost on x_T is kept.
    input_cost: InputCostMode.Off (the default), the input cost on the
        control points (ControlPoints), or on the sampled inputs (Trajectory).
    use_input_rate_cost: Enables a cost on the change of the sampled inputs
        ((u_k - u_{k-1})^T R_rate (u_k - u_{k-1}) with u_{-1} = u_prev).
    use_linear_cost: Enables the linear cost sum_k q_x,k^T x_k + q_u,k^T u_k
        (set with setLinearCostState() and setLinearCostInput()).
    output_cost: OutputCostMode.Off (the default), or the output cost
        sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k), k = 0, ..., T-1, with
        outputs y_k = C x_k (States) or y_k = C x_k + D u_k (StatesAndInputs).
        It adds to the other costs (set with setOutputMatrices()).
    num_outputs: Number of outputs of the output cost (positive exactly when
        output_cost is not Off).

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
                          )doc");

  opt.def(
      py::init([](const ampc::StateCostMode state_cost,
                  const ampc::InputCostMode input_cost,
                  const bool use_input_rate_cost, const bool use_linear_cost,
                  const ampc::OutputCostMode output_cost, const int num_outputs,
                  const ampc::InputBoundMode input_bounds,
                  const int min_refined_intervals,
                  const bool slew_initial_input,
                  const ampc::SlewBoundMode slew_bounds,
                  const ampc::StateBoundMode state_bounds,
                  const std::vector<int>& bounded_states,
                  const int num_general_constraints_hard,
                  const int num_general_constraints_soft,
                  const int num_terminal_constraints_hard,
                  const int num_terminal_constraints_soft,
                  const ampc::ModelVariation model) {
        ampc::Options opts;
        opts.state_cost = state_cost;
        opts.input_cost = input_cost;
        opts.use_input_rate_cost = use_input_rate_cost;
        opts.use_linear_cost = use_linear_cost;
        opts.output_cost = output_cost;
        opts.num_outputs = num_outputs;
        opts.input_bounds = input_bounds;
        opts.min_refined_intervals = min_refined_intervals;
        opts.slew_initial_input = slew_initial_input;
        opts.slew_bounds = slew_bounds;
        opts.state_bounds = state_bounds;
        opts.bounded_states = bounded_states;
        opts.num_general_constraints_hard = num_general_constraints_hard;
        opts.num_general_constraints_soft = num_general_constraints_soft;
        opts.num_terminal_constraints_hard = num_terminal_constraints_hard;
        opts.num_terminal_constraints_soft = num_terminal_constraints_soft;
        opts.model = model;
        return opts;
      }),
      R"doc(
Construct an Options struct defining optional MPC configuration features. All
arguments are keyword-only.

Args:
    state_cost: StateCostMode.States (the default), the state cost on
        x_1, ..., x_{T-1}, or none (Off). The terminal cost on x_T is kept.
    input_cost: InputCostMode.Off (the default), the input cost on the
        control points (ControlPoints), or on the sampled inputs (Trajectory).
    use_input_rate_cost: Enables a cost on the change of the sampled inputs
        ((u_k - u_{k-1})^T R_rate (u_k - u_{k-1}) with u_{-1} = u_prev).
    use_linear_cost: Enables the linear cost sum_k q_x,k^T x_k + q_u,k^T u_k
        (set with setLinearCostState() and setLinearCostInput()).
    output_cost: OutputCostMode.Off (the default), or the output cost
        sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k), k = 0, ..., T-1, with
        outputs y_k = C x_k (States) or y_k = C x_k + D u_k (StatesAndInputs).
        It adds to the other costs (set with setOutputMatrices()).
    num_outputs: Number of outputs of the output cost (positive exactly when
        output_cost is not Off).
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
      )doc",
      py::kw_only(), py::arg("state_cost") = ampc::StateCostMode::States,
      py::arg("input_cost") = ampc::InputCostMode::Off,
      py::arg("use_input_rate_cost") = false,
      py::arg("use_linear_cost") = false,
      py::arg("output_cost") = ampc::OutputCostMode::Off,
      py::arg("num_outputs") = 0,
      py::arg("input_bounds") = ampc::InputBoundMode::ControlPoints,
      py::arg("min_refined_intervals") = ampc::Options{}.min_refined_intervals,
      py::arg("slew_initial_input") = false,
      py::arg("slew_bounds") = ampc::SlewBoundMode::Off,
      py::arg("state_bounds") = ampc::StateBoundMode::Off,
      py::arg("bounded_states") = std::vector<int>{},
      py::arg("num_general_constraints_hard") = 0,
      py::arg("num_general_constraints_soft") = 0,
      py::arg("num_terminal_constraints_hard") = 0,
      py::arg("num_terminal_constraints_soft") = 0,
      py::arg("model") = ampc::ModelVariation::TimeInvariant);

  opt.def_readwrite("state_cost", &ampc::Options::state_cost);
  opt.def_readwrite("input_cost", &ampc::Options::input_cost);
  opt.def_readwrite("use_input_rate_cost", &ampc::Options::use_input_rate_cost);
  opt.def_readwrite("use_linear_cost", &ampc::Options::use_linear_cost);
  opt.def_readwrite("output_cost", &ampc::Options::output_cost);
  opt.def_readwrite("num_outputs", &ampc::Options::num_outputs);
  opt.def_readwrite("input_bounds", &ampc::Options::input_bounds);
  opt.def_readwrite("min_refined_intervals",
                    &ampc::Options::min_refined_intervals);
  opt.def_readwrite("slew_initial_input", &ampc::Options::slew_initial_input);
  opt.def_readwrite("slew_bounds", &ampc::Options::slew_bounds);
  opt.def_readwrite("state_bounds", &ampc::Options::state_bounds);
  // assign a new list (a copy is returned, so appending to it has no effect)
  opt.def_readwrite("bounded_states", &ampc::Options::bounded_states);
  opt.def_readwrite("num_general_constraints_hard",
                    &ampc::Options::num_general_constraints_hard);
  opt.def_readwrite("num_general_constraints_soft",
                    &ampc::Options::num_general_constraints_soft);
  opt.def_readwrite("num_terminal_constraints_hard",
                    &ampc::Options::num_terminal_constraints_hard);
  opt.def_readwrite("num_terminal_constraints_soft",
                    &ampc::Options::num_terminal_constraints_soft);
  opt.def_readwrite("model", &ampc::Options::model);

  opt.def("__str__", [](const affine_mpc::Options& opts) {
    std::ostringstream oss;
    const bool capitalize_bools{true};
    print(oss, opts, capitalize_bools);
    return oss.str();
  });

  // the options that differ from the defaults
  opt.def("__repr__", [](const affine_mpc::Options& opts) {
    std::ostringstream oss;
    oss << "Options(";
    bool prev{false};
    auto addField = [&](bool field, const std::string& name) {
      if (field) {
        oss << (prev ? ", " : "") << name << "=True";
        prev = true;
      }
    };
    if (opts.state_cost != ampc::StateCostMode::States) {
      oss << "state_cost=StateCostMode." << opts.state_cost;
      prev = true;
    }
    if (opts.input_cost != ampc::InputCostMode::Off) {
      oss << (prev ? ", " : "") << "input_cost=InputCostMode."
          << opts.input_cost;
      prev = true;
    }
    addField(opts.use_input_rate_cost, "use_input_rate_cost");
    addField(opts.use_linear_cost, "use_linear_cost");
    if (opts.output_cost != ampc::OutputCostMode::Off) {
      oss << (prev ? ", " : "") << "output_cost=OutputCostMode."
          << opts.output_cost;
      prev = true;
    }
    if (opts.num_outputs != 0) {
      oss << (prev ? ", " : "") << "num_outputs=" << opts.num_outputs;
      prev = true;
    }
    if (opts.input_bounds != ampc::InputBoundMode::ControlPoints) {
      oss << (prev ? ", " : "") << "input_bounds=InputBoundMode."
          << opts.input_bounds;
      prev = true;
    }
    if (opts.min_refined_intervals != ampc::Options{}.min_refined_intervals) {
      oss << (prev ? ", " : "")
          << "min_refined_intervals=" << opts.min_refined_intervals;
      prev = true;
    }
    addField(opts.slew_initial_input, "slew_initial_input");
    if (opts.slew_bounds != ampc::SlewBoundMode::Off) {
      oss << (prev ? ", " : "") << "slew_bounds=SlewBoundMode."
          << opts.slew_bounds;
      prev = true;
    }
    if (opts.state_bounds != ampc::StateBoundMode::Off) {
      oss << (prev ? ", " : "") << "state_bounds=StateBoundMode."
          << opts.state_bounds;
      prev = true;
    }
    if (!opts.bounded_states.empty()) {
      oss << (prev ? ", " : "") << "bounded_states=[";
      for (size_t i{0}; i < opts.bounded_states.size(); ++i)
        oss << (i ? ", " : "") << opts.bounded_states[i];
      oss << "]";
      prev = true;
    }
    auto addCount = [&](int field, const std::string& name) {
      if (field != 0) {
        oss << (prev ? ", " : "") << name << '=' << field;
        prev = true;
      }
    };
    addCount(opts.num_general_constraints_hard, "num_general_constraints_hard");
    addCount(opts.num_general_constraints_soft, "num_general_constraints_soft");
    addCount(opts.num_terminal_constraints_hard,
             "num_terminal_constraints_hard");
    addCount(opts.num_terminal_constraints_soft,
             "num_terminal_constraints_soft");
    if (opts.model != ampc::ModelVariation::TimeInvariant) {
      oss << (prev ? ", " : "") << "model=ModelVariation." << opts.model;
      prev = true;
    }
    oss << ")";
    return oss.str();
  });

  py::native_enum<ampc::ModelSparsity>(
      m, "ModelSparsity", "enum.Enum",
      "Which entries of the model matrices Ad, Bd and, with an output cost, "
      "the output matrices C, D the solver tracks, chosen with "
      "MPC.initializeSolver(). OSQP fixes the sparsity pattern at "
      "initialization, and later updates only change the values of the "
      "tracked entries: a model entry outside them must stay zero (a nonzero "
      "one is silently dropped). Tracking fewer entries makes each solve "
      "cheaper when the model has structural zeros.")
      .value("InitialNonzeros", ampc::ModelSparsity::InitialNonzeros,
             "Track the entries of Ad, Bd, C, and D that are nonzero when "
             "initializeSolver() is called (the default). Entries that may "
             "become nonzero later must be nonzero then, e.g. by setting a "
             "representative model before it and the actual model after it.")
      .value(
          "Full", ampc::ModelSparsity::Full,
          "Track every entry of Ad, Bd, C, and D, so any entry may change "
          "between "
          "zero and nonzero later. Costs more per solve when the model has "
          "structural zeros. Supported by the sparse formulation only for now.")
      .finalize();
}

} // namespace affine_mpc_py
