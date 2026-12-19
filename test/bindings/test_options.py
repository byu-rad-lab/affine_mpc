import pytest

import affine_mpc as ampc


def test_options_interface():
    opts = ampc.Options()
    assert opts.state_bounds == ampc.StateBoundMode.Off
    assert repr(opts) == "Options()"
    assert opts.state_output_cost == ampc.StateOutputCostMode.States
    assert not opts.use_linear_cost and opts.num_outputs == 0
    assert not opts.use_output_feedthrough
    opts = ampc.Options(state_output_cost=ampc.StateOutputCostMode.States)
    opts = ampc.Options(num_outputs=0)
    opts = ampc.Options(use_output_feedthrough=False)
    opts = ampc.Options(input_cost=ampc.InputCostMode.Off)
    opts = ampc.Options(input_rate_cost=ampc.InputRateCostMode.Off)
    opts = ampc.Options(use_linear_cost=False)
    opts = ampc.Options(slew_initial_input=False)
    opts = ampc.Options(slew_bounds=ampc.SlewBoundMode.Off)
    opts = ampc.Options(input_bounds=ampc.InputBoundMode.ControlPoints)
    opts = ampc.Options(min_refined_intervals=16)
    opts = ampc.Options(state_bounds=ampc.StateBoundMode.Off)
    opts = ampc.Options(bounded_states=[])
    opts = ampc.Options(num_general_constraints_hard=0)
    opts = ampc.Options(num_general_constraints_soft=0)
    opts = ampc.Options(num_terminal_constraints_hard=0)
    opts = ampc.Options(num_terminal_constraints_soft=0)


def test_options_costs():
    opts = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.Outputs,
        num_outputs=2,
        use_output_feedthrough=True,
        use_linear_cost=True,
    )
    assert repr(opts) == (
        "Options(state_output_cost=StateOutputCostMode.Outputs, num_outputs=2, "
        "use_output_feedthrough=True, use_linear_cost=True)"
    )
    assert str(opts).startswith(
        "Options(state_output_cost=Outputs, num_outputs=2, "
        "use_output_feedthrough=True, input_cost=Off, input_rate_cost=Off, "
        "use_linear_cost=True,"
    )
    assert list(ampc.StateOutputCostMode) == [
        ampc.StateOutputCostMode.States,
        ampc.StateOutputCostMode.Outputs,
        ampc.StateOutputCostMode.StatesAndOutputs,
        ampc.StateOutputCostMode.Off,
    ]


def test_options_linear_cost():
    opts = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.Off, use_linear_cost=True
    )
    assert opts.use_linear_cost
    assert repr(opts) == (
        "Options(state_output_cost=StateOutputCostMode.Off, use_linear_cost=True)"
    )
    assert "use_linear_cost=True" in str(opts)


def test_options_soft_constraints():
    opts = ampc.Options(num_general_constraints_hard=1, num_general_constraints_soft=1)
    assert opts.num_general_constraints_soft == 1
    assert opts.num_terminal_constraints_soft == 0
    assert repr(opts) == (
        "Options(num_general_constraints_hard=1, num_general_constraints_soft=1)"
    )
    opts.num_terminal_constraints_soft = 2
    assert repr(opts).endswith("num_terminal_constraints_soft=2)")
    assert "num_terminal_constraints_hard=0" in str(opts)


def test_options_bound_modes():
    opts = ampc.Options(state_bounds=ampc.StateBoundMode.Soft, bounded_states=[1])
    assert opts.state_bounds == ampc.StateBoundMode.Soft
    assert repr(opts) == "Options(state_bounds=StateBoundMode.Soft, bounded_states=[1])"
    opts.input_bounds = ampc.InputBoundMode.Trajectory
    assert opts.input_bounds == ampc.InputBoundMode.Trajectory
    assert repr(opts) == (
        "Options(input_bounds=InputBoundMode.Trajectory, state_bounds=StateBoundMode.Soft, "
        "bounded_states=[1])"
    )
    assert "input_bounds=Trajectory" in str(opts)
    assert "state_bounds=Soft" in str(opts)
    opts.state_bounds = ampc.StateBoundMode.Hard
    assert opts.state_bounds == ampc.StateBoundMode.Hard
    assert list(ampc.InputBoundMode) == [
        ampc.InputBoundMode.ControlPoints,
        ampc.InputBoundMode.Trajectory,
        ampc.InputBoundMode.Refined,
    ]


def test_options_slew_bounds():
    opts = ampc.Options(slew_bounds=ampc.SlewBoundMode.Trajectory)
    assert opts.slew_bounds == ampc.SlewBoundMode.Trajectory
    assert repr(opts) == "Options(slew_bounds=SlewBoundMode.Trajectory)"
    assert "slew_bounds=Trajectory" in str(opts)
    opts.slew_bounds = ampc.SlewBoundMode.ControlPoints
    assert repr(opts) == "Options(slew_bounds=SlewBoundMode.ControlPoints)"
    assert ampc.Options().slew_bounds == ampc.SlewBoundMode.Off
    assert "slew_bounds=Off" in str(ampc.Options())
    assert list(ampc.SlewBoundMode) == [
        ampc.SlewBoundMode.Off,
        ampc.SlewBoundMode.ControlPoints,
        ampc.SlewBoundMode.Trajectory,
    ]
    with pytest.raises(TypeError):
        ampc.Options(slew_control_points=True)
    assert list(ampc.StateBoundMode) == [
        ampc.StateBoundMode.Off,
        ampc.StateBoundMode.Hard,
        ampc.StateBoundMode.Soft,
    ]


def test_options_refined_bounds():
    opts = ampc.Options(input_bounds=ampc.InputBoundMode.Refined)
    assert opts.min_refined_intervals == 16
    assert repr(opts) == "Options(input_bounds=InputBoundMode.Refined)"
    opts.min_refined_intervals = 3
    assert opts.min_refined_intervals == 3
    assert repr(opts) == (
        "Options(input_bounds=InputBoundMode.Refined, min_refined_intervals=3)"
    )
    assert "input_bounds=Refined, min_refined_intervals=3," in str(opts)


def test_options_input_cost():
    opts = ampc.Options()
    assert opts.input_cost == ampc.InputCostMode.Off
    opts = ampc.Options(input_cost=ampc.InputCostMode.Trajectory)
    assert opts.input_cost == ampc.InputCostMode.Trajectory
    assert repr(opts) == "Options(input_cost=InputCostMode.Trajectory)"
    assert "use_output_feedthrough=False, input_cost=Trajectory, " in str(opts)
    opts.input_cost = ampc.InputCostMode.ControlPoints
    opts.input_rate_cost = ampc.InputRateCostMode.ControlPoints
    assert repr(opts) == (
        "Options(input_cost=InputCostMode.ControlPoints, "
        "input_rate_cost=InputRateCostMode.ControlPoints)"
    )
    assert list(ampc.InputRateCostMode) == [
        ampc.InputRateCostMode.Off,
        ampc.InputRateCostMode.ControlPoints,
        ampc.InputRateCostMode.Trajectory,
    ]
    assert list(ampc.InputCostMode) == [
        ampc.InputCostMode.Off,
        ampc.InputCostMode.ControlPoints,
        ampc.InputCostMode.Trajectory,
    ]


def test_options_are_keyword_only():
    with pytest.raises(TypeError):
        ampc.Options(True)


@pytest.mark.parametrize(
    "name", ["saturate_states", "saturate_input_trajectory", "use_input_cost"]
)
def test_options_reject_removed_bools(name):
    with pytest.raises(TypeError, match=name):
        ampc.Options(**{name: True})
    with pytest.raises(AttributeError):
        setattr(ampc.Options(), name, True)
