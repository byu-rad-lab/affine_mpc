import dataclasses
import os
import subprocess
import sys
import textwrap
from pathlib import Path

import numpy as np
import pytest

import affine_mpc as ampc
from affine_mpc.log import BUILTIN_KEYS

MODES = [
    ampc.MPCLogger.Mode.NpzCompressed,
    ampc.MPCLogger.Mode.NpzUncompressed,
    ampc.MPCLogger.Mode.Npy,
    ampc.MPCLogger.Mode.RawRecoverable,
]
ARTIFACTS = {
    ampc.MPCLogger.Mode.NpzCompressed: "log.npz",
    ampc.MPCLogger.Mode.NpzUncompressed: "log.npz",
    ampc.MPCLogger.Mode.Npy: "log_npy",
    ampc.MPCLogger.Mode.RawRecoverable: "log_raw",
}
DATA_FIELDS = (
    "time",
    "loop_time",
    "mpc_solve_time",
    "qp_solve_time",
    "prepare_time",
    "status",
    "iterations",
    "states",
    "ref_states",
    "inputs",
    "ref_inputs",
    "outputs",
    "ref_outputs",
    "streams",
)
# custom metadata, including values a text format would round (0.1 + 0.2),
# turn into ints (2.0), or read as numbers or vectors (the strings)
CUSTOM_META = {
    "run_id": 7,
    "gain": 0.1 + 0.2,
    "whole": 2.0,
    "label": "mass spring: damper",
    "numeric_label": "1.5",
    "vector_label": "[1, 2]",
    "quoted": 'say "hi"\n',
    "unicode": "\u00b5 \u2713",
    "empty": "",
    "offsets": np.array([0.1 + 0.2, -np.inf, 1e-300]),
}


def _make_mpc(input_cost=ampc.InputCostMode.ControlPoints):
    mpc = ampc.MPC(
        2,
        1,
        ampc.Parameterization.bspline(10, 2, 4),
        ampc.Options(input_cost=input_cost),
    )
    mpc.setModelContinuous2Discrete(
        np.array([[0.0, 1.0], [-1.0, -0.1]]), np.array([0.0, 1.0]), np.zeros(2), 0.1
    )
    mpc.setInputLimits(np.array([-1.0]), np.array([1.0]))
    if input_cost != ampc.InputCostMode.Off:
        mpc.setStateWeights(np.array([1.0, 0.1]))
        mpc.setInputWeights(np.array([1e-3]))
    else:
        mpc.setStateWeights(np.array([1.0, 0.1]))
    mpc.setReferenceState(np.array([0.5, 0.0]))
    assert mpc.initializeSolver()
    return mpc


def _write_log(
    save_dir,
    mode=ampc.MPCLogger.Mode.NpzCompressed,
    *,
    prediction_stride=2,
    log_control_points=False,
    input_cost=ampc.InputCostMode.ControlPoints,
    steps=4,
):
    mpc = _make_mpc(input_cost)
    logger = ampc.MPCLogger(
        mpc,
        save_dir,
        0.1,
        prediction_stride=prediction_stride,
        log_control_points=log_control_points,
        mode=mode,
    )
    for key, value in CUSTOM_META.items():
        logger.addMetadata(key, value)
    x = np.array([1.0, 0.0])
    for k in range(steps):
        assert mpc.solve(x) == ampc.SolveStatus.Success
        logger.logStep(0.1 * k, x, loop_time=0.01 * k)
        x = x + 0.1 * np.array([x[1], -x[0]])
    logger.finalize()


def _assert_meta_equal(meta, expected):
    assert meta.keys() == expected.keys()
    for key, value in expected.items():
        if isinstance(value, np.ndarray):
            np.testing.assert_array_equal(meta[key], value, err_msg=key)
        else:
            assert meta[key] == value and type(meta[key]) is type(value), key


@pytest.mark.parametrize("mode", MODES)
def test_load_log_matches_npz_in_every_mode(tmp_path, mode):
    _write_log(tmp_path / "ref")
    _write_log(tmp_path / "run", mode)
    with np.load(tmp_path / "ref" / "log.npz", allow_pickle=False) as data:
        expected = {key: data[key] for key in data.files if not key.startswith("meta_")}

    log = ampc.load_log(tmp_path / "run")

    assert log.path == tmp_path / "run" / ARTIFACTS[mode]
    assert log.finalized
    assert set(expected) == {
        "time",
        "loop_time",
        "mpc_solve_time",
        "qp_solve_time",
        "prepare_time",
        "status",
        "iterations",
        "states",
        "ref_states",
        "inputs",
        "ref_inputs",
    }
    for key in ("time", "loop_time", "states", "ref_states", "inputs", "ref_inputs"):
        np.testing.assert_array_equal(getattr(log, key), expected[key], err_msg=key)
    # every solve succeeded, after some iterations
    np.testing.assert_array_equal(log.status, ampc.SolveStatus.Success.value)
    assert log.status.dtype == np.int64 and log.iterations.dtype == np.int64
    assert (log.iterations > 0).all()
    for key in ("mpc_solve_time", "qp_solve_time", "prepare_time"):
        assert getattr(log, key).shape == expected[key].shape

    # meta holds the user metadata only; the built-in values are attributes
    _assert_meta_equal(log.meta, CUSTOM_META)
    assert log.formulation == ampc.Formulation.Condensed
    assert log.options.input_cost == ampc.InputCostMode.ControlPoints
    assert log.parameterization_type == ampc.Parameterization.Type.BSpline
    assert log.spline_degree == 2 and log.basis.shape == (10, 4)
    assert log.state_dim == 2 and type(log.state_dim) is int
    assert log.ts == 0.1 and type(log.ts) is float
    assert log.logging_mode == mode
    assert log.log_format_version == 2
    np.testing.assert_array_equal(log.u_max, [1.0])
    assert log.x_min is None
    # no tracked outputs
    assert log.outputs is None and log.ref_outputs is None
    assert log.y is None and log.y_ref_pred is None


@pytest.mark.parametrize("mode", MODES[1:])
def test_load_log_attributes_are_the_same_in_every_mode(tmp_path, mode):
    _write_log(tmp_path / "npz")
    _write_log(tmp_path / "other", mode)
    other = ampc.load_log(tmp_path / "other")
    npz = ampc.load_log(tmp_path / "npz")
    for field in dataclasses.fields(ampc.MPCLog):
        if field.name in DATA_FIELDS or field.name in (
            "logging_mode",
            "path",
            "format",
        ):
            continue
        a, b = getattr(other, field.name), getattr(npz, field.name)
        if field.name == "options":
            assert repr(a) == repr(b)
        elif field.name == "meta":
            _assert_meta_equal(a, b)
        elif isinstance(b, np.ndarray):
            np.testing.assert_array_equal(a, b, err_msg=field.name)
        else:
            assert a == b, field.name


def test_load_log_with_every_option(tmp_path):
    options = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.StatesAndOutputs,
        num_outputs=2,
        use_output_feedthrough=True,
        input_cost=ampc.InputCostMode.Trajectory,
        input_rate_cost=ampc.InputRateCostMode.ControlPoints,
        use_linear_cost=True,
        input_bounds=ampc.InputBoundMode.Refined,
        min_refined_intervals=3,
        slew_initial_input=True,
        slew_bounds=ampc.SlewBoundMode.ControlPoints,
        state_bounds=ampc.StateBoundMode.Soft,
        bounded_states=[1],
        num_general_constraints_hard=1,
        num_general_constraints_soft=2,
        num_terminal_constraints_hard=1,
        num_terminal_constraints_soft=1,
        model=ampc.ModelVariation.TimeVarying,
    )
    mpc = ampc.MPC(
        2,
        1,
        ampc.Parameterization.bspline(10, 2, 4),
        options,
        formulation=ampc.Formulation.Sparse,
    )
    ampc.MPCLogger(mpc, tmp_path, 0.1).finalize()

    log = ampc.load_log(tmp_path)
    # every built-in key became an attribute or part of options
    assert log.meta == {}
    assert repr(log.options) == repr(options)
    assert log.formulation == ampc.Formulation.Sparse
    assert log.spline_degree == 2
    np.testing.assert_array_equal(log.knots, [0.0, 0.0, 0.0, 4.5, 9.0, 9.0, 9.0])
    assert log.x_min.shape == (1,) and log.x_max.shape == (1,)
    for name in ("u0_slew", "slew_rate"):
        assert getattr(log, name).shape == (1,), name
    assert log.num_steps == 0


def test_load_log_with_a_custom_basis(tmp_path):
    T, nc = 6, 3
    basis = np.random.default_rng(0).standard_normal((T, nc))
    mpc = ampc.MPC(2, 1, ampc.Parameterization.fromBasis(T, basis))
    ampc.MPCLogger(mpc, tmp_path, 0.1).finalize()

    log = ampc.load_log(tmp_path)
    assert log.meta == {}
    assert log.parameterization_type == ampc.Parameterization.Type.Custom
    assert log.spline_degree is None and log.knots is None
    np.testing.assert_array_equal(log.basis, basis)


def test_load_log_with_an_output_cost(tmp_path):
    # the output matrices and weights are not logged, only the options
    options = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.Outputs, num_outputs=1
    )
    mpc = ampc.MPC(2, 1, ampc.Parameterization.bspline(10, 2, 4), options)
    mpc.setOutputMatrices(np.array([[1.0, -1.0]]))
    ampc.MPCLogger(mpc, tmp_path, 0.1).finalize()

    log = ampc.load_log(tmp_path)
    assert log.meta == {}
    assert log.options.state_output_cost == ampc.StateOutputCostMode.Outputs
    assert log.options.num_outputs == 1
    assert not log.options.use_output_feedthrough


def _write_output_log(save_dir, mode, prediction_stride, log_control_points):
    # time-varying C_k and D_k, so a wrong step index shows in the outputs
    T, p = 10, 2
    options = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.Outputs,
        num_outputs=p,
        use_output_feedthrough=True,
        model=ampc.ModelVariation.TimeVarying,
    )
    mpc = ampc.MPC(2, 1, ampc.Parameterization.bspline(T, 2, 4), options)
    mpc.setModelDiscrete(
        np.array([[1.0, 0.1], [-0.1, 0.99]]), np.array([[0.0], [0.1]]), np.zeros(2)
    )
    mpc.setInputLimits(np.array([-1.0]), np.array([1.0]))
    rng = np.random.default_rng(1)
    C_traj = rng.standard_normal((T + 1, p, 2))
    D_traj = rng.standard_normal((T, p, 1))
    y_ref = rng.standard_normal((T + 1, p))
    mpc.setOutputMatricesTrajectory(C_traj, D_traj)
    mpc.setReferenceOutputTrajectory(y_ref)
    assert mpc.initializeSolver()
    logger = ampc.MPCLogger(
        mpc,
        save_dir,
        0.1,
        prediction_stride=prediction_stride,
        log_control_points=log_control_points,
        mode=mode,
    )
    x = np.array([1.0, 0.0])
    for k in range(3):
        assert mpc.solve(x) == ampc.SolveStatus.Success
        logger.logStep(0.1 * k, x)
        x = x + 0.1 * np.array([x[1], -x[0]])
    logger.finalize()
    return C_traj, D_traj, y_ref


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("log_control_points", [False, True])
def test_load_log_with_outputs(tmp_path, mode, log_control_points):
    C_traj, D_traj, y_ref = _write_output_log(tmp_path, mode, 3, log_control_points)
    log = ampc.load_log(tmp_path)

    steps = [0, 3, 6, 9, 10]
    assert log.outputs.shape == (3, len(steps), 2)
    assert log.ref_outputs.shape == log.outputs.shape
    for i, k in enumerate(steps):
        # y_k = C_k x_k + D_k u_k, and y_T = C_T x_T without an input
        expected = log.x_pred[:, i] @ C_traj[k].T
        if k < log.horizon_steps:
            expected += log.u_pred[:, i] @ D_traj[k].T
        np.testing.assert_allclose(log.y_pred[:, i], expected, rtol=1e-12, atol=1e-12)
        np.testing.assert_array_equal(log.y_ref_pred[:, i], np.tile(y_ref[k], (3, 1)))
    np.testing.assert_array_equal(log.y, log.outputs[:, 0])
    np.testing.assert_array_equal(log.y_ref, log.ref_outputs[:, 0])


def test_load_log_with_outputs_at_the_current_step_only(tmp_path):
    C_traj, D_traj, y_ref = _write_output_log(
        tmp_path, ampc.MPCLogger.Mode.NpzCompressed, 0, False
    )
    log = ampc.load_log(tmp_path)

    assert log.outputs.shape == (3, 2) and log.ref_outputs.shape == (3, 2)
    np.testing.assert_allclose(
        log.y, log.x @ C_traj[0].T + log.u @ D_traj[0].T, rtol=1e-12, atol=1e-12
    )
    np.testing.assert_array_equal(log.y_ref, np.tile(y_ref[0], (3, 1)))
    assert log.y_pred.shape == (3, 1, 2)


@pytest.mark.parametrize("model", list(ampc.ModelVariation))
def test_load_log_with_each_model_variation(tmp_path, model):
    options = ampc.Options(model=model)
    mpc = ampc.MPC(2, 1, ampc.Parameterization.bspline(10, 2, 4), options)
    ampc.MPCLogger(mpc, tmp_path, 0.1).finalize()

    log = ampc.load_log(tmp_path)
    assert log.meta == {}
    assert log.options.model == model


@pytest.mark.parametrize("mode", list(ampc.SlewBoundMode))
def test_load_log_with_each_slew_bound_mode(tmp_path, mode):
    options = ampc.Options(slew_bounds=mode)
    mpc = ampc.MPC(2, 1, ampc.Parameterization.bspline(10, 2, 4), options)
    if mode != ampc.SlewBoundMode.Off:
        mpc.setSlewRate(slew_rate=np.array([0.25]))
    ampc.MPCLogger(mpc, tmp_path, 0.1).finalize()

    log = ampc.load_log(tmp_path)
    assert log.meta == {}
    assert log.options.slew_bounds == mode
    if mode == ampc.SlewBoundMode.Off:
        assert log.slew_rate is None
    else:
        np.testing.assert_array_equal(log.slew_rate, [0.25])


def test_options_are_logged_by_member_name(tmp_path):
    options = ampc.Options(
        input_cost=ampc.InputCostMode.Trajectory,
        slew_bounds=ampc.SlewBoundMode.ControlPoints,
    )
    mpc = ampc.MPC(2, 1, ampc.Parameterization.bspline(10, 2, 4), options)
    mpc.setSlewRate(slew_rate=np.array([0.25]))
    ampc.MPCLogger(mpc, tmp_path, 0.1).finalize()
    with np.load(tmp_path / "log.npz", allow_pickle=False) as data:
        assert data["meta_opt_input_cost"].item() == "Trajectory"
        assert data["meta_opt_slew_bounds"].item() == "ControlPoints"
        assert data["meta_opt_input_rate_cost"].item() == "Off"
        # weights and constraint matrices are left to addMetadata()
        assert not any("diag" in key for key in data.files)


def test_builtin_keys_are_reserved(tmp_path):
    # the loader's built-in keys are all ones the logger rejects from users
    logger = ampc.MPCLogger(_make_mpc(), tmp_path, 0.1)
    for key in sorted(BUILTIN_KEYS):
        with pytest.raises(ValueError, match="logged by MPCLogger itself"):
            logger.addMetadata(key, 1.0)
    logger.finalize()


def test_npz_metadata_layout(tmp_path):
    # read directly with np.load: scalars and strings are 0-d, vectors 1-d
    _write_log(tmp_path)
    with np.load(tmp_path / "log.npz", allow_pickle=False) as data:
        assert data["meta_ts"].shape == () and data["meta_ts"].item() == 0.1
        assert data["meta_state_dim"].shape == ()
        assert data["meta_formulation"].dtype.kind == "U"
        assert data["meta_formulation"].item() == "condensed"
        assert data["meta_u_max"].shape == (1,)
    assert (tmp_path / "log_params.yaml").exists()
    assert not (tmp_path / "params.yaml").exists()


def test_load_log_rejects_other_format_versions(tmp_path):
    _write_log(tmp_path / "log")
    with np.load(tmp_path / "log" / "log.npz", allow_pickle=False) as data:
        arrays = {key: data[key] for key in data.files}
    arrays["meta_log_format_version"] = np.array(3, dtype=np.int32)
    np.savez(tmp_path / "newer.npz", **arrays)
    with pytest.raises(ValueError, match="log_format_version 3"):
        ampc.load_log(tmp_path / "newer.npz")
    del arrays["meta_log_format_version"]
    np.savez(tmp_path / "unversioned.npz", **arrays)
    with pytest.raises(ValueError, match="no log_format_version"):
        ampc.load_log(tmp_path / "unversioned.npz")


def test_load_log_shapes_and_views(tmp_path):
    _write_log(tmp_path)
    log = ampc.load_log(tmp_path)
    N, K = 4, 6  # stride 2 over T = 10: k = 0, 2, ..., 10
    assert log.num_steps == N
    assert log.states.shape == (N, K, 2)
    assert log.x_pred.shape == (N, K, 2)
    np.testing.assert_array_equal(log.x, log.states[:, 0])
    np.testing.assert_array_equal(log.x_ref, log.ref_states[:, 0])
    assert log.t_pred.shape == (N, K)
    np.testing.assert_allclose(
        log.t_pred[1], 0.1 + np.array([0.0, 0.2, 0.4, 0.6, 0.8, 1.0])
    )
    assert log.u_pred.shape == (N, K, 1) and log.u_ref_pred.shape == (N, K, 1)
    np.testing.assert_array_equal(log.u, log.inputs[:, 0])
    np.testing.assert_array_equal(log.u_ref, log.ref_inputs[:, 0])
    # the properties are views, not copies
    assert np.shares_memory(log.x, log.states)
    assert np.shares_memory(log.u_pred, log.inputs)
    with np.load(tmp_path / "log.npz", allow_pickle=False) as data:
        np.testing.assert_allclose(
            data["meta_t_pred_offsets"], log.t_pred[0] - log.time[0]
        )
    assert log.prediction_stride == 2
    assert not log.log_control_points


def test_load_log_minimal_stride(tmp_path):
    _write_log(tmp_path, prediction_stride=0)
    log = ampc.load_log(tmp_path)
    assert log.states.shape == (4, 2)
    assert log.x_pred.shape == (4, 1, 2)
    assert log.x_ref_pred.shape == (4, 1, 2)
    np.testing.assert_array_equal(log.x, log.states)
    assert log.t_pred.shape == (4, 1)
    assert log.u_pred.shape == (4, 1, 1)
    np.testing.assert_array_equal(log.u, log.inputs)


def test_load_log_control_points_and_no_input_cost(tmp_path):
    _write_log(tmp_path / "cp", log_control_points=True)
    log = ampc.load_log(tmp_path / "cp")
    assert log.log_control_points
    assert log.inputs.shape == (4, 4, 1)
    assert log.ref_inputs.shape == (4, 4, 1)

    _write_log(tmp_path / "off", input_cost=ampc.InputCostMode.Off)
    log = ampc.load_log(tmp_path / "off")
    assert log.ref_inputs is None and log.u_ref_pred is None and log.u_ref is None


def _assert_sampled_inputs_match(dense, cp):
    # the same runs logged both ways give the same sampled inputs
    np.testing.assert_array_equal(dense.x_pred, cp.x_pred)
    np.testing.assert_allclose(cp.u_pred, dense.u_pred, rtol=0, atol=1e-12)
    np.testing.assert_allclose(cp.u, dense.u, rtol=0, atol=1e-12)
    if dense.u_ref_pred is None:
        assert cp.u_ref_pred is None
    else:
        np.testing.assert_allclose(cp.u_ref_pred, dense.u_ref_pred, rtol=0, atol=1e-12)


@pytest.mark.parametrize("stride", [0, 1, 3])
@pytest.mark.parametrize(
    "input_cost",
    [
        ampc.InputCostMode.ControlPoints,
        ampc.InputCostMode.Trajectory,
        ampc.InputCostMode.Off,
    ],
)
def test_control_points_give_the_same_sampled_inputs(tmp_path, stride, input_cost):
    # stride 3 over T = 10 ends with the terminal step, which repeats u_9
    for name, cp in (("dense", False), ("cp", True)):
        _write_log(
            tmp_path / name,
            prediction_stride=stride,
            log_control_points=cp,
            input_cost=input_cost,
        )
    dense, cp = ampc.load_log(tmp_path / "dense"), ampc.load_log(tmp_path / "cp")
    assert cp.inputs.shape == (4, 4, 1)
    _assert_sampled_inputs_match(dense, cp)


def test_control_points_give_the_same_sampled_inputs_with_a_custom_basis(tmp_path):
    T, nc = 6, 3
    basis = np.random.default_rng(0).standard_normal((T, nc))
    for name, cp in (("dense", False), ("cp", True)):
        mpc = ampc.MPC(2, 1, ampc.Parameterization.fromBasis(T, basis))
        mpc.setModelContinuous2Discrete(
            np.array([[0.0, 1.0], [-1.0, -0.1]]), np.array([0.0, 1.0]), np.zeros(2), 0.1
        )
        mpc.setInputLimits(np.array([-1.0]), np.array([1.0]))
        mpc.setStateWeights(np.array([1.0, 0.1]))
        mpc.setReferenceState(np.array([0.5, 0.0]))
        assert mpc.initializeSolver()
        logger = ampc.MPCLogger(
            mpc, tmp_path / name, 0.1, prediction_stride=4, log_control_points=cp
        )
        x = np.array([1.0, 0.0])
        for k in range(3):
            assert mpc.solve(x) == ampc.SolveStatus.Success
            logger.logStep(0.1 * k, x)
        logger.finalize()
    dense, cp = ampc.load_log(tmp_path / "dense"), ampc.load_log(tmp_path / "cp")
    np.testing.assert_array_equal(cp.basis, basis)
    _assert_sampled_inputs_match(dense, cp)


def test_bspline_logs_its_sampled_basis(tmp_path):
    _write_log(tmp_path)
    log = ampc.load_log(tmp_path)
    param = ampc.Parameterization.bspline(10, 2, 4)
    expected = np.zeros((10, 4))
    for k in range(10):
        start = param.band_start[k]
        expected[k, start : start + param.band_width] = param.band_weights[:, k]
    np.testing.assert_array_equal(log.basis, expected)


@pytest.mark.parametrize(
    "mode", [ampc.MPCLogger.Mode.Npy, ampc.MPCLogger.Mode.RawRecoverable]
)
def test_load_log_mmap(tmp_path, mode):
    _write_log(tmp_path, mode)
    log = ampc.load_log(tmp_path, mmap=True)
    assert isinstance(log.states, np.memmap)
    np.testing.assert_array_equal(log.states, ampc.load_log(tmp_path).states)


def test_load_log_finds_artifacts(tmp_path):
    with pytest.raises(FileNotFoundError):
        ampc.load_log(tmp_path)

    _write_log(tmp_path)
    assert ampc.load_log(tmp_path / "log.npz").format == "npz"
    with pytest.raises(FileNotFoundError):
        ampc.load_log(tmp_path, name="other")

    _write_log(tmp_path, ampc.MPCLogger.Mode.Npy)
    with pytest.raises(ValueError, match="several logs"):
        ampc.load_log(tmp_path)
    assert ampc.load_log(tmp_path / "log_npy").format == "npy"


def test_load_log_recovers_a_log_that_was_never_finalized(tmp_path):
    # the process ends without finalize(), as in a crash: whatever the payload
    # streams flushed is on disk, possibly a different number of steps per file
    # (or every step, depending on the platform's buffering)
    steps = 5000
    script = textwrap.dedent(f"""
        import os, sys
        import numpy as np
        sys.path.insert(0, {str(Path(__file__).parent)!r})
        import affine_mpc as ampc
        from test_log import _make_mpc

        mpc = _make_mpc()
        logger = ampc.MPCLogger(mpc, {str(tmp_path)!r}, 0.1, prediction_stride=5)
        plant = logger.addStream("plant", 2)
        count = logger.addStream("count", 1, ampc.MPCLogger.StreamType.Int64)
        x = np.array([1.0, 0.0])
        assert mpc.solve(x) == ampc.SolveStatus.Success
        for k in range({steps}):
            logger.setStream(plant, np.array([k, -k], dtype=float))
            logger.setStream(count, k)
            logger.logStep(0.1 * k, x)
        os._exit(0)
        """)
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    subprocess.run([sys.executable, "-c", script], check=True, env=env)

    raw_dir = tmp_path / "log_raw"
    assert (raw_dir / "staging_info.yaml").exists()
    assert not (raw_dir / "data_info.yaml").exists()

    log = ampc.load_log(tmp_path)
    assert log.format == "raw" and not log.finalized
    N = log.num_steps
    assert 0 < N <= steps
    np.testing.assert_allclose(log.time, 0.1 * np.arange(N))
    np.testing.assert_array_equal(log.x, np.tile([1.0, 0.0], (N, 1)))
    assert log.states.shape == (N, 3, 2)
    assert log.options.input_cost == ampc.InputCostMode.ControlPoints
    assert log.meta == {}
    assert log.status.dtype == np.int64
    # the streams, whose types are in staging_info.yaml (the shortest file
    # sets N, so the streams have at least N rows written)
    assert log.streams["plant"].dtype == np.float64
    np.testing.assert_array_equal(log.streams["plant"][:, 0], np.arange(N))
    np.testing.assert_array_equal(log.streams["count"][:, 0], np.arange(N))
    assert log.streams["count"].dtype == np.int64

    # a partly written last step is dropped
    states_bin = raw_dir / "states.bin"
    row_bytes = 3 * 2 * 8
    with open(states_bin, "r+b") as f:
        f.truncate(N * row_bytes - 5)
    assert ampc.load_log(tmp_path).num_steps == N - 1


def _write_stream_log(save_dir, mode):
    mpc = _make_mpc()
    logger = ampc.MPCLogger(mpc, save_dir, 0.1, mode=mode)
    plant = logger.addStream("plant_state", 2)
    flag = logger.addStream("flag", 1, ampc.MPCLogger.StreamType.Int64)
    idx = logger.addStream("indices", 3, type=ampc.MPCLogger.StreamType.Int64)
    x = np.array([1.0, 0.0])
    for k in range(4):
        assert mpc.solve(x) == ampc.SolveStatus.Success
        logger.setStream(plant, x + 0.5)
        logger.setStream(flag, float(k % 2))
        logger.setStream(idx, np.array([k, 2.4 * k, -2.6]))
        logger.logStep(0.1 * k, x)
        x = x + 0.1 * np.array([x[1], -x[0]])
    logger.finalize()


@pytest.mark.parametrize("mode", MODES)
def test_load_log_with_streams(tmp_path, mode):
    _write_stream_log(tmp_path, mode)
    log = ampc.load_log(tmp_path)

    assert set(log.streams) == {"plant_state", "flag", "indices"}
    # aligned with the steps
    np.testing.assert_array_equal(log.streams["plant_state"], log.x + 0.5)
    np.testing.assert_array_equal(log.streams["flag"], [[0], [1], [0], [1]])
    # Int64 values are rounded to the nearest integer
    np.testing.assert_array_equal(
        log.streams["indices"], [[k, round(2.4 * k), -3] for k in range(4)]
    )
    assert log.streams["plant_state"].dtype == np.float64
    assert log.streams["flag"].dtype == np.int64
    assert log.streams["indices"].dtype == np.int64
    assert log.status.dtype == np.int64 and log.iterations.dtype == np.int64
    # streams are not metadata
    assert log.meta == {}


def test_streams_are_checked(tmp_path):
    mpc = _make_mpc()
    logger = ampc.MPCLogger(mpc, tmp_path, 0.1)
    for name in ("", "has space", "dash-name", "dot.name"):
        with pytest.raises(ValueError, match="letters, digits, and underscores"):
            logger.addStream(name, 1)
    with pytest.raises(ValueError, match="must be positive"):
        logger.addStream("a", 0)
    a = logger.addStream("a", 2)
    with pytest.raises(ValueError, match="already added"):
        logger.addStream("a", 1)
    b = logger.addStream("b", 1, ampc.MPCLogger.StreamType.Int64)
    with pytest.raises(ValueError, match="has size 2, got 3"):
        logger.setStream(a, np.ones(3))
    with pytest.raises(ValueError, match="Unknown stream handle"):
        logger.setStream(7, 1.0)
    for bad in (np.nan, np.inf, 1e19):
        with pytest.raises(ValueError, match="finite and within the int64 range"):
            logger.setStream(b, bad)

    # every stream must be set before each step, and nothing is written then
    x = np.array([1.0, 0.0])
    assert mpc.solve(x) == ampc.SolveStatus.Success
    logger.setStream(a, np.ones(2))
    with pytest.raises(RuntimeError, match="Stream 'b' was not set"):
        logger.logStep(0.0, x)
    logger.setStream(b, 3)
    logger.logStep(0.0, x)
    with pytest.raises(RuntimeError, match="Stream 'a' was not set"):
        logger.logStep(0.1, x)
    with pytest.raises(RuntimeError, match="before the first logStep"):
        logger.addStream("late", 1)
    logger.finalize()

    log = ampc.load_log(tmp_path)
    assert log.num_steps == 1
    np.testing.assert_array_equal(log.streams["a"], [[1.0, 1.0]])
    np.testing.assert_array_equal(log.streams["b"], [[3]])


def test_raw_recoverable_finalize_replaces_staging_info(tmp_path):
    _write_log(tmp_path, ampc.MPCLogger.Mode.RawRecoverable)
    raw_dir = tmp_path / "log_raw"
    assert (raw_dir / "data_info.yaml").exists()
    assert not (raw_dir / "staging_info.yaml").exists()


def test_load_log_without_tracking(tmp_path):
    options = ampc.Options(state_output_cost=ampc.StateOutputCostMode.Off)
    mpc = ampc.MPC(2, 1, ampc.Parameterization.bspline(10, 2, 4), options)
    ampc.MPCLogger(mpc, tmp_path, 0.1).finalize()
    log = ampc.load_log(tmp_path)
    assert log.meta == {}
    assert log.options.state_output_cost == ampc.StateOutputCostMode.Off
