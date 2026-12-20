import numpy as np
import pytest

import affine_mpc as ampc

N, M, T, NC = 2, 1, 10, 4
X0 = np.array([0.3, -0.1])


def model_trajectory(scale=1.0):
    """Mass-spring-damper models whose stiffness and offset change per step,
    stacked as the setters take them (T x n x n, T x n x m, T x n)."""
    A = [np.array([[1.0, 0.1], [-0.06 * (1.0 + 0.05 * k), 0.99]]) for k in range(T)]
    B = [np.array([[0.0], [0.02 * scale]]) for _ in range(T)]
    w = [np.array([0.0, 0.01 * scale * np.sin(k)]) for k in range(T)]
    return np.stack(A), np.stack(B), np.stack(w)


def build(model, formulation=ampc.Formulation.Condensed):
    opts = ampc.Options(input_cost=ampc.InputCostMode.ControlPoints, model=model)
    mpc = ampc.MPC(
        N, M, ampc.Parameterization.bspline(T, 2, NC), opts, formulation=formulation
    )
    return mpc


def configure(mpc):
    mpc.setInputLimits(np.array([-1.0]), np.array([1.0]))
    mpc.setStateWeights(np.array([1.0, 0.1]))
    mpc.setInputWeights(np.array([0.01]))
    mpc.setReferenceState(np.array([1.0, 0.0]))


def test_options_model():
    opts = ampc.Options()
    assert opts.model == ampc.ModelVariation.TimeInvariant
    assert "model=TimeInvariant" in str(opts)
    opts = ampc.Options(model=ampc.ModelVariation.TimeVarying)
    assert repr(opts) == "Options(model=ModelVariation.TimeVarying)"
    opts.model = ampc.ModelVariation.TimeVaryingOffset
    assert opts.model == ampc.ModelVariation.TimeVaryingOffset
    assert list(ampc.ModelVariation) == [
        ampc.ModelVariation.TimeInvariant,
        ampc.ModelVariation.TimeVaryingOffset,
        ampc.ModelVariation.TimeVarying,
    ]


def test_trajectory_and_per_step_setters_store_every_step():
    A, B, W = model_trajectory()
    mpc = build(ampc.ModelVariation.TimeVarying)
    mpc.setModelTrajectoryDiscrete(A, B, W)
    for k in range(T):
        Ad, Bd, wd = mpc.getModelDiscrete(k)
        np.testing.assert_array_equal(Ad, A[k])
        np.testing.assert_array_equal(Bd, B[k])
        np.testing.assert_array_equal(wd, W[k])
        x_next = mpc.propagateModel(k, X0, np.array([0.5]))
        np.testing.assert_allclose(x_next, Ad @ X0 + Bd[:, 0] * 0.5 + wd)
    mpc.setModelDiscrete(3, 2.0 * A[0], B[0], W[0])
    np.testing.assert_array_equal(mpc.getModelDiscrete(3)[0], 2.0 * A[0])
    mpc.setModelOffsetDiscrete(4, np.array([1.0, 2.0]))
    np.testing.assert_array_equal(mpc.getModelDiscrete(4)[2], [1.0, 2.0])

    offset = build(ampc.ModelVariation.TimeVaryingOffset)
    offset.setModelDiscrete(A[0], B[0], np.zeros(N))
    offset.setModelOffsetTrajectoryDiscrete(W)
    for k in range(T):
        Ad, _, wd = offset.getModelDiscrete(k)
        np.testing.assert_array_equal(Ad, A[0])
        np.testing.assert_array_equal(wd, W[k])


def test_continuous_trajectory_matches_discretizer():
    Ac, Bc, Wc = model_trajectory()
    mpc = build(ampc.ModelVariation.TimeVarying)
    mpc.setModelTrajectoryContinuous2Discrete(Ac, Bc, Wc, 0.1)
    discretizer = ampc.Discretizer(N, M)
    for k in range(T):
        expected = discretizer.discretize(Ac[k], Bc[k], Wc[k], 0.1)
        for got, want in zip(mpc.getModelDiscrete(k), expected):
            np.testing.assert_array_equal(got, want)


def test_wrong_mode_and_shape_raise():
    A, B, W = model_trajectory()
    ti = build(ampc.ModelVariation.TimeInvariant)
    ti.setModelDiscrete(A[0], B[0], np.zeros(N))
    with pytest.raises(RuntimeError, match="Options::model"):
        ti.setModelTrajectoryDiscrete(A, B, W)
    with pytest.raises(RuntimeError, match="Options::model"):
        ti.setModelDiscrete(0, A[0], B[0], np.zeros(N))
    with pytest.raises(RuntimeError, match="Options::model"):
        ti.setModelOffsetDiscrete(0, np.zeros(N))

    tv = build(ampc.ModelVariation.TimeVarying)
    tv.setModelContinuous2Discrete(A[0], B[0], np.zeros(N), 0.1)
    with pytest.raises(RuntimeError, match="Options::model"):
        tv.setModelOffsetContinuous2Discrete(np.zeros(N))
    with pytest.raises(
        ValueError, match=r"Ad_traj must have shape \(10, 2, 2\), got \(2, 20\)"
    ):
        tv.setModelTrajectoryDiscrete(np.hstack(list(A)), B, W)
    with pytest.raises(
        ValueError, match=r"Bd_traj must have shape \(10, 2, 1\), got \(9, 2, 1\)"
    ):
        tv.setModelTrajectoryDiscrete(A, B[:-1], W)
    with pytest.raises(
        ValueError, match=r"wd_traj must have shape \(10, 2\) or \(20,\), got \(2, 10\)"
    ):
        tv.setModelTrajectoryDiscrete(A, B, W.T)
    with pytest.raises(
        ValueError, match=r"wd_traj must have shape \(10, 2\) or \(20,\), got \(19,\)"
    ):
        tv.setModelOffsetTrajectoryDiscrete(W.ravel()[:-1])
    # flat offsets are the C++ stacked layout, w_0 then w_1, ...
    tv.setModelTrajectoryDiscrete(A, B, W.ravel())
    for k in range(T):
        np.testing.assert_array_equal(tv.getModelDiscrete(k)[2], W[k])
    with pytest.raises(ValueError, match="k must be in"):
        tv.setModelDiscrete(T, A[0], B[0], np.zeros(N))
    with pytest.raises(ValueError, match="k must be in"):
        tv.getModelDiscrete(-1)


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_varying_model_solves_and_formulations_agree(formulation):
    A, B, W = model_trajectory()
    results = []
    for form in (ampc.Formulation.Condensed, formulation):
        mpc = build(ampc.ModelVariation.TimeVarying, form)
        mpc.setModelTrajectoryDiscrete(A, B, W)
        configure(mpc)
        settings = ampc.OSQPSettings()
        settings.eps_abs = settings.eps_rel = 1e-9
        assert mpc.initializeSolver(settings)
        assert mpc.solve(X0) == ampc.SolveStatus.Success
        mpc.setModelTrajectoryDiscrete(*model_trajectory(1.2))
        assert mpc.solve(X0) == ampc.SolveStatus.Success
        results.append(mpc.getInputControlPoints())
    np.testing.assert_allclose(results[0], results[1], atol=1e-6)


def test_identical_steps_match_time_invariant():
    A, B, W = model_trajectory()
    Ad, Bd, wd = A[0], B[0], W[1]
    ti = build(ampc.ModelVariation.TimeInvariant)
    tv = build(ampc.ModelVariation.TimeVarying)
    ti.setModelDiscrete(Ad, Bd, wd)
    # broadcast views: every step shares the same memory (zero strides)
    tv.setModelTrajectoryDiscrete(
        np.broadcast_to(Ad, (T, N, N)),
        np.broadcast_to(Bd, (T, N, M)),
        np.broadcast_to(wd, (T, N)),
    )
    for mpc in (ti, tv):
        configure(mpc)
        assert mpc.initializeSolver()
        assert mpc.solve(X0) == ampc.SolveStatus.Success
    np.testing.assert_array_equal(
        ti.getInputControlPoints(), tv.getInputControlPoints()
    )


def layouts(arr):
    """The same per-step values in the memory layouts the setters handle: C
    order (copied), Fortran order (copied), each step column-major with the
    steps contiguous (the C++ layout, used in place), a strided slice, and a
    list of arrays."""
    in_place = np.empty(arr.shape[:1] + arr.shape[:0:-1]).transpose(
        0, *range(arr.ndim - 1, 0, -1)
    )
    in_place[...] = arr
    strided = np.empty((2 * arr.shape[0],) + arr.shape[1:])[::2]
    strided[...] = arr
    return {
        "C": np.ascontiguousarray(arr),
        "F": np.asfortranarray(arr),
        "in_place": in_place,
        "strided": strided,
        "list": [a.tolist() for a in arr],
    }


@pytest.mark.parametrize("layout", ["C", "F", "in_place", "strided", "list"])
def test_trajectory_setters_accept_any_layout(layout):
    A, B, W = model_trajectory()
    Ac, Bc, Wc = (layouts(a)[layout] for a in (A, B, W))
    mpc = build(ampc.ModelVariation.TimeVarying)
    mpc.setModelTrajectoryDiscrete(Ac, Bc, Wc)
    for k in range(T):
        for got, want in zip(mpc.getModelDiscrete(k), (A[k], B[k], W[k])):
            np.testing.assert_array_equal(got, want)

    mpc.setModelTrajectoryContinuous2Discrete(Ac, Bc, Wc, 0.1)
    discretizer = ampc.Discretizer(N, M)
    for k in range(T):
        expected = discretizer.discretize(A[k], B[k], W[k], 0.1)
        for got, want in zip(mpc.getModelDiscrete(k), expected):
            np.testing.assert_array_equal(got, want)

    mpc.setModelOffsetTrajectoryDiscrete(layouts(2.0 * W)[layout])
    for k in range(T):
        np.testing.assert_array_equal(mpc.getModelDiscrete(k)[2], 2.0 * W[k])

    offset = build(ampc.ModelVariation.TimeVaryingOffset)
    offset.setModelContinuous2Discrete(A[0], B[0], np.zeros(N), 0.1)
    offset.setModelOffsetTrajectoryContinuous2Discrete(Wc)
    for k in range(T):
        expected = discretizer.discretize(A[0], B[0], W[k], 0.1)[2]
        np.testing.assert_allclose(offset.getModelDiscrete(k)[2], expected, rtol=1e-14)


def element_strides(arr):
    return tuple(s // arr.itemsize for s in arr.strides)


@pytest.mark.parametrize("model", list(ampc.ModelVariation))
def test_empty_model_matches_the_stored_model(model):
    n, m, T = 3, 2, 5
    opts = ampc.Options(model=model)
    mpc = ampc.MPC(n, m, ampc.Parameterization.linearInterp(T, 3), opts)
    A, B, w = mpc.emptyModel()
    for arr in (A, B, w):
        assert arr.dtype == np.float64 and arr.flags.writeable
        np.testing.assert_array_equal(arr, 0.0)

    if model == ampc.ModelVariation.TimeVarying:
        assert (A.shape, B.shape, w.shape) == ((T, n, n), (T, n, m), (T, n))
        # the C++ side-by-side layout: steps contiguous, each column-major
        assert element_strides(A) == (n * n, 1, n)
        assert element_strides(B) == (n * m, 1, n)
        assert all(
            A[k].flags.f_contiguous and B[k].flags.f_contiguous for k in range(T)
        )
    else:
        assert (A.shape, B.shape) == ((n, n), (n, m))
        assert A.flags.f_contiguous and B.flags.f_contiguous
        assert w.shape == (
            (n,) if model == ampc.ModelVariation.TimeInvariant else (T, n)
        )
    assert w.flags.c_contiguous

    # fill in place, as the docstring says, then set through this mode's setters
    rng = np.random.default_rng(1)
    A[...] = rng.uniform(-1, 1, A.shape)
    B[...] = rng.uniform(-1, 1, B.shape)
    w[...] = rng.uniform(-1, 1, w.shape)
    if model == ampc.ModelVariation.TimeVarying:
        mpc.setModelTrajectoryDiscrete(A, B, w)
        for k in range(T):
            for got, want in zip(mpc.getModelDiscrete(k), (A[k], B[k], w[k])):
                np.testing.assert_array_equal(got, want)
        mpc.setModelDiscrete(2, A[0], B[0], w[0])  # per step, from a step's arrays
        np.testing.assert_array_equal(mpc.getModelDiscrete(2)[0], A[0])
    elif model == ampc.ModelVariation.TimeVaryingOffset:
        mpc.setModelDiscrete(A, B, w[0])
        mpc.setModelOffsetTrajectoryDiscrete(w)
        for k in range(T):
            for got, want in zip(mpc.getModelDiscrete(k), (A, B, w[k])):
                np.testing.assert_array_equal(got, want)
    else:
        mpc.setModelDiscrete(A, B, w)
        for got, want in zip(mpc.getModelDiscrete(0), (A, B, w)):
            np.testing.assert_array_equal(got, want)

    # each call allocates new arrays
    A2 = mpc.emptyModel()[0]
    assert not np.shares_memory(A, A2)


def test_varying_outputs_match_state_cost():
    # C_k = A_k, D_k = B_k, and y_ref,k = x_ref - w_k track x_{k+1} with W = Q
    # (no terminal output, W_f = 0)
    A, B, W = model_trajectory()
    x_ref = np.array([1.0, 0.0])
    states = build(ampc.ModelVariation.TimeVarying)
    opts = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.Outputs,
        num_outputs=N,
        use_output_feedthrough=True,
        input_cost=ampc.InputCostMode.ControlPoints,
        model=ampc.ModelVariation.TimeVarying,
    )
    outputs = ampc.MPC(N, M, ampc.Parameterization.bspline(T, 2, NC), opts)
    for mpc in (states, outputs):
        mpc.setModelTrajectoryDiscrete(A, B, W)
        mpc.setInputLimits(np.array([-1.0]), np.array([1.0]))
        mpc.setInputWeights(np.array([0.01]))
    states.setStateWeights(np.array([1.0, 0.1]), np.array([1.0, 0.1]))
    states.setReferenceState(x_ref)
    outputs.setOutputMatricesTrajectory(np.concatenate([A, A[-1:]]), B)
    outputs.setOutputWeights(np.array([1.0, 0.1]))
    outputs.setOutputWeightsTerminal(np.zeros(N))
    outputs.setReferenceOutputTrajectory(np.vstack([x_ref - W, np.zeros((1, N))]))
    qp_states, qp_outputs = ampc.QuadraticProgram(), ampc.QuadraticProgram()
    for mpc, qp in ((states, qp_states), (outputs, qp_outputs)):
        assert mpc.initializeSolver()
        assert mpc.prepare() == ampc.SolveStatus.Success
        mpc.assembleQP(X0, qp)
    # getQPCostMatrix() is dense, so this runs without scipy (qp.P needs it)
    np.testing.assert_allclose(
        outputs.getQPCostMatrix(), states.getQPCostMatrix(), atol=1e-12
    )
    np.testing.assert_allclose(qp_outputs.q, qp_states.q, atol=1e-12)


def test_output_setters_store_each_step():
    p = 2
    opts = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.StatesAndOutputs,
        num_outputs=p,
        use_output_feedthrough=True,
        model=ampc.ModelVariation.TimeVarying,
    )
    mpc = ampc.MPC(N, M, ampc.Parameterization.bspline(T, 2, NC), opts)
    rng = np.random.default_rng(0)
    # C_0, ..., C_T and D_0, ..., D_{T-1}
    C, D = rng.standard_normal((T + 1, p, N)), rng.standard_normal((T, p, M))
    mpc.setOutputMatricesTrajectory(C, D)
    np.testing.assert_array_equal(mpc.getOutputStateMatrix(), C)
    np.testing.assert_array_equal(mpc.getOutputInputMatrix(), D)
    mpc.setOutputMatrices(4, 2.0 * C[4])
    Ck, Dk = mpc.getOutputMatrices(4)
    np.testing.assert_array_equal(Ck, 2.0 * C[4])
    np.testing.assert_array_equal(Dk, np.zeros((p, M)))
    mpc.setOutputMatrices(5, C[0], D[0])
    np.testing.assert_array_equal(mpc.getOutputMatrices(5)[1], D[0])
    mpc.setOutputMatrices(C[1])  # every step
    np.testing.assert_array_equal(
        mpc.getOutputStateMatrix(), np.stack([C[1]] * (T + 1))
    )
    # the terminal output y_T = C_T x_T has no D
    mpc.setOutputMatrices(T, C[T])
    Ck, Dk = mpc.getOutputMatrices(T)
    np.testing.assert_array_equal(Ck, C[T])
    assert Dk is None
    with pytest.raises(ValueError):
        mpc.setOutputMatrices(T, C[0], D[0])
    with pytest.raises(ValueError):
        mpc.setOutputMatrices(T + 1, C[0])
    with pytest.raises(ValueError):
        mpc.setOutputMatricesTrajectory(C[:-1])

    shared = ampc.MPC(
        N,
        M,
        ampc.Parameterization.bspline(T, 2, NC),
        ampc.Options(
            state_output_cost=ampc.StateOutputCostMode.StatesAndOutputs,
            num_outputs=p,
            use_output_feedthrough=True,
        ),
    )
    assert shared.getOutputStateMatrix().shape == (p, N)
    with pytest.raises(RuntimeError, match="Options::model"):
        shared.setOutputMatrices(0, C[0])
    with pytest.raises(RuntimeError, match="Options::model"):
        shared.setOutputMatricesTrajectory(C, D)


def test_outputs_of_the_states_have_no_d():
    p = 2
    opts = ampc.Options(
        state_output_cost=ampc.StateOutputCostMode.StatesAndOutputs,
        num_outputs=p,
        model=ampc.ModelVariation.TimeVarying,
    )
    mpc = ampc.MPC(N, M, ampc.Parameterization.bspline(T, 2, NC), opts)
    C = np.random.default_rng(1).standard_normal((T + 1, p, N))
    mpc.setOutputMatricesTrajectory(C)
    mpc.setOutputMatrices(3, 2.0 * C[3])
    Ck, Dk = mpc.getOutputMatrices(3)
    np.testing.assert_array_equal(Ck, 2.0 * C[3])
    assert Dk is None
    with pytest.raises(RuntimeError, match="use_output_feedthrough is false"):
        mpc.setOutputMatrices(0, C[0], np.zeros((p, M)))
    with pytest.raises(RuntimeError, match="use_output_feedthrough is false"):
        mpc.getOutputInputMatrix()
