import numpy as np
import pytest

import affine_mpc as ampc


def function_fails(func, *args, **kwargs):
    try:
        func(*args, **kwargs)
    except:
        return True
    return False


def test_mpc_interface():
    try:
        n, m, T, nc = 2, 1, 10, 5
        param = ampc.Parameterization.linearInterp(
            horizon_steps=T, num_control_points=nc
        )
        opts = ampc.Options()
        opts.input_cost = ampc.InputCostMode.ControlPoints
        opts.slew_bounds = ampc.SlewBoundMode.ControlPoints
        opts.slew_initial_input = True
        opts.state_bounds = ampc.StateBoundMode.Hard
        mpc = ampc.MPC(n, m, param, opts)

        mpc.setModelDiscrete(Ad=np.eye(n), Bd=np.ones(n), wd=np.zeros(n))
        mpc.setModelContinuous2Discrete(
            Ac=np.eye(n), Bc=np.ones(n), wc=np.zeros(n), dt=0.1
        )
        x_next = mpc.propagateModel(x=np.zeros(n), u=np.ones(m))
        mpc.propagateModel(x=np.zeros(n), u=np.ones(m), x_next=x_next)

        mpc.setStateWeights(np.ones(n))
        mpc.setInputWeights(np.ones(m))
        mpc.setStateWeights(np.ones(n), np.ones(n))
        mpc.setInputWeights(np.ones(m))
        mpc.setStateWeights(Q_diag=np.ones(n))
        mpc.setStateWeights(Q_diag=np.ones(n), Qf=np.ones(n))
        mpc.setStateWeightsTerminal(Qf=np.ones(n))
        mpc.setInputWeights(R_diag=np.ones(m))

        mpc.setReferenceState(x_step=np.ones(n))
        mpc.setReferenceInput(u_step=np.ones(m))
        mpc.setReferenceStateTrajectory(x_traj=np.ones(T * n))
        mpc.setReferenceInputControlPoints(control_points=np.ones(nc))

        mpc.setInputLimits(u_min=-np.ones(m), u_max=np.ones(m))
        mpc.setStateLimits(x_min=-np.ones(n), x_max=np.ones(n))
        mpc.setSlewRate(slew_rate=np.ones(m))
        mpc.setSlewRateInitial(u0_slew=np.ones(m))
        mpc.setPreviousInput(u_prev=np.zeros(m))

        _ = mpc.state_dim
        _ = mpc.input_dim
        _ = mpc.horizon_steps
        _ = mpc.num_control_points

    except:
        assert False

    assert mpc.solve(x0=np.zeros(n)) == ampc.SolveStatus.NotInitialized

    assert hasattr(mpc, "initializeSolver")
    assert hasattr(mpc, "getNextInput")
    assert hasattr(mpc, "getInputControlPoints")
    assert hasattr(mpc, "getInputTrajectory")
    assert hasattr(mpc, "getPredictedStateTrajectory")

    assert (
        repr(mpc)
        == "MPC(formulation=Condensed, state_dim=2, input_dim=1, parameterization=Parameterization(horizon_steps=10, degree=1, num_control_points=5, knots=[0, 0, 2.25, 4.5, 6.75, 9, 9]), options=Options(state_output_cost=States, num_outputs=0, use_output_feedthrough=False, input_cost=ControlPoints, input_rate_cost=Off, use_linear_cost=False, input_bounds=ControlPoints, min_refined_intervals=16, slew_initial_input=True, slew_bounds=ControlPoints, state_bounds=Hard, bounded_states=[], num_general_constraints_hard=0, num_general_constraints_soft=0, num_terminal_constraints_hard=0, num_terminal_constraints_soft=0, model=TimeInvariant), solver_initialized=False, Q=[1, 1], Qf=[1, 1], R=[1], u_min=[-1], u_max=[1], x_min=[-1, -1], x_max=[1, 1], u0_slew=[1], slew_rate=[1])"
    )
    assert str(mpc).startswith(
        "MPC:\n  formulation = Condensed\n  state_dim = 2\n  input_dim = 1\n"
    )

    assert function_fails(mpc.initializeSolver, solver_settings=None)
    # the default formulation is condensed
    assert mpc.initializeSolver(solver_settings=ampc.OSQPSettings())

    assert function_fails(mpc.getNextInput, u0=None)
    assert function_fails(mpc.getInputControlPoints, control_points=None)
    assert function_fails(mpc.getInputTrajectory, u_traj=None)
    assert function_fails(mpc.getPredictedStateTrajectory, x_traj=None)


if __name__ == "__main__":
    test_mpc_interface()
    print("All tests passed!")


def _all_options_mpc(n=2, m=2, T=6, nc=3):
    param = ampc.Parameterization.linearInterp(horizon_steps=T, num_control_points=nc)
    opts = ampc.Options(
        input_cost=ampc.InputCostMode.ControlPoints,
        slew_initial_input=True,
        slew_bounds=ampc.SlewBoundMode.ControlPoints,
        state_bounds=ampc.StateBoundMode.Hard,
    )
    return ampc.MPC(n, m, param, opts), param, opts


def test_mpc_getters_return_set_values():
    n, m, T, nc = 2, 2, 6, 3
    mpc, param, opts = _all_options_mpc(n, m, T, nc)

    assert str(mpc.getOptions()) == str(opts)
    stored = mpc.getParameterization()
    assert stored.num_control_points == nc
    np.testing.assert_array_equal(stored.knots, param.knots)
    np.testing.assert_array_equal(stored.band_weights, param.band_weights)
    assert np.all(mpc.getInputMin() == -np.inf)
    assert np.all(mpc.getSlewRate() == np.inf)

    Q, Qf, R = np.array([1.0, 2.0]), np.array([3.0, 4.0]), np.array([0.5, 0.6])
    mpc.setStateWeights(Q, Qf)
    mpc.setInputWeights(R)
    np.testing.assert_array_equal(mpc.getStateWeights(), Q)
    np.testing.assert_array_equal(mpc.getStateWeightsTerminal(), np.diag(Qf))
    np.testing.assert_array_equal(mpc.getInputWeights(), R)
    # Qf is its diagonal, as an (n,) or (n, 1) array, or the full matrix
    for shape in [(n,), (n, 1)]:
        for i, set_Qf in enumerate(
            [
                lambda Qf: mpc.setStateWeights(Q_diag=Q, Qf=Qf),
                lambda Qf: mpc.setStateWeightsTerminal(Qf=Qf),
            ]
        ):
            Qf_diag = np.array([5.0, 6.0]) + i
            set_Qf(Qf_diag.reshape(shape))
            np.testing.assert_array_equal(
                mpc.getStateWeightsTerminal(), np.diag(Qf_diag)
            )
    Qf_dense = np.array([[3.0, 0.5], [0.5, 4.0]])
    mpc.setStateWeightsTerminal(Qf=Qf_dense)
    np.testing.assert_array_equal(mpc.getStateWeightsTerminal(), Qf_dense)
    mpc.setStateWeights(Q_diag=Q, Qf=np.diag(Qf))
    np.testing.assert_array_equal(mpc.getStateWeightsTerminal(), np.diag(Qf))
    with pytest.raises(ValueError, match="symmetric"):
        mpc.setStateWeightsTerminal(np.array([[1.0, 0.5], [0.0, 1.0]]))
    with pytest.raises(ValueError, match="semidefinite"):
        mpc.setStateWeightsTerminal(np.array([[1.0, 2.0], [2.0, 1.0]]))
    with pytest.raises(ValueError, match=r"2x1 \(its diagonal\) or 2x2, got 1x2"):
        mpc.setStateWeightsTerminal(np.array([[3.0, 4.0]]))
    assert not hasattr(mpc, "setWeights")  # one setter per weight
    mpc.setStateWeights(Q, Qf)
    mpc.setInputWeights(R)

    mpc.setInputLimits(u_min=-np.ones(m), u_max=np.ones(m))
    mpc.setStateLimits(x_min=-5 * np.ones(n), x_max=5 * np.ones(n))
    mpc.setSlewRate(slew_rate=np.array([0.1, 0.2]))
    mpc.setSlewRateInitial(u0_slew=np.array([0.3, 0.4]))
    mpc.setPreviousInput(u_prev=np.array([0.7, 0.8]))
    np.testing.assert_array_equal(mpc.getInputMin(), -np.ones(m))
    np.testing.assert_array_equal(mpc.getInputMax(), np.ones(m))
    np.testing.assert_array_equal(mpc.getStateMin(), -5 * np.ones(n))
    np.testing.assert_array_equal(mpc.getStateMax(), 5 * np.ones(n))
    np.testing.assert_array_equal(mpc.getSlewRate(), [0.1, 0.2])
    np.testing.assert_array_equal(mpc.getSlewRateInitial(), [0.3, 0.4])
    np.testing.assert_array_equal(mpc.getPreviousInput(), [0.7, 0.8])

    x_ref = np.linspace(0, 1, n * T)
    ctrls_ref = np.linspace(-1, 1, m * nc)
    # flat (the C++ stacked layout) or one row per step; the getters return rows
    mpc.setReferenceStateTrajectory(x_traj=x_ref)
    mpc.setReferenceInputControlPoints(control_points=ctrls_ref)
    np.testing.assert_array_equal(
        mpc.getReferenceStateTrajectory(), x_ref.reshape(T, n)
    )
    np.testing.assert_array_equal(
        mpc.getReferenceInputControlPoints(), ctrls_ref.reshape(nc, m)
    )
    mpc.setReferenceStateTrajectory(x_traj=2 * x_ref.reshape(T, n))
    mpc.setReferenceInputControlPoints(control_points=2 * ctrls_ref.reshape(nc, m))
    np.testing.assert_array_equal(
        mpc.getReferenceStateTrajectory(), 2 * x_ref.reshape(T, n)
    )
    np.testing.assert_array_equal(
        mpc.getReferenceInputControlPoints(), 2 * ctrls_ref.reshape(nc, m)
    )
    with pytest.raises(
        ValueError,
        match=rf"x_traj must have shape \({T}, {n}\) or \({T * n},\), got \({n}, {T}\)",
    ):
        mpc.setReferenceStateTrajectory(x_ref.reshape(n, T))

    # getters return copies, so editing one does not change the MPC
    u_min = mpc.getInputMin()
    u_min[:] = 0.0
    np.testing.assert_array_equal(mpc.getInputMin(), -np.ones(m))


def test_empty_model_is_zero_filled_in_the_setters_layout():
    n, m = 3, 2
    mpc = ampc.MPC(n, m, ampc.Parameterization.linearInterp(5, 3))
    A, B, w = mpc.emptyModel()
    assert (A.shape, B.shape, w.shape) == ((n, n), (n, m), (n,))
    for arr in (A, B, w):
        assert arr.dtype == np.float64 and arr.flags.writeable
        np.testing.assert_array_equal(arr, 0.0)
    assert A.flags.f_contiguous and B.flags.f_contiguous

    # fill in place, as the docstring says, then set the model
    rng = np.random.default_rng(1)
    A[...] = rng.uniform(-1, 1, A.shape)
    B[...] = rng.uniform(-1, 1, B.shape)
    w[...] = rng.uniform(-1, 1, w.shape)
    mpc.setModelDiscrete(A, B, w)
    mpc.setInputLimits(-np.ones(m), np.ones(m))
    mpc.setStateWeights(np.ones(n))
    assert mpc.initializeSolver()
    x_next = mpc.propagateModel(np.ones(n), np.ones(m))
    np.testing.assert_allclose(x_next, A @ np.ones(n) + B @ np.ones(m) + w)

    # each call allocates new arrays
    assert not np.shares_memory(A, mpc.emptyModel()[0])


def test_mpc_optional_getters_raise_when_disabled():
    mpc = ampc.MPC(2, 1, ampc.Parameterization.linearInterp(5, 3))
    for getter in (
        mpc.getInputWeights,
        mpc.getStateMin,
        mpc.getStateMax,
        mpc.getSlewRate,
        mpc.getSlewRateInitial,
        mpc.getPreviousInput,
    ):
        with pytest.raises(RuntimeError, match="not enabled"):
            getter()
    with pytest.raises(RuntimeError, match="InputCostMode::ControlPoints"):
        mpc.getReferenceInputControlPoints()
    with pytest.raises(RuntimeError, match="InputCostMode::Trajectory"):
        mpc.getReferenceInputTrajectory()


def _trajectory_cost_mpc(formulation, param, input_cost=ampc.InputCostMode.Trajectory):
    mpc = ampc.MPC(
        2, 1, param, ampc.Options(input_cost=input_cost), formulation=formulation
    )
    Ac = np.array([[0.0, 1.0], [-0.6, -0.1]])
    mpc.setModelContinuous2Discrete(Ac, np.array([0.0, 0.2]), np.zeros(2), 0.1)
    mpc.setInputLimits(np.array([-3.0]), np.array([3.0]))
    mpc.setStateWeights(np.array([1.0, 0.1]))
    mpc.setReferenceState(np.array([1.0, 0.0]))
    return mpc


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_trajectory_input_cost(formulation):
    T = 12
    param = ampc.Parameterization.moveBlocking(T, 4, 1.3)
    mpc = _trajectory_cost_mpc(formulation, param)
    np.testing.assert_array_equal(mpc.getInputWeights(), [1.0])
    np.testing.assert_array_equal(mpc.getReferenceInputTrajectory(), np.zeros((T, 1)))
    u_ref = 0.5 + 0.1 * np.sin(np.arange(T))
    mpc.setInputWeights(np.array([0.5]))
    mpc.setReferenceInputTrajectory(u_traj=u_ref)
    np.testing.assert_array_equal(mpc.getReferenceInputTrajectory(), u_ref[:, None])
    assert "input_cost=InputCostMode.Trajectory" in repr(mpc.getOptions())
    assert "R=[0.5]" in repr(mpc)

    # the cost block of P is Phi^T Phi R and the linear term -Phi^T R u_ref
    without = _trajectory_cost_mpc(formulation, param, ampc.InputCostMode.Off)
    x0 = np.array([0.2, 0.0])
    nc = param.num_control_points
    try:  # scipy converts P (the sparse extra)
        import scipy.sparse  # noqa: F401
    except ImportError:
        scipy_found = False
    else:
        scipy_found = True
    if scipy_found:
        qp, qp_without = ampc.QuadraticProgram(), ampc.QuadraticProgram()
        mpc.assembleQP(x0, qp)
        without.assembleQP(x0, qp_without)
        Phi = np.zeros((T, nc))
        for k in range(T):
            start = param.band_start[k]
            Phi[k, start : start + param.band_width] = param.band_weights[:, k]
        dP = qp.P.toarray()[:nc, :nc] - qp_without.P.toarray()[:nc, :nc]
        np.testing.assert_allclose(dP, 0.5 * Phi.T @ Phi, atol=1e-12)
        dq = qp.q[:nc] - qp_without.q[:nc]
        np.testing.assert_allclose(dq, -0.5 * Phi.T @ u_ref, atol=1e-12)

    assert mpc.initializeSolver()
    assert mpc.solve(x0) == ampc.SolveStatus.Success
    assert mpc.getInputTrajectory().shape == (T, 1)

    with pytest.raises(RuntimeError, match="InputCostMode::ControlPoints"):
        mpc.setReferenceInputControlPoints(np.zeros(nc))
    control_points = _trajectory_cost_mpc(
        formulation, param, ampc.InputCostMode.ControlPoints
    )
    with pytest.raises(RuntimeError, match="InputCostMode::Trajectory"):
        control_points.setReferenceInputTrajectory(u_ref)
    with pytest.raises(RuntimeError, match="not enabled"):
        without.setReferenceInput(np.zeros(1))


def _msd_mpc(formulation):
    n, m, T = 2, 1, 20
    mpc = ampc.MPC(
        n, m, ampc.Parameterization.linearInterp(T, 5), formulation=formulation
    )
    Ac = np.array([[0.0, 1.0], [-0.6, -0.1]])
    mpc.setModelContinuous2Discrete(Ac, np.array([0.0, 0.2]), np.zeros(n), 0.1)
    mpc.setInputLimits(np.zeros(m), 3.0 * np.ones(m))
    mpc.setReferenceState(np.array([1.0, 0.0]))
    assert mpc.initializeSolver()
    return mpc


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_solve_in_threads_matches_sequential_solve(formulation):
    # solve() releases the GIL, so independent MPC objects can solve in parallel
    from concurrent.futures import ThreadPoolExecutor

    x0s = [np.array([0.1 * i, -0.05 * i]) for i in range(8)]

    def solve(x0):
        mpc = _msd_mpc(formulation)
        assert mpc.solve(x0) == ampc.SolveStatus.Success
        return mpc.getInputTrajectory()

    expected = [solve(x0) for x0 in x0s]
    with ThreadPoolExecutor(max_workers=4) as pool:
        got = list(pool.map(solve, x0s))
    for u_got, u_expected in zip(got, expected):
        np.testing.assert_array_equal(u_got, u_expected)

    # exceptions still propagate with the GIL released during the call
    with pytest.raises(ValueError, match="x0"):
        _msd_mpc(formulation).solve(np.zeros(3))


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_model_offset_setters(formulation):
    n, m = 2, 1
    Ac = np.array([[0.0, 1.0], [-0.6, -0.1]])
    Bc = np.array([0.0, 0.2])
    x, u = np.array([0.5, -0.2]), np.array([1.5])

    mpc = ampc.MPC(
        n, m, ampc.Parameterization.linearInterp(20, 5), formulation=formulation
    )
    with pytest.raises(RuntimeError, match="Model must be set"):
        mpc.setModelOffsetDiscrete(wd=np.zeros(n))

    mpc.setModelContinuous2Discrete(Ac, Bc, np.zeros(n), 0.1)
    wc = np.array([0.3, -0.4])
    mpc.setModelOffsetContinuous2Discrete(wc=wc)
    Ad, Bd, wd = ampc.Discretizer(n, m).discretize(Ac, Bc, wc, 0.1)
    np.testing.assert_allclose(
        mpc.propagateModel(x, u), Ad @ x + Bd @ u + wd, atol=1e-15
    )

    mpc.setModelOffsetDiscrete(wd=np.array([0.01, 0.02]))
    np.testing.assert_allclose(
        mpc.propagateModel(x, u), Ad @ x + Bd @ u + [0.01, 0.02], atol=1e-15
    )

    mpc.setModelDiscrete(Ad, Bd, wd)
    with pytest.raises(RuntimeError, match="setModelContinuous2Discrete"):
        mpc.setModelOffsetContinuous2Discrete(wc)


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_input_rate_cost(formulation):
    n, m, T = 2, 1, 20
    param = ampc.Parameterization.bspline(T, 2, 8)

    def solve(rate_weight):
        mpc = ampc.MPC(
            n,
            m,
            param,
            ampc.Options(input_rate_cost=ampc.InputRateCostMode.Trajectory),
            formulation=formulation,
        )
        mpc.setModelContinuous2Discrete(
            np.array([[0.0, 1.0], [-0.6, -0.1]]), np.array([0.0, 0.2]), np.zeros(n), 0.1
        )
        mpc.setInputLimits(u_min=-np.ones(m), u_max=np.ones(m))
        mpc.setReferenceState(np.array([1.0, 0.0]))
        mpc.setInputRateWeights(R_rate_diag=np.full(m, rate_weight))
        np.testing.assert_array_equal(mpc.getInputRateWeights(), [rate_weight])
        assert mpc.initializeSolver()
        assert mpc.solve(np.zeros(n)) == ampc.SolveStatus.Success
        # the previous input follows the solves without slew_initial_input
        np.testing.assert_array_equal(mpc.getPreviousInput(), mpc.getNextInput())
        assert "R_rate=" in repr(mpc)
        return mpc.getInputTrajectory()

    def variation(u):
        return np.abs(np.diff(np.concatenate(([0.0], u[:, 0])))).sum()

    assert variation(solve(100.0)) < 0.5 * variation(solve(0.01))

    with pytest.raises(RuntimeError, match="not enabled"):
        ampc.MPC(n, m, param, formulation=formulation).setInputRateWeights(np.ones(m))


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_partial_and_soft_state_bounds(formulation):
    param = ampc.Parameterization.bspline(20, 2, 8)
    settings = ampc.OSQPSettings()
    settings.polishing = True
    settings.max_iter = 20000

    def build(opts, x0):
        mpc = ampc.MPC(2, 1, param, opts, formulation=formulation)
        mpc.setModelContinuous2Discrete(
            np.array([[0.0, 1.0], [-0.6, -0.1]]), np.array([0.0, 0.2]), np.zeros(2), 0.1
        )
        mpc.setStateWeights(np.array([1.0, 0.1]))
        mpc.setReferenceState(np.array([1.0, 0.0]))
        mpc.setInputLimits(u_min=np.array([-3.0]), u_max=np.array([3.0]))
        mpc.setStateLimits(x_min=np.array([-0.5]), x_max=np.array([0.5]))
        if opts.state_bounds == ampc.StateBoundMode.Soft:
            mpc.setStateBoundPenalties(l1=np.array([10.0]), l2=np.array([100.0]))
        assert mpc.initializeSolver(settings)
        return mpc, mpc.solve(x0)

    opts = ampc.Options(state_bounds=ampc.StateBoundMode.Hard, bounded_states=[0])
    assert opts.bounded_states == [0]
    assert "bounded_states=[0]" in repr(opts)
    hard, status = build(opts, np.zeros(2))
    assert status == ampc.SolveStatus.Success
    assert hard.getBoundedStates() == [0]
    x_traj = hard.getPredictedStateTrajectory()
    assert x_traj[:, 0].max() == pytest.approx(0.5, abs=1e-7)

    soft_opts = ampc.Options(state_bounds=ampc.StateBoundMode.Soft, bounded_states=[0])
    soft, status = build(soft_opts, np.zeros(2))
    assert status == ampc.SolveStatus.Success
    np.testing.assert_allclose(
        soft.getInputControlPoints(), hard.getInputControlPoints(), atol=1e-7
    )
    np.testing.assert_array_equal(soft.getStateBoundL2Penalties(), [100.0])

    # starting past the limit: infeasible when hard, solvable when soft
    infeasible, status = build(opts, np.array([0.9, 0.0]))
    assert status == ampc.SolveStatus.PrimalInfeasible
    assert np.isnan(infeasible.getNextInput()).all()
    assert np.isnan(infeasible.getPredictedStateTrajectory()).all()
    assert np.isnan(infeasible.getSolveInfo().objective)
    _, status = build(soft_opts, np.array([0.9, 0.0]))
    assert status == ampc.SolveStatus.Success

    with pytest.raises(ValueError, match="strictly increasing"):
        ampc.MPC(
            2,
            1,
            param,
            ampc.Options(state_bounds=ampc.StateBoundMode.Hard, bounded_states=[1, 0]),
            formulation=formulation,
        )


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_general_and_terminal_constraints(formulation):
    param = ampc.Parameterization.bspline(20, 2, 8)
    T = param.horizon_steps
    settings = ampc.OSQPSettings()
    settings.polishing = True
    settings.max_iter = 20000

    opts = ampc.Options(num_general_constraints_hard=1, num_terminal_constraints_hard=1)
    assert opts.num_general_constraints_hard == 1
    assert "num_general_constraints_hard=1, num_terminal_constraints_hard=1" in repr(
        opts
    )
    mpc = ampc.MPC(2, 1, param, opts, formulation=formulation)
    mpc.setModelContinuous2Discrete(
        np.array([[0.0, 1.0], [-0.6, -0.1]]), np.array([0.0, 0.2]), np.zeros(2), 0.1
    )
    mpc.setStateWeights(np.array([1.0, 0.1]))
    mpc.setReferenceState(np.array([1.0, 0.0]))
    mpc.setInputLimits(u_min=np.array([-3.0]), u_max=np.array([3.0]))
    # x_k + u_k <= 3 at every step, x_T <= 0.8 at the end
    Hx, Hu = np.array([[1.0, 0.0]]), np.array([[1.0]])
    mpc.setGeneralConstraintsHard(
        Hx=Hx, Hu=Hu, h_min=np.array([-np.inf]), h_max=np.array([3.0])
    )
    mpc.setTerminalConstraintsHard(
        Hf=np.array([[1.0, 0.0]]), hf_min=np.array([-np.inf]), hf_max=np.array([0.8])
    )
    assert mpc.initializeSolver(settings)
    x0 = np.zeros(2)
    assert mpc.solve(x0) == ampc.SolveStatus.Success

    x = mpc.getPredictedStateTrajectory()
    assert x.shape == (T, 2)
    u = mpc.getInputTrajectory()[:, 0]
    g = np.concatenate([[x0[0] + u[0]], x[:-1, 0] + u[1:]])
    assert g.max() <= 3.0 + 1e-7
    assert x[-1, 0] <= 0.8 + 1e-7

    np.testing.assert_array_equal(mpc.getGeneralConstraintStateMatrixHard(), Hx)
    np.testing.assert_array_equal(mpc.getGeneralConstraintInputMatrixHard(), Hu)
    np.testing.assert_array_equal(mpc.getGeneralConstraintMaxHard(), [3.0])
    np.testing.assert_array_equal(mpc.getTerminalConstraintMaxHard(), [0.8])
    assert "Hx_hard=[[1, 0]]" in repr(mpc)

    with pytest.raises(ValueError, match="cannot be greater"):
        mpc.setGeneralConstraintsHard(Hx, Hu, np.array([1.0]), np.array([0.0]))
    with pytest.raises(RuntimeError, match="not enabled"):
        ampc.MPC(2, 1, param, formulation=formulation).setGeneralConstraintsHard(
            Hx, Hu, np.zeros(1), np.ones(1)
        )
    with pytest.raises(RuntimeError, match="not enabled"):
        ampc.MPC(2, 1, param, formulation=formulation).getTerminalConstraintMatrixHard()
    with pytest.raises(ValueError, match="non-negative"):
        ampc.MPC(
            2,
            1,
            param,
            ampc.Options(num_general_constraints_hard=-1),
            formulation=formulation,
        )


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_soft_general_and_terminal_constraints(formulation):
    param = ampc.Parameterization.bspline(20, 2, 8)

    def build(opts, x0):
        mpc = ampc.MPC(2, 1, param, opts, formulation=formulation)
        mpc.setModelContinuous2Discrete(
            np.array([[0.0, 1.0], [-0.6, -0.1]]),
            np.array([0.0, 0.2]),
            np.zeros(2),
            0.1,
        )
        mpc.setStateWeights(np.array([1.0, 0.1]))
        mpc.setReferenceState(np.array([1.0, 0.0]))
        mpc.setInputLimits(u_min=np.array([-3.0]), u_max=np.array([3.0]))
        # |position| <= 0.5 at every step, final position <= -1 (unreachable)
        soft_general = opts.num_general_constraints_soft > 0
        soft_terminal = opts.num_terminal_constraints_soft > 0
        set_general = (
            mpc.setGeneralConstraintsSoft
            if soft_general
            else mpc.setGeneralConstraintsHard
        )
        set_terminal = (
            mpc.setTerminalConstraintsSoft
            if soft_terminal
            else mpc.setTerminalConstraintsHard
        )
        set_general(
            Hx=np.array([[1.0, 0.0]]),
            Hu=np.zeros((1, 1)),
            h_min=np.array([-0.5]),
            h_max=np.array([0.5]),
        )
        set_terminal(
            Hf=np.array([[1.0, 0.0]]),
            hf_min=np.array([-np.inf]),
            hf_max=np.array([-1.0]),
        )
        if soft_general:
            mpc.setGeneralConstraintPenalties(l1=np.array([10.0]), l2=np.array([100.0]))
        if soft_terminal:
            mpc.setTerminalConstraintPenalties(
                l1=np.array([10.0]), l2=np.array([100.0])
            )
        assert mpc.initializeSolver()
        return mpc, mpc.solve(x0)

    x0 = np.array([0.9, 0.0])
    hard_opts = ampc.Options(
        num_general_constraints_hard=1, num_terminal_constraints_hard=1
    )
    _, status = build(hard_opts, x0)
    assert status == ampc.SolveStatus.PrimalInfeasible

    soft_opts = ampc.Options(
        num_general_constraints_soft=1,
        num_terminal_constraints_soft=1,
    )
    soft, status = build(soft_opts, x0)
    assert status == ampc.SolveStatus.Success
    np.testing.assert_array_equal(soft.getGeneralConstraintL2Penalties(), [100.0])
    np.testing.assert_array_equal(soft.getTerminalConstraintL1Penalties(), [10.0])
    names = [b.name for b in soft.getQPVariableBlocks()]
    assert names[-2:] == ["general_slacks", "terminal_slacks"]
    assert "h_soft_l1=[10]" in repr(soft)

    with pytest.raises(RuntimeError, match="not enabled"):
        build(hard_opts, x0)[0].setGeneralConstraintPenalties(np.ones(1), np.ones(1))
    with pytest.raises(ValueError, match="must be non-negative"):
        ampc.MPC(2, 1, param, ampc.Options(num_terminal_constraints_soft=-1))


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_qp_blocks(formulation):
    mpc = _msd_mpc(formulation)
    sparse = formulation == ampc.Formulation.Sparse

    variables = mpc.getQPVariableBlocks()
    assert [b.name for b in variables] == ["control_points"] + (
        ["states"] if sparse else []
    )
    assert (variables[0].offset, variables[0].size) == (0, 5)
    assert repr(variables[0]) == "QPBlock(name='control_points', offset=0, size=5)"
    assert sum(b.size for b in variables) == mpc.getNumQPVariables()

    rows = mpc.getQPConstraintBlocks()
    assert [b.name for b in rows] == (["dynamics"] if sparse else []) + ["input_bounds"]
    assert sum(b.size for b in rows) == mpc.getNumQPConstraints()


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_get_and_assemble_qp(formulation):
    scipy_sparse = pytest.importorskip("scipy.sparse")
    mpc = _msd_mpc(formulation)
    x0 = np.array([0.2, 0.0])
    assert mpc.solve(x0) == ampc.SolveStatus.Success

    qp = mpc.getQP()
    nv, nr = mpc.getNumQPVariables(), mpc.getNumQPConstraints()
    for M in (qp.P, qp.A):
        assert scipy_sparse.issparse(M) and M.format == "csc"
    assert qp.P.shape == (nv, nv) and qp.A.shape == (nr, nv)
    assert qp.q.shape == (nv,) and qp.l.shape == (nr,) and qp.u.shape == (nr,)
    assert abs(qp.P - qp.P.T).max() == 0.0

    # the solution, in the order of the variable blocks, gives the solver's
    # objective and satisfies the constraints
    z = np.empty(nv)
    for b in mpc.getQPVariableBlocks():
        if b.name == "control_points":
            z[b.offset : b.offset + b.size] = mpc.getInputControlPoints().ravel()
        else:
            z[b.offset : b.offset + b.size] = mpc.getPredictedStateTrajectory().ravel()
    objective = 0.5 * z @ (qp.P @ z) + qp.q @ z
    assert objective == pytest.approx(mpc.getSolveInfo().objective, rel=1e-9, abs=1e-12)
    Az = qp.A @ z
    assert np.all(Az >= qp.l - 1e-5) and np.all(Az <= qp.u + 1e-5)

    # assembleQP() fills the given object with the same QP for the same x0
    out = ampc.QuadraticProgram()
    mpc.assembleQP(x0, out)
    assert abs(out.P - qp.P).max() == 0.0 and abs(out.A - qp.A).max() == 0.0
    for a, b in ((out.q, qp.q), (out.l, qp.l), (out.u, qp.u)):
        np.testing.assert_array_equal(a, b)


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_dual_solution_and_residuals(formulation):
    pytest.importorskip("scipy.sparse")
    mpc = _msd_mpc(formulation)
    nr = mpc.getNumQPConstraints()
    with pytest.raises(ValueError):
        mpc.getDualSolution(np.empty(nr + 1))
    assert mpc.solve(np.zeros(2)) == ampc.SolveStatus.Success

    y = mpc.getDualSolution()
    assert y.shape == (nr,)
    assert np.max(np.abs(y)) > 1e-3  # the input starts at its upper limit
    y_buf = np.empty(nr)
    assert mpc.getDualSolution(y_buf) is not None
    np.testing.assert_array_equal(y_buf, y)

    # OSQP's dual residual is the max norm of P z + q + A^T y
    qp = mpc.getQP()
    z = np.empty(mpc.getNumQPVariables())
    for b in mpc.getQPVariableBlocks():
        if b.name == "control_points":
            z[b.offset : b.offset + b.size] = mpc.getInputControlPoints().ravel()
        else:
            z[b.offset : b.offset + b.size] = mpc.getPredictedStateTrajectory().ravel()
    stationarity = np.max(np.abs(qp.P @ z + qp.q + qp.A.T @ y))
    info = mpc.getSolveInfo()
    assert stationarity == pytest.approx(info.dual_residual, rel=1e-6, abs=1e-9)
    assert 0.0 <= info.primal_residual < 1e-3


def test_dual_solution_requires_initialized_solver():
    mpc = ampc.MPC(2, 1, ampc.Parameterization.linearInterp(10, 4))
    with pytest.raises(RuntimeError, match="Solver must be initialized"):
        mpc.getDualSolution()


def test_assemble_qp_requires_setup():
    mpc = ampc.MPC(2, 1, ampc.Parameterization.linearInterp(10, 4))
    with pytest.raises(
        RuntimeError, match="Model must be set before assembling the QP"
    ):
        mpc.assembleQP(np.zeros(2), ampc.QuadraticProgram())


def test_mpc_formulation_argument():
    Sparse, Condensed = ampc.Formulation.Sparse, ampc.Formulation.Condensed
    param = ampc.Parameterization.linearInterp(10, 4)
    opts = ampc.Options(input_cost=ampc.InputCostMode.ControlPoints)
    cases = [
        (ampc.MPC(2, 1, param), Condensed, ampc.InputCostMode.Off, 4),
        (ampc.MPC(2, 1, param, opts), Condensed, ampc.InputCostMode.ControlPoints, 4),
        (
            ampc.MPC(2, 1, param, opts, formulation=Sparse),
            Sparse,
            ampc.InputCostMode.ControlPoints,
            4,
        ),
        (ampc.MPC(2, 1, param, formulation=Sparse), Sparse, ampc.InputCostMode.Off, 4),
        (
            ampc.MPC(state_dim=2, input_dim=1, horizon_steps=10),
            Condensed,
            ampc.InputCostMode.Off,
            10,
        ),
        (
            ampc.MPC(2, 1, 10, opts=opts, formulation=Sparse),
            Sparse,
            ampc.InputCostMode.ControlPoints,
            10,
        ),
    ]
    for mpc, formulation, input_cost, nc in cases:
        assert mpc.getFormulation() == formulation
        assert mpc.getOptions().input_cost == input_cost
        assert mpc.num_control_points == nc
        names = [b.name for b in mpc.getQPVariableBlocks()]
        assert ("states" in names) == (formulation == Sparse)
        assert str(mpc).startswith(f"MPC:\n  formulation = {formulation.name}\n")
        assert repr(mpc).startswith(f"MPC(formulation={formulation.name}, ")

    # the formulation is keyword-only, so it can not be taken for the options
    with pytest.raises(TypeError):
        ampc.MPC(2, 1, param, opts, Sparse)


def test_mpc_logger_records_formulation(tmp_path):
    param = ampc.Parameterization.linearInterp(5, 2)
    for formulation in (ampc.Formulation.Condensed, ampc.Formulation.Sparse):
        mpc = ampc.MPC(2, 1, param, formulation=formulation)
        logger = ampc.MPCLogger(mpc, tmp_path / formulation.name, 0.1)
        logger.finalize()
        params = (tmp_path / formulation.name / "log_params.yaml").read_text()
        assert f"formulation: {formulation.name.lower()}\n" in params


def _input_bound_rows(mpc):
    return next(b.size for b in mpc.getQPConstraintBlocks() if b.name == "input_bounds")


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_refined_input_bounds(formulation):
    n, m, T, nc, deg = 2, 1, 60, 6, 2
    param = ampc.Parameterization.bspline(T, deg, nc)
    rows = {}
    for mode in ampc.InputBoundMode:
        opts = ampc.Options(input_bounds=mode, min_refined_intervals=12)
        mpc = ampc.MPC(n, m, param, opts, formulation=formulation)
        Ac = np.array([[0.0, 1.0], [-0.6, -0.1]])
        mpc.setModelContinuous2Discrete(Ac, np.array([0.0, 0.2]), np.zeros(n), 0.1)
        mpc.setInputLimits(np.zeros(m), np.full(m, 3.0))
        mpc.setStateWeights(np.array([1.0, 0.1]))
        mpc.setReferenceState(np.array([1.0, 0.0]))
        assert mpc.initializeSolver()
        assert mpc.solve(np.zeros(n)) == ampc.SolveStatus.Success
        u = np.zeros(m * T)
        mpc.getInputTrajectory(u)
        assert u.min() >= -1e-4 and u.max() <= 3.0 + 1e-4
        rows[mode] = _input_bound_rows(mpc)

    # 4 intervals of 14.75 samples, each split into 3: 12 + degree rows
    assert rows[ampc.InputBoundMode.ControlPoints] == nc
    assert rows[ampc.InputBoundMode.Refined] == 12 + deg
    assert rows[ampc.InputBoundMode.Trajectory] == T


def test_min_refined_intervals_must_not_be_negative():
    param = ampc.Parameterization.bspline(20, 2, 5)
    opts = ampc.Options(
        input_bounds=ampc.InputBoundMode.Refined, min_refined_intervals=-1
    )
    with pytest.raises(ValueError, match="min_refined_intervals must not be negative"):
        ampc.MPC(2, 1, param, opts)


def _slew_mpc(param, mode, formulation, slew):
    n, m = 2, 1
    opts = ampc.Options(input_cost=ampc.InputCostMode.Trajectory, slew_bounds=mode)
    mpc = ampc.MPC(n, m, param, opts, formulation=formulation)
    Ac = np.array([[0.0, 1.0], [-0.6, -0.1]])
    mpc.setModelContinuous2Discrete(Ac, np.array([0.0, 0.2]), np.zeros(n), 0.1)
    mpc.setInputLimits(np.full(m, -10.0), np.full(m, 10.0))
    mpc.setStateWeights(np.array([1.0, 0.1]))
    mpc.setReferenceState(np.array([1.0, 0.0]))
    mpc.setInputWeights(np.full(m, 1e-3))
    mpc.setReferenceInput(np.full(m, 3.0))
    mpc.setSlewRate(slew_rate=np.full(m, slew))
    settings = ampc.OSQPSettings()
    settings.eps_abs = settings.eps_rel = 1e-9
    settings.polishing = True
    settings.max_iter = 1000000
    assert mpc.initializeSolver(settings)
    return mpc


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_slew_bounds_limit_every_sampled_change(formulation):
    T, slew = 30, 0.1
    cubic = ampc.Parameterization.bspline(T, 3, 8)
    basis = np.zeros((T, cubic.num_control_points))
    for k in range(T):
        start = cubic.band_start[k]
        basis[k, start : start + cubic.band_width] = cubic.band_weights[:, k]
    params = [
        ampc.Parameterization.bspline(T, 2, 7),
        ampc.Parameterization.fromBasis(T, basis),
    ]
    for param in params:
        modes = [ampc.SlewBoundMode.Trajectory]
        if param.type == ampc.Parameterization.Type.BSpline:
            modes.append(ampc.SlewBoundMode.ControlPoints)
        for mode in modes:
            mpc = _slew_mpc(param, mode, formulation, slew)
            assert mpc.solve(np.zeros(2)) == ampc.SolveStatus.Success
            du = np.abs(np.diff(mpc.getInputTrajectory()[:, 0]))
            assert du.max() <= slew + 1e-6
            if mode == ampc.SlewBoundMode.Trajectory:
                np.testing.assert_allclose(du.max(), slew, atol=1e-5)
            names = [b.name for b in mpc.getQPConstraintBlocks()]
            assert "slew_bounds" in names

            # a limit change only updates the bounds
            mpc.setSlewRate(slew_rate=np.array([0.05]))
            assert mpc.solve(np.zeros(2)) == ampc.SolveStatus.Success
            du = np.abs(np.diff(mpc.getInputTrajectory()[:, 0]))
            assert du.max() <= 0.05 + 1e-6


def test_slew_bounds_requires_mode_for_set_slew_rate():
    mpc = ampc.MPC(2, 1, ampc.Parameterization.linearInterp(10, 4))
    with pytest.raises(RuntimeError, match="Slew rate is not enabled"):
        mpc.setSlewRate(slew_rate=np.array([0.5]))


def test_solve_dare_matches_scipy():
    scipy_linalg = pytest.importorskip("scipy.linalg")
    Ad, Bd, _ = ampc.Discretizer(2, 1).discretize(
        Ac=np.array([[0.0, 1.0], [-0.6, -0.1]]),
        Bc=np.array([0.0, 0.2]),
        wc=np.zeros(2),
        dt=0.1,
    )
    Q, R = np.diag([1.0, 0.1]), np.array([[0.01]])
    P = ampc.solveDARE(A=Ad, B=Bd, Q=Q, R=R)
    np.testing.assert_allclose(
        P, scipy_linalg.solve_discrete_are(Ad, Bd, Q, R), rtol=1e-9
    )
    with pytest.raises(ValueError, match="stabilizing"):
        ampc.solveDARE(np.diag([1.5, 0.5]), np.array([[0.0], [1.0]]), Q, R)


def _cost_model(mpc):
    mpc.setModelDiscrete(
        np.array([[0.9, 0.1], [-0.2, 0.8]]), np.array([[0.1], [0.05]]), np.zeros(2)
    )
    mpc.setInputLimits(u_min=np.array([-5.0]), u_max=np.array([5.0]))


@pytest.mark.parametrize("formulation", list(ampc.Formulation))
def test_output_cost_with_identity_outputs_matches_state_cost(formulation):
    param = ampc.Parameterization.bspline(12, 2, 5)
    T = param.horizon_steps
    x_ref = np.linspace(-1.0, 1.0, 2 * T).reshape(T, 2)
    Q = np.array([1.0, 2.0])
    states = ampc.MPC(2, 1, param, formulation=formulation)
    outputs = ampc.MPC(
        2,
        1,
        param,
        ampc.Options(state_output_cost=ampc.StateOutputCostMode.Outputs, num_outputs=2),
        formulation=formulation,
    )
    for mpc in (states, outputs):
        _cost_model(mpc)
    states.setReferenceStateTrajectory(x_ref)
    states.setStateWeights(Q, Q)
    # Q_f = 0 without tracked states: W_f = W weights y_T = x_T instead
    outputs.setOutputMatrices(np.eye(2))
    outputs.setOutputWeights(Q)
    np.testing.assert_array_equal(outputs.getOutputWeightsTerminal(), Q)
    # y_ref,k = x_ref,k for k >= 1; y_ref,0 only enters a constant
    y_ref = np.zeros((T + 1, 2))
    y_ref[1:] = x_ref
    outputs.setReferenceOutputTrajectory(y_ref)
    np.testing.assert_array_equal(outputs.getReferenceOutputTrajectory(), y_ref)
    x0 = np.array([0.3, -0.1])
    a, b = ampc.QuadraticProgram(), ampc.QuadraticProgram()
    for mpc, qp in ((states, a), (outputs, b)):
        assert mpc.initializeSolver()
        assert mpc.prepare() == ampc.SolveStatus.Success
        mpc.assembleQP(x0, qp)
    # getQPCostMatrix() is dense, so this runs without scipy (qp.P needs it)
    np.testing.assert_allclose(
        states.getQPCostMatrix(), outputs.getQPCostMatrix(), atol=1e-10
    )
    np.testing.assert_allclose(a.q, b.q, atol=1e-10)


def test_linear_and_output_cost_interface():
    param = ampc.Parameterization.bspline(12, 2, 5)
    T = param.horizon_steps
    mpc = ampc.MPC(
        2,
        1,
        param,
        ampc.Options(
            state_output_cost=ampc.StateOutputCostMode.StatesAndOutputs,
            num_outputs=1,
            use_output_feedthrough=True,
            use_linear_cost=True,
        ),
    )
    _cost_model(mpc)
    mpc.setLinearCostState(np.array([1.0, -1.0]))
    mpc.setLinearCostInputTrajectory(np.arange(T, dtype=float))
    assert mpc.getLinearCostStateTrajectory().shape == (T, 2)
    np.testing.assert_array_equal(
        mpc.getLinearCostInputTrajectory()[:, 0], np.arange(T, dtype=float)
    )
    mpc.setOutputMatrices(C=np.array([[1.0, 0.0]]), D=np.array([[0.5]]))
    np.testing.assert_array_equal(mpc.getOutputInputMatrix(), [[0.5]])
    np.testing.assert_array_equal(mpc.getOutputWeights(), [1.0])
    mpc.setReferenceOutput(np.array([0.2]))
    assert "C=[[1, 0]], D=[[0.5]], W=[1], Wf=[1]" in repr(mpc)
    mpc.setOutputWeightsTerminal(np.array([0.0]))
    np.testing.assert_array_equal(mpc.getOutputWeightsTerminal(), [0.0])
    y_ref = np.full((T + 1, 1), 0.2)
    y_ref[-1, 0] = 0.7
    mpc.setReferenceOutputTrajectory(y_ref)
    assert mpc.getReferenceOutputTrajectory().shape == (T + 1, 1)
    assert mpc.getReferenceOutputTrajectory()[-1, 0] == 0.7
    mpc.setReferenceStateTerminal(np.array([1.0, 2.0]))
    np.testing.assert_array_equal(mpc.getReferenceStateTrajectory()[-1], [1.0, 2.0])
    assert mpc.initializeSolver()
    assert mpc.solve(np.zeros(2)) == ampc.SolveStatus.Success
    with pytest.raises(ValueError):
        mpc.setOutputWeights(np.array([-1.0]))
    plain = ampc.MPC(2, 1, param)
    with pytest.raises(RuntimeError, match="not enabled"):
        plain.setLinearCostState(np.zeros(2))
    with pytest.raises(RuntimeError, match="outputs are not tracked"):
        plain.setOutputMatrices(np.zeros((1, 2)))
    states = ampc.MPC(
        2,
        1,
        param,
        ampc.Options(
            state_output_cost=ampc.StateOutputCostMode.StatesAndOutputs,
            num_outputs=1,
        ),
    )
    with pytest.raises(RuntimeError, match="use_output_feedthrough is false"):
        states.setOutputMatrices(np.zeros((1, 2)), np.zeros((1, 1)))
    with pytest.raises(RuntimeError, match="use_output_feedthrough is false"):
        states.getOutputInputMatrix()
    with pytest.raises(ValueError, match="num_outputs"):
        ampc.MPC(2, 1, param, ampc.Options(num_outputs=1))
    with pytest.raises(ValueError, match="use_output_feedthrough"):
        ampc.MPC(2, 1, param, ampc.Options(use_output_feedthrough=True))
    off = ampc.MPC(
        2, 1, param, ampc.Options(state_output_cost=ampc.StateOutputCostMode.Off)
    )
    with pytest.raises(RuntimeError, match="states are not tracked"):
        off.setStateWeights(np.ones(2))


def test_linear_cost_interface():
    param = ampc.Parameterization.bspline(12, 2, 5)
    T = param.horizon_steps
    mpc = ampc.MPC(2, 1, param, ampc.Options(use_linear_cost=True))
    mpc.setModelDiscrete(
        np.array([[0.9, 0.1], [-0.2, 0.8]]), np.array([[0.1], [0.05]]), np.zeros(2)
    )
    mpc.setInputLimits(u_min=np.array([-5.0]), u_max=np.array([5.0]))
    mpc.setLinearCostState(np.array([1.0, -1.0]))
    mpc.setLinearCostInputTrajectory(np.arange(T, dtype=float))
    assert mpc.getLinearCostStateTrajectory().shape == (T, 2)
    np.testing.assert_array_equal(
        mpc.getLinearCostInputTrajectory()[:, 0], np.arange(T, dtype=float)
    )
    assert mpc.initializeSolver()
    assert mpc.solve(np.zeros(2)) == ampc.SolveStatus.Success
    plain = ampc.MPC(2, 1, param)
    with pytest.raises(RuntimeError, match="not enabled"):
        plain.setLinearCostState(np.zeros(2))
