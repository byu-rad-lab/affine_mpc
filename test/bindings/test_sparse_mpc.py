import numpy as np
import pytest

import affine_mpc as ampc


def verify_same_data(a, b):
    # modify in place
    a += 1
    assert np.all(a == b)


def test_bspline_mpc_interface():
    try:
        n, m, T, nc, deg = 2, 1, 10, 5, 2

        mpc = ampc.MPC(
            state_dim=n,
            input_dim=m,
            horizon_steps=T,
            formulation=ampc.Formulation.Sparse,
        )
        mpc = ampc.MPC(
            state_dim=n,
            input_dim=m,
            horizon_steps=T,
            opts=ampc.Options(),
            formulation=ampc.Formulation.Sparse,
        )

        mpc = ampc.MPC(
            state_dim=n,
            input_dim=m,
            param=ampc.Parameterization.bspline(
                horizon_steps=T, degree=deg, num_control_points=nc
            ),
            opts=ampc.Options(
                input_cost=ampc.InputCostMode.ControlPoints,
                slew_initial_input=True,
                slew_bounds=ampc.SlewBoundMode.ControlPoints,
                state_bounds=ampc.StateBoundMode.Hard,
            ),
            formulation=ampc.Formulation.Sparse,
        )

        mpc.setModelDiscrete(Ad=np.eye(n), Bd=np.ones(n), wd=np.zeros(n))
        mpc.setModelContinuous2Discrete(
            Ac=np.eye(n), Bc=np.ones(n), wc=np.zeros(n), dt=0.1
        )
        _ = mpc.propagateModel(x=np.zeros(n), u=np.ones(m))

        mpc.setInputLimits(u_min=-np.ones(m), u_max=np.ones(m))
        mpc.setStateLimits(x_min=-np.ones(n), x_max=np.ones(n))
        mpc.setSlewRate(slew_rate=np.ones(m))
        mpc.setSlewRateInitial(u0_slew=np.ones(m))
        mpc.setPreviousInput(u_prev=np.zeros(m))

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
        mpc.setReferenceInputControlPoints(control_points=np.ones(m * nc))

        mpc.initializeSolver()
        mpc.initializeSolver(solver_settings=ampc.OSQPSettings())

        mpc.solve(x0=np.zeros(n))

        u = mpc.getNextInput()
        address = id(u)
        out = mpc.getNextInput(u0=u)
        assert address == id(u)
        # can't test address of out, it is a different reference to same data
        verify_same_data(out, u)

        u_ctrl_pts = mpc.getInputControlPoints()
        address = id(u_ctrl_pts)
        out = mpc.getInputControlPoints(control_points=u_ctrl_pts)
        assert address == id(u_ctrl_pts)
        verify_same_data(out, u_ctrl_pts)

        u_traj = mpc.getInputTrajectory()
        address = id(u_traj)
        out = mpc.getInputTrajectory(u_traj=u_traj)
        assert address == id(u_traj)
        verify_same_data(out, u_traj)

        x_traj = mpc.getPredictedStateTrajectory()
        address = id(x_traj)
        out = mpc.getPredictedStateTrajectory(x_traj=x_traj)
        assert address == id(x_traj)
        verify_same_data(out, x_traj)

        _ = mpc.state_dim
        _ = mpc.input_dim
        _ = mpc.horizon_steps
        _ = mpc.num_control_points

    except:
        assert False


if __name__ == "__main__":
    test_bspline_mpc_interface()
    print("All tests passed!")


@pytest.mark.parametrize(
    "model_sparsity", [ampc.ModelSparsity.InitialNonzeros, ampc.ModelSparsity.Full]
)
def test_is_within_sparsity_pattern(model_sparsity):
    n, m, T = 2, 1, 10
    mpc = ampc.MPC(
        state_dim=n, input_dim=m, horizon_steps=T, formulation=ampc.Formulation.Sparse
    )
    mpc.setModelDiscrete(Ad=0.9 * np.eye(n), Bd=np.array([0.0, 0.1]), wd=np.zeros(n))
    mpc.setInputLimits(u_min=-np.ones(m), u_max=np.ones(m))
    mpc.setReferenceState(x_step=np.ones(n))
    assert mpc.initializeSolver(model_sparsity=model_sparsity)
    assert mpc.getModelSparsity() == model_sparsity

    x0 = np.zeros(n)
    assert mpc.solve(x0) == ampc.SolveStatus.Success
    assert mpc.isWithinSparsityPattern()

    # off-diagonal Ad entries were zero at initialization: only Full tracks
    # them
    Ad = np.array([[1.0, 0.1], [-0.06, 0.99]])
    mpc.setModelDiscrete(Ad=Ad, Bd=np.array([0.0, 0.1]), wd=np.zeros(n))
    assert mpc.solve(x0) == ampc.SolveStatus.Success
    assert mpc.isWithinSparsityPattern() == (model_sparsity == ampc.ModelSparsity.Full)
