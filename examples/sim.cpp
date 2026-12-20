#include <Eigen/Core>
#include <chrono>
#include <filesystem>
#include <iostream>

#include "affine_mpc/affine_mpc.hpp"

namespace ampc = affine_mpc;
namespace fs = std::filesystem;


int main()
{
  const auto savedir{fs::temp_directory_path() / "ampc_example"};

  const int n{2}, m{1}, T{10}, nc{3};
  const auto param{ampc::Parameterization::linearInterp(T, nc)};
  const ampc::Options opts{
      .input_cost = ampc::InputCostMode::ControlPoints,
      .slew_bounds = ampc::SlewBoundMode::ControlPoints,
  };
  ampc::MPC msd_mpc{n, m, param, opts, ampc::Formulation::Condensed};

  Eigen::Matrix2d A{{0, 1}, {-0.6, -0.1}};
  Eigen::Vector2d B{0, 0.2}, w{0, 0};
  double ts{0.1};
  msd_mpc.setModelContinuous2Discrete(A, B, w, ts);

  // the input may change by at most 0.25 N per step (2.5 N/s)
  Eigen::Vector<double, m> u_min{0}, u_max{3}, slew{0.25};
  msd_mpc.setInputLimits(u_min, u_max);
  msd_mpc.setSlewRate(slew);

  Eigen::Vector<double, n> Q_diag{1, 0.1};
  Eigen::Vector<double, m> R_diag{1e-5};
  msd_mpc.setStateWeights(Q_diag);
  msd_mpc.setInputWeights(R_diag);

  Eigen::Vector2d x_ref{1, 0};
  Eigen::Vector<double, m> u_ref{3.0}; // 3N force holds mass at 1m
  msd_mpc.setReferenceState(x_ref);
  msd_mpc.setReferenceInput(u_ref);

  if (!msd_mpc.initializeSolver()) {
    std::cerr << "Failed to initialize solver\n";
    return 1;
  }

  const int pred_stride{1}; // 1 logs every step of each solve horizon
  ampc::MPCLogger logger{&msd_mpc, savedir, ts, pred_stride};
  logger.addMetadata("example_name", "mass_spring_damper");

  Eigen::Vector2d xk{0, 0};
  Eigen::Matrix<double, m, 1> uk;

  double tf{10};
  affine_mpc::SolveStatus status;
  for (double t{0}; t < tf; t += ts) {
    // The logger records the solve() timing from SolveInfo automatically.
    // loop_time is for timing your own loop, e.g. on hardware.
    const auto start{std::chrono::steady_clock::now()};
    status = msd_mpc.solve(xk);

    if (status != ampc::SolveStatus::Success)
      std::cout << "Solver status: " << status << std::endl;

    msd_mpc.getNextInput(uk);
    const std::chrono::duration<double> loop_time{
        std::chrono::steady_clock::now() - start};
    logger.logStep(t, xk, loop_time.count());

    msd_mpc.propagateModel(xk, uk, xk);
  }

  std::cout << "Log file written to " << savedir / "log.npz" << std::endl;

  return 0;
}
