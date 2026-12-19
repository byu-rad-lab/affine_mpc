#ifndef AFFINE_MPC_MPC_HPP
#define AFFINE_MPC_MPC_HPP

/**
 * @file mpc.hpp
 * @brief Defines the MPC class and the Formulation enum.
 */

#include <Eigen/Core>
#include <iosfwd>
#include <memory>
#include <vector>

#include "affine_mpc/daqp_settings.hpp"
#include "affine_mpc/detail/mpc_data.hpp"
#include "affine_mpc/detail/qp.hpp"
#include "affine_mpc/detail/vector_parameterization.hpp"
#include "affine_mpc/discretizer.hpp"
#include "affine_mpc/options.hpp"
#include "affine_mpc/osqp_solver.hpp"
#include "affine_mpc/parameterization.hpp"
#include "affine_mpc/qp_solver.hpp"
#include "affine_mpc/quadratic_program.hpp"
#include "affine_mpc/solve_status.hpp"

namespace affine_mpc {

namespace detail {
class QPBuilder;
} // namespace detail

/**
 * @brief How the QP represents the predicted states.
 *
 * Both formulations solve the same MPC problem and give the same solution (up
 * to the solver tolerance); they differ in the size and sparsity of the QP,
 * and so in solve time.
 */
enum class Formulation
{
  /// The states are eliminated with the model, so only the control points
  /// are QP variables: a small, dense QP. Preferred for shorter horizons and
  /// lower-dimensional problems, and the default.
  Condensed,
  /// The predicted states are QP variables too, and the model is a set of
  /// equality constraints: a larger, sparse QP. Preferred for longer horizons
  /// or larger state dimensions.
  Sparse,
};

/**
 * @class MPC
 * @brief Model predictive control of an affine model, solved as a QP (with
 *   OSQP by default).
 *
 * Optimizes the control points of an input trajectory parameterization
 * (B-splines, move-blocking, or a custom basis) subject to the costs and
 * constraints enabled in Options. The formulation (condensed or sparse)
 * chooses how the QP represents the predicted states; it is fixed at
 * construction and does not change the interface.
 *
 * Setters only validate and store their values and mark a change category
 * (model offset, model matrices, weights, references, limits, previous input,
 * constraint matrices). All QP work happens in solve(), or earlier in the
 * optional prepare(), once per changed category. Changes of the model
 * matrices, the weights, or the constraint matrices rebuild QP matrices and
 * make the solver refactor; the other categories only update vectors.
 *
 * Internally, the QP is built by one QP term per feature (cost or constraint
 * rows) on top of the formulation, which maps the costs and constraints on the
 * predicted states onto the QP variables.
 */
class MPC
{
public:
  /**
   * @brief Construct an MPC with an input parameterization, options, and
   *   formulation.
   * @param state_dim State vector dimension.
   * @param input_dim Input vector dimension.
   * @param param Input trajectory parameterization.
   * @param opts Optional MPC configuration features to enable.
   * @param formulation How the QP represents the predicted states.
   * @throws std::invalid_argument if a dimension is not positive or the
   *   options are invalid for the dimensions or the parameterization.
   */
  MPC(int state_dim,
      int input_dim,
      const Parameterization& param,
      const Options& opts = Options{},
      Formulation formulation = Formulation::Condensed);

  /**
   * @brief Construct an MPC with an input parameterization, the default
   *   options, and a formulation.
   * @param state_dim State vector dimension.
   * @param input_dim Input vector dimension.
   * @param param Input trajectory parameterization.
   * @param formulation How the QP represents the predicted states.
   */
  MPC(int state_dim,
      int input_dim,
      const Parameterization& param,
      Formulation formulation);

  /**
   * @brief Construct an MPC that optimizes every input of the horizon (no
   *   parameterization: move-blocking with one control point per step).
   * @param state_dim State vector dimension.
   * @param input_dim Input vector dimension.
   * @param horizon_steps Number of discrete time steps in the horizon.
   * @param opts Optional MPC configuration features to enable.
   * @param formulation How the QP represents the predicted states.
   */
  MPC(int state_dim,
      int input_dim,
      int horizon_steps,
      const Options& opts = Options{},
      Formulation formulation = Formulation::Condensed);

  /**
   * @brief Construct an MPC that optimizes every input of the horizon, with
   *   the default options and a formulation.
   * @param state_dim State vector dimension.
   * @param input_dim Input vector dimension.
   * @param horizon_steps Number of discrete time steps in the horizon.
   * @param formulation How the QP represents the predicted states.
   */
  MPC(int state_dim, int input_dim, int horizon_steps, Formulation formulation);

  virtual ~MPC();

  /**
   * @brief Initialize OSQP solver after configuring MPC setup. Calling this
   *   method after a successful initialization will simply return true without
   *   doing anything.
   *
   *   Prior to calling this function, you must have set the model and input
   *   limits. You must also provide parameters for all enabled options before
   *   calling this function. For example, if state saturation is enabled then
   *   `setStateLimits()` must be called beforehand.
   *
   *   Initialization fixes the solver's sparsity pattern; later updates only
   *   change the values of the entries it tracks. `model_sparsity` chooses the
   *   tracked entries of Ad, Bd, and the output matrices C, D: with the default
   *   ModelSparsity::InitialNonzeros, the entries nonzero in the model set at
   *   this call, so an entry that may become nonzero later must be nonzero
   *   now (set a representative model before this call and the actual model
   *   after it), and every later model must be zero outside them (a nonzero
   *   outside them is silently dropped; see isWithinSparsityPattern()). With
   *   ModelSparsity::Full, every entry, which costs more per solve when the
   *   model has structural zeros. The condensed formulation supports only
   *   ModelSparsity::InitialNonzeros for now.
   *
   *   After a successful initialization, a later call returns true and
   *   ignores its arguments, so pass the settings to the first call.
   * @param solver_settings OSQP solver settings (optional). Defaults to
   *   recommended settings.
   * @param model_sparsity Which entries of Ad, Bd, C, and D the solver
   *   tracks.
   * @return True if initialization succeeds, false otherwise.
   * @throws std::logic_error if a setter the solver or the options require
   *   has not been called.
   * @throws std::invalid_argument for ModelSparsity::Full with the condensed
   *   formulation.
   */
  [[nodiscard]] bool initializeSolver(
      const OSQPSettings& solver_settings =
          OSQPSolver::getRecommendedSettings(),
      ModelSparsity model_sparsity = ModelSparsity::InitialNonzeros);

  /**
   * @brief Initialize the solver with the recommended settings and the given
   *   model sparsity; see initializeSolver(const OSQPSettings&,
   *   ModelSparsity).
   */
  [[nodiscard]] bool initializeSolver(ModelSparsity model_sparsity);

  /**
   * @brief Initialize with DAQP, a dense active-set solver, instead of OSQP;
   *   see initializeSolver(const OSQPSettings&, ModelSparsity) for the setup
   *   this needs and what initialization fixes.
   *
   *   Equivalent to passing `std::make_unique<DAQPSolver>(solver_settings)`
   *   to initializeSolver(std::unique_ptr<QPSolver>, ModelSparsity). DAQP
   *   solves the condensed formulation only. Declared in every build; use
   *   hasDAQP() to check that the library was built with DAQP.
   * @param solver_settings DAQP solver settings.
   * @param model_sparsity Which entries of Ad, Bd, C, and D the solver
   *   tracks.
   * @return True if initialization succeeds, false otherwise.
   * @throws std::logic_error if the library was built without DAQP, or if a
   *   setter the solver or the options require has not been called.
   * @throws std::invalid_argument for the sparse formulation, or for
   *   ModelSparsity::Full.
   */
  [[nodiscard]] bool initializeSolver(
      const DAQPSettings& solver_settings,
      ModelSparsity model_sparsity = ModelSparsity::InitialNonzeros);

  /**
   * @brief Initialize with the given QP solver instead of OSQP; see
   *   initializeSolver(const OSQPSettings&, ModelSparsity) for the setup this
   *   needs and what initialization fixes.
   *
   *   The MPC takes ownership of the solver, which must not be initialized
   *   yet. After a successful initialization, a later call returns true and
   *   discards the solver passed to it.
   * @param solver The QP solver, e.g. `std::make_unique<DAQPSolver>()`
   *   (condensed formulation, when built with DAQP) or
   *   `std::make_unique<OSQPSolver>(mpc.getNumQPVariables(),
   *   mpc.getNumQPConstraints(), settings)`.
   * @param model_sparsity Which entries of Ad, Bd, C, and D the solver
   *   tracks.
   * @return True if initialization succeeds, false otherwise.
   * @throws std::logic_error if a setter the solver or the options require
   *   has not been called.
   * @throws std::invalid_argument if the solver is null or already
   *   initialized, if it does not support the formulation's QP storage, or for
   *   ModelSparsity::Full with the condensed formulation.
   */
  [[nodiscard]] bool initializeSolver(
      std::unique_ptr<QPSolver> solver,
      ModelSparsity model_sparsity = ModelSparsity::InitialNonzeros);

  /**
   * @brief Solve the optimization problem for the given initial state.
   *
   *   Must have previously called initializeSolver() prior to calling this.
   *   Call getNextInput(), getInputControlPoints(), getInputTrajectory(), or
   *   getPredictedStateTrajectory() after calling this function to access the
   *   results.
   *
   *   The setters only store their values, so solve() first applies every
   *   change since the last solve() or prepare() to the QP (rebuilding QP
   *   matrices and refactoring for model or weight changes), then the terms
   *   that depend on x0, then runs the solver.
   * @param x0 Initial (current) state vector.
   * @throws std::invalid_argument if x0 does not have size state_dim.
   * @return SolveStatus Result indication. Generally expected to be `Success`
   *   unless the solver has not been initialized, then `NotInitialized`.
   *   `UpdateFailed` means the solver rejected a data update (often from
   *   non-finite model or weight values), so the QP was not solved and the
   *   getters still return the previous solution. The update is retried at the
   *   next solve, which usually recovers once the values are valid again
   *   (infinite weights can leave OSQP unable to recover).
   *   After `PrimalInfeasible`, `DualInfeasible`, or `OtherFailure` the solver
   *   has no solution, and the solution getters (getNextInput(),
   *   getInputControlPoints(), getInputTrajectory(),
   *   getPredictedStateTrajectory(), and getDualSolution()) return NaN.
   *   After `MaxIterReached` or `TimeLimitReached` they return the solver's
   *   last iterate, which may violate the constraints.
   *   Verify your problem setup and consult the solver's documentation for any
   *   other value.
   */
  [[nodiscard]] SolveStatus solve(const Eigen::Ref<const Eigen::VectorXd>& x0);

  /**
   * @brief Optional: apply every pending change that does not depend on the
   *   initial state, so the next solve() only does the x0-dependent work and
   *   the solver iterations.
   *
   *   Setters only store their values; the QP work happens in solve(). For
   *   changes of the model matrices or the weights, that work (rebuilding QP
   *   matrices and refactoring) is most of the cost of a solve. Calling
   *   prepare() after these setters and before the next state measurement
   *   (e.g. right after applying the previous input) moves that work out of
   *   the time between measurement and input. Calling it is never required:
   *   solve() applies anything still pending. It saves little when only the
   *   model offset, references, limits, or the previous input changed (they
   *   only update QP vectors), and has nothing to do when nothing changed
   *   (e.g. a time-invariant model with fixed weights).
   *
   *   Its duration is added to the `prepare_time` that the next solve()
   *   reports in getSolveInfo().
   * @return `Success` if the pending changes were applied, `NotInitialized`
   *   before initializeSolver(), or `UpdateFailed` if the solver rejected a
   *   data update (the update stays pending, so the next solve() retries it and
   *   reports `UpdateFailed` again while the data is invalid).
   */
  [[nodiscard]] SolveStatus prepare();

  /**
   * @brief Get the next input to apply (initial input from optimized
   *   trajectory) from the previous solve.
   *
   *   Precondition: initializeSolver() succeeded (not checked in Release).
   * @param u0 Output vector for input.
   * @throws std::invalid_argument if u0 does not have size
   *   input_dim.
   */
  void getNextInput(Eigen::Ref<Eigen::VectorXd> u0) const;

  /**
   * @brief Get the control points that parameterize the input trajectory from
   *   the previous solve.
   *
   *   Precondition: initializeSolver() succeeded (not checked in Release).
   * @param control_points Output for the control points: a stacked vector
   *   (input_dim * num_control_points) or an input_dim x num_control_points
   *   matrix whose column j is control point j. Its columns must be
   *   contiguous (a whole matrix, a vector, or a Map).
   * @throws std::invalid_argument if control_points has neither shape, or is
   *   a block of a larger matrix with more rows.
   */
  void getInputControlPoints(Eigen::Ref<Eigen::MatrixXd> control_points) const;

  /**
   * @brief Get the full input trajectory from the previous solve.
   *
   *   Precondition: initializeSolver() succeeded (not checked in Release).
   * @param u_traj Output for the inputs u_0, ..., u_{T-1}: a stacked vector
   *   (input_dim * horizon_steps) or an input_dim x horizon_steps matrix
   *   whose column k is u_k. Its columns must be contiguous.
   * @throws std::invalid_argument if u_traj has neither shape, or is a block
   *   of a larger matrix with more rows.
   */
  void getInputTrajectory(Eigen::Ref<Eigen::MatrixXd> u_traj) const;

  /**
   * @brief Get the predicted state trajectory from the previous solve.
   *
   *   Precondition: initializeSolver() succeeded (not checked in Release).
   *   The condensed formulation computes it from the model, so after a
   *   prepare() that applied a model change, call it before prepare() to get
   *   the prediction of the previous solve.
   * @param x_traj Output for the predicted states x_1, ..., x_T: a stacked
   *   vector (state_dim * horizon_steps) or a state_dim x horizon_steps
   *   matrix whose column k is x_{k+1}. Its columns must be contiguous.
   * @throws std::invalid_argument if x_traj has neither shape, or is a block
   *   of a larger matrix with more rows.
   */
  void getPredictedStateTrajectory(Eigen::Ref<Eigen::MatrixXd> x_traj) const;

  /**
   * @brief Propagate the internal discrete-time model for one step.
   *
   *   Model must be set prior to calling this method. With a time-varying
   *   model or offset, it uses step 0's model; propagateModel(int, ...)
   *   propagates another step's.
   * @param x Current state.
   * @param u Current input.
   * @param x_next Output vector for next state.
   */
  void propagateModel(const Eigen::Ref<const Eigen::VectorXd>& x,
                      const Eigen::Ref<const Eigen::VectorXd>& u,
                      Eigen::Ref<Eigen::VectorXd> x_next) const;

  /**
   * @brief Propagate the model of horizon step k for one step,
   *   `x_next = A_k x + B_k u + w_k` (the shared model with a time-invariant
   *   model or offset).
   *
   *   Model must be set prior to calling this method.
   * @param k Horizon step (0 <= k < horizon_steps).
   * @param x State at step k.
   * @param u Input at step k.
   * @param x_next Output vector for the state at step k + 1.
   * @throws std::invalid_argument if k is out of range or a size is wrong.
   * @throws std::logic_error if the model has not been set.
   */
  void propagateModel(int k,
                      const Eigen::Ref<const Eigen::VectorXd>& x,
                      const Eigen::Ref<const Eigen::VectorXd>& u,
                      Eigen::Ref<Eigen::VectorXd> x_next) const;

  /**
   * @brief Get the discrete model of horizon step k,
   *   `x_{k+1} = A_k x_k + B_k u_k + w_k`, as last set (the shared model with
   *   a time-invariant model or offset; zero before any model setter).
   * @param k Horizon step (0 <= k < horizon_steps).
   * @param Ad Output for A_k (state_dim x state_dim).
   * @param Bd Output for B_k (state_dim x input_dim).
   * @param wd Output for w_k (state_dim).
   * @throws std::invalid_argument if k is out of range or a size is wrong.
   */
  void getModelDiscrete(int k,
                        Eigen::Ref<Eigen::MatrixXd> Ad,
                        Eigen::Ref<Eigen::MatrixXd> Bd,
                        Eigen::Ref<Eigen::VectorXd> wd) const;

  /**
   * @brief Set the internal discrete-time model directly from a discrete model.
   *   The model being `x_next = Ax + Bu + w`.
   *
   *   With a time-varying model or offset (Options::model), this sets the
   *   same model at every horizon step.
   * @param Ad Discrete-time state matrix A.
   * @param Bd Discrete-time input matrix B.
   * @param wd Discrete-time model offset w.
   * @note The QP matrices are rebuilt (and the solver refactors) in the next
   *   prepare() or solve(), which report update failures.
   */
  void setModelDiscrete(const Eigen::Ref<const Eigen::MatrixXd>& Ad,
                        const Eigen::Ref<const Eigen::MatrixXd>& Bd,
                        const Eigen::Ref<const Eigen::VectorXd>& wd);

  /**
   * @brief Set the internal discrete-time model from a continuous-time model,
   *   which will be discretized. The model being `x_next = Ax + Bu + w`.
   *
   *   The discretization assumes the input u is constant over the time step
   *   (true for discrete controllers like MPC) and uses a matrix exponential,
   *   which is an exact discretization (theoretically). See Discretizer, which
   *   computes it and can also be used on its own.
   *
   *   The discretization runs inside this setter, so its cost is not part of
   *   solve() or prepare() (time it as part of your control loop). The QP
   *   matrices are rebuilt in the next prepare() or solve(). When only the
   *   offset changes, setModelOffsetContinuous2Discrete() is much cheaper.
   *   With a time-varying model or offset (Options::model), this sets the
   *   same model at every horizon step.
   * @param Ac Continuous-time state matrix A.
   * @param Bc Continuous-time input matrix B.
   * @param wc Continuous-time model offset w.
   * @param dt Discretization time step in seconds (positive). This usually
   *   matches the control rate, and the input is held constant for this
   *   duration.
   * @param tol Truncation tolerance for the Taylor series (positive). The
   *   actual error in the discrete model is typically two to three orders of
   *   magnitude smaller than `tol`. The default gives results close to machine
   *   precision. Larger values (e.g., 1e-6) save a few matrix products, which
   *   can help when the affine approximation is updated every time step.
   * @note QP update failures are reported by the next prepare() or
   *   solve().
   */
  void setModelContinuous2Discrete(const Eigen::Ref<const Eigen::MatrixXd>& Ac,
                                   const Eigen::Ref<const Eigen::MatrixXd>& Bc,
                                   const Eigen::Ref<const Eigen::VectorXd>& wc,
                                   double dt,
                                   double tol = 1e-10);

  /**
   * @brief Set only the model offset `wd` of the discrete-time model
   *   `x_next = Ad x + Bd u + wd`, keeping `Ad` and `Bd`.
   *
   *   Much cheaper than setModelDiscrete(): the offset only enters vectors of
   *   the QP, so the next solve() does not rebuild the QP matrices and the
   *   solver does not refactor. Use it when only the offset changes between
   * solves, e.g. a disturbance estimate for offset-free tracking or a measured
   * exogenous input. With a time-varying model or offset (Options::model),
   * this sets the same offset at every horizon step.
   * @param wd Discrete-time model offset.
   * @throws std::invalid_argument if wd does not have size state_dim.
   * @throws std::logic_error if the model has not been set.
   */
  void setModelOffsetDiscrete(const Eigen::Ref<const Eigen::VectorXd>& wd);

  /**
   * @brief Set only the model offset from a continuous-time offset `wc`,
   *   discretized with the state matrix and time step of the last
   *   setModelContinuous2Discrete() call (`wd = G wc`, see Discretizer).
   *
   *   Costs one matrix-vector product (no matrix exponential), and like
   *   setModelOffsetDiscrete() does not cause a QP matrix rebuild. With
   *   ModelVariation::TimeVaryingOffset, this sets the same offset at every
   *   horizon step.
   * @param wc Continuous-time model offset.
   * @throws std::invalid_argument if wc does not have size state_dim.
   * @throws std::logic_error if the model was not last set with
   *   setModelContinuous2Discrete(), or with ModelVariation::TimeVarying
   *   (each step has its own discretization).
   */
  void setModelOffsetContinuous2Discrete(
      const Eigen::Ref<const Eigen::VectorXd>& wc);

  /**
   * @name Time-varying models
   * Setters for one model or offset per horizon step,
   * `x_{k+1} = A_k x_k + B_k u_k + w_k` (k = 0, ..., T-1), enabled by
   * Options::model (see ModelVariation). The setters above set the same model
   * at every step in every mode.
   *
   * With ModelSparsity::InitialNonzeros, the sparse formulation tracks the
   * union of the nonzero entries of A_k and B_k over every step when
   * initializeSolver() is called, at every step. The condensed formulation's
   * pattern comes from the products of the A_k and B_k at initialization, so
   * an entry nonzero at only some steps then may be dropped at another step
   * later: set the same representative model at every step before
   * initializeSolver() (or use ModelSparsity::Full with the sparse
   * formulation), and check with isWithinSparsityPattern(), since the
   * condensed formulation has no debug assertion for it. Changing a model
   * rebuilds the QP matrices
   * (and refactors) as for a time-invariant model, whichever steps changed;
   * offset changes only update QP vectors.
   */
  /// @{

  /**
   * @brief Set the discrete model of horizon step k,
   *   `x_{k+1} = A_k x_k + B_k u_k + w_k` (ModelVariation::TimeVarying).
   * @param k Horizon step (0 <= k < horizon_steps).
   * @param Ad Discrete-time state matrix A_k (state_dim x state_dim).
   * @param Bd Discrete-time input matrix B_k (state_dim x input_dim).
   * @param wd Discrete-time model offset w_k (state_dim).
   * @throws std::invalid_argument if k is out of range or a size is wrong.
   * @throws std::logic_error unless Options::model is
   *   ModelVariation::TimeVarying.
   */
  void setModelDiscrete(int k,
                        const Eigen::Ref<const Eigen::MatrixXd>& Ad,
                        const Eigen::Ref<const Eigen::MatrixXd>& Bd,
                        const Eigen::Ref<const Eigen::VectorXd>& wd);

  /**
   * @brief Set the model of horizon step k from a continuous-time model,
   *   discretized as in setModelContinuous2Discrete()
   *   (ModelVariation::TimeVarying).
   * @param k Horizon step (0 <= k < horizon_steps).
   * @param Ac Continuous-time state matrix (state_dim x state_dim).
   * @param Bc Continuous-time input matrix (state_dim x input_dim).
   * @param wc Continuous-time model offset (state_dim).
   * @param dt Discretization time step in seconds (positive).
   * @param tol Truncation tolerance for the Taylor series (positive).
   * @throws std::invalid_argument if k is out of range or an argument is
   *   invalid.
   * @throws std::logic_error unless Options::model is
   *   ModelVariation::TimeVarying.
   */
  void setModelContinuous2Discrete(int k,
                                   const Eigen::Ref<const Eigen::MatrixXd>& Ac,
                                   const Eigen::Ref<const Eigen::MatrixXd>& Bc,
                                   const Eigen::Ref<const Eigen::VectorXd>& wc,
                                   double dt,
                                   double tol = 1e-10);

  /**
   * @brief Set the discrete model offset w_k of horizon step k, keeping the
   *   model matrices (ModelVariation::TimeVaryingOffset or TimeVarying).
   *   Only updates QP vectors, as setModelOffsetDiscrete().
   * @param k Horizon step (0 <= k < horizon_steps).
   * @param wd Discrete-time model offset w_k (state_dim).
   * @throws std::invalid_argument if k is out of range or wd has the wrong
   *   size.
   * @throws std::logic_error with ModelVariation::TimeInvariant, or if the
   *   model has not been set.
   */
  void setModelOffsetDiscrete(int k,
                              const Eigen::Ref<const Eigen::VectorXd>& wd);

  /**
   * @brief Set the model offset w_k of horizon step k from a continuous-time
   *   offset, discretized with the state matrix and time step of the last
   *   setModelContinuous2Discrete() call (ModelVariation::TimeVaryingOffset,
   *   whose A and B are shared by every step).
   * @param k Horizon step (0 <= k < horizon_steps).
   * @param wc Continuous-time model offset (state_dim).
   * @throws std::invalid_argument if k is out of range or wc has the wrong
   *   size.
   * @throws std::logic_error unless Options::model is
   *   ModelVariation::TimeVaryingOffset, or if the model was not last set
   *   with setModelContinuous2Discrete().
   */
  void setModelOffsetContinuous2Discrete(
      int k, const Eigen::Ref<const Eigen::VectorXd>& wc);

  /**
   * @brief Set the discrete model of every horizon step from stacked
   *   matrices (ModelVariation::TimeVarying).
   * @param Ad_traj A_0, ..., A_{T-1} side by side (state_dim x
   *   state_dim * horizon_steps).
   * @param Bd_traj B_0, ..., B_{T-1} side by side (state_dim x
   *   input_dim * horizon_steps).
   * @param wd_traj w_0, ..., w_{T-1} as columns (state_dim x horizon_steps),
   *   or stacked (state_dim * horizon_steps).
   * @throws std::invalid_argument if a shape is wrong.
   * @throws std::logic_error unless Options::model is
   *   ModelVariation::TimeVarying.
   */
  void
  setModelTrajectoryDiscrete(const Eigen::Ref<const Eigen::MatrixXd>& Ad_traj,
                             const Eigen::Ref<const Eigen::MatrixXd>& Bd_traj,
                             const Eigen::Ref<const Eigen::MatrixXd>& wd_traj);

  /**
   * @brief Set the model of every horizon step from stacked continuous-time
   *   models, each discretized as in setModelContinuous2Discrete() with the
   *   same time step (ModelVariation::TimeVarying). Computes one matrix
   *   exponential per step, without allocating.
   * @param Ac_traj Continuous-time state matrices side by side (state_dim x
   *   state_dim * horizon_steps).
   * @param Bc_traj Continuous-time input matrices side by side (state_dim x
   *   input_dim * horizon_steps).
   * @param wc_traj Continuous-time offsets as columns (state_dim x
   *   horizon_steps), or stacked (state_dim * horizon_steps).
   * @param dt Discretization time step in seconds (positive).
   * @param tol Truncation tolerance for the Taylor series (positive).
   * @throws std::invalid_argument if a shape or argument is invalid (the
   *   steps before the invalid one may already be set).
   * @throws std::logic_error unless Options::model is
   *   ModelVariation::TimeVarying.
   */
  void setModelTrajectoryContinuous2Discrete(
      const Eigen::Ref<const Eigen::MatrixXd>& Ac_traj,
      const Eigen::Ref<const Eigen::MatrixXd>& Bc_traj,
      const Eigen::Ref<const Eigen::MatrixXd>& wc_traj,
      double dt,
      double tol = 1e-10);

  /**
   * @brief Set the discrete model offset of every horizon step, keeping the
   *   model matrices (ModelVariation::TimeVaryingOffset or TimeVarying). Only
   *   updates QP vectors, as setModelOffsetDiscrete().
   * @param wd_traj w_0, ..., w_{T-1} as columns (state_dim x horizon_steps),
   *   or stacked (state_dim * horizon_steps).
   * @throws std::invalid_argument if the shape is wrong.
   * @throws std::logic_error with ModelVariation::TimeInvariant, or if the
   *   model has not been set.
   */
  void setModelOffsetTrajectoryDiscrete(
      const Eigen::Ref<const Eigen::MatrixXd>& wd_traj);

  /**
   * @brief Set the model offset of every horizon step from continuous-time
   *   offsets, discretized with the state matrix and time step of the last
   *   setModelContinuous2Discrete() call (ModelVariation::TimeVaryingOffset).
   * @param wc_traj Continuous-time offsets as columns (state_dim x
   *   horizon_steps), or stacked (state_dim * horizon_steps).
   * @throws std::invalid_argument if the shape is wrong.
   * @throws std::logic_error unless Options::model is
   *   ModelVariation::TimeVaryingOffset, or if the model was not last set
   *   with setModelContinuous2Discrete().
   */
  void setModelOffsetTrajectoryContinuous2Discrete(
      const Eigen::Ref<const Eigen::MatrixXd>& wc_traj);

  /// @}

  /**
   * @brief Set the state weights Q of the state cost.
   *
   *   The terminal state weight is also set to Q_diag, replacing one set
   *   before, so call setStateWeightsTerminal() after this one for a different
   *   terminal weight. This method can only be called if the states are
   *   tracked (`state_output_cost` is States or StatesAndOutputs); otherwise
   *   set only the terminal weight, with setStateWeightsTerminal().
   * @param Q_diag Vector for diagonal of state weight matrix (finite,
   *   non-negative).
   * @throws std::logic_error if the states are not tracked.
   */
  void setStateWeights(const Eigen::Ref<const Eigen::VectorXd>& Q_diag);

  /**
   * @brief Set the state weights Q and the terminal state weight Q_f.
   * @param Q_diag Vector for diagonal of state weight matrix (finite,
   *   non-negative).
   * @param Qf Terminal state weight, its diagonal or the full matrix (see
   *   setStateWeightsTerminal()).
   * @throws std::logic_error if the states are not tracked.
   */
  void setStateWeights(const Eigen::Ref<const Eigen::VectorXd>& Q_diag,
                       const Eigen::Ref<const Eigen::MatrixXd>& Qf);

  /**
   * @brief Set only the terminal state weight Q_f; the stage weights Q are
   *   unchanged.
   *
   *   The terminal cost is (x_ref,T - x_T)^T Q_f (x_ref,T - x_T). It replaces
   *   the stage state cost at k = T and exists for every `state_output_cost`
   *   (Q_f defaults to the identity when the states are tracked and to zero
   *   otherwise). Unlike Q and R, Q_f may be dense, since its off-diagonal
   *   terms enter only the last step.
   *   A common dense choice is the solution of the discrete algebraic Riccati
   *   equation (see solveDARE()), the cost-to-go of the unconstrained
   *   infinite-horizon controller after the horizon. That cost-to-go already
   *   includes the stage cost at k = T, so with tracked outputs set the
   *   terminal output weight to zero (setOutputWeightsTerminal()), or the
   *   last step is counted twice.
   *
   *   A dense Q_f costs one product with the terminal rows of the prediction
   *   matrix per weight or model update in the condensed formulation, and the
   *   entries of the terminal state block above its diagonal in the sparse
   *   formulation. In both, its off-diagonal entries follow the
   *   initial-nonzeros rule of the QP's P (see initializeSolver()), so set a
   *   representative dense Q_f before initializeSolver() if one will be set
   *   later. Checking a dense Q_f takes
   *   an eigenvalue decomposition (allocates), so set it when the operating
   *   region changes, not at every solve. A diagonal Q_f, as a vector or a
   *   matrix, is checked without allocating and gives the same QP as its
   *   diagonal.
   * @param Qf Terminal state weight: its diagonal (size state_dim,
   *   finite, non-negative) or the full matrix (state_dim x state_dim, positive
   *   semidefinite, and symmetric up to a relative tolerance of 1e-10; its
   *   symmetric part is used).
   * @throws std::invalid_argument if Qf has the wrong shape, is not finite, has
   *   a negative diagonal entry, or has off-diagonal entries and is not
   *   symmetric or not positive semidefinite.
   */
  void setStateWeightsTerminal(const Eigen::Ref<const Eigen::MatrixXd>& Qf);

  /**
   * @brief Set the input weights R of the input cost.
   *
   *   This method can only be called if `input_cost` is not Off. The same
   *   R weights every control point (InputCostMode::ControlPoints) or every
   *   sampled input (InputCostMode::Trajectory). Defaults to ones.
   * @param R_diag Vector for diagonal of input weight matrix (finite,
   *   non-negative).
   */
  void setInputWeights(const Eigen::Ref<const Eigen::VectorXd>& R_diag);

  /**
   * @brief Set the weights of the input rate cost, e.g.
   *   sum_k (u_k - u_{k-1})^T R_rate (u_k - u_{k-1}) over the sampled
   *   inputs (InputRateCostMode::Trajectory), where u_{-1} is the previous
   *   input (see setPreviousInput()). Defaults to ones.
   *
   *   This method can only be called if `input_rate_cost` is not Off.
   *   With InputRateCostMode::Trajectory the rate cost acts on the sampled
   *   inputs, so it penalizes the same input change equally for every basis;
   *   with ControlPoints it acts on the knot-scaled control point differences
   *   (see InputRateCostMode).
   * @param R_rate_diag Diagonal of the input rate weight matrix (size
   *   input_dim, finite, non-negative).
   */
  void
  setInputRateWeights(const Eigen::Ref<const Eigen::VectorXd>& R_rate_diag);

  /**
   * @brief Set reference state trajectory as a step command.
   * @param x_step Reference state vector to use for entire trajectory.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setReferenceState(const Eigen::Ref<const Eigen::VectorXd>& x_step);

  /**
   * @brief Set reference state trajectory for tracking.
   * @param x_traj Reference states x_ref,1, ..., x_ref,T: a stacked vector
   *   (state_dim * horizon_steps) or a state_dim x horizon_steps matrix whose
   *   column k is x_ref,k+1 (the same memory).
   * @throws std::invalid_argument if x_traj has neither shape.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void
  setReferenceStateTrajectory(const Eigen::Ref<const Eigen::MatrixXd>& x_traj);

  /**
   * @brief Set only the terminal reference state x_ref,T of the terminal
   *   state cost, keeping x_ref,1, ..., x_ref,T-1 (e.g. with untracked
   *   states, where only x_ref,T is used).
   * @param x_T Terminal reference state (size state_dim).
   * @throws std::invalid_argument if x_T has the wrong size.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setReferenceStateTerminal(const Eigen::Ref<const Eigen::VectorXd>& x_T);

  /**
   * @brief Set reference input trajectory as a step command: every reference
   *   control point (InputCostMode::ControlPoints) or every reference sampled
   *   input (InputCostMode::Trajectory) is set to this value.
   *
   *   This method can only be called if `input_cost` is not Off. With
   *   InputCostMode::ControlPoints it can not be used with a custom basis
   *   (Parameterization::fromBasis()), whose coefficients do not represent a
   *   constant input; use setReferenceInputControlPoints() or
   *   InputCostMode::Trajectory there.
   * @param u_step Reference input vector to use for entire trajectory.
   * @throws std::logic_error if `input_cost` is Off, or is ControlPoints with
   *   a custom basis.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setReferenceInput(const Eigen::Ref<const Eigen::VectorXd>& u_step);

  /**
   * @brief Set reference control points that parameterize the reference input
   *   trajectory.
   *
   *   This method can only be called if `input_cost` is
   *   InputCostMode::ControlPoints.
   * @param control_points Reference input control points: a stacked vector
   *   (input_dim * num_control_points) or an input_dim x num_control_points
   *   matrix whose column j is control point j (the same memory).
   * @throws std::invalid_argument if control_points has neither shape.
   * @throws std::logic_error if `input_cost` is not ControlPoints.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setReferenceInputControlPoints(
      const Eigen::Ref<const Eigen::MatrixXd>& control_points);

  /**
   * @brief Set the reference sampled input trajectory for the input cost on
   *   the sampled inputs.
   *
   *   This method can only be called if `input_cost` is
   *   InputCostMode::Trajectory. The reference need not lie in the span of
   *   the basis (e.g. a feedforward input from a model).
   * @param u_traj Reference inputs u_ref,0, ..., u_ref,T-1: a stacked vector
   *   (input_dim * horizon_steps) or an input_dim x horizon_steps matrix
   *   whose column k is u_ref,k (the same memory).
   * @throws std::invalid_argument if u_traj has neither shape.
   * @throws std::logic_error if `input_cost` is not Trajectory.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void
  setReferenceInputTrajectory(const Eigen::Ref<const Eigen::MatrixXd>& u_traj);

  /**
   * @brief Set a constant linear cost q_x^T x_k on every predicted state
   *   x_1, ..., x_T.
   *
   *   This method can only be called if `use_linear_cost` is enabled. A
   *   linear cost pulls in one direction (e.g. to minimize fuel or energy, or
   *   to maximize progress) instead of toward a reference. A direction with
   *   only a linear cost must be bounded by constraints, or the QP is
   *   unbounded, and OSQP converges slowly on such directions, so a small
   *   quadratic weight on them helps. It only changes the cost vector, so it
   *   never makes the solver refactor. Defaults to zero.
   * @param q_x Linear cost per state (size state_dim).
   * @throws std::logic_error if `use_linear_cost` is false.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setLinearCostState(const Eigen::Ref<const Eigen::VectorXd>& q_x);

  /**
   * @brief Set the linear cost sum_k q_x,k^T x_k on the predicted states, one
   *   vector per step (see setLinearCostState()).
   * @param q_x_traj q_x,1, ..., q_x,T: a stacked vector
   *   (state_dim * horizon_steps) or a state_dim x horizon_steps matrix whose
   *   column k is q_x,k+1 (the same memory).
   * @throws std::logic_error if `use_linear_cost` is false.
   * @throws std::invalid_argument if q_x_traj has neither shape.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setLinearCostStateTrajectory(
      const Eigen::Ref<const Eigen::MatrixXd>& q_x_traj);

  /**
   * @brief Set a constant linear cost q_u^T u_k on every sampled input
   *   u_0, ..., u_{T-1} (see setLinearCostState()).
   * @param q_u Linear cost per input (size input_dim).
   * @throws std::logic_error if `use_linear_cost` is false.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setLinearCostInput(const Eigen::Ref<const Eigen::VectorXd>& q_u);

  /**
   * @brief Set the linear cost sum_k q_u,k^T u_k on the sampled inputs, one
   *   vector per step (see setLinearCostState()), e.g. a price forecast.
   * @param q_u_traj q_u,0, ..., q_u,T-1: a stacked vector
   *   (input_dim * horizon_steps) or an input_dim x horizon_steps matrix
   *   whose column k is q_u,k (the same memory).
   * @throws std::logic_error if `use_linear_cost` is false.
   * @throws std::invalid_argument if q_u_traj has neither shape.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setLinearCostInputTrajectory(
      const Eigen::Ref<const Eigen::MatrixXd>& q_u_traj);

  /**
   * @brief Set the outputs y_k = C x_k of the output cost (D = 0 with
   *   `use_output_feedthrough`).
   *
   *   This method can only be called if the outputs are tracked
   *   (`state_output_cost` is Outputs or StatesAndOutputs), and must be called
   *   prior to `initializeSolver()`. The output cost is
   *   sum_k (y_ref,k - y_k)^T diag(W) (y_ref,k - y_k) for k = 0, ..., T-1 plus
   *   the terminal output cost (y_ref,T - y_T)^T diag(W_f) (y_ref,T - y_T)
   *   with y_T = C x_T (no input at T). With StatesAndOutputs it adds to the
   *   state cost; with Outputs it replaces it. x_0 is the measured state, so
   *   the k = 0 term only acts through u_0 (see the overload with D).
   *
   *   Changing C or D rebuilds QP matrices and makes the solver refactor (like
   *   a weight change). C and D are part of the model, so they follow
   *   ModelSparsity like Ad and Bd: with the default
   *   ModelSparsity::InitialNonzeros, an entry of C or D that may become
   *   nonzero later must be nonzero when initializeSolver() is called (set a
   *   representative C and D before it, e.g. for Jacobians of a nonlinear
   *   output updated with the model). An output offset, as in an affine
   *   approximation C x + D u + w_y, is tracked by subtracting w_y from the
   *   references. With ModelVariation::TimeVarying, this sets the same C at
   *   every horizon step and C_T, and the same D at every step.
   * @param C Output state matrix (num_outputs x state_dim).
   * @throws std::logic_error if the outputs are not tracked.
   * @throws std::invalid_argument if C has the wrong shape.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setOutputMatrices(const Eigen::Ref<const Eigen::MatrixXd>& C);

  /**
   * @brief Set the outputs y_k = C x_k + D u_k of the output cost (see the
   *   overload without D).
   *
   *   With D, an output can depend on the input directly (e.g. an
   *   acceleration or a force), and the cost includes state-input cross terms
   *   and combinations of inputs, which a change of state coordinates can not
   *   give. The terminal output y_T = C x_T has no input. Requires
   *   `use_output_feedthrough`.
   * @param C Output state matrix (num_outputs x state_dim).
   * @param D Output input matrix (num_outputs x input_dim).
   * @throws std::logic_error if `use_output_feedthrough` is false.
   * @throws std::invalid_argument if C or D has the wrong shape.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setOutputMatrices(const Eigen::Ref<const Eigen::MatrixXd>& C,
                         const Eigen::Ref<const Eigen::MatrixXd>& D);

  /**
   * @name Time-varying outputs
   * Setters for one pair of output matrices per horizon step,
   * `y_k = C_k x_k + D_k u_k` (k = 0, ..., T-1), and the terminal output
   * matrix C_T (`y_T = C_T x_T`), with ModelVariation::TimeVarying, e.g. the
   * Jacobians of a nonlinear output along a predicted trajectory, alongside
   * the model's A_k and B_k. The setters above set the same C and D at every
   * step in every mode.
   *
   * With ModelSparsity::InitialNonzeros, the tracked entries of C_k and D_k
   * follow the same rule as the model's: the union of the nonzero entries
   * over every step at initializeSolver(), at every step, in the sparse
   * formulation, and the same representative matrices at every step for the
   * condensed one. Changing any step rebuilds the QP matrices, as
   * setOutputMatrices() does. An output offset w_y,k is tracked by subtracting
   * it from the reference y_ref,k.
   */
  /// @{

  /**
   * @brief Set the output state matrix C_k of horizon step k, with D_k = 0
   *   with `use_output_feedthrough` (ModelVariation::TimeVarying). k = T sets
   *   the terminal output matrix C_T.
   * @param k Horizon step (0 <= k <= horizon_steps).
   * @param C Output state matrix C_k (num_outputs x state_dim).
   * @throws std::invalid_argument if k is out of range or C has the wrong
   *   shape.
   * @throws std::logic_error if the outputs are not tracked, or unless
   *   Options::model is ModelVariation::TimeVarying.
   */
  void setOutputMatrices(int k, const Eigen::Ref<const Eigen::MatrixXd>& C);

  /**
   * @brief Set the output matrices C_k and D_k of horizon step k
   *   (ModelVariation::TimeVarying).
   * @param k Horizon step (0 <= k < horizon_steps; the terminal output has no
   *   D, so set C_T with the overload without D).
   * @param C Output state matrix C_k (num_outputs x state_dim).
   * @param D Output input matrix D_k (num_outputs x input_dim).
   * @throws std::invalid_argument if k is out of range or a shape is wrong.
   * @throws std::logic_error unless `use_output_feedthrough` is true and
   *   Options::model is ModelVariation::TimeVarying.
   */
  void setOutputMatrices(int k,
                         const Eigen::Ref<const Eigen::MatrixXd>& C,
                         const Eigen::Ref<const Eigen::MatrixXd>& D);

  /**
   * @brief Set the output state matrix of every horizon step and C_T from
   *   stacked matrices, with every D_k = 0 with `use_output_feedthrough`
   *   (ModelVariation::TimeVarying).
   * @param C_traj C_0, ..., C_T side by side (num_outputs x
   *   state_dim * (horizon_steps + 1)).
   * @throws std::invalid_argument if the shape is wrong.
   * @throws std::logic_error if the outputs are not tracked, or unless
   *   Options::model is ModelVariation::TimeVarying.
   */
  void
  setOutputMatricesTrajectory(const Eigen::Ref<const Eigen::MatrixXd>& C_traj);

  /**
   * @brief Set the output matrices of every horizon step from stacked
   *   matrices (ModelVariation::TimeVarying).
   * @param C_traj C_0, ..., C_T side by side (num_outputs x
   *   state_dim * (horizon_steps + 1)).
   * @param D_traj D_0, ..., D_{T-1} side by side (num_outputs x
   *   input_dim * horizon_steps).
   * @throws std::invalid_argument if a shape is wrong.
   * @throws std::logic_error unless `use_output_feedthrough` is true and
   *   Options::model is ModelVariation::TimeVarying.
   */
  void
  setOutputMatricesTrajectory(const Eigen::Ref<const Eigen::MatrixXd>& C_traj,
                              const Eigen::Ref<const Eigen::MatrixXd>& D_traj);

  /// @}

  /**
   * @brief Set the weights W of the output cost, one per output, and the
   *   terminal output weights W_f to the same values. Defaults to ones.
   *
   *   W_f is replaced, so call setOutputWeightsTerminal() after this one for
   *   a different terminal weight (e.g. zero with a terminal state weight
   *   from solveDARE()). A dense weight W = L L^T needs no special support:
   *   use the outputs L^T C and L^T D with unit weights.
   * @param W_diag Diagonal of the output weight matrix (size num_outputs,
   *   finite, non-negative).
   * @throws std::logic_error if the outputs are not tracked.
   * @throws std::invalid_argument if W_diag has the wrong size or a negative
   *   or non-finite entry.
   */
  void setOutputWeights(const Eigen::Ref<const Eigen::VectorXd>& W_diag);

  /**
   * @brief Set only the terminal output weights W_f of the terminal output
   *   cost (y_ref,T - y_T)^T diag(W_f) (y_ref,T - y_T), y_T = C_T x_T, which
   *   replaces the stage output cost at k = T. Defaults to the stage weights
   *   W.
   *
   *   A larger W_f weights arriving at the reference at the end of the
   *   horizon more. With a terminal state weight from solveDARE(), which
   *   already includes the stage cost at k = T, set W_f to zero.
   * @param Wf_diag Diagonal of the terminal output weight matrix (size
   *   num_outputs, finite, non-negative).
   * @throws std::logic_error if the outputs are not tracked.
   * @throws std::invalid_argument if Wf_diag has the wrong size or a negative
   *   or non-finite entry.
   */
  void
  setOutputWeightsTerminal(const Eigen::Ref<const Eigen::VectorXd>& Wf_diag);

  /**
   * @brief Set the reference output for every step y_ref,0, ..., y_ref,T.
   * @param y_step Reference output (size num_outputs).
   * @throws std::logic_error if the outputs are not tracked.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setReferenceOutput(const Eigen::Ref<const Eigen::VectorXd>& y_step);

  /**
   * @brief Set the reference output trajectory for the output cost.
   * @param y_traj Reference outputs y_ref,0, ..., y_ref,T: a stacked vector
   *   (num_outputs * (horizon_steps + 1)) or a num_outputs x
   *   (horizon_steps + 1) matrix whose column k is y_ref,k (the same memory).
   * @throws std::logic_error if the outputs are not tracked.
   * @throws std::invalid_argument if y_traj has neither shape.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void
  setReferenceOutputTrajectory(const Eigen::Ref<const Eigen::MatrixXd>& y_traj);

  /**
   * @brief Set input saturation limits.
   *
   *   This function must be called prior to `initializeSolver()`, but can also
   *   be called after if limits change between solves.
   * @param u_min Lower bound on input vector.
   * @param u_max Upper bound on input vector.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setInputLimits(const Eigen::Ref<const Eigen::VectorXd>& u_min,
                      const Eigen::Ref<const Eigen::VectorXd>& u_max);

  /**
   * @brief Set the state limits.
   *
   *    This function can only be called with state bounds
   * (Options::state_bounds Hard or Soft). Must be called prior to
   * `initializeSolver()`, but can also be called after if limits change between
   * solves. The limits have one entry per bounded state
   * (Options::bounded_states, all states by default); pass `-inf` or `inf` for
   * a side without a limit.
   * @param x_min Lower limits of the bounded states.
   * @param x_max Upper limits of the bounded states.
   * @throws std::logic_error if Options::state_bounds is Off.
   * @throws std::invalid_argument if a size is not the number of bounded
   *   states or x_min > x_max.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setStateLimits(const Eigen::Ref<const Eigen::VectorXd>& x_min,
                      const Eigen::Ref<const Eigen::VectorXd>& x_max);

  /**
   * @brief Set the penalties of the soft state limits: the cost gains
   *   l1^T s + s^T diag(l2) s, where s >= 0 holds one slack per bounded state
   *   (shared over the horizon) that may widen both of its limits.
   *
   *   This function can only be called with StateBoundMode::Soft, and
   *   must be called prior to `initializeSolver()`. The L1 penalty is exact:
   *   when it exceeds the limit's Lagrange multiplier, the limits are only
   *   violated when they can not be met. The L2 penalty alone always allows a
   *   small violation; with the L1 penalty it does not change the solution
   *   while the limits can be met. OSQP converges much faster with an L2
   *   penalty on the scale of the state weights or larger (with a tiny one,
   *   soft limits can take 10 to 30 times the iterations of hard limits), and
   *   slower with a very large L1 penalty. There is no default: a large enough
   *   L1 penalty depends on the problem.
   * @param l1 Linear penalties, one per bounded state (finite, non-negative).
   * @param l2 Quadratic penalties, one per bounded state (finite,
   *   non-negative).
   * @throws std::logic_error if Options::state_bounds is not Soft.
   * @throws std::invalid_argument if a size is not the number of bounded
   *   states or a penalty is negative or not finite.
   */
  void setStateBoundPenalties(const Eigen::Ref<const Eigen::VectorXd>& l1,
                              const Eigen::Ref<const Eigen::VectorXd>& l2);

  /**
   * @brief Set the hard general linear constraints
   *   h_min <= Hx x_k + Hu u_k <= h_max, applied at every step k = 0, ..., T-1.
   *
   *   This function can only be called with hard general constraints
   *   (`num_general_constraints_hard` positive). Must be called prior to
   *   `initializeSolver()`, but can also be called after if the constraints
   *   change between solves. x_0 is the measured state passed to solve(), so
   *   the k = 0 constraints act on u_0 given x_0; a constraint without an
   *   input part (a zero row of Hu) is not applied at k = 0, since it could
   *   not change u_0, so like the state limits it does not constrain x_0.
   *   The predicted states x_1, ..., x_{T-1} are paired with the inputs
   *   u_1, ..., u_{T-1}; constrain the final state x_T with
   *   setTerminalConstraintsHard(). Pass `-inf` or `inf` for a side without a
   *   bound. Hard constraints make the QP infeasible when they can not be met;
   *   setGeneralConstraintsSoft() sets constraints that may be violated at a
   *   cost instead.
   *
   *   Changing Hx or Hu rebuilds QP matrices and makes the solver refactor
   * (like a model change), while changing only the bounds updates QP vectors:
   * Hx and Hu count as changed only when a value differs from the stored one.
   *   With the condensed formulation, as with the model, an entry of Hx or Hu
   *   that may become nonzero later must be nonzero when initializeSolver() is
   *   called, since that fixes the solver's sparsity pattern; the sparse
   *   formulation keeps every entry of Hx and Hu in its pattern.
   * @param Hx State matrix (p x state_dim, p = num_general_constraints_hard).
   * @param Hu Input matrix (p x input_dim).
   * @param h_min Lower bounds (size p).
   * @param h_max Upper bounds (size p).
   * @throws std::logic_error if `num_general_constraints_hard` is zero.
   * @throws std::invalid_argument if a shape is wrong or h_min > h_max.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void
  setGeneralConstraintsHard(const Eigen::Ref<const Eigen::MatrixXd>& Hx,
                            const Eigen::Ref<const Eigen::MatrixXd>& Hu,
                            const Eigen::Ref<const Eigen::VectorXd>& h_min,
                            const Eigen::Ref<const Eigen::VectorXd>& h_max);

  /**
   * @brief Set the soft general linear constraints
   *   h_min <= Hx x_k + Hu u_k <= h_max, applied at every step k = 0, ..., T-1.
   *
   *   This function can only be called with soft general constraints
   *   (`num_general_constraints_soft` positive). Constraint i has a slack
   *   s_i >= 0, shared over the horizon, that may widen both of its bounds,
   *   h_min,i - s_i <= (Hx x_k + Hu u_k)_i <= h_max,i + s_i, at the cost set
   *   with setGeneralConstraintPenalties(), so the QP stays feasible when the
   *   constraints can not be met. Otherwise the constraints are applied and
   *   updated as in setGeneralConstraintsHard().
   * @param Hx State matrix (p x state_dim, p = num_general_constraints_soft).
   * @param Hu Input matrix (p x input_dim).
   * @param h_min Lower bounds (size p).
   * @param h_max Upper bounds (size p).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   * @throws std::invalid_argument if a shape is wrong or h_min > h_max.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void
  setGeneralConstraintsSoft(const Eigen::Ref<const Eigen::MatrixXd>& Hx,
                            const Eigen::Ref<const Eigen::MatrixXd>& Hu,
                            const Eigen::Ref<const Eigen::VectorXd>& h_min,
                            const Eigen::Ref<const Eigen::VectorXd>& h_max);

  /**
   * @brief Set the hard terminal constraints hf_min <= Hf x_T <= hf_max on the
   *   final predicted state.
   *
   *   This function can only be called with hard terminal constraints
   *   (`num_terminal_constraints_hard` positive). Must be called prior to
   *   `initializeSolver()`, but can also be called after if the constraints
   *   change between solves. Pass `-inf` or `inf` for a side without a bound.
   *   As with setGeneralConstraintsHard(), changing Hf rebuilds QP matrices and
   *   makes the solver refactor, changing only the bounds updates QP vectors,
   *   and with the condensed formulation an entry of Hf that may become
   *   nonzero later must be nonzero when initializeSolver() is called (the
   *   sparse formulation keeps every entry of Hf in its pattern).
   * @param Hf State matrix (p x state_dim, p = num_terminal_constraints_hard).
   * @param hf_min Lower bounds (size p).
   * @param hf_max Upper bounds (size p).
   * @throws std::logic_error if `num_terminal_constraints_hard` is zero.
   * @throws std::invalid_argument if a shape is wrong or hf_min > hf_max.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void
  setTerminalConstraintsHard(const Eigen::Ref<const Eigen::MatrixXd>& Hf,
                             const Eigen::Ref<const Eigen::VectorXd>& hf_min,
                             const Eigen::Ref<const Eigen::VectorXd>& hf_max);

  /**
   * @brief Set the soft terminal constraints hf_min <= Hf x_T <= hf_max on the
   *   final predicted state.
   *
   *   This function can only be called with soft terminal constraints
   *   (`num_terminal_constraints_soft` positive). Constraint i has a slack
   *   s_i >= 0 that may widen both of its bounds,
   *   hf_min,i - s_i <= (Hf x_T)_i <= hf_max,i + s_i, at the cost set with
   *   setTerminalConstraintPenalties(). Otherwise the constraints are applied
   *   and updated as in setTerminalConstraintsHard().
   * @param Hf State matrix (p x state_dim, p = num_terminal_constraints_soft).
   * @param hf_min Lower bounds (size p).
   * @param hf_max Upper bounds (size p).
   * @throws std::logic_error if `num_terminal_constraints_soft` is zero.
   * @throws std::invalid_argument if a shape is wrong or hf_min > hf_max.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void
  setTerminalConstraintsSoft(const Eigen::Ref<const Eigen::MatrixXd>& Hf,
                             const Eigen::Ref<const Eigen::VectorXd>& hf_min,
                             const Eigen::Ref<const Eigen::VectorXd>& hf_max);

  /**
   * @brief Set the penalties of the soft general constraints: the cost gains
   *   l1^T s + s^T diag(l2) s, where s >= 0 holds one slack per soft
   *   constraint (shared over the horizon) that may widen both of its bounds.
   *
   *   This function can only be called with soft general constraints
   *   (`num_general_constraints_soft` positive), and must be called prior to
   *   `initializeSolver()`. Entry i is the penalty of row i of
   *   setGeneralConstraintsSoft(). The penalties act as for the soft state
   * limits (see setStateBoundPenalties()): a large enough L1 penalty keeps the
   * constraints exact while they can be met, and an L2 penalty on the scale of
   * the state weights or larger helps OSQP converge.
   * @param l1 Linear penalties, one per soft constraint (finite, non-negative).
   * @param l2 Quadratic penalties, one per soft constraint (finite,
   *   non-negative).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   * @throws std::invalid_argument if a size is not
   *   `num_general_constraints_soft` or a penalty is negative or not finite.
   */
  void
  setGeneralConstraintPenalties(const Eigen::Ref<const Eigen::VectorXd>& l1,
                                const Eigen::Ref<const Eigen::VectorXd>& l2);

  /**
   * @brief Set the penalties of the soft terminal constraints: the cost gains
   *   l1^T s + s^T diag(l2) s, where s >= 0 holds one slack per soft
   *   constraint that may widen both of its bounds.
   *
   *   This function can only be called with soft terminal constraints
   *   (`num_terminal_constraints_soft` positive), and must be called prior to
   *   `initializeSolver()`. Entry i is the penalty of row i of
   *   setTerminalConstraintsSoft(). The penalties act as for the soft state
   * limits (see setStateBoundPenalties()).
   * @param l1 Linear penalties, one per soft constraint (finite, non-negative).
   * @param l2 Quadratic penalties, one per soft constraint (finite,
   *   non-negative).
   * @throws std::logic_error if `num_terminal_constraints_soft` is zero.
   * @throws std::invalid_argument if a size is not
   *   `num_terminal_constraints_soft` or a penalty is negative or not finite.
   */
  void
  setTerminalConstraintPenalties(const Eigen::Ref<const Eigen::VectorXd>& l1,
                                 const Eigen::Ref<const Eigen::VectorXd>& l2);

  /**
   * @brief Set the slew-rate limits |u_k - u_{k-1}| <= slew_rate for
   *   k = 1, ..., T-1, the largest change of each input from one sample step
   *   to the next (units of the input per sample step, not per second).
   *
   *   The limit means the same in every SlewBoundMode; the mode only decides
   *   how it is enforced (Options::slew_bounds). The change from the
   *   previous input, u_0 - u_prev, has its own limit (setSlewRateInitial()).
   *   This function can only be called if `slew_bounds` is not Off. Must be
   *   called prior to `initializeSolver()`, but can also be called after if
   *   limits change between solves (which only updates QP vectors). Pass
   *   `inf` for an input without a limit.
   * @param slew_rate Slew-rate limit per input (size input_dim,
   *   non-negative).
   * @throws std::logic_error if `slew_bounds` is Off.
   * @throws std::invalid_argument if the size is wrong or a value is
   *   negative.
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setSlewRate(const Eigen::Ref<const Eigen::VectorXd>& slew_rate);

  /**
   * @brief Set the initial slew-rate limits |u_0 - u_prev| <= u0_slew, the
   *   largest change of the first sampled input from the previous input (see
   *   `setPreviousInput()`).
   *
   *   This function can only be called if `slew_initial_input` is enabled.
   *   Must be called prior to `initializeSolver()`, but can also be called
   *   after if limits change between solves.
   * @param u0_slew Initial slew-rate limit per input (size input_dim,
   *   non-negative).
   * @note The QP is updated in the next prepare() or solve(), which report
   *   update failures.
   */
  void setSlewRateInitial(const Eigen::Ref<const Eigen::VectorXd>& u0_slew);

  /**
   * @brief Set the previous input, which is used by the `slew_initial_input`
   *   constraint and the input rate cost (`input_rate_cost`). Defaults to
   * zeros, but should be set prior to first solve if a different value is
   * desired.
   *
   *   This value is automatically set to the next input after each solve that
   *   returns `Success` or `SolvedInaccurate`, so you really only need to call
   *   this function once before the first solve, or after a failed solve (which
   *   leaves it unchanged) if you apply an input other than the stored one.
   *
   *   This function can only be called if `slew_initial_input` is enabled or
   *   `input_rate_cost` is not Off.
   * @param u_prev Previous input vector.
   * @note The QP is updated in the next prepare() or solve().
   */
  void setPreviousInput(const Eigen::Ref<const Eigen::VectorXd>& u_prev);

  /// @brief Get state dimension.
  constexpr int getStateDim() const noexcept { return state_dim_; };
  /// @brief Get input dimension.
  constexpr int getInputDim() const noexcept { return input_dim_; };
  /// @brief Get number of horizon steps.
  constexpr int getHorizonSteps() const noexcept { return horizon_steps_; };
  /// @brief Get number of control points.
  constexpr int getNumControlPoints() const noexcept { return num_ctrl_pts_; };
  /// @brief Whether initializeSolver() has succeeded.
  bool isSolverInitialized() const noexcept { return solver_initialized_; }
  /// @brief The model sparsity passed to initializeSolver() (the default,
  /// ModelSparsity::InitialNonzeros, before it is called).
  ModelSparsity getModelSparsity() const noexcept { return model_sparsity_; }

  /// @brief Get the input trajectory parameterization.
  const Parameterization& getParameterization() const noexcept
  {
    return input_param_.parameterization();
  }

  /// @brief Get the options enabled at construction.
  const Options& getOptions() const noexcept { return opts_; }

  /**
   * @brief Get the diagonal of the state weight matrix Q.
   * @return Vector of size state_dim.
   * @throws std::logic_error if the states are not tracked.
   */
  Eigen::VectorXd getStateWeights() const;

  /**
   * @brief Get the terminal state weight matrix Q_f, diagonal or dense (see
   *   setStateWeightsTerminal()).
   *
   *   Assembled on each call, so it allocates.
   * @return Matrix of size state_dim x state_dim.
   */
  Eigen::MatrixXd getStateWeightsTerminal() const;

  /**
   * @brief Get the diagonal of the input weight matrix R.
   * @throws std::logic_error if `input_cost` is Off.
   * @return Vector of size input_dim.
   */
  Eigen::VectorXd getInputWeights() const;

  /**
   * @brief Get the diagonal of the input rate weight matrix R_rate.
   * @throws std::logic_error if `input_rate_cost` is Off.
   * @return Vector of size input_dim.
   */
  const Eigen::VectorXd& getInputRateWeights() const;

  /// @brief Get the lower input limit (-inf until setInputLimits()).
  const Eigen::VectorXd& getInputMin() const noexcept { return data_.u_min; }
  /// @brief Get the upper input limit (+inf until setInputLimits()).
  const Eigen::VectorXd& getInputMax() const noexcept { return data_.u_max; }

  /**
   * @brief Get the lower limits of the bounded states (-inf until
   *   setStateLimits()).
   * @throws std::logic_error if Options::state_bounds is Off.
   */
  const Eigen::VectorXd& getStateMin() const;

  /**
   * @brief Get the upper limits of the bounded states (+inf until
   *   setStateLimits()).
   * @throws std::logic_error if Options::state_bounds is Off.
   */
  const Eigen::VectorXd& getStateMax() const;

  /**
   * @brief Get the indices of the bounded states (Options::bounded_states, or
   *   every state when it is empty; none with StateBoundMode::Off).
   */
  const std::vector<int>& getBoundedStates() const noexcept
  {
    return bounded_states_;
  }

  /**
   * @brief Get the L1 penalties of the soft state limits (zero until
   *   setStateBoundPenalties()).
   * @throws std::logic_error if Options::state_bounds is not Soft.
   */
  const Eigen::VectorXd& getStateBoundL1Penalties() const;

  /**
   * @brief Get the L2 penalties of the soft state limits (zero until
   *   setStateBoundPenalties()).
   * @throws std::logic_error if Options::state_bounds is not Soft.
   */
  const Eigen::VectorXd& getStateBoundL2Penalties() const;

  /**
   * @brief Get the state matrix Hx of the hard general constraints (zero until
   *   setGeneralConstraintsHard()).
   * @throws std::logic_error if `num_general_constraints_hard` is zero.
   */
  const Eigen::MatrixXd& getGeneralConstraintStateMatrixHard() const;

  /**
   * @brief Get the state matrix Hx of the soft general constraints (zero until
   *   setGeneralConstraintsSoft()).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   */
  const Eigen::MatrixXd& getGeneralConstraintStateMatrixSoft() const;

  /**
   * @brief Get the input matrix Hu of the hard general constraints (zero until
   *   setGeneralConstraintsHard()).
   * @throws std::logic_error if `num_general_constraints_hard` is zero.
   */
  const Eigen::MatrixXd& getGeneralConstraintInputMatrixHard() const;

  /**
   * @brief Get the input matrix Hu of the soft general constraints (zero until
   *   setGeneralConstraintsSoft()).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   */
  const Eigen::MatrixXd& getGeneralConstraintInputMatrixSoft() const;

  /**
   * @brief Get the lower bounds of the hard general constraints (-inf until
   *   setGeneralConstraintsHard()).
   * @throws std::logic_error if `num_general_constraints_hard` is zero.
   */
  const Eigen::VectorXd& getGeneralConstraintMinHard() const;

  /**
   * @brief Get the lower bounds of the soft general constraints (-inf until
   *   setGeneralConstraintsSoft()).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getGeneralConstraintMinSoft() const;

  /**
   * @brief Get the upper bounds of the hard general constraints (+inf until
   *   setGeneralConstraintsHard()).
   * @throws std::logic_error if `num_general_constraints_hard` is zero.
   */
  const Eigen::VectorXd& getGeneralConstraintMaxHard() const;

  /**
   * @brief Get the upper bounds of the soft general constraints (+inf until
   *   setGeneralConstraintsSoft()).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getGeneralConstraintMaxSoft() const;

  /**
   * @brief Get the L1 penalties of the soft general constraints (zero until
   *   setGeneralConstraintPenalties()).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getGeneralConstraintL1Penalties() const;

  /**
   * @brief Get the L2 penalties of the soft general constraints (zero until
   *   setGeneralConstraintPenalties()).
   * @throws std::logic_error if `num_general_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getGeneralConstraintL2Penalties() const;

  /**
   * @brief Get the state matrix Hf of the hard terminal constraints (zero until
   *   setTerminalConstraintsHard()).
   * @throws std::logic_error if `num_terminal_constraints_hard` is zero.
   */
  const Eigen::MatrixXd& getTerminalConstraintMatrixHard() const;

  /**
   * @brief Get the state matrix Hf of the soft terminal constraints (zero until
   *   setTerminalConstraintsSoft()).
   * @throws std::logic_error if `num_terminal_constraints_soft` is zero.
   */
  const Eigen::MatrixXd& getTerminalConstraintMatrixSoft() const;

  /**
   * @brief Get the lower bounds of the hard terminal constraints (-inf until
   *   setTerminalConstraintsHard()).
   * @throws std::logic_error if `num_terminal_constraints_hard` is zero.
   */
  const Eigen::VectorXd& getTerminalConstraintMinHard() const;

  /**
   * @brief Get the lower bounds of the soft terminal constraints (-inf until
   *   setTerminalConstraintsSoft()).
   * @throws std::logic_error if `num_terminal_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getTerminalConstraintMinSoft() const;

  /**
   * @brief Get the upper bounds of the hard terminal constraints (+inf until
   *   setTerminalConstraintsHard()).
   * @throws std::logic_error if `num_terminal_constraints_hard` is zero.
   */
  const Eigen::VectorXd& getTerminalConstraintMaxHard() const;

  /**
   * @brief Get the upper bounds of the soft terminal constraints (+inf until
   *   setTerminalConstraintsSoft()).
   * @throws std::logic_error if `num_terminal_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getTerminalConstraintMaxSoft() const;

  /**
   * @brief Get the L1 penalties of the soft terminal constraints (zero until
   *   setTerminalConstraintPenalties()).
   * @throws std::logic_error if `num_terminal_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getTerminalConstraintL1Penalties() const;

  /**
   * @brief Get the L2 penalties of the soft terminal constraints (zero until
   *   setTerminalConstraintPenalties()).
   * @throws std::logic_error if `num_terminal_constraints_soft` is zero.
   */
  const Eigen::VectorXd& getTerminalConstraintL2Penalties() const;

  /**
   * @brief Get the slew-rate limit per sample step (+inf until
   *   setSlewRate()).
   * @throws std::logic_error if `slew_bounds` is Off.
   */
  const Eigen::VectorXd& getSlewRate() const;

  /**
   * @brief Get the initial input slew rate (+inf until setSlewRateInitial()).
   * @throws std::logic_error if `slew_initial_input` is not enabled.
   */
  const Eigen::VectorXd& getSlewRateInitial() const;

  /**
   * @brief Get the previous input used by the initial slew rate constraint
   *   and the input rate cost. Updated automatically after each solve that
   *   returns `Success` or `SolvedInaccurate`.
   * @throws std::logic_error if `slew_initial_input` is disabled and
   *   `input_rate_cost` is Off.
   */
  const Eigen::VectorXd& getPreviousInput() const;

  /**
   * @brief Get the reference state trajectory.
   * @return Stacked states of size state_dim * horizon_steps.
   */
  const Eigen::VectorXd& getReferenceStateTrajectory() const noexcept
  {
    return data_.x_ref;
  }

  /**
   * @brief Get the reference input control points.
   * @throws std::logic_error if `input_cost` is not ControlPoints.
   * @return Stacked control points of size input_dim * num_control_points.
   */
  const Eigen::VectorXd& getReferenceInputControlPoints() const;

  /**
   * @brief Get the reference sampled input trajectory.
   * @throws std::logic_error if `input_cost` is not Trajectory.
   * @return Stacked inputs of size input_dim * horizon_steps.
   */
  const Eigen::VectorXd& getReferenceInputTrajectory() const;

  /**
   * @brief Get the stacked linear state cost q_x,1, ..., q_x,T (zero until
   *   set).
   * @throws std::logic_error if `use_linear_cost` is false.
   */
  const Eigen::VectorXd& getLinearCostStateTrajectory() const;

  /**
   * @brief Get the stacked linear input cost q_u,0, ..., q_u,T-1 (zero until
   *   set).
   * @throws std::logic_error if `use_linear_cost` is false.
   */
  const Eigen::VectorXd& getLinearCostInputTrajectory() const;

  /**
   * @brief Get the output state matrix C (zero until setOutputMatrices()), or
   *   C_0, ..., C_T side by side with ModelVariation::TimeVarying.
   * @throws std::logic_error if the outputs are not tracked.
   */
  const Eigen::MatrixXd& getOutputStateMatrix() const;

  /**
   * @brief Get the output input matrix D (zero unless set with
   *   setOutputMatrices()), or D_0, ..., D_{T-1} side by side with
   *   ModelVariation::TimeVarying.
   * @throws std::logic_error if `use_output_feedthrough` is false.
   */
  const Eigen::MatrixXd& getOutputInputMatrix() const;

  /**
   * @brief Get the output state matrix C_k of horizon step k, as last set
   *   (the shared C unless ModelVariation::TimeVarying).
   * @param k Horizon step (0 <= k <= horizon_steps; k = T gives C_T).
   * @param C Output for C_k (num_outputs x state_dim).
   * @throws std::logic_error if the outputs are not tracked.
   * @throws std::invalid_argument if k is out of range or the size is wrong.
   */
  void getOutputMatrices(int k, Eigen::Ref<Eigen::MatrixXd> C) const;

  /**
   * @brief Get the output matrices C_k and D_k of horizon step k, as last set
   *   (the shared C and D unless ModelVariation::TimeVarying).
   * @param k Horizon step (0 <= k < horizon_steps).
   * @param C Output for C_k (num_outputs x state_dim).
   * @param D Output for D_k (num_outputs x input_dim).
   * @throws std::logic_error if `use_output_feedthrough` is false.
   * @throws std::invalid_argument if k is out of range or a size is wrong.
   */
  void getOutputMatrices(int k,
                         Eigen::Ref<Eigen::MatrixXd> C,
                         Eigen::Ref<Eigen::MatrixXd> D) const;

  /**
   * @brief Get the output weights W (ones until setOutputWeights()).
   * @throws std::logic_error if the outputs are not tracked.
   */
  const Eigen::VectorXd& getOutputWeights() const;

  /**
   * @brief Get the terminal output weights W_f (W unless set with
   *   setOutputWeightsTerminal()).
   * @throws std::logic_error if the outputs are not tracked.
   */
  const Eigen::VectorXd& getOutputWeightsTerminal() const;

  /**
   * @brief Get the stacked reference outputs y_ref,0, ..., y_ref,T (zero
   *   until set).
   * @throws std::logic_error if the outputs are not tracked.
   */
  const Eigen::VectorXd& getReferenceOutputTrajectory() const;

  /**
   * @brief Get the dual solution (Lagrange multipliers) of the QP from the
   *   previous solve: one value per row of the QP's constraint matrix A,
   *   in the order of getQPConstraintBlocks().
   *
   *   The values satisfy P z + q + A^T y = 0 at a solution (see getQP()), so
   *   y_i is positive when row i is at its upper bound, negative at its lower
   *   bound, and zero when inactive. They are the multipliers of the QP's
   *   cost, which is half the MPC cost. With a solver whose solutions are
   *   approximate (OSQP), they are approximate too; the
   *   SolveInfo::dual_residual of getSolveInfo() says how closely they
   *   satisfy the equation above. After a failed solve they are NaN or the
   *   solver's last iterate, like the primal solution (see solve()). With
   *   DAQP, call this before
   *   prepare() applies new data.
   *
   *   Precondition: initializeSolver() succeeded (not checked in Release).
   * @param y Output vector of size getNumQPConstraints().
   * @return False, leaving y unchanged, if the solver does not provide a dual
   *   solution (a custom QPSolver may not); true for OSQPSolver and
   *   DAQPSolver.
   * @throws std::invalid_argument if y does not have size
   *   getNumQPConstraints().
   */
  [[nodiscard]] bool getDualSolution(Eigen::Ref<Eigen::VectorXd> y) const;

  /**
   * @brief Get solver diagnostics from the last solve() (status, iterations,
   *   objective, residuals, and timing).
   *
   *   After a solve() that returned `UpdateFailed`, the solver fields still
   *   describe the previous solve, while `mpc_solve_time` covers the failed
   *   call. `prepare_time` covers the prepare() calls between the previous
   *   solve() and the last one.
   * @return SolveInfo with default values (status `NotInitialized`) before
   *   initializeSolver().
   */
  SolveInfo getSolveInfo() const noexcept
  {
    SolveInfo info{solver_ ? solver_->getSolveInfo() : SolveInfo{}};
    info.mpc_solve_time = mpc_solve_time_;
    info.prepare_time = prepare_time_;
    return info;
  }

  /**
   * @brief Make the next solve() start from zero instead of warm starting
   *   from the previous solution (an OSQP cold start; DAQP starts from an
   *   empty working set).
   *
   *   Useful after a solve that stopped early (`MaxIterReached` or
   *   `TimeLimitReached`), whose iterate may be far from the solution and
   *   would slow down the next solve. After a solve without a solution
   *   (`PrimalInfeasible`, `DualInfeasible`), OSQP already starts the next
   *   solve from zero. Does not change the
   *   problem data, the previous input, or the
   *   results returned by the solution getters. No-op before
   *   initializeSolver().
   */
  void resetWarmStart() noexcept
  {
    if (solver_)
      solver_->coldStart();
  }

  /**
   * @brief Get the QP cost matrix P (the Hessian of the QP objective), for
   *   analysis and debugging.
   *
   *   Reflects the matrix used by the last solve() or prepare(): setters do
   *   not change it, and model or weight changes are applied by the next
   *   prepare() or solve(). The return type may change if the internal QP
   *   storage changes.
   *
   *   The sparse formulation stores P in sparse form, so each call fills a
   *   dense copy (allocated at the first call); not intended for the control
   *   loop.
   *
   *   The solver reads only the upper triangle. For the condensed formulation
   *   this is the stored P, built by matrix products and so symmetric only up
   *   to round-off; for the sparse formulation the lower triangle is mirrored
   *   from the upper one, so it is exactly symmetric. getQP() returns an
   *   exactly symmetric P for both.
   * @return Reference to the QP cost matrix (full matrix), valid for the
   *   lifetime of this object; for the sparse formulation it is updated only
   *   by calls to this function.
   */
  const Eigen::MatrixXd& getQPCostMatrix() const;

  /**
   * @brief Debugging aid: check whether the current QP matrices fit the
   *   sparsity pattern fixed by initializeSolver().
   *
   *   Model, weight, or constraint matrix updates that add nonzeros outside
   *   that pattern are silently dropped by the solver, so the MPC solves a
   *   different problem than the one you set. Call this after prepare() or
   *   solve() (setters do not update the QP) to detect that. The sparse
   *   formulation's QP holds only the entries it tracks, so it always fits
   *   OSQP's pattern; instead, the model must be zero outside the tracked
   *   entries of Ad, Bd, C, and D (see ModelSparsity), which this also checks.
   * It scans the QP matrices, so avoid calling it in time-critical loops.
   * @return True if the model and the QP matrices fit the pattern, or if the
   *   solver is not initialized yet. False otherwise.
   */
  [[nodiscard]] bool isWithinSparsityPattern() const;

  /**
   * @brief Analysis aid: get the QP as last written by solve(), prepare(), or
   *   assembleQP(), for analysis, debugging, or handing to another solver.
   *
   *   Setters do not change it; to get the QP for the current settings and a
   *   given initial state without solving, use assembleQP(). Copies the QP,
   *   so not intended for the control loop.
   * @return The QP (see QuadraticProgram for its form).
   */
  QuadraticProgram getQP() const;

  /**
   * @brief Analysis aid: assemble the QP for the current settings and the
   *   initial state x0 without solving it, for analysis, debugging, or handing
   *   to another solver.
   *
   *   Works before or after initializeSolver() and needs the same setup
   *   (model, input limits, and the setters the options require). It does not
   *   send anything to the solver: the parts it writes are sent by the next
   *   prepare() or solve(), which therefore repeats the matrix work once. Not
   *   intended for the control loop.
   * @param x0 Initial state (state_dim).
   * @param qp Output QP (see QuadraticProgram); its storage is reused.
   * @throws std::logic_error if the setup required by initializeSolver() is
   *   missing.
   */
  void assembleQP(const Eigen::Ref<const Eigen::VectorXd>& x0,
                  QuadraticProgram& qp);

  /**
   * @brief The blocks of QP variables z, in order: "control_points" (input
   *   coefficients, the input_param layout), then for the sparse
   *   formulation "states" (x_1, ..., x_T, state_dim each), then the slacks
   *   of the soft constraints: "state_slacks" (one per bounded state),
   *   "general_slacks", and "terminal_slacks" (one per soft constraint).
   * Together they cover every variable. For analysis; allocates the list, so
   * not intended for the control loop.
   */
  std::vector<QPBlock> getQPVariableBlocks() const;

  /**
   * @brief The blocks of constraint rows of A, in order, listing only the
   *   blocks the options enable: "dynamics" (the sparse formulation's
   *   model rows),
   *   "input_bounds", "initial_slew", "slew_bounds", "state_bounds",
   *   "general_constraints" (the hard ones, rows per step, steps in order),
   *   "soft_general_constraints", "terminal_constraints" (the hard ones), and
   *   "soft_terminal_constraints". A soft block holds the upper rows, the
   *   lower rows, then the slack rows s >= 0. Together they cover every row.
   *   For analysis; allocates the list, so not intended for the control loop.
   */
  std::vector<QPBlock> getQPConstraintBlocks() const;

  /// @brief Number of QP variables (the size of z).
  int getNumQPVariables() const noexcept;

  /// @brief Number of QP constraint rows (the rows of A).
  int getNumQPConstraints() const noexcept;

  /// @brief The formulation chosen at construction.
  Formulation getFormulation() const noexcept { return formulation_; }

  /// @brief Name of the MPC class ("MPC"), as printed by print().
  virtual const char* getClassName() const noexcept { return "MPC"; }

protected:
  // Internal types (affine_mpc/detail), used by tests that read the QP; not
  // part of the stable API.
  using MPCData = detail::MPCData;
  using DataChange = detail::DataChange;
  using DataChangeSet = detail::DataChangeSet;
  using VectorParameterization = detail::VectorParameterization;

  const int state_dim_, input_dim_;
  const int horizon_steps_, num_ctrl_pts_;
  const int x_traj_dim_, u_traj_dim_, ctrls_dim_;
  const Options opts_;
  /// Maps the control points (first in the QP solution) to the inputs
  const VectorParameterization input_param_;
  /// Indices of the bounded states (see getBoundedStates())
  const std::vector<int> bounded_states_;
  Eigen::Map<const Eigen::VectorXd> solution_map_;

  /// The QP solver (null before initializeSolver())
  std::unique_ptr<QPSolver> solver_;

  /// @brief The MPC data set through the setters (read-only).
  const MPCData& data() const noexcept { return data_; }

  /// @brief Change categories not yet applied to the QP.
  DataChangeSet pendingChanges() const noexcept { return pending_; }

  /// @brief The internal QP builder (formulation, terms, and row layout).
  const detail::QPBuilder& qpBuilder() const noexcept;

  /// @brief The QP as last written (owned by the QP builder; see qpUpdateX0()).
  const detail::QP& qp() const noexcept;

  /**
   * @brief Bring the whole QP up to date for x0: apply the pending changes,
   *   then the x0-dependent terms, and push them to the solver. Before
   *   initializeSolver() this only assembles the QP.
   * @return False if a solver update failed (the failed changes stay pending).
   */
  bool qpUpdateX0(const Eigen::Ref<const Eigen::VectorXd>& x0);

private:
  // Throw std::logic_error from `func` if the cost is not enabled
  void requireStateCost(const char* func) const;
  void requireLinearCost(const char* func) const;
  void requireOutputCost(const char* func) const;
  void requireOutputInputs(const char* func) const;

  // Throw std::logic_error, naming the caller and the action, if a setter
  // that the solver or the options require has not been called
  void checkSetup(const char* caller, const char* action) const;
  // Apply the pending changes (x0-independent work) and push what changed to
  // the solver (except the parts applyX0() writes, which it pushes). Returns
  // false if a solver update failed, in which case the categories behind it
  // stay pending.
  bool applyPendingChanges();
  // Whether the model and Q_f are zero outside the entries the solver tracks
  // (true before initializeSolver())
  bool withinTrackedEntries() const;
  // Throw std::logic_error, naming the caller, unless the model variation is
  // one of the given ones (`allowed` names them for the message)
  void requireModelVariation(const char* caller,
                             bool allowed,
                             const char* allowed_names) const;
  // Throw std::invalid_argument, naming the caller, unless 0 <= k < T
  void validateStep(int k, const char* caller) const;
  // 0 <= k <= T, the steps of the output matrices C_k (with the terminal C_T)
  void validateOutputStep(int k, const char* caller) const;
  // With a time-varying model or offset: write one model to the steps from
  // first_step on (the model of step 0 may be passed with first_step 1)
  void setSharedModel(const Eigen::Ref<const Eigen::MatrixXd>& Ad,
                      const Eigen::Ref<const Eigen::MatrixXd>& Bd,
                      const Eigen::Ref<const Eigen::VectorXd>& wd,
                      int first_step = 0);
  // Whether an option uses the previous input u_prev
  bool usesPreviousInput() const noexcept
  {
    return opts_.slew_initial_input
           || opts_.input_rate_cost != InputRateCostMode::Off;
  }
  // Write the x0-dependent parts of the QP and push them to the solver.
  // Returns false if a solver update failed. Does no matrix work, so that
  // solve() after prepare() only updates vectors.
  bool applyX0(const Eigen::Ref<const Eigen::VectorXd>& x0);

  MPCData data_;
  DataChangeSet
      pending_; // categories changed since they were applied to the QP
  bool model_set_, model_from_continuous_, u_lims_set_, x_lims_set_;
  bool x_penalties_set_, output_set_, general_hard_set_, general_soft_set_;
  bool terminal_hard_set_, terminal_soft_set_;
  bool general_penalties_set_, terminal_penalties_set_;
  bool slew0_rate_set_, slew_rate_set_;
  bool solver_initialized_;
  ModelSparsity model_sparsity_; // passed to initializeSolver()
  double mpc_solve_time_; ///< duration of the last solve() call (seconds)
  double prepare_time_;   ///< prepare() time reported by the last solve() (s)
  double unsolved_prepare_time_; ///< prepare() time since the last solve() (s)
  Discretizer discretizer_;      // for setModelContinuous2Discrete()
  const Formulation formulation_;
  // owns and builds the QP
  std::unique_ptr<detail::QPBuilder> qp_builder_;
};

/**
 * @brief Stream the name of a formulation ("Condensed" or "Sparse").
 * @param os Output stream.
 * @param formulation Formulation value.
 * @return Reference to the output stream.
 */
std::ostream& operator<<(std::ostream& os, Formulation formulation);

/**
 * @brief Stream a detailed multiline summary of the MPC configuration.
 * @param os Output stream.
 * @param mpc MPC object to print.
 * @return Reference to the output stream.
 */
std::ostream& operator<<(std::ostream& os, const MPC& mpc);

/**
 * @brief Stream a detailed multiline summary of the MPC configuration.
 * @param os Output stream.
 * @param mpc MPC object to print.
 * @param capitalize_bools If true, print booleans as `True`/`False`.
 * @return Reference to the output stream.
 */
std::ostream&
print(std::ostream& os, const MPC& mpc, bool capitalize_bools = false);

/**
 * @brief Stream a compact one-line summary of the MPC configuration.
 * @param os Output stream.
 * @param mpc MPC object to print.
 * @param capitalize_bools If true, print booleans as `True`/`False`.
 * @return Reference to the output stream.
 */
std::ostream&
printInline(std::ostream& os, const MPC& mpc, bool capitalize_bools = false);

} // namespace affine_mpc

#endif // AFFINE_MPC_MPC_HPP
