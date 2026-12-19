#ifndef AFFINE_MPC_MPC_LOGGER_HPP
#define AFFINE_MPC_MPC_LOGGER_HPP

/**
 * @file mpc_logger.hpp
 * @brief Defines the MPCLogger class for logging MPC data.
 *
 * The logger is designed to be flexible in how it captures and finalizes data,
 * allowing users to choose between raw recoverable payloads, standalone NPY
 * files, or single NPZ archives based on their needs and constraints.
 */

#include <Eigen/Core>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <variant>
#include <vector>

#include "affine_mpc/detail/vector_parameterization.hpp"
#include "affine_mpc/mpc.hpp"

namespace affine_mpc {

class NpzWriter;

/**
 * @class MPCLogger
 * @brief High-performance binary logger for MPC data and metadata.
 *
 *   Uses a "write-raw, pack-later" strategy to support high logging
 *   frequencies. Per-step data is always written to raw binary payload files
 *   during logging. Finalization then either keeps those raw payloads with
 *   recovery metadata, converts them to standalone `.npy` files, or packages
 *   them into a single `.npz` archive. Metadata is stored as `meta_*` arrays
 *   in that archive, or in a `meta.npz` in the `.npy` and raw directories, and
 *   in a YAML file for reading.
 *
 *   The logger is designed to be used within a simulation or control loop. It
 *   provides a convenience method to automatically extract and stride
 *   trajectories from an MPC object.
 */
class MPCLogger
{
public:
  /**
   * @brief Controls how logged payloads are finalized after raw binary capture.
   *
   *   - RawRecoverable: Write each data array to 2 files: a NPY header
   *     (`.npyh`) + binary (`.bin`). Also write a `data_info.yaml` with
   *     readable header information, and the metadata to `meta.npz`.
   *   - Npy: Write each data array to a NPY (`.npy`) file, and the metadata
   *     to `meta.npz`.
   *   - NpzUncompressed: Write all data arrays into a single uncompressed NPZ
   *     (`.npz`) file.
   *   - NpzCompressed: Write all data arrays into a single compressed NPZ
   *     (`.npz`) file.
   */
  enum class Mode
  {
    RawRecoverable,  ///< Writes `*.bin`, `*.npyh`, and `data_info.yaml`
    Npy,             ///< Writes `*.npy`
    NpzUncompressed, ///< Writes uncompressed `.npz`
    NpzCompressed,   ///< Writes compressed `.npz`
  };

  using MetadataValue = std::
      variant<int, double, std::string, Eigen::VectorXd, std::vector<double>>;

  /**
   * @brief Construct an MPCLogger for a given MPC instance; the logger is
   *   linked to this single MPC instance.
   *
   *   IMPORTANT: The logger does not own the MPC object; the MPC instance must
   *   outlive the logger.
   *
   *   The logger automatically captures a snapshot of the MPC object's current
   *   parameters (dimensions, options, parameterization, and limits) at
   *   construction. If the limits change later, call captureMPCSnapshot().
   *   Weights and other settings are not logged; record them with
   *   addMetadata() if needed.
   *
   * @param mpc The MPC object from which to log parameters.
   * @param save_dir Directory to save log files. Created if it doesn't exist.
   * @param ts Model propagation time step used to align predicted trajectories
   *   in time.
   * @param prediction_stride Factor to downsample predicted trajectories.
   *   - 0: Log only the current step (minimal mode).
   *   - 1: Log every step of the horizon.
   *   - K: Log every K-th step of the horizon.
   *   Note: The terminal state (T) is always included if prediction_stride > 0.
   * @param log_control_points If true, logs control points of the parameterized
   *   input trajectory instead of the evaluated dense input trajectory. The
   *   reference inputs (`ref_inputs`, logged with an input cost) take the same
   *   form; with InputCostMode::Trajectory the reference is sampled, so it is
   *   not logged with control points.
   * @param save_name Base name for the output artifact(s) (default: "log").
   * @param mode Finalization output mode. Raw payload files are always staged
   *   under `<save_name>_raw/` during logging, next to `params.yaml`,
   *   `meta.npz`, and `staging_info.yaml` (the shape of one row of each
   *   payload), which are written at construction so a log that is never
   *   finalized can still be loaded.
   *   - RawRecoverable: saves data `*.bin`, NPY header info `*.npyh`,
   *     readable header info `data_info.yaml`, `meta.npz`, and `params.yaml`
   *     all to `<save_name>_raw/`.
   *   - NPY: saves `*.npy` data arrays and `meta.npz` to `<save_name>_npy/`.
   *   - NpzUncompressed: saves all data into an uncompressed `<save_name>.npz`.
   *   - NpzCompressed: saves all data into a compressed `<save_name>.npz`.
   *
   *   The NPY and NPZ modes also write the metadata to
   *   `<save_name>_params.yaml` in `save_dir`.
   *
   *   NPZ output is limited by ZIP32 size bounds of about 4 GiB. If NPZ
   *   finalization exceeds those limits, the logger falls back to NPY output
   *   and preserves raw recoverable payloads on failure.
   */
  MPCLogger(const MPC* const mpc,
            const std::filesystem::path& save_dir,
            double ts,
            int prediction_stride = 1,
            bool log_control_points = false,
            const std::string& save_name = "log",
            Mode mode = Mode::NpzCompressed);

  /**
   * @brief Destructor. Calls finalize() if the logger has not been finalized
   *   yet.
   */
  virtual ~MPCLogger();

  /**
   * @brief Log a single step of data, automatically fetching trajectories and
   *   references from the provided MPC object with applied striding logic.
   *
   * @param t Current simulation time (time of solve).
   * @param x0 Current state at time t (same as provided to solve() since
   *   MPC does not store this).
   * @param loop_time Optional user-measured time (seconds), e.g. of the whole
   *   control loop iteration on hardware. Logged as `loop_time` (-1 when not
   *   provided). The `mpc_solve_time`, `qp_solve_time`, `prepare_time`,
   *   `status`, and `iterations` of the last solve (see SolveInfo) are logged
   *   automatically. With tracked outputs, the predicted outputs
   *   (y_k = C_k x_k + D_k u_k, and y_T = C_T x_T) and their references are
   *   logged as `outputs` and `ref_outputs` at the logged prediction steps.
   * @throws std::logic_error if the MPC solver has not been initialized.
   * @throws std::invalid_argument if x0 does not have size state_dim.
   */
  void logStep(double t,
               const Eigen::Ref<const Eigen::VectorXd>& x0,
               double loop_time = -1.0);

  /**
   * @brief Add or overwrite custom metadata to be saved in both the binary
   *   output and the YAML metadata file.
   *
   *   User-added metadata is preserved in the order it was added and appears
   *   after the automatic MPC snapshot in the output files.
   *
   * @param key Unique identifier for the metadata entry.
   * @param value The value to store (int, double, string, or VectorXd).
   * @param precision Optional decimal precision for floating point output in
   *   YAML. -1 uses default precision (6 significant digits); the binary
   *   output is always exact.
   * @throws std::invalid_argument if key is one the logger writes itself
   *   (such as `ts`, `u_max`, or `opt_input_cost`).
   */
  void addMetadata(const std::string& key,
                   const MetadataValue& value,
                   int precision = -1);

  /**
   * @brief Manually capture a snapshot of an MPC object's current parameters.
   *
   *   This is called automatically in the constructor, but can be re-called if
   *   the limits are updated during the simulation.
   */
  void captureMPCSnapshot();

  /**
   * @brief Finalize the logger output according to the configured logging mode.
   *
   *   This operation involves file I/O and should be called after the
   *   simulation loop ends. Raw payloads are preserved on failure to support
   *   recovery.
   */
  void finalize();

  /**
   * @brief Write the internal metadata map to a YAML file within `save_dir`.
   * @param filename Output filename (should end with .yaml or .yml); empty
   *   (the default) writes `<save_name>_params.yaml`, the file finalize()
   *   writes.
   */
  void writeParamFile(const std::filesystem::path& filename = {});

private:
  struct MetadataEntry
  {
    MetadataValue value;
    int precision = -1;
  };

  struct PayloadEntry
  {
    std::string name;
    std::filesystem::path data_path;
    std::filesystem::path header_path;
    std::vector<size_t> shape;
  };

  void initRawFiles();
  void closeRawFiles();
  std::vector<PayloadEntry> buildPayloadEntries() const;
  void cleanupRawDirectory() const;
  void finalizeRawRecoverable(const std::vector<PayloadEntry>& payloads);
  void finalizeNpy(const std::vector<PayloadEntry>& payloads);
  void finalizeNpz(const std::vector<PayloadEntry>& payloads, bool compress);
  void writeNpzFromPayloads(const std::vector<PayloadEntry>& payloads,
                            const std::filesystem::path& npz_path,
                            bool compress) const;
  void writeNpyOutputs(const std::vector<PayloadEntry>& payloads,
                       const std::filesystem::path& npy_dir) const;
  void writeDataInfoFile(const std::vector<PayloadEntry>& payloads,
                         const std::filesystem::path& data_info_path) const;
  void
  writeStagingInfoFile(const std::vector<PayloadEntry>& payloads,
                       const std::filesystem::path& staging_info_path) const;
  void writeParamFileToPath(const std::filesystem::path& path) const;
  void setBuiltinMetadata(const std::string& key, const MetadataValue& value);
  void setMetadata(const std::string& key,
                   const MetadataValue& value,
                   int precision);
  void writeMetaNpzFile(const std::filesystem::path& path) const;
  void addMetadataEntries(NpzWriter& writer) const;
  void logOutputs(Eigen::Index i, int k, bool feedthrough);
  void writeStep(double t);

  std::filesystem::path rawDirPath() const;
  std::filesystem::path rawDataPath(const std::string& name) const;
  std::filesystem::path rawHeaderPath(const std::string& name) const;
  std::filesystem::path npyDirPath() const;
  std::filesystem::path npzPath() const;
  std::filesystem::path paramFilePath() const;

  const MPC* const mpc_;
  const int state_dim_, input_dim_, horizon_steps_, num_ctrls_, spline_degree_;
  const detail::VectorParameterization
      input_param_; // evaluates reference inputs
  const double ts_;
  const int prediction_stride_;
  const bool log_control_points_;
  // whether ref_inputs is logged (with an input cost), and whether as control
  // points (InputCostMode::ControlPoints with log_control_points) rather than
  // at the strided steps, like ref_states
  const bool log_ref_inputs_;
  const bool ref_inputs_control_points_;
  // outputs and ref_outputs are logged when positive (tracked outputs)
  const int num_outputs_;
  const Mode logging_mode_;

  std::vector<int> strided_k_;
  Eigen::Index logged_x_dim_, logged_u_dim_, logged_ref_u_dim_, logged_y_dim_;

  std::filesystem::path save_dir_;
  std::string save_name_;
  bool is_finalized_;
  size_t num_logged_steps_;

  std::vector<std::string> metadata_keys_;
  std::map<std::string, MetadataEntry> metadata_registry_;

  double loop_time_, mpc_solve_time_, qp_solve_time_, prepare_time_;
  // stored as doubles, like every payload
  double status_, iterations_;
  Eigen::VectorXd x_traj_buf_, u_traj_buf_;
  Eigen::VectorXd states_out_buf_, inputs_out_buf_;
  Eigen::VectorXd ref_states_out_buf_, ref_inputs_out_buf_;
  Eigen::VectorXd outputs_out_buf_, ref_outputs_out_buf_;

  std::ofstream time_bin_;
  std::ofstream loop_time_bin_;
  std::ofstream mpc_solve_time_bin_;
  std::ofstream qp_solve_time_bin_;
  std::ofstream prepare_time_bin_;
  std::ofstream status_bin_;
  std::ofstream iterations_bin_;
  std::ofstream states_bin_;
  std::ofstream inputs_bin_;
  std::ofstream ref_states_bin_;
  std::ofstream ref_inputs_bin_;
  std::ofstream outputs_bin_;
  std::ofstream ref_outputs_bin_;
};

} // namespace affine_mpc

#endif // AFFINE_MPC_MPC_LOGGER_HPP
