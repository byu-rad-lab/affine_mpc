#include "affine_mpc_py_module.hpp"

#include <pybind11/eigen.h>
#include <pybind11/native_enum.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl/filesystem.h>

#include "affine_mpc/mpc_logger.hpp"

namespace affine_mpc_py {
namespace ampc = affine_mpc;
namespace py = pybind11;


void moduleAddMpcLogger(py::module& m)
{
  py::class_<ampc::MPCLogger> log(m, "MPCLogger",
                                  R"doc(
High-performance binary logger for MPC data and metadata.

Uses a "write-raw, pack-later" strategy to support high logging frequencies.
Per-step data is always written to raw binary payload files during logging.
Finalization then either keeps those raw payloads with recovery metadata,
converts them to standalone `.npy` files, or packages them into a single `.npz`
archive. Metadata is stored in a YAML file.

The logger is designed to be used within a simulation or control loop. It
provides a convenience method to automatically extract and stride trajectories
from an MPC object.
                                   )doc");

  py::native_enum<ampc::MPCLogger::Mode>(
      log, "Mode", "enum.Enum",
      "Controls how logged payloads are finalized after raw binary capture.")
      .value("RawRecoverable", ampc::MPCLogger::Mode::RawRecoverable,
             "Write each data array into 2 files: a NPY header (`.npyh`) + "
             "binary (`.bin`). Also write a `data_info.yaml` with readable "
             "header information, and the metadata to `meta.npz`.")
      .value("Npy", ampc::MPCLogger::Mode::Npy,
             "Write each data array to a NPY (`.npy`) file, and the metadata "
             "to `meta.npz`.")
      .value(
          "NpzUncompressed", ampc::MPCLogger::Mode::NpzUncompressed,
          "Write all data arrays into a single uncompressed NPZ (`.npz`) file.")
      .value(
          "NpzCompressed", ampc::MPCLogger::Mode::NpzCompressed,
          "Write all data arrays into a single compressed NPZ (`.npz`) file.")
      .finalize();

  py::native_enum<ampc::MPCLogger::StreamType>(
      log, "StreamType", "enum.Enum",
      "The element type of a custom stream (see addStream()).")
      .value("Float64", ampc::MPCLogger::StreamType::Float64,
             "float64 values (the default).")
      .value("Int64", ampc::MPCLogger::StreamType::Int64,
             "int64 values, e.g. counts, flags, or indices.")
      .finalize();

  log.def(py::init<const ampc::MPC* const, const std::filesystem::path&, double,
                   int, bool, const std::string&, ampc::MPCLogger::Mode>(),
          R"doc(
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
          )doc",
          py::arg("mpc"), py::arg("save_dir"), py::arg("ts"),
          py::arg("prediction_stride") = 1,
          py::arg("log_control_points") = false, py::arg("save_name") = "log",
          py::arg("mode") = ampc::MPCLogger::Mode::NpzCompressed,
          py::keep_alive<1, 2>());

  log.def("logStep", &ampc::MPCLogger::logStep,
          R"doc(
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
          )doc",
          py::arg("t"), py::arg("x0"), py::arg("loop_time") = -1.0);

  log.def("addStream", &ampc::MPCLogger::addStream,
          R"doc(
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
          )doc",
          py::arg("name"), py::arg("size"),
          py::arg("type") = ampc::MPCLogger::StreamType::Float64);

  log.def("setStream",
          py::overload_cast<int, const Eigen::Ref<const Eigen::VectorXd>&>(
              &ampc::MPCLogger::setStream),
          R"doc(
Set a stream's values for the next logStep().

Args:
    stream: Handle returned by addStream().
    values: The stream's `size` values (a 1D array), or a number for a stream
        of size 1.

Raises:
    ValueError: If the handle or the size is wrong, or an Int64 value is not
        finite or out of the int64 range.
          )doc",
          py::arg("stream"), py::arg("values"));
  log.def("setStream",
          py::overload_cast<int, double>(&ampc::MPCLogger::setStream),
          "Set the value of a stream of size 1 (see the overload above).",
          py::arg("stream"), py::arg("values"));

  log.def(
      "addMetadata",
      [](ampc::MPCLogger& self, const std::string& key, py::object value,
         int precision) {
        if (py::isinstance<py::bool_>(value)
            || py::isinstance<py::int_>(value)) {
          self.addMetadata(key, value.cast<int>(), precision);
        } else if (py::isinstance<py::float_>(value)) {
          self.addMetadata(key, value.cast<double>(), precision);
        } else if (py::isinstance<py::str>(value)) {
          self.addMetadata(key, value.cast<std::string>(), precision);
        } else if (!py::isinstance<py::str>(value)
                   && !py::isinstance<py::bytes>(value)
                   && py::isinstance<py::sequence>(value)) {
          py::array_t<double, py::array::c_style | py::array::forcecast> arr{
              value};
          py::array squeezed = arr.squeeze();
          if (squeezed.ndim() != 1)
            throw py::type_error("metadata arrays/sequences must be 1D");
          self.addMetadata(key, py::cast<Eigen::VectorXd>(squeezed), precision);
        } else {
          throw py::type_error("value must be an int, float, string, or 1D "
                               "numeric sequence/array");
        }
      },
      R"doc(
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
      )doc",
      py::arg("key"), py::arg("value"), py::arg("precision") = -1);

  log.def("captureMPCSnapshot", &ampc::MPCLogger::captureMPCSnapshot,
          R"doc(
Manually capture a snapshot of an MPC object's current parameters.

This is called automatically in the constructor, but can be re-called if the
limits are updated during the simulation.
          )doc");

  log.def("finalize", &ampc::MPCLogger::finalize,
          R"doc(
Finalize the logger output according to the configured logging mode.

This operation involves file I/O and should be called after the simulation
loop ends. Raw payloads are preserved on failure to support recovery.
          )doc");

  log.def("writeParamFile", &ampc::MPCLogger::writeParamFile,
          R"doc(
Write the internal metadata map to a YAML file within save_dir.

Args:
    filename: Output filename (should end with .yaml or .yml); empty (the
        default) writes <save_name>_params.yaml, the file finalize() writes.
          )doc",
          py::arg("filename") = "");
}

} // namespace affine_mpc_py
