"""
Affine MPC module.
"""

try:
    from ._version import __version__
except ModuleNotFoundError:
    print(
        "_version not found. Must install with pip to get _version.",
        "Setting __version__ to 0.0.0",
    )
    __version__ = "0.0.0"

from ._bindings import (
    Options,
    StateCostMode,
    InputCostMode,
    OutputCostMode,
    StateBoundMode,
    InputBoundMode,
    SlewBoundMode,
    ModelVariation,
    ModelSparsity,
    Parameterization,
    QPBlock,
    QuadraticProgram,
    Discretizer,
    solveDARE,
    OSQPSettings,
    DAQPSettings,
    hasDAQP,
    SolveStatus,
    SolveInfo,
    Formulation,
    MPC,
    MPCLogger,
)
from .log import MPCLog, load_log

__all__ = [
    "Options",
    "StateCostMode",
    "InputCostMode",
    "OutputCostMode",
    "StateBoundMode",
    "InputBoundMode",
    "SlewBoundMode",
    "ModelVariation",
    "ModelSparsity",
    "Parameterization",
    "QPBlock",
    "QuadraticProgram",
    "Discretizer",
    "solveDARE",
    "OSQPSettings",
    "DAQPSettings",
    "hasDAQP",
    "SolveStatus",
    "SolveInfo",
    "Formulation",
    "MPC",
    "MPCLogger",
    "MPCLog",
    "load_log",
]
