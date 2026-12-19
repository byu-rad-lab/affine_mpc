import argparse
from pathlib import Path
import pybind11_stubgen
import re
import sys
import shutil
import subprocess
import tempfile

sys.path = sys.path[1:]

debug = False

if debug:
    print("exe:", sys.executable)
    print("path:", sys.path)
    print()

parser = argparse.ArgumentParser(description="")
parser.add_argument(
    "--pkg-dir",
    type=str,
    help="Directory in which to load affine_mpc",
)
args = parser.parse_args()

if args.pkg_dir is not None:
    pkg_dir = Path(args.pkg_dir).resolve()
    if not pkg_dir.exists():
        print("Could not find ", pkg_dir)
    else:
        print(pkg_dir)
        sys.path.insert(0, str(pkg_dir))

try:
    import affine_mpc as ampc
except ImportError:
    print(
        "Could not find `affine_mpc`.",
        "Make sure it is installed and that --pkg-dir is correct.\n",
    )
    print(
        "Before trying to generate the stub file either:",
        '    pip install ".[dev]"',
        "    python python/custom_stubgen.py",
        "  OR:",
        "    pip install -r requirements/build.txt",
        "    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DAFFINE_MPC_BUILD_BINDINGS=ON",
        "    cmake --build build --parallel",
        "    cmake --install build --prefix install --component python_bindings",
        "    python python/custom_stubgen.py --pkg-dir=install",
        sep="\n",
    )
    exit(1)

pkg = "affine_mpc"
out_dir = Path(tempfile.gettempdir()).resolve()
stub_dir = out_dir / "stubs"


pybind11_stubgen.main(
    [
        "-o",
        stub_dir.as_posix(),
        pkg,
        "--numpy-array-use-type-var",
        # "--numpy-array-wrap-with-annotated",
        "--enum-class-locations",
        "Mode$:MPCLogger",
        "--enum-class-locations",
        "StreamType$:MPCLogger",
        "--enum-class-locations",
        "ModelSparsity$:affine_mpc._bindings",
        "--enum-class-locations",
        "StateBoundMode$:affine_mpc._bindings",
        "--enum-class-locations",
        "InputBoundMode$:affine_mpc._bindings",
        "--enum-class-locations",
        "SlewBoundMode$:affine_mpc._bindings",
        "--enum-class-locations",
        "StateOutputCostMode$:affine_mpc._bindings",
        "--enum-class-locations",
        "InputCostMode$:affine_mpc._bindings",
        "--enum-class-locations",
        "InputRateCostMode$:affine_mpc._bindings",
        "--enum-class-locations",
        "Formulation$:affine_mpc._bindings",
        "--enum-class-locations",
        "ModelVariation$:affine_mpc._bindings",
    ]
)

stub_file = stub_dir / pkg / "_bindings.pyi"
repo_stub_file = Path(__file__).parent / pkg / "_bindings.pyi"

if debug:
    print("exists:", stub_dir.exists())
    print("out_dir:", stub_dir.exists())
    for entry in stub_dir.iterdir():
        print(entry.name)
    print()

    print(pkg)
    for entry in stub_file.parent.iterdir():
        print(entry.name)
    print()

    print("stub_file:", stub_file)
    print("exists:", stub_file.exists())

with open(stub_file, "r", encoding="utf-8") as f:
    content = f.read()
content = re.sub(r"from __future__ import annotations", "", content)
# content = re.sub(
#     r"import numpy",
#     "import numpy as np\nfrom numpy.typing import NDArray",
#     content,
#     count=1,
# )
if not re.search(r"^import os$", content, flags=re.MULTILINE):
    content = re.sub(
        r"import typing",
        "import typing\nimport os",
        content,
        count=1,
    )
# pybind11-stubgen 3 copies the unannotated runtime Enum.__new__ into every
# enum, which hides typeshed's typed signature from type checkers.
content = re.sub(
    r"^[ \t]*@classmethod\n[ \t]*def __new__\(cls, value\):\n[ \t]*\.\.\.\n",
    "",
    content,
    flags=re.MULTILINE,
)
content = re.sub("PathLike ", "PathLike[str] ", content)
# content = re.sub("typing.SupportsInt . typing.SupportsIndex", "int", content)
content = re.sub(" . typing.SupportsIndex", "", content)
content = re.sub("typing.SupportsInt", "int", content)
content = re.sub("typing.SupportsFloat", "float", content)
content = re.sub(r"M = .*\nN = .*", "", content)
content = re.sub(
    r"tuple\[M,[^,]*, numpy\.dtype\[numpy\.float64\]", "numpy.float64", content
)
# content = re.sub(r"numpy\.ndarray", "NDArray", content)
# content = re.sub(r" = \.\.\.", " = numpy.empty(0)", content)
content = re.sub(r"import affine_mpc\n", "", content)
content = re.sub(r"Options = \.\.\.", "Options = Options()", content)
content = re.sub(r"OSQPSettings = \.\.\.", "OSQPSettings = OSQPSettings()", content)
content = re.sub(
    r"Formulation = \.\.\.", "Formulation = Formulation.Condensed", content
)

## put stub file in build folder and install it
# with open(stub_file, "w", encoding="utf-8") as f:
#     f.write(content)

## put stub file in repo and commit it
with open(repo_stub_file, "w", encoding="utf-8") as f:
    f.write(content)

# Format with the black command line, which reads pyproject.toml (line length,
# and the target Python versions from requires-python) as for every other file
black = subprocess.run(
    [sys.executable, "-m", "black", "-q", str(repo_stub_file)], check=False
)
if black.returncode != 0:
    print("black failed or is not installed; the stub is not formatted!")
print("Stub file written to:", repo_stub_file)

shutil.rmtree(stub_dir)
