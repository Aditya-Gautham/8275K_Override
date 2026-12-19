"""Generate browser input tables from the active robot headers and LemLib curve."""
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent


def build_profile() -> dict:
    # The VS Code task can reopen an existing server. Refresh the profile on
    # page load if the robot inputs, configuration or LemLib curve changed.
    files = [HERE / "host/driver_profile.cpp", ROOT / "include/lemlib/driveCurve.hpp",
             ROOT / "src/lemlib/driveCurve.cpp"]
    for name in ("robot", "cascade", "subsystems"):
        files.extend(sorted((ROOT / "include" / name).rglob("*.hpp")))
    revision = hashlib.sha256()
    for path in files:
        revision.update(path.read_bytes())
    return _compile_profile(revision.digest())


@lru_cache(maxsize=1)
def _compile_profile(revision: bytes) -> dict:
    compiler = shutil.which("clang++") or shutil.which("g++")
    if not compiler:
        raise RuntimeError("Driver controls require a C++20 compiler (macOS: xcode-select --install)")
    with tempfile.TemporaryDirectory(prefix="8275k-driver-") as directory:
        binary = Path(directory) / "driver-profile"
        command = [compiler, "-std=c++20", "-I", HERE / "host/include", "-I", HERE / "host",
                   "-I", ROOT / "include", "-I", ROOT / "include/lemlib",
                   "-include", "lemlib/driveCurve.hpp", HERE / "host/driver_profile.cpp",
                   ROOT / "src/lemlib/driveCurve.cpp", "-o", binary]
        build = subprocess.run(command, capture_output=True, text=True, timeout=60)
        if build.returncode:
            raise RuntimeError("Driver profile compile failed:\n" + build.stderr[-4000:])
        output = subprocess.run([binary], check=True, capture_output=True, text=True, timeout=5)
        return json.loads(output.stdout)
