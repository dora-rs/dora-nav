"""CMake opt-in must not require Cargo from existing core configurations."""
import shutil
import subprocess
from pathlib import Path

import pytest

MODULE = Path(__file__).resolve().parents[1]
ROOT = MODULE.parents[2]
CMAKE = shutil.which("cmake")
pytestmark = pytest.mark.skipif(not CMAKE, reason="cmake is not installed")


def test_fast_lio_standalone_reports_missing_sdk(tmp_path):
    result = subprocess.run([CMAKE, "-S", str(MODULE), "-B", str(tmp_path / "build"),
                             "-DDORA_ROOT=" + str(tmp_path / "missing")], capture_output=True, text=True)
    assert result.returncode != 0
    assert "Dora C node API" in result.stdout + result.stderr


def test_existing_core_configures_with_fast_lio_disabled_without_cargo(tmp_path):
    sdk = tmp_path / "sdk" / "lib"
    sdk.mkdir(parents=True)
    (sdk / "libdora_node_api_c.a").write_bytes(b"!<arch>\n")
    package = tmp_path / "json-package"
    package.mkdir()
    (package / "nlohmann_jsonConfig.cmake").write_text(
        "if(NOT TARGET nlohmann_json::nlohmann_json)\n"
        " add_library(nlohmann_json::nlohmann_json INTERFACE IMPORTED)\nendif()\n")
    args = [CMAKE, "-S", str(ROOT), "-B", str(tmp_path / "build"),
            "-DDORA_ROOT=" + str(sdk.parent), "-Dnlohmann_json_DIR=" + str(package),
            "-DCARGO_EXECUTABLE=" + str(tmp_path / "no-cargo")]
    for option in ("DRIVER", "CHASSIS", "LOCALIZATION", "ODOMETRY", "MAPPING", "GLOBAL_PLANNER",
                   "LOCAL_PLANNER", "GOAL_PUBLISHER", "PERCEPTION", "VISUALIZATION", "SAFETY", "SIM2D"):
        args.append("-DBUILD_" + option + "=OFF")
    result = subprocess.run(args, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    cache = (tmp_path / "build" / "CMakeCache.txt").read_text()
    assert "BUILD_FAST_LIO:BOOL=OFF" in cache
