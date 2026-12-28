"""构建可选的本地 pybind11 扩展到 build/，不修改仿真包。"""

from pathlib import Path
import subprocess
import sysconfig

import pybind11

root = Path(__file__).resolve().parents[1]
build = root / "build"
build.mkdir(exist_ok=True)
suffix = sysconfig.get_config_var("EXT_SUFFIX")
command = ["c++", "-O2", "-std=c++17", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror",
           "-I" + str(root / "cpp/include"), "-I" + pybind11.get_include(),
           "-I" + sysconfig.get_path("include"), str(root / "cpp/controllers/hover.cpp"),
           str(root / "cpp/bindings/hover.cpp"), "-o", str(build / ("cpp_control" + suffix))]
subprocess.run(command, check=True)
print(f"已构建 {build / ('cpp_control' + suffix)}")
