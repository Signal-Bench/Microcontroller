"""Compile/run the real control sources with driver stubs; no board required.

Uses CC, gcc, clang, or zig cc. On Windows without a host C compiler, a portable
compiler can be placed under build/host_tools with:
    python -m pip install --target build/host_tools ziglang==0.13.0
"""
import os
from pathlib import Path
import shlex
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent


def main():
    compiler = None
    if os.environ.get("CC"):
        compiler = shlex.split(os.environ["CC"], posix=os.name != "nt")
    else:
        for name in ("gcc", "clang", "zig"):
            path = shutil.which(name)
            if path:
                compiler = [path] + (["cc"] if name == "zig" else [])
                break
        if compiler is None:
            zig = ROOT / "build/host_tools/ziglang" / ("zig.exe" if os.name == "nt" else "zig")
            if zig.is_file():
                compiler = [str(zig), "cc"]
    if compiler is None:
        raise SystemExit("No host C compiler found; set CC or see this script's portable compiler instructions.")
    cases = [
        ("test_ble_control", [HERE / "test_ble_control.c"]),
        ("test_control_proto", [ROOT / "main/ble_control_tests/test_ble_control.c",
                                ROOT / "main/signalbench_ble_control_proto.c"]),
    ]
    for name, sources in cases:
        output = ROOT / "build" / (name + (".exe" if os.name == "nt" else ""))
        output.parent.mkdir(exist_ok=True)
        subprocess.run(compiler + ["-std=c11", "-Wall", "-Wextra", "-Werror", "-g",
                       "-I", str(HERE / "stubs"), "-I", str(ROOT / "main"),
                       *map(str, sources), "-o", str(output)], check=True)
        subprocess.run([str(output)], check=True)


if __name__ == "__main__":
    main()
