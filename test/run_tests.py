"""
Build and run the host tests without make (e.g. on Windows).
Same builds and order as test/Makefile.

    python test/run_tests.py              build + run everything
    python test/run_tests.py --csv        also write waveforms to test/out/
    python test/run_tests.py --plot       also plot the three-board run
                                          (test/out/parallel/parallel.png)

Compiler: $CC if set, else the first of cc, gcc, clang found on PATH,
else "python -m ziglang cc" (pip install ziglang).
"""
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "build"
EXE = ".exe" if os.name == "nt" else ""
CFLAGS = ["-std=c99", "-O2", "-Wall", "-Wextra", "-Wno-unknown-pragmas", "-D_DEFAULT_SOURCE"]
CTRL = ["../src/control/ctrl.c", "../src/control/droop.c"]
APP = ["../src/app/app_buck.c", "../src/app/app_inverter.c"]

BUILDS = [
    ("test_ctrl", ["test_ctrl.c", "../src/control/ctrl.c"], []),
    ("test_droop", ["test_droop.c"] + CTRL, []),
    ("sim_ol_f28379d", ["sim.c"] + APP + CTRL, ["-DCONTROL_MODE=0", "-DBOARD_SELECT=1"]),
    ("sim_cl_f28379d", ["sim.c"] + APP + CTRL, ["-DCONTROL_MODE=1", "-DBOARD_SELECT=1"]),
    ("sim_ol_drv8323rs", ["sim.c"] + APP + CTRL, ["-DCONTROL_MODE=0", "-DBOARD_SELECT=2"]),
    ("sim_cl_drv8323rs", ["sim.c"] + APP + CTRL, ["-DCONTROL_MODE=1", "-DBOARD_SELECT=2"]),
    ("sim_parallel", ["sim_parallel.c", "../src/app/app_inverter.c"] + CTRL,
     ["-DCONTROL_MODE=1", "-DBOARD_SELECT=2"]),
]


def compiler():
    if os.environ.get("CC"):
        return shlex.split(os.environ["CC"])
    for c in ("cc", "gcc", "clang"):
        if shutil.which(c):
            return [c]
    return [sys.executable, "-m", "ziglang", "cc"]


def main():
    csv = "--csv" in sys.argv or "--plot" in sys.argv
    cc = compiler()
    OUT.mkdir(exist_ok=True)
    libm = [] if os.name == "nt" else ["-lm"]
    rc = 0
    for name, srcs, defs in BUILDS:
        exe = OUT / (name + EXE)
        cmd = cc + CFLAGS + defs + ["-o", str(exe)] + srcs + libm
        if subprocess.run(cmd, cwd=HERE).returncode != 0:
            print(f"BUILD FAILED: {name}")
            rc = 1
            continue
        print(f"=== {name} ===", flush=True)
        args = [str(exe)]
        if csv and name.startswith("sim_"):
            d = HERE / "out" / name.replace("sim_", "")
            d.mkdir(parents=True, exist_ok=True)
            args.append(str(d))
        if subprocess.run(args, cwd=HERE).returncode != 0:
            rc = 1
    print("SOME TESTS FAILED" if rc else "ALL TESTS PASSED")
    if "--plot" in sys.argv:
        subprocess.run([sys.executable, str(HERE / "plot_parallel.py")], cwd=HERE)
    return rc


if __name__ == "__main__":
    sys.exit(main())
