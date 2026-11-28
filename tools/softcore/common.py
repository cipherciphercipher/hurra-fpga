"""Shared plumbing for the soft-core feasibility scripts.

Everything here runs the pip-installed YoWASP tools from the Python
environment the script itself was started with, at below-normal priority, and
never installs or downloads anything.
"""

from __future__ import annotations

import ctypes
import json
import os
import shutil
import subprocess
import sys
import time
from importlib import metadata
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "out" / "softcore"
SCRIPTS = Path(sys.executable).parent
PLATFORM = "cynthion.gateware.platform:CynthionPlatformRev1D4"
#: LFE5U-12F in the Cynthion's package and speed grade, as the build passes it.
DEVICE_OPTIONS = ["--12k", "--package", "CABGA256", "--speed", "8"]
#: Cells nextpnr reports for this family, in the order the tables use.
CELLS = ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_RAMW", "DP16KD", "MULT18X18D")


def below_normal_priority() -> None:
    """Child processes inherit this, so the tools run below normal too."""
    if os.name == "nt":
        kernel = ctypes.windll.kernel32
        kernel.GetCurrentProcess.restype = ctypes.c_void_p
        kernel.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        kernel.SetPriorityClass(kernel.GetCurrentProcess(), 0x00004000)


def limit_memory(gigabytes: float) -> None:
    """Cap what this process and everything it starts may commit, together.

    A Windows job object with a job-wide memory limit: a compiler that runs
    away (clang needed 28 GB for the flattened simulator model) then fails
    with an out-of-memory error instead of starving the rest of the PC.
    """
    if os.name != "nt":
        return

    class BasicLimits(ctypes.Structure):
        _fields_ = [
            ("PerProcessUserTimeLimit", ctypes.c_int64),
            ("PerJobUserTimeLimit", ctypes.c_int64),
            ("LimitFlags", ctypes.c_uint32),
            ("MinimumWorkingSetSize", ctypes.c_size_t),
            ("MaximumWorkingSetSize", ctypes.c_size_t),
            ("ActiveProcessLimit", ctypes.c_uint32),
            ("Affinity", ctypes.c_size_t),
            ("PriorityClass", ctypes.c_uint32),
            ("SchedulingClass", ctypes.c_uint32),
        ]

    class ExtendedLimits(ctypes.Structure):
        _fields_ = [
            ("BasicLimitInformation", BasicLimits),
            ("IoInfo", ctypes.c_uint64 * 6),
            ("ProcessMemoryLimit", ctypes.c_size_t),
            ("JobMemoryLimit", ctypes.c_size_t),
            ("PeakProcessMemoryUsed", ctypes.c_size_t),
            ("PeakJobMemoryUsed", ctypes.c_size_t),
        ]

    kernel = ctypes.windll.kernel32
    kernel.CreateJobObjectW.restype = ctypes.c_void_p
    kernel.GetCurrentProcess.restype = ctypes.c_void_p
    kernel.SetInformationJobObject.argtypes = [
        ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32,
    ]  # fmt: skip
    kernel.AssignProcessToJobObject.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    job = kernel.CreateJobObjectW(None, None)
    limits = ExtendedLimits()
    limits.BasicLimitInformation.LimitFlags = 0x200  # JOB_OBJECT_LIMIT_JOB_MEMORY
    limits.JobMemoryLimit = int(gigabytes * (1 << 30))
    applied = kernel.SetInformationJobObject(job, 9, ctypes.byref(limits), ctypes.sizeof(limits))
    if not (job and applied and kernel.AssignProcessToJobObject(job, kernel.GetCurrentProcess())):
        raise SystemExit("error: could not apply the memory limit; not starting the compile")


def tool_environment(tree: Path = REPO) -> dict[str, str]:
    env = dict(os.environ)
    env["PATH"] = str(SCRIPTS) + os.pathsep + env.get("PATH", "")
    env["PYTHONPATH"] = str(tree / "src")
    env["LUNA_PLATFORM"] = PLATFORM
    # One solver thread each: results then do not depend on how busy the PC is.
    env.setdefault("OMP_NUM_THREADS", "1")
    return env


def toolchain() -> str:
    return (
        "yowasp-yosys "
        + metadata.version("yowasp-yosys")
        + ", yowasp-nextpnr-ecp5 "
        + metadata.version("yowasp-nextpnr-ecp5")
        + " (pip wheels, not the pinned OSS CAD Suite container)"
    )


def run(command: list[str], cwd: Path, env: dict[str, str] | None = None) -> tuple[int, str, float]:
    """Run one tool to completion; return its exit code, output and seconds."""
    env = env or tool_environment()
    # Windows resolves a bare program name against the PARENT's PATH, not the
    # one handed to the child, so find the tool in the child's PATH ourselves.
    command = [shutil.which(command[0], path=env["PATH"]) or command[0], *command[1:]]
    started = time.monotonic()
    result = subprocess.run(
        command, cwd=cwd, env=env, capture_output=True, text=True, errors="replace"
    )
    return result.returncode, result.stdout + result.stderr, time.monotonic() - started


def yosys(script: str, cwd: Path, log: Path) -> int:
    """Run a yosys script given as text; the full log goes to ``log``."""
    path = cwd / (log.stem + ".ys")
    path.write_text(script, encoding="utf-8", newline="\n")
    code, text, seconds = run(["yowasp-yosys", "-q", "-l", log.name, path.name], cwd)
    if code != 0:
        print(f"yosys failed ({seconds:.0f} s): {text[-1500:]}")
    return code


def cells_by_type(stat: dict) -> dict[str, int]:
    """Cell counts of one module (or of the design) from ``stat -json``."""
    return {name: int(count) for name, count in stat.get("num_cells_by_type", {}).items()}


def read_stat(path: Path) -> dict:
    """``tee -o file stat -json`` leaves log noise before the JSON object."""
    text = path.read_text(encoding="utf-8", errors="replace")
    return json.loads(text[text.index("{") :])


def summarise(cells: dict[str, int]) -> dict[str, int]:
    """Fold yosys' ECP5 cells into the three figures a person asks about.

    nextpnr counts logic as TRELLIS_COMB: one per LUT4, two per carry cell
    (CCU2C) and four per 16x4 distributed-RAM cell (which also takes one
    TRELLIS_RAMW). This adds yosys' cells up the same way, so it is an estimate
    of that number; the real one comes from place-and-route, after packing.
    """
    luts = cells.get("LUT4", 0)
    carries = cells.get("CCU2C", 0)
    ram = cells.get("TRELLIS_DPR16X4", 0)
    return {
        "lut4": luts,
        "carry": carries,
        "dist_ram": ram,
        "comb_estimate": luts + 2 * carries + 4 * ram,
        "ff": cells.get("TRELLIS_FF", 0),
        "ebr": cells.get("DP16KD", 0),
        "mult": cells.get("MULT18X18D", 0),
    }
