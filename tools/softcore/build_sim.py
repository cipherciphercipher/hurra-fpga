"""Build the whole-system simulator: gateware and core as compiled C++.

    python tools/softcore/build_sim.py [--core vexriscv-imc] [--read direct] [--optimise=-O1]

Amaranth's own simulator cannot run a Verilog core, so the simulated system
(sim_top.py) is written out as RTLIL, joined with the core's Verilog by yosys
and translated to C++ with its CXXRTL backend; zig's clang compiles that and
the testbench harness (sim_harness.cc) into one DLL that run_e2e.py loads.
Every tool is one already in this Python environment.

The model is built with empty memories and the firmware is loaded into them
when a simulation starts, so a firmware change needs no rebuild. The model's
C++ is by far the slow part to compile; it is kept, and only recompiled when
the gateware (or the optimisation level) changes.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import subprocess
import sys
import time
from importlib import util
from pathlib import Path

from common import OUT, REPO, below_normal_priority, limit_memory, yosys

sys.path.insert(0, str(REPO / "src"))

from sim_top import write_rtlil  # noqa: E402

from hurra_cynthion.softcore_soc import CORES, core_source  # noqa: E402

HARNESS = Path(__file__).with_name("sim_harness.cc")


def cxxrtl_runtime() -> Path:
    spec = util.find_spec("yowasp_yosys")
    assert spec is not None and spec.origin is not None
    return Path(spec.origin).parent / "share" / "include" / "backends" / "cxxrtl" / "runtime"


#: How PicoRV32 is given a memory word; see softcore_soc.ControllerCore.
READ_PATHS = ("direct", "registered")


def build_name(core: str, read: str = "direct") -> str:
    """The directory name of one simulated build: the core, and its read path if not direct."""
    return core if read == "direct" else f"{core}-{read}"


def library_path(core: str, optimise: str = "-O1", read: str = "direct") -> Path:
    return OUT / "sim" / build_name(core, read) / f"sim{optimise}.dll"


#: The most the build may use, compiler included. The hierarchical model
#: needs a small fraction of this; the limit is there for when it does not.
MEMORY_LIMIT_GB = 12


def build(core: str, *, optimise: str = "-O1", read: str = "direct") -> Path:
    below_normal_priority()
    limit_memory(MEMORY_LIMIT_GB)
    work = OUT / "sim" / build_name(core, read)
    work.mkdir(parents=True, exist_ok=True)

    started = time.monotonic()
    write_rtlil(
        work / "sim_top.il", core=core, rom=b"", ram=b"", registered_read=read == "registered"
    )
    name, text = core_source(core)
    (work / name).write_text(text, encoding="utf-8", newline="\n")
    script = (
        f"read_verilog {name}\n"
        "read_rtlil sim_top.il\n"
        "hierarchy -check -top top\n"
        # Merge identical logic first. The map store's CRC-32 step uses its
        # running value three times per bit, and reaches yosys as 3^8 copies of
        # one expression; unmerged, that one function was 80% of the generated
        # C++ and clang needed more than 28 GB to compile it. Synthesis for the
        # FPGA merges the same way.
        "proc\n"
        "opt_expr\n"
        "opt_merge\n"
        "opt_clean\n"
        # -noflatten: one C++ function per module rather than one for everything.
        "write_cxxrtl -noflatten -header sim_top.cc\n"
    )
    if yosys(script, work, work / "cxxrtl.log") != 0:
        raise SystemExit(1)
    model = work / "sim_top.cc"
    print(f"yosys: {time.monotonic() - started:.0f} s, {model.stat().st_size // 1024} KB of C++",
          flush=True)  # fmt: skip

    env = dict(os.environ)
    cache = REPO / "out" / ".zig-cache"
    env["ZIG_GLOBAL_CACHE_DIR"] = str(cache / "global")
    env["ZIG_LOCAL_CACHE_DIR"] = str(cache / "local")
    compiler = [
        sys.executable, "-m", "ziglang", "c++", "-std=c++14", optimise,
        # zig adds undefined-behaviour checks and debug info of its own unless
        # told not to; on this much generated arithmetic they multiply the
        # compiler's memory use several times over.
        "-fno-sanitize=all", "-g0", "-fno-stack-protector",
        "-Wno-array-bounds", "-Wno-shift-count-overflow",
        f"-I{cxxrtl_runtime()}", f"-I{work}",
    ]  # fmt: skip

    def compile_step(arguments: list[str], what: str) -> None:
        began = time.monotonic()
        result = subprocess.run(
            [*compiler, *arguments], capture_output=True, text=True, env=env, cwd=work
        )
        if result.returncode != 0:
            raise SystemExit(f"{what} failed:\n{result.stdout[-3000:]}{result.stderr[-6000:]}")
        print(f"{what} ({optimise}): {time.monotonic() - began:.0f} s", flush=True)

    model_object = work / f"sim_top{optimise}.o"
    stamp = work / f"sim_top{optimise}.sha256"
    digest = hashlib.sha256(model.read_bytes() + (work / "sim_top.h").read_bytes()).hexdigest()
    if not (model_object.exists() and stamp.exists() and stamp.read_text() == digest):
        compile_step(["-c", str(model), "-o", str(model_object)], "compile the model")
        stamp.write_text(digest)
    else:
        print("the model is unchanged; reusing its object file", flush=True)

    library = library_path(core, optimise, read)
    compile_step(
        [
            "-shared",
            # Names of signals inside the core, for the instruction profile.
            "-DCORE_VEXRISCV" if core.startswith("vexriscv") else "-DCORE_PICORV32",
            str(HARNESS), str(model_object), "-o", str(library),
        ],
        "compile the harness and link",
    )  # fmt: skip
    return library


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--core", default="vexriscv-imc", choices=sorted(CORES))
    parser.add_argument("--read", default="direct", choices=READ_PATHS)
    parser.add_argument("--optimise", default="-O1")
    args = parser.parse_args()
    print(build(args.core, optimise=args.optimise, read=args.read))


if __name__ == "__main__":
    main()
