"""Synthesise candidate CPU cores on their own for the ECP5 and count cells.

    python tools/softcore/core_cost.py [name ...]

Each core is read as Verilog and run through ``synth_ecp5`` with its own ports
as the top level, so nothing around it can be shared or trimmed. That makes
this a size for comparing cores with each other. What a core costs inside the
full design comes from place-and-route (``softcore_pnr.py``).

Cores are only read from files already on this PC: the VexRiscv builds that
ship inside the installed ``luna-soc`` package, and anything placed by hand
under ``out/softcore/cores/`` (see the CORES table).
"""

from __future__ import annotations

import sys
from importlib import util
from pathlib import Path

from common import OUT, below_normal_priority, cells_by_type, read_stat, summarise, toolchain, yosys


def _luna_soc_vexriscv() -> Path:
    spec = util.find_spec("luna_soc")
    assert spec is not None and spec.origin is not None, "luna-soc is not installed"
    return Path(spec.origin).parent / "gateware" / "cpu" / "verilog" / "vexriscv"


VEX = _luna_soc_vexriscv()
LOCAL = OUT / "cores"

#: name -> (top module, source files, yosys parameter overrides, note)
CORES: dict[str, tuple[str, list[Path], dict[str, int], str]] = {
    "vexriscv-imc": ("VexRiscv", [VEX / "vexriscv_imc.v"], {}, "luna-soc 0.3.2, RV32IMC, icache"),
    "vexriscv-cynthion": (
        "VexRiscv",
        [VEX / "vexriscv_cynthion.v"],
        {},
        "luna-soc 0.3.2, RV32IMAC, icache + dcache (what Cynthion's own SoC uses)",
    ),
    "vexriscv-cynthion+jtag": (
        "VexRiscv",
        [VEX / "vexriscv_cynthion+jtag.v"],
        {},
        "the same with the JTAG debug module",
    ),
    "picorv32-small": (
        "picorv32",
        [LOCAL / "picorv32" / "picorv32.v"],
        {
            "ENABLE_COUNTERS": 0,
            "ENABLE_COUNTERS64": 0,
            "ENABLE_REGS_16_31": 1,
            "ENABLE_REGS_DUALPORT": 1,
            "TWO_STAGE_SHIFT": 1,
            "BARREL_SHIFTER": 0,
            "TWO_CYCLE_COMPARE": 0,
            "TWO_CYCLE_ALU": 0,
            "COMPRESSED_ISA": 0,
            "CATCH_MISALIGN": 0,
            "CATCH_ILLINSN": 0,
            "ENABLE_IRQ": 0,
            "ENABLE_MUL": 0,
            "ENABLE_DIV": 0,
        },
        "RV32I, no traps, no counters",
    ),
    "picorv32-ic": (
        "picorv32",
        [LOCAL / "picorv32" / "picorv32.v"],
        {
            "ENABLE_COUNTERS": 0,
            "ENABLE_COUNTERS64": 0,
            "TWO_STAGE_SHIFT": 1,
            "COMPRESSED_ISA": 1,
            "CATCH_MISALIGN": 0,
            "CATCH_ILLINSN": 0,
            "ENABLE_IRQ": 0,
            "ENABLE_MUL": 0,
            "ENABLE_DIV": 0,
        },
        "RV32IC, no traps",
    ),
    "picorv32": (
        "picorv32",
        [LOCAL / "picorv32" / "picorv32.v"],
        {
            "ENABLE_COUNTERS": 0,
            "ENABLE_COUNTERS64": 0,
            "TWO_STAGE_SHIFT": 1,
            "COMPRESSED_ISA": 1,
            "CATCH_MISALIGN": 1,
            "CATCH_ILLINSN": 1,
            "ENABLE_IRQ": 0,
            "ENABLE_MUL": 0,
            "ENABLE_DIV": 0,
        },
        "RV32IC with both traps: the configuration softcore_soc.py builds",
    ),
    "picorv32-imc": (
        "picorv32",
        [LOCAL / "picorv32" / "picorv32.v"],
        {
            "ENABLE_COUNTERS": 0,
            "ENABLE_COUNTERS64": 0,
            "TWO_STAGE_SHIFT": 1,
            "COMPRESSED_ISA": 1,
            "CATCH_MISALIGN": 0,
            "CATCH_ILLINSN": 0,
            "ENABLE_IRQ": 0,
            "ENABLE_MUL": 1,
            "ENABLE_DIV": 1,
        },
        "RV32IMC, serial multiply and divide",
    ),
}


def cost(name: str) -> str:
    top, sources, parameters, note = CORES[name]
    missing = [path for path in sources if not path.exists()]
    if missing:
        return f"{name}: not on this PC ({missing[0]})"
    work = OUT / "core-cost" / name
    work.mkdir(parents=True, exist_ok=True)
    reads = "\n".join(f"read_verilog -defer {path.as_posix()}" for path in sources)
    overrides = "\n".join(f"chparam -set {key} {value} {top}" for key, value in parameters.items())
    script = (
        f"{reads}\n{overrides}\n"
        f"synth_ecp5 -top {top}\n"
        f"tee -q -o stat.json stat -json -top {top}\n"
    )
    if yosys(script, work, work / "synth.log") != 0:
        return f"{name}: yosys failed, see {work / 'synth.log'}"
    design = read_stat(work / "stat.json")["design"]
    figures = summarise(cells_by_type(design))
    return (
        f"{name}: logic cells (estimate) {figures['comb_estimate']} (LUT4 {figures['lut4']}, "
        f"carry cells {figures['carry']}, distributed RAM {figures['dist_ram']}), "
        f"FF {figures['ff']}, block RAM {figures['ebr']}, multipliers {figures['mult']}  [{note}]"
    )


def main() -> None:
    below_normal_priority()
    names = sys.argv[1:] or list(CORES)
    lines = [f"toolchain: {toolchain()}"]
    for name in names:
        line = cost(name)
        print(line, flush=True)
        lines.append(line)
    (OUT / "core-cost").mkdir(parents=True, exist_ok=True)
    (OUT / "core-cost" / "summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
