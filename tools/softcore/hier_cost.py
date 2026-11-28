"""Which part of the design costs how much logic: a per-module breakdown.

    python tools/softcore/hier_cost.py [variant] [--depth 2]

Synthesises the whole top level for the ECP5 with the module hierarchy kept
(``synth_ecp5 -noflatten``) and adds each module's cells to its parents'. The
real build flattens the design first, which lets the tools share and trim
logic across module boundaries, so the total here is a little above the
flattened one; each row is that module's share to within that difference.
"""

from __future__ import annotations

import argparse
import re

from common import OUT, below_normal_priority, cells_by_type, read_stat, summarise, toolchain, yosys
from elaborate import elaborate


def totals(modules: dict[str, dict[str, int]], name: str, memo: dict[str, dict[str, int]]) -> dict:
    """Cells of ``name`` including every module instantiated beneath it."""
    if name in memo:
        return memo[name]
    total: dict[str, int] = {}
    for cell, count in modules[name].items():
        if cell in modules:
            for inner, inner_count in totals(modules, cell, memo).items():
                total[inner] = total.get(inner, 0) + inner_count * count
        else:
            total[cell] = total.get(cell, 0) + count
    memo[name] = total
    return total


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("variant", nargs="?", default="spi")
    parser.add_argument("--depth", type=int, default=2)
    parser.add_argument("--reuse", action="store_true", help="reuse an earlier synthesis")
    args = parser.parse_args()
    below_normal_priority()

    work = OUT / "hier" / args.variant
    if not (args.reuse and (work / "stat.json").exists()):
        elaborate(args.variant, work)
        reads = [
            line for line in (work / "top.ys").read_text().splitlines() if line.startswith("read_")
        ]
        script = "\n".join(
            [*reads, "synth_ecp5 -top top -noflatten", "tee -q -o stat.json stat -json -top top"]
        )
        if yosys(script + "\n", work, work / "hier.log") != 0:
            raise SystemExit(1)

    stat = read_stat(work / "stat.json")
    # yosys keys a module with a leading backslash and names an instance of it
    # without one.
    modules = {
        name.lstrip("\\"): cells_by_type(module) for name, module in stat["modules"].items()
    }
    memo: dict[str, dict[str, int]] = {}
    rows = []
    for name in modules:
        if name.count(".") > args.depth:
            continue
        figures = summarise(totals(modules, name, memo))
        rows.append((figures["comb_estimate"], name, figures))
    rows.sort(reverse=True)

    lines = [
        f"variant {args.variant}; toolchain: {toolchain()}",
        "hierarchy kept (-noflatten); each row includes the modules beneath it;",
        "'logic' estimates nextpnr's TRELLIS_COMB (LUT4 + 2 per carry + 4 per RAM cell)",
        f"{'module':58} {'logic':>7} {'LUT4':>7} {'FF':>6} {'RAMW':>5} {'EBR':>4} {'MULT':>4}",
    ]
    for _cost, name, figures in rows:
        if figures["comb_estimate"] == 0 and figures["ff"] == 0 and figures["ebr"] == 0:
            continue
        label = re.sub(r"^top\.", "", name) if name != "top" else "top (everything)"
        lines.append(
            f"{label[:58]:58} {figures['comb_estimate']:7} {figures['lut4']:7} {figures['ff']:6} "
            f"{figures['dist_ram']:5} {figures['ebr']:4} {figures['mult']:4}"
        )
    text = "\n".join(lines) + "\n"
    (work / "hier-cost.txt").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
