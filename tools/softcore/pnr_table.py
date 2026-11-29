"""Print the place-and-route runs under out/softcore/pnr as one Markdown table.

    python tools/softcore/pnr_table.py [name ...]

Reads each run's summary.json, so the table in the write-up is what the tools
reported and not a transcription of it. Runs are listed in the order given, or
all of them by name. A frequency is nextpnr's own post-routing figure for the
60 MHz clock; "no fit" is a design nextpnr could not place at all.
"""

from __future__ import annotations

import json
import sys

from common import OUT

#: Cells of the device the open tools treat this part as (the LFE5U-25F die).
LOGIC_CELLS = 24_288


def row(summary: dict) -> str:
    seeds = summary["seeds"]
    used = next(iter(seeds.values()))["used"]
    logic = used.get("TRELLIS_COMB", 0)
    cells = [
        summary["name"],
        summary["controller"],
        summary["cpu"] or "-",
        summary["debug_registers"],
        summary.get("read_path") or "-",
        f"{logic:,} ({100 * logic / LOGIC_CELLS:.0f}%)",
        f"{used.get('TRELLIS_FF', 0):,}",
        f"{used.get('TRELLIS_RAMW', 0)}",
        f"{used.get('DP16KD', 0)}",
        f"{used.get('MULT18X18D', 0)}",
    ]
    for seed in ("2", "1", "3", "4"):
        report = seeds.get(seed)
        if report is None:
            cells.append("-")
        elif report["fmax_mhz"]:
            failed = "" if report["verdict"] == "PASS" else " FAIL"
            cells.append(f"{report['fmax_mhz']:.2f}{failed}")
        else:
            cells.append("no fit" if report["verdict"] == "DOES NOT FIT" else report["verdict"])
    cells.append(f"`{summary['netlist_sha256']}`")
    cells.append(f"`{summary['tree'][:7]}`{'+' if 'uncommitted' in summary['tree'] else ''}")
    return "| " + " | ".join(cells) + " |"


def main() -> None:
    runs = OUT / "pnr"
    names = sys.argv[1:] or sorted(path.parent.name for path in runs.glob("*/summary.json"))
    print(
        "| Run | Controller | Core | Debug registers | Memory read | Logic cells | Flip-flops | "
        "RAMW | Block RAM | Multipliers | Seed 2 | Seed 1 | Seed 3 | Seed 4 | Netlist | Tree |"
    )
    print("|" + "---|" * 16)
    for name in names:
        path = runs / name / "summary.json"
        if not path.exists():
            print(f"| {name} | (no summary) |")
            continue
        print(row(json.loads(path.read_text(encoding="utf-8"))))


if __name__ == "__main__":
    main()
