"""Print the place-and-route runs under out/softcore/pnr as one Markdown table.

    python tools/softcore/pnr_table.py [name ...] [--seeds 2 1 3 4]

Reads each run's summary.json, so the table in the write-up is what the tools
reported and not a transcription of it. Runs are listed in the order given, or
all of them by name; the seed columns are the ones asked for. A frequency is
nextpnr's own post-routing figure for the 60 MHz clock; "no fit" is a design
nextpnr could not place at all; "-" is a seed that run did not include.
"""

from __future__ import annotations

import argparse
import json

from common import OUT

#: Cells of the device the open tools treat this part as (the LFE5U-25F die).
LOGIC_CELLS = 24_288


def row(summary: dict, seeds: list[str]) -> str:
    reports = summary["seeds"]
    used = next(iter(reports.values()))["used"]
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
    for seed in seeds:
        report = reports.get(seed)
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("names", nargs="*")
    parser.add_argument("--seeds", nargs="+", default=["2", "1", "3", "4"])
    args = parser.parse_args()
    runs = OUT / "pnr"
    names = args.names or sorted(path.parent.name for path in runs.glob("*/summary.json"))
    seed_columns = " | ".join(f"Seed {seed}" for seed in args.seeds)
    print(
        "| Run | Controller | Core | Debug registers | Memory read | Logic cells | Flip-flops | "
        f"RAMW | Block RAM | Multipliers | {seed_columns} | Netlist | Tree |"
    )
    print("|" + "---|" * (12 + len(args.seeds)))
    for name in names:
        path = runs / name / "summary.json"
        if not path.exists():
            print(f"| {name} | (no summary) |")
            continue
        print(row(json.loads(path.read_text(encoding="utf-8")), args.seeds))


if __name__ == "__main__":
    main()
