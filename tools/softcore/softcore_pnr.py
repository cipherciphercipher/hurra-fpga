"""Synthesise and place-and-route one controller variant, on several seeds.

    python tools/softcore/softcore_pnr.py NAME --controller softcore
        [--cpu vexriscv-imc] [--debug full|none] [--read direct|registered]
        [--seeds 2 1 3 4] [--jobs 4]

Runs the same three tools with the same options the real build's generated
script does (yosys once, then nextpnr once per seed), exactly as out/pnr.py in
the main checkout does, with two differences that matter here:

* a seed that misses timing, or a design that does not fit at all, is a
  result to record, not an error to stop on (nextpnr prints a failing
  frequency as ``ERROR:``, which out/pnr.py cannot read);
* each variant is elaborated into its own directory, so several can be built
  without sharing ``build/``, and the seeds run side by side.

Results go to out/softcore/pnr/NAME/: every tool log, ``summary.txt`` and
``summary.json``. Not the project's pinned toolchain: these are the pip-installed
YoWASP builds, and every line says so.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from common import CELLS, OUT, REPO, below_normal_priority, run, tool_environment, toolchain
from elaborate import elaborate

CLOCK = "clocking.clk_usb"


def read_report(path: Path) -> dict:
    """Utilisation and the final timing verdict from one nextpnr log."""
    text = path.read_text(encoding="utf-8", errors="replace") if path.exists() else ""
    used = {}
    for cell in CELLS:
        found = re.findall(rf"{cell}:\s+(\d+)/\s*(\d+)\s+(\d+)%", text)
        if found:
            used[cell] = int(found[-1][0])
    # The last line for the usb clock is the post-routing figure; nextpnr
    # prints it as Info when it passes and as ERROR (or Warning) when not.
    lines = [
        line for line in text.splitlines() if "Max frequency for clock" in line and CLOCK in line
    ]
    result: dict = {"used": used, "fmax_mhz": None, "verdict": "no timing result"}
    if "Unable to find legal placement" in text or "Unable to place" in text:
        result["verdict"] = "DOES NOT FIT"
    routed = "Routing complete" in text or "Program finished normally" in text
    if lines and routed:
        match = re.search(r":\s*([\d.]+) MHz \((PASS|FAIL) at ([\d.]+) MHz\)", lines[-1])
        if match:
            result["fmax_mhz"] = float(match.group(1))
            result["verdict"] = match.group(2)
            result["target_mhz"] = float(match.group(3))
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name")
    parser.add_argument("--controller", default="softcore")
    parser.add_argument("--cpu", default="vexriscv-imc")
    parser.add_argument("--debug", default="full", choices=("full", "none"))
    parser.add_argument("--read", default="direct", choices=("direct", "registered"))
    parser.add_argument("--seeds", nargs="*", type=int, default=[2, 1, 3, 4])
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    below_normal_priority()

    work = OUT / "pnr" / args.name
    variant = {
        "HURRA_SOFTCORE_CPU": args.cpu,
        "HURRA_SOFTCORE_DEBUG": args.debug,
        "HURRA_SOFTCORE_READ": args.read,
    }
    commands = elaborate(args.controller, work, variant)
    env = tool_environment()

    head = subprocess.run(
        ["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True
    ).stdout.strip()
    # Only what a netlist is made from: the gateware, the firmware in the ROM
    # and these tools. A report being written beside them changes no result.
    dirty = subprocess.run(
        ["git", "-C", str(REPO), "status", "--short", "--", "src", "firmware", "tools"],
        capture_output=True,
        text=True,
    ).stdout.strip()
    netlist = (work / "top.il").read_bytes()
    source = b"attribute " + bytes([0x5C]) + b"src "
    logic = b"\n".join(
        line for line in netlist.split(b"\n") if not line.lstrip().startswith(source)
    )
    summary = {
        "name": args.name,
        "controller": args.controller,
        "cpu": args.cpu if args.controller != "spi" else None,
        "debug_registers": args.debug if args.controller.startswith("softcore") else "full",
        "read_path": args.read
        if args.controller != "spi" and args.cpu.startswith("picorv32")
        else None,
        "tree": f"{head}{' + uncommitted changes' if dirty else ''}",
        "toolchain": toolchain(),
        "netlist_sha256": hashlib.sha256(logic).hexdigest()[:16],
        "nextpnr_options": " ".join(commands["NEXTPNR_ECP5"]),
        "seeds": {},
    }

    started = time.monotonic()
    code, text, seconds = run(["yowasp-yosys", *commands["YOSYS"]], work, env)
    (work / "yosys-console.txt").write_text(text, encoding="utf-8")
    summary["yosys_seconds"] = round(seconds)
    if code != 0:
        summary["verdict"] = "yosys FAILED"
    else:

        def place(seed: int) -> tuple[int, dict]:
            options = list(commands["NEXTPNR_ECP5"])
            options[options.index("--seed") + 1] = str(seed)
            options[options.index("--log") + 1] = f"top-seed{seed}.tim"
            options[options.index("--textcfg") + 1] = f"top-seed{seed}.config"
            code, _text, seconds = run(["yowasp-nextpnr-ecp5", *options], work, env)
            report = read_report(work / f"top-seed{seed}.tim")
            report["exit"] = code
            report["seconds"] = round(seconds)
            (work / f"top-seed{seed}.config").unlink(missing_ok=True)
            return seed, report

        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for seed, report in pool.map(place, args.seeds):
                summary["seeds"][str(seed)] = report
    summary["total_seconds"] = round(time.monotonic() - started)

    lines = [
        f"{args.name}: controller {summary['controller']}, cpu {summary['cpu']}, "
        f"debug registers {summary['debug_registers']}"
        + (f", memory read {summary['read_path']}" if summary["read_path"] else ""),
        f"tree {summary['tree']}",
        f"toolchain: {summary['toolchain']}",
        f"top.il without source locations: sha256 {summary['netlist_sha256']}",
        f"nextpnr options: {summary['nextpnr_options']}",
    ]
    for seed, report in summary["seeds"].items():
        used = "; ".join(f"{cell} {count}" for cell, count in report["used"].items())
        fmax = f"{report['fmax_mhz']:.2f} MHz" if report["fmax_mhz"] else "-"
        lines.append(f"seed {seed}: {report['verdict']}, {fmax}; {used}")
    (work / "summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (work / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
