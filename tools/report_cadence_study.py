#!/usr/bin/env python3
"""Compare three ways of getting an injected command to the PC on an idle device.

    python tools/report_cadence_study.py [--devices hs-1khz fs-1khz ...]
                                         [--commands 48] [--step 20]

For each device and each policy this simulates the real data plane, relay and
opportunity tracker (tests/_cadence_bench.py) while the MCU offers one
RELATIVE command per 125 us link slot, on a device lying still and on one in
motion, and prints what the PC was handed:

    reports     reports the PC took, against the polls it made
    most/poll   the most it was handed within one of the device's poll periods
                (a device can produce at most 1)
    counts      injected X counts that arrived, against those offered
    lost        commands the link dropped because the gateware's two-frame
                queue was full (the spi_queue_full register)
    congested   reports the relay dropped because the PC had not drained it
                (relay_drops.congested)
    queue       the most reports that were waiting for the PC at once
    settle ms   from the last command to the last injected count reaching the PC
    polls       polls of the real device, and how many it NAKed

The policies are described in tests/_cadence_bench.py. Simulation only: these
are counts from a model of the bus around the real gateware, not measurements
on hardware.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))

import _cadence_bench as bench  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--devices", nargs="*", default=list(bench.DEVICES))
    parser.add_argument("--policies", nargs="*", default=list(bench.POLICIES))
    parser.add_argument("--commands", type=int, default=48)
    parser.add_argument("--step", type=int, default=20)
    args = parser.parse_args()

    header = (
        f"{'device':9} {'state':6} {'policy':6} {'reports':>9} {'most/poll':>9} "
        f"{'counts':>11} {'lost':>5} {'congested':>9} {'queue':>5} {'settle ms':>9} "
        f"{'polls(nak)':>11}"
    )
    print(f"{args.commands} commands of x={args.step}, one per 125 us slot")
    print(header)
    print("-" * len(header))
    for name in args.devices:
        device = bench.DEVICES[name]
        for moving in (False, True):
            for policy in args.policies:
                result = bench.run(
                    device, policy, moving=moving, commands=args.commands, step=args.step
                )
                settle = "-" if result.settle_slots is None else f"{result.settle_slots / 8:.1f}"
                print(
                    f"{name:9} {'moving' if moving else 'still':6} {policy:6} "
                    f"{len(result.delivered):>4}/{result.pc_polls:<4} "
                    f"{result.most_per_period:>9} "
                    f"{result.counts_delivered:>5}/{result.counts_offered:<5} "
                    f"{result.commands_lost:>5} {result.congested:>9} "
                    f"{result.queue_high_water:>5} {settle:>9} "
                    f"{result.polls:>6}({result.naks})",
                    flush=True,
                )
        print()


if __name__ == "__main__":
    main()
