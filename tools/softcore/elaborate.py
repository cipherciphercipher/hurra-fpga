"""Elaborate one controller variant of the top level into a directory.

    python tools/softcore/elaborate.py <variant> <directory>

Writes exactly what the real build hands to the tools (top.il, top.ys,
top.lpf, the build script and any Verilog the design adds) and stops there.
Nothing is synthesised. ``variant`` is what ``HURRA_CONTROLLER`` selects in
``hurra_cynthion.gateware``: ``spi`` is the design as it is today.
"""

from __future__ import annotations

import os
import re
import sys
from pathlib import Path

from common import PLATFORM, REPO, tool_environment


def elaborate(variant: str, directory: Path, environment: dict[str, str] | None = None) -> dict:
    """Return the tool command lines the generated build script would run."""
    os.environ.update(tool_environment())
    os.environ.update(environment or {})
    os.environ["HURRA_CONTROLLER"] = variant
    sys.path.insert(0, str(REPO / "src"))

    from hurra_cynthion.build_env import apply_build_environment, select_pip_toolchain

    select_pip_toolchain()
    apply_build_environment()

    from hurra_cynthion.gateware import top_level_for

    module, _, name = PLATFORM.partition(":")
    platform = getattr(__import__(module, fromlist=[name]), name)()
    plan = platform.build(top_level_for(variant)(), do_build=False)
    directory.mkdir(parents=True, exist_ok=True)
    plan.extract(directory)

    commands = {}
    for line in (directory / "build_top.bat").read_text().splitlines():
        match = re.match(r'^"%(YOSYS|NEXTPNR_ECP5|ECPPACK)%" (.*) \|\| exit /b$', line)
        if match:
            commands[match.group(1)] = match.group(2).split()
    return commands


def main() -> None:
    variant, directory = sys.argv[1], Path(sys.argv[2]).resolve()
    commands = elaborate(variant, directory)
    for tool, options in commands.items():
        print(tool, " ".join(options))


if __name__ == "__main__":
    main()
