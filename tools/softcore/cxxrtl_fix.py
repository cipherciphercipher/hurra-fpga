"""Work around a CXXRTL mistranslation before a design is handed to it.

Amaranth writes a bit-select or a right shift of a *signed* value as a yosys
``$shift`` cell with ``A_SIGNED 1`` and an unsigned shift amount. yosys'
CXXRTL backend (0.71, the build in this environment) translates that cell
wrongly: selecting bit ``n`` of a signed signal returns the right bit only for
``n == 0``. Synthesis and Amaranth's own simulator both get it right, so the
gateware is fine; only a CXXRTL simulation is affected. In this design it
showed as the injection engine writing just the lowest bit of every field into
a report.

With an unsigned amount, ``$shift`` on a signed operand IS an arithmetic right
shift, which yosys also has as ``$sshr`` and which CXXRTL translates
correctly. So each such cell is renamed; nothing else about it changes (the
two cells take the same parameters and ports).

``tools/softcore/test_cxxrtl_fix.py`` is the ten-line reproduction, run
through the real tools with and without this.
"""

from __future__ import annotations

import re

_CELL = re.compile(r"^(\s*)cell \$shift (\S+)\s*$")


def fix_signed_shifts(rtlil: str) -> tuple[str, int]:
    """Return the RTLIL with signed-operand ``$shift`` cells as ``$sshr``, and how many."""
    lines = rtlil.split("\n")
    changed = 0
    index = 0
    while index < len(lines):
        match = _CELL.match(lines[index])
        if match:
            end = index + 1
            while end < len(lines) and lines[end].strip() != "end":
                end += 1
            body = lines[index:end]
            a_signed = any(re.search(r"parameter \\A_SIGNED 1\b", line) for line in body)
            b_signed = any(re.search(r"parameter \\B_SIGNED 1\b", line) for line in body)
            if a_signed and not b_signed:
                lines[index] = f"{match.group(1)}cell $sshr {match.group(2)}"
                changed += 1
            index = end
        index += 1
    return "\n".join(lines), changed
