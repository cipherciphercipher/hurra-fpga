"""The CXXRTL mistranslation cxxrtl_fix.py works around, reproduced on its own.

    python tools/softcore/test_cxxrtl_fix.py

Builds a module that selects bit ``n`` of a signed 32-bit value, the way the
injection engine reads the field it is inserting (``emitted_field.bit_select(
bit_index, 1)`` in injection.py), and runs it three ways:

* in Amaranth's simulator, which is the reference;
* through yosys' CXXRTL backend as Amaranth wrote it, where every bit but
  bit 0 reads as 0;
* through CXXRTL with ``fix_signed_shifts`` applied, which matches the
  reference.

Exits non-zero if the fixed model is wrong, or if the unfixed one has become
right (in which case the workaround can go).
"""

from __future__ import annotations

import os
import subprocess
import sys

from amaranth import Elaboratable, Module, Signal, signed
from amaranth.back import rtlil
from amaranth.sim import Simulator
from build_sim import cxxrtl_runtime
from common import OUT, REPO, yosys
from cxxrtl_fix import fix_signed_shifts

VALUE = 0xA5A5_5A5A
MAIN = """#include <cstdio>
#include "model.cc"
int main() {
    cxxrtl_design::p_top top;
    top.p_field.set<unsigned>(%uu);
    for (unsigned index = 0; index < 32; ++index) {
        top.p_index.set<unsigned>(index);
        top.step();
        std::printf("%%u", top.p_bit.get<unsigned>());
    }
    return 0;
}
"""


class BitOfSigned(Elaboratable):
    def __init__(self) -> None:
        self.field = Signal(signed(32))
        self.index = Signal(range(33))
        self.bit = Signal()

    def elaborate(self, platform) -> Module:
        m = Module()
        m.d.comb += self.bit.eq(self.field.bit_select(self.index, 1))
        return m


def reference() -> str:
    dut = BitOfSigned()
    seen = []

    async def bench(ctx) -> None:
        ctx.set(dut.field, VALUE - (1 << 32))
        for index in range(32):
            ctx.set(dut.index, index)
            seen.append(str(ctx.get(dut.bit)))

    simulation = Simulator(dut)
    simulation.add_testbench(bench)
    simulation.run()
    return "".join(seen)


def through_cxxrtl(*, fixed: bool) -> str:
    work = OUT / "cxxrtl-fix" / ("fixed" if fixed else "as-written")
    work.mkdir(parents=True, exist_ok=True)
    dut = BitOfSigned()
    text = rtlil.convert(dut, name="top", ports=[dut.field, dut.index, dut.bit])
    if fixed:
        text, count = fix_signed_shifts(text)
        assert count == 1, count
    (work / "model.il").write_text(text, encoding="utf-8", newline="\n")
    script = "read_rtlil model.il\nhierarchy -top top\nwrite_cxxrtl -header model.cc\n"
    assert yosys(script, work, work / "model.log") == 0
    (work / "main.cc").write_text(MAIN % VALUE, encoding="utf-8", newline="\n")
    env = dict(os.environ)
    cache = REPO / "out" / ".zig-cache"
    env["ZIG_GLOBAL_CACHE_DIR"] = str(cache / "global")
    env["ZIG_LOCAL_CACHE_DIR"] = str(cache / "local")
    program = work / "model.exe"
    built = subprocess.run(
        [
            sys.executable, "-m", "ziglang", "c++", "-std=c++14", "-O1", "-fno-sanitize=all",
            "-g0", f"-I{cxxrtl_runtime()}", f"-I{work}", str(work / "main.cc"),
            "-o", str(program),
        ],
        capture_output=True, text=True, env=env, cwd=work,
    )  # fmt: skip
    assert built.returncode == 0, built.stderr[-2000:]
    return subprocess.run([str(program)], capture_output=True, text=True).stdout.strip()


def main() -> None:
    expected = reference()
    as_written = through_cxxrtl(fixed=False)
    fixed = through_cxxrtl(fixed=True)
    print(f"bits 0..31 of {VALUE:#010x} as a signed value, selected one at a time")
    print(f"  Amaranth simulator : {expected}")
    print(f"  CXXRTL, as written : {as_written}")
    print(f"  CXXRTL, with fix   : {fixed}")
    if fixed != expected:
        raise SystemExit("FAIL: the fixed model does not match the reference")
    if as_written == expected:
        raise SystemExit("the unfixed model is right now: the workaround is no longer needed")
    print("ok: CXXRTL mistranslates the cell as written, and the fix restores it")


if __name__ == "__main__":
    main()
