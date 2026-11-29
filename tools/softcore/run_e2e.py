"""Run the controller firmware on the simulated core, end to end.

    python tools/softcore/run_e2e.py [--core vexriscv-imc] [--read direct] [--optimise=-O1]
        [scenario ...]

The simulated system is the real gateware and the real core (build_sim.py);
the firmware is the image build_firmware.py made, loaded into the core's ROM
and RAM. This script is the world around them: it plugs in a mouse, opens a
terminal on the console's UART, types, and checks what reaches the clone's
report relay, which is what the PC is then shown.

Scenarios (all by default):

  command      `km.move(10,0)` typed on the console arrives as an injected
               report; a click typed in one go arrives as two; a moving
               mouse's own report carries a move.
  passthrough  with the core held in reset, every report passes byte for byte.
  watchdog     a core that stops loses the link within the watchdog period,
               and the plane is back to passing reports through.
  restart      a core that crashes is reset until it runs again, and reports
               pass untouched in between.
  cost         what the loop costs idle and what one command costs, in
               instructions: the figures other cores are scaled from.
  throughput   how many commands a second the console carries, at several
               baud rates, with replies on and off: a burst of 200.
  sustained    1,000 commands with nothing in between at the standard baud
               rates. `throughput`'s 200 show what the buffers on the way
               absorb; a rate at which all 1,000 arrive is one the core keeps
               up with.
  devices      every descriptor the firmware's own tests use is plugged in:
               three mice, a gamepad and a keyboard. Each mouse must take a
               typed move in the field its descriptor names.
  descriptors  the longest the firmware's loop stays away while it works a
               descriptor out, up to the 2 KB it accepts: the slowest thing
               it does in one go, which has to fit inside the watchdog.

The first four take a minute between them; `throughput` and `sustained` take
about ten and twenty. Each prints what it measured; the figures are also written to
out/softcore/e2e/<build>/results.json. Times are clock cycles of the 60 MHz
domain converted to microseconds; instruction counts are the core's own
retirement signal, counted every cycle. A scenario that does not behave as
described raises, so "all scenarios passed" means every check held.
"""

from __future__ import annotations

import argparse
import contextlib
import ctypes
import json
import re
import struct
import sys
import time

from build_firmware import Elf
from build_sim import READ_PATHS, build_name, library_path
from common import OUT, REPO, below_normal_priority

sys.path.insert(0, str(REPO / "src"))

from hurra_cynthion.softcore_regs import (  # noqa: E402
    RESTART_SLOTS,
    SLOT_CYCLES,
    WATCHDOG_SLOTS,
    Reg,
)
from hurra_cynthion.softcore_soc import CORES, RAM_BASE, RAM_BYTES  # noqa: E402

CLOCK_HZ = 60_000_000
BAUD_DIVISOR = 521  # 115200 baud, softcore_regs.UART_DEFAULT_DIVISOR
INTERFACE = 0
ENDPOINT = 1
#: A 1000 Hz mouse: one poll every 1 ms.
POLL_CYCLES = 60_000
INJ_TYPE_MAP_BEGIN = 0x81
INJ_TYPE_MAP_COMMIT = 0x83
INJ_TYPE_RELATIVE = 0x84

SET = {name: index for index, name in enumerate((
    "hold_core", "session_active", "endpoint_count", "endpoint_interface0", "endpoint_number0",
    "uart_divisor", "poll_period", "poll_answer", "moving",
))}  # fmt: skip
GET = {name: index for index, name in enumerate((
    "cycle", "link_ready", "map_active", "slot_counter", "native_reports", "synthesized_reports",
    "mutated_reports", "command_commits", "invalid_commands", "instructions", "polls", "naks",
    "rx_idle", "rx_last_done",
))}  # fmt: skip


def microseconds(cycles: float) -> float:
    return cycles * 1e6 / CLOCK_HZ


def fixture(name: str) -> bytes:
    """A report descriptor from the firmware's own test fixtures."""
    text = (REPO / "firmware" / "mcxn947" / "test" / "hid_fixtures.h").read_text(encoding="utf-8")
    body = re.search(rf"{name}\[\]\s*=\s*\{{(.*?)\}};", text, re.S)
    assert body, name
    code = re.sub(r"//[^\n]*", "", body.group(1))
    return bytes(int(value, 16) for value in re.findall(r"0x([0-9A-Fa-f]{2})", code))


class Sim:
    """The simulator DLL, with the firmware loaded and a mouse to plug in."""

    def __init__(
        self, core: str, optimise: str, *, read: str = "direct", console_divisor: int = 0
    ) -> None:
        self.core = core
        self.optimise = optimise
        self.read = read
        self.divisor = console_divisor or BAUD_DIVISOR
        library = library_path(core, optimise, read)
        if not library.exists():
            raise SystemExit(f"no simulator at {library}; run tools/softcore/build_sim.py first")
        self.lib = lib = ctypes.CDLL(str(library))
        lib.sim_create.restype = ctypes.c_void_p
        lib.sim_get.restype = ctypes.c_uint64
        lib.sim_get.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.sim_set.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_uint32]
        lib.sim_run.argtypes = [ctypes.c_void_p, ctypes.c_uint64]
        lib.sim_reset.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.sim_destroy.argtypes = [ctypes.c_void_p]
        lib.sim_peek_ram.restype = ctypes.c_uint32
        lib.sim_peek_ram.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        self.handle = ctypes.c_void_p(lib.sim_create())

        firmware = REPO / "firmware" / "softcore" / "build" / CORES[core]
        self.elf = Elf(firmware / "firmware.elf")
        rom = self._words((firmware / "rom.bin").read_bytes())
        self.rom = rom
        image = bytearray((firmware / "ram.bin").read_bytes())
        if console_divisor:
            # The firmware's build constant for the console's bit time.
            at = self.elf.symbols()["g_console_divisor"][0] - RAM_BASE
            image[at : at + 4] = console_divisor.to_bytes(4, "little")
        ram = self._words(bytes(image))
        lib.sim_load(self.handle, rom, ctypes.c_uint32(len(rom)), ram, ctypes.c_uint32(len(ram)))
        self.console_text = ""
        self.console_times: list[int] = []
        self.reports: list[tuple[int, bytes]] = []
        self.writes: list[tuple[int, int, int]] = []

    @staticmethod
    def _words(image: bytes):
        padded = image + bytes(-len(image) % 4)
        values = struct.unpack(f"<{len(padded) // 4}I", padded)
        return (ctypes.c_uint32 * len(values))(*values)

    def close(self) -> None:
        self.lib.sim_destroy(self.handle)

    # --- plumbing --------------------------------------------------------------
    def get(self, name: str) -> int:
        return int(self.lib.sim_get(self.handle, GET[name]))

    def set(self, name: str, value: int) -> None:
        self.lib.sim_set(self.handle, SET[name], ctypes.c_uint32(value))

    def run(self, cycles: int) -> None:
        self.lib.sim_run(self.handle, ctypes.c_uint64(cycles))
        self._collect()

    def run_ms(self, milliseconds: float) -> None:
        self.run(int(milliseconds * CLOCK_HZ / 1000))

    def _collect(self) -> None:
        data = (ctypes.c_uint8 * 4096)()
        cycles = (ctypes.c_uint64 * 4096)()
        while True:
            count = self.lib.sim_take_uart(self.handle, data, cycles, ctypes.c_uint32(4096))
            self.console_text += bytes(data[:count]).decode("latin-1")
            self.console_times += list(cycles[:count])
            if count < 4096:
                break
        buffer = (ctypes.c_uint8 * 65536)()
        while True:
            used = self.lib.sim_take_reports(self.handle, buffer, ctypes.c_uint32(65536))
            raw = bytes(buffer[:used])
            at = 0
            while at < len(raw):
                (cycle,) = struct.unpack_from("<Q", raw, at)
                length = raw[at + 8]
                self.reports.append((cycle, raw[at + 9 : at + 9 + length]))
                at += 9 + length
            if used == 0:
                break
        words = (ctypes.c_uint64 * (3 * 4096))()
        while True:
            count = self.lib.sim_take_writes(self.handle, words, ctypes.c_uint32(4096))
            self.writes += [
                (words[3 * i], words[3 * i + 1], words[3 * i + 2]) for i in range(count)
            ]
            if count < 4096:
                break

    def until(self, condition, *, within_ms: float, step_ms: float = 0.25, what: str = "") -> float:
        """Run until ``condition()``; return the simulated milliseconds it took."""
        start = self.get("cycle")
        while not condition():
            if microseconds(self.get("cycle") - start) > within_ms * 1000:
                raise AssertionError(
                    f"{what or 'condition'} not met within {within_ms} ms; console so far: "
                    f"{self.console_text[-200:]!r}"
                )
            self.run_ms(step_ms)
        return microseconds(self.get("cycle") - start) / 1000

    # --- the world --------------------------------------------------------------
    def power_on(self, *, hold_core: bool = False) -> None:
        self.set("hold_core", int(hold_core))
        self.set("uart_divisor", self.divisor)
        self.lib.sim_reset(self.handle, ctypes.c_uint32(8))

    def plug_in_mouse(self, descriptor: bytes, *, moving: bytes | None = None) -> None:
        """What the host has when enumeration ends, then polls every millisecond."""
        data = (ctypes.c_uint8 * len(descriptor))(*descriptor)
        seeded = self.lib.sim_seed_descriptor(
            self.handle, ctypes.c_uint32(0x22), ctypes.c_uint32(0), ctypes.c_uint32(INTERFACE),
            data, ctypes.c_uint32(len(descriptor)),
        )  # fmt: skip
        assert seeded == 0, "the descriptor store did not take the descriptor"
        self.set("endpoint_count", 1)
        self.set("endpoint_interface0", INTERFACE)
        self.set("endpoint_number0", ENDPOINT)
        self.set("session_active", 1)
        if moving is not None:
            self.mouse_moves(moving)
        self.set("poll_period", POLL_CYCLES)

    def mouse_moves(self, report: bytes | None) -> None:
        """The mouse answers every poll with ``report``; None: it lies still."""
        if report is None:
            self.set("moving", 0)
            return
        data = (ctypes.c_uint8 * len(report))(*report)
        self.lib.sim_moving_report(self.handle, data, ctypes.c_uint32(len(report)))
        self.set("moving", 1)

    def mouse_reports(self, report: bytes) -> None:
        """One report, as the answer to the mouse's next poll."""
        data = (ctypes.c_uint8 * len(report))(*report)
        self.lib.sim_native_report(self.handle, data, ctypes.c_uint32(len(report)))

    def type(self, text: str) -> None:
        raw = text.encode("latin-1")
        data = (ctypes.c_uint8 * len(raw))(*raw)
        self.lib.sim_uart_send(self.handle, data, ctypes.c_uint32(len(raw)))

    def typed(self, *, within_ms: float = 500.0) -> int:
        """Run until the terminal has sent everything; return the cycle it finished."""
        self.until(lambda: self.get("rx_idle"), within_ms=within_ms, step_ms=0.05, what="typing")
        return self.get("rx_last_done")

    def expect_console(self, text: str, *, within_ms: float = 200.0) -> None:
        self.until(
            lambda: text in self.console_text, within_ms=within_ms, what=f"console text {text!r}"
        )

    def clear(self) -> None:
        self._collect()
        self.console_text = ""
        self.console_times = []
        self.reports = []
        self.writes = []

    def profile(self, *, clear: bool = True) -> dict[str, int]:
        """Instructions retired per function since the profile was last cleared."""
        entries = 1 << 15
        histogram = (ctypes.c_uint32 * entries)()
        self.lib.sim_profile(self.handle, histogram, ctypes.c_uint32(entries), int(clear))
        functions = sorted(
            (value, value + size, name)
            for name, (value, size) in self.elf.symbols().items()
            if size and value < RAM_BASE and not name.startswith("$")
        )
        totals: dict[str, int] = {}
        at = 0
        for index in range(entries):
            count = histogram[index]
            if not count:
                continue
            address = index * 2
            while at < len(functions) and functions[at][1] <= address:
                at += 1
            inside = at < len(functions) and functions[at][0] <= address
            name = functions[at][2] if inside else "(other)"
            totals[name] = totals.get(name, 0) + count
        return dict(sorted(totals.items(), key=lambda item: -item[1]))

    def loop_passes(self) -> int:
        """Times the firmware's main loop has gone round: its writes of CTRL.alive."""
        counts = (ctypes.c_uint64 * 64)()
        self.lib.sim_register_counts(self.handle, counts)
        return int(counts[32 + int(Reg.CTRL)])

    def stack_bytes_used(self) -> int:
        """Deepest the stack has reached: the lowest RAM word above the data that is not zero."""
        marks = self.elf.symbols()
        bottom = (marks["__stack_bottom"][0] - RAM_BASE) // 4
        top = RAM_BYTES // 4
        for word in range(bottom, top):
            if self.lib.sim_peek_ram(self.handle, ctypes.c_uint32(word)):
                return (top - word) * 4
        return 0


BOOT_MOUSE = fixture("HID_FIXTURE_BOOT_MOUSE")
NATIVE_REPORTS = [
    bytes([0, 1, 0xFE]),
    bytes([1, 0x7F, 0x81]),
    bytes(range(1, 65)),
    bytes([0xA5]),
    bytes([7, 0, 0, 3, 0xFF, 0x80, 0x01, 0x00]),
]


def boot_to_ready(sim: Sim, results: dict, *, moving: bytes | None = None) -> None:
    """Power on, plug a mouse in, and wait for the firmware to be ready for commands."""
    sim.power_on()
    sim.plug_in_mouse(BOOT_MOUSE, moving=moving)
    ready_ms = sim.until(lambda: sim.get("map_active"), within_ms=100.0, what="map commit")
    sim.expect_console("hurra> ")
    first = {reg: cycle for cycle, reg, _ in reversed(sim.writes)}
    typed = {data: cycle for cycle, reg, data in sim.writes if reg == int(Reg.CMD_TYPE)}
    results.setdefault("boot", {}).update(
        {
            "map_committed_after_ms": round(ready_ms, 3),
            "descriptor_first_read_us": round(microseconds(first[int(Reg.DESC_SELECT)]), 1),
            "map_begin_written_us": round(microseconds(typed[INJ_TYPE_MAP_BEGIN]), 1),
            "map_commit_written_us": round(microseconds(typed[INJ_TYPE_MAP_COMMIT]), 1),
            "native_reports_before_map": sim.get("native_reports") if moving is None else None,
            "banner": sim.console_text,
        }
    )
    sim.clear()
    sim.type("kmmode makcu\r")
    sim.expect_console("kmmode makcu\r\n>>> ")
    sim.clear()


def scenario_command(sim: Sim, results: dict) -> None:
    boot_to_ready(sim, results)
    boot = results["boot"]
    assert boot["native_reports_before_map"] == 0, "the still mouse sent nothing"
    print(
        f"  boot: descriptor read from {boot['descriptor_first_read_us']} us, map upload "
        f"{boot['map_begin_written_us']} to {boot['map_commit_written_us']} us, committed "
        f"{boot['map_committed_after_ms']} ms after the mouse was enumerated, with no report "
        f"from it\n  banner: {boot['banner']!r}"
    )

    # --- km.move(10,0), the command the task names -----------------------------
    sim.type("km.move(10,0)\r")
    typed_at = sim.typed()
    sim.expect_console("km.move(10,0)\r\n>>> ")
    sim.until(lambda: sim.reports, within_ms=5.0, what="the injected report")
    sim.run_ms(3.0)  # and nothing more after it
    assert [report for _, report in sim.reports] == [bytes([0, 10, 0])], sim.reports
    command_at = next(
        cycle
        for cycle, reg, data in sim.writes
        if reg == int(Reg.CMD_TYPE) and data == INJ_TYPE_RELATIVE
    )
    report_at = sim.reports[0][0]
    reply_at = sim.console_times[sim.console_text.index(">>> ") + 3]
    payload = [
        data
        for _, reg, data in sim.writes
        if int(Reg.CMD_PAYLOAD0) <= reg <= int(Reg.CMD_PAYLOAD0) + 6
    ][-7:]
    raw = b"".join(word.to_bytes(4, "little") for word in payload)[:26]
    x, y = struct.unpack_from("<hh", raw, 12)
    assert (x, y) == (10, 0), (x, y)
    line_us = 14 * 10 * sim.divisor * 1e6 / CLOCK_HZ
    move = {
        "typed": "km.move(10,0)\\r",
        "console_reply": sim.console_text,
        "report_bytes": sim.reports[0][1].hex(),
        "line_on_the_wire_us": round(line_us, 1),
        "enter_to_command_register_us": round(microseconds(command_at - typed_at), 1),
        "enter_to_report_us": round(microseconds(report_at - typed_at), 1),
        "enter_to_reply_end_us": round(microseconds(reply_at - typed_at), 1),
        "relative_payload_hex": raw.hex(),
    }
    results["km_move"] = move
    print(
        f"  km.move(10,0): the 14 bytes took {move['line_on_the_wire_us']} us to arrive at "
        f"115200 baud; {move['enter_to_command_register_us']} us after the last one the command "
        f"register was written, and after {move['enter_to_report_us']} us report "
        f"{move['report_bytes']} was at the relay; reply {move['console_reply']!r}"
    )

    # --- a click typed in one go: press and release, two reports ------------------
    sim.clear()
    sim.type("km.left(1)\rkm.left(0)\r")
    sim.typed()
    sim.until(lambda: len(sim.reports) >= 2, within_ms=30.0, what="press and release")
    sim.run_ms(3.0)
    shown = [report for _, report in sim.reports]
    assert shown == [bytes([1, 0, 0]), bytes([0, 0, 0])], shown
    (pressed_at, _), (released_at, _) = sim.reports
    assert released_at // POLL_CYCLES > pressed_at // POLL_CYCLES
    results["click"] = {
        "reports": [report.hex() for report in shown],
        "press_to_release_ms": round(microseconds(released_at - pressed_at) / 1000, 3),
    }
    print(
        f"  km.left(1) km.left(0) typed together: reports {results['click']['reports']}, "
        f"{results['click']['press_to_release_ms']} ms apart"
    )

    # --- a moving mouse: the move rides on its own report -------------------------
    sim.clear()
    sim.mouse_moves(bytes([0, 0, 2]))
    sim.run_ms(4.0)
    sim.clear()
    synthesised = sim.get("synthesized_reports")
    sim.type("km.move(5,-3)\r")
    sim.typed()
    sim.run_ms(8.0)
    shown = [report for _, report in sim.reports]
    carrying = [report for report in shown if report != bytes([0, 0, 2])]
    assert carrying == [bytes([0, 5, 0xFF])], shown  # the mouse's own Y of 2, plus -3
    assert sim.get("synthesized_reports") == synthesised, "nothing was sent that it did not send"
    results["moving"] = {"reports": len(shown), "carrying": carrying[0].hex()}
    print(
        f"  moving mouse (own report 000002 every 1 ms) + km.move(5,-3): {len(shown)} reports, "
        f"one of them {carrying[0].hex()}, the rest untouched"
    )
    sim.mouse_moves(None)
    results["stack_bytes_used"] = sim.stack_bytes_used()
    print(f"  deepest the stack went: {results['stack_bytes_used']} bytes")


def scenario_passthrough(sim: Sim, results: dict) -> None:
    sim.power_on(hold_core=True)
    sim.plug_in_mouse(BOOT_MOUSE)
    sim.type("kmmode makcu\rkm.move(10,0)\r")  # nobody is listening
    for report in NATIVE_REPORTS:
        sim.mouse_reports(report)
    sim.run_ms(8.0)
    shown = [report for _, report in sim.reports]
    assert shown == NATIVE_REPORTS, shown
    assert not sim.get("link_ready") and not sim.get("map_active")
    assert sim.get("native_reports") == len(NATIVE_REPORTS)
    assert sim.get("synthesized_reports") == 0 and sim.get("mutated_reports") == 0
    assert sim.console_text == "" and sim.get("instructions") == 0
    results["passthrough"] = {
        "reports_in": [report.hex() for report in NATIVE_REPORTS],
        "identical_out": True,
        "link_ready": 0,
    }
    print(
        f"  core held in reset: {len(shown)} reports of 1 to 64 bytes in, the same bytes out; "
        "link_ready stayed 0; nothing typed had any effect"
    )


def scenario_watchdog(sim: Sim, results: dict) -> None:
    boot_to_ready(sim, results)
    sim.type("km.left(1)\r")
    sim.typed()
    sim.until(lambda: sim.reports, within_ms=5.0, what="the press")
    assert sim.reports[-1][1] == bytes([1, 0, 0])
    # The core stops dead, mid-session, with a button held down.
    sim.set("hold_core", 1)
    lost_ms = sim.until(lambda: not sim.get("link_ready"), within_ms=40.0, what="the link dropping")
    assert not sim.get("map_active")
    sim.clear()
    for report in NATIVE_REPORTS:
        sim.mouse_reports(report)
    sim.run_ms(8.0)
    shown = [report for _, report in sim.reports]
    assert shown == NATIVE_REPORTS, shown
    results["watchdog"] = {
        "link_dropped_after_ms": round(lost_ms, 2),
        "watchdog_ms": WATCHDOG_SLOTS * SLOT_CYCLES * 1000 / CLOCK_HZ,
        "reports_after": "identical",
    }
    print(
        f"  core stopped with a button held: link_ready fell after "
        f"{results['watchdog']['link_dropped_after_ms']} ms (watchdog "
        f"{results['watchdog']['watchdog_ms']} ms), the map went with it, and {len(shown)} "
        "reports then passed byte for byte"
    )


def scenario_restart(sim: Sim, results: dict) -> None:
    """A core that crashes is made harmless, reset, and comes back by itself."""
    boot_to_ready(sim, results)
    sim.type("km.left(1)\r")
    sim.typed()
    sim.until(lambda: sim.reports, within_ms=5.0, what="the press")
    # Every instruction becomes an illegal one: the core traps and stops.
    empty = (ctypes.c_uint32 * 1)(0)
    sim.lib.sim_load_rom(sim.handle, empty, ctypes.c_uint32(0))
    lost_ms = sim.until(lambda: not sim.get("link_ready"), within_ms=40.0, what="the link dropping")
    # Reset after reset finds the same broken program; reports pass meanwhile.
    restart_ms = RESTART_SLOTS * SLOT_CYCLES * 1000 / CLOCK_HZ
    sim.clear()
    for report in NATIVE_REPORTS:
        sim.mouse_reports(report)
    sim.run_ms(2.5 * restart_ms)
    assert [report for _, report in sim.reports] == NATIVE_REPORTS
    assert not sim.get("link_ready") and not sim.get("map_active")
    # Mended: the next reset boots it, and it builds the map again unasked.
    sim.lib.sim_load_rom(sim.handle, sim.rom, ctypes.c_uint32(len(sim.rom)))
    sim.clear()
    back_ms = sim.until(lambda: sim.get("map_active"), within_ms=restart_ms + 30.0, what="recovery")
    sim.run_ms(3.0)
    sim.clear()
    sim.type("kmmode makcu\rkm.move(10,0)\r")
    sim.typed()
    sim.until(lambda: sim.reports, within_ms=8.0, what="a move after recovery")
    sim.run_ms(3.0)
    shown = [report.hex() for _, report in sim.reports]
    assert shown == ["000a00"], shown  # and the held button did not survive
    results["restart"] = {
        "link_dropped_after_ms": round(lost_ms, 2),
        "restart_period_ms": restart_ms,
        "map_back_after_ms": round(back_ms, 2),
        "report_after_recovery": shown[0],
    }
    print(
        f"  core crashed with a button held: link dropped after {lost_ms:.1f} ms, reports passed "
        f"byte for byte through {2.5 * restart_ms:.0f} ms of failed restarts; program mended: "
        f"map back {back_ms:.1f} ms later, km.move(10,0) -> {shown[0]}"
    )


def scenario_cost(sim: Sim, results: dict) -> None:
    """What the loop costs idle, and what one command costs on top of that."""
    boot_to_ready(sim, results)
    sim.run_ms(2.0)

    def measure(milliseconds: float, action=None) -> tuple[int, int, int]:
        """(instructions, loop passes, cycles) over a stretch of simulated time."""
        instructions, passes, cycles = sim.get("instructions"), sim.loop_passes(), sim.get("cycle")
        if action is not None:
            action()
        sim.run_ms(milliseconds)
        return (
            sim.get("instructions") - instructions,
            sim.loop_passes() - passes,
            sim.get("cycle") - cycles,
        )

    instructions, passes, cycles = measure(10.0)
    idle = {
        "instructions_per_second": round(instructions * CLOCK_HZ / cycles),
        "cycles_per_instruction": round(cycles / instructions, 2),
        "loop_passes_per_second": round(passes * CLOCK_HZ / cycles),
        "instructions_per_pass": round(instructions / passes, 1),
    }
    results["idle"] = idle
    print(
        f"  idle: {idle['instructions_per_second']:,} instructions/s at "
        f"{idle['cycles_per_instruction']} cycles each; the loop goes round "
        f"{idle['loop_passes_per_second']:,} times a second, {idle['instructions_per_pass']} "
        "instructions a pass"
    )

    commands = 16
    line = "km.move(1,0)\r"
    costs = {}
    for label, prepare in (("replies on", None), ("replies off", "km.echo(0)\r")):
        if prepare:
            sim.type(prepare)
            sim.typed()
            sim.run_ms(3.0)
        sim.clear()
        sim.profile()
        typing_ms = commands * len(line) * 10 * sim.divisor * 1000 / CLOCK_HZ

        def send(line: str = line, commands: int = commands) -> None:
            sim.type(line * commands)

        instructions, passes, cycles = measure(typing_ms + 12.0, send)
        delivered = sum(report[1] for _, report in sim.reports)
        assert delivered == commands, (label, delivered)
        # The core never rests: it retires instructions at the same rate busy
        # or idle. What the commands cost is what was left over after the
        # loop's own passes.
        extra = instructions - passes * idle["instructions_per_pass"]
        profile = sim.profile()
        per_command = extra / commands
        costs[label] = {
            "commands": commands,
            "instructions_per_command": round(per_command),
            "microseconds_per_command_on_this_core": round(
                per_command * idle["cycles_per_instruction"] * 1e6 / CLOCK_HZ, 1
            ),
            "top_functions": dict(list(profile.items())[:12]),
        }
        print(
            f"  one `km.move(1,0)` with {label}: {costs[label]['instructions_per_command']:,} "
            f"instructions beyond the idle loop, "
            f"{costs[label]['microseconds_per_command_on_this_core']} us on this core"
        )
    results["command_cost"] = costs
    results["stack_bytes_used_cost"] = sim.stack_bytes_used()


def scenario_throughput(sim: Sim, results: dict) -> None:
    """How many commands a second the console carries, at several baud rates.

    A host that does not wait for replies sends `km.move(1,0)` over and over
    with nothing in between, which is the most a serial line can be asked to
    carry. Moves add up in the firmware's budget, so every count must still
    arrive, whatever the rate.
    """
    line = "km.move(1,0)\r"
    count = 200
    rows = []
    for baud in (115_200, 460_800, 1_000_000, 3_000_000):
        for echo in (True, False):
            divisor = round(CLOCK_HZ / baud)
            run = Sim(sim.core, sim.optimise, read=sim.read, console_divisor=divisor)
            try:
                boot_to_ready(run, {})
                if not echo:
                    run.type("km.echo(0)\r")
                    run.typed()
                    run.run_ms(2.0)
                run.clear()
                started = run.get("cycle")
                run.type(line * count)
                finished = run.typed(within_ms=3000.0)

                def delivered(run: Sim = run) -> int:
                    return sum(report[1] for _, report in run.reports if len(report) == 3)

                with contextlib.suppress(AssertionError):  # a shortfall is reported below
                    run.until(
                        lambda delivered=delivered: delivered() >= count,
                        within_ms=300.0,
                        what="every count",
                    )
                run.run_ms(4.0)
                arrived = delivered()
                # Let the replies still queued for the line go out first: at
                # 115200 baud a full reply buffer alone takes 90 ms to send.
                run.run_ms(12_000_000 / baud)
                run.clear()
                run.type("stats\r")
                with contextlib.suppress(AssertionError):
                    run.until(
                        lambda run=run: re.search(r"txdrop=\d+ ", run.console_text),
                        within_ms=20.0 + 6_000_000 / baud,
                        what="stats",
                    )
                dropped = re.search(r"txdrop=(\d+) ", run.console_text)
                seconds = (finished - started) / CLOCK_HZ
                row = {
                    "baud": baud,
                    "replies": "on" if echo else "off",
                    "commands_sent": count,
                    "commands_per_second_offered": round(count / seconds),
                    "counts_delivered": arrived,
                    "reply_bytes_dropped": int(dropped.group(1)) if dropped else None,
                }
                rows.append(row)
                print(
                    f"  {baud:>9} baud, replies {row['replies']:>3}: "
                    f"{row['commands_per_second_offered']:>6} commands/s sent, "
                    f"{row['counts_delivered']:>3} of {count} counts delivered, reply bytes "
                    f"dropped: {row['reply_bytes_dropped']}",
                    flush=True,
                )
            finally:
                run.close()
    results["throughput"] = rows


def scenario_sustained(sim: Sim, results: dict) -> None:
    """Whether the console keeps up when commands never stop coming.

    The 200 commands of `throughput` are few enough for the buffers on the way
    to hide a core that is too slow. This sends 1,000 `km.move(1,0)` with
    nothing in between, at the standard baud rates, and counts what arrives:
    a rate at which all 1,000 do is one the core sustains.
    """
    line = "km.move(1,0)\r"
    count = 1000
    rows = []
    for baud in (115_200, 230_400, 460_800, 921_600):
        for echo in (False, True):
            divisor = round(CLOCK_HZ / baud)
            run = Sim(sim.core, sim.optimise, read=sim.read, console_divisor=divisor)
            try:
                boot_to_ready(run, {})
                if not echo:
                    run.type("km.echo(0)\r")
                    run.typed()
                    run.run_ms(2.0)
                run.clear()
                started = run.get("cycle")
                run.type(line * count)
                finished = run.typed(within_ms=3000.0)

                def delivered(run: Sim = run) -> int:
                    return sum(report[1] for _, report in run.reports if len(report) == 3)

                with contextlib.suppress(AssertionError):  # a shortfall is reported below
                    run.until(
                        lambda delivered=delivered: delivered() >= count,
                        within_ms=300.0,
                        what="every count",
                    )
                run.run_ms(4.0)
                seconds = (finished - started) / CLOCK_HZ
                row = {
                    "baud": baud,
                    "actual_baud": round(CLOCK_HZ / divisor),
                    "replies": "on" if echo else "off",
                    "commands_sent": count,
                    "commands_per_second_offered": round(count / seconds),
                    "counts_delivered": delivered(),
                    "reports": sum(1 for _, report in run.reports if len(report) == 3),
                }
                rows.append(row)
                print(
                    f"  {baud:>9} baud, replies {row['replies']:>3}: "
                    f"{row['commands_per_second_offered']:>6} commands/s for "
                    f"{seconds * 1000:.0f} ms, {row['counts_delivered']:>4} of {count} counts "
                    f"delivered in {row['reports']} reports",
                    flush=True,
                )
            finally:
                run.close()
    results["sustained"] = rows


#: What is plugged in, its descriptor among the firmware's test fixtures, and
#: the report `km.move(10,0)` must put out while it lies still: worked out by
#: hand from the layout hid_fixtures.h documents for each, not from the code
#: under test. None: the firmware must not treat it as a mouse.
DEVICES = (
    ("boot mouse, 3-byte reports", "HID_FIXTURE_BOOT_MOUSE", "000a00"),
    (
        "gaming mouse: report ID 2, 16-bit axes, wheel and pan",
        "HID_FIXTURE_ID_MOUSE_16BIT",
        "02000a0000000000",
    ),
    ("mouse with 12-bit axes across byte boundaries", "HID_FIXTURE_MOUSE_12BIT", "000a0000"),
    ("gamepad, report ID 1, 64-byte reports", "HID_FIXTURE_GAMEPAD_DS4_SHAPED", None),
    ("boot keyboard", "HID_FIXTURE_BOOT_KEYBOARD", None),
)


def move_on(run: Sim) -> list[str]:
    """Type `km.move(10,0)` and return the reports that follow, as hex."""
    run.clear()
    run.type("kmmode makcu\r")
    run.expect_console("kmmode makcu\r\n>>> ")
    run.clear()
    run.type("km.move(10,0)\r")
    run.typed()
    run.expect_console("\r\n>>> ")
    with contextlib.suppress(AssertionError):  # no report is an answer too
        run.until(lambda: run.reports, within_ms=5.0, what="a report")
    run.run_ms(3.0)
    return [report.hex() for _, report in run.reports]


def scenario_devices(sim: Sim, results: dict) -> None:
    """Every descriptor the firmware's own tests use, parsed on the core.

    The other scenarios plug in the simplest mouse there is. This plugs in
    each fixture in turn and records whether the core's firmware built a map
    for it, how long that took, how deep the stack went doing it, and, for a
    mouse, that a typed move lands in the field its descriptor names.
    """
    rows = []
    for what, name, expected in DEVICES:
        descriptor = fixture(name)
        run = Sim(sim.core, sim.optimise, read=sim.read)
        try:
            run.power_on()
            run.plug_in_mouse(descriptor)
            committed_ms = None
            with contextlib.suppress(AssertionError):
                committed_ms = run.until(
                    lambda run=run: run.get("map_active"), within_ms=60.0, what="map commit"
                )
            if committed_ms is None:
                # The firmware calls a device "not a mouse" only once its
                # descriptors have been quiet for 64 ms (inj_session.h,
                # INJ_SESSION_SETTLE_SLOTS); ask after that, not around it.
                run.run_ms(10.0)
            run.expect_console("hurra> ")
            shown = move_on(run)
            row = {
                "device": what,
                "fixture": name,
                "descriptor_bytes": len(descriptor),
                "map_committed_after_ms": None if committed_ms is None else round(committed_ms, 2),
                "move_reply": run.console_text,
                "reports_after_move": shown,
                "stack_bytes_used": run.stack_bytes_used(),
            }
            if expected is not None:
                assert committed_ms is not None, f"no map for the {what}"
                assert shown == [expected], (what, shown)
            else:
                # A pad gets a map and a keyboard does not; neither is a mouse.
                is_keyboard = name == "HID_FIXTURE_BOOT_KEYBOARD"
                assert (committed_ms is None) == is_keyboard, (what, committed_ms)
                assert not shown, (what, shown)
                assert "km.move(!nomouse)" in run.console_text, (what, run.console_text)
            rows.append(row)
            map_text = (
                "no map" if committed_ms is None else f"map committed after {committed_ms:.2f} ms"
            )
            print(
                f"  {what} ({len(descriptor)}-byte descriptor): {map_text}; km.move(10,0) -> "
                f"reports {shown}, reply {run.console_text!r}; stack "
                f"{row['stack_bytes_used']} bytes",
                flush=True,
            )
        finally:
            run.close()
    results["devices"] = rows


#: hid_fields.h HID_FIELDS_MAX_REPORT_IDS: input report IDs one descriptor may use.
MAX_INPUT_IDS = 16
#: How often `descriptors` looks whether the loop has come round, in microseconds.
WATCH_STEP_US = 25


def vendor_collection(report_id: int, *, feature: bool) -> bytes:
    """A vendor-defined application with one 63-byte report, as gaming devices carry."""
    return bytes([
        0x06, 0x00, 0xFF,  # Usage Page (Vendor 0xFF00)
        0x09, 0x01,        # Usage (1)
        0xA1, 0x01,        # Collection (Application)
        0x85, report_id,   #   Report ID
        0x09, 0x02,        #   Usage (2)
        0x15, 0x00,        #   Logical Minimum (0)
        0x26, 0xFF, 0x00,  #   Logical Maximum (255)
        0x75, 0x08,        #   Report Size (8)
        0x95, 0x3F,        #   Report Count (63)
        0xB1 if feature else 0x81, 0x02,  # Feature or Input (Data, Var, Abs)
        0xC0,              # End Collection
    ])  # fmt: skip


def long_descriptor(name: str, target_bytes: int, *, first_id: int, input_ids_used: int) -> bytes:
    """A fixture followed by vendor reports, up to a size, inside the firmware's limits.

    Vendor input reports first, as many as the walker's report-ID table has
    room for, then vendor feature reports, which is how a real descriptor
    grows long (a DualShock 4's 507 bytes are mostly feature reports).
    """
    descriptor = bytearray(fixture(name))
    report_id = first_id
    inputs = input_ids_used
    while len(descriptor) + len(vendor_collection(report_id, feature=True)) <= target_bytes:
        feature = inputs >= MAX_INPUT_IDS - 1
        descriptor += vendor_collection(report_id, feature=feature)
        inputs += 0 if feature else 1
        report_id += 1
    return bytes(descriptor)


def watch(run: Sim, milliseconds: float) -> tuple[int, float | None]:
    """(longest stretch without a loop pass in us, ms until the map was committed)."""
    longest = current = 0
    committed = None
    passes = run.loop_passes()
    for step in range(int(milliseconds * 1000 / WATCH_STEP_US)):
        run.run(WATCH_STEP_US * CLOCK_HZ // 1_000_000)
        now = run.loop_passes()
        if now == passes:
            current += WATCH_STEP_US
        else:
            longest = max(longest, current + WATCH_STEP_US)
            current = 0
        passes = now
        if committed is None and run.get("map_active"):
            committed = (step + 1) * WATCH_STEP_US / 1000
    return max(longest, current), committed


def scenario_descriptors(sim: Sim, results: dict) -> None:
    """How long the loop stays away while the firmware works a descriptor out.

    Judging a descriptor (both layout compilers, then building the map) is
    done in one go, and while it runs nothing else does: not the console, and
    not the write that tells the plane the core is alive. On a core this slow
    that step has to be shown to fit inside the watchdog, for the largest
    descriptor the firmware accepts. Measured to within one watch step.
    """
    devices = [
        ("boot mouse", fixture("HID_FIXTURE_BOOT_MOUSE"), "000a00"),
        ("gaming mouse, report ID", fixture("HID_FIXTURE_ID_MOUSE_16BIT"), "02000a0000000000"),
        ("gamepad", fixture("HID_FIXTURE_GAMEPAD_DS4_SHAPED"), None),
        ("boot keyboard", fixture("HID_FIXTURE_BOOT_KEYBOARD"), None),
        (
            "gamepad + vendor feature reports, to a DualShock 4's 507 bytes",
            long_descriptor("HID_FIXTURE_GAMEPAD_DS4_SHAPED", 507, first_id=6, input_ids_used=16),
            None,
        ),
    ]
    for size in (512, 1024, 2048):
        devices.append((
            f"gaming mouse + vendor reports, to {size} bytes",
            long_descriptor("HID_FIXTURE_ID_MOUSE_16BIT", size, first_id=3, input_ids_used=1),
            "02000a0000000000",
        ))  # fmt: skip
    watchdog_us = WATCHDOG_SLOTS * SLOT_CYCLES * 1_000_000 // CLOCK_HZ
    rows = []
    for what, descriptor, expected in devices:
        run = Sim(sim.core, sim.optimise, read=sim.read)
        try:
            run.power_on()
            run.plug_in_mouse(descriptor)
            longest, committed = watch(run, 80.0)
            assert run.get("link_ready"), f"the watchdog ran out on the {what}"
            assert longest < watchdog_us, (what, longest)
            shown = move_on(run)
            assert shown == ([expected] if expected else []), (what, shown)
            row = {
                "device": what,
                "descriptor_bytes": len(descriptor),
                "longest_stretch_without_a_loop_pass_us": longest,
                "map_committed_after_ms": committed,
                "reports_after_move": shown,
                "stack_bytes_used": run.stack_bytes_used(),
            }
            rows.append(row)
            print(
                f"  {what} ({len(descriptor)} bytes): longest stretch without a loop pass "
                f"{longest} us of the watchdog's {watchdog_us}; map "
                f"{f'after {committed:.2f} ms' if committed else 'none'}; km.move(10,0) -> {shown}",
                flush=True,
            )
        finally:
            run.close()
    results["descriptors"] = rows


SCENARIOS = {
    "command": scenario_command,
    "passthrough": scenario_passthrough,
    "watchdog": scenario_watchdog,
    "restart": scenario_restart,
    "cost": scenario_cost,
    "devices": scenario_devices,
    "descriptors": scenario_descriptors,
    "throughput": scenario_throughput,
    "sustained": scenario_sustained,
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenarios", nargs="*", default=list(SCENARIOS))
    parser.add_argument("--core", default="vexriscv-imc", choices=sorted(CORES))
    parser.add_argument("--read", default="direct", choices=READ_PATHS)
    parser.add_argument("--optimise", default="-O1")
    args = parser.parse_args()
    below_normal_priority()  # the long scenarios hold a processor for twenty minutes

    out = OUT / "e2e" / build_name(args.core, args.read)
    out.mkdir(parents=True, exist_ok=True)
    path = out / "results.json"
    results: dict = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    results["core"] = args.core
    results["read_path"] = args.read
    for name in args.scenarios:
        print(f"{name}:", flush=True)
        sim = Sim(args.core, args.optimise, read=args.read)
        try:
            started = time.monotonic()
            SCENARIOS[name](sim, results)
            simulated = microseconds(sim.get("cycle")) / 1000
            wall = time.monotonic() - started
            print(f"  [{simulated:.1f} ms simulated in {wall:.0f} s]", flush=True)
        finally:
            sim.close()
        path.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"all scenarios passed; figures in {path}")


if __name__ == "__main__":
    main()
