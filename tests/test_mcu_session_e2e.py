"""The firmware's injection session against the simulated gateware, slot by slot.

``tests/_mcu_session_bridge.c`` runs the MCXN947's own ``inj_session.c``,
``kmcmd.c`` and descriptor handling as a process; each simulated 125 us slot
here hands it the frame the gateware sent and feeds the gateware the frame it
answers with. Nothing is scripted on either side: the descriptor fragments are
the gateware's export, the map is whatever the firmware compiles from them, and
the commands are console lines.

What it shows is the reason DESCRIPTOR_FRAGMENT carries an endpoint number. The
MCU used to learn the endpoint from the device's first report, so a mouse lying
still after it was plugged in, or after the MCU link dropped, had no map and
every ``km.*`` line answered ``notready`` until someone nudged it.
"""

import subprocess
from pathlib import Path

import pytest
from _descriptor_store_helpers import seed_descriptor
from amaranth.sim import Simulator
from test_click_hold_e2e import RelayLog
from test_injection_e2e import IntegrationHarness, push_report, request_tx_byte, send_rx
from test_mcu_compiled_map_e2e import HOST_WARNINGS, MCU_ROOT, _c_fixture_bytes, needs_cc

BRIDGE_SOURCE = Path(__file__).with_name("_mcu_session_bridge.c")
BRIDGE_MODULES = (
    "inj_session.c",
    "inj_command.c",
    "inj_map_build.c",
    "spi_frame.c",
    "hid_item.c",
    "hid_fields.c",
    "hid_mouse_layout.c",
    "hid_pad_layout.c",
    "hid_descriptor_reassembly.c",
    "hid_descriptor_set.c",
    "kmcmd.c",
    "link.c",  # its portable half: link_scale_absolute()
)

#: Simulated cycles per 125 us slot (7,500 on hardware). Room for the engine to
#: walk a report and for one telemetry frame to be read out byte by byte.
SLOT_CYCLES = 600

#: inj_phase_t, as the bridge prints it.
PHASE_WAIT_REPORT = 3
PHASE_INJECTING = 8

MOUSE_INTERFACE = 0
MOUSE_ENDPOINT = 1
PAD_INTERFACE = 3
PAD_ENDPOINT = 4

ACK = "\\r\\n>>>"  # CR LF and the MAKCU prompt, as the bridge escapes them


def _build_bridge(tmp_path: Path) -> Path:
    binary = tmp_path / "mcu_session_bridge"
    subprocess.run(
        [
            "cc",
            "-std=c11",
            *HOST_WARNINGS,
            "-isystem",
            str(MCU_ROOT / "include"),
            "-I",
            str(MCU_ROOT / "src"),
            str(BRIDGE_SOURCE),
            *(str(MCU_ROOT / "src" / name) for name in BRIDGE_MODULES),
            "-o",
            str(binary),
        ],
        check=True,
        capture_output=True,
    )
    return binary


class Firmware:
    """The bridge process: one request line in, one reply line out."""

    def __init__(self, binary: Path) -> None:
        self._process = subprocess.Popen(
            [str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
        )

    def ask(self, request: str) -> str:
        assert self._process.stdin is not None and self._process.stdout is not None
        self._process.stdin.write(request + "\n")
        self._process.stdin.flush()
        reply = self._process.stdout.readline().rstrip("\r\n")
        assert reply and not reply.startswith("ERROR"), (request, reply)
        return reply

    def console(self, line: str) -> str:
        """Type one console line; return the firmware's reply text."""
        verdict, _, reply = self.ask(f"K {line}").removeprefix("K ").partition(" ")
        assert verdict == "1", f"{line!r} was not taken as a km/pad command"
        return reply

    def close(self) -> None:
        if self._process.poll() is None:
            assert self._process.stdin is not None
            self._process.stdin.write("Q\n")
            self._process.stdin.close()
            self._process.wait(timeout=10)


@pytest.fixture
def firmware(tmp_path: Path):
    process = Firmware(_build_bridge(tmp_path))
    yield process
    process.close()


class Slots(RelayLog):
    """The plane's clock, relay and SPI link, with the firmware on the far end.

    Start-of-frame and the hold clock tick every ``SLOT_CYCLES`` whatever else
    is going on, as the scheduler and the slot counter do. ``reports`` (from
    ``RelayLog``) is everything the plane handed the relay.
    """

    def __init__(self, ctx, harness, firmware: Firmware) -> None:
        super().__init__(ctx, harness.plane)
        self._harness = harness
        self._firmware = firmware
        self._cycle = 0
        self.phase = 0
        self.ready = False
        self.frames_to_fpga: list[int] = []

    async def tick(self, domain: str = "usb") -> None:
        plane = self._plane
        boundary = self._cycle % SLOT_CYCLES == 0
        if boundary:
            self.set(plane.hold_clock, (self.get(plane.hold_clock) + 1) & 0xFFFF_FFFF)
        self.set(plane.sof_tick, int(boundary))
        self._cycle += 1
        await super().tick(domain)

    async def slot(self) -> None:
        """One slot: at most one frame each way, then on to the next boundary."""
        plane = self._plane
        if self.get(plane.tx_valid):
            frame_type = self.get(plane.tx_type)
            self.set(plane.tx_fill_start, 1)
            await self.tick()
            self.set(plane.tx_fill_start, 0)
            payload = bytes([await request_tx_byte(self, plane, address) for address in range(26)])
            self.set(plane.tx_ready, 1)
            await self.tick()
            self.set(plane.tx_ready, 0)
            self._firmware.ask(f"RX {frame_type:02x} {payload.hex()}")

        words = self._firmware.ask("T").split()
        status = dict(word.split("=") for word in words if "=" in word)
        self.phase = int(status["phase"])
        self.ready = status["ready"] == "1"
        if words[0] == "TX":
            frame_type, sequence, payload = int(words[1], 16), int(words[2], 16), words[3]
            self.frames_to_fpga.append(frame_type)
            await send_rx(self, plane, frame_type, bytes.fromhex(payload), sequence=sequence)

        await self.tick()
        while self._cycle % SLOT_CYCLES:
            await self.tick()

    async def run(self, slots: int) -> None:
        for _ in range(slots):
            await self.slot()

    async def until_ready(self, *, within: int = 120) -> int:
        """Run until the firmware would take a command; return the slots it took."""
        for taken in range(within):
            if self.ready:
                return taken
            await self.slot()
        raise AssertionError(f"the session was still in phase {self.phase} after {within} slots")

    async def link(self, up: bool) -> None:
        """Raise or drop mcu_ready, as both ends see it."""
        self.set(self._plane.link_ready, int(up))
        self._firmware.ask(f"L {int(up)}")


def _run(bench, firmware: Firmware) -> None:
    harness = IntegrationHarness()
    simulation = Simulator(harness)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(raw_ctx) -> None:
        slots = Slots(raw_ctx, harness, firmware)
        slots.set(harness.plane.tx_ready, 0)
        slots.set(harness.plane.session_active, 1)
        await bench(slots, harness)

    simulation.add_testbench(wrapped)
    simulation.run()


async def _enumerate(slots: Slots, harness, descriptor: bytes, *, interface: int, endpoint: int):
    """What the host has when enumeration ends: the descriptor and its endpoint."""
    export = harness.plane.descriptor_export
    if endpoint:
        slots.set(export.endpoint_count, 1)
        slots.set(export.endpoint_interfaces[0], interface)
        slots.set(export.endpoint_numbers[0], endpoint)
    await seed_descriptor(
        slots, harness.store, dtype=0x22, index=0, w_index=interface, data=descriptor
    )


@needs_cc
def test_a_mouse_that_never_moves_is_commanded_after_enumeration_and_a_link_drop(
    tmp_path: Path, firmware: Firmware
) -> None:
    descriptor = _c_fixture_bytes(tmp_path, "HID_FIXTURE_BOOT_MOUSE")

    async def bench(slots: Slots, harness) -> None:
        plane = harness.plane
        await _enumerate(
            slots, harness, descriptor, interface=MOUSE_INTERFACE, endpoint=MOUSE_ENDPOINT
        )
        await slots.link(True)

        # Descriptor out, compiled, map up and committed: no report involved.
        await slots.until_ready()
        assert slots.get(plane.native_report_count) == 0
        assert slots.get(plane.map_store.active_valid)

        assert firmware.console("km.move(5,-3)") == "km.move(5,-3)" + ACK
        await slots.run(6)
        assert [report for _, report in slots.reports] == [bytes([0, 5, 0xFD])]
        assert firmware.console("km.left(1)") == "km.left(1)" + ACK
        await slots.run(6)
        assert slots.reports[-1][1] == bytes([1, 0, 0])

        # The MCU link drops: the gateware discards the map and the firmware
        # says so. It comes back: the map is there again, the mouse untouched.
        await slots.link(False)
        await slots.run(4)
        assert not slots.get(plane.map_store.active_valid)
        assert firmware.console("km.left(1)") == "km.left(!notready)" + ACK
        await slots.link(True)
        await slots.until_ready()
        assert slots.get(plane.native_report_count) == 0

        slots.reports.clear()
        assert firmware.console("km.right(1)") == "km.right(1)" + ACK
        await slots.run(6)
        # The left button died with the old session; only the new press shows.
        assert [report for _, report in slots.reports] == [bytes([2, 0, 0])]

    _run(bench, firmware)


@needs_cc
def test_a_pad_that_never_reports_is_commanded_after_enumeration(
    tmp_path: Path, firmware: Firmware
) -> None:
    descriptor = _c_fixture_bytes(tmp_path, "HID_FIXTURE_GAMEPAD_DS4_SHAPED")

    async def bench(slots: Slots, harness) -> None:
        plane = harness.plane
        await _enumerate(slots, harness, descriptor, interface=PAD_INTERFACE, endpoint=PAD_ENDPOINT)
        await slots.link(True)
        await slots.until_ready()
        assert slots.get(plane.native_report_count) == 0
        assert slots.get(plane.map_store.active_native_only)

        # Mouse commands are refused by what the pad IS, not by "not ready".
        assert firmware.console("km.move(1,1)") == "km.move(!nomouse)" + ACK
        assert firmware.console("pad.hat(2)") == "pad.hat(2)" + ACK
        await slots.run(6)
        # Committed in the gateware, and nothing was synthesised for a pad.
        assert slots.get(plane.engine.held_mask) == 1 << 6
        assert slots.reports == []

    _run(bench, firmware)


@needs_cc
def test_an_image_that_does_not_name_the_endpoint_still_waits_for_a_report(
    tmp_path: Path, firmware: Firmware
) -> None:
    """Gateware older than the endpoint field sends 0 there: the old behaviour."""
    descriptor = _c_fixture_bytes(tmp_path, "HID_FIXTURE_BOOT_MOUSE")

    async def bench(slots: Slots, harness) -> None:
        plane = harness.plane
        await _enumerate(slots, harness, descriptor, interface=MOUSE_INTERFACE, endpoint=0)
        await slots.link(True)
        await slots.run(40)
        assert slots.phase == PHASE_WAIT_REPORT and not slots.ready
        assert firmware.console("km.move(5,-3)") == "km.move(!notready)" + ACK
        assert slots.frames_to_fpga == []

        # The device moves: its report names the endpoint and the map goes up.
        await push_report(
            slots, plane, bytes([0, 1, 0]), interface=MOUSE_INTERFACE, endpoint=MOUSE_ENDPOINT
        )
        await slots.until_ready()
        assert slots.phase == PHASE_INJECTING
        assert firmware.console("km.move(5,-3)") == "km.move(5,-3)" + ACK

    _run(bench, firmware)
