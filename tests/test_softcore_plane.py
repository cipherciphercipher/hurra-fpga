"""The injection plane behind controller registers, with no core attached.

``softcore_plane.RegisterInjectionDataPlane`` and
``softcore_bus.ControllerRegisters`` replace the SPI link, the descriptor
exporter and the report monitor for a controller that lives in the FPGA. Here a
testbench plays the core: it reads and writes the registers exactly as the
firmware in firmware/softcore/src/main.c does.

First and last is the property the whole design leans on: with no controller
writing ``CTRL.alive``, every report reaches the clone byte for byte.
"""

import zlib

import pytest
from _cadence_bench import mouse_entries
from _descriptor_store_helpers import seed_descriptor
from amaranth import Elaboratable, Module
from amaranth.sim import Simulator
from test_injection_e2e import push_report

from hurra_cynthion.descriptors import DescriptorStore
from hurra_cynthion.injection_wire import (
    INJ_MAP_STATUS_STATUS_COMMIT_ACCEPTED,
    INJ_RELATIVE_FLAG_X,
    INJ_TYPE_MAP_BEGIN,
    INJ_TYPE_MAP_COMMIT,
    INJ_TYPE_MAP_ENTRY,
    INJ_TYPE_RELATIVE,
    MapBeginPayload,
    MapCommitPayload,
    RelativePayload,
)
from hurra_cynthion.opportunity import ReportOpportunityTracker
from hurra_cynthion.relay import ReportRelay
from hurra_cynthion.softcore_bus import ControllerRegisters
from hurra_cynthion.softcore_plane import RegisterInjectionDataPlane
from hurra_cynthion.softcore_regs import FIELDS, TAP_BYTES, Reg

ENDPOINT = 1
INTERFACE = 0
#: A slot short enough to simulate many of, and a watchdog of a few of them.
SLOT_CYCLES = 64
WATCHDOG_SLOTS = 4
UART_DIVISOR = 8


class Harness(Elaboratable):
    """Store -> plane -> relay, the tracker closing the loop, registers on top."""

    def __init__(self, **register_options) -> None:
        self.store = DescriptorStore()
        self.plane = RegisterInjectionDataPlane(self.store, max_fields=8)
        self.registers = ControllerRegisters(
            self.plane,
            self.store,
            slot_cycles=SLOT_CYCLES,
            watchdog_slots=WATCHDOG_SLOTS,
            uart_divisor=UART_DIVISOR,
            **register_options,
        )
        self.relay = ReportRelay(initial_slot_numbers=(ENDPOINT,), fifo_depth=128)
        self.tracker = ReportOpportunityTracker()

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()
        m.submodules.store = self.store
        m.submodules.plane = plane = self.plane
        m.submodules.registers = registers = self.registers
        m.submodules.relay = relay = self.relay
        m.submodules.tracker = tracker = self.tracker
        m.d.comb += [
            relay.report_valid.eq(plane.output_valid),
            relay.report_data.eq(plane.output_data),
            relay.report_first.eq(plane.output_first),
            relay.report_last.eq(plane.output_last),
            relay.report_endpoint.eq(plane.output_endpoint),
            plane.output_ready.eq(relay.report_ready),
            tracker.enable.eq(1),
            tracker.taken.eq(plane.stationary_taken),
            tracker.taken_endpoint.eq(plane.stationary_taken_endpoint),
            plane.stationary_endpoints.eq(tracker.opportunities),
            plane.sof_tick.eq(registers.slot_start | tracker.opened),
            plane.hold_clock.eq(registers.slot_counter),
            plane.link_ready.eq(registers.link_ready),
            registers.session_active.eq(plane.session_active),
            # The console's line looped back, for the UART test.
            registers.uart_rx.eq(registers.uart_tx),
        ]
        return m


class Core:
    """The bus master: what the firmware's SOC_REG() reads and writes do."""

    def __init__(self, ctx, harness: Harness) -> None:
        self._ctx = ctx
        self.harness = harness
        self.reports: list[bytes] = []
        self._current = bytearray()

    # get, set and tick are all the helpers borrowed from the other end-to-end
    # tests use, so they run unchanged against this.
    def get(self, signal):
        return self._ctx.get(signal)

    def set(self, signal, value) -> None:
        self._ctx.set(signal, value)

    async def tick(self, domain: str = "usb") -> None:
        relay = self.harness.relay
        if self.get(relay.report_valid):
            self._current.append(self.get(relay.report_data))
            if self.get(relay.report_last):
                self.reports.append(bytes(self._current))
                self._current.clear()
        await self._ctx.tick(domain)

    async def run(self, cycles: int) -> None:
        for _ in range(cycles):
            await self.tick()

    async def _access(self, register: int, *, write: bool, value: int = 0) -> int:
        registers = self.harness.registers
        self.set(registers.bus_adr, int(register))
        self.set(registers.bus_wdata, value)
        self.set(registers.bus_we, int(write))
        self.set(registers.bus_stb, 1)
        for _ in range(16):
            await self.tick()
            if self.get(registers.bus_ack):
                break
        else:
            raise AssertionError(f"register {register} was never acknowledged")
        self.set(registers.bus_stb, 0)
        self.set(registers.bus_we, 0)
        return self.get(registers.bus_rdata)

    async def read(self, register: int) -> int:
        return await self._access(register, write=False)

    async def write(self, register: int, value: int) -> None:
        await self._access(register, write=True, value=value)

    async def field(self, name: str) -> int:
        register, low, width, _meaning = FIELDS[name]
        return (await self.read(register) >> low) & ((1 << width) - 1)

    async def alive(self) -> None:
        await self.write(Reg.CTRL, 1)

    async def settle(self, cycles: int = 1_500) -> None:
        """Let the engine work, writing CTRL.alive as the firmware's loop does."""
        for _ in range(cycles // 32):
            await self.alive()
            await self.run(30)

    async def command(self, type_: int, payload: bytes, *, wait: bool = True) -> None:
        """Seven payload words, then the type: firmware command_write()."""
        padded = payload + bytes(28 - len(payload))
        for word in range(7):
            await self.write(
                Reg.CMD_PAYLOAD0 + word, int.from_bytes(padded[4 * word : 4 * word + 4], "little")
            )
        await self.write(Reg.CMD_TYPE, type_)
        for _ in range(4_000 if wait else 0):
            if not await self.field("CTRL_CMD_PENDING"):
                return
            await self.alive()
        assert not wait, "the plane never took the command"

    async def upload_map(self, *, map_generation: int = 1) -> int:
        """MAP_BEGIN, the entries and MAP_COMMIT; return MAP_STATUS.status."""
        generation = self.get(self.harness.store.descriptor_generation)
        entries = mouse_entries(descriptor_generation=generation)
        blob = b"".join(entry.to_bytes() for entry in entries)
        metadata = {
            "descriptor_generation": generation,
            "map_generation": map_generation,
            "entry_count": len(entries),
            "layout_count": 1,
            "flags": 0,
            "entries_crc32": zlib.crc32(blob),
        }
        await self.command(INJ_TYPE_MAP_BEGIN, MapBeginPayload(**metadata).to_bytes())
        for entry in entries:
            await self.command(INJ_TYPE_MAP_ENTRY, entry.to_bytes())
        await self.command(INJ_TYPE_MAP_COMMIT, MapCommitPayload(**metadata).to_bytes())
        for _ in range(4_000):
            await self.alive()
            if await self.field("CTRL_MAP_STATUS_PENDING"):
                status = await self.field("MAP_STATUS0_STATUS")
                assert await self.field("MAP_STATUS1_ACTIVE_GENERATION") == map_generation
                await self.write(Reg.MAP_STATUS0, 0)
                assert not await self.field("CTRL_MAP_STATUS_PENDING")
                return status
        raise AssertionError("no MAP_STATUS answer")

    async def move(self, x: int, *, sequence: int = 1, wait: bool = True) -> None:
        payload = RelativePayload(
            lease_generation=1,
            map_generation=1,
            command_sequence=sequence,
            target_frame=0,
            interface_number=INTERFACE,
            endpoint_number=ENDPOINT,
            report_id=0,
            flags=INJ_RELATIVE_FLAG_X,
            x=x,
            y=0,
            wheel=0,
            pan=0,
            hold_reports=0,
        )
        await self.command(INJ_TYPE_RELATIVE, payload.to_bytes(), wait=wait)

    async def naked_poll(self) -> None:
        """The device is polled and has nothing to say: an opportunity opens."""
        tracker = self.harness.tracker
        self.set(tracker.poll_endpoint, ENDPOINT)
        self.set(tracker.poll_start, 1)
        await self.tick()
        self.set(tracker.poll_start, 0)
        await self.run(8)
        self.set(tracker.poll_nak, 1)
        await self.tick()
        self.set(tracker.poll_nak, 0)


def run(bench) -> None:
    harness = Harness()
    simulation = Simulator(harness)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(ctx) -> None:
        core = Core(ctx, harness)
        core.set(harness.plane.session_active, 1)
        await core.tick()
        await bench(core, harness)

    simulation.add_testbench(wrapped)
    simulation.run()


NATIVE_REPORTS = [
    bytes([0, 1, 0xFE]),
    bytes([1, 0x7F, 0x81]),
    bytes(range(1, 65)),  # the longest report the relay takes
    bytes([0xA5]),
    bytes([7, 0, 0, 3, 0xFF, 0x80, 0x01, 0x00]),
]


def test_with_no_controller_every_report_passes_byte_for_byte() -> None:
    """The safety property: nothing ever wrote CTRL.alive."""

    async def bench(core: Core, harness: Harness) -> None:
        assert not core.get(harness.registers.link_ready)
        for report in NATIVE_REPORTS:
            await push_report(core, harness.plane, report, interface=INTERFACE, endpoint=ENDPOINT)
        await core.run(200)
        assert core.reports == NATIVE_REPORTS
        assert core.get(harness.plane.native_report_count) == len(NATIVE_REPORTS)
        assert core.get(harness.plane.mutated_report_count) == 0
        assert core.get(harness.plane.synthesized_report_count) == 0

    run(bench)


def test_a_command_from_a_controller_that_is_not_alive_changes_nothing() -> None:
    """Registers written without CTRL.alive: no map, no pending command, no effect."""

    async def bench(core: Core, harness: Harness) -> None:
        plane = harness.plane
        await core.move(10, wait=False)
        assert not await core.field("CTRL_CMD_PENDING")
        assert not core.get(plane.map_store.active_valid)
        await core.naked_poll()
        for report in NATIVE_REPORTS:
            await push_report(core, plane, report, interface=INTERFACE, endpoint=ENDPOINT)
        await core.run(200)
        assert core.reports == NATIVE_REPORTS

    run(bench)


def test_a_map_and_a_move_through_the_registers_reach_the_pc() -> None:
    async def bench(core: Core, harness: Harness) -> None:
        plane = harness.plane
        await core.alive()
        assert await core.upload_map() == INJ_MAP_STATUS_STATUS_COMMIT_ACCEPTED
        assert await core.field("CTRL_MAP_ACTIVE")

        # A still device: the move goes out as a report of our own, into a
        # poll the device NAKed.
        await core.move(10)
        await core.naked_poll()
        await core.settle()
        assert core.reports == [bytes([0, 10, 0])]
        assert core.get(plane.synthesized_report_count) == 1

        # A moving device: the next move rides on its own report.
        await core.move(-3, sequence=2)
        await push_report(core, plane, bytes([1, 5, 2]), interface=INTERFACE, endpoint=ENDPOINT)
        await core.settle()
        assert core.reports[-1] == bytes([1, 2, 2])
        assert core.get(plane.command_commit_count) == 2

    run(bench)


def test_the_tap_counts_every_layout_report_and_shows_the_newest() -> None:
    async def bench(core: Core, harness: Harness) -> None:
        plane = harness.plane
        await core.alive()
        await core.write(Reg.TAP_FILTER, INTERFACE)
        before = await core.read(Reg.TAP_COUNT)
        reports = [bytes([1, 2, 3]), bytes([4, 5, 6]), bytes(range(0x10, 0x10 + 30))]
        for report in reports:
            await push_report(core, plane, report, interface=INTERFACE, endpoint=ENDPOINT)
            await core.alive()
        # A report of another interface is not the layout's: not counted.
        await push_report(core, plane, bytes([9, 9, 9]), interface=INTERFACE + 1, endpoint=2)
        await core.run(100)
        assert await core.read(Reg.TAP_COUNT) == before + len(reports)
        assert await core.field("TAP_META_LENGTH") == 30
        assert await core.field("TAP_META_ENDPOINT") == ENDPOINT
        assert not await core.field("TAP_META_BUSY")
        words = [await core.read(Reg.TAP_DATA0 + word) for word in range(TAP_BYTES // 4)]
        shown = b"".join(word.to_bytes(4, "little") for word in words)
        assert shown == reports[-1][:TAP_BYTES]

        # With a report ID asked for, only reports that start with it count.
        await core.write(Reg.TAP_FILTER, INTERFACE | (4 << 8) | (1 << 16))
        base = await core.read(Reg.TAP_COUNT)
        await push_report(core, plane, bytes([1, 2, 3]), interface=INTERFACE, endpoint=ENDPOINT)
        await push_report(core, plane, bytes([4, 7, 8]), interface=INTERFACE, endpoint=ENDPOINT)
        await core.run(100)
        assert await core.read(Reg.TAP_COUNT) == base + 1
        assert (await core.read(Reg.TAP_DATA0)) & 0xFFFFFF == 0x080704

    run(bench)


def test_a_descriptor_is_read_whole_out_of_the_store() -> None:
    descriptor = bytes((7 * index + 3) & 0xFF for index in range(300))

    async def bench(core: Core, harness: Harness) -> None:
        await seed_descriptor(core, harness.store, dtype=0x22, index=0, w_index=2, data=descriptor)
        await core.write(Reg.DESC_SELECT, 0)
        for _ in range(64):
            if not await core.field("DESC_INFO_BUSY"):
                break
        assert await core.field("DESC_INFO_VALID")
        assert await core.field("DESC_INFO_TYPE") == 0x22
        assert await core.field("DESC_INFO_LENGTH") == len(descriptor)
        assert await core.field("DESC_IDENT_W_INDEX") == 2
        assert await core.field("DESC_IDENT_GENERATION") == core.get(
            harness.store.descriptor_generation
        )
        await core.write(Reg.DESC_DATA, 0)
        assert bytes([await core.read(Reg.DESC_DATA) for _ in descriptor]) == descriptor
        # Any offset, in any order.
        await core.write(Reg.DESC_DATA, 250)
        assert await core.read(Reg.DESC_DATA) == descriptor[250]
        assert await core.read(Reg.DESC_DATA) == descriptor[251]

        # A slot that holds nothing says so.
        await core.write(Reg.DESC_SELECT, 5)
        for _ in range(64):
            if not await core.field("DESC_INFO_BUSY"):
                break
        assert not await core.field("DESC_INFO_VALID")

    run(bench)


def test_a_controller_that_stops_returns_the_plane_to_passthrough() -> None:
    """The watchdog is what the mcu_ready pin was."""

    async def bench(core: Core, harness: Harness) -> None:
        plane = harness.plane
        await core.alive()
        assert await core.upload_map() == INJ_MAP_STATUS_STATUS_COMMIT_ACCEPTED
        await core.move(10)
        assert core.get(harness.registers.link_ready)

        # The controller hangs here: no more writes to CTRL.
        await core.run((WATCHDOG_SLOTS + 2) * SLOT_CYCLES)
        assert not core.get(harness.registers.link_ready)
        assert not core.get(plane.map_store.active_valid)
        assert core.get(plane.link_loss_count) == 1

        core.reports.clear()
        for report in NATIVE_REPORTS:
            await push_report(core, plane, report, interface=INTERFACE, endpoint=ENDPOINT)
        await core.run(200)
        assert core.reports == NATIVE_REPORTS

        # And it says so when asked to stop, at once.
        await core.alive()
        assert core.get(harness.registers.link_ready)
        await core.write(Reg.CTRL, 0)
        assert not core.get(harness.registers.link_ready)

    run(bench)


@pytest.mark.parametrize("data", [b"km.move(10,0)\r\n", bytes([0x00, 0xFF, 0x55, 0xAA])])
def test_the_console_uart_carries_bytes_both_ways(data: bytes) -> None:
    """Transmit looped back to receive, so one test covers both halves."""

    async def bench(core: Core, harness: Harness) -> None:
        del harness
        assert not await core.field("UART_STATUS_RX_VALID")
        for byte in data:
            for _ in range(200):
                if await core.field("UART_STATUS_TX_READY"):
                    break
            await core.write(Reg.UART_DATA, byte)
        await core.run(12 * UART_DIVISOR)
        received = bytearray()
        for _ in data:
            word = await core.read(Reg.UART_DATA)
            assert word & 0x100, "a received byte was expected"
            received.append(word & 0xFF)
        assert bytes(received) == data
        assert not (await core.read(Reg.UART_DATA)) & 0x100
        assert not await core.field("UART_STATUS_RX_OVERFLOW")

    run(bench)
