"""The console as a USB serial port, as far as it has behaviour of its own.

``softcore_console.ConsoleStreams`` turns the controller's console, one byte
each pass of its loop, into packets for a USB endpoint, and
``ControllerRegisters`` with ``external_console`` puts such a console behind
the registers the UART console uses, so the firmware cannot tell the two
apart. LUNA's USB device around them is LUNA's own and is not simulated here.
"""

from amaranth.sim import Simulator
from test_softcore_plane import Core, Harness

from hurra_cynthion.softcore_bus import UART_RX_DEPTH, ControllerRegisters
from hurra_cynthion.softcore_console import ConsoleStreams
from hurra_cynthion.softcore_regs import Reg

# --- bytes to packets -------------------------------------------------------------


class Port:
    """The two ends of a ConsoleStreams: the controller writing, an endpoint taking."""

    def __init__(self, ctx, dut: ConsoleStreams) -> None:
        self._ctx = ctx
        self.dut = dut
        #: Every byte the endpoint took, with whether it closed a packet.
        self.taken: list[tuple[int, int]] = []

    async def tick(self, cycles: int = 1) -> None:
        ctx, tx = self._ctx, self.dut.tx
        for _ in range(cycles):
            if ctx.get(tx.valid) and ctx.get(tx.ready):
                self.taken.append((ctx.get(tx.payload), ctx.get(tx.last)))
            await ctx.tick("usb")

    async def write(self, byte: int) -> bool:
        """One UART_DATA write; False if the console had no room for it."""
        ctx, dut = self._ctx, self.dut
        accepted = bool(ctx.get(dut.tx_ready))
        ctx.set(dut.tx_data, byte)
        ctx.set(dut.tx_valid, 1)
        await self.tick()
        ctx.set(dut.tx_valid, 0)
        return accepted

    def packets(self) -> list[bytes]:
        found, current = [], bytearray()
        for byte, last in self.taken:
            current.append(byte)
            if last:
                found.append(bytes(current))
                current.clear()
        assert not current, "the last byte taken did not close its packet"
        return found


def run_streams(bench, **parameters) -> None:
    dut = ConsoleStreams(**parameters)
    simulation = Simulator(dut)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(ctx) -> None:
        ctx.set(dut.tx.ready, 1)
        await bench(ctx, Port(ctx, dut))

    simulation.add_testbench(wrapped)
    simulation.run()


def test_a_reply_written_a_byte_a_pass_leaves_as_one_packet() -> None:
    """Nothing is sent while the reply is still coming; then all of it, once."""

    async def bench(ctx, port: Port) -> None:
        del ctx
        for byte in b"km.move(10,0)":
            assert await port.write(byte)
            await port.tick(5)  # the rest of the controller's loop
        assert port.taken == [], "a packet was closed before the reply was complete"
        await port.tick(60)
        assert port.packets() == [b"km.move(10,0)"]

    run_streams(bench, depth=32, idle_cycles=20, high_water=24)


def test_replies_apart_in_time_leave_as_separate_packets() -> None:
    async def bench(ctx, port: Port) -> None:
        del ctx
        for reply in (b"abc", b"de"):
            for byte in reply:
                assert await port.write(byte)
                await port.tick(3)
            await port.tick(80)
        assert port.packets() == [b"abc", b"de"]

    run_streams(bench, depth=32, idle_cycles=20, high_water=24)


def test_a_long_reply_starts_leaving_before_it_ends() -> None:
    """Past the high-water mark it does not wait for a pause; no byte is lost."""
    data = bytes(range(40))

    async def bench(ctx, port: Port) -> None:
        del ctx
        for byte in data:
            assert await port.write(byte), "the console filled up while it could send"
        assert port.taken, "nothing left although the high-water mark was passed"
        await port.tick(40)
        assert b"".join(port.packets()) == data

    run_streams(bench, depth=16, idle_cycles=1_000, high_water=4)


def test_a_host_that_is_not_reading_makes_the_controller_wait() -> None:
    """tx_ready is the back pressure: what was accepted is all sent, in order."""

    async def bench(ctx, port: Port) -> None:
        ctx.set(port.dut.tx.ready, 0)
        accepted = bytearray()
        for byte in range(1, 40):
            if await port.write(byte):
                accepted.append(byte)
        assert len(accepted) == 16, "the console holds exactly its depth"
        assert not ctx.get(port.dut.tx_ready)
        await port.tick(100)
        assert port.taken == []
        ctx.set(port.dut.tx.ready, 1)
        await port.tick(40)
        assert b"".join(port.packets()) == bytes(accepted)
        assert ctx.get(port.dut.tx_ready)

    run_streams(bench, depth=16, idle_cycles=20, high_water=12)


def test_a_packet_exactly_as_long_as_the_high_water_mark_is_still_closed() -> None:
    """The byte that empties the FIFO carries ``last`` however sending began."""

    async def bench(ctx, port: Port) -> None:
        del ctx
        for byte in b"wxyz":
            assert await port.write(byte)
        await port.tick(30)
        assert port.packets() == [b"wxyz"]

    run_streams(bench, depth=16, idle_cycles=1_000, high_water=4)


def test_received_bytes_pass_straight_through_with_back_pressure() -> None:
    async def bench(ctx, port: Port) -> None:
        dut = port.dut
        ctx.set(dut.rx.payload, 0x6B)
        ctx.set(dut.rx.valid, 1)
        assert ctx.get(dut.rx_valid) and ctx.get(dut.rx_data) == 0x6B
        assert not ctx.get(dut.rx.ready), "the endpoint was told to go on with nobody taking"
        ctx.set(dut.rx_ready, 1)
        assert ctx.get(dut.rx.ready)
        ctx.set(dut.rx.valid, 0)
        assert not ctx.get(dut.rx_valid)

    run_streams(bench)


# --- behind the registers ---------------------------------------------------------


def run_registers(bench) -> None:
    harness = Harness(external_console=True)  # the registers built without a UART
    simulation = Simulator(harness)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(ctx) -> None:
        core = Core(ctx, harness)
        await core.tick()
        await bench(core, harness.registers)

    simulation.add_testbench(wrapped)
    simulation.run()


async def receive(core: Core, registers: ControllerRegisters, data: bytes) -> int:
    """Offer ``data`` on the console port; return how many bytes were taken."""
    taken = 0
    for byte in data:
        core.set(registers.console_rx_data, byte)
        core.set(registers.console_rx_valid, 1)
        taken += int(core.get(registers.console_rx_ready))
        await core.tick()
    core.set(registers.console_rx_valid, 0)
    return taken


def test_bytes_from_an_external_console_are_read_through_uart_data() -> None:
    data = b"km.move(10,0)\r"

    async def bench(core: Core, registers: ControllerRegisters) -> None:
        assert not await core.field("UART_STATUS_RX_VALID")
        assert await receive(core, registers, data) == len(data)
        await core.run(4)
        assert await core.field("UART_STATUS_RX_VALID")
        received = bytearray()
        for _ in data:
            word = await core.read(Reg.UART_DATA)
            assert word & 0x100, "a received byte was expected"
            received.append(word & 0xFF)
        assert bytes(received) == data
        assert not (await core.read(Reg.UART_DATA)) & 0x100

    run_registers(bench)


def test_a_written_byte_is_offered_to_the_external_console_once() -> None:
    async def bench(core: Core, registers: ControllerRegisters) -> None:
        # Not ready: the firmware sees that in UART_STATUS and does not write.
        assert not await core.field("UART_STATUS_TX_READY")
        core.set(registers.console_tx_ready, 1)
        assert await core.field("UART_STATUS_TX_READY")

        offered = []
        registers_bus = registers
        core.set(registers_bus.bus_adr, int(Reg.UART_DATA))
        core.set(registers_bus.bus_wdata, 0x3E)
        core.set(registers_bus.bus_we, 1)
        core.set(registers_bus.bus_stb, 1)
        for _ in range(4):
            if core.get(registers.console_tx_valid):
                offered.append(core.get(registers.console_tx_data))
            await core.tick()
            if core.get(registers_bus.bus_ack):
                break
        if core.get(registers.console_tx_valid):
            offered.append(core.get(registers.console_tx_data))
        core.set(registers_bus.bus_stb, 0)
        core.set(registers_bus.bus_we, 0)
        await core.tick()
        assert offered == [0x3E], "the byte must be handed over on exactly one cycle"

    run_registers(bench)


def test_a_full_receive_fifo_holds_the_sender_and_loses_nothing() -> None:
    data = bytes((7 * index + 1) & 0xFF for index in range(UART_RX_DEPTH + 40))

    async def bench(core: Core, registers: ControllerRegisters) -> None:
        taken = await receive(core, registers, data)
        assert taken == UART_RX_DEPTH, "the FIFO takes its depth and then says no"
        assert not core.get(registers.console_rx_ready)
        received = bytearray()
        for _ in range(taken):
            word = await core.read(Reg.UART_DATA)
            assert word & 0x100
            received.append(word & 0xFF)
        assert bytes(received) == data[:taken]
        assert not await core.field("UART_STATUS_RX_OVERFLOW")
        await core.run(4)
        assert core.get(registers.console_rx_ready)

    run_registers(bench)
