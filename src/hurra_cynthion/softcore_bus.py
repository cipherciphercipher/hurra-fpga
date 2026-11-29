"""The controller core's registers: softcore_regs.py as gateware.

One block holds everything the core touches that is not memory: a UART for the
console, the 125 us slot clock, the watchdog that stands in for the old
``mcu_ready`` pin, and the windows onto the injection plane, the descriptor
store and the report tap.

The bus is as small as a bus gets. The master holds ``stb`` with ``adr``,
``we`` and ``wdata`` until it sees ``ack``, which comes one cycle after the
access for every register but DESC_DATA (three, while the descriptor store's
block RAM is read). A side effect -- popping a received byte, submitting a
command -- happens once, on the cycle the access is taken.
"""

# Ruff's context-manager simplification obscures nested Amaranth control-flow DSL structure.
# ruff: noqa: SIM117

from amaranth import Cat, DomainRenamer, Elaboratable, Module, Mux, Signal
from amaranth.lib.cdc import FFSynchronizer
from amaranth.lib.fifo import SyncFIFOBuffered

from .descriptors import MAX_ENDPOINTS
from .injection_wire import MAX_PAYLOAD
from .softcore_regs import (
    CMD_PAYLOAD_WORDS,
    RESTART_SLOTS,
    SLOT_CYCLES,
    TAP_DATA_WORDS,
    UART_DEFAULT_DIVISOR,
    WATCHDOG_SLOTS,
    Reg,
)

__all__ = ["ControllerRegisters"]

#: Received console bytes the UART holds for a core that is busy. One block
#: RAM; deep enough that a host can send several command lines back to back
#: at any baud rate the divisor allows.
UART_RX_DEPTH = 512


class ControllerRegisters(Elaboratable):
    """The 32 controller registers, wired to ``plane`` and ``descriptor_store``."""

    def __init__(
        self,
        plane,
        descriptor_store,
        *,
        slot_cycles: int = SLOT_CYCLES,
        watchdog_slots: int = WATCHDOG_SLOTS,
        uart_divisor: int = UART_DEFAULT_DIVISOR,
        restart_slots: int = RESTART_SLOTS,
        external_console: bool = False,
    ) -> None:
        self.plane = plane
        self.descriptor_store = descriptor_store
        self.slot_cycles = slot_cycles
        self.watchdog_slots = watchdog_slots
        self.uart_divisor = uart_divisor
        self.restart_slots = restart_slots
        self.external_console = external_console

        # The bus, from the core.
        self.bus_stb = Signal()
        self.bus_we = Signal()
        self.bus_adr = Signal(5)
        self.bus_wdata = Signal(32)
        self.bus_rdata = Signal(32)
        self.bus_ack = Signal()

        # The console's pins. ``uart_tx_enable`` is high only while a byte is
        # being sent: on the Cynthion the FPGA's TX pin shares its net with a
        # JTAG pin of the debug chip, so it is driven no longer than it has to
        # be and a pull-up holds the line idle (luna-soc's own UART does the
        # same).
        self.uart_rx = Signal(init=1)
        self.uart_tx = Signal(init=1)
        self.uart_tx_enable = Signal()

        # With ``external_console`` there is no UART here. Console bytes come
        # and go through these instead (softcore_console.py), each taken on a
        # cycle with its valid and its ready, so that a full FIFO makes the
        # sender wait and nothing is dropped. The registers the firmware
        # uses are the same either way.
        self.console_rx_data = Signal(8)
        self.console_rx_valid = Signal()
        self.console_rx_ready = Signal()
        self.console_tx_data = Signal(8)
        self.console_tx_valid = Signal()
        self.console_tx_ready = Signal()

        #: The controller is running: it wrote CTRL.alive within the last
        #: ``watchdog_slots`` slots. This is what ``mcu_ready`` was.
        self.link_ready = Signal()
        #: High for one slot each time the controller has been silent for
        #: ``restart_slots`` slots: the core's reset, so that a core which
        #: stopped (a trap, an address nobody answers) starts again.
        self.core_restart = Signal()
        #: One cycle at each 125 us slot boundary, and the count of them: the
        #: engine's hold clock and one of its scan ticks.
        self.slot_start = Signal()
        self.slot_counter = Signal(32)

        #: A device is enumerated (the top level's registered copy).
        self.session_active = Signal()
        #: The host's captured interrupt-IN endpoint table.
        self.endpoint_count = Signal(range(MAX_ENDPOINTS + 1))
        self.endpoint_interfaces = [
            Signal(8, name=f"endpoint_interface_{k}") for k in range(MAX_ENDPOINTS)
        ]
        self.endpoint_numbers = [
            Signal(4, name=f"endpoint_number_{k}") for k in range(MAX_ENDPOINTS)
        ]

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()
        plane = self.plane
        store = self.descriptor_store
        tap = plane.tap

        # The access being taken this cycle, if any. ``reading_descriptor``
        # covers the extra cycles of a DESC_DATA read.
        reading_descriptor = Signal(2)
        access = self.bus_stb & ~self.bus_ack & (reading_descriptor == 0)
        write = access & self.bus_we
        read = access & ~self.bus_we

        def selected(register):
            return self.bus_adr == int(register)

        m.d.usb += self.bus_ack.eq(0)

        # --- 125 us slot clock and the watchdog ---------------------------------
        cadence = Signal(range(self.slot_cycles))
        watchdog = Signal(range(self.watchdog_slots + 1))
        m.d.usb += self.slot_start.eq(0)
        with m.If(cadence == self.slot_cycles - 1):
            m.d.usb += [
                cadence.eq(0),
                self.slot_start.eq(1),
                self.slot_counter.eq(self.slot_counter + 1),
            ]
            with m.If(watchdog != 0):
                m.d.usb += watchdog.eq(watchdog - 1)
        with m.Else():
            m.d.usb += cadence.eq(cadence + 1)
        with m.If(write & selected(Reg.CTRL)):
            m.d.usb += watchdog.eq(Mux(self.bus_wdata[0], self.watchdog_slots, 0))
        m.d.comb += self.link_ready.eq(watchdog != 0)

        silent = Signal(range(self.restart_slots + 1))
        with m.If(watchdog != 0):
            m.d.usb += silent.eq(0)
        with m.Elif(self.slot_start):
            m.d.usb += silent.eq(Mux(silent == self.restart_slots, 0, silent + 1))
        m.d.comb += self.core_restart.eq(silent == self.restart_slots)

        # --- UART ----------------------------------------------------------------
        divisor = Signal(16, init=self.uart_divisor)
        with m.If(write & selected(Reg.UART_DIVISOR)):
            m.d.usb += divisor.eq(self.bus_wdata[:16])

        if self.external_console:
            m.submodules.rx_fifo = rx_fifo = DomainRenamer("usb")(
                SyncFIFOBuffered(width=8, depth=UART_RX_DEPTH)
            )
            rx_overflow = Signal()  # never set: the sender is made to wait
            tx_busy = ~self.console_tx_ready
            m.d.comb += [
                rx_fifo.w_data.eq(self.console_rx_data),
                rx_fifo.w_en.eq(self.console_rx_valid & rx_fifo.w_rdy),
                self.console_rx_ready.eq(rx_fifo.w_rdy),
                self.console_tx_data.eq(self.bus_wdata[:8]),
                self.console_tx_valid.eq(write & selected(Reg.UART_DATA)),
            ]
        else:
            # Transmit: start bit, eight data bits LSB first, stop bit.
            tx_shift = Signal(10, init=0x3FF)
            tx_bits = Signal(range(11))
            tx_timer = Signal(16)
            tx_busy = tx_bits != 0
            m.d.comb += [self.uart_tx.eq(tx_shift[0]), self.uart_tx_enable.eq(tx_busy)]
            with m.If(tx_busy):
                with m.If(tx_timer == 0):
                    m.d.usb += [
                        tx_shift.eq(Cat(tx_shift[1:], 1)),
                        tx_bits.eq(tx_bits - 1),
                        tx_timer.eq(divisor - 1),
                    ]
                with m.Else():
                    m.d.usb += tx_timer.eq(tx_timer - 1)
            with m.Elif(write & selected(Reg.UART_DATA)):
                m.d.usb += [
                    tx_shift.eq(Cat(0, self.bus_wdata[:8], 1)),
                    tx_bits.eq(10),
                    tx_timer.eq(divisor - 1),
                ]

            # Receive: sample each bit in its middle; a start bit that is gone by
            # then was a glitch, and a byte with no stop bit is dropped.
            rx = Signal(init=1)
            m.submodules.rx_sync = FFSynchronizer(self.uart_rx, rx, o_domain="usb", init=1)
            m.submodules.rx_fifo = rx_fifo = DomainRenamer("usb")(
                SyncFIFOBuffered(width=8, depth=UART_RX_DEPTH)
            )
            rx_active = Signal()
            rx_bits = Signal(range(10))
            rx_timer = Signal(16)
            rx_shift = Signal(8)
            rx_overflow = Signal()
            m.d.comb += rx_fifo.w_data.eq(rx_shift)
            with m.If(~rx_active):
                with m.If(~rx):
                    m.d.usb += [rx_active.eq(1), rx_bits.eq(0), rx_timer.eq(divisor >> 1)]
            with m.Elif(rx_timer != 0):
                m.d.usb += rx_timer.eq(rx_timer - 1)
            with m.Else():
                m.d.usb += rx_timer.eq(divisor - 1)
                with m.If(rx_bits == 0):
                    m.d.usb += [rx_bits.eq(1), rx_active.eq(~rx)]
                with m.Elif(rx_bits != 9):
                    m.d.usb += [rx_shift.eq(Cat(rx_shift[1:], rx)), rx_bits.eq(rx_bits + 1)]
                with m.Else():
                    m.d.usb += rx_active.eq(0)
                    with m.If(rx):
                        m.d.comb += rx_fifo.w_en.eq(1)
                        with m.If(~rx_fifo.w_rdy):
                            m.d.usb += rx_overflow.eq(1)
        with m.If(write & selected(Reg.UART_STATUS) & self.bus_wdata[2]):
            m.d.usb += rx_overflow.eq(0)
        m.d.comb += rx_fifo.r_en.eq(read & selected(Reg.UART_DATA) & rx_fifo.r_rdy)

        # --- commands to the plane ---------------------------------------------------
        # The payload registers ARE the plane's staged command, so they hold
        # still while one is pending.
        payload = Signal(32 * CMD_PAYLOAD_WORDS)
        for word in range(CMD_PAYLOAD_WORDS):
            with m.If(write & selected(int(Reg.CMD_PAYLOAD0) + word) & ~plane.command_pending):
                m.d.usb += payload.word_select(word, 32).eq(self.bus_wdata)
        m.d.comb += [
            plane.command_payload.eq(payload[: MAX_PAYLOAD * 8]),
            plane.command_type.eq(self.bus_wdata[:8]),
            plane.command_submit.eq(write & selected(Reg.CMD_TYPE)),
            plane.status_ack.eq(write & selected(Reg.MAP_STATUS0)),
        ]

        # --- the report tap's filter ---------------------------------------------------
        with m.If(write & selected(Reg.TAP_FILTER)):
            m.d.usb += [
                tap.filter_interface.eq(self.bus_wdata[0:8]),
                tap.filter_report_id.eq(self.bus_wdata[8:16]),
                tap.filter_match_id.eq(self.bus_wdata[16]),
            ]

        # --- the descriptor store's export port ----------------------------------------
        # A slot is looked up by request and answered some cycles later; its
        # bytes are then read one per access, a cycle after the offset is
        # presented, through the port the SPI design's export engine used.
        lookup_waiting = Signal()  # request not yet taken by the store
        lookup_busy = Signal()  # ... or taken and not yet answered
        offset = Signal(13)
        m.d.comb += [
            store.export_request.eq(lookup_waiting),
            store.export_offset.eq(offset),
            store.export_read_enable.eq(reading_descriptor != 0),
        ]
        with m.If(store.clear):
            # The store drops a pending lookup when it is cleared; so do we.
            m.d.usb += [lookup_waiting.eq(0), lookup_busy.eq(0)]
        with m.Elif(write & selected(Reg.DESC_SELECT)):
            m.d.usb += [
                store.export_slot.eq(self.bus_wdata[: len(store.export_slot)]),
                lookup_waiting.eq(1),
                lookup_busy.eq(1),
            ]
        with m.Else():
            with m.If(lookup_waiting & store.export_ready):
                m.d.usb += lookup_waiting.eq(0)
            with m.If(store.export_response):
                m.d.usb += lookup_busy.eq(0)
        with m.If(write & selected(Reg.DESC_DATA)):
            m.d.usb += offset.eq(self.bus_wdata[:13])

        # --- reads ---------------------------------------------------------------------
        value = Signal(32)
        with m.Switch(self.bus_adr):
            with m.Case(int(Reg.UART_DATA)):
                m.d.comb += value.eq(Cat(rx_fifo.r_data, rx_fifo.r_rdy))
            with m.Case(int(Reg.UART_STATUS)):
                m.d.comb += value.eq(Cat(~tx_busy, rx_fifo.r_rdy, rx_overflow))
            with m.Case(int(Reg.UART_DIVISOR)):
                m.d.comb += value.eq(divisor)
            with m.Case(int(Reg.SLOT_COUNT)):
                m.d.comb += value.eq(self.slot_counter)
            with m.Case(int(Reg.CTRL)):
                m.d.comb += value.eq(
                    Cat(
                        self.link_ready,
                        self.session_active,
                        plane.map_store.active_valid,
                        plane.command_pending,
                        plane.status_pending,
                        lookup_busy,
                    )
                )
            with m.Case(int(Reg.EP_TABLE0)):
                m.d.comb += value.eq(Cat(*self.endpoint_interfaces))
            with m.Case(int(Reg.EP_TABLE1)):
                m.d.comb += value.eq(Cat(*self.endpoint_numbers, self.endpoint_count))
            with m.Case(int(Reg.MAP_STATUS0)):
                m.d.comb += value.eq(
                    Cat(plane.status_entry_index, plane.status_code, plane.status_error)
                )
            with m.Case(int(Reg.MAP_STATUS1)):
                m.d.comb += value.eq(
                    Cat(plane.status_map_generation, plane.status_active_map_generation)
                )
            with m.Case(int(Reg.DESC_INFO)):
                m.d.comb += [
                    value[0:8].eq(store.export_type),
                    value[8:16].eq(store.export_index),
                    value[16:29].eq(store.export_length),
                    value[30].eq(store.export_valid & ~lookup_busy),
                    value[31].eq(lookup_busy),
                ]
            with m.Case(int(Reg.DESC_IDENT)):
                m.d.comb += value.eq(Cat(store.export_w_index, store.descriptor_generation))
            with m.Case(int(Reg.TAP_COUNT)):
                m.d.comb += value.eq(tap.count)
            with m.Case(int(Reg.TAP_META)):
                m.d.comb += [
                    value[0:7].eq(tap.length),
                    value[8:12].eq(tap.endpoint),
                    value[31].eq(tap.busy),
                ]
            for word in range(TAP_DATA_WORDS):
                with m.Case(int(Reg.TAP_DATA0) + word):
                    m.d.comb += value.eq(tap.data.word_select(word, 32))

        with m.If(reading_descriptor == 1):
            # The offset has been in front of the block RAM for a cycle.
            m.d.usb += reading_descriptor.eq(2)
        with m.Elif(reading_descriptor == 2):
            m.d.usb += [
                self.bus_rdata.eq(store.export_data),
                self.bus_ack.eq(1),
                offset.eq(offset + 1),
                reading_descriptor.eq(0),
            ]
        with m.Elif(read & selected(Reg.DESC_DATA)):
            m.d.usb += reading_descriptor.eq(1)
        with m.Elif(access):
            m.d.usb += [self.bus_rdata.eq(value), self.bus_ack.eq(1)]

        return m
