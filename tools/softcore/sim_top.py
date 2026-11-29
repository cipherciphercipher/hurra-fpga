"""The simulated system: the controller core and everything it commands.

Real gateware, top to bottom: the core (the Verilog the bitstream uses), its
ROM and RAM loaded with the firmware image, the register block, the injection
plane with its engine and map store, the descriptor store, the report relay
and the opportunity tracker. What is NOT here is the USB on either side: the
mouse and the PC are the testbench, which hands the plane the device's
reports, polls and NAKs and collects what the plane hands the clone's relay.
That is the same cut the project's own end-to-end tests make
(tests/_cadence_bench.py).

Every signal the testbench drives or watches is a port of ``top``.
"""

from __future__ import annotations

import sys
from pathlib import Path

from amaranth import ClockDomain, Elaboratable, Module, Signal
from amaranth.back import rtlil
from cxxrtl_fix import fix_signed_shifts

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))

from hurra_cynthion.descriptors import DescriptorStore  # noqa: E402
from hurra_cynthion.opportunity import ReportOpportunityTracker  # noqa: E402
from hurra_cynthion.relay import ReportRelay  # noqa: E402
from hurra_cynthion.softcore_bus import ControllerRegisters  # noqa: E402
from hurra_cynthion.softcore_plane import RegisterInjectionDataPlane  # noqa: E402
from hurra_cynthion.softcore_soc import ControllerCore  # noqa: E402

#: The clone's endpoint the simulated mouse reports on, and its interface.
ENDPOINT = 1
INTERFACE = 0


class SimTop(Elaboratable):
    def __init__(self, *, core: str, rom: bytes, ram: bytes, registered_read: bool = False) -> None:
        self.store = DescriptorStore()
        self.plane = RegisterInjectionDataPlane(self.store)
        self.registers = ControllerRegisters(self.plane, self.store)
        self.controller = ControllerCore(
            core=core, rom=rom, ram=ram, registered_read=registered_read
        )
        self.relay = ReportRelay(initial_slot_numbers=(ENDPOINT,), fifo_depth=128)
        self.tracker = ReportOpportunityTracker()

        self.clk = Signal()
        self.rst = Signal()
        self.hold_core = Signal()
        self.uart_rx = Signal(init=1)
        self.uart_tx = Signal()
        self.session_active = Signal()
        # Observation only: copies, so the names are stable ports.
        self.link_ready = Signal()
        self.map_active = Signal()
        self.out_valid = Signal()
        self.out_data = Signal(8)
        self.out_first = Signal()
        self.out_last = Signal()
        self.bus_stb = Signal()
        self.bus_we = Signal()
        self.bus_adr = Signal(5)
        self.bus_ack = Signal()
        self.bus_wdata = Signal(32)
        self.slot_counter = Signal(32)
        self.native_reports = Signal(32)
        self.synthesized_reports = Signal(32)
        self.mutated_reports = Signal(32)
        self.command_commits = Signal(32)
        self.invalid_commands = Signal(32)

    def ports(self) -> list[Signal]:
        store, plane, tracker, registers = self.store, self.plane, self.tracker, self.registers
        return [
            self.clk, self.rst, self.hold_core, self.uart_rx, self.uart_tx, self.session_active,
            self.link_ready, self.map_active,
            self.out_valid, self.out_data, self.out_first, self.out_last,
            self.bus_stb, self.bus_we, self.bus_adr, self.bus_ack, self.bus_wdata,
            self.slot_counter, self.native_reports, self.synthesized_reports,
            self.mutated_reports, self.command_commits, self.invalid_commands,
            # The mouse: its descriptor, its endpoint, its reports, its polls.
            store.capture_start, store.capture_type, store.capture_index, store.capture_w_index,
            store.capture_valid, store.capture_data, store.capture_ready, store.capture_commit,
            registers.endpoint_count, registers.endpoint_interfaces[0],
            registers.endpoint_numbers[0],
            plane.report_valid, plane.report_ready, plane.report_data, plane.report_first,
            plane.report_last, plane.report_interface, plane.report_endpoint,
            tracker.poll_endpoint, tracker.poll_start, tracker.poll_nak,
        ]  # fmt: skip

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()
        m.domains.usb = usb = ClockDomain("usb")
        m.d.comb += [usb.clk.eq(self.clk), usb.rst.eq(self.rst)]

        m.submodules.store = self.store
        m.submodules.plane = plane = self.plane
        m.submodules.registers = registers = self.registers
        m.submodules.controller = controller = self.controller
        m.submodules.relay = relay = self.relay
        m.submodules.tracker = tracker = self.tracker

        # As softcore_top.CynthionSoftcoreTop registers them at the plane edge.
        plane_session_active = Signal()
        plane_link_ready = Signal()
        plane_opportunities = Signal.like(tracker.opportunities)
        plane_scan_tick = Signal()
        m.d.usb += [
            plane_session_active.eq(self.session_active),
            plane_link_ready.eq(registers.link_ready),
            plane_opportunities.eq(tracker.opportunities),
            plane_scan_tick.eq(registers.slot_start | tracker.opened),
        ]
        m.d.comb += [
            controller.hold_reset.eq(self.hold_core | registers.core_restart),
            registers.bus_stb.eq(controller.bus_stb),
            registers.bus_we.eq(controller.bus_we),
            registers.bus_adr.eq(controller.bus_adr),
            registers.bus_wdata.eq(controller.bus_wdata),
            controller.bus_rdata.eq(registers.bus_rdata),
            controller.bus_ack.eq(registers.bus_ack),
            registers.uart_rx.eq(self.uart_rx),
            self.uart_tx.eq(registers.uart_tx),
            registers.session_active.eq(plane_session_active),
            plane.session_active.eq(plane_session_active),
            plane.link_ready.eq(plane_link_ready),
            plane.sof_tick.eq(plane_scan_tick),
            plane.stationary_endpoints.eq(plane_opportunities),
            plane.hold_clock.eq(registers.slot_counter),
            relay.report_valid.eq(plane.output_valid),
            relay.report_data.eq(plane.output_data),
            relay.report_first.eq(plane.output_first),
            relay.report_last.eq(plane.output_last),
            relay.report_endpoint.eq(plane.output_endpoint),
            plane.output_ready.eq(relay.report_ready),
            tracker.enable.eq(1),
            tracker.taken.eq(plane.stationary_taken),
            tracker.taken_endpoint.eq(plane.stationary_taken_endpoint),
            self.link_ready.eq(plane_link_ready),
            self.map_active.eq(plane.map_store.active_valid),
            self.out_valid.eq(plane.output_valid & plane.output_ready),
            self.out_data.eq(plane.output_data),
            self.out_first.eq(plane.output_first),
            self.out_last.eq(plane.output_last),
            self.bus_stb.eq(controller.bus_stb),
            self.bus_we.eq(controller.bus_we),
            self.bus_adr.eq(controller.bus_adr),
            self.bus_ack.eq(registers.bus_ack),
            self.bus_wdata.eq(controller.bus_wdata),
            self.slot_counter.eq(registers.slot_counter),
            self.native_reports.eq(plane.native_report_count),
            self.synthesized_reports.eq(plane.synthesized_report_count),
            self.mutated_reports.eq(plane.mutated_report_count),
            self.command_commits.eq(plane.command_commit_count),
            self.invalid_commands.eq(plane.invalid_rx_count),
        ]
        return m


def write_rtlil(
    path: Path, *, core: str, rom: bytes, ram: bytes, registered_read: bool = False
) -> int:
    """Write the system as RTLIL for CXXRTL; return how many cells the fix touched."""
    top = SimTop(core=core, rom=rom, ram=ram, registered_read=registered_read)
    # See cxxrtl_fix.py: without this the engine's field insertion is
    # mistranslated and every injected value loses all but its lowest bit.
    text, fixed = fix_signed_shifts(rtlil.convert(top, name="top", ports=top.ports()))
    # yosys' RTLIL reader takes a carriage return for a syntax error.
    path.write_text(text, encoding="utf-8", newline="\n")
    return fixed
