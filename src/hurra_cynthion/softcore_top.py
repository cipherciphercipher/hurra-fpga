"""Cynthion r1.4 top levels with the controller as a core inside the FPGA.

A feasibility prototype, selected with ``HURRA_CONTROLLER``:

``softcore``
    ``CynthionSoftcoreTop``. The SPI link, the descriptor exporter and the
    report monitor are gone; a RISC-V core runs the controller firmware and
    talks to the plane through registers. PMOD A is unused and the console is
    the UART that the board's debug chip bridges to a serial port on CONTROL.
``spi+softcore``
    ``CynthionSpiPlusSoftcoreTop``. The design exactly as it is today, with the
    same core, its memory and its UART added beside it and wired to nothing
    else. It exists to answer one question: does the core fit without taking
    the SPI side out?
``softcore+serial``
    ``CynthionSoftcorePlusSerialTop``. ``softcore`` with a USB serial device
    added on the CONTROL port's own PHY, looped back to itself. Also a single
    question: what would the faster console cost in the full design?

More knobs, also from the environment, so that place-and-route can compare
them without editing a file:

``HURRA_SOFTCORE_CPU``        ``vexriscv-imc`` (default) or ``picorv32``
``HURRA_SOFTCORE_DEBUG``      ``full`` (default) keeps every JTAG debug register
                              the SPI top has that still means something;
                              ``none`` keeps only the magic number and the speed
                              policy control
``HURRA_SOFTCORE_FIRMWARE``   the directory holding ``rom.bin`` and ``ram.bin``
                              (default ``firmware/softcore/build/<isa>``)
``HURRA_SOFTCORE_READ``       PicoRV32 only: ``direct`` (default) gives the core
                              a memory word the cycle it is read; ``registered``
                              holds it in a register for a cycle first, which
                              is slower for the core and easier on timing
``HURRA_SOFTCORE_CONSOLE``    ``uart`` (default): the UART the debug chip
                              bridges to the PC, 115200 baud. ``usb``: a USB
                              serial port of the FPGA's own on CONTROL
                              (softcore_console.py). No baud rate to agree on
                              and no pins shared with JTAG, but it needs
                              ``HURRA_SOFTCORE_DEBUG=none`` to fit, and it
                              holds the CONTROL connector until the board's
                              PROGRAM button gives it back to the debug chip

Everything not named above is wired as ``CynthionMouseHostTop`` wires it, and
that class is untouched: the default build is still byte for byte the design
with the external controller board.
"""

# Ruff's context-manager simplification obscures nested Amaranth control-flow DSL structure.
# ruff: noqa: SIM117

from __future__ import annotations

import os
from pathlib import Path

from amaranth import Const, Elaboratable, Module, Signal
from luna.gateware.interface.ulpi import UTMITranslator
from luna.gateware.usb.devices.acm import USBSerialDevice

from .debug_block import DebugRegisterBlock
from .debug_regs import report_injection_register_map
from .descriptors import MAX_ENDPOINTS
from .device import MouseCloneDevice
from .gateware import CynthionMouseHostTop, connect_clone_to_host
from .host import BoundedMouseHost
from .injection_map import MapError
from .softcore_bus import ControllerRegisters
from .softcore_console import ConsoleUSBSerial
from .softcore_plane import RegisterInjectionDataPlane
from .softcore_soc import CORES, REPO, ControllerCore
from .types import HostError

__all__ = [
    "CynthionSoftcorePlusSerialTop",
    "CynthionSoftcoreTop",
    "CynthionSpiPlusSoftcoreTop",
    "softcore_top_level",
]

CPU_VAR = "HURRA_SOFTCORE_CPU"
DEBUG_VAR = "HURRA_SOFTCORE_DEBUG"
FIRMWARE_VAR = "HURRA_SOFTCORE_FIRMWARE"
READ_VAR = "HURRA_SOFTCORE_READ"
CONSOLE_VAR = "HURRA_SOFTCORE_CONSOLE"
CONSOLES = ("uart", "usb")
READ_PATHS = ("direct", "registered")


def _selected_core() -> str:
    core = os.environ.get(CPU_VAR, "vexriscv-imc")
    if core not in CORES:
        raise SystemExit(f"error: {CPU_VAR}={core!r}; expected one of {', '.join(CORES)}")
    return core


def _controller() -> ControllerCore:
    """The core the environment selects, with its firmware in its memory."""
    core = _selected_core()
    read_path = os.environ.get(READ_VAR, "direct")
    if read_path not in READ_PATHS:
        raise SystemExit(
            f"error: {READ_VAR}={read_path!r}; expected one of {', '.join(READ_PATHS)}"
        )
    rom, ram = _firmware(core)
    return ControllerCore(core=core, rom=rom, ram=ram, registered_read=read_path == "registered")


def _firmware(core: str) -> tuple[bytes, bytes]:
    """The program and data images built by tools/softcore/build_firmware.py."""
    default = REPO / "firmware" / "softcore" / "build" / CORES[core]
    directory = Path(os.environ.get(FIRMWARE_VAR, default))
    try:
        return (directory / "rom.bin").read_bytes(), (directory / "ram.bin").read_bytes()
    except FileNotFoundError as missing:
        raise SystemExit(
            f"error: no controller firmware in {directory} ({missing.filename}); build it with "
            f"python tools/softcore/build_firmware.py --isa {CORES[core]}"
        ) from None


def _request_uart(m: Module, platform, registers: ControllerRegisters) -> None:
    """The console's pins: the UART the debug chip bridges to CONTROL.

    The board ties these two pins to two of the FPGA's JTAG pins, and the debug
    chip uses that pair for one or the other, never both at once. TX is
    therefore driven only while a byte is going out.
    """
    uart = platform.request("uart", 0)
    m.d.comb += [
        registers.uart_rx.eq(uart.rx.i),
        uart.tx.o.eq(registers.uart_tx),
        uart.tx.oe.eq(registers.uart_tx_enable),
    ]


class _NoPlane:
    """What the registers see of a plane that is not there: every input quiet."""

    class _Tap:
        def __init__(self) -> None:
            self.filter_interface = Signal(8)
            self.filter_report_id = Signal(8)
            self.filter_match_id = Signal()
            self.count = Signal(32)
            self.busy = Signal()
            self.length = Signal(7)
            self.endpoint = Signal(4)
            self.data = Signal(160)

    class _MapStore:
        def __init__(self) -> None:
            self.active_valid = Signal()

    def __init__(self) -> None:
        self.tap = self._Tap()
        self.map_store = self._MapStore()
        self.command_payload = Signal(208)
        self.command_type = Signal(8)
        self.command_submit = Signal()
        self.command_pending = Signal()
        self.status_pending = Signal()
        self.status_ack = Signal()
        self.status_code = Signal(8)
        self.status_error = Signal(8)
        self.status_entry_index = Signal(8)
        self.status_map_generation = Signal(16)
        self.status_active_map_generation = Signal(16)


class _NoStore:
    """The same for the descriptor store's export port."""

    def __init__(self) -> None:
        self.clear = Signal()
        self.export_request = Signal()
        self.export_ready = Signal()
        self.export_response = Signal()
        self.export_slot = Signal(4)
        self.export_offset = Signal(13)
        self.export_read_enable = Signal()
        self.export_valid = Signal()
        self.export_type = Signal(8)
        self.export_index = Signal(8)
        self.export_w_index = Signal(16)
        self.export_length = Signal(13)
        self.export_data = Signal(8)
        self.descriptor_generation = Signal(16)


class CynthionSpiPlusSoftcoreTop(CynthionMouseHostTop):
    """Today's design, with the core, its memory and a UART added beside it."""

    def elaborate(self, platform) -> Module:
        m = super().elaborate(platform)
        m.submodules.controller = controller = _controller()
        m.submodules.registers = registers = ControllerRegisters(_NoPlane(), _NoStore())
        m.d.comb += [
            registers.bus_stb.eq(controller.bus_stb),
            registers.bus_we.eq(controller.bus_we),
            registers.bus_adr.eq(controller.bus_adr),
            registers.bus_wdata.eq(controller.bus_wdata),
            controller.bus_rdata.eq(registers.bus_rdata),
            controller.bus_ack.eq(registers.bus_ack),
            controller.hold_reset.eq(registers.core_restart),
        ]
        _request_uart(m, platform, registers)
        return m


class CynthionSoftcoreTop(Elaboratable):
    """The mouse host and PC-facing clone, commanded by a core in the FPGA."""

    def elaborate(self, platform) -> Module:
        m = Module()
        m.submodules.clocking = platform.clock_domain_generator()

        target_phy = platform.request("target_phy")
        m.submodules.utmi = utmi = UTMITranslator(ulpi=target_phy)
        m.submodules.host = host = BoundedMouseHost(utmi=utmi)
        self.host = host

        # Raw ULPI, not a translator: see CynthionMouseHostTop.
        aux_phy = platform.request("aux_phy")
        m.submodules.device = device = MouseCloneDevice(
            bus=aux_phy,
            store=host.descriptor_store,
            control_relay=host.control_relay,
        )
        self.device = device

        m.submodules.injection_plane = plane = RegisterInjectionDataPlane(host.descriptor_store)
        self.injection_plane = plane

        m.submodules.controller = controller = _controller()
        console = os.environ.get(CONSOLE_VAR, "uart")
        if console not in CONSOLES:
            raise SystemExit(
                f"error: {CONSOLE_VAR}={console!r}; expected one of {', '.join(CONSOLES)}"
            )
        debug_registers = os.environ.get(DEBUG_VAR, "full") != "none"
        if console == "usb" and debug_registers:
            raise SystemExit(
                f"error: {CONSOLE_VAR}=usb needs {DEBUG_VAR}=none: the USB console and the "
                "JTAG debug registers do not fit in the device together"
            )
        m.submodules.registers = registers = ControllerRegisters(
            plane, host.descriptor_store, external_console=console == "usb"
        )
        self.controller = controller
        self.registers = registers
        m.d.comb += [
            registers.bus_stb.eq(controller.bus_stb),
            registers.bus_we.eq(controller.bus_we),
            registers.bus_adr.eq(controller.bus_adr),
            registers.bus_wdata.eq(controller.bus_wdata),
            controller.bus_rdata.eq(registers.bus_rdata),
            controller.bus_ack.eq(registers.bus_ack),
            controller.hold_reset.eq(registers.core_restart),
        ]
        if console == "usb":
            # The console is the FPGA's own USB serial port on CONTROL.
            m.submodules.console = usb_console = ConsoleUSBSerial(
                bus=platform.request("control_phy")
            )
            m.d.comb += [
                registers.console_rx_data.eq(usb_console.rx_data),
                registers.console_rx_valid.eq(usb_console.rx_valid),
                usb_console.rx_ready.eq(registers.console_rx_ready),
                usb_console.tx_data.eq(registers.console_tx_data),
                usb_console.tx_valid.eq(registers.console_tx_valid),
                registers.console_tx_ready.eq(usb_console.tx_ready),
            ]
        else:
            _request_uart(m, platform, registers)

        # Registered at the plane's edge, for the reasons CynthionMouseHostTop
        # gives. ``link_ready`` is now the registers' watchdog instead of a
        # synchronised pin: low until the core's firmware starts writing
        # CTRL.alive, and low again a watchdog period after it stops.
        plane_session_active = Signal()
        plane_link_ready = Signal()
        plane_boot_protocol = Signal.like(host.boot_protocol)
        plane_opportunities = Signal.like(host.report_opportunities)
        plane_scan_tick = Signal()
        m.d.usb += [
            plane_opportunities.eq(host.report_opportunities),
            # The slot boundary was the SPI link's; it is the registers' now,
            # the same 125 us, and still when a command may have arrived.
            plane_scan_tick.eq(
                host.scheduler.frame_tick | registers.slot_start | host.report_opportunity_opened
            ),
            plane_session_active.eq(host.enumerated),
            plane_link_ready.eq(registers.link_ready),
            plane_boot_protocol.eq(host.boot_protocol),
        ]

        m.d.usb += [
            device.report_valid.eq(plane.output_valid),
            device.report_data.eq(plane.output_data),
            device.report_first.eq(plane.output_first),
            device.report_last.eq(plane.output_last),
            device.report_endpoint.eq(plane.output_endpoint),
        ]

        m.d.comb += [
            device.copy_enable.eq(host.enumerated),
            device.connect.eq(host.enumerated & device.copy_done),
            device.ep0_max_packet.eq(host.enumerator.ep0_max_packet),
            plane.report_valid.eq(host.report_valid),
            plane.report_data.eq(host.report_data),
            plane.report_first.eq(host.report_first),
            plane.report_last.eq(host.report_last),
            plane.report_interface.eq(host.report_interface),
            plane.report_endpoint.eq(host.report_endpoint),
            host.report_ready.eq(plane.report_ready),
            plane.output_ready.eq(device.report_ready),
            plane.sof_tick.eq(plane_scan_tick),
            plane.stationary_endpoints.eq(plane_opportunities),
            host.stationary_taken.eq(plane.stationary_taken),
            host.stationary_taken_endpoint.eq(plane.stationary_taken_endpoint),
            # Real time, as before: the slot counter free-runs at one tick per
            # 125 us whatever the device or the core is doing.
            plane.hold_clock.eq(registers.slot_counter),
            plane.session_active.eq(plane_session_active),
            plane.link_ready.eq(plane_link_ready),
            plane.boot_protocol.eq(plane_boot_protocol),
            registers.session_active.eq(plane_session_active),
            # The endpoint each interface reports on, which DESCRIPTOR_FRAGMENT
            # used to carry: the core reads the host's table directly.
            registers.endpoint_count.eq(host.ep_count),
        ]
        for k in range(MAX_ENDPOINTS):
            m.d.comb += [
                registers.endpoint_interfaces[k].eq(host.ep_interface[k]),
                registers.endpoint_numbers[k].eq(host.ep_number[k]),
            ]

        connect_clone_to_host(m, host=host, device=device)

        regmap = report_injection_register_map()
        debug = DebugRegisterBlock(
            regmap=regmap,
            aux_vbus_en=host.aux_vbus_en,
            target_discharge=host.target_discharge,
            power_from_control=True,
        )
        self.debug = debug
        if os.environ.get(DEBUG_VAR, "full") != "none":
            self._debug_registers(debug, host, device, plane, registers)

        speed_policy, _ = debug.control("speed_policy")
        m.d.comb += [
            device.full_speed_only.eq(speed_policy[0] | ~host.high_speed),
            host.force_full_speed.eq(speed_policy[1]),
        ]

        debug.set_led(0, host.connected)
        debug.set_led(1, host.enumerating)
        debug.set_led(2, host.enumerated)
        debug.set_led(3, host.report_activity)
        debug.set_led(4, host.error_code != HostError.NONE.value)
        debug.set_led(5, device.configured)
        m.submodules.debug = debug

        return m

    @staticmethod
    def _debug_registers(debug, host, device, plane, registers) -> None:
        """The SPI top's JTAG registers, less the ones that described the link.

        A register that counted SPI or frame-sequence faults has nothing left
        to count and is not bound; a field of a kept register that named the
        link reads as zero.
        """
        map_store = plane.map_store
        map_rejected = map_store.commit_ack & (map_store.commit_error != MapError.NONE)
        debug.status(
            "injection_link",
            link_ready=registers.link_ready,
            session_active=host.enumerated,
            spi_busy=Const(0, 1),
            rx_pending=plane.command_pending,
            map_active=map_store.active_valid,
            map_busy=map_store.busy,
            descriptor_busy=Const(0, 1),
            relay_ready=device.report_ready,
        )
        debug.status(
            "injection_map",
            descriptor_generation=host.descriptor_store.descriptor_generation,
            active_map_generation=map_store.active_generation,
        )
        debug.status(
            "map_validation",
            error=debug.latch_on(map_store.commit_ack, map_store.commit_error, name="map_error"),
            error_entry=debug.latch_on(
                map_store.commit_ack,
                map_store.commit_error_entry_index,
                name="map_error_entry",
                init=0xFF,
            ),
            active_valid=map_store.active_valid,
            busy=map_store.busy,
            active_entries=map_store.active_entry_count,
            active_layouts=map_store.active_layout_count,
        )
        for name, value in (
            ("spi_slots", registers.slot_counter),
            ("link_losses", plane.link_loss_count),
            ("native_reports", plane.native_report_count),
            ("mutated_reports", plane.mutated_report_count),
            ("synthesized_reports", plane.synthesized_report_count),
            ("command_commits", plane.command_commit_count),
            ("command_overflows", plane.engine.command_overflow),
            ("accepted_reports", plane.accepted_report_count),
            ("rx_invalid", plane.invalid_rx_count),
            ("polls_issued", host.polls_issued),
            ("poll_naks", host.poll_naks),
            ("map_commits", debug.counter(map_store.commit_ack, name="map_commits")),
            ("map_rejects", debug.counter(map_rejected, name="map_rejects")),
        ):
            debug.status(name, value=value)
        debug.status(
            "relay_drops",
            unmatched=debug.counter(
                device.relay.unmatched_report, name="relay_unmatched", width=16
            ),
            congested=debug.counter(
                device.relay.congested_report, name="relay_congested", width=16
            ),
        )
        debug.status(
            "usb_speed",
            aux_speed=device.speed,
            aux_full_speed_only=device.full_speed_only,
            target_xcvr_select=host.utmi.xcvr_select,
            target_term_select=host.utmi.term_select,
            target_op_mode=host.utmi.op_mode,
            target_high_speed=host.high_speed,
            target_host_disconnect=host.host_disconnect,
            target_host_disconnect_seen=host.host_disconnect_seen,
            target_device_unresponsive=host.device_unresponsive,
        )
        writer = host.out_writer
        debug.status(
            "out_relay_traffic",
            out_written=debug.counter(writer.pulse_written, name="out_written", width=16),
            out_naks=debug.counter(writer.pulse_nak, name="out_naks", width=16),
        )
        debug.status(
            "out_relay_drops",
            out_stalls=debug.counter(writer.pulse_stall, name="out_stalls", width=8),
            out_timeouts=debug.counter(writer.pulse_timeout, name="out_timeouts", width=8),
            out_dropped=debug.counter(writer.pulse_dropped, name="out_dropped", width=16),
        )
        debug.status(
            "out_relay_status",
            out_present=host.out_present,
            out_number=host.out_number,
            out_toggle=writer.toggle,
            out_active=writer.active,
            out_last_status=writer.last_status,
            out_ignored=host.enumerator.out_ignored,
        )
        tracker = host.boot_protocol_tracker
        debug.status(
            "boot_protocol",
            boot_mask=host.boot_protocol,
            resync_active=host.control_relay.resync_active,
        )
        debug.status(
            "boot_resync",
            resync_ok=debug.counter(tracker.resync_ok, name="resync_ok", width=16),
            resync_failed=debug.counter(tracker.resync_fail, name="resync_failed", width=16),
        )
        engine = plane.engine
        debug.status(
            "pad_hold",
            held_mask=engine.held_mask,
            native_only=map_store.active_native_only,
            absolute_commits=debug.counter(
                engine.absolute_commit_pulse, name="absolute_commits", width=16
            ),
        )


class CynthionSoftcorePlusSerialTop(CynthionSoftcoreTop):
    """The soft-core design with a USB serial device added on the CONTROL port.

    A cost measurement, not a console. The device is LUNA's ready-made CDC-ACM
    one on ``control_phy``, complete enough to enumerate, and whatever it is
    sent it sends back; the UART console is still there beside it. A real one
    would be wired to the registers in the UART's place, and would also need
    the hand-over of the CONTROL port between the FPGA and the debug chip,
    which is not here.
    """

    def elaborate(self, platform) -> Module:
        m = super().elaborate(platform)
        m.submodules.serial = serial = USBSerialDevice(
            bus=platform.request("control_phy"), idVendor=0x1209, idProduct=0x0001
        )
        m.d.comb += [
            serial.tx.payload.eq(serial.rx.payload),
            serial.tx.valid.eq(serial.rx.valid),
            serial.tx.first.eq(serial.rx.first),
            serial.tx.last.eq(serial.rx.last),
            serial.rx.ready.eq(serial.tx.ready),
            serial.connect.eq(1),
        ]
        return m


def softcore_top_level(variant: str):
    """The top-level class for a soft-core ``HURRA_CONTROLLER`` variant."""
    return {
        "softcore": CynthionSoftcoreTop,
        "spi+softcore": CynthionSpiPlusSoftcoreTop,
        "softcore+serial": CynthionSoftcorePlusSerialTop,
    }[variant]
