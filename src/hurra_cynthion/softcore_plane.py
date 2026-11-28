"""The report-injection data plane with registers where it had an SPI link.

``ReportInjectionDataPlane`` in gateware.py speaks to its controller in decoded
SPI frames: it stages a received frame a byte at a time, classifies its
sequence number, and offers MAP_STATUS, descriptor fragments and report
fragments for the link to carry back. This is the same plane for a controller
that lives in the same FPGA and reads and writes registers
(``softcore_regs.py``).

What is unchanged, deliberately: the engine, the map store, every field decoded
from the command payload and where it goes, and the authoritative report path
host -> engine -> clone relay. A command is still the wire contract's 26
payload bytes; they simply arrive in a register instead of a frame.

What is gone, because nothing inside one FPGA needs it:

* the frame staging and the sequence window (duplicate, stale and gap frames
  cannot happen without a link to lose or repeat one);
* ``DescriptorExportEngine``: the controller reads the descriptor store's own
  bytes through ``softcore_bus.py``;
* ``ReportMonitor`` and its two-deep fragment queue, replaced by ``ReportTap``:
  a count of the reports handed to the PC that cannot drop one, and the first
  bytes of the newest;
* the three-way transmit arbiter that shared one frame slot between them.

The safety property is the one the SPI design has. With ``link_ready`` low the
map is invalid and every report passes through byte for byte. There the line
was a pin the controller board drove; here it is a watchdog the controller
core must keep writing (``softcore_bus.py``), so a core that hangs, crashes or
was never given a program leaves the plane exactly where an unplugged board
left it.
"""

# Ruff's context-manager simplification obscures nested Amaranth control-flow DSL structure.
# ruff: noqa: SIM117

from amaranth import Elaboratable, Module, Mux, Signal

from .descriptors import MAX_ENDPOINT_NUMBER
from .injection import ReportInjectionEngine
from .injection_map import InjectionMapStore, MapError
from .injection_wire import (
    INJ_MAP_STATUS_STATUS_COMMIT_ACCEPTED,
    INJ_MAP_STATUS_STATUS_REJECTED,
    INJ_TYPE_ABSOLUTE,
    INJ_TYPE_BUTTON_STATE,
    INJ_TYPE_CLEAR,
    INJ_TYPE_MAP_BEGIN,
    INJ_TYPE_MAP_COMMIT,
    INJ_TYPE_MAP_ENTRY,
    INJ_TYPE_PHYSICAL_MASK,
    INJ_TYPE_RELATIVE,
    MAX_PAYLOAD,
)
from .softcore_regs import TAP_BYTES

__all__ = ["RegisterInjectionDataPlane", "ReportTap"]


class ReportTap(Elaboratable):
    """Count the reports handed to the PC and keep the newest one's first bytes.

    A passive observer of the engine's output stream: it has no ready of its
    own and nothing it does can hold a report back. Only reports that pass the
    filter are counted and kept: those of one interface and, when asked, whose
    first byte is one report ID. That is the firmware's own test for "a report
    of the commanded layout" (inj_session.c ``is_layout_report``), applied
    here so that a slow controller still gets an exact count.

    ``data`` changes only between ``busy`` rising at a matching report's first
    byte and ``count`` advancing at its last, so a reader that sees the same
    ``count`` before and after, and ``busy`` low both times, has one report's
    bytes.
    """

    def __init__(self) -> None:
        # The stream being observed, and the cycle a byte of it is taken.
        self.report_accept = Signal()
        self.report_data = Signal(8)
        self.report_first = Signal()
        self.report_last = Signal()
        self.report_interface = Signal(8)
        self.report_endpoint = Signal(4)

        self.filter_interface = Signal(8)
        self.filter_report_id = Signal(8)
        self.filter_match_id = Signal()

        self.count = Signal(32)
        self.busy = Signal()
        self.length = Signal(7)
        self.endpoint = Signal(4)
        self.data = Signal(8 * TAP_BYTES)

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()

        capturing = Signal()
        position = Signal(7)
        matches = (self.report_interface == self.filter_interface) & (
            ~self.filter_match_id | (self.report_data == self.filter_report_id)
        )

        with m.If(self.report_accept):
            with m.If(self.report_first):
                m.d.usb += [capturing.eq(matches & ~self.report_last), position.eq(1)]
                with m.If(matches):
                    m.d.usb += [
                        self.data[:8].eq(self.report_data),
                        self.endpoint.eq(self.report_endpoint),
                        self.busy.eq(~self.report_last),
                    ]
                    with m.If(self.report_last):
                        m.d.usb += [self.length.eq(1), self.count.eq(self.count + 1)]
            with m.Elif(capturing):
                for index in range(1, TAP_BYTES):
                    with m.If(position == index):
                        m.d.usb += self.data.word_select(index, 8).eq(self.report_data)
                m.d.usb += position.eq(position + 1)
                with m.If(self.report_last):
                    m.d.usb += [
                        capturing.eq(0),
                        self.busy.eq(0),
                        self.length.eq(position + 1),
                        self.count.eq(self.count + 1),
                    ]

        return m


class RegisterInjectionDataPlane(Elaboratable):
    """Report-injection wiring for a controller that reads and writes registers."""

    def __init__(self, descriptor_store, *, max_fields: int = 64) -> None:
        self.descriptor_store = descriptor_store

        # Authoritative native report input.
        self.report_valid = Signal()
        self.report_ready = Signal()
        self.report_data = Signal(8)
        self.report_first = Signal()
        self.report_last = Signal()
        self.report_interface = Signal(8)
        self.report_endpoint = Signal(4)

        # Authoritative output to the clone relay.
        self.output_valid = Signal()
        self.output_ready = Signal()
        self.output_data = Signal(8)
        self.output_first = Signal()
        self.output_last = Signal()
        self.output_interface = Signal(8)
        self.output_endpoint = Signal(4)
        self.output_report_id = Signal(8)

        # Scheduling, exactly as ReportInjectionDataPlane takes it.
        self.sof_tick = Signal()
        self.stationary_endpoints = Signal(
            MAX_ENDPOINT_NUMBER + 1, init=(1 << (MAX_ENDPOINT_NUMBER + 1)) - 1
        )
        self.stationary_taken = Signal()
        self.stationary_taken_endpoint = Signal(4)
        self.hold_clock = Signal(32)
        self.session_active = Signal()
        self.link_ready = Signal()
        self.boot_protocol = Signal(MAX_ENDPOINT_NUMBER + 1)

        #: One command: the wire contract's 26 payload bytes, held stable by
        #: the register block from ``command_submit`` until ``command_pending``
        #: falls. ``command_type`` is sampled on the submit cycle only.
        self.command_payload = Signal(MAX_PAYLOAD * 8)
        self.command_type = Signal(8)
        self.command_submit = Signal()
        self.command_pending = Signal()

        #: The answer to the last MAP_COMMIT, held until ``status_ack``.
        self.status_pending = Signal()
        self.status_ack = Signal()
        self.status_code = Signal(8)
        self.status_error = Signal(8)
        self.status_entry_index = Signal(8)
        self.status_map_generation = Signal(16)
        self.status_active_map_generation = Signal(16)

        self.map_store = InjectionMapStore(max_fields=max_fields)
        self.engine = ReportInjectionEngine(self.map_store)
        self.tap = ReportTap()

        # Saturating integration diagnostics; the names the SPI plane uses.
        self.accepted_report_count = Signal(32)
        self.native_report_count = Signal(32)
        self.mutated_report_count = Signal(32)
        self.synthesized_report_count = Signal(32)
        self.command_commit_count = Signal(32)
        self.invalid_rx_count = Signal(32)
        self.link_loss_count = Signal(32)
        self.status_overrun_count = Signal(32)

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()
        m.submodules.map_store = map_store = self.map_store
        m.submodules.engine = engine = self.engine
        m.submodules.tap = tap = self.tap
        store = self.descriptor_store

        link_ready_d = Signal()
        map_receiving = Signal()
        native_transaction = Signal()

        descriptor_changed = store.descriptor_generation_changed
        link_lost = link_ready_d & ~self.link_ready
        invalidate = ~self.link_ready | ~self.session_active | descriptor_changed
        m.d.usb += link_ready_d.eq(self.link_ready)

        # The submitted command. Its type is decoded once, on the submit cycle,
        # into the same one-hot flags the SPI plane registers when it latches a
        # frame's type; the payload is the register block's own storage.
        payload = self.command_payload
        staged = Signal()
        is_map_begin = Signal()
        is_map_entry = Signal()
        is_map_commit = Signal()
        is_relative = Signal()
        is_button = Signal()
        is_mask = Signal()
        is_clear = Signal()
        is_absolute = Signal()
        m.d.comb += self.command_pending.eq(staged)

        # A command submitted while the plane is invalid is dropped on the
        # spot, as the SPI plane drained its receive queue: the controller
        # never waits on a plane that will not answer.
        with m.If(invalidate):
            m.d.usb += staged.eq(0)
        with m.Elif(self.command_submit & ~staged):
            m.d.usb += [
                staged.eq(1),
                is_map_begin.eq(self.command_type == INJ_TYPE_MAP_BEGIN),
                is_map_entry.eq(self.command_type == INJ_TYPE_MAP_ENTRY),
                is_map_commit.eq(self.command_type == INJ_TYPE_MAP_COMMIT),
                is_relative.eq(self.command_type == INJ_TYPE_RELATIVE),
                is_button.eq(self.command_type == INJ_TYPE_BUTTON_STATE),
                is_mask.eq(self.command_type == INJ_TYPE_PHYSICAL_MASK),
                is_clear.eq(self.command_type == INJ_TYPE_CLEAR),
                is_absolute.eq(self.command_type == INJ_TYPE_ABSOLUTE),
            ]

        # Decode fields directly from the frozen little-endian 26-byte payload.
        descriptor_generation = payload[0:16]
        map_generation = payload[16:32]
        entry_count = payload[32:40]
        layout_count = payload[40:48]
        entries_crc32 = payload[64:96]

        is_command = is_relative | is_button | is_mask | is_clear | is_absolute
        # See gateware.py: a command for a boot-protocol endpoint is dropped
        # as stale rather than left blocking every later one.
        command_endpoint = payload[72:80]
        targets_boot = (
            (is_relative | is_button | is_mask | is_absolute)
            & (self.boot_protocol >> command_endpoint[:4])[0]
            & (command_endpoint[4:] == 0)
        )
        command_fresh = (
            self.link_ready
            & self.session_active
            & map_store.active_valid
            & (map_generation == map_store.active_generation)
            & ~targets_boot
        )
        command_ready = (
            (is_relative & engine.relative_ready)
            | (is_button & engine.button_ready)
            | (is_mask & engine.mask_ready)
            | (is_absolute & engine.absolute_ready)
            | (is_clear & engine.clear_ready)
        )
        supported = is_map_begin | is_map_entry | is_map_commit | is_command
        map_message_allowed = (
            (is_map_begin & ~map_store.busy)
            | (is_map_entry & map_receiving)
            | (is_map_commit & map_receiving)
        )
        # A fresh command waits for the engine's transactional ack; everything
        # else is consumed at once, acted on or not.
        decoded_ready = Mux(is_command & command_fresh, command_ready, 1)
        accept = staged & decoded_ready & ~invalidate
        # Map frames get their own accept term without command_ready, for the
        # reason gateware.py gives: through it the engine's report handshake
        # reached every clock enable in the map store.
        map_accept = staged & ~invalidate
        begin_accept = map_accept & is_map_begin & ~map_store.busy
        entry_accept = map_accept & is_map_entry & map_receiving
        commit_accept = map_accept & is_map_commit & map_receiving
        invalid = accept & (
            ~supported
            | ((is_map_begin | is_map_entry | is_map_commit) & ~map_message_allowed)
            | (is_command & ~command_fresh)
        )

        with m.If(invalidate):
            m.d.usb += map_receiving.eq(0)
        with m.Elif(begin_accept):
            m.d.usb += map_receiving.eq(1)
        with m.Elif(commit_accept):
            m.d.usb += map_receiving.eq(0)
        with m.If(accept):
            m.d.usb += staged.eq(0)

        m.d.comb += [
            map_store.begin.eq(begin_accept),
            map_store.begin_flags.eq(payload[48:64]),
            map_store.entry_valid.eq(entry_accept),
            map_store.entry.as_value().eq(payload),
            map_store.commit.eq(commit_accept),
            map_store.abort.eq(invalidate),
            map_store.invalidate.eq(invalidate),
            map_store.descriptor_generation.eq(store.descriptor_generation),
            map_store.candidate_descriptor_generation.eq(descriptor_generation),
            map_store.candidate_map_generation.eq(map_generation),
            map_store.candidate_entry_count.eq(entry_count),
            map_store.candidate_layout_count.eq(layout_count),
            map_store.candidate_entries_crc32.eq(entries_crc32),
        ]

        # Commands stay asserted until the engine's ready pulse, the
        # transactional final-report ack. Field for field as gateware.py.
        m.d.comb += [
            engine.relative_valid.eq(staged & is_relative & command_fresh),
            engine.relative_interface.eq(payload[64:72]),
            engine.relative_endpoint.eq(payload[72:80]),
            engine.relative_report_id.eq(payload[80:88]),
            engine.relative_flags.eq(payload[88:92]),
            engine.relative_x.eq(payload[96:112].as_signed()),
            engine.relative_y.eq(payload[112:128].as_signed()),
            engine.relative_wheel.eq(payload[128:144].as_signed()),
            engine.relative_pan.eq(payload[144:160].as_signed()),
            engine.relative_command_sequence.eq(payload[32:48]),
            engine.button_valid.eq(staged & is_button & command_fresh),
            engine.button_interface.eq(payload[64:72]),
            engine.button_endpoint.eq(payload[72:80]),
            engine.button_report_id.eq(payload[80:88]),
            engine.button_buttons.eq(payload[96:160]),
            engine.button_hold_reports.eq(payload[160:176]),
            engine.button_command_sequence.eq(payload[32:48]),
            engine.mask_valid.eq(staged & is_mask & command_fresh),
            engine.mask_interface.eq(payload[64:72]),
            engine.mask_endpoint.eq(payload[72:80]),
            engine.mask_report_id.eq(payload[80:88]),
            engine.mask_buttons.eq(payload[96:160]),
            engine.mask_axis_locks.eq(payload[88:96]),
            engine.mask_command_sequence.eq(payload[32:48]),
            engine.clear_valid.eq(staged & is_clear & command_fresh),
            engine.clear_flags.eq(payload[64:80]),
            engine.clear_command_sequence.eq(payload[32:48]),
            engine.absolute_valid.eq(staged & is_absolute & command_fresh),
            engine.absolute_interface.eq(payload[64:72]),
            engine.absolute_endpoint.eq(payload[72:80]),
            engine.absolute_report_id.eq(payload[80:88]),
            engine.absolute_mask.eq(payload[88:95]),
            engine.absolute_command_sequence.eq(payload[32:48]),
        ]
        for channel, value in enumerate(engine.absolute_values):
            low = 96 + 16 * channel
            m.d.comb += value.eq(payload[low : low + 16].as_signed())

        # Authoritative path: host -> transactional engine -> clone relay. The
        # tap watches the handshake; no signal of it enters the ready chain.
        m.d.comb += [
            engine.report_valid.eq(self.report_valid),
            engine.report_data.eq(self.report_data),
            engine.report_first.eq(self.report_first),
            engine.report_last.eq(self.report_last),
            engine.report_interface.eq(self.report_interface),
            engine.report_endpoint.eq(self.report_endpoint),
            self.report_ready.eq(engine.report_ready),
            engine.sof_tick.eq(self.sof_tick),
            engine.stationary_endpoints.eq(self.stationary_endpoints),
            self.stationary_taken.eq(engine.stationary_taken),
            self.stationary_taken_endpoint.eq(engine.stationary_taken_endpoint),
            engine.boot_protocol.eq(self.boot_protocol),
            engine.hold_clock.eq(self.hold_clock),
            engine.output_ready.eq(self.output_ready),
            self.output_valid.eq(engine.output_valid),
            self.output_data.eq(engine.output_data),
            self.output_first.eq(engine.output_first),
            self.output_last.eq(engine.output_last),
            self.output_interface.eq(engine.output_interface),
            self.output_endpoint.eq(engine.output_endpoint),
            self.output_report_id.eq(engine.output_report_id),
        ]
        output_accept = engine.output_valid & self.output_ready
        m.d.comb += [
            tap.report_accept.eq(output_accept),
            tap.report_data.eq(engine.output_data),
            tap.report_first.eq(engine.output_first),
            tap.report_last.eq(engine.output_last),
            tap.report_interface.eq(engine.output_interface),
            tap.report_endpoint.eq(engine.output_endpoint),
        ]

        native_input_start = engine.report_valid & engine.report_ready & engine.report_first
        report_accept = output_accept & engine.output_last
        command_commit = (
            engine.relative_ready
            | engine.button_ready
            | engine.mask_ready
            | engine.absolute_ready
            | engine.clear_ready
        )
        with m.If(native_input_start):
            m.d.usb += native_transaction.eq(1)
        with m.If(report_accept):
            m.d.usb += native_transaction.eq(0)
            with m.If(self.accepted_report_count != 0xFFFF_FFFF):
                m.d.usb += self.accepted_report_count.eq(self.accepted_report_count + 1)
            with m.If(native_transaction):
                with m.If(self.native_report_count != 0xFFFF_FFFF):
                    m.d.usb += self.native_report_count.eq(self.native_report_count + 1)
            with m.Else():
                with m.If(self.synthesized_report_count != 0xFFFF_FFFF):
                    m.d.usb += self.synthesized_report_count.eq(self.synthesized_report_count + 1)
        with m.If(command_commit):
            with m.If(self.command_commit_count != 0xFFFF_FFFF):
                m.d.usb += self.command_commit_count.eq(self.command_commit_count + 1)
            with m.If(report_accept & (self.mutated_report_count != 0xFFFF_FFFF)):
                m.d.usb += self.mutated_report_count.eq(self.mutated_report_count + 1)
        with m.If(invalid & (self.invalid_rx_count != 0xFFFF_FFFF)):
            m.d.usb += self.invalid_rx_count.eq(self.invalid_rx_count + 1)
        with m.If(link_lost & (self.link_loss_count != 0xFFFF_FFFF)):
            m.d.usb += self.link_loss_count.eq(self.link_loss_count + 1)

        # MAP_STATUS, held until the controller has read it.
        candidate_map_generation = Signal(16)
        with m.If(begin_accept | commit_accept):
            m.d.usb += candidate_map_generation.eq(map_generation)
        with m.If(self.status_ack | invalidate):
            m.d.usb += self.status_pending.eq(0)
        with m.If(map_store.commit_ack):
            with m.If(self.status_pending & ~self.status_ack):
                with m.If(self.status_overrun_count != 0xFFFF_FFFF):
                    m.d.usb += self.status_overrun_count.eq(self.status_overrun_count + 1)
            with m.Else():
                m.d.usb += [
                    self.status_pending.eq(1),
                    self.status_map_generation.eq(candidate_map_generation),
                    self.status_active_map_generation.eq(map_store.active_generation),
                    self.status_entry_index.eq(map_store.commit_error_entry_index),
                    self.status_code.eq(
                        Mux(
                            map_store.commit_error == MapError.NONE,
                            INJ_MAP_STATUS_STATUS_COMMIT_ACCEPTED,
                            INJ_MAP_STATUS_STATUS_REJECTED,
                        )
                    ),
                    self.status_error.eq(map_store.commit_error),
                ]

        return m
