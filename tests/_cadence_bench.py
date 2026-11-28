"""Count what reaches the PC, report by report, for one device and one policy.

The real data plane, relay and opportunity tracker, with four things modelled
around them at cycle level:

* the device, polled once per bInterval, answering with a report or a NAK;
* the MCU link, offering at most one command per 125 us slot and losing a
  command when the two frames the gateware can hold are both still waiting
  (the plane's stage and the SPI link's own register: ``spi_queue_full``);
* the PC, polling the clone's endpoint once per bInterval;
* the tick that starts the engine's scan for stationary work.

A slot is ``SLOT_CYCLES`` cycles here against 7,500 on hardware, so the engine
is given proportionally less time than it really has: a policy that keeps up
here keeps up there.

Three policies for getting an injected command to the PC when the device has
no report of its own to carry it:

``sof``   Synthesise a report at every start of frame that has work pending.
          This is the engine as it stood: the opportunity mask is left all
          ones, the scan runs on start of frame only.
``none``  Never synthesise. The host polls the device again on every frame
          after a NAK, hoping for a report to ride on.
``nak``   Synthesise only into a poll the device NAKed, at most one per poll
          interval; commit a command at once either way.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from amaranth import Elaboratable, Module, Signal
from amaranth.sim import Simulator
from test_injection_e2e import commit_entries

from hurra_cynthion.descriptors import DescriptorStore
from hurra_cynthion.gateware import ReportInjectionDataPlane
from hurra_cynthion.injection_wire import (
    INJ_MAP_ENTRY_FLAG_BUTTON,
    INJ_MAP_ENTRY_FLAG_RELATIVE,
    INJ_MAP_ENTRY_FLAG_SIGNED,
    INJ_MAP_ENTRY_FLAG_X,
    INJ_MAP_ENTRY_FLAG_Y,
    INJ_RELATIVE_FLAG_X,
    INJ_TYPE_BUTTON_STATE,
    INJ_TYPE_RELATIVE,
    ButtonStatePayload,
    MapEntryPayload,
    RelativePayload,
)
from hurra_cynthion.opportunity import ReportOpportunityTracker
from hurra_cynthion.relay import ReportRelay

SLOT_CYCLES = 480
ENDPOINT = 1
INTERFACE = 0
#: Cycles from a poll's IN token to its answer, and from a frame's start to
#: the poll. Small against a slot, as on the wire.
POLL_ANSWER_CYCLES = 24
POLL_OFFSET_CYCLES = 16

POLICIES = ("sof", "none", "nak")


@dataclass(frozen=True)
class Device:
    """One interrupt-IN endpoint as its descriptor declares it."""

    name: str
    #: Link slots (125 us) per USB frame: 1 at High Speed, 8 at Full Speed.
    slots_per_frame: int
    #: Frames per poll: the decoded bInterval.
    interval: int

    @property
    def period_slots(self) -> int:
        return self.slots_per_frame * self.interval

    @property
    def rate_hz(self) -> int:
        return 8000 // self.period_slots


DEVICES = {
    device.name: device
    for device in (
        Device("hs-8khz", 1, 1),
        Device("hs-4khz", 1, 2),
        Device("hs-2khz", 1, 4),
        Device("hs-1khz", 1, 8),
        Device("fs-1khz", 8, 1),
        Device("fs-125hz", 8, 8),
    )
}


@dataclass
class Result:
    device: Device
    policy: str
    moving: bool
    slots: int
    #: (slot the PC took it in, report bytes), in order.
    delivered: list[tuple[int, bytes]] = field(default_factory=list)
    #: The slot each report entered the relay in.
    entered: list[int] = field(default_factory=list)
    commands_offered: int = 0
    commands_lost: int = 0  # the link's queue was full: spi_queue_full
    counts_offered: int = 0
    polls: int = 0
    naks: int = 0
    pc_polls: int = 0
    native: int = 0
    synthesised: int = 0
    congested: int = 0  # relay_drops.congested
    queue_high_water: int = 0  # reports waiting for the PC, at most
    last_command_slot: int = -1

    @property
    def counts_delivered(self) -> int:
        return sum(_signed8(report[1]) for _, report in self.delivered)

    @property
    def most_per_period(self) -> int:
        """The most reports offered to the PC within one of the device's poll periods.

        Counted where they enter the relay, the clone's endpoint queue. A
        device produces at most one report per period; more than one here is
        a backlog the PC can only drain at one per poll.
        """
        period = self.device.period_slots
        counts: dict[int, int] = {}
        for slot in self.entered:
            counts[slot // period] = counts.get(slot // period, 0) + 1
        return max(counts.values(), default=0)

    @property
    def settle_slots(self) -> int | None:
        """Slots from the last command to the last injected count reaching the PC."""
        carrying = [slot for slot, report in self.delivered if report[1]]
        if not carrying or self.last_command_slot < 0:
            return None
        return carrying[-1] - self.last_command_slot


def _signed8(value: int) -> int:
    return value - 256 if value & 0x80 else value


def mouse_entries(*, descriptor_generation: int) -> list[MapEntryPayload]:
    """A three-byte mouse report: eight buttons, then signed 8-bit X and Y."""
    common = {
        "descriptor_generation": descriptor_generation,
        "map_generation": 1,
        "interface_number": INTERFACE,
        "endpoint_number": ENDPOINT,
        "report_id": 0,
        "report_length": 3,
        "channel": 0,
    }
    relative = INJ_MAP_ENTRY_FLAG_SIGNED | INJ_MAP_ENTRY_FLAG_RELATIVE
    return [
        MapEntryPayload(
            entry_index=0,
            usage_page=0x09,
            usage=1,
            bit_offset=0,
            bit_width=8,
            flags=INJ_MAP_ENTRY_FLAG_BUTTON,
            logical_minimum=0,
            logical_maximum=1,
            **common,
        ),
        MapEntryPayload(
            entry_index=1,
            usage_page=0x01,
            usage=0x30,
            bit_offset=8,
            bit_width=8,
            flags=relative | INJ_MAP_ENTRY_FLAG_X,
            logical_minimum=-127,
            logical_maximum=127,
            **common,
        ),
        MapEntryPayload(
            entry_index=2,
            usage_page=0x01,
            usage=0x31,
            bit_offset=16,
            bit_width=8,
            flags=relative | INJ_MAP_ENTRY_FLAG_Y,
            logical_minimum=-127,
            logical_maximum=127,
            **common,
        ),
    ]


class CadenceHarness(Elaboratable):
    """Plane -> relay, with the tracker closing the loop for the ``nak`` policy."""

    def __init__(self, policy: str) -> None:
        if policy not in POLICIES:
            raise ValueError(policy)
        self.policy = policy
        self.store = DescriptorStore()
        self.plane = ReportInjectionDataPlane(self.store, max_fields=8)
        self.relay = ReportRelay(initial_slot_numbers=(ENDPOINT,), fifo_depth=128)
        self.tracker = ReportOpportunityTracker()
        #: The scan ticks the bench schedules: start of frame, and for the
        #: policies that scan on it, the link slot boundary.
        self.tick = Signal()

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()
        m.submodules.store = self.store
        m.submodules.plane = plane = self.plane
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
        ]
        if self.policy == "nak":
            m.d.comb += [
                plane.stationary_endpoints.eq(tracker.opportunities),
                plane.sof_tick.eq(self.tick | tracker.opened),
            ]
        elif self.policy == "none":
            m.d.comb += [plane.stationary_endpoints.eq(0), plane.sof_tick.eq(self.tick)]
        else:
            # "sof": the mask keeps its reset value, all ones.
            m.d.comb += plane.sof_tick.eq(self.tick)
        return m


def run(
    device: Device,
    policy: str,
    *,
    moving: bool,
    commands: int,
    step: int = 1,
    slots: int | None = None,
    click_hold: int | None = None,
    pc_phase: float = 0.5,
) -> Result:
    """Offer ``commands`` RELATIVE(x=``step``) commands, one per slot, and count.

    ``click_hold`` instead offers a single timed click of that many ticks.
    ``pc_phase`` places the PC's poll within the device's poll period.
    """
    harness = CadenceHarness(policy)
    plane, relay, tracker = harness.plane, harness.relay, harness.tracker
    period = device.period_slots
    if slots is None:
        # Long enough for a report per command to drain at one per poll period,
        # so that what has not arrived by the end was lost and not merely late.
        slots = 2 * period + commands + (commands + 8) * period
    result = Result(device=device, policy=policy, moving=moving, slots=slots)
    result.counts_offered = commands * step
    native_report = bytes([0, 0, 2])  # the device's own motion is on Y only
    cycles = slots * SLOT_CYCLES
    state = {"ready": False}

    async def setup_and_clock(ctx) -> None:
        ctx.set(plane.session_active, 1)
        ctx.set(plane.link_ready, 1)
        ctx.set(plane.tx_ready, 1)
        await ctx.tick("usb")
        entries = mouse_entries(descriptor_generation=ctx.get(harness.store.descriptor_generation))
        await commit_entries(ctx, harness, entries)
        state["ready"] = True
        scan_on_slot = policy != "sof"
        for cycle in range(cycles):
            slot, phase = divmod(cycle, SLOT_CYCLES)
            frame_start = phase == 0 and slot % device.slots_per_frame == 0
            ctx.set(harness.tick, int(frame_start or (scan_on_slot and phase == 0)))
            ctx.set(plane.hold_clock, slot)
            # Relay bookkeeping, sampled every cycle.
            if ctx.get(relay.congested_report):
                result.congested += 1
            if ctx.get(relay.report_valid) and ctx.get(relay.report_last):
                result.entered.append(slot)
            waiting = len(result.entered) - result.congested - len(result.delivered)
            result.queue_high_water = max(result.queue_high_water, waiting)
            await ctx.tick("usb")
        result.native = ctx.get(plane.native_report_count)
        result.synthesised = ctx.get(plane.synthesized_report_count)
        state["done"] = True

    async def device_side(ctx) -> None:
        while not state["ready"]:
            await ctx.tick("usb")
        nak_standing = False
        for cycle in range(cycles):
            slot, phase = divmod(cycle, SLOT_CYCLES)
            frame, in_frame = divmod(slot, device.slots_per_frame)
            poll_frame = frame % device.interval == 0 or (policy == "none" and nak_standing)
            if phase == POLL_OFFSET_CYCLES and in_frame == 0 and poll_frame:
                result.polls += 1
                ctx.set(tracker.poll_endpoint, ENDPOINT)
                ctx.set(tracker.poll_start, 1)
                await ctx.tick("usb")
                ctx.set(tracker.poll_start, 0)
                for _ in range(POLL_ANSWER_CYCLES):
                    await ctx.tick("usb")
                if moving:
                    nak_standing = False
                    for index, byte in enumerate(native_report):
                        ctx.set(plane.report_interface, INTERFACE)
                        ctx.set(plane.report_endpoint, ENDPOINT)
                        ctx.set(plane.report_data, byte)
                        ctx.set(plane.report_first, index == 0)
                        ctx.set(plane.report_last, index == len(native_report) - 1)
                        ctx.set(plane.report_valid, 1)
                        while not ctx.get(plane.report_ready):
                            await ctx.tick("usb")
                        await ctx.tick("usb")
                    ctx.set(plane.report_valid, 0)
                else:
                    nak_standing = True
                    result.naks += 1
                    ctx.set(tracker.poll_nak, 1)
                    await ctx.tick("usb")
                    ctx.set(tracker.poll_nak, 0)
            else:
                await ctx.tick("usb")
            if state.get("done"):
                return

    async def mcu_side(ctx) -> None:
        while not state["ready"]:
            await ctx.tick("usb")
        sequence = 0x20
        offered = 0
        in_flight = None  # the frame the SPI link's own register is holding
        # Start two periods in, so the device's cadence is established first.
        start_slot = 2 * period
        for cycle in range(cycles):
            slot, phase = divmod(cycle, SLOT_CYCLES)
            due = (
                phase == 2
                and slot >= start_slot
                and (
                    (click_hold is None and offered < commands)
                    or (click_hold is not None and offered < 1)
                )
            )
            if due:
                offered += 1
                result.commands_offered += 1
                result.last_command_slot = slot
                if in_flight is not None:
                    result.commands_lost += 1
                else:
                    sequence = (sequence + 1) & 0xFF or 1
                    common = {
                        "lease_generation": 1,
                        "map_generation": 1,
                        "command_sequence": offered,
                        "target_frame": 0,
                        "interface_number": INTERFACE,
                        "endpoint_number": ENDPOINT,
                        "report_id": 0,
                    }
                    if click_hold is None:
                        payload = RelativePayload(
                            flags=INJ_RELATIVE_FLAG_X,
                            x=step,
                            y=0,
                            wheel=0,
                            pan=0,
                            hold_reports=0,
                            **common,
                        ).to_bytes()
                        frame_type = INJ_TYPE_RELATIVE
                    else:
                        payload = ButtonStatePayload(
                            flags=0, buttons=1, hold_reports=click_hold, **common
                        ).to_bytes()
                        frame_type = INJ_TYPE_BUTTON_STATE
                    in_flight = (frame_type, payload, sequence)
                    ctx.set(plane.rx_type, frame_type)
                    ctx.set(plane.rx_sequence, sequence)
                    ctx.set(plane.rx_valid, 1)
            if in_flight is not None:
                # The plane copies the frame out a byte a cycle, one cycle
                # behind the address it asks for; it is released at rx_ready.
                payload = in_flight[1]
                reading = ctx.get(plane.rx_payload_read_enable)
                address = ctx.get(plane.rx_payload_address)
                released = ctx.get(plane.rx_ready)
                await ctx.tick("usb")
                if reading:
                    ctx.set(plane.rx_payload_data, payload[address])
                if released:
                    ctx.set(plane.rx_valid, 0)
                    in_flight = None
            else:
                await ctx.tick("usb")
            if state.get("done"):
                return

    async def pc_side(ctx) -> None:
        while not state["ready"]:
            await ctx.tick("usb")
        stream = relay.streams[0]
        poll_phase = int(pc_phase * period * SLOT_CYCLES)
        current = bytearray()
        cycle = 0
        while cycle < cycles and not state.get("done"):
            if cycle % (period * SLOT_CYCLES) == poll_phase:
                result.pc_polls += 1
                if ctx.get(stream.valid):
                    ctx.set(stream.ready, 1)
                    while True:
                        valid = ctx.get(stream.valid)
                        byte = ctx.get(stream.payload)
                        last = ctx.get(stream.last)
                        await ctx.tick("usb")
                        cycle += 1
                        if valid:
                            current.append(byte)
                            if last:
                                break
                    ctx.set(stream.ready, 0)
                    result.delivered.append((cycle // SLOT_CYCLES, bytes(current)))
                    current.clear()
                    continue
            await ctx.tick("usb")
            cycle += 1

    simulation = Simulator(harness)
    simulation.add_clock(1e-6, domain="usb")
    simulation.add_testbench(setup_and_clock)
    simulation.add_testbench(device_side)
    simulation.add_testbench(mcu_side)
    simulation.add_testbench(pc_side)
    simulation.run()
    return result


__all__ = ["DEVICES", "POLICIES", "SLOT_CYCLES", "Device", "Result", "run"]
