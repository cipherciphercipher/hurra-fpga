"""A timed click lasts its hold in real time, whatever the device is doing.

``BUTTON_STATE.hold_reports`` is counted on the plane's hold clock -- on
hardware the SPI link's free-running 125 us slot counter -- and not in relayed
reports. ``km.click(b, 1, ms)`` therefore releases after ``ms`` milliseconds on
a mouse that is lying still, on a 1 kHz mouse and on an 8 kHz mouse alike.
"""

import warnings

import pytest
from amaranth.hdl._ir import Fragment
from amaranth.sim import Simulator
from cynthion.gateware.platform import CynthionPlatformRev1D4
from test_injection_e2e import (
    IntegrationHarness,
    commit_entries,
    initialize,
    push_report,
    send_rx,
)

from hurra_cynthion.gateware import CynthionMouseHostTop
from hurra_cynthion.injection_wire import (
    INJ_MAP_ENTRY_FLAG_BUTTON,
    INJ_MAP_ENTRY_FLAG_RELATIVE,
    INJ_MAP_ENTRY_FLAG_SIGNED,
    INJ_MAP_ENTRY_FLAG_X,
    INJ_MAP_ENTRY_FLAG_Y,
    INJ_TYPE_BUTTON_STATE,
    ButtonStatePayload,
    MapEntryPayload,
)

#: Idle cycles simulated after each start-of-frame (7,500 or 60,000 on hardware).
#: Long enough for the engine to walk a three-field report bit by bit.
FRAME_CYCLES = 400
LEFT = 0x01


def mouse_entries(*, descriptor_generation: int) -> list[MapEntryPayload]:
    """A three-byte mouse report: eight buttons, then signed 8-bit X and Y."""
    common = {
        "descriptor_generation": descriptor_generation,
        "map_generation": 1,
        "interface_number": 0,
        "endpoint_number": 1,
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


class RelayLog:
    """A ``ctx`` stand-in that plays the clone's relay and logs what it is given.

    The relay never backpressures, so ``output_ready`` is held high and every
    report the plane offers is taken the cycle it is offered. Each is logged
    with the hold-clock value it left on. The helpers imported above only ever
    use ``get``, ``set`` and ``tick``, so they run unchanged against this.
    """

    def __init__(self, ctx, plane) -> None:
        self._ctx = ctx
        self._plane = plane
        self._current = bytearray()
        self.reports: list[tuple[int, bytes]] = []
        ctx.set(plane.output_ready, 1)

    def get(self, signal):
        return self._ctx.get(signal)

    def set(self, signal, value) -> None:
        self._ctx.set(signal, value)

    async def tick(self, domain: str = "usb") -> None:
        plane = self._plane
        if self._ctx.get(plane.output_valid):
            self._current.append(self._ctx.get(plane.output_data))
            if self._ctx.get(plane.output_last):
                self.reports.append((self._ctx.get(plane.hold_clock), bytes(self._current)))
                self._current.clear()
        await self._ctx.tick(domain)


async def run_frames(
    ctx,
    plane,
    count: int,
    *,
    slots_per_frame: int = 1,
    native: bytes | None = None,
    native_every: int = 1,
    frame_cycles: int = FRAME_CYCLES,
) -> None:
    """Advance ``count`` USB frames of ``slots_per_frame`` link slots each.

    One slot per frame is a High Speed device (125 us microframes); eight is a
    Full Speed one (1 ms frames). ``native`` is the report the device sends in
    every ``native_every``-th frame, which is its bInterval; ``None`` is a
    device lying still.
    """
    for frame in range(count):
        ctx.set(plane.hold_clock, (ctx.get(plane.hold_clock) + slots_per_frame) & 0xFFFF_FFFF)
        ctx.set(plane.sof_tick, 1)
        await ctx.tick("usb")
        ctx.set(plane.sof_tick, 0)
        if native is not None and frame % native_every == 0:
            await push_report(ctx, plane, native)
        for _ in range(frame_cycles):
            await ctx.tick("usb")


async def send_click(ctx, plane, *, buttons: int, hold: int, sequence: int) -> None:
    payload = ButtonStatePayload(
        lease_generation=1,
        map_generation=1,
        command_sequence=sequence,
        target_frame=0,
        interface_number=0,
        endpoint_number=1,
        report_id=0,
        flags=0,
        buttons=buttons,
        hold_reports=hold,
    ).to_bytes()
    await send_rx(ctx, plane, INJ_TYPE_BUTTON_STATE, payload, sequence=sequence & 0xFF)


def run_click_simulation(bench, *, start_clock: int = 1_000) -> None:
    harness = IntegrationHarness()
    simulation = Simulator(harness)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(raw_ctx) -> None:
        plane = harness.plane
        ctx = RelayLog(raw_ctx, plane)
        ctx.set(plane.hold_clock, start_clock)
        await initialize(ctx, plane)
        entries = mouse_entries(descriptor_generation=ctx.get(harness.store.descriptor_generation))
        await commit_entries(ctx, harness, entries)
        await bench(ctx, harness)

    simulation.add_testbench(wrapped)
    simulation.run()


def test_a_timed_click_on_a_still_device_releases_when_its_hold_expires() -> None:
    """The regression: counted in relayed reports, this click never released.

    A still device relays nothing, so a report count stood still with it and
    the button stayed down until the device next moved.
    """

    async def bench(ctx, harness) -> None:
        plane = harness.plane
        await run_frames(ctx, plane, 4)
        assert ctx.reports == []

        await send_click(ctx, plane, buttons=LEFT, hold=16, sequence=0x21)
        await run_frames(ctx, plane, 40)

        assert [report for _, report in ctx.reports] == [bytes([LEFT, 0, 0]), bytes([0, 0, 0])]
        (pressed_at, _), (released_at, _) = ctx.reports
        assert released_at - pressed_at == 16
        assert ctx.get(plane.engine.injected_buttons) == 0
        assert ctx.get(plane.native_report_count) == 0
        assert ctx.get(plane.synthesized_report_count) == 2

    run_click_simulation(bench)


def test_a_timed_click_keeps_its_length_on_a_one_kilohertz_device() -> None:
    """Sixteen ticks are 2 ms on a mouse reporting once a millisecond too.

    Counted in reports the same click took sixteen of them: 16 ms, eight times
    what was asked.
    """

    async def bench(ctx, harness) -> None:
        plane = harness.plane
        moving = bytes([0, 3, 0xFD])
        await run_frames(ctx, plane, 3, slots_per_frame=8, native=moving)
        assert [report for _, report in ctx.reports] == [moving] * 3
        ctx.reports.clear()

        await send_click(ctx, plane, buttons=LEFT, hold=16, sequence=0x21)
        await run_frames(ctx, plane, 12, slots_per_frame=8, native=moving)

        pressed = [clock for clock, report in ctx.reports if report[0] & LEFT]
        assert pressed, "the click never reached a report"
        pressed_at = pressed[0]
        # The press and the release may each ride a report synthesised at the
        # start of the frame, which carries no motion; every native report
        # still carries the device's own.
        native = [report for _, report in ctx.reports if report[1:] == moving[1:]]
        assert len(native) == 12, "the click disturbed the device's own motion"
        for clock, report in ctx.reports:
            assert report[1:] in (moving[1:], bytes(2)), (clock, report)
            if clock < pressed_at:
                continue
            assert bool(report[0] & LEFT) == (clock - pressed_at < 16), (clock, report)
        # Down for the two 1 ms frames the hold spans, and up from the third on.
        assert sorted(set(pressed)) == [pressed_at, pressed_at + 8]
        assert ctx.get(plane.engine.injected_buttons) == 0

    run_click_simulation(bench)


#: (slots per USB frame, frames per device report): the report period is their
#: product, in 125 us ticks. High Speed has a microframe per slot and a device
#: reporting every 1, 2, 4 or 8 of them; a Full Speed 1 kHz device reports in
#: every 1 ms frame.
REPORT_RATES = {
    "hs-8khz": (1, 1),
    "hs-4khz": (1, 2),
    "hs-2khz": (1, 4),
    "hs-1khz": (1, 8),
    "fs-1khz": (8, 1),
}


@pytest.mark.parametrize("moving", [False, True], ids=["still", "moving"])
@pytest.mark.parametrize("rate", list(REPORT_RATES))
def test_a_twenty_millisecond_hold_is_within_one_report_period(rate: str, moving: bool) -> None:
    """``km.click(b,1,20)`` at every report rate, on a still and a moving device.

    20 ms is 160 ticks. What reaches the relay is a press and, 160 ticks later
    give or take one of the device's own report periods, a release; a moving
    device keeps every one of its reports and its motion.
    """
    slots_per_frame, native_every = REPORT_RATES[rate]
    period = slots_per_frame * native_every
    hold = 160
    motion = bytes([0, 3, 0xFD])

    async def bench(ctx, harness) -> None:
        plane = harness.plane
        device = {
            "slots_per_frame": slots_per_frame,
            "native": motion if moving else None,
            "native_every": native_every,
            # Up to 180 frames a case: half the usual idle tail, still twice
            # what the engine takes to walk this report.
            "frame_cycles": FRAME_CYCLES // 2,
        }
        await run_frames(ctx, plane, 2 * native_every, **device)
        ctx.reports.clear()

        await send_click(ctx, plane, buttons=LEFT, hold=hold, sequence=0x21)
        frames = (hold + 3 * period) // slots_per_frame
        frames += -frames % native_every
        await run_frames(ctx, plane, frames, **device)

        down = [clock for clock, report in ctx.reports if report[0] & LEFT]
        assert down, "the click never reached a report"
        pressed_at = down[0]
        up = [clock for clock, report in ctx.reports if clock > pressed_at and not report[0] & LEFT]
        assert up, "the click was never released"
        released_at = up[0]
        assert abs((released_at - pressed_at) - hold) <= period, (pressed_at, released_at)
        # One press, one release: down throughout the hold and up for good after it.
        assert all(pressed_at <= clock < released_at for clock in down)
        assert ctx.get(plane.engine.injected_buttons) == 0
        if moving:
            native = [report for _, report in ctx.reports if report[1:] == motion[1:]]
            assert len(native) == frames // native_every, "the click cost the device a report"
        else:
            assert [report[1:] for _, report in ctx.reports] == [bytes(2)] * len(ctx.reports)

    run_click_simulation(bench)


def test_a_timed_click_release_is_due_across_the_hold_clock_wrap() -> None:
    """The slot counter wraps every 149 hours; a hold spanning the wrap still ends."""

    async def bench(ctx, harness) -> None:
        plane = harness.plane
        await send_click(ctx, plane, buttons=LEFT, hold=16, sequence=0x21)
        await run_frames(ctx, plane, 40)

        assert [report for _, report in ctx.reports] == [bytes([LEFT, 0, 0]), bytes([0, 0, 0])]
        (pressed_at, _), (released_at, _) = ctx.reports
        assert pressed_at > released_at, "the hold was meant to span the wrap"
        assert (released_at - pressed_at) & 0xFFFF_FFFF == 16

    run_click_simulation(bench, start_clock=0xFFFF_FFF8)


def test_an_untimed_button_state_is_held_until_it_is_changed() -> None:
    """hold_reports == 0 is a plain state change: no clock ever releases it."""

    async def bench(ctx, harness) -> None:
        plane = harness.plane
        await send_click(ctx, plane, buttons=LEFT, hold=0, sequence=0x21)
        await run_frames(ctx, plane, 40)
        assert [report for _, report in ctx.reports] == [bytes([LEFT, 0, 0])]
        assert ctx.get(plane.engine.injected_buttons) == LEFT

        await send_click(ctx, plane, buttons=0, hold=0, sequence=0x22)
        await run_frames(ctx, plane, 4)
        assert [report for _, report in ctx.reports] == [bytes([LEFT, 0, 0]), bytes([0, 0, 0])]

    run_click_simulation(bench)


def test_top_level_times_click_holds_on_the_spi_slot_counter() -> None:
    """The production wiring: the hold clock is the link's 125 us slot counter.

    Guards against wiring it back to a count of relayed reports, which stands
    still with the device.
    """
    top = CynthionMouseHostTop()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        fragment = Fragment.get(top, CynthionPlatformRev1D4())

    hold_clock = top.injection_plane.hold_clock
    # An assignment's "rhs signals" include its own target.
    sources = [
        [signal for signal in statement._rhs_signals() if signal is not hold_clock]
        for statements in fragment.statements.values()
        for statement in statements
        if hold_clock in statement._lhs_signals()
    ]
    assert len(sources) == 1, "the plane's hold clock must have exactly one driver"
    assert len(sources[0]) == 1
    assert sources[0][0] is top.spi_link.slot_counter
    # 60 MHz / 7,500 = 8 kHz: eight ticks to the millisecond, as the MCU assumes.
    assert top.spi_link.clock_hz // top.spi_link.slot_cycles == 8_000
