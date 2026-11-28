"""Injected commands reach the PC whole, at no more than one report per poll.

An interrupt endpoint owes the PC one report per bInterval at most, and the
host polls the real device once per bInterval. The engine therefore emits a
report of its own only into a poll the device NAKed, and commits a command at
once whether or not there is such an opening: what it changed rides the next
report, the device's or ours.

Before that the engine synthesised a report at every start of frame with work
pending, and only a report could acknowledge a command. On a device slower
than the frame rate that meant either reports entering the clone's endpoint
faster than the PC drains it (a 1 kHz High Speed mouse: eight a poll) or
commands arriving faster than they could be acknowledged (a Full Speed mouse:
eight a frame against a queue of two). ``tools/report_cadence_study.py`` puts
numbers on both, and on the third alternative, never synthesising at all.

These run the real data plane, relay and opportunity tracker inside the bus
model in ``_cadence_bench.py``.
"""

import warnings

import _cadence_bench as bench
import pytest
from amaranth.hdl._ir import Fragment
from cynthion.gateware.platform import CynthionPlatformRev1D4

from hurra_cynthion.gateware import CynthionMouseHostTop

LEFT = 0x01
COMMANDS = 12
STEP = 20


def _signed8(value: int) -> int:
    return value - 256 if value & 0x80 else value


@pytest.mark.parametrize("moving", [False, True], ids=["still", "moving"])
@pytest.mark.parametrize("name", ["hs-8khz", "hs-1khz", "fs-1khz"])
def test_injected_motion_arrives_whole_at_one_report_per_poll(name: str, moving: bool) -> None:
    device = bench.DEVICES[name]
    period = device.period_slots
    result = bench.run(
        device,
        "nak",
        moving=moving,
        commands=COMMANDS,
        step=STEP,
        slots=2 * period + COMMANDS + 10 * period,
    )

    # Every command was taken: the link's two-frame queue never filled.
    assert result.commands_offered == COMMANDS
    assert result.commands_lost == 0
    # Never more than the device's own descriptor promised, so nothing piled
    # up in front of the PC and nothing was dropped there.
    assert result.most_per_period == 1
    assert result.queue_high_water <= 1
    assert result.congested == 0
    # And every count arrived, however many reports it took to carry them.
    assert result.counts_delivered == COMMANDS * STEP
    assert all(abs(_signed8(report[1])) <= 127 for _, report in result.delivered)

    if moving:
        # The device's own reports carried it: none was added, none was lost,
        # and each still has the device's own motion on the other axis.
        assert result.synthesised == 0
        assert len(result.delivered) in (result.native, result.native - 1)
        assert all(report[2] == 2 for _, report in result.delivered)
    else:
        # A still device NAKs every poll; only the polls with something to
        # carry were filled, and the rest stayed empty, as they would have.
        assert result.native == 0
        assert result.naks == result.polls
        assert 0 < result.synthesised < result.polls
        assert len(result.delivered) == result.synthesised


def test_a_still_device_with_nothing_injected_stays_silent() -> None:
    """No command, no report: the clone NAKs exactly as the idle device does."""
    device = bench.DEVICES["hs-1khz"]
    result = bench.run(device, "nak", moving=False, commands=0, slots=12 * device.period_slots)
    assert result.naks == result.polls > 0
    assert result.delivered == []
    assert result.synthesised == 0


@pytest.mark.parametrize("name", ["hs-1khz", "fs-1khz"])
def test_a_click_shorter_than_the_report_period_is_shown_for_one_period(name: str) -> None:
    """A 0.5 ms click on a 1 kHz device: one report down, the next one up.

    The press is committed the moment it arrives and its hold has run out
    before any report could show it. It is still shown, in the next report,
    and released in the one after: a click the PC can see, one period long.
    """
    device = bench.DEVICES[name]
    period = device.period_slots
    result = bench.run(device, "nak", moving=False, commands=0, click_hold=4, slots=10 * period)
    assert result.commands_lost == 0
    assert [report[0] & LEFT for _, report in result.delivered] == [1, 0]
    (pressed_at, _), (released_at, _) = result.delivered
    assert released_at - pressed_at == period
    assert result.most_per_period == 1


@pytest.mark.parametrize("name", ["hs-1khz", "fs-1khz"])
def test_a_twenty_millisecond_click_is_within_one_period_at_the_pc(name: str) -> None:
    device = bench.DEVICES[name]
    period = device.period_slots
    hold = 160
    result = bench.run(
        device, "nak", moving=False, commands=0, click_hold=hold, slots=hold + 12 * period
    )
    assert [report[0] & LEFT for _, report in result.delivered] == [1, 0]
    (pressed_at, _), (released_at, _) = result.delivered
    assert abs((released_at - pressed_at) - hold) <= period


def _drivers(fragment, target) -> list:
    """The signals the top level's own statements assign ``target`` from."""
    found = []
    for statements in fragment.statements.values():
        for statement in statements:
            if any(signal is target for signal in statement._lhs_signals()):
                # An assignment's "rhs signals" include its own target.
                found += [signal for signal in statement._rhs_signals() if signal is not target]
    return found


def _same(signals, expected) -> bool:
    return len(signals) == len(expected) and all(
        any(signal is wanted for signal in signals) for wanted in expected
    )


def test_top_level_gates_stationary_reports_on_the_hosts_naked_polls() -> None:
    """The production wiring of everything above.

    The engine may emit a stationary report only where the host's tracker says
    a poll went unanswered, tells the tracker when it has, and looks for work
    at every start of frame, every link slot and every opening.
    """
    top = CynthionMouseHostTop()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        fragment = Fragment.get(top, CynthionPlatformRev1D4())
    plane, host, link = top.injection_plane, top.host, top.spi_link

    (registered_mask,) = _drivers(fragment, plane.stationary_endpoints)
    assert _same(_drivers(fragment, registered_mask), [host.report_opportunities])
    assert _same(_drivers(fragment, host.stationary_taken), [plane.stationary_taken])
    assert _same(
        _drivers(fragment, host.stationary_taken_endpoint), [plane.stationary_taken_endpoint]
    )

    (registered_tick,) = _drivers(fragment, plane.sof_tick)
    assert _same(
        _drivers(fragment, registered_tick),
        [host.scheduler.frame_tick, link.slot_start, host.report_opportunity_opened],
    )
