"""The report opportunity tracker: one bit per endpoint whose last poll stands NAKed."""

from amaranth.sim import Simulator

from hurra_cynthion.opportunity import ReportOpportunityTracker


def _run(bench) -> None:
    dut = ReportOpportunityTracker()
    simulation = Simulator(dut)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(ctx) -> None:
        ctx.set(dut.enable, 1)
        await ctx.tick("usb")
        await bench(ctx, dut)

    simulation.add_testbench(wrapped)
    simulation.run()


async def _pulse(ctx, dut, **signals: int) -> None:
    for name, value in signals.items():
        ctx.set(getattr(dut, name), value)
    await ctx.tick("usb")
    for name in signals:
        if name not in ("poll_endpoint", "taken_endpoint"):
            ctx.set(getattr(dut, name), 0)


async def _poll(ctx, dut, endpoint: int, *, nak: bool) -> None:
    """One poll of ``endpoint``: the IN token, a few cycles, then its answer."""
    await _pulse(ctx, dut, poll_start=1, poll_endpoint=endpoint)
    for _ in range(3):
        await ctx.tick("usb")
    if nak:
        await _pulse(ctx, dut, poll_nak=1)


def test_a_naked_poll_opens_that_endpoints_opportunity() -> None:
    async def bench(ctx, dut) -> None:
        assert ctx.get(dut.opportunities) == 0
        await _poll(ctx, dut, 3, nak=True)
        assert ctx.get(dut.opportunities) == 1 << 3
        # `opened` is the moment to look, and only that moment.
        assert ctx.get(dut.opened)
        await ctx.tick("usb")
        assert not ctx.get(dut.opened)
        assert ctx.get(dut.opportunities) == 1 << 3

    _run(bench)


def test_a_poll_the_device_answers_is_not_an_opportunity() -> None:
    async def bench(ctx, dut) -> None:
        await _poll(ctx, dut, 3, nak=False)
        assert ctx.get(dut.opportunities) == 0
        assert not ctx.get(dut.opened)

    _run(bench)


def test_the_next_poll_of_the_endpoint_closes_the_last_ones_opportunity() -> None:
    """An opportunity nobody used does not carry into the next interval.

    If it did, a command arriving just after a poll the device had answered
    would be given a report of its own in the same interval as the device's.
    """

    async def bench(ctx, dut) -> None:
        await _poll(ctx, dut, 3, nak=True)
        assert ctx.get(dut.opportunities) == 1 << 3
        await _pulse(ctx, dut, poll_start=1, poll_endpoint=3)
        assert ctx.get(dut.opportunities) == 0

    _run(bench)


def test_taking_an_opportunity_spends_it() -> None:
    async def bench(ctx, dut) -> None:
        await _poll(ctx, dut, 3, nak=True)
        await _pulse(ctx, dut, taken=1, taken_endpoint=3)
        assert ctx.get(dut.opportunities) == 0

    _run(bench)


def test_endpoints_are_tracked_independently() -> None:
    async def bench(ctx, dut) -> None:
        await _poll(ctx, dut, 1, nak=True)
        await _poll(ctx, dut, 2, nak=True)
        assert ctx.get(dut.opportunities) == 0b110
        # Polling, or taking, one leaves the other standing.
        await _pulse(ctx, dut, poll_start=1, poll_endpoint=2)
        assert ctx.get(dut.opportunities) == 0b010
        await _poll(ctx, dut, 2, nak=True)
        await _pulse(ctx, dut, taken=1, taken_endpoint=1)
        assert ctx.get(dut.opportunities) == 0b100

    _run(bench)


def test_a_nak_in_the_cycle_its_endpoint_is_taken_still_opens() -> None:
    """The take belongs to the interval before; the NAK is this interval's."""

    async def bench(ctx, dut) -> None:
        await _poll(ctx, dut, 3, nak=True)
        await _pulse(ctx, dut, poll_start=1, poll_endpoint=3)
        for _ in range(3):
            await ctx.tick("usb")
        await _pulse(ctx, dut, poll_nak=1, taken=1, taken_endpoint=3)
        assert ctx.get(dut.opportunities) == 1 << 3

    _run(bench)


def test_nothing_is_an_opportunity_while_the_device_is_not_enumerated() -> None:
    async def bench(ctx, dut) -> None:
        await _poll(ctx, dut, 3, nak=True)
        assert ctx.get(dut.opportunities) == 1 << 3
        ctx.set(dut.enable, 0)
        await ctx.tick("usb")
        assert ctx.get(dut.opportunities) == 0
        # And none opens while it stays down.
        await _poll(ctx, dut, 3, nak=True)
        assert ctx.get(dut.opportunities) == 0

    _run(bench)
