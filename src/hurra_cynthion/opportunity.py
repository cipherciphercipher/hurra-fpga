"""Which interrupt-IN endpoints have a report opportunity the device left unused."""

from amaranth import Elaboratable, Module, Signal

from .descriptors import MAX_ENDPOINT_NUMBER

__all__ = ["ReportOpportunityTracker"]


class ReportOpportunityTracker(Elaboratable):
    """One bit per endpoint number: set while its last poll stands NAKed.

    An interrupt endpoint owes the PC at most one report per bInterval, and the
    host polls the real device exactly once per bInterval. A poll the device
    answers with data is that interval's report. A poll it NAKs is an interval
    the device had nothing for -- and so the one place a report of our own can
    go without the clone ever presenting more reports than the device's own
    descriptor promised. The injection engine synthesises a stationary report
    only into such an opportunity, and takes it when it does.

    The bit is set by the NAK, cleared when the engine takes it, and cleared
    when the next poll of that endpoint is issued, which opens the next
    interval. Counted in endpoint NUMBERS, as ``boot_protocol`` is, because
    that is how a field map addresses a report.
    """

    def __init__(self) -> None:
        #: Low while the device is not enumerated: nothing is an opportunity.
        self.enable = Signal()

        #: One cycle as an IN poll is issued to ``poll_endpoint``.
        self.poll_start = Signal()
        self.poll_endpoint = Signal(4)
        #: One cycle as the poll in flight completes with a NAK handshake.
        self.poll_nak = Signal()

        #: One cycle as the engine starts a stationary report for
        #: ``taken_endpoint``.
        self.taken = Signal()
        self.taken_endpoint = Signal(4)

        #: Bit n: endpoint number n has an unused opportunity.
        self.opportunities = Signal(MAX_ENDPOINT_NUMBER + 1)
        #: One cycle, the cycle after a NAK set a bit: the moment to look.
        self.opened = Signal()

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()

        in_flight = Signal(4)
        m.d.usb += self.opened.eq(0)

        with m.If(~self.enable):
            m.d.usb += self.opportunities.eq(0)
        with m.Else():
            # In this order, so that when two fall in one cycle on one endpoint
            # the later statement decides: an opportunity taken or superseded
            # in the cycle its interval's NAK arrives is still that NAK's.
            with m.If(self.taken):
                m.d.usb += self.opportunities.bit_select(self.taken_endpoint, 1).eq(0)
            with m.If(self.poll_start):
                m.d.usb += [
                    in_flight.eq(self.poll_endpoint),
                    self.opportunities.bit_select(self.poll_endpoint, 1).eq(0),
                ]
            with m.If(self.poll_nak):
                m.d.usb += [
                    self.opportunities.bit_select(in_flight, 1).eq(1),
                    self.opened.eq(1),
                ]

        return m
