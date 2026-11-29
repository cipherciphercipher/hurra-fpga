"""The console as a USB serial port of the FPGA's own, on the CONTROL connector.

The default console of the soft-core design is a UART that the board's debug
chip bridges to the PC. That needs nothing from the gateware but two pins, and
it has two limits that come with the bridge: one baud rate that both ends must
agree on, and wires that the debug chip also uses for JTAG.

This is the console the controller board had instead: a CDC-ACM port. The PC
sees a serial port for which the baud rate it sets means nothing, bytes are
flow-controlled by USB itself, and the UART pins are not used at all. It costs
logic the design only has without the JTAG debug registers, and it takes the
CONTROL connector away from the debug chip while the design runs, which is why
it is an option and not the default. See ``softcore_top.py`` for the switch.

``ConsoleStreams`` is the part with behaviour of its own and is simulated in
``tests/test_softcore_console.py``. ``ConsoleUSBSerial`` wraps it around
LUNA's USB device, exactly as LUNA's own ``USBSerialDevice`` is built, with
three differences: it is Full Speed only, it closes a packet when the
controller pauses instead of waiting for a full one, and it asks the debug
chip for the CONTROL port.
"""

from amaranth import DomainRenamer, Elaboratable, Module, Signal
from amaranth.lib.fifo import SyncFIFOBuffered
from apollo_fpga.gateware.advertiser import ApolloAdvertiser
from luna.gateware.stream import StreamInterface
from luna.gateware.usb.devices.acm import ACMRequestHandlers
from luna.gateware.usb.usb2.device import USBDevice
from luna.gateware.usb.usb2.endpoints.stream import USBStreamInEndpoint, USBStreamOutEndpoint
from usb_protocol.emitters import DeviceDescriptorCollection
from usb_protocol.emitters.descriptors import cdc

__all__ = ["ConsoleStreams", "ConsoleUSBSerial"]

#: The identity the controller board's console has (firmware/mcxn947/src/
#: usb_descriptors.c): pid.codes' test allocation, kept so that a host set up
#: for one finds the other.
VENDOR_ID = 0x1209
PRODUCT_ID = 0x0001

#: Bulk packets of a Full Speed device. A High Speed one must use 512, and
#: buffers eight times the size on both endpoints, for a console that moves a
#: few kilobytes a second.
MAX_PACKET_SIZE = 64

#: The 60 MHz ``usb`` domain everything here runs in.
CLOCK_HZ = 60_000_000


class ConsoleStreams(Elaboratable):
    """Console bytes on one side, a pair of LUNA byte streams on the other.

    Received bytes pass straight through. ``rx_ready`` becomes the stream's
    back pressure, so a controller that is busy makes the PC wait instead of
    losing what it sent.

    Bytes to send are collected and handed on as packets. The controller
    writes one byte each pass of its loop, some tens of microseconds apart,
    so a packet is closed when nothing more has come for ``idle_cycles``, or
    as soon as ``high_water`` bytes are waiting. The byte that empties the
    FIFO carries ``last``, which is what makes the endpoint send a short
    packet (and a zero-length one after a packet that happened to be full).
    """

    def __init__(
        self, *, depth: int = 64, idle_cycles: int = CLOCK_HZ // 10_000, high_water: int = 32
    ) -> None:
        assert 1 <= high_water <= depth
        self.depth = depth
        self.idle_cycles = idle_cycles
        self.high_water = high_water

        #: From the OUT endpoint, and to the IN endpoint.
        self.rx = StreamInterface()
        self.tx = StreamInterface()

        #: A received byte, taken on a cycle with ``rx_valid`` and ``rx_ready``.
        self.rx_data = Signal(8)
        self.rx_valid = Signal()
        self.rx_ready = Signal()
        #: A byte to send, taken on a cycle with ``tx_valid`` and ``tx_ready``.
        self.tx_data = Signal(8)
        self.tx_valid = Signal()
        self.tx_ready = Signal()

    def elaborate(self, platform) -> Module:
        del platform
        m = Module()

        m.d.comb += [
            self.rx_data.eq(self.rx.payload),
            self.rx_valid.eq(self.rx.valid),
            self.rx.ready.eq(self.rx_ready),
        ]

        m.submodules.fifo = fifo = DomainRenamer("usb")(SyncFIFOBuffered(width=8, depth=self.depth))
        idle = Signal(range(self.idle_cycles + 1))
        sending = Signal()
        m.d.comb += [
            fifo.w_data.eq(self.tx_data),
            fifo.w_en.eq(self.tx_valid & fifo.w_rdy),
            self.tx_ready.eq(fifo.w_rdy),
            self.tx.payload.eq(fifo.r_data),
            self.tx.valid.eq(sending & fifo.r_rdy),
            self.tx.last.eq(fifo.r_level == 1),
            fifo.r_en.eq(self.tx.valid & self.tx.ready),
        ]
        with m.If(self.tx_valid):
            m.d.usb += idle.eq(0)
        with m.Elif(idle != self.idle_cycles):
            m.d.usb += idle.eq(idle + 1)
        with m.If(~fifo.r_rdy):
            m.d.usb += sending.eq(0)
        with m.Elif((idle == self.idle_cycles) | (fifo.r_level >= self.high_water)):
            m.d.usb += sending.eq(1)

        return m


class ConsoleUSBSerial(Elaboratable):
    """The console as a CDC-ACM serial port on a ULPI PHY.

    The byte interface is ``ConsoleStreams``'s, re-exported. With
    ``request_port`` the board's debug chip is asked for the connector, the
    way every Cynthion gateware that uses CONTROL asks (Apollo's advertiser);
    the chip takes it back when the PROGRAM button is pressed.
    """

    _STATUS_ENDPOINT = 3
    _DATA_ENDPOINT = 4

    def __init__(self, *, bus, request_port: bool = True) -> None:
        self._bus = bus
        self._request_port = request_port
        self.streams = ConsoleStreams()
        self.rx_data = self.streams.rx_data
        self.rx_valid = self.streams.rx_valid
        self.rx_ready = self.streams.rx_ready
        self.tx_data = self.streams.tx_data
        self.tx_valid = self.streams.tx_valid
        self.tx_ready = self.streams.tx_ready

    def _descriptors(self) -> DeviceDescriptorCollection:
        """LUNA's USBSerialDevice descriptors, with this device's names."""
        descriptors = DeviceDescriptorCollection()
        with descriptors.DeviceDescriptor() as d:
            d.idVendor = VENDOR_ID
            d.idProduct = PRODUCT_ID
            d.iManufacturer = "hurra"
            d.iProduct = "hurra-adapter"
            d.iSerialNumber = "softcore"
            d.bNumConfigurations = 1

        with descriptors.ConfigurationDescriptor() as c:
            # The communication interface: the class descriptors, and a
            # notification endpoint that never has anything to say.
            with c.InterfaceDescriptor() as i:
                i.bInterfaceNumber = 0
                i.bInterfaceClass = 0x02  # CDC
                i.bInterfaceSubclass = 0x02  # ACM
                i.bInterfaceProtocol = 0x01  # AT commands / UART
                i.add_subordinate_descriptor(cdc.HeaderDescriptorEmitter())
                union = cdc.UnionFunctionalDescriptorEmitter()
                union.bControlInterface = 0
                union.bSubordinateInterface0 = 1
                i.add_subordinate_descriptor(union)
                call_management = cdc.CallManagementFunctionalDescriptorEmitter()
                call_management.bDataInterface = 1
                i.add_subordinate_descriptor(call_management)
                with i.EndpointDescriptor() as e:
                    e.bEndpointAddress = 0x80 | self._STATUS_ENDPOINT
                    e.bmAttributes = 0x03
                    e.wMaxPacketSize = MAX_PACKET_SIZE
                    e.bInterval = 11

            # The data interface: bytes in, bytes out.
            with c.InterfaceDescriptor() as i:
                i.bInterfaceNumber = 1
                i.bInterfaceClass = 0x0A  # CDC data
                i.bInterfaceSubclass = 0x00
                i.bInterfaceProtocol = 0x00
                with i.EndpointDescriptor() as e:
                    e.bEndpointAddress = 0x80 | self._DATA_ENDPOINT
                    e.wMaxPacketSize = MAX_PACKET_SIZE
                with i.EndpointDescriptor() as e:
                    e.bEndpointAddress = self._DATA_ENDPOINT
                    e.wMaxPacketSize = MAX_PACKET_SIZE
        return descriptors

    def elaborate(self, platform) -> Module:
        m = Module()
        m.submodules.streams = streams = self.streams

        m.submodules.usb = usb = USBDevice(bus=self._bus)
        control = usb.add_standard_control_endpoint(self._descriptors())
        # SET_LINE_CODING is accepted and ignored; LUNA's control endpoint
        # stalls every request nothing claims, which is the rest of them.
        control.add_request_handler(ACMRequestHandlers())

        # The notification endpoint is never driven, so it only ever NAKs.
        usb.add_endpoint(
            USBStreamInEndpoint(
                endpoint_number=self._STATUS_ENDPOINT, max_packet_size=MAX_PACKET_SIZE
            )
        )
        received = USBStreamOutEndpoint(
            endpoint_number=self._DATA_ENDPOINT, max_packet_size=MAX_PACKET_SIZE
        )
        sent = USBStreamInEndpoint(
            endpoint_number=self._DATA_ENDPOINT, max_packet_size=MAX_PACKET_SIZE
        )
        usb.add_endpoint(received)
        usb.add_endpoint(sent)

        m.d.comb += [
            streams.rx.stream_eq(received.stream),
            sent.stream.stream_eq(streams.tx),
            usb.connect.eq(1),
            usb.full_speed_only.eq(1),
        ]

        if self._request_port:
            # The advertiser is written for the ``sync`` domain; nothing else
            # in this design is in it.
            m.submodules.advertiser = DomainRenamer("usb")(ApolloAdvertiser(clk_freq_hz=CLOCK_HZ))

        return m
