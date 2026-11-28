"""What a USB serial port on the Cynthion's third USB connector would cost.

    python tools/softcore/usb_serial_cost.py

The console of the in-FPGA controller is a UART that the board's debug chip
bridges to a serial port. The alternative is for the FPGA to be a USB serial
device itself, on the CONTROL connector's own PHY, as the controller board's
console is today. This builds LUNA's ready-made CDC-ACM device on
``control_phy`` in the 60 MHz ``usb`` domain, with a loopback standing in for
the console, and counts its cells. Hierarchy is kept, so the device is counted
apart from the clock generator around it. A size for comparing, not a
place-and-route result.
"""

from __future__ import annotations

import os

from common import (
    OUT,
    PLATFORM,
    below_normal_priority,
    cells_by_type,
    read_stat,
    summarise,
    tool_environment,
    toolchain,
    yosys,
)
from hier_cost import totals


def main() -> None:
    below_normal_priority()
    os.environ.update(tool_environment())

    from amaranth import Elaboratable, Module
    from luna.gateware.usb.devices.acm import USBSerialDevice

    class SerialOnControl(Elaboratable):
        def elaborate(self, platform):
            m = Module()
            m.submodules.clocking = platform.clock_domain_generator()
            ulpi = platform.request("control_phy")
            m.submodules.serial = serial = USBSerialDevice(
                bus=ulpi, idVendor=0x1209, idProduct=0x0001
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

    module, _, name = PLATFORM.partition(":")
    platform = getattr(__import__(module, fromlist=[name]), name)()
    work = OUT / "usb-serial"
    platform.build(SerialOnControl(), do_build=False).extract(work)
    reads = [
        line for line in (work / "top.ys").read_text().splitlines() if line.startswith("read_")
    ]
    script = "\n".join(
        [*reads, "synth_ecp5 -top top -noflatten", "tee -q -o stat.json stat -json -top top"]
    )
    if yosys(script + "\n", work, work / "synth.log") != 0:
        raise SystemExit(1)
    modules = {
        key.lstrip("\\"): cells_by_type(module)
        for key, module in read_stat(work / "stat.json")["modules"].items()
    }
    memo: dict = {}
    lines = [f"toolchain: {toolchain()}", "hierarchy kept (-noflatten)"]
    for label in ("top", "top.serial", "top.clocking"):
        if label in modules:
            figures = summarise(totals(modules, label, memo))
            lines.append(
                f"{label}: logic cells (estimate) {figures['comb_estimate']}, LUT4 "
                f"{figures['lut4']}, FF {figures['ff']}, distributed RAM {figures['dist_ram']}, "
                f"block RAM {figures['ebr']}"
            )
    text = "\n".join(lines) + "\n"
    (work / "summary.txt").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
