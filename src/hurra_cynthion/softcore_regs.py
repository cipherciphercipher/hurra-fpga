"""Register map between the in-FPGA controller core and the injection plane.

This is the soft-core counterpart of ``protocol/report_injection_wire.json``:
the one place both ends take the layout from. The gateware imports these
constants; ``tools/softcore/build_firmware.py`` renders them into the C header
the firmware includes, so the two cannot drift apart.

Every register is one 32-bit word at ``PERIPHERAL_BASE + 4 * index``. There
are exactly 32, so a register is selected by five address bits.

Why registers and not frames. The SPI link moved 32-byte frames because a wire
between two chips needs a start marker, a length, a sequence number and a CRC.
Inside one FPGA none of those has anything to protect against, so:

* a command is the same 26 payload bytes the wire contract defines, written as
  seven words, then its type byte, which submits it. ``CTRL.cmd_pending``
  stays set until the engine has taken it, so nothing is ever lost to a full
  queue (the SPI link counted those in ``spi_queue_full``);
* MAP_STATUS is read from two words instead of being sent;
* descriptor bytes are read straight out of the descriptor store, a byte per
  access, instead of being cut into 18-byte fragments;
* the reports handed to the PC are counted in a register that cannot drop
  one, with the newest matching report's first 20 bytes beside it, instead of
  a two-deep queue of 17-byte fragments that could.
"""

from __future__ import annotations

from enum import IntEnum

#: Where the core's program and data memory starts, and the registers.
MEMORY_BASE = 0x0000_0000
PERIPHERAL_BASE = 0x8000_0000

#: Bytes of each report kept for the firmware to read (the SPI fragment had 17).
TAP_BYTES = 20

#: Clock cycles in a 125 us slot at 60 MHz: the engine's hold clock, and the
#: tick the firmware's timers count.
SLOT_CYCLES = 7_500

#: The firmware must write CTRL.alive at least this often, in slots, or the
#: plane drops ``link_ready`` and every report passes through untouched,
#: exactly as it does today when the controller board is unplugged.
WATCHDOG_SLOTS = 256  # 32 ms

#: A core that has not said it is alive for this many slots is reset, and
#: again every this many slots until it does: a stopped core restarts itself.
RESTART_SLOTS = 512  # 64 ms

#: UART bit time in clock cycles after reset: 115200 baud at 60 MHz.
UART_DEFAULT_DIVISOR = 521


class Reg(IntEnum):
    """Word index of each register."""

    UART_DATA = 0
    UART_STATUS = 1
    UART_DIVISOR = 2
    SPARE_3 = 3
    SLOT_COUNT = 4
    CTRL = 5
    EP_TABLE0 = 6
    EP_TABLE1 = 7
    CMD_PAYLOAD0 = 8  # .. CMD_PAYLOAD6 = 14
    CMD_TYPE = 15
    MAP_STATUS0 = 16
    MAP_STATUS1 = 17
    SPARE_18 = 18
    SPARE_19 = 19
    DESC_SELECT = 20
    DESC_INFO = 21
    DESC_IDENT = 22
    DESC_DATA = 23
    TAP_FILTER = 24
    TAP_COUNT = 25
    TAP_META = 26
    TAP_DATA0 = 27  # .. TAP_DATA4 = 31


REGISTER_COUNT = 32
CMD_PAYLOAD_WORDS = 7
TAP_DATA_WORDS = TAP_BYTES // 4

#: name -> (register, lowest bit, width, meaning). Read fields unless noted.
FIELDS: dict[str, tuple[Reg, int, int, str]] = {
    # UART_DATA: read pops one received byte; write sends one.
    "UART_DATA_BYTE": (Reg.UART_DATA, 0, 8, "the byte"),
    "UART_DATA_VALID": (Reg.UART_DATA, 8, 1, "read: a byte was waiting and is returned"),
    "UART_STATUS_TX_READY": (Reg.UART_STATUS, 0, 1, "a written byte will be sent"),
    "UART_STATUS_RX_VALID": (Reg.UART_STATUS, 1, 1, "a received byte is waiting"),
    "UART_STATUS_RX_OVERFLOW": (Reg.UART_STATUS, 2, 1, "sticky; write 1 to clear"),
    "UART_DIVISOR_CYCLES": (Reg.UART_DIVISOR, 0, 16, "clock cycles per bit, read/write"),
    # CTRL: write alive=1 to (re)start the watchdog, alive=0 to drop the link.
    "CTRL_ALIVE": (Reg.CTRL, 0, 1, "read: link_ready, the plane accepts commands"),
    "CTRL_SESSION_ACTIVE": (Reg.CTRL, 1, 1, "a device is enumerated"),
    "CTRL_MAP_ACTIVE": (Reg.CTRL, 2, 1, "a field map is committed"),
    "CTRL_CMD_PENDING": (Reg.CTRL, 3, 1, "the last command has not been taken yet"),
    "CTRL_MAP_STATUS_PENDING": (Reg.CTRL, 4, 1, "MAP_STATUS holds an unread answer"),
    "CTRL_DESC_BUSY": (Reg.CTRL, 5, 1, "the descriptor store is looking a slot up"),
    # The host's interrupt-IN endpoint table: which endpoint each interface
    # reports on (DESCRIPTOR_FRAGMENT.endpoint_number, read instead of sent).
    "EP_TABLE0_INTERFACES": (Reg.EP_TABLE0, 0, 32, "interface number of entry k in byte k"),
    "EP_TABLE1_NUMBERS": (Reg.EP_TABLE1, 0, 16, "endpoint number of entry k in nibble k"),
    "EP_TABLE1_COUNT": (Reg.EP_TABLE1, 16, 3, "entries in use"),
    "CMD_TYPE_TYPE": (Reg.CMD_TYPE, 0, 8, "write: INJ_TYPE_* of the payload; submits it"),
    # MAP_STATUS0: write anything to mark the answer read.
    "MAP_STATUS0_ENTRY_INDEX": (Reg.MAP_STATUS0, 0, 8, "MAP_STATUS.entry_index"),
    "MAP_STATUS0_STATUS": (Reg.MAP_STATUS0, 8, 8, "MAP_STATUS.status"),
    "MAP_STATUS0_ERROR": (Reg.MAP_STATUS0, 16, 8, "MAP_STATUS.error"),
    "MAP_STATUS1_MAP_GENERATION": (Reg.MAP_STATUS1, 0, 16, "MAP_STATUS.map_generation"),
    "MAP_STATUS1_ACTIVE_GENERATION": (
        Reg.MAP_STATUS1,
        16,
        16,
        "MAP_STATUS.active_map_generation",
    ),
    "DESC_SELECT_SLOT": (Reg.DESC_SELECT, 0, 4, "write: descriptor store slot to look up"),
    "DESC_INFO_TYPE": (Reg.DESC_INFO, 0, 8, "descriptor type (0x22 is a HID report descriptor)"),
    "DESC_INFO_INDEX": (Reg.DESC_INFO, 8, 8, "descriptor index"),
    "DESC_INFO_LENGTH": (Reg.DESC_INFO, 16, 13, "bytes"),
    "DESC_INFO_VALID": (Reg.DESC_INFO, 30, 1, "the slot holds a descriptor"),
    "DESC_INFO_BUSY": (Reg.DESC_INFO, 31, 1, "lookup still running; the rest is not yet valid"),
    "DESC_IDENT_W_INDEX": (Reg.DESC_IDENT, 0, 16, "wIndex: the interface, for type 0x22"),
    "DESC_IDENT_GENERATION": (Reg.DESC_IDENT, 16, 16, "the store's descriptor generation"),
    # DESC_DATA: write sets the read offset; each read returns one byte and
    # moves on to the next.
    "DESC_DATA_BYTE": (Reg.DESC_DATA, 0, 8, "the byte at the offset"),
    "DESC_DATA_OFFSET": (Reg.DESC_DATA, 0, 13, "write: offset of the next byte read"),
    # TAP_FILTER: which reports TAP_COUNT counts and TAP_DATA shows.
    "TAP_FILTER_INTERFACE": (Reg.TAP_FILTER, 0, 8, "write: interface number"),
    "TAP_FILTER_REPORT_ID": (Reg.TAP_FILTER, 8, 8, "write: first byte to match"),
    "TAP_FILTER_MATCH_ID": (Reg.TAP_FILTER, 16, 1, "write: 1 to require that first byte"),
    "TAP_META_LENGTH": (Reg.TAP_META, 0, 7, "bytes in the newest matching report"),
    "TAP_META_ENDPOINT": (Reg.TAP_META, 8, 4, "its endpoint number"),
    "TAP_META_BUSY": (Reg.TAP_META, 31, 1, "a matching report is being captured now"),
}


def c_header() -> str:
    """The same map as a C header for the firmware."""
    lines = [
        "/* Generated from src/hurra_cynthion/softcore_regs.py; do not edit by hand. */",
        "#ifndef HURRA_SOFTCORE_REGS_H",
        "#define HURRA_SOFTCORE_REGS_H",
        "",
        "#include <stdint.h>",
        "",
        f"#define SOC_MEMORY_BASE 0x{MEMORY_BASE:08X}u",
        f"#define SOC_PERIPHERAL_BASE 0x{PERIPHERAL_BASE:08X}u",
        f"#define SOC_SLOT_CYCLES {SLOT_CYCLES}u",
        f"#define SOC_WATCHDOG_SLOTS {WATCHDOG_SLOTS}u",
        f"#define SOC_TAP_BYTES {TAP_BYTES}u",
        f"#define SOC_CMD_PAYLOAD_WORDS {CMD_PAYLOAD_WORDS}u",
        "",
        "#define SOC_REG(index) (*(volatile uint32_t *)(SOC_PERIPHERAL_BASE + 4u * (index)))",
        "",
    ]
    for reg in Reg:
        lines.append(f"#define SOC_{reg.name} {int(reg)}u")
    lines.append("")
    for name, (_reg, low, width, meaning) in FIELDS.items():
        mask = ((1 << width) - 1) << low
        lines.append(f"/* {meaning} */")
        lines.append(f"#define SOC_{name}_SHIFT {low}u")
        lines.append(f"#define SOC_{name}_MASK 0x{mask:08X}u")
    lines += ["", "#endif /* HURRA_SOFTCORE_REGS_H */", ""]
    return "\n".join(lines)


__all__ = [
    "CMD_PAYLOAD_WORDS",
    "FIELDS",
    "MEMORY_BASE",
    "PERIPHERAL_BASE",
    "REGISTER_COUNT",
    "RESTART_SLOTS",
    "SLOT_CYCLES",
    "TAP_BYTES",
    "TAP_DATA_WORDS",
    "UART_DEFAULT_DIVISOR",
    "WATCHDOG_SLOTS",
    "Reg",
    "c_header",
]
