"""A RISC-V core with its program and data memory, for the in-FPGA controller.

The core is a Verilog module instantiated as a black box; this file is the
memory and the bus around it. Which core is a parameter, because the point of
the prototype is to compare them:

``vexriscv-imc``
    VexRiscv, RV32IMC with an instruction cache, exactly as the installed
    ``luna-soc`` package ships it (it is the core Cynthion's own SoC gateware
    uses). Five-stage pipeline, separate instruction and data buses.
``picorv32``
    PicoRV32, RV32IC, one bus, three to five cycles an instruction. Its source
    is not part of any installed package; it is read from
    ``out/softcore/cores/picorv32/picorv32.v`` when that file has been put there.

Memory is two block-RAM arrays the bitstream initialises:

* a program ROM at ``softcore_regs.MEMORY_BASE``, 32 KB. At a power-of-two
  depth yosys builds it from sixteen 8192x2 block RAMs with no read
  multiplexer at all, which matters in a design this full;
* a data RAM at ``RAM_BASE``, 16 KB, holding constants, variables and the
  stack: eight 4096x4 block RAMs.

Registers (``softcore_bus.py``) are at ``softcore_regs.PERIPHERAL_BASE``. An
address in none of the three is never acknowledged: the core stops there, the
watchdog runs out, and the plane goes back to passing reports through.
"""

from __future__ import annotations

from importlib import util
from pathlib import Path

from amaranth import ClockSignal, Const, Elaboratable, Instance, Module, Mux, ResetSignal, Signal
from amaranth.lib.memory import Memory

from .softcore_regs import MEMORY_BASE

__all__ = ["CORES", "RAM_BASE", "RAM_BYTES", "ROM_BYTES", "ControllerCore", "core_source"]

ROM_BYTES = 32 * 1024
RAM_BASE = 0x1000_0000
RAM_BYTES = 16 * 1024

REPO = Path(__file__).resolve().parents[2]

#: core -> the instruction set its firmware is built for.
CORES = {
    "vexriscv-imc": "rv32imc",
    "picorv32": "rv32ic",
}


def core_source(core: str) -> tuple[str, str]:
    """(file name, Verilog text) of a core, from files already on this machine."""
    if core == "vexriscv-imc":
        spec = util.find_spec("luna_soc")
        if spec is None or spec.origin is None:
            raise SystemExit("error: the vexriscv-imc core needs the luna-soc package")
        path = Path(spec.origin).parent / "gateware/cpu/verilog/vexriscv/vexriscv_imc.v"
    elif core == "picorv32":
        path = REPO / "out/softcore/cores/picorv32/picorv32.v"
    else:
        raise SystemExit(f"error: unknown core {core!r}; expected one of {', '.join(CORES)}")
    if not path.exists():
        raise SystemExit(f"error: the source of {core} is not on this machine ({path})")
    return path.name, path.read_text(encoding="utf-8")


def _words(image: bytes, size: int, what: str) -> list[int]:
    if len(image) > size:
        raise SystemExit(f"error: the {what} image is {len(image)} bytes; the memory holds {size}")
    padded = image + bytes(-len(image) % 4)
    return [int.from_bytes(padded[at : at + 4], "little") for at in range(0, len(padded), 4)]


class ControllerCore(Elaboratable):
    """One core, its ROM and RAM, and a master port onto the register bus."""

    def __init__(self, *, core: str, rom: bytes, ram: bytes) -> None:
        if core not in CORES:
            raise SystemExit(f"error: unknown core {core!r}; expected one of {', '.join(CORES)}")
        self.core = core
        self._rom = _words(rom, ROM_BYTES, "program")
        self._ram = _words(ram, RAM_BYTES, "data")

        #: Hold the core in reset. The plane is then exactly as it is with no
        #: controller at all.
        self.hold_reset = Signal()

        # Master port onto softcore_bus.ControllerRegisters.
        self.bus_stb = Signal()
        self.bus_we = Signal()
        self.bus_adr = Signal(5)
        self.bus_wdata = Signal(32)
        self.bus_rdata = Signal(32)
        self.bus_ack = Signal()

    def elaborate(self, platform) -> Module:
        m = Module()
        if platform is not None:
            platform.add_file(*core_source(self.core))

        rom_words = ROM_BYTES // 4
        ram_words = RAM_BYTES // 4
        m.submodules.rom = rom = Memory(shape=32, depth=rom_words, init=self._rom)
        m.submodules.ram = ram = Memory(shape=32, depth=ram_words, init=self._ram)
        rom_read = rom.read_port(domain="usb")
        ram_read = ram.read_port(domain="usb")
        ram_write = ram.write_port(domain="usb", granularity=8)

        # The data side, common to both cores: a word address, byte selects,
        # and an acknowledge a cycle after the access.
        data_stb = Signal()
        data_we = Signal()
        data_adr = Signal(30)
        data_sel = Signal(4)
        data_wdata = Signal(32)
        data_rdata = Signal(32)
        data_ack = Signal()

        in_registers = data_adr[29]
        in_ram = ~data_adr[29] & data_adr[26]
        in_rom = ~data_adr[29] & ~data_adr[26]
        ram_ack = Signal()
        m.d.usb += ram_ack.eq(data_stb & in_ram & ~ram_ack)
        m.d.comb += [
            ram_read.addr.eq(data_adr[: len(ram_read.addr)]),
            ram_write.addr.eq(data_adr[: len(ram_write.addr)]),
            ram_write.data.eq(data_wdata),
            ram_write.en.eq(Mux(data_stb & in_ram & data_we & ~ram_ack, data_sel, 0)),
            self.bus_stb.eq(data_stb & in_registers),
            self.bus_we.eq(data_we),
            self.bus_adr.eq(data_adr[:5]),
            self.bus_wdata.eq(data_wdata),
        ]

        reset = ResetSignal("usb") | self.hold_reset

        if self.core == "vexriscv-imc":
            # Instructions come from the ROM on a bus of their own, so the data
            # bus never has to reach it: constants are linked into the RAM.
            fetch_stb = Signal()
            fetch_cyc = Signal()
            fetch_adr = Signal(30)
            fetch_ack = Signal()
            data_cyc = Signal()
            data_stb_raw = Signal()
            m.d.usb += fetch_ack.eq(fetch_cyc & fetch_stb & ~fetch_ack)
            m.d.comb += [
                rom_read.addr.eq(fetch_adr[: len(rom_read.addr)]),
                data_stb.eq(data_cyc & data_stb_raw),
                data_ack.eq(ram_ack | self.bus_ack),
                data_rdata.eq(Mux(self.bus_ack, self.bus_rdata, ram_read.data)),
            ]
            del in_rom
            m.submodules.cpu = Instance(
                "VexRiscv",
                i_clk=ClockSignal("usb"),
                i_reset=reset,
                i_externalResetVector=Const(MEMORY_BASE, 32),
                i_timerInterrupt=Const(0, 1),
                i_softwareInterrupt=Const(0, 1),
                i_externalInterruptArray=Const(0, 32),
                o_iBusWishbone_CYC=fetch_cyc,
                o_iBusWishbone_STB=fetch_stb,
                i_iBusWishbone_ACK=fetch_ack,
                o_iBusWishbone_ADR=fetch_adr,
                i_iBusWishbone_DAT_MISO=rom_read.data,
                i_iBusWishbone_ERR=Const(0, 1),
                o_dBusWishbone_CYC=data_cyc,
                o_dBusWishbone_STB=data_stb_raw,
                i_dBusWishbone_ACK=data_ack,
                o_dBusWishbone_WE=data_we,
                o_dBusWishbone_ADR=data_adr,
                i_dBusWishbone_DAT_MISO=data_rdata,
                o_dBusWishbone_DAT_MOSI=data_wdata,
                o_dBusWishbone_SEL=data_sel,
                i_dBusWishbone_ERR=Const(0, 1),
            )
        else:
            # PicoRV32: one bus for instructions and data, so the ROM is on it
            # too. A read is acknowledged the cycle after it is asked for.
            valid = Signal()
            address = Signal(32)
            strobe = Signal(4)
            rom_ack = Signal()
            m.d.usb += rom_ack.eq(valid & in_rom & ~rom_ack)
            m.d.comb += [
                data_stb.eq(valid),
                data_adr.eq(address[2:]),
                data_we.eq(strobe != 0),
                data_sel.eq(strobe),
                rom_read.addr.eq(data_adr[: len(rom_read.addr)]),
                data_ack.eq(ram_ack | rom_ack | self.bus_ack),
                data_rdata.eq(
                    Mux(self.bus_ack, self.bus_rdata, Mux(rom_ack, rom_read.data, ram_read.data))
                ),
            ]
            # RV32IC with nothing optional but the two traps. They stay on
            # purpose: a core that fetches something that is not an instruction,
            # or reads a word from an odd address, stops for good instead of
            # running on, and a stopped core is one the watchdog takes the link
            # away from. Compressed instructions are not optional either: the
            # firmware is 28.8 KB with them and 39 KB without, against a 32 KB
            # ROM.
            m.submodules.cpu = Instance(
                "picorv32",
                p_ENABLE_COUNTERS=0,
                p_ENABLE_COUNTERS64=0,
                p_ENABLE_REGS_16_31=1,
                p_ENABLE_REGS_DUALPORT=1,
                p_TWO_STAGE_SHIFT=1,
                p_BARREL_SHIFTER=0,
                p_TWO_CYCLE_COMPARE=0,
                p_TWO_CYCLE_ALU=0,
                p_COMPRESSED_ISA=1,
                p_CATCH_MISALIGN=1,
                p_CATCH_ILLINSN=1,
                p_ENABLE_PCPI=0,
                p_ENABLE_MUL=0,
                p_ENABLE_FAST_MUL=0,
                p_ENABLE_DIV=0,
                p_ENABLE_IRQ=0,
                p_ENABLE_TRACE=0,
                p_REGS_INIT_ZERO=0,
                p_PROGADDR_RESET=Const(MEMORY_BASE, 32),
                p_STACKADDR=Const(0xFFFF_FFFF, 32),
                i_clk=ClockSignal("usb"),
                i_resetn=~reset,
                o_mem_valid=valid,
                i_mem_ready=data_ack,
                o_mem_addr=address,
                o_mem_wdata=data_wdata,
                o_mem_wstrb=strobe,
                i_mem_rdata=data_rdata,
                i_irq=Const(0, 32),
                i_pcpi_wr=Const(0, 1),
                i_pcpi_rd=Const(0, 32),
                i_pcpi_wait=Const(0, 1),
                i_pcpi_ready=Const(0, 1),
            )

        return m
