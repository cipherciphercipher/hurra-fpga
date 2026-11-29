"""A RISC-V core with its program and data memory, for the in-FPGA controller.

The core is a Verilog module instantiated as a black box; this file is the
memory and the bus around it. Which core is a parameter, because the point of
the prototype is to compare them:

``vexriscv-imc``
    VexRiscv, RV32IMC with an instruction cache, exactly as the installed
    ``luna-soc`` package ships it (it is the core Cynthion's own SoC gateware
    uses). Five-stage pipeline, separate instruction and data buses.
``picorv32``
    PicoRV32, RV32IC, one bus, several cycles an instruction. Its source is
    is the file in ``verilog/`` beside this one (ISC licence, see
    ``verilog/PROVENANCE.md``). ``picorv32-barrel``, ``-m`` and ``-fastm`` add options.

Memory is two block-RAM arrays the bitstream initialises:

* a program ROM at ``softcore_regs.MEMORY_BASE``, 32 KB. yosys builds it from
  fifteen block RAMs, 2048 words of 9 bits each, with a four-way multiplexer
  on what they read;
* a data RAM at ``RAM_BASE``, 16 KB, holding constants, variables and the
  stack: eight block RAMs of 4096 words of 4 bits.

That is 23 of the device's 56 block RAMs, where the design had 28 in use
already.

Registers (``softcore_bus.py``) are at ``softcore_regs.PERIPHERAL_BASE``.
Addresses are decoded in full. One that belongs to none of the three is never
answered, which stops the core; the registers' watchdog then resets it.
"""

from __future__ import annotations

from importlib import util
from pathlib import Path

from amaranth import ClockSignal, Const, Elaboratable, Instance, Module, Mux, ResetSignal, Signal
from amaranth.lib.memory import Memory

from .softcore_regs import MEMORY_BASE, PERIPHERAL_BASE

__all__ = [
    "CORES",
    "PICORV32_OPTIONS",
    "RAM_BASE",
    "RAM_BYTES",
    "ROM_BYTES",
    "ControllerCore",
    "core_source",
]

ROM_BYTES = 32 * 1024
RAM_BASE = 0x1000_0000
RAM_BYTES = 16 * 1024

REPO = Path(__file__).resolve().parents[2]

#: core -> the instruction set its firmware is built for.
CORES = {
    "vexriscv-imc": "rv32imc",
    "picorv32": "rv32ic",
    "picorv32-barrel": "rv32ic",
    "picorv32-m": "rv32imc",
    "picorv32-fastm": "rv32imc",
}

#: What each PicoRV32 variant turns on beyond RV32IC with both traps:
#: (barrel shifter, serial multiplier, multiplier in DSP blocks, divider).
PICORV32_OPTIONS = {
    "picorv32": (0, 0, 0, 0),
    "picorv32-barrel": (1, 0, 0, 0),
    "picorv32-m": (0, 1, 0, 1),
    "picorv32-fastm": (0, 0, 1, 1),
}


def core_source(core: str) -> tuple[str, str]:
    """(file name, Verilog text) of a core, from files already on this machine."""
    if core == "vexriscv-imc":
        spec = util.find_spec("luna_soc")
        if spec is None or spec.origin is None:
            raise SystemExit("error: the vexriscv-imc core needs the luna-soc package")
        path = Path(spec.origin).parent / "gateware/cpu/verilog/vexriscv/vexriscv_imc.v"
    elif core in PICORV32_OPTIONS:
        path = Path(__file__).parent / "verilog" / "picorv32.v"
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
    """One core, its ROM and RAM, and a master port onto the register bus.

    ``registered_read`` applies to PicoRV32 only. Wired directly (the
    default), a word read from a block RAM runs straight into the core's
    instruction decoder: 4.1 ns out of the block RAM, the ROM's multiplexer, a
    route across the die, then the decoder. With ``registered_read`` the word
    is held in a register for a cycle first: three clock cycles per memory
    access instead of two, and a path that starts beside the core.
    """

    def __init__(self, *, core: str, rom: bytes, ram: bytes, registered_read: bool = False) -> None:
        if core not in CORES:
            raise SystemExit(f"error: unknown core {core!r}; expected one of {', '.join(CORES)}")
        self.core = core
        self.registered_read = registered_read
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

        m.submodules.rom = rom = Memory(shape=32, depth=ROM_BYTES // 4, init=self._rom)
        m.submodules.ram = ram = Memory(shape=32, depth=RAM_BYTES // 4, init=self._ram)
        rom_read = rom.read_port(domain="usb")
        ram_read = ram.read_port(domain="usb")
        ram_write = ram.write_port(domain="usb", granularity=8)

        # The data side, common to both cores: a word address, byte selects
        # and write data, decoded into the RAM, the registers or (PicoRV32
        # only) the ROM.
        data_we = Signal()
        data_adr = Signal(30)
        data_sel = Signal(4)
        data_wdata = Signal(32)
        # Decoded in full. An address that is nobody's is never answered: the
        # core waits on it for good, stops saying it is alive, and is reset.
        in_registers = data_adr[5:] == (PERIPHERAL_BASE >> 7)
        in_ram = data_adr[12:] == (RAM_BASE >> 14)
        in_rom = data_adr[13:] == (MEMORY_BASE >> 15)
        ram_store = Signal()  # write the RAM this cycle
        m.d.comb += [
            ram_read.addr.eq(data_adr[: len(ram_read.addr)]),
            ram_write.addr.eq(data_adr[: len(ram_write.addr)]),
            ram_write.data.eq(data_wdata),
            ram_write.en.eq(Mux(ram_store, data_sel, 0)),
            self.bus_we.eq(data_we),
            self.bus_adr.eq(data_adr[:5]),
            self.bus_wdata.eq(data_wdata),
        ]

        reset = ResetSignal("usb") | self.hold_reset

        if self.core == "vexriscv-imc":
            # Instructions come from the ROM on a bus of their own, so the data
            # bus never has to reach it: constants are linked into the RAM.
            # Each side answers the cycle after it is asked.
            fetch_stb = Signal()
            fetch_cyc = Signal()
            fetch_adr = Signal(30)
            fetch_ack = Signal()
            data_cyc = Signal()
            data_stb = Signal()
            ram_ack = Signal()
            data_access = data_cyc & data_stb
            m.d.usb += [
                fetch_ack.eq(fetch_cyc & fetch_stb & ~fetch_ack),
                ram_ack.eq(data_access & in_ram & ~ram_ack),
            ]
            m.d.comb += [
                rom_read.addr.eq(fetch_adr[: len(rom_read.addr)]),
                ram_store.eq(data_access & in_ram & data_we & ~ram_ack),
                self.bus_stb.eq(data_access & in_registers),
            ]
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
                o_dBusWishbone_STB=data_stb,
                i_dBusWishbone_ACK=ram_ack | self.bus_ack,
                o_dBusWishbone_WE=data_we,
                o_dBusWishbone_ADR=data_adr,
                i_dBusWishbone_DAT_MISO=Mux(self.bus_ack, self.bus_rdata, ram_read.data),
                o_dBusWishbone_DAT_MOSI=data_wdata,
                o_dBusWishbone_SEL=data_sel,
                i_dBusWishbone_ERR=Const(0, 1),
            )
            return m

        # PicoRV32: one bus for instructions and data, so the ROM is on it
        # too. The core holds ``valid`` and its address until ``ready``.
        valid = Signal()
        address = Signal(32)
        strobe = Signal(4)
        ready = Signal()
        read_data = Signal(32)
        memory_data = Mux(in_rom, rom_read.data, ram_read.data)
        m.d.comb += [
            data_adr.eq(address[2:]),
            data_we.eq(strobe != 0),
            data_sel.eq(strobe),
            rom_read.addr.eq(data_adr[: len(rom_read.addr)]),
        ]
        if self.registered_read:
            # Idle: the memories are addressed (and the RAM written) as soon
            # as the core asks. Memory: their word is out, and is latched.
            # Done: the core is given the latched word and lets go.
            idle = Signal(init=1)
            fetching = Signal()
            m.d.comb += [
                ram_store.eq(valid & idle & in_ram & data_we),
                self.bus_stb.eq(valid & idle & in_registers),
            ]
            m.d.usb += ready.eq(0)
            with m.If(ready):
                m.d.usb += idle.eq(1)
            with m.Elif(fetching):
                m.d.usb += [fetching.eq(0), read_data.eq(memory_data), ready.eq(1)]
            with m.Elif(valid & idle & (in_rom | in_ram)):
                m.d.usb += [idle.eq(0), fetching.eq(1)]
            with m.Elif(valid & idle & self.bus_ack):
                m.d.usb += [idle.eq(0), read_data.eq(self.bus_rdata), ready.eq(1)]
        else:
            # The memories answer the cycle after they are asked, their word
            # going to the core as it comes.
            memory_ack = Signal()
            m.d.usb += memory_ack.eq(valid & (in_rom | in_ram) & ~memory_ack)
            m.d.comb += [
                ram_store.eq(valid & in_ram & data_we & ~memory_ack),
                self.bus_stb.eq(valid & in_registers),
                ready.eq(memory_ack | self.bus_ack),
                read_data.eq(Mux(self.bus_ack, self.bus_rdata, memory_data)),
            ]

        # RV32IC with nothing optional but the two traps. They stay on
        # purpose: a core that fetches something that is not an instruction,
        # or reads a word from an odd address, stops for good instead of
        # running on, and a stopped core is one the watchdog takes the link
        # away from. Compressed instructions are not optional either: the
        # firmware is 28.8 KB with them and 39 KB without, against a 32 KB ROM.
        barrel, mul, fast_mul, div = PICORV32_OPTIONS[self.core]
        m.submodules.cpu = Instance(
            "picorv32",
            p_ENABLE_COUNTERS=0,
            p_ENABLE_COUNTERS64=0,
            p_ENABLE_REGS_16_31=1,
            p_ENABLE_REGS_DUALPORT=1,
            p_TWO_STAGE_SHIFT=1 - barrel,
            p_BARREL_SHIFTER=barrel,
            p_TWO_CYCLE_COMPARE=0,
            p_TWO_CYCLE_ALU=0,
            p_COMPRESSED_ISA=1,
            p_CATCH_MISALIGN=1,
            p_CATCH_ILLINSN=1,
            p_ENABLE_PCPI=0,
            p_ENABLE_MUL=mul,
            p_ENABLE_FAST_MUL=fast_mul,
            p_ENABLE_DIV=div,
            p_ENABLE_IRQ=0,
            p_ENABLE_TRACE=0,
            p_REGS_INIT_ZERO=0,
            p_PROGADDR_RESET=Const(MEMORY_BASE, 32),
            p_STACKADDR=Const(0xFFFF_FFFF, 32),
            i_clk=ClockSignal("usb"),
            i_resetn=~reset,
            o_mem_valid=valid,
            i_mem_ready=ready,
            o_mem_addr=address,
            o_mem_wdata=data_wdata,
            o_mem_wstrb=strobe,
            i_mem_rdata=read_data,
            i_irq=Const(0, 32),
            i_pcpi_wr=Const(0, 1),
            i_pcpi_rd=Const(0, 32),
            i_pcpi_wait=Const(0, 1),
            i_pcpi_ready=Const(0, 1),
        )
        return m
