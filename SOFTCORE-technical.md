# A RISC-V core in the FPGA in place of the controller board: technical record

Branch `softcore-feasibility`, on top of `dc76e34`. 29 November 2026. The plain-language page is
[SOFTCORE.md](SOFTCORE.md); this is the record behind it.

The question: can the FRDM-MCXN947 and its SPI link be replaced by a small RISC-V core inside
the Cynthion's LFE5U-12F, so that the Cynthion alone proxies, injects and runs the `km.*`
console? A feasibility prototype with a go/no-go answer, not a port.

## Read this first

- **Nothing here was run on hardware.** Every result is place-and-route, a simulation, or a
  test run on a PC. There is no Cynthion, no mouse and no PC host behind any number below.
- **The answer is go, with PicoRV32 and without the SPI link.** RV32IC PicoRV32, the SPI side
  replaced by registers, every remaining debug register kept: 94% of the logic cells, 52 of 56
  block RAMs, and eight seeds of eight above the 60 MHz target, at 63.30 to 67.34 MHz with the
  core's memory read wired directly and 62.98 to 71.99 MHz with it registered. Neither core
  fits beside the SPI link. VexRiscv fits only without the debug registers, at 97%, and one of
  four seeds then fails timing.
- **Two PicoRV32 builds are measured throughout**: "direct read" and "registered read", which
  SOFTCORE.md calls "direct" and "buffered". The registered read is faster on average and
  takes the core off the critical path; its worst seed is no better. It is the one to carry
  forward.
- **Timing closure in the project's sense is not claimed.** Place-and-route used the pip YoWASP
  wheels (yosys 0.71.0.0.post1285, nextpnr-ecp5 0.11.1.0.post826), not the pinned OSS CAD Suite
  container, at the speed grade 8 every build of the project assumes. `build_env.py` records
  that the fitted part is grade 6 and that the design did not close there before any of this.
- **The default build is untouched.** `HURRA_CONTROLLER` is unset, or `spi`, for today's
  design, and its netlist has the hash the fork's report measured (`429946009858ce9a`, taken
  without source-location comments; re-run here as the control, with the same four
  frequencies). The prototype is `HURRA_CONTROLLER=softcore`.
- **The firmware is the MCXN947's own C**, thirteen source files compiled unmodified for
  RISC-V, with 568 lines of new glue in place of the files that touch NXP registers.
- **One file was downloaded**, with the user's agreement: `picorv32.v`. Its hash was checked
  against the repository's and every line was read before it was used. It is not committed.
- **Ten commits**, local, not pushed. Listed at the end.

## What is on the branch

| File | Lines | What it is |
|---|---|---|
| `src/hurra_cynthion/softcore_regs.py` | 181 | The register map, in one place; also renders the firmware's C header |
| `src/hurra_cynthion/softcore_plane.py` | 461 | `RegisterInjectionDataPlane`: today's engine and map store, commanded through registers; `ReportTap` |
| `src/hurra_cynthion/softcore_bus.py` | 315 | `ControllerRegisters`: the 32 registers, the console UART, the slot clock, the watchdog |
| `src/hurra_cynthion/softcore_soc.py` | 281 | `ControllerCore`: a core, its ROM and RAM, the bus glue for either core |
| `src/hurra_cynthion/softcore_top.py` | 480 | The three prototype top levels |
| `src/hurra_cynthion/gateware.py` | +22 | `HURRA_CONTROLLER` picks the top level; nothing else changes |
| `tests/test_softcore_plane.py` | 431 | 8 pysim tests of the plane and registers, with a Python bus master |
| `firmware/softcore/src/main.c` | 568 | The glue: `link.c` and `usb_console.c` restated against the registers |
| `firmware/softcore/src/start.S`, `libc.c`, `include/string.h` | 94 | Reset entry, `memcpy` and friends |
| `tools/softcore/*` | 3,007 | Build the firmware, cost the cores, place-and-route, build and run the simulation |

Top levels, selected by `HURRA_CONTROLLER`:

| Value | Class | What it is for |
|---|---|---|
| `spi` (default) | `CynthionMouseHostTop` | Today's design, unchanged |
| `softcore` | `CynthionSoftcoreTop` | The prototype: SPI link, descriptor exporter and report monitor gone; core, registers, UART in |
| `spi+softcore` | `CynthionSpiPlusSoftcoreTop` | Today's design with the core, its memory and its UART added beside it, wired to nothing: does it fit without removing anything? |
| `softcore+serial` | `CynthionSoftcorePlusSerialTop` | `softcore` plus LUNA's CDC-ACM device on `control_phy`, looped back: what would a USB console cost? |

Further knobs: `HURRA_SOFTCORE_CPU` (`vexriscv-imc` or `picorv32`), `HURRA_SOFTCORE_DEBUG`
(`full` or `none`), `HURRA_SOFTCORE_READ` (`direct` or `registered`, PicoRV32 only),
`HURRA_SOFTCORE_FIRMWARE` (directory of `rom.bin` and `ram.bin`).

The defaults are VexRiscv and the direct read, for no better reason than that VexRiscv needs
no download and the direct read was written first. The build this study would carry forward is
`HURRA_CONTROLLER=softcore HURRA_SOFTCORE_CPU=picorv32 HURRA_SOFTCORE_READ=registered`.

## The cores

Each core synthesised alone for the ECP5 (`tools/softcore/core_cost.py`), its own ports as the
top level, so nothing around it can be shared or trimmed. "Logic" is LUT4 + 2 per carry cell +
4 per distributed-RAM cell, which is how nextpnr counts `TRELLIS_COMB`.

| Core and configuration | Logic | LUT4 | Flip-flops | Block RAM | Multipliers |
|---|---|---|---|---|---|
| PicoRV32, RV32I, no traps | 1,484 | 1,136 | 437 | 0 | 0 |
| PicoRV32, RV32IC, no traps | 2,141 | 1,757 | 472 | 0 | 0 |
| **PicoRV32, RV32IC, both traps: as built** | 2,170 | 1,786 | 475 | 0 | 0 |
| PicoRV32, RV32IMC (serial multiply and divide) | 3,148 | 2,444 | 964 | 0 | 0 |
| **VexRiscv `vexriscv_imc.v`, RV32IMC, instruction cache: as built** | 4,170 | 3,528 | 1,690 | 3 | 4 |
| VexRiscv `vexriscv_cynthion.v`, RV32IMAC, both caches | 4,804 | 4,026 | 2,065 | 6 | 4 |
| the same with its JTAG debug module | 5,651 | 4,835 | 2,771 | 6 | 4 |

Why these two and not the others:

- **PicoRV32** has no pipeline and spends several cycles an instruction, which is why it is
  small. It needs the compressed-instruction option: the firmware is 28,766 bytes as RV32IC and
  39,020 as RV32IM (40,980 as RV32I), and the ROM is 32 KB. The two trap options stay on so
  that a core fetching garbage stops instead of running on; they cost 29 cells.
- **VexRiscv** as `luna-soc` 0.3.2 ships it (`vexriscv_imc.v`, the smallest of its three builds)
  is the core Cynthion's own SoC gateware is built around. It is twice PicoRV32's size plus
  three block RAMs and four multipliers.
- **SERV** was not downloaded. It is bit-serial, so an instruction takes 32 clock cycles or
  more where PicoRV32 takes about 6. It would return most of PicoRV32's cells; the measurements
  below say cells are not what is short, and console throughput already is. Estimated, not
  measured.
- **Minerva** was not downloaded. Its documentation gives RV32IM and no compressed
  instructions, which puts the firmware at 39 KB against a 32 KB ROM. Doubling the ROM would
  take about 14 more block RAMs, and 4 are free.

## Place-and-route

`tools/softcore/softcore_pnr.py` runs the commands the real build's generated script runs:
yosys once, then nextpnr once per seed with `--placer-heap-timingweight 60 --12k --package
CABGA256 --speed 8`, seeds 2, 1, 3 and 4. It differs from the fork's `pnr.py` in recording a
failing seed or a design that does not fit as a result instead of stopping on it. Numbers are
nextpnr's own. The table is printed by `tools/softcore/pnr_table.py` from each run's
`summary.json`. Logic cells are `TRELLIS_COMB` of 24,288; block RAM is `DP16KD` of 56; the
frequencies are for `clk_usb`, target 60.00 MHz.

| Run | Controller | Core | Debug registers | Memory read | Logic cells | Flip-flops | RAMW | Block RAM | Multipliers | Seed 2 | Seed 1 | Seed 3 | Seed 4 | Netlist | Tree |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| spi-baseline | spi | - | full | - | 22,178 (91%) | 8,605 | 503 | 28 | 1 | 71.94 | 69.80 | 73.68 | 69.28 | `429946009858ce9a` | `bf8ed24` |
| spi-plus-pico | spi+softcore | picorv32 | full | direct | 24,663 (102%) | 9,288 | 535 | 52 | 1 | no fit | no fit | no fit | no fit | `37b99e84b4bcfe78` | `bf8ed24` |
| spi-plus-vex | spi+softcore | vexriscv-imc | full | - | 26,441 (109%) | 10,465 | 535 | 55 | 5 | no fit | no fit | no fit | no fit | `f39c8756f8f8ff26` | `bf8ed24` |
| vex-debug | softcore | vexriscv-imc | full | - | 24,979 (103%) | 9,803 | 507 | 55 | 5 | no fit | no fit | no fit | no fit | `8ae0766bcc8b4eed` | `bf8ed24` |
| vex-nodebug | softcore | vexriscv-imc | none | - | 23,589 (97%) | 9,240 | 507 | 55 | 5 | 60.18 | 58.75 FAIL | 60.11 | 60.03 | `913405947c27b4bf` | `bf8ed24` |
| pico-debug | softcore | picorv32 | full | direct | 22,944 (94%) | 8,627 | 507 | 52 | 1 | 66.94 | 63.30 | 66.29 | 65.88 | `83967573a4619d30` | `bf8ed24` |
| pico-registered-debug | softcore | picorv32 | full | registered | 22,935 (94%) | 8,661 | 507 | 52 | 1 | 68.72 | 69.94 | 66.76 | 68.82 | `580b07d11e135639` | `bf8ed24` |
| pico-nodebug | softcore | picorv32 | none | direct | 21,643 (89%) | 8,063 | 507 | 52 | 1 | 60.35 | 68.24 | 64.20 | 64.41 | `f1cc9f284d3a3a5b` | `bf8ed24` |
| pico-registered-nodebug | softcore | picorv32 | none | registered | 21,574 (89%) | 8,097 | 507 | 52 | 1 | 61.11 | 65.28 | 69.54 | 69.21 | `723d520fae9933e6` | `bf8ed24` |
| pico-serial-debug | softcore+serial | picorv32 | full | direct | 24,824 (102%) | 9,360 | 547 | 52 | 1 | no fit | no fit | no fit | no fit | `08c78d60c2e2c21c` | `bf8ed24` |
| pico-serial-nodebug | softcore+serial | picorv32 | none | direct | 23,680 (97%) | 8,797 | 547 | 52 | 1 | 66.48 | 66.62 | 66.82 | 68.15 | `39c03ae7fc681667` | `bf8ed24` |

Reading it:

- **`spi-baseline` is the control.** Same netlist hash and the same four frequencies as the
  fork's own report (71.94, 69.80, 73.68, 69.28), from this runner. So the runner measures what
  `pnr.py` measures, and the default build is unchanged by this branch.
- **Neither core fits beside the SPI link**: 102% with PicoRV32, 109% with VexRiscv.
- **VexRiscv does not fit with the debug registers** (103%). Without them it is at 97% and
  seed 1 fails at 58.75 MHz; the other three pass by 0.03 to 0.18 MHz. An earlier revision of
  the prototype's VexRiscv build (netlist `335db07b464f7dcf`, 23,514 cells) passed all four at
  62.24 to 63.95 MHz. At 97% the result is decided by placement.
- **PicoRV32 fits with the debug registers kept**, at 94%, and passes on every seed tried with
  either read path: eight seeds each, the four above and four more below. Without the debug
  registers it is at 89% and passes on all four, no faster. Twenty-four PicoRV32 builds,
  twenty-four passes, the lowest 60.35 MHz.
- **A USB serial device on top of that** does not fit with the debug registers (102%). Without
  them it fits at 97% and passes on all four seeds (last two rows).

"Debug registers full" in a soft-core row is every JTAG register of the SPI top that still has
something to report. The ones that counted SPI frames, CRC errors and sequence faults are not
bound, because nothing is left to count; `softcore_top.py` lists what is kept.

### Four more seeds, and the slowest path

The two debug-kept PicoRV32 builds and today's design were also run on seeds 5 to 8. The
netlists are the same (the hashes match the rows above); these runs were made at `a16ef89`.

| Run | Controller | Core | Debug registers | Memory read | Logic cells | Flip-flops | RAMW | Block RAM | Multipliers | Seed 5 | Seed 6 | Seed 7 | Seed 8 | Netlist | Tree |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| spi-baseline-s5678 | spi | - | full | - | 22,178 (91%) | 8,605 | 503 | 28 | 1 | 71.86 | 71.61 | 70.13 | 73.24 | `429946009858ce9a` | `a16ef89` |
| pico-debug-s5678 | softcore | picorv32 | full | direct | 22,944 (94%) | 8,627 | 507 | 52 | 1 | 67.34 | 65.94 | 66.02 | 63.73 | `83967573a4619d30` | `a16ef89` |
| pico-registered-debug-s5678 | softcore | picorv32 | full | registered | 22,935 (94%) | 8,661 | 507 | 52 | 1 | 71.99 | 69.22 | 67.56 | 62.98 | `580b07d11e135639` | `a16ef89` |

Every routed build, with nextpnr's critical path for `clk_usb` counted by where it lies:

| Build | Seeds | Lowest | Mean | Highest | Critical path in the core |
|---|---|---|---|---|---|
| Today's design | 8 | 69.28 | 71.44 | 73.68 | none: always in `host` or `device` |
| PicoRV32, direct read | 8 | 63.30 | 65.68 | 67.34 | 7 of 8 |
| PicoRV32, registered read | 8 | 62.98 | 68.25 | 71.99 | 0 of 8 |
| PicoRV32, direct read, no debug registers | 4 | 60.35 | 64.30 | 68.24 | 4 of 4 |
| PicoRV32, registered read, no debug registers | 4 | 61.11 | 66.29 | 69.54 | 0 of 4 |
| VexRiscv, no debug registers | 4 | 58.75 | 59.77 | 60.18 | 4 of 4 (instruction-cache tag RAM to the register file) |

With PicoRV32 wired directly, a word leaves a block RAM (4.10 ns clock-to-out), passes the
ROM's four-way read multiplexer, crosses the die and runs on through PicoRV32's
compressed-instruction decoder to `mem_rdata_q` and its neighbours: about 6.5 ns of logic and
9 ns of routing. That path sets the frequency in eleven of the twelve direct-read builds.

`HURRA_SOFTCORE_READ=registered` holds the word a memory reads in a register for one cycle
before the core sees it. A memory access takes three cycles instead of two, the core retires
8.29 million instructions a second instead of 10.12 million, and the path from the block RAM
ends at that register. The core is then never on the critical path, in twelve builds. What
limits those builds is logic today's design has as well: most often
`injection_plane.map_store.active_bank` to the engine's state memory, 2.9 ns of logic and 11 to
13 ns of routing, a family `build_env.py` already describes as near-critical and
placement-bound; twice a `host` or `device` path of the kind that limits today's design.

What this says, and what it does not:

- **The soft core costs timing margin.** Over the same eight seeds today's design is at 69.3
  to 73.7 MHz and the PicoRV32 builds at 63.0 to 72.0. Part of that is the core's own path,
  with the direct read. The rest is placement: the injection plane's paths have the logic they
  had and more routing, in a design that is fuller and uses 52 of the 56 block RAMs.
- **The registered read is faster on average** (68.25 against 65.68 MHz) and removes the core
  as a limit. Its worst seed is no better (62.98 against 63.30). It is the build to carry
  forward if the injection plane is given the timing pass `build_env.py` asks for, since
  nothing in the core would then cap the result. On these numbers alone it is not safer.
- **Eight seeds are still not a distribution.** The project's own sweeps use twelve, and
  removing 1,300 cells of debug registers made the worst seed slower, not faster, on both read
  paths.

## Where the logic goes

`tools/softcore/hier_cost.py` synthesises with the hierarchy kept, so each module can be
counted. Kept hierarchy stops yosys sharing logic across modules, and the totals come out about
16% above the flattened build; read the rows as shares.

| Module | Today | Soft core, PicoRV32 |
|---|---|---|
| `spi_link` | 780 | - |
| `injection_plane.monitor` (report telemetry) | 498 | - |
| `injection_plane.descriptor_export` | 369 | - |
| `injection_plane`, its own logic (frame staging, sequence window, arbiter) | 858 | 423 |
| `injection_plane.tap` | - | 121 |
| `debug` (JTAG registers) | 3,370 | 1,890 |
| `controller` (PicoRV32 2,140, memory glue 330) | - | 2,470 |
| `registers` (the 32 registers, UART, 512-byte receive FIFO) | - | 1,069 |
| `injection_plane.engine` | 4,858 | 4,909 |
| `injection_plane.map_store` | 3,018 | 3,035 |
| Everything, hierarchy kept | 26,476 | 26,584 |
| Everything, as placed (flattened) | 22,178 | 22,944 |

Out: 780 + 498 + 369 + 435 + 1,480 = 3,562. In: 2,470 + 1,069 + 121 = 3,660. The engine and
the map store, which are the injection logic proper, are the same modules in both.

Block RAM, from the placed netlists:

| Memory | Today | Soft core |
|---|---|---|
| Map store (two entry banks, occupancy) | 23 | 23 |
| Descriptor store | 4 | 4 |
| Engine template cache | 1 | 1 |
| Program ROM, 32 KB | - | 15 (2048 x 9 each, four-way read multiplexer) |
| Data RAM, 16 KB | - | 8 (4096 x 4 each) |
| UART receive FIFO | - | 1 |
| Total of 56 | 28 | 52 |

## The register interface

`softcore_regs.py` is the single source: the gateware imports it and
`tools/softcore/build_firmware.py` renders it as `softcore_regs.h`. Thirty-two 32-bit registers
at `0x8000_0000`, one bus access each, acknowledged the cycle after (a `DESC_DATA` read, which
goes to the descriptor store's memory, takes three).

| Registers | Replaces | How |
|---|---|---|
| `CMD_PAYLOAD0..6`, `CMD_TYPE` | Command frames (types 0x81 to 0x89) | The 26 payload bytes of the wire contract, unchanged, as seven words; writing the type submits. `CTRL.cmd_pending` holds until the engine has taken it |
| `MAP_STATUS0..1` | MAP_STATUS frames (0x04) | Read; a write marks the answer read |
| `DESC_SELECT`, `DESC_INFO`, `DESC_IDENT`, `DESC_DATA` | DESCRIPTOR_FRAGMENT frames (0x02) and `DescriptorExportEngine` | The descriptor store's own export port: select a slot, read its type, length, interface and generation, then its bytes one per access |
| `EP_TABLE0..1` | `DESCRIPTOR_FRAGMENT.endpoint_number` | The host's endpoint table, read directly |
| `TAP_FILTER`, `TAP_COUNT`, `TAP_META`, `TAP_DATA0..4` | REPORT_FRAGMENT frames (0x03) and `ReportMonitor` | A count of the reports handed to the PC that match an interface and optional first byte, and the newest one's first 20 bytes |
| `CTRL` | The `mcu_ready` pin | Write `alive` at least every 256 slots (32 ms) or `link_ready` drops |
| `SLOT_COUNT` | The 125 µs slot the SPI link ran on | A free-running counter; the engine's hold clock and the firmware's timer tick |
| `UART_DATA`, `UART_STATUS`, `UART_DIVISOR` | USB CDC on the MCU | 8N1, 115,200 baud at reset, 512-byte receive FIFO |

What is gone with the frames: the start marker, the sequence number and its acceptance window,
the CRC, the two-deep report queue and the queue-full counter. A command cannot be lost to a
full queue, because the firmware waits for `cmd_pending`; a report cannot be missed, because
`TAP_COUNT` counts in the gateware.

`RegisterInjectionDataPlane` instantiates `ReportInjectionEngine` and `InjectionMapStore`
exactly as `ReportInjectionDataPlane` does. Neither module is edited.

## The firmware

Compiled unmodified from `firmware/mcxn947/src/`: `kmcmd.c`, `console.c`, `inj_session.c`,
`inj_command.c`, `inj_map_build.c`, `spi_frame.c`, `hid_item.c`, `hid_fields.c`,
`hid_mouse_layout.c`, `hid_pad_layout.c`, `fault.c`, `reset_cause.c`, and the portable half of
`link.c`. `git diff dc76e34 -- firmware/mcxn947` is empty.

New: `firmware/softcore/src/main.c`. It follows `tests/_mcu_session_bridge.c`, which restates
the same glue for a host build, function for function. One thing is not carried over: the
descriptor set and its reassembler, which exist to put 18-byte fragments back together into
four 2 KB buffers. A descriptor is now read whole, so one buffer does.

Built with zig 0.17.1 (clang and lld), `-Os`, `-target riscv32-freestanding`, by
`tools/softcore/build_firmware.py`:

| Instruction set | Program | Fits the 32 KB ROM? |
|---|---|---|
| RV32IC (PicoRV32) | 28,766 bytes | yes, 88% |
| RV32IMC (VexRiscv) | 27,678 bytes | yes, 84% |
| RV32IM | 39,020 bytes | no |
| RV32I | 40,980 bytes | no |

RAM, 16,384 bytes: 3,380 of constants, 8 initialised, 7,632 zeroed (the 2 KB descriptor buffer,
the 1 KB console transmit ring, the session), leaving 5,360 for the stack. The deepest the
stack went in any scenario was 760 bytes.

Known shortcuts in the glue, none of which the measurements depend on: the banner and `help`
still say MCXN947; `cpu1halt`, `cpu1start` and fault injection have nothing behind them; there
is no console command for the baud rate (it is a build constant); the firmware still builds a
whole SPI frame for each command and the glue discards the framing, which is 638 of roughly
7,000 instructions a command.

## The simulation

Amaranth's simulator cannot run a Verilog core, so the simulated system is translated to C++
by yosys' CXXRTL backend and compiled with zig's clang into a DLL that Python drives
(`tools/softcore/build_sim.py`, `sim_harness.cc`, `run_e2e.py`).

What is real: the core's Verilog, its ROM and RAM loaded with the firmware image, the register
block, the injection plane with its engine and map store, the descriptor store, the report
relay and the opportunity tracker. What is testbench: USB on both sides. The mouse is a model
that enumerates with a given report descriptor, is polled every 1 ms, and answers with a report
or a NAK; the PC is whatever reaches the relay; the console is a UART model at a given baud
rate. That is the cut the project's own end-to-end tests make (`tests/_cadence_bench.py`).

Two problems with CXXRTL had to be solved, and both would bite anyone repeating this:

1. **Memory.** Flattened, the model made clang use more than 28 GB. The cause was the map
   store's CRC-32 step, which reaches yosys as 3^8 copies of one expression. `proc; opt_expr;
   opt_merge; opt_clean` before `write_cxxrtl -noflatten` brings the model from 5.6 MB of C++
   to between 1.2 and 1.7 MB, compiled in ten seconds. The build runs under a 12 GB job limit
   regardless.
2. **A wrong translation.** CXXRTL (yosys 0.71) mistranslates a `$shift` cell whose `A` input
   is signed, which is how Amaranth writes a bit-select of a signed value: bit `n` comes out
   right only for `n` = 0. The engine's field insertion does exactly that, so only the lowest
   bit of an injected value reached the report and a move of 10 arrived as 0. Amaranth's
   simulator and synthesis are both right. `tools/softcore/cxxrtl_fix.py` rewrites those cells
   to `$sshr`, which is the same function when the shift amount is unsigned;
   `test_cxxrtl_fix.py` reproduces the fault and the fix.

Times are clock cycles of the 60 MHz domain. Instruction counts are the core's own retirement
signal, counted every cycle.

## Simulation results

`python tools/softcore/run_e2e.py --core <core> [--read registered]`. A scenario that does not
behave as described raises, so every row below is a check that held.

### One command, end to end

A 1000 Hz boot mouse, lying still, is plugged in. Nothing touches it.

| | PicoRV32, direct | PicoRV32, registered | VexRiscv |
|---|---|---|---|
| Descriptor first read | 1,142 µs | 1,423 µs | 314 µs |
| Map upload, begin to commit | 3,392 to 3,842 µs | 4,100 to 4,628 µs | 922 to 1,051 µs |
| Map committed, no report seen from the mouse | 4.0 ms | 4.75 ms | 1.25 ms |
| `km.move(10,0)\r` on the wire at 115,200 baud | 1,215.7 µs | 1,215.7 µs | 1,215.7 µs |
| Enter to `CMD_TYPE` written | 450.7 µs | 533.6 µs | 163.4 µs |
| Enter to report `000a00` at the relay | 535.2 µs | 660.2 µs | 285.2 µs |
| Enter to the end of the reply `km.move(10,0)\r\n>>> ` | 2,278 µs | 2,401 µs | 1,764 µs |
| `km.left(1)\rkm.left(0)\r` typed in one go | `010000`, `000000`, 1.0 ms apart | the same | the same |
| Mouse reporting `000002` every 1 ms, then `km.move(5,-3)` | one report `0005ff`, the rest untouched, nothing synthesised | the same | the same |

The RELATIVE payload the firmware wrote is the wire contract's, byte for byte:
`0100010001000000000100010a00...`.

### Every fixture descriptor

`firmware/mcxn947/test/hid_fixtures.h`, each plugged in in turn. The expected report was worked
out by hand from the layout that file documents, not from the code under test.

| Fixture | Bytes | Map committed (direct / registered / VexRiscv) | `km.move(10,0)` |
|---|---|---|---|
| Boot mouse | 50 | 4.00 / 4.75 / 1.25 ms | `000a00` |
| Report ID 2, 16-bit axes, wheel, AC Pan | 75 | 5.00 / 5.75 / 1.50 ms | `02000a0000000000` |
| 12-bit axes across byte boundaries | 46 | 4.00 / 4.75 / 1.25 ms | `000a0000` |
| DS4-shaped gamepad, report ID 1, 64 bytes | 105 | 7.75 / 9.00 / 2.25 ms | no report; `km.move(!nomouse)` |
| Boot keyboard | 63 | none | no report; `km.move(!nomouse)` |

### The longest step, against the watchdog

Judging a descriptor (both layout compilers, then building the map) happens in one pass of the
loop, and nothing else runs meanwhile: not the console, and not the write of `CTRL.alive`. The
longest stretch without a loop pass, sampled every 25 µs, for descriptors up to the 2,048 bytes
the firmware accepts. The long ones are a fixture followed by vendor-defined reports, inside
the walker's limit of 16 input report IDs.

| Descriptor | Bytes | PicoRV32, direct | PicoRV32, registered |
|---|---|---|---|
| Boot keyboard | 63 | 1.83 ms | 2.25 ms |
| Boot mouse | 50 | 2.65 ms | 3.13 ms |
| Report-ID mouse | 75 | 3.55 ms | 4.15 ms |
| Gamepad | 105 | 5.98 ms | 7.03 ms |
| Report-ID mouse + vendor reports | 512 | 6.48 ms | 7.65 ms |
| Report-ID mouse + vendor reports | 1,018 | 8.38 ms | 9.90 ms |
| Gamepad + vendor feature reports | 496 | 8.90 ms | 10.50 ms |
| Report-ID mouse + vendor reports | 2,030 | 12.15 ms | 14.40 ms |
| Watchdog | | 32 ms | 32 ms |

The mice still took `km.move(10,0)` in the right field afterwards. The margin is 2.2 times on
the slower build for this shape of descriptor. A descriptor with more input fields per byte
would take longer, and this was not searched for a worst case.

### What the core does with its time

| | PicoRV32, direct | PicoRV32, registered | VexRiscv |
|---|---|---|---|
| Instructions a second | 10,115,500 | 8,285,600 | 23,435,500 |
| Clock cycles an instruction | 5.93 | 7.24 | 2.56 |
| Loop passes a second, idle | 67,000 | 54,200 | 162,400 |
| Instructions a pass, idle | 151 | 153 | 144 |
| One `km.move(1,0)` typed at 115,200 baud, replies on | 7,133 instructions, 705 µs | 6,923, 835 µs | 7,942, 339 µs |
| The same, replies off | 5,946, 588 µs | 5,832, 704 µs | 6,481, 277 µs |

The cost of one command is what was left after subtracting the idle loop's own passes. It is
the cost of a command typed a character at a time. In a stream the console takes up to 16
characters a pass and a command costs less than half of that, which is why the sustained rates
below are higher than these figures suggest.

## The passthrough property

With `link_ready` low the plane has no map and hands every report on unchanged. `link_ready`
was a pin the MCU drove; it is now the watchdog: zero at reset, set for 256 slots by each write
of `CTRL.alive`, and anded into the same `invalidate` term as before.

| Check | Where | Result |
|---|---|---|
| No controller ever writes; reports of several lengths | `test_softcore_plane.py`, pysim | byte for byte |
| A command from a controller that never said alive | the same | changes nothing |
| Watchdog runs out mid-session | the same | back to passthrough |
| Core held in reset from power-on; five reports of 1 to 64 bytes; a command typed at it | `run_e2e.py passthrough`, both cores | identical out, `link_ready` 0, no instruction retired |
| Core stopped with `km.left(1)` held | `run_e2e.py watchdog`, both cores | `link_ready` falls after 32.0 ms, the map goes with it, five reports then pass identical |

What this does not cover: a core that keeps writing `CTRL.alive` while doing the wrong thing.
That is the same exposure as an MCU that keeps `mcu_ready` high, and the write is in exactly
one place, the top of the main loop. And a stopped core stays stopped: nothing here resets it.

## Console speed

### The line

8N1 at 115,200 baud is 11,520 bytes a second. `km.move(1,0)\r` is 13 bytes: **886 commands a
second**, 1.13 ms each. The divisor is a register, so the gateware side of any other rate is
already there; the firmware has no command for it and the simulator patches a build constant.

### What the core sustains

1,000 `km.move(1,0)` with nothing in between (`run_e2e.py sustained`). A move adds to the
firmware's budget, so every count must reach the PC side whatever the rate; "delivered" is the
sum of X in the reports that came out.

| Baud | Offered per second | Direct, replies off | Direct, replies on | Registered, replies off | Registered, replies on |
|---|---|---|---|---|---|
| 115,200 | 886 | 1,000 | 1,000 | 1,000 | 1,000 |
| 230,400 | 1,775 | 1,000 | 1,000 | 1,000 | 1,000 |
| 460,800 | 3,550 | 1,000 | 748 | 648 | 485 |
| 921,600 | 7,101 | 320 | 272 | 237 | 181 |

Where counts are missing the cause is the 512-byte receive FIFO overflowing while the core is
busy, which corrupts lines. With replies on there is a second, harmless loss at every rate: a
reply is 18 bytes for a 13-byte command and leaves at the same baud rate, so in an unbroken
stream the 1 KB transmit ring fills and reply text is dropped (the console counts it in
`txdrop`); the commands themselves still arrive. A burst of 200 (`run_e2e.py throughput`) gets
through at rates the core cannot sustain, because the FIFO absorbs it: 200 of 200 at 460,800
baud on both PicoRV32 builds with replies off.

VexRiscv for comparison, bursts of 200: all delivered up to 1 Mbaud (7,692 a second), 108 of
200 at 3 Mbaud.

### The bridge, from its source

The UART goes to the board's debug controller (Apollo), which presents it to the PC as a USB
serial port on CONTROL. Nothing below was measured; it is what Apollo's public firmware source
says, read for this study.

- The bridge starts at 115,200 baud and follows the rate the PC's serial port asks for. There
  is no range check on it.
- The UART is clocked with 16 times oversampling, which puts the arithmetic ceiling near
  3 Mbaud at its 48 MHz clock. That is a division, not a tested rate.
- Received bytes are forwarded to USB one at a time; buffers are 64 bytes; there is no flow
  control in either direction.
- Its USB side is Full Speed, so the PC sees data in 1 ms frames where the MCU's High Speed
  console has 125 µs microframes.
- The UART's two pins are the board's JTAG TDI and TMS (`cynthion_r1_4.py`: "the
  microcontroller can use either function but not both simultaneously"). Reading the JTAG
  debug registers takes the console away while it happens. The prototype drives TX only while
  a byte is going out.

So: 886 commands a second is sound at the default rate, since it is the rate the bridge starts
at. Each doubling of the baud rate is a thing to try on a board, with the 64-byte buffers and
the missing flow control as the likely limit, and the core's own limit is in the table above.

### A USB serial device on `control_phy` instead

LUNA's `USBSerialDevice`, alone on `control_phy` in the 60 MHz domain
(`tools/softcore/usb_serial_cost.py`): 2,303 logic cells (1,863 LUT4, 800 flip-flops, 40
distributed-RAM cells), no block RAM. In the full design (`softcore+serial`, the device looped
back and the UART console still present):

| PicoRV32, direct read, plus `USBSerialDevice` | Logic cells | Block RAM | Seeds 2, 1, 3, 4 |
|---|---|---|---|
| Debug registers kept | 24,824 (102%) | 52 | does not fit |
| Debug registers removed | 23,680 (97%) | 52 | 66.48, 66.62, 66.82, 68.15: all pass |

So a USB console on the FPGA itself is affordable at the price of the JTAG debug registers. At
97% the caution about VexRiscv applies here too: four passing seeds at that fill are a good
sign and not a margin.

Beyond cells: `control_phy` is shared with Apollo (`apollo_port_sharing = {'control_phy':
'advertising'}` in the platform file), so the gateware would have to ask for the port and
Apollo would lose it while it does. That hand-over is not in the prototype. Neither is the
wiring of the device to the registers in the UART's place.

## What is lost, and what is only estimated

Lost against the MCU:

- **Console throughput**: 886 commands a second at the default rate. Today's limit is one
  command per 125 µs slot, 8,000 a second, by design; that figure was not measured here.
- **The display and CPU1.** `display.c`, `display_panel.c`, `text_grid.c`, `glyphs.c`,
  `main_core1.c` and the shared window have no counterpart. The six LEDs remain.
- **`fault`, reset cause, `cpu1halt`, `cpu1start`.** Compiled in so the console links; nothing
  behind them.
- **JTAG registers and console together**, as above. The registers that described the SPI
  link are gone with it.
- **Headroom.** About 1,350 logic cells, 4 block RAMs, 4,002 bytes of ROM.
- **Separate firmware updates.** The image is block-RAM initial content, so new firmware is a
  new bitstream. `ecpbram` can replace memory contents in a placed design without
  place-and-route; not tried.

Gained: one board; no SPI framing, recovery, retirement or fault classification
(`link_recovery.c`, `link_retire.c`, `link_fault_classify.c`, `link_snapshot.c`,
`hid_descriptor_reassembly.c`, `hid_descriptor_set.c` are not needed); no dropped commands or
report fragments.

Only estimated or reasoned, not measured: everything about hardware; Apollo's bridge above
115,200 baud and its latency; SERV and Minerva; today's console throughput; timing with the
pinned toolchain, with more than eight seeds, and at speed grade 6; whether a larger ROM would
route.

## What it would take to finish

1. Bring-up on a board: pinned toolchain, bitstream, the bridge's serial port, a mouse.
2. Reset the core when the watchdog runs out, so a stopped core restarts. A few cells.
3. A console decision: the bridge at a higher rate, or `USBSerialDevice` with the Apollo
   hand-over and without the debug registers.
4. Full address decode and a bus error. Two address bits are decoded today and the memories
   repeat through the address space.
5. Port or drop the display, the fault log and the reset cause; fix the banner and `help`.
6. Stop building SPI frames in the firmware. This touches `inj_session.c` and its callers,
   which the prototype deliberately did not.
7. Move `tests/test_mcu_session_e2e.py` and its relatives to the register plane, and put the
   CXXRTL simulation where the test suite can run it.
8. The project's twelve-seed sweep with the pinned toolchain, on the read path chosen.
9. Vendor `picorv32.v` (ISC licence) or fetch it by pinned hash at build time.
10. Decide whether the SPI top level and the MCU firmware stay as an alternative or go.

## The download

`picorv32.v`, from the YosysHQ repository at commit
`ef203c2b0a3fb793280f5114941416c425c5b461`, kept under `out/softcore/cores/picorv32/` (ignored
by git, not committed).

| | |
|---|---|
| Size | 94,657 bytes, 3,049 lines |
| git blob SHA-1 | `cc45fa998f1857b06a856ea59b931f6c37e06b34`, equal to the value GitHub's API gives for that commit's tree |
| SHA-256 | `0836050971b3c6cdd28ac3b1e5719a67fb645161912bef1e472e63995ceb0622` |
| Licence | ISC |
| Read | every line, before it was first given to a tool |

It is eight Verilog modules (`picorv32`, `picorv32_regs`, three PCPI multiply and divide
modules, two AXI wrappers and a Wishbone wrapper). It includes no other file and has no file
or system access. `$display` and `$time` appear only under the `DEBUG` and `DEBUGASM` macros,
`$anyseq` and `$initstate` only under the formal-verification ones; none is defined here. Only
`picorv32` and `picorv32_regs` are instantiated.

VexRiscv needed no download: `vexriscv_imc.v` is in the installed `luna-soc` 0.3.2 wheel and
its SHA-256 matches the wheel's own RECORD. SERV was looked up (tag 1.4.0) and not downloaded.

## Verification

The fork's verification script, run on this worktree at `bf8ed24`. Later commits change a
docstring in the gateware, tools and these two documents.

| Step | Result |
|---|---|
| `make lint` | PASS |
| `make rtlil` | PASS (it builds the default design) |
| `make -C firmware/mcxn947 test` | as before: 31 of 31 compile, 7 run, 7 pass |
| `make firmware-test` (ch32h417) | 5 of 5 pass |
| `make test` (pytest) | 920 passed, 2 skipped: the fork's 912 and the 8 new ones |
| `make -C firmware/mcxn947 check`, `make verify`, `make container` | NOT RUN, as before (no `arm-none-eabi-gcc`, no `riscv-none-elf-gcc`, no Docker) |

The whole-system simulation is not part of `make test`: it needs the CXXRTL build and, for
PicoRV32, the downloaded file.

## To reproduce

From the repository root, with the project's Python environment:

```
python tools/softcore/build_firmware.py
python tools/softcore/core_cost.py
python tools/softcore/softcore_pnr.py pico-debug --controller softcore --cpu picorv32
python tools/softcore/softcore_pnr.py pico-registered-debug --controller softcore --cpu picorv32 --read registered
python tools/softcore/softcore_pnr.py spi-plus-pico --controller spi+softcore --cpu picorv32
python tools/softcore/softcore_pnr.py spi-baseline --controller spi
python tools/softcore/softcore_pnr.py pico-registered-debug-s5678 --controller softcore --cpu picorv32 --read registered --seeds 5 6 7 8
python tools/softcore/pnr_table.py
python tools/softcore/pnr_table.py pico-registered-debug-s5678 --seeds 5 6 7 8
python tools/softcore/build_sim.py --core picorv32
python tools/softcore/run_e2e.py --core picorv32
python tools/softcore/hier_cost.py softcore
python tools/softcore/usb_serial_cost.py
```

A place-and-route run is about eight minutes with its four seeds side by side; a simulator
build is under a minute; the six short scenarios take about five minutes between them,
`throughput` ten and `sustained` twenty. Everything goes under `out/softcore/`. PicoRV32 runs need `picorv32.v` at the path
above.

## Commits

Local, on `softcore-feasibility`, not pushed. Oldest first.

| Commit | What |
|---|---|
| `c819b14` | Registers in place of the SPI link, for a controller inside the FPGA |
| `2536f55` | A RISC-V core as the controller: HURRA_CONTROLLER picks the top level |
| `1f6aef8` | Controller firmware for the in-FPGA core |
| `e4c6f2d` | Tools for the soft-core study |
| `85c8734` | PicoRV32: an optional register on the memory read path; a USB serial cost variant |
| `bf8ed24` | Soft-core tools: the read-path option, and the built configuration in the core table |
| `6da51c1` | Soft-core tools: three more scenarios and the place-and-route table; correct the ROM's description |
| `a16ef89` | run_e2e.py: run at below-normal priority, as the other tools do |
| the last two | `pnr_table.py` takes the seed columns to print; then these two documents |

The eleven place-and-route runs of the main table were made at `bf8ed24` and the three
extra-seed runs at `a16ef89`, with the same netlist hashes. `6da51c1` changes a comment in
`softcore_soc.py` and no logic: re-elaborated after it, `pico-registered-debug` has the same
netlist hash, `580b07d11e135639`. The simulation figures were reproduced with the tools as
committed.

## Addendum: after the study

Commits `c9cf985` and `ae5908e`, then the Makefile, README and this addendum. Nothing was run
on hardware.

- **`c9cf985`**: `picorv32.v` is in the repository byte for byte (`src/hurra_cynthion/verilog/`,
  provenance beside it; `git ls-files -s` shows the upstream blob hash). A core silent for 512
  slots (64 ms) is reset, and again every 64 ms until it writes `CTRL.alive`. Addresses are
  decoded in full, and one that is nobody's is never acknowledged, which stops the core and so
  restarts it. `run_e2e.py restart` zeroes the ROM under a running core with a button held:
  link dropped after 32 ms, reports byte-identical through 160 ms of failed restarts, map back
  37 ms after the ROM is restored, `km.move(10,0)` gives `000a00`.
- **`ae5908e`**: `HURRA_SOFTCORE_CONSOLE=usb`, a CDC-ACM console on `control_phy`
  (`softcore_console.py`): Full Speed, 64-byte packets, a packet closed when the controller
  pauses, receive flow-controlled, Apollo's advertiser for the port. Needs
  `HURRA_SOFTCORE_DEBUG=none`. Simulated: the bytes-to-packets part and the registers
  (`tests/test_softcore_console.py`, 9 tests). Not simulated: LUNA's USB device and the
  hand-over to the debug chip. With the UART console the netlist is unchanged.
- **`make softcore`** builds the firmware (zig) and then the bitstream with PicoRV32 and the
  registered read. The recipe was not run through `make` here (there is none on this machine);
  its two commands were.

Place-and-route at `c9cf985`, PicoRV32, registered read, grade 8 unless noted, seeds 2/1/3/4:

| Build | Logic cells | fmax (MHz) |
|---|---|---|
| UART console, debug registers kept, twelve seeds 1 to 12 | 23,017 (95%) | 66.13, 66.23, 64.48, 71.19, 64.82, 66.18, 68.54, 64.35, 67.49, 66.08, 66.40, 69.00: 12 of 12 pass |
| with a barrel shifter | 23,149 | 67.19, 71.18, 71.09, 68.89 |
| with serial multiply and divide (RV32IMC firmware) | 24,264 (99.9%) | 71.59, 71.54, 70.49, 74.17 |
| USB console, no debug registers | 23,520 (97%) | 73.11, 69.10, 70.31, 72.25 |
| **Speed grade 6**: today's design | 22,178 | 56.80, 54.36, 56.31, 54.91: all FAIL |
| **Speed grade 6**: UART console, debug registers kept | 23,017 | 50.40, 49.45, 52.95, 52.34: all FAIL |
| **Speed grade 6**: USB console, no debug registers | 23,520 | 56.45, 51.77, 49.50, 55.90: all FAIL |

The grade 6 and option runs were made from an exported copy of `c9cf985` with the runner
given a `--speed` override; the schematic in the cynthion-hardware repository names the part
`LFE5U-12F-6BG256C`. At grade 6 the soft core's critical paths are in `device`, `host` and the
injection plane with 13 to 15 ns of routing, not in the core.

Simulated at `c9cf985` (registered read): 8.34 M instructions a second; one `km.move(1,0)`
costs 6,894 instructions as built, 6,889 with the barrel shifter, 6,224 with multiply and
divide, 6,282 with the DSP multiplier (that variant was simulated and not placed). RV32I and
RV32IM without compressed instructions were not built: the program is 39 to 41 KB, which is
18 to 22 block RAMs instead of 15, and 28 are free for ROM, RAM and FIFO together.

Known and not fixed: the firmware's constants (`.rodata`, 3,380 bytes) are in RAM and
writable, so a crash that overwrote them leaves them wrong after a restart, until the FPGA is
reloaded. The JTAG debug registers and the UART console share two wires on the board. The
board's debug chip takes the CONTROL connector back on the PROGRAM button (Cynthion docs),
which is the only way back to `apollo` from the USB-console build. Verification since
`bf8ed24`: lint and the 17 soft-core tests; the full suite was not re-run.
