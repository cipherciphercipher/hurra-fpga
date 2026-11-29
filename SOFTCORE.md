# Can the controller board go? A processor inside the Cynthion instead

Today the box is two boards: the Cynthion, and an NXP MCXN947 controller board wired to it. The
controller board reads the mouse's description, runs the `km.*` console and tells the Cynthion
what to inject, over a fast serial link (SPI) between the two.

This page answers one question: can a small processor built **inside the Cynthion's own chip**
do the controller board's job, so that the Cynthion alone is the whole box? It is a study with
a working prototype, not a finished port. The prototype is on the branch `softcore-feasibility`
and changes nothing unless it is asked for: the normal build is still exactly today's design.
Every raw table and command is in [SOFTCORE-technical.md](SOFTCORE-technical.md).

## Read this first

**None of this has been run on real hardware.** No Cynthion, no mouse and no PC were involved.
The numbers come from two places:

- **Trial builds** of the chip's design, which say how full the chip would be and how fast it
  could run. They were made with the pip-installed tools, not the project's pinned toolchain.
- **A simulation** in which the real processor design runs the real firmware against the real
  injection logic, with a pretend mouse on one side and a pretend terminal on the other.

"Today" means this fork as it is. "Soft core" means the prototype.

## Update: from study to a version that builds

After the study below, the prototype was carried on into something that builds with one
command (`make softcore`, see the README). It still has never run on a board.

| Added since the study | Result |
|---|---|
| PicoRV32 is now in the repository | a fresh copy of the repo builds; the file is unchanged from its source and its checksum is recorded beside it |
| A stopped processor restarts by itself | in simulation: reports pass through untouched while it is down, and commands work again once it is back |
| A bad memory address stops the processor | it then restarts, instead of running on |
| Twelve trial builds of that version | all 12 pass, 64.4 to 71.2 MHz |
| A second console: the chip as a USB serial port itself | fits without the debug registers (97%), four trial builds at 69.1 to 73.1 MHz. Needed for the MAKCU Python client, which asks for a serial speed the debug chip's port cannot do |

**The honest part about speed.** The chip fitted on the board is a slower grade than the one
every build of this project assumes. Run against the slower grade's figures, nothing reaches
60 MHz, today's design included:

| | Faster grade's figures (what the project builds against) | Fitted grade's figures |
|---|---|---|
| Today's design | 69.3 to 73.7 MHz | 54.4 to 56.8 MHz |
| Soft core | 64.4 to 71.2 MHz | 49.5 to 53.0 MHz |
| Soft core with the USB console | 69.1 to 73.1 MHz | 49.5 to 56.5 MHz |
| Needed | 60 MHz | 60 MHz |

The project has always known this about today's design and builds against the faster figures
anyway. The soft core is about 4 MHz slower than today's design on the stricter figures, so it
has less to spare. Whether that is enough can only be found out on a board.

**The PicoRV32 options that were asked about.** The plain one is the right one:

| PicoRV32 | Chip logic used | Four trial builds (MHz) | What it buys |
|---|---|---|---|
| Plain, as built | 23,017 (95%) | 64.5 to 71.2 | - |
| With a barrel shifter | 23,149 (95%) | 67.2 to 71.2 | commands 1% faster |
| With multiply and divide | 24,264 (99.9%) | 70.5 to 74.2 | commands take 10% fewer steps, and the chip is full |
| Without short instructions | does not fit | - | the program needs more memory blocks than are free |

## The answer

**Yes. It fits and it works in simulation, with the PicoRV32 processor, as long as the SPI link
is taken out.** It does not fit beside the SPI link, and the larger VexRiscv processor is too
big to be safe.

| | Today | Soft core (PicoRV32) |
|---|---|---|
| Boards needed | Cynthion + controller board + wiring | Cynthion alone |
| Chip logic used (of 24,288 cells) | 22,178 (91%) | 23,017 (95%) |
| Chip flip-flops | 8,605 | 8,685 |
| Chip block memory (of 56) | 28 | 52 |
| Top speed of the design (needs 60 MHz), trial builds | 69.3 to 73.7 MHz | 64.4 to 71.2 MHz, all twelve pass |
| `km.move(10,0)` typed on the console reaches the PC | yes (the fork's own tests) | yes, in simulation, 0.7 ms after Enter |
| Reports pass through untouched when no controller is running | yes | yes |
| Console | USB serial port on the controller board | serial port through the Cynthion's debug chip, 115,200 baud |
| Commands a second the console carries | up to 8,000 by design (not measured here) | 886 measured; 1,775 at double the serial speed |
| Status display | yes | none |

Three things to weigh before deciding:

1. **The chip ends up nearly full**: 5% of its logic and 4 of its 56 memory blocks are left,
   and the design loses some of its speed margin (still above 60 MHz on every build tried).
2. **The console is slower**, because it goes through the debug chip's serial port.
3. **Nothing has run on a board yet.**

The soft-core column is the version that now builds (see the update above). Sections 1 to 9
are the study as it was done, with the numbers measured then.

## 1. Which processor

Four were considered. Two were built and run here.

| Processor | Size on its own (logic cells) | Speed in this design | Result |
|---|---|---|---|
| **PicoRV32** | 2,170 | 8 to 10 million instructions a second | **Fits with everything kept. Chosen.** |
| VexRiscv (the smallest of the versions that come with Cynthion's own software) | 4,170, plus 3 memory blocks | 23 million | Only fits if the debug registers are removed, and then one of four trial builds was too slow. |
| SERV (very small; it works on one bit per clock tick) | not downloaded | several times slower than PicoRV32, estimated | Not tried. It would give back most of PicoRV32's cells and slow the console much further; worth a look only if space becomes the problem. |
| Minerva | not downloaded | - | Ruled out: by its documentation it has no short instructions, so the firmware would not fit in memory (see below). |

Of the two that were built, only PicoRV32 does the job.

Why memory decides so much: the firmware is 28.8 KB when the processor supports short
("compressed") instructions and 39 KB when it does not. There is room for 32 KB. PicoRV32 and
VexRiscv support them.

| Memory | Size | Used |
|---|---|---|
| Program | 32 KB | 28.8 KB (88%) |
| Working memory | 16 KB | 11.0 KB, leaving 5.4 KB for the stack; the stack never went past 0.8 KB |

## 2. Does it fit: the trial builds

Each row is the whole design built four times from different starting points ("seeds"), the
way the project checks its own builds. A build passes at 60 MHz or more.

| Design | Logic used | Memory blocks | Speed of the four builds (MHz) | Verdict |
|---|---|---|---|---|
| Today, as a control | 22,178 (91%) | 28 | 71.9, 69.8, 73.7, 69.3 | fits (the same numbers as the fork's own report) |
| SPI link kept + PicoRV32 | 24,663 (102%) | 52 | - | **does not fit** |
| SPI link kept + VexRiscv | 26,441 (109%) | 55 | - | **does not fit** |
| SPI link removed + VexRiscv | 24,979 (103%) | 55 | - | **does not fit** |
| SPI link removed + VexRiscv, debug registers removed | 23,589 (97%) | 55 | 60.2, **58.8**, 60.1, 60.0 | fits, but one build too slow |
| **SPI link removed + PicoRV32, "direct"** | 22,944 (94%) | 52 | 66.9, 63.3, 66.3, 65.9 | **fits, all four pass** |
| **SPI link removed + PicoRV32, "buffered"** | 22,935 (94%) | 52 | 68.7, 69.9, 66.8, 68.8 | **fits, all four pass** |

**The two PicoRV32 builds.** In "direct" the processor gets each word from memory as soon as
it is read. In "buffered" it waits one extra clock tick for it, which makes the processor 18%
slower and gives the chip an easier job. Both were then built four more times, with today's
design alongside:

| Four more builds of each | Speed (MHz) | All eight builds |
|---|---|---|
| Today | 71.9, 71.6, 70.1, 73.2 | 69.3 to 73.7, average 71.4 |
| PicoRV32, "direct" | 67.3, 65.9, 66.0, 63.7 | 63.3 to 67.3, average 65.7, all pass |
| PicoRV32, "buffered" | 72.0, 69.2, 67.6, 63.0 | 63.0 to 72.0, average 68.2, all pass |

"Buffered" is faster on average, and its slowest path is never the processor: it is always in
logic that today's design has too. In "direct" the slowest path is the processor reading its
memory in seven builds of eight. But the worst build of each is about the same, so "buffered"
is not clearly safer on these numbers. It is the one this study would carry forward, because
nothing in the processor then limits the design; "direct" is a fair choice if console speed
matters more. Both are measured throughout.

**What the soft core costs in speed.** Today's design clears 60 MHz by 9 to 14 MHz on these
eight builds; with PicoRV32 the margin is 3 to 12. Part of that is the processor, and part is
simply that the chip is fuller, so the same logic ends up spread further apart.

**Taking the SPI link out is what makes room.** Counted part by part, the link, the telemetry
it carried and the debug counters that watched it come to about 3,600 cells, and the
processor, its registers and its serial port to about 3,700. The design as a whole grows by
about 760 cells.

**"Debug registers"** are the status registers a PC can read through the debug chip. The
soft-core rows above keep every one that still has something to report; the ones that
described the SPI link go with it. Removing the rest as well frees about 1,300 more cells, and
did not make the builds faster:

| Design, debug registers removed | Logic used | Speed of the four builds (MHz) |
|---|---|---|
| PicoRV32, "direct" | 21,643 (89%) | 60.4, 68.2, 64.2, 64.4 |
| PicoRV32, "buffered" | 21,574 (89%) | 61.1, 65.3, 69.5, 69.2 |

All 24 PicoRV32 builds pass. Speeds in the low 60s on one build and high 60s on the next are
normal for this design: the project's own notes call it a lottery that every change redraws.
The lowest here is 60.4 MHz.

## 3. How the processor talks to the injection logic

Between two boards, every message needed a start marker, a length, a sequence number and a
checksum, and 32 bytes went across every 125 µs whether there was news or not. Inside one chip
none of that protects against anything, so the processor reads and writes 32 small registers
instead. The injection logic itself (the part that edits reports) is unchanged.

| What | Today, over SPI | Soft core |
|---|---|---|
| A command (move, buttons, lock) | a 32-byte frame with sequence number and checksum | the same 26 bytes of content written to registers; a "taken" flag says when the next can go |
| A command arriving when the link is busy | could be dropped, and was counted | cannot be dropped |
| The mouse's descriptor | sent in 18-byte pieces and put back together | read directly, whole |
| What the mouse is reporting | a queue of report pieces, two deep, that could drop one | a counter that cannot miss a report, plus the newest report |
| "The controller is alive" | a wire from the controller board | the processor must check in at least every 32 ms |

The firmware is the controller board's own: thirteen of its source files, unchanged, built for
the new processor, plus one new file that connects them to the registers.

## 4. One command, start to finish

In the simulation a mouse is plugged in, `km.move(10,0)` is typed on the console, and the
report handed to the PC side is checked byte by byte.

| | Buffered | Direct |
|---|---|---|
| Ready for commands after the mouse is plugged in, mouse never touched | 4.75 ms | 4.0 ms |
| The 14 typed characters crossing the serial line at 115,200 baud | 1.2 ms | 1.2 ms |
| From Enter to the command reaching the injection logic | 0.53 ms | 0.45 ms |
| From Enter to the report `00 0a 00` (X = 10) being handed to the PC side | 0.66 ms | 0.54 ms |
| `km.left(1)` then `km.left(0)` typed together | press, then release, 1.0 ms apart | the same |
| Mouse moving (its own report every 1 ms) plus `km.move(5,-3)` | one report carries the move, the others are untouched | the same |

The firmware's own test devices were also plugged in, one after another, with the same result
on both builds:

| Device | Result on the simulated processor |
|---|---|
| Basic mouse, 3-byte reports | `km.move(10,0)` gives `00 0a 00` |
| Gaming mouse: report ID, 16-bit axes, wheel | gives `02 00 0a 00 00 00 00 00`: the 10 lands in the 16-bit X field |
| Mouse with 12-bit axes | gives `00 0a 00 00` |
| Gamepad, 64-byte reports | accepted as a gamepad; `km.move` is refused with `nomouse` |
| Keyboard | left alone; `km.move` is refused with `nomouse` |

The slowest single thing the firmware does is work out a device's descriptor. For a descriptor
of the largest size it accepts (2 KB) that took 14 ms on the "buffered" build and 12 ms on
"direct", inside the 32 ms the processor has before the chip decides it has stopped.

## 5. The safety property: no controller, no changes

The project's rule is that with no controller, the PC sees exactly what the mouse sends. Here
the "controller" is inside the chip, so the question is what happens when it is not running.

| Situation | Result |
|---|---|
| Processor held stopped from power-on; five reports of 1 to 64 bytes sent | all five come out identical, byte for byte; nothing typed has any effect |
| Processor stops dead while a button is being held down by a command | after 32.0 ms the chip drops its commands; reports then pass through identical |
| The same checks on the new registers alone, in the project's own test style | 8 new tests, all pass |

The 32 ms is a choice, not a limit: it is how long a stopped processor can go unnoticed.

## 6. Console speed

This is the real cost. Today the console is a USB serial port on the controller board. In the
prototype it is a plain serial line from the chip to the Cynthion's debug chip, which shows up
on the PC as a serial port on the CONTROL connector, at 115,200 baud.

`km.move(1,0)` and Enter is 13 characters, and 115,200 baud carries 11,520 characters a second:
**886 commands a second**. A mouse polled 1,000 times a second would need 1,000 to get one move
into every report.

Measured in simulation, 1,000 commands sent with no pause between them:

| Serial speed | Commands a second | Buffered: arrived | Direct: arrived |
|---|---|---|---|
| 115,200 baud (the default) | 886 | 1,000 of 1,000 | 1,000 of 1,000 |
| 230,400 baud | 1,775 | 1,000 of 1,000 | 1,000 of 1,000 |
| 460,800 baud, replies switched off | 3,550 | 648 of 1,000 | 1,000 of 1,000 |
| 460,800 baud, replies on | 3,550 | 485 of 1,000 | 748 of 1,000 |
| 921,600 baud, replies switched off | 7,101 | 237 of 1,000 | 320 of 1,000 |

So the processor keeps up with 1,775 commands a second on either build, and "direct" with
3,550 when replies are off. Whether the **debug chip** keeps up above 115,200 baud is not
known: its source code sets no upper limit, but it has small buffers and no flow control, and
that needs a board to find out.

The other way to a fast console is to make the chip a USB serial device itself, on the CONTROL
connector:

| USB serial port built into the chip | |
|---|---|
| Extra logic on its own | about 2,300 cells |
| Added to the PicoRV32 design, debug registers kept | 24,824 cells (102%): **does not fit** |
| Added to the PicoRV32 design, debug registers removed | 23,680 cells (97%): **fits**, four builds at 66.5 to 68.2 MHz, all pass |
| Catch | it costs the debug registers; the CONTROL connector is shared with the debug chip and the logic to hand it over is not written; and in the trial build it was only attached, not wired up as the console |

## 7. What is lost, and what is gained

| Lost | |
|---|---|
| Console speed | 886 commands a second at the default serial speed, against up to 8,000 by design today |
| The status display and the second processor that drew it | gone; the Cynthion has six LEDs |
| Fault log, reset-cause report, `cpu1halt` / `cpu1start` | nothing behind them any more |
| Debug registers and console at the same time | they share two pins on the board, so it is one or the other at any moment |
| Room to grow | 6% of logic, 4 memory blocks and about 4 KB of program space are left |
| Changing the firmware on its own | it is built into the chip's design, so a firmware change means a new chip image |

| Gained | |
|---|---|
| One board | no controller board, no wiring between the two |
| A whole class of faults | no SPI framing errors, no link recovery, no dropped link messages |
| A shorter path | a command reaches the injection logic about half a millisecond after Enter, with no link in between |

## 8. Measured, and only estimated

| Measured here | Only estimated or reasoned |
|---|---|
| Every size and speed figure above, with the pip-installed tools | Anything about real hardware |
| The firmware's size, for four instruction sets | SERV and Minerva, which were not downloaded |
| Every timing in sections 4 to 6, in simulation | What the debug chip's serial bridge can carry, read from its source code |
| The 8 new tests, and the project's own still passing (920 pass in all, 2 skipped as before) | Today's console speed, taken from the design (one command per 125 µs) |
| | Timing with the project's pinned toolchain, and on the slower grade of chip the board is fitted with |

On that last line: every build of this project assumes the faster grade of the chip, and its
own notes say the fitted part is the slower one. That is true of today's design as well, and
nothing here changes it.

## 9. What it would take to finish

1. **Put it on a board.** Build with the pinned toolchain, load it, open the debug chip's
   serial port, plug in a mouse and type `km.move(10,0)`.
2. **Decide the console.** Stay at 115,200 baud, try the debug chip at 230,400 or 460,800, or
   build the USB serial port and give up the debug registers for it.
3. **Restart a stopped processor.** Done since the study: see the update at the top.
4. **Decide what replaces the display**, and remove the console commands that no longer mean
   anything.
5. **Move the project's end-to-end tests** over to the new registers, and run the whole-system
   simulation with them.
6. **Repeat the project's twelve-seed timing sweep** with the pinned toolchain, and settle on
   one of the two PicoRV32 builds.
7. **Include PicoRV32 properly.** Done since the study: it is in the repository, unchanged,
   with its licence and checksum.

Details, file by file, are in [SOFTCORE-technical.md](SOFTCORE-technical.md).
