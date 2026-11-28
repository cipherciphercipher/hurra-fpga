# What this fork changes

This fork is 23 commits on top of the original hurra-cynthion (`3102398`, v0.2.0). This page
shows what changed, with before-and-after numbers. Every test name, commit and raw table is in
[REPORT-technical.md](REPORT-technical.md).

## Read this first

**None of this has been run on real hardware.** Every number below comes from a simulation of
the gateware or from the firmware's C code built and run on a PC. No Cynthion, no MCXN947
board and no mouse was involved. The last section lists what to check on a real board.

"Before" always means the original code at `3102398`. "After" means this fork.

## 1. Timed clicks

`km.click(button, count, ms)` presses a button and lets go after `ms` milliseconds. The
original counted the hold in mouse reports instead of time.

| A 20 ms click on... | Before | After |
|---|---|---|
| a mouse lying still | never released, until the mouse moved again | 20 ms, within the limits below |
| a 1000 Hz mouse, moving | 160 ms (8 times too long) | 20 ms, give or take 1 ms |
| a 2000 Hz mouse, moving | 80 ms | 20 ms, give or take 0.5 ms |
| a 4000 Hz mouse, moving | 40 ms | 20 ms, give or take 0.25 ms |
| an 8000 Hz mouse, moving | 20 ms | 20 ms, give or take 0.125 ms |
| `km.click(1,2,20)` (two timed clicks) | refused with `noclock` | two 20 ms presses, 20 ms apart |

The still-mouse row was measured on the old code: a 2 ms click was still held after 400
frames. The other "before" figures follow from the old rule (8 report ticks per millisecond).
The "after" column is the limit the tests enforce: the hold is right to within one report of
the mouse, at every rate, moving or still.

## 2. Commands on a mouse that has not moved

| | Before | After |
|---|---|---|
| First command after plugging the mouse in | answered `notready` until the mouse had been moved once | works straight away |
| After the link to the controller board drops and returns | same: move the mouse first | works straight away |

## 3. Commands sent while the mouse is still

When the mouse has nothing to report, the box has to send a report of its own to carry a
command. The original sent one every frame, whatever the mouse's polling rate, so slower mice
got more than the PC collects. The test: 24 quick moves of 20 counts each (480 counts in all),
one every 125 µs.

| Mouse | Before: counts that arrived | Before: wait for the last one | After: counts that arrived | After: wait for the last one |
|---|---|---|---|---|
| 8000 Hz | 480 of 480 | 0.1 ms | 480 of 480 | 0.1 ms |
| 4000 Hz | 480 of 480 | 3.2 ms | 480 of 480 | 0.5 ms |
| 2000 Hz | 480 of 480 | 8.9 ms | 480 of 480 | 0.4 ms |
| 1000 Hz, High Speed | 480 of 480 | 20.6 ms | 480 of 480 | 1.6 ms |
| 1000 Hz, Full Speed | **80 of 480** (20 of 24 commands lost) | - | 480 of 480 | 1.6 ms |
| 125 Hz, Full Speed (8 moves, 160 counts) | **40 of 160** (6 of 8 commands lost) | - | 160 of 160 | 19.1 ms |

On the 1000 Hz High Speed mouse the original put 8 reports into every poll and the queue grew
21 deep. This fork sends at most 1 per poll and the queue never passes 1.

## 4. Order of commands

| What was sent | Before | After |
|---|---|---|
| press, then release straight away (how the MAKCU library clicks) | the release was answered `busy` and never sent: **the button stayed down** | press, then release, each in its own report |
| press, move 300, release (a drag) | press, **release**, then the movement | press, the movement, then release |
| more commands than can go out at once | refused with `busy` after 1 | up to 32 wait in line; `busy` only when all 32 are taken |

## 5. Moves

| | Before | After |
|---|---|---|
| Path of a long diagonal move, e.g. `km.move(100,50,10)` | diagonal to (50,50), then sideways | a straight line: ten steps of (10,5) |
| Furthest the cursor strays from the straight line (every move up to 300 counts) | 67 counts | 0.5 counts |
| `km.move(10,0,6)`: "at least 6 steps" | 5 steps | 6 steps |
| Reports an ordinary move takes (no step count given) | - | unchanged |

## 6. The MAKCU Python library

The library's own code (makcu 2.3.1) was run against the console code on a PC, with the same
script before and after.

| | Before | After |
|---|---|---|
| Answers the library got right, out of 10 questions | 4 | 10 |
| Lock check on a locked button | "unlocked" | "locked" |
| Firmware version | `hurra> km.version()` (its own question, echoed back) | `km.version(hurra-mcxn947 kmcmd 1)` |
| Button commands that reached the mouse, out of 6 | 2 | 6 |
| Side buttons (`km.ms1`, `km.ms2`) | unknown command | work |
| Longest line the console can print (the library reads 256 bytes) | 272 bytes | 178 bytes |

To use the library with this console, tell it the port and send two lines first:

```python
makcu = create_controller(fallback_com_port="COM7")  # the hurra-adapter port
makcu.transport.send_command("kmmode makcu")
makcu.transport.send_command("km.echo(0)")
```

`km.echo(0)` is needed. Without it the library mistakes the reply to the previous command for
the answer to its question (200 times out of 200 in the test).

## 7. What is new

- **Axis locks.** `km.lock_mx(1)`, `km.lock_my(1)` and `km.lock_mw(1)` hide the real mouse's
  X, Y or wheel from the PC. Injected movement still gets through. One direction can be locked
  alone, e.g. `km.lock_mx+(1)`.
- **Repeated timed clicks**, `km.click(button, count, ms)`.
- **The library's own names**: `km.ms1`, `km.ms2`, and `km.buttons(0)`.
- **Building without the large toolchain**: the pip-installed tools are used when OSS CAD
  Suite is not there.
- **Tests**: 4,835 new lines of them.

Nothing was removed.

## 8. What it costs

| | Before | After |
|---|---|---|
| Automated tests passing | 836 | 912 |
| FPGA logic used (of 24,288 cells) | 21,799 (89%) | 22,178 (91%) |
| FPGA flip-flops | 8,509 | 8,605 |
| FPGA block RAM (of 56) | 28 | 28 |
| Top speed of the design (needs 60 MHz) | 71.0 MHz | 71.9 MHz (69.3 to 73.7 over four trial builds) |

The speed figures come from a trial build with the pip-installed tools, not the project's
pinned toolchain. They are a good sign, not a guarantee.

## 9. What is not done

- A mouse plugged in through a USB hub.
- Low Speed mice (older and cheaper ones); they are refused, as before.
- Devices that send more than 64 bytes in one report.
- A second output channel on devices that have two.
- Telling the host which buttons the user is really pressing (`km.catch_*`, the button stream).
  These are refused with a clear answer instead of a made-up one.
- Curved moves. Bezier control points are accepted and the move is a straight line.

## 10. Before trusting it on a real board

1. Build the gateware with the project's pinned toolchain and check the timing there.
2. Build the firmware with `arm-none-eabi-gcc`. Here it was only compile-checked with another
   compiler and never linked.
3. With the controller board unplugged, check that the PC sees exactly what the mouse sends.
4. Try `km.click(1,1,20)` on a still mouse and on a moving one, and time the click.
5. Plug in a mouse, do not touch it, and send `km.move(10,0)`.
6. On a 1000 Hz and a 125 Hz mouse lying still, send 24 quick moves and count what arrives.
7. Run the MAKCU library against the real port, and time how long an answer takes. Its
   timeouts are 50 ms and 100 ms, and that could not be measured without hardware.

The registers and console commands to watch for each step are in
[REPORT-technical.md](REPORT-technical.md).
