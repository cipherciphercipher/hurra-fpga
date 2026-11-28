# What this fork changes: report

Base `3102398` (upstream v0.2.0). 28 November 2026.

This is the account of an eight-item list of improvements to hurra-cynthion (the "work
order" below): hold timing, map upload, injection on an idle device, EP0, device coverage,
command coverage, bugs found on the way, and console framing for the MAKCU Python client.

## Read this first

- **Nothing here was run on hardware.** Every result is a simulation, a host-compiled test, or
  place-and-route. There is no Cynthion, no FRDM-MCXN947 and no mouse behind any number below.
- **Timing closure in the project's sense is not claimed.** Docker is not on this machine, so
  the pinned OSS CAD Suite container never ran. Place-and-route was done with the pip YoWASP
  wheels (yosys 0.71.0.0.post1285, nextpnr-ecp5 0.11.1.0.post826). Every fmax and cell count
  below came from that toolchain, on the image named in the same row.
- **Not run, not passed:** `make -C firmware/mcxn947 check` (no `arm-none-eabi-gcc`),
  `make verify` (no `riscv-none-elf-gcc`), `make container` (no Docker). There was no `make`
  either; a local script ran the same recipes, and the table below says which ones it only
  compiled.
- **23 commits** on top of `3102398`, one linear stack of per-item branches, listed at the
  end.
- Done in simulation: items 1, 2, 3, 7 and 8, and the axis-lock part of 6. **Not done:** the
  second interrupt-OUT endpoint of item 4, all of item 5, `catch_*`, button and axis
  streaming, curved (Bezier) moves, and every hub, Low Speed and 127-device row of the matrix.

## Verification, before and after

"Before" is the baseline at `3102398`; "after" is the tip of the stack, `d4bedfc`.

| Command | Before | After |
|---|---|---|
| `make lint` | PASS | PASS |
| `make rtlil` | PASS | PASS (the netlist differs, as it should) |
| `make -C firmware/mcxn947 test` | 30 of 31 recipes compile (clang rejects `inj_session.c`); 4 run, 4 pass | 31 of 31 compile; 7 run, 7 pass; 24 compiled and not run |
| `make firmware-test` (ch32h417) | 5 of 5 pass | 5 of 5 pass |
| `make test` (pytest) | 836 passed, 2 skipped | 912 passed, 2 skipped |
| `make -C firmware/mcxn947 check` | NOT RUN | NOT RUN |
| `make verify` | NOT RUN | NOT RUN |
| `LUNA_PLATFORM=... make build` | stood in for by a place-and-route script, below | same |
| `make container` | NOT RUN | NOT RUN |

Two things `make` would have done and I did only in part. Of the 31 host test programs for the
MCXN947 I run the seven whose source I have read line by line (kmcmd, console, inj_session,
inj_command, spi_frame, hid_descriptor_set, hid_descriptor_reassembly); the other 24 are
compiled and not executed. And all 36 application sources compile for thumb/cortex-m33 with
zig's clang (35 before), which is a syntax and type check, not the project's `check` target.
The firmware image was never linked. One thing a link would test: the straight-line move adds
a 64-bit division to `kmcmd.c`, which needs libgcc's helper. `display.c` already uses one and
the Makefile links with the nano specs, so I expect no trouble, but that is an expectation.

The two skips are the same before and after: a DS4 descriptor that was never captured, and a
cross-language check that needs a RISC-V objcopy.

## Place-and-route, per gateware commit

YoWASP tools, the nextpnr options the build generates (`--placer-heap-timingweight 60 --seed 2`,
LFE5U-12F CABGA256 speed 8), target 60 MHz. Numbers are from nextpnr's own summary. EBR is DP16KD.

| Image | fmax, pinned seed 2 | TRELLIS_COMB of 24,288 | FF | RAMW | EBR | Other seeds |
|---|---|---|---|---|---|---|
| `3102398` baseline | 71.02 MHz | 21,799 (89%) | 8,509 | 501 | 28/56 | |
| `564f688` hold timed on the slot counter | 73.37 MHz | 21,747 | 8,509 | 501 | 28 | |
| `3c28c80` axis locks | 71.98 MHz | 22,032 (90%) | 8,535 | 503 | 28 | 70.63, 71.73, 72.80 |
| `b64c6ac` endpoint in DESCRIPTOR_FRAGMENT | 68.47 MHz | 22,105 (91%) | 8,539 | 503 | 28 | |
| `e46db49` report cadence | 71.94 MHz | 22,178 (91%) | 8,605 | 503 | 28 | 69.80, 73.68, 69.28 |

All eleven runs report PASS at 60.00 MHz. Against the baseline the tip costs 379 LUTs, 96
flip-flops, 2 RAMW and no block RAM, and leaves 2,110 LUTs free. The ten commits after
`e46db49` are firmware, tests and README; the gateware is byte-for-byte that image. The script
did write bitstreams for seed 2. They come from an unpinned toolchain and were not loaded
anywhere; do not flash one on the strength of this table.

## Item by item

### 1. Timing accuracy: done in simulation

A hold was counted in relayed reports, so it lasted as long as the mouse happened to report,
and on a still mouse a click never released. The engine now times a hold on the SPI link's
slot counter (125 µs slots), the MCU spaces repeated clicks on the same count, and `pad.hold`
counts every slot instead of only idle ones.

- `tests/test_click_hold_e2e.py`: a 20 ms hold at 1, 2, 4 and 8 kHz, mouse still and moving,
  is within one report period every time.
- `km.click(b,2,20)` answers and runs; `noclock` remains only where there really is no clock.
- Commits `564f688`, `a0ea3d1`, `37d73bd`, `8b720e9`.

### 2. Map upload without the first report: done in simulation

The gateware now says which endpoint each interface reports on (`DESCRIPTOR_FRAGMENT` byte 3,
edited in `protocol/report_injection_wire.json` and regenerated, both headers included). The
MCU uploads the map from the descriptor alone, and corrects it once if the first real report
is a different length. `tests/test_mcu_session_e2e.py` runs the firmware's own C against the
simulated plane: a mouse that never moves is commanded straight after enumeration and again
after a link drop. Commits `b64c6ac`, `b7efc1a`. An older bitstream sends no endpoint number;
against one the MCU waits for a report as before.

### 3. Injection on an idle device: one policy chosen, with numbers

Chosen: **repeat the cached report only into a poll the device NAKed**, at most one per poll
interval. The poll itself is still scheduled by the existing bInterval arithmetic, which is
untouched. Rejected, with counts from `tools/report_cadence_study.py` (the real plane, relay
and tracker in a model of the bus; 24 commands of 20 counts, one per 125 µs slot):

| Device, still mouse | Synthesise every frame (upstream) | Never synthesise, wait for the device | Into the NAKed poll (chosen) |
|---|---|---|---|
| HS, 1 kHz | 480/480 counts, but 8 reports per poll, queue 21 deep, 20.6 ms to settle | 0/480 | 480/480, 1 per poll, queue 1, 1.6 ms |
| HS, 2 kHz | 480/480, 4 per poll, queue 18, 8.9 ms | 0/480 | 480/480, 1 per poll, queue 1, 0.4 ms |
| FS, 1 kHz | 80/480, 20 of 24 commands lost (`spi_queue_full`) | 0/480 | 480/480, none lost |
| FS, 125 Hz (8 commands) | 40/160, 6 of 8 lost | 0/160 | 160/160 |
| HS, 8 kHz | 480/480, 1 per poll | 0/480 | 480/480, 1 per poll |

With the mouse moving, all three deliver every count except the first, which still loses 18
of 24 commands at FS 1 kHz and 5 of 8 at 125 Hz. `tools/report_cadence_study.py` prints the
full table.

How this maps to the three candidates in the work order: "repoll on NAK" brings nothing from a
device that has nothing to say, which is the middle column. "Repeat the last cached report" at
frame rate is the first column. "Count-pad to the declared bInterval" I did **not** build as a
separate, free-running counter: the NAKed poll already comes once per bInterval, and a second
clock could disagree with it. That candidate therefore has no measured count of its own.

The matching firmware change was a real bug fix: commands now leave one ordered queue, paced
on the reports the FPGA says it sent. Commits `e46db49`, `4c93795`. The no-MCU and
boot-protocol paths do not reach any of this code, and their existing tests pass unchanged.

### 4. EP0 over 64 bytes and the second OUT endpoint: half done

- A 128-byte string descriptor is already returned whole by the clone, as 64-byte packets and
  a zero-length packet. That is now pinned by `tests/test_ep0_packetisation.py` (`2490d20`).
- A **class request relayed live** with wLength above 64 is still STALLed by `ControlRelay`
  before it is forwarded. Upstream does this on purpose (rejected, not truncated), and I did
  not measure what a larger buffer costs.
- **Not done:** only the first interrupt-OUT endpoint is relayed; a second raises
  `out_ignored`. No two-endpoint fixture was built. A second writer would share the one
  transaction engine through the arbiter, in a design already 91% full. I did not attempt
  it, so I have no cost to report either.

### 5. Device coverage: not done

Each case is skipped. Nothing was built, so there is no LC/EBR/FF delta to give for any of
them; what is known is the room left, 2,110 LUTs and 28 block RAMs.

| Case | What happens today | Why skipped |
|---|---|---|
| Low Speed | refused, `HostError.UNSUPPORTED_SPEED` | needs LS signalling and keep-alives in the host PHY path |
| Hubs | no hub driver; nothing behind a hub is ever enumerated | needs a hub driver, several addresses and split transactions |
| Interrupt-IN above 64 bytes | device unsupported (`endpoint maximum packet size exceeds 64 bytes`) | relay FIFOs and report buffers are sized for 64 |
| Alternate settings other than 0 | their endpoints are not captured | needs SET_INTERFACE tracked through the control relay |

### 6. Command coverage: partly done

- **Axis locks: done.** `km.lock_mx/my/mw` and the one-direction forms, through the wire
  contract, the engine and the MCU (`3c28c80`, `tests/test_axis_lock.py`).
- `km.ms1` / `km.ms2`, the client's names for the side buttons, were `unknown` (`4adfc32`).
- `km.buttons(0)` and `km.buttons()` are answered; `km.buttons(1)` is refused (`144a495`).
- **`catch_*` and button/axis streaming: not done**, refused `nocatch` and `nostream`. Both
  need the mouse's state as the user produced it. The MCU is only told what left for the PC,
  after locks and injection, and a locked button cannot be read back out of that. Doing it
  honestly means a new telemetry frame from in front of the engine: gateware, contract and
  firmware. Until then nothing is invented.
- **Bezier control points: accepted and ignored**, as upstream designed. The endpoint is exact
  and the path is now actually straight (item 7). A curve was a deliberate omission, not an
  oversight: a host that wants one can send it as short moves.
- Every refusal is one fixed token, pinned by `test_every_refusal_is_one_stable_token`
  (`855b6e9`).

### 7. Bugs found while reading

Each has a named test. "Fails first" means I ran that test against the parent commit's code.

| Bug | Fix | Test | Fails first? |
|---|---|---|---|
| A click on a still mouse never released | `564f688` | `tests/test_click_hold_e2e.py` | yes |
| Wire generator needed `ruff` on PATH and rewrote line endings | `5b8be9c` | `test_generation_needs_no_ruff_on_path`, `test_generation_keeps_the_line_endings_of_the_checkout` | yes |
| `inj_session.c` does not compile with clang 22 | `aaaafb4` | the build itself | yes (30 of 31 before) |
| `pad.hold` timer stopped while requests were in flight | `37d73bd` | `test_release_timer_keeps_time_through_slots_that_carry_requests` | yes |
| Press then release at once: release answered `busy` and never sent (stuck button) | `4c93795` | `test_a_release_right_behind_its_press_waits_and_goes_out` | yes |
| A drag's release overtook the rest of its move | `4c93795` | `test_a_release_follows_all_of_the_move_asked_for_before_it` | yes |
| Commands lost or queued 20 ms deep on anything slower than 8 kHz | `e46db49` | `tests/test_report_cadence.py` | by the study's "upstream" column |
| Console echo and `hurra> ` sent to a program | `660d8a5` | `test_makcu_mode_sends_only_the_reply_and_makcus_prompt` | yes |
| The client's opening bytes left `=` in front of its first command | `7e54e76` | `test_the_makcu_clients_opening_bytes_are_swallowed` | yes |
| A `stats` line of 272 bytes against a 256-byte reader | `332c541` | `test_no_line_is_longer_than_a_makcu_host_can_hold` | yes |
| Lock queries from the client always read "off" | `dc6693d` | `test_a_tagged_getter_answers_with_the_value` | yes |
| `km.move(10,0,6)` took 5 steps, not at least 6 | `cf5b156` | `test_a_segment_count_is_a_minimum` | yes |
| Signed overflow in the segment arithmetic for the widest move | `cf5b156` | `test_the_widest_move_in_segments_does_not_overflow` | yes, under a trapping compiler |
| `km.move(100,50,10)` ran to (50,50) and then sideways | `d4bedfc` | `test_a_move_walks_the_straight_line` | yes |

The last one is worth a number. A model of the old and new splitting, swept over every move up
to 300 counts, strays up to 67 counts from the line with the old code and at most 0.50 with
the new. The step count per move is unchanged.

### 8. Console framing against the client: done on a host build

I ran the client's own code (makcu 2.3.1 from PyPI, imported from its wheel, not installed and
not added as a dependency) against a host build of `console.c` and `kmcmd.c`, with a stand-in
for the serial port.

- **256 bytes:** an answer is one line of at most 65 characters. The longest line the console
  can print at all is 178 (it was 272). The client's buffer really holds 252, not 256,
  because the previous prompt is still in it.
- **`#ID`:** this is the one place the result departs from the work order. The order asks
  for `>>> #ID:response`, which is what the client's documentation says. The
  client's code takes the first line, cuts it at the first `#` and keeps the left part. Fed
  the documented form it returned `''` for the firmware version and "unlocked" for seven
  locks that were all reported on. So the console answers `response#ID` (`0#7`,
  `km.left(1)#7`), which the code reads correctly. Switching to the documented form
  is a ten-line change, but the released client will not understand it.
- With `km.echo(0)`: 10 of 10 answers right, including straight after a burst of commands.
- With acknowledgements left on: a move followed by `get_firmware_version()` returned
  `km.move(1,0)` **200 times out of 200**. The client takes whatever line comes first. So a
  program must send `km.echo(0)`; the README says so and why. I left the default alone.
- **100 ms:** not measured, and cannot be without hardware. The reply is written in the same
  foreground pass that parsed the line; the client's own timeouts are 50 ms and 100 ms.
- **`busy`:** only when 32 commands are queued (`4c93795`).
- **Discovery:** the client looks for VID:PID 1A86:55D3; the console is 1209:0001. I did not
  change the IDs, because those belong to WCH. The README shows the one-line way round it:
  `create_controller(fallback_com_port="COMx")`.
- Two things about the client worth knowing: its command ID is always 0 (`& 0x2710` where
  a modulo was meant), and it reports every button as up here, since there is no stream.

## Simulation matrix

Rows the gateware supports are covered by existing tests, cited by name, plus the cadence
study. I added no new bus-level harness, so nothing in this table is a fresh measurement of a
negotiated link; it is what the suite asserts and passes.

| Topology | Negotiated speed | Frame source | Interval against bInterval | NAK pattern | Bus reset or loss mid-stream | Suspend/resume | Failed chirp |
|---|---|---|---|---|---|---|---|
| Direct High Speed | HS after chirp (`test_host_answers_a_device_chirp_and_enters_high_speed`) | SOF every microframe; frame number steps once per eight | 2^(bInterval−1) microframes (`test_high_speed_interval_is_an_exponent_not_a_count`); study: 1 report per poll at 8, 4, 2, 1 kHz | idle device NAKs every poll; at most one synthesised report per NAKed poll | `test_high_speed_device_that_stops_answering_is_detached_and_reenumerated` | not simulated | `test_momentary_k_shorter_than_the_qualifier_is_not_a_chirp` |
| Direct Full Speed | FS (`test_full_speed_device_never_reports_high_speed`) | 1 ms frames | bInterval frames (`test_full_speed_interval_is_a_direct_frame_count`); study: 1 kHz and 125 Hz | same | `test_composite_survives_disconnect_while_streaming_and_reenumerates` | not simulated | `test_force_full_speed_suppresses_the_chirp_entirely` |
| Direct Low Speed | refused (`test_rejects_stable_low_speed_attachment`) | | | | | | |
| One hub, nested hubs, mixed speeds | not supported, not simulated | | | | | | |

Suspend and resume are not simulated in either direction: the host never suspends the device
(`utmi.suspend` is tied low), and no test has the PC suspend the clone.

## Scale test

Not run. The host enumerates one device at one address and has no hub support, so there is no
way to attach 127 devices, in simulation or otherwise. There are no scale numbers.

## Still to check on real hardware

Nothing below has been observed. Registers are regdebug names; console commands are typed on
the `hurra-adapter` port.

1. **Bring-up.** `usb_speed` and `aux_speed` match the mouse. `injection_link.link_ready` is 1.
   `spi_bad_sof`, `spi_bad_crc`, `spi_bad_length`, `spi_bad_type`, `link_losses` and
   `rx_invalid` are zero and stay flat. `spi_slots` advances with `slots` in the console's
   `stats`. `help`, `stats` and `km.version()` answer. Leave `speed_policy` at 0.
2. **Passthrough, the safety property.** With the MCU absent, the PC's reports are the mouse's
   reports byte for byte (a USB analyser on both sides). `relay_drops.unmatched` and
   `relay_drops.congested` stay flat.
3. **Fidelity.** Descriptor dumps from the gaming PC against the real mouse: strings, report
   lengths, endpoints, bInterval, packet sizes, EP0 stage order, the same answers every boot,
   and that only the AUX clone is visible.
4. **Item 1.** `km.click(1,1,20)` on a still and a moving mouse at each report rate: press to
   release is 20 ms within one report period. `km.click(1,2,20)`. `pad.hold(ms)` on a pad.
5. **Item 2.** Plug in a mouse and do not touch it: `km.move(10,0)` moves the cursor.
   `native_reports` stays put while the move goes out. Again after dropping the link.
6. **Item 3.** On an idle 1 kHz and an idle 125 Hz mouse, 24 quick moves: all counts arrive,
   `synthesized_reports` grows by no more than `poll_naks`, `polls_issued` keeps its cadence,
   `spi_queue_full` and `relay_drops.congested` stay flat. A press and release sent together
   arrive as two reports.
7. **Item 6.** `km.lock_mx(1)` hides the mouse's own X motion and lets injected X through.
8. **Item 8.** The real makcu client on the real port: the connect sequence, lock queries, and
   above all **how long an answer takes** against its 50 ms and 100 ms timeouts.
9. **Timing.** Rebuild with the pinned container and read fmax there before trusting any
   bitstream.
10. The residuals the work order names stay as they are: a mis-framed boot is not recoverable
    in software; the gap wait is 20/20 against 16/20 (Fisher p = 0.053); no keyboard typing,
    absolute position, audio endpoints or boot-protocol injection; vendor requests stay
    STALLed.

## Commits

```
d4bedfc kmcmd: a move is walked along the straight line to its end
cf5b156 kmcmd: a segment count is a minimum, and its arithmetic cannot overflow
576a5b2 README: the console as a km.* device, and the MAKCU Python client
dc6693d kmcmd: answer a request tagged #ID in the form the MAKCU client reads
332c541 console: no line of `stats` outruns a MAKCU host's line buffer
7e54e76 console: swallow the binary frame a MAKCU host opens with
660d8a5 console: a km.* host is sent its protocol's bytes and nothing else
855b6e9 Test that every km.* and pad.* refusal is one fixed token
144a495 kmcmd: km.buttons(0) and km.buttons() are answered; only (1) is refused
4adfc32 kmcmd: ms1 and ms2 are side1 and side2
2490d20 Test that a 128-byte string descriptor is served whole by the clone
4c93795 kmcmd: one ordered queue, paced on the reports the FPGA sends
e46db49 Stationary reports go only into NAKed polls; commands commit at once
b7efc1a MCU: upload the map from the descriptor, without waiting for a report
b64c6ac DESCRIPTOR_FRAGMENT names the endpoint its interface reports on
8b720e9 Test a 20 ms click hold at 1, 2, 4 and 8 kHz, still and moving
37d73bd inj_session: pad.hold counts every slot, not only the idle ones
a0ea3d1 kmcmd: space a repeated timed click on the link's slot clock
3c28c80 Axis locks: PHYSICAL_MASK flags, the engine, and km.lock_mx/my/mw
564f688 Time a click's hold on the link slot counter, not on relayed reports
aaaafb4 inj_session: cast each arm of the button-kind conditional
5b8be9c Wire generator: format before writing, keep the checkout's line endings
2a5fd73 Build without OSS CAD Suite: fall back to pip-installed YoWASP tools
```

45 files changed, 7,030 insertions, 427 deletions against `3102398`; 4,835 of the insertions
are tests. Branches, oldest first: `item-00-toolchain`, `item-01-timebase`,
`item-06-axis-locks`, `item-01b-timebase-mcu`, `item-02-map-upload`, `item-03-report-cadence`,
`item-04-ep0`, `item-06-commands`, `item-08-console`, `item-07-moves` (the tip). They are one
linear stack, so the tip contains everything. `main` in this fork is that tip plus this report.

Constraints kept: generated wire files were regenerated, never edited; vendored code and
`speed_policy` were not touched; vendor requests are still STALLed; no dependency was added.
