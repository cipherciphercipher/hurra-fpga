// KMBox / MAKCU serial command input for the CDC console.
//
// Existing third-party host tooling drives mouse injection by writing ASCII
// `km.*` calls to a serial port. This module accepts that grammar so such
// tooling can drive THIS device, and turns each accepted command into neutral
// motion/button intents handed to the `kmcmd_ops_t` sink below. It is the
// adapter between a protocol we do not control and a wire contract we cannot
// widen.
//
// --- Portability, and what this file deliberately does NOT include ----------
//
// Like console.c this module is MMIO-free and TinyUSB-free, and the Makefile
// recipe for test-kmcmd omits both include paths so a violation breaks the
// build. It also omits `-isystem include`: kmcmd.c must not reach for the
// generated injection_wire.h. The reason is not tidiness. The wire contract is
// generated from protocol/report_injection_wire.json and carries generations,
// sequence numbers, CRCs and a slot layout; a parser for a foreign protocol
// that could see those would end up encoding one in terms of the other, and
// the next contract regeneration would then be a protocol-compatibility
// change. The sink boundary keeps that from happening: this module speaks
// dx/dy/wheel/pan and a button bitmask, and nothing else.
//
// --- What this device can and cannot express --------------------------------
//
// The FPGA offers RELATIVE (additive: candidate = real_delta + injected),
// BUTTON_STATE (a u64 injected button mask plus hold_reports), PHYSICAL_MASK
// (a u64 button mask, and a lock bit for each direction of each relative axis)
// and CLEAR. Three consequences run through everything below:
//
//   * Absolute positioning is not expressible. `moveto()` and `getpos()` are
//     refused rather than approximated: injection is additive, and nothing on
//     this link ever reports the cursor position, so there is no "here" for
//     an absolute move to start from.
//   * Locks are PHYSICAL_MASK, all of them. `lock_ml` and the other button
//     locks set its button mask; `lock_mx`, `lock_my`, `lock_mw` and their
//     `+` / `-` forms set its axis-lock bits, which make the engine drop the
//     real device's own motion in that direction while injected motion still
//     passes. The frame carries both sets whole, so every lock command
//     re-sends both.
//   * There is no per-command ack from the FPGA. It sends back only
//     MAP_STATUS, DESCRIPTOR_FRAGMENT and REPORT_FRAGMENT. So every reply this
//     module produces means "the MCU accepted this command", never "the PC saw
//     the motion". A host cannot get end-to-end confirmation from this link,
//     and no framing choice here can invent one.
//
// A game pad is driven through the `pad.` namespace: `pad.lx(v)`…`pad.rt(v)`
// (-32768..32767), `pad.hat(0..7|8)`, `pad.btn(n,0|1)`, `pad.release()`,
// `pad.hold(ms)`. These SET the field (the FPGA's ABSOLUTE class) instead of
// adding to it, so `moveto`'s objection does not apply to them; they obey the
// same mode gate and framing as `km.*`.
//
// --- Why a move is a budget and not a delta ---------------------------------
//
// `km.move(300,450)` is a one-shot displacement. The injected X/Y field is the
// mouse's own, compiled from its report descriptor, and hid_mouse_layout.c
// refuses any X/Y field that cannot hold at least +/-127. The engine rejects a
// field whose sum leaves its range, passing the report through unmodified -- so
// on an 8-bit mouse a single RELATIVE carrying 300 does not clip, it vanishes. A move is therefore held as a pending budget and drained in bounded
// steps by kmcmd_step(), one RELATIVE per call, summing exactly to the request.
//
// This also answers the 8 kHz hazard from the other direction. A SUSTAINED
// per-report delta accumulates at delta x 8000 counts/s, which is why
// inj_session.c paces the DEMO=1 build's steady drift at ~40 injections/s (the
// shipping image has no drift). A drained budget is
// not sustained: it is a fixed number of counts that stops when it is spent, so
// `km.move(300,0)` moves 300 counts and then stops, regardless of how fast the
// steps are issued. Rate only decides how long the move takes.

#ifndef HURRA_MCXN947_KMCMD_H
#define HURRA_MCXN947_KMCMD_H

#include <stdbool.h>
#include <stdint.h>

// Largest per-axis magnitude in one emitted RELATIVE.
//
// The mapped field's logical range is +/-127, and the injected value is ADDED to
// whatever the physical mouse reported on the same report. A step of 64 leaves
// 63 counts of headroom, so a step is only rejected when the real device is
// itself moving faster than 63 counts per report. A cap of 127 would instead be
// rejected by any concurrent physical motion at all, which is the normal case
// for a device whose whole purpose is to ride on live traffic.
#define KMCMD_STEP_MAX 64

// Longest reply produced. MAKCU's framing is `km.<payload>\r\n>>>` and every
// payload here is a short echo or a refusal reason, so this is generous.
#define KMCMD_REPLY_MAX 96u

// MAKCU's move() takes an optional segment count, documented default 1 and
// ceiling 512.
#define KMCMD_SEGMENTS_MAX 512u

// Pacing, in link slots of 125 us (ops.slot_clock).
//
// The FPGA shows the PC one report per poll interval and adds up whatever
// commands reach it in between, so two button edges inside one interval would
// cancel before either was seen. A button edge is therefore held until a
// report has been seen that left the FPGA after everything sent before it had
// been taken in. A command staged in slot s is on the wire in s+1, staged by
// the FPGA in s+2 and committed by s+3; a report seen here in slot r left the
// FPGA no earlier than r-2. Six slots between the two covers that with one to
// spare.
#define KMCMD_EDGE_SETTLE_SLOTS 6u
// Telemetry is best effort, so a report that never shows up must not hold the
// queue for ever: after this long the next command goes anyway. 20 ms covers
// two poll intervals of a 125 Hz mouse, the slowest rate mice commonly declare,
// so by then the FPGA has had its opportunity to show what was sent. A device
// that polls slower than 20 ms and whose telemetry is also lost can have two
// edges fall into one report; nothing here can tell.
#define KMCMD_PACE_TIMEOUT_SLOTS 160u

// Injected button bits. Position matches MAKCU's documented button numbering
// (1=left, 2=right, 3=middle, 4=side1, 5=side2) minus one, and is the mask the
// sink passes to BUTTON_STATE / PHYSICAL_MASK.
typedef enum {
    KMCMD_BUTTON_LEFT = 1u << 0,
    KMCMD_BUTTON_RIGHT = 1u << 1,
    KMCMD_BUTTON_MIDDLE = 1u << 2,
    KMCMD_BUTTON_SIDE1 = 1u << 3,
    KMCMD_BUTTON_SIDE2 = 1u << 4,
} kmcmd_button_t;

// Axis-lock bits: which of the real device's own motion is dropped on the way
// to the PC, one bit per direction. `lock_mx` is both X bits, `lock_mx+` only
// the positive one (a positive HID X is rightward, Y downward, wheel away from
// the user). Equal by construction to the wire's PHYSICAL_MASK flags
// (usb_console.c static-asserts it); kmcmd itself never sees the wire header.
// The wire has a pan pair too, which no documented command reaches.
typedef enum {
    KMCMD_LOCK_X_POSITIVE = 1u << 0,
    KMCMD_LOCK_X_NEGATIVE = 1u << 1,
    KMCMD_LOCK_Y_POSITIVE = 1u << 2,
    KMCMD_LOCK_Y_NEGATIVE = 1u << 3,
    KMCMD_LOCK_WHEEL_POSITIVE = 1u << 4,
    KMCMD_LOCK_WHEEL_NEGATIVE = 1u << 5,
} kmcmd_axis_lock_t;

// What the attached device is, as the sink knows it. Mirrors inj_session.h's
// inj_device_class_t value for value (usb_console.c static-asserts it) without
// this header having to include it.
typedef enum {
    KMCMD_DEVICE_UNKNOWN = 0,  // no verdict yet: wait
    KMCMD_DEVICE_NONE,         // judged: nothing injectable (a keyboard)
    KMCMD_DEVICE_MOUSE,
    KMCMD_DEVICE_PAD,
} kmcmd_device_class_t;

// Pad channels, as indices into the `absolute` op's value vector and as bits
// of its mask. Equal by construction to the wire's MAP_ENTRY_CHANNEL numbering
// (usb_console.c static-asserts it); kmcmd itself never sees the wire header.
typedef enum {
    KMCMD_PAD_LX = 0,
    KMCMD_PAD_LY = 1,
    KMCMD_PAD_RX = 2,
    KMCMD_PAD_RY = 3,
    KMCMD_PAD_LT = 4,
    KMCMD_PAD_RT = 5,
    KMCMD_PAD_HAT = 6,
} kmcmd_pad_channel_t;
#define KMCMD_PAD_CHANNELS 7u
#define KMCMD_PAD_HAT_NULL 8

// Reply framing. This is the one place the two protocols genuinely conflict and
// cannot be reconciled in a single parser, so it is a mode rather than a
// guess:
//
//   MAKCU specifies a reply for EVERY setter -- "all responses start with km.
//   and end with CRLF followed by the prompt >>>" -- and an echo(0) switch to
//   suppress it. KMBox B+ host libraries are fire-and-forget: they write
//   `km.move(x,y)\r\n` and read nothing back. Emitting MAKCU's ACK at a KMBox
//   host fills its input buffer with bytes it never drains; staying silent at a
//   MAKCU host breaks any client that waits for the prompt.
//
// Refusals are reported in BOTH modes. Silence is a correct answer only for
// something that worked; a silent refusal would make an unimplementable
// command look like a successful one.
typedef enum {
    KMCMD_MODE_OFF = 0,  // km lines fall through to the console's own dispatch
    KMCMD_MODE_MAKCU,    // echo ACK + `>>>` prompt
    KMCMD_MODE_KMBOX,    // silent on accepted setters
} kmcmd_mode_t;

// The sink. Every callback may refuse, and none may block -- the same bargain
// console_ops_t::write makes, and for the same reason: the foreground loop that
// would be stalled is the one running the link's ERR051588 recovery.
//
// --- How this is wired -------------------------------------------------------
//
// usb_console.c binds these to link.c's link_inject_* wrappers, which mask the
// retirement interrupt around inj_session's one-deep request slot. `ready` is
// `inj_session_phase(s) == INJ_PHASE_INJECTING`, the MCU-side mirror of
// gateware.py's command_fresh; `device_class` is inj_session_device_class().
// Bind the ops with NULL callbacks and the parser stays fully exercised while
// every motion command is refused with `!nosink` -- a truthful answer rather
// than a silent no-op.
typedef struct {
    // Queue one one-shot RELATIVE. Each argument is already bounded to
    // +/-KMCMD_STEP_MAX (wheel and pan to +/-1). False means "not now"; the
    // budget is kept and retried on a later kmcmd_step().
    bool (*relative)(void *ctx, int16_t dx, int16_t dy, int16_t wheel, int16_t pan);

    // Set the injected button mask (BUTTON_STATE). `hold_reports` is 0 for a
    // plain state change and non-zero for a click's press half.
    bool (*buttons)(void *ctx, uint32_t mask, uint32_t hold_reports);

    // Set PHYSICAL_MASK -- which of the real device's buttons (`mask`) and
    // which of its own motion (`axis_locks`, kmcmd_axis_lock_t bits) are
    // suppressed on the way to the PC. Both are the whole set every time.
    bool (*physical_mask)(void *ctx, uint32_t mask, uint8_t axis_locks);

    // Replace the held pad vector (ABSOLUTE): bit k of `mask` holds channel k at
    // normalized[k], a clear bit releases it. Values are -32768..32767 for the
    // six axes and the raw 0..7 / KMCMD_PAD_HAT_NULL for the hat; the sink
    // scales to each field's logical range, because only it has the layout.
    bool (*absolute)(void *ctx, uint8_t mask, const int16_t normalized[KMCMD_PAD_CHANNELS]);

    // Arm the sink's release timer: after `ms` it sends mask 0 by itself.
    bool (*absolute_hold)(void *ctx, uint32_t ms);

    // True once the FPGA would honour a command: link up, session active, field
    // map committed and the active generation matching. A NULL `ready` is NOT
    // treated as ready -- it means nothing is wired yet.
    bool (*ready)(void *ctx);

    // What is attached. `km.*` is refused on a pad (`nomouse`), `pad.*` on a
    // mouse (`nopad`), both on NONE; UNKNOWN defers to `ready`. NULL means the
    // question is never answered, so only `ready` gates.
    kmcmd_device_class_t (*device_class)(void *ctx);

    // The link's slot count: free-running, one tick per 125 us, wrapping at
    // 2^32. It is the clock the FPGA times a click's hold on, read on this
    // side, so the two never drift apart. kmcmd uses it for one thing only:
    // spacing the presses of a repeated timed click, which the FPGA cannot do
    // for it because each press is a separate command. NULL means there is no
    // clock, and `km.click(b,n,ms)` with n > 1 is refused `noclock`.
    uint32_t (*slot_clock)(void *ctx);

    // How many reports of the commanded layout the FPGA has been seen to hand
    // the PC: a free-running count of its REPORT_FRAGMENT telemetry, the
    // device's own reports and the FPGA's stationary ones alike. It paces
    // what is sent (see KMCMD_EDGE_SETTLE_SLOTS). With this or slot_clock
    // NULL nothing is paced and every command goes out as the sink takes it.
    uint32_t (*reports_seen)(void *ctx);

    // What the most recent of those reports showed: its buttons (button n in
    // bit n-1, as kmcmd_button_t) and whether any relative axis in it was
    // non-zero. With it a button edge is known to have been shown the moment
    // a report carries it, and a step of motion the moment a report moves.
    // False when the telemetry does not carry the layout's fields (they lie
    // past the first bytes of a long report), and NULL when there is no such
    // sink; pacing then falls back on KMCMD_EDGE_SETTLE_SLOTS alone.
    bool (*report_state)(void *ctx, uint32_t *buttons, bool *motion);

    void *ctx;
} kmcmd_ops_t;

typedef enum {
    // Not a km command. The console must carry on with its own dispatch, so
    // `stats` and friends keep working.
    KMCMD_NOT_MINE = 0,
    // Parsed as a km command -- accepted or refused, either way answered here.
    KMCMD_HANDLED,
} kmcmd_verdict_t;

// Bind the sink and clear all parser state. Safe to call again.
void kmcmd_init(const kmcmd_ops_t *ops);

void kmcmd_set_mode(kmcmd_mode_t mode);
kmcmd_mode_t kmcmd_mode(void);

// Hold ticks per millisecond, used to turn a click's requested hold in
// milliseconds into BUTTON_STATE.hold_reports and into slot_clock ticks.
// Despite the field's name the gateware counts a hold on the link's own slot
// counter, one tick per 125 us whatever the device's speed or report rate, so
// the figure is 8 for every device. Setting it to 0 makes a click with an
// explicit delay refuse instead of guessing.
//
// `km.click(b,n,ms)` is n presses of `ms` each with `ms` between a release and
// the next press. The FPGA times every hold; this module times the gaps on
// ops.slot_clock, which counts the same slots.
void kmcmd_set_reports_per_ms(uint32_t reports_per_ms);

// Try to handle one edited console line. `reply` receives a NUL-terminated
// response, empty when the mode calls for silence; it is truncated rather than
// overrun when short, and `reply_size` of 0 writes nothing.
kmcmd_verdict_t kmcmd_line(const char *line, char *reply, uint32_t reply_size);

// The sink can / can no longer honour commands. usb_console.c drives this from
// the edges of link_inject_ready() -- transport up AND the session INJECTING --
// not from the transport alone, so a falling edge is also what a device
// re-enumeration (a replugged mouse) and a rejected map look like. A falling
// edge discards any pending budget and zeroes every mirror kept here (injected
// buttons, button and axis locks, the held pad vector): in each of those cases
// the FPGA has torn down the state they describe, so queued counts are void,
// replaying them into a fresh session would be a stale move, and a mirror that
// still said "locked" would ack the next identical setter without a frame.
void kmcmd_set_link(bool up);

// Send whatever the queue owes next -- one step of a move, one button mask,
// one lock mask or one half of a click -- if its pace allows (see
// KMCMD_EDGE_SETTLE_SLOTS). Commands leave strictly in the order they were
// asked for, so an entry waiting for its report holds back everything behind
// it. Call from the foreground loop beside console_flood_step(). Emits at most
// one sink call per invocation -- an unbounded drain would starve link_poll()
// for the length of a large move. Returns true if it emitted something.
bool kmcmd_step(void);

// True while anything is still queued.
bool kmcmd_pending(void);

// Total undrained displacement across all four axes and every queued move, in
// counts, saturating. kmcmd_pending() cannot tell a budget that is draining
// from one that is stuck; this can.
uint32_t kmcmd_pending_counts(void);

// Commands accepted, commands refused, and sink calls the sink declined.
uint32_t kmcmd_accepted(void);
uint32_t kmcmd_refused(void);
uint32_t kmcmd_dropped(void);

#endif  // HURRA_MCXN947_KMCMD_H
