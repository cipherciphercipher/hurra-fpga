// KMBox / MAKCU serial command input. Portable; see kmcmd.h.

#include <stddef.h>
#include <string.h>

#include "kmcmd.h"

// Longest command name accepted. The longest real one is `remap_button` (12);
// the widest shape is a lock target with a direction suffix, `lock_mw+` (8).
#define NAME_MAX 20u

// move() is the widest call: dx, dy, segments and two Bezier control points.
#define ARGS_MAX 8u

static kmcmd_ops_t s_ops;
static kmcmd_mode_t s_mode;
// Stored INVERTED so that zero-initialised BSS means echo ON, which is
// MAKCU's documented default. The console is reachable before kmcmd_init()
// has run, and a bare getter takes the reply path without needing the link --
// so a plain `s_echo` would answer an un-inited parser's query with silence,
// and a MAKCU host reads until `>>>`.
static bool s_echo_off;
static uint32_t s_reports_per_ms;

// Injected button state, and which physical buttons are suppressed. Both are
// STATE, not events: a press that arrives while another button is held must
// leave that one held, so each command edits the mask and re-sends the whole
// thing.
static uint32_t s_buttons;
// The mask the sink will hold once everything already queued has gone out.
// Diverges from s_buttons after a MAKCU silent release (state 2 clears our
// copy without a frame); "unchanged" is judged against this, not against
// s_buttons, so an explicit release still goes out.
static uint32_t s_buttons_planned;
// The mask the sink was last actually given. A click presses and releases
// relative to this, whatever is queued behind it.
static uint32_t s_buttons_wire;
static uint32_t s_physical;
// Which of the real device's own motion is suppressed: kmcmd_axis_lock_t bits.
// It rides in the same frame as s_physical, so every lock command, button or
// axis, re-sends both.
static uint8_t s_axis_locks;

// Held pad vector: the mirror of s_buttons for ABSOLUTE. Bit k of the mask
// holds channel k at s_abs_values[k]; every edit re-sends the whole vector,
// a refusal rolls it back. During pad.hold's window the cleared mirror is
// ahead of the FPGA, so the next explicit ABSOLUTE must reach the sink and
// supersede the pending timed release even when the mirror is unchanged.
static int16_t s_abs_values[KMCMD_PAD_CHANNELS];
static uint8_t s_abs_mask;
static bool s_abs_hold_pending;

// Reply prefix for the line being handled: "km." or "pad.". Set by
// kmcmd_line() before dispatch so every handler frames its answer in the
// namespace the host used.
static const char *s_prefix = "km.";

// The `#ID` a host put after the closing parenthesis of the line being
// handled, digits and all, or empty. The MAKCU Python client tags a request
// it means to read the answer to (`km.lock_ml()#7`), takes the first line that
// comes back, and keeps what precedes a '#'. So a tagged request is answered
// whatever the echo setting, a tagged getter with the value alone, and the tag
// is handed back behind the answer.
#define TAG_MAX 12u  // '#', ten digits, NUL
static char s_tag[TAG_MAX];

// --- Pending work, in the order it was asked for ---------------------------------
//
// A host sends `left(1)`, `move(...)`, `left(0)` and means a drag: the press,
// then ALL of the motion, then the release. Each of those used to take its own
// road -- a state command went to the sink at once, a move joined a budget
// drained a step at a time, a click was served ahead of both -- so a release
// overtook whatever was left of the move before it, and a press followed at
// once by its release was refused `busy` because the first still held the
// sink's one slot. Everything now waits in one queue and leaves in order.
//
// A move is still a budget (see kmcmd.h): a MOVE entry holds counts and is
// drained in bounded steps, and a move asked for while the newest entry is a
// move adds to it, so a stream of moves is one entry however long it is.
#define WORK_QUEUE_DEPTH 32u

typedef enum {
    WORK_MOVE = 0,  // counts still owed, per axis
    WORK_BUTTONS,   // BUTTON_STATE: the whole injected mask
    WORK_PHYSICAL,  // PHYSICAL_MASK: the whole button mask and the axis locks
    WORK_CLICK,     // `repeats` presses of `mask`, each released again
} work_kind_t;

typedef struct {
    uint8_t kind;
    uint8_t axis_locks;  // PHYSICAL
    bool release_owed;   // CLICK: an untimed press went out; its release has not
    uint32_t mask;       // BUTTONS / PHYSICAL: the whole mask; CLICK: the bit
    uint32_t hold;       // BUTTONS / CLICK: hold ticks, 0 for none
    uint32_t repeats;    // CLICK: presses still owed
    // MOVE. int32 because a host may ask for more counts than one report can
    // carry -- that is the whole reason a move is a budget.
    int32_t x;
    int32_t y;
    int32_t wheel;
    int32_t pan;
    int32_t cap;         // MOVE: per-axis step; KMCMD_STEP_MAX unless segments asked finer
    // MOVE: x and y as they stood when the budget was last added to. The steps
    // walk the straight line from there to the end; see take_along_line().
    int32_t line_x;
    int32_t line_y;
} work_t;

static work_t s_work[WORK_QUEUE_DEPTH];
static uint32_t s_work_head;
static uint32_t s_work_count;

// A repeated timed click between presses: the next one is not due until the
// slot clock reaches s_click_due. The FPGA releases each press itself after
// its hold, so the wait is the hold plus an equal gap. Belongs to the CLICK
// entry at the head of the queue.
static bool s_click_waiting;
static uint32_t s_click_due;

// --- Pace: one command per report ---------------------------------------------
//
// The FPGA takes a command at once but shows the PC only one report per poll
// interval, and adds up what arrives in between. Two commands inside one
// interval are therefore one report: harmless for two steps of a move, fatal
// for a press and its release, which cancel before either is seen, and wrong
// for a release that lands in the same report as the last of a long move still
// queued up behind it in the FPGA. So a motion step waits for a report to have
// gone out since the last command, and a button edge waits for one that went
// out comfortably after it -- the report that shows the PC everything sent so
// far. The reports are the sink's count of the FPGA's own telemetry, and what
// each one showed is read from it too: a button edge has been shown when a
// report has the buttons it changed in their new state, a step of motion when
// a report moved. Where the telemetry cannot say, a report seen comfortably
// after the command is taken as the one that carried it; and when no report
// is seen at all (telemetry is best effort) a timeout stands in.
static bool s_paced;           // a paced command has gone out this session
static uint32_t s_emit_slot;   // the slot clock when the last one did
static uint32_t s_emit_reports;
static uint32_t s_seen_reports;
static bool s_emit_shown;      // a report is known to have carried it
static bool s_emit_is_edge;    // it was a button mask, not a step of motion
static uint32_t s_emit_mask;   // the mask it set ...
static uint32_t s_emit_changed;  // ... and which of its bits were new

static uint32_t s_accepted;
static uint32_t s_refused;
static uint32_t s_dropped;

// --- small helpers ----------------------------------------------------------

static bool streq(const char *a, const char *b)
{
    uint32_t i = 0u;
    while (a[i] != '\0' && b[i] != '\0') {
        if (a[i] != b[i]) {
            return false;
        }
        i++;
    }
    return a[i] == b[i];
}

static bool is_digit(char c)
{
    return c >= '0' && c <= '9';
}

static bool is_space(char c)
{
    return c == ' ' || c == '\t';
}

static int32_t abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

// A budget is a sum of what the host asked for, and the host chooses the
// terms: two moves of INT32_MAX must leave a very long move, not a wrapped
// one in the other direction (and signed overflow is undefined besides).
static int32_t add_saturating(int32_t a, int32_t b)
{
    const int64_t sum = (int64_t)a + (int64_t)b;
    if (sum > INT32_MAX) {
        return INT32_MAX;
    }
    if (sum < -INT32_MAX) {
        return -INT32_MAX;  // not INT32_MIN: every budget must survive abs32()
    }
    return (int32_t)sum;
}

// --- bounded reply builder --------------------------------------------------
//
// Truncates and always NUL terminates, and writes nothing at all when handed a
// zero-length buffer. Same bargain as the console's writer one layer up: the
// caller may not be able to take everything, and that is not an error.

typedef struct {
    char *buf;
    uint32_t size;
    uint32_t len;
} reply_t;

static void reply_init(reply_t *r, char *buf, uint32_t size)
{
    r->buf = buf;
    r->size = size;
    r->len = 0u;
    if (size != 0u) {
        buf[0] = '\0';
    }
}

static void reply_put(reply_t *r, const char *s)
{
    if (r->size == 0u) {
        return;
    }
    for (uint32_t i = 0u; s[i] != '\0'; ++i) {
        if (r->len + 1u >= r->size) {
            break;
        }
        r->buf[r->len++] = s[i];
    }
    r->buf[r->len] = '\0';
}

static void reply_i32(reply_t *r, int32_t value)
{
    char digits[12];
    uint32_t n = 0u;
    uint32_t magnitude;

    if (value < 0) {
        reply_put(r, "-");
        // Negated as unsigned so INT32_MIN does not overflow on the way.
        magnitude = (uint32_t)(-(int64_t)value);
    } else {
        magnitude = (uint32_t)value;
    }
    if (magnitude == 0u) {
        reply_put(r, "0");
        return;
    }
    while (magnitude != 0u && n < sizeof(digits) - 1u) {
        digits[n++] = (char)('0' + (magnitude % 10u));
        magnitude /= 10u;
    }
    char ordered[12];
    for (uint32_t i = 0u; i < n; ++i) {
        ordered[i] = digits[n - 1u - i];
    }
    ordered[n] = '\0';
    reply_put(r, ordered);
}

// --- command classification -------------------------------------------------

typedef enum {
    CMD_UNKNOWN = 0,
    CMD_MOVE,
    CMD_BUTTON,  // left / right / middle / side1 / side2
    CMD_CLICK,
    CMD_WHEEL,
    CMD_PAN,
    CMD_LOCK_BUTTON,
    CMD_LOCK_AXIS,  // lock_mx / lock_my / lock_mw and their + / - forms
    CMD_VERSION,
    CMD_ECHO,
    CMD_BUTTONS_STREAM,  // buttons(0|1): the stream this device does not have
    // pad.* namespace
    CMD_PAD_AXIS,     // lx ly rx ry lt rt: `button` is the channel
    CMD_PAD_HAT,
    CMD_PAD_BTN,
    CMD_PAD_RELEASE,
    CMD_PAD_HOLD,
    // Recognised but not expressible on this link; each carries a reason.
    CMD_REFUSE,
} cmd_kind_t;

typedef struct {
    cmd_kind_t kind;
    uint32_t button;      // CMD_BUTTON / CMD_LOCK_BUTTON: the bit; CMD_PAD_AXIS: the channel;
                          // CMD_LOCK_AXIS: the kmcmd_axis_lock_t bits the name covers
    const char *reason;   // CMD_REFUSE: why
} classified_t;

typedef enum {
    NS_NONE = 0,  // bare name: may be the console's
    NS_KM,        // `km.` or a leading dot
    NS_PAD,       // `pad.`
} namespace_t;

// Everything MAKCU documents that this device cannot do, with the reason it
// cannot. Named individually rather than lumped into one "unsupported" so a
// host (or a reader) can tell a missing feature from an impossible one.
static bool classify_refusal(const char *name, classified_t *out)
{
    // No absolute positioning: injection is additive (candidate = real_delta +
    // injected) and nothing on this link reports the cursor position, so an
    // absolute target has nothing to be measured from.
    if (streq(name, "moveto") || streq(name, "silent")) {
        out->reason = "noabsolute";
        return true;
    }
    if (streq(name, "getpos") || streq(name, "screen")) {
        out->reason = "nopos";
        return true;
    }
    // Catch needs the device to divert a physical event away from the PC. The
    // MCU only ever sees reports as REPORT_FRAGMENT telemetry, which is a copy
    // taken after the fact, not an interception point.
    if (streq(name, "catch_ml") || streq(name, "catch_mr") || streq(name, "catch_mm") ||
        streq(name, "catch_ms1") || streq(name, "catch_ms2")) {
        out->reason = "nocatch";
        return true;
    }
    // The FPGA does clone keyboards, but it cannot inject into one: the field
    // map supports only relative axes and buttons, and the link has no key
    // command, so there is nothing that could press or release a key.
    if (streq(name, "press") || streq(name, "down") || streq(name, "up") ||
        streq(name, "string") || streq(name, "isdown") || streq(name, "disable") ||
        streq(name, "mask") || streq(name, "remap") || streq(name, "keyboard") ||
        streq(name, "init")) {
        out->reason = "nokeyboard";
        return true;
    }
    // Streaming telemetry back to the host would have to come from the FPGA,
    // which sends only MAP_STATUS, DESCRIPTOR_FRAGMENT and REPORT_FRAGMENT.
    if (streq(name, "axis") || streq(name, "mouse") || streq(name, "mo")) {
        out->reason = "nostream";
        return true;
    }
    // Device-level settings that belong to a MAKCU box, not to this adapter.
    if (streq(name, "baud") || streq(name, "bypass") || streq(name, "turbo") ||
        streq(name, "remap_button") || streq(name, "remap_axis") || streq(name, "invert_x") ||
        streq(name, "invert_y") || streq(name, "swap_xy") || streq(name, "led") ||
        streq(name, "serial") || streq(name, "log") || streq(name, "hs") ||
        streq(name, "release") || streq(name, "reboot") || streq(name, "fault") ||
        streq(name, "device") || streq(name, "info") || streq(name, "help")) {
        out->reason = "nodevice";
        return true;
    }
    return false;
}

// Axis-lock targets. The bare name locks the whole axis; a `+` or `-` suffix
// is part of the NAME (split_call admits both characters for exactly this)
// and locks that direction only.
static bool classify_axis_lock(const char *name, classified_t *out)
{
    static const struct {
        const char *name;
        uint8_t bits;
    } locks[] = {
        {"lock_mx", KMCMD_LOCK_X_POSITIVE | KMCMD_LOCK_X_NEGATIVE},
        {"lock_mx+", KMCMD_LOCK_X_POSITIVE},
        {"lock_mx-", KMCMD_LOCK_X_NEGATIVE},
        {"lock_my", KMCMD_LOCK_Y_POSITIVE | KMCMD_LOCK_Y_NEGATIVE},
        {"lock_my+", KMCMD_LOCK_Y_POSITIVE},
        {"lock_my-", KMCMD_LOCK_Y_NEGATIVE},
        {"lock_mw", KMCMD_LOCK_WHEEL_POSITIVE | KMCMD_LOCK_WHEEL_NEGATIVE},
        {"lock_mw+", KMCMD_LOCK_WHEEL_POSITIVE},
        {"lock_mw-", KMCMD_LOCK_WHEEL_NEGATIVE},
    };
    for (uint32_t i = 0u; i < sizeof(locks) / sizeof(locks[0]); ++i) {
        if (streq(name, locks[i].name)) {
            out->button = locks[i].bits;
            return true;
        }
    }
    return false;
}

static classified_t classify(const char *name)
{
    classified_t out = {CMD_UNKNOWN, 0u, NULL};

    if (streq(name, "move")) {
        out.kind = CMD_MOVE;
    } else if (streq(name, "left")) {
        out.kind = CMD_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_LEFT;
    } else if (streq(name, "right")) {
        out.kind = CMD_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_RIGHT;
    } else if (streq(name, "middle")) {
        out.kind = CMD_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_MIDDLE;
    } else if (streq(name, "side1") || streq(name, "ms1")) {
        // `ms1` / `ms2` are what the MAKCU Python client sends for MOUSE4 and
        // MOUSE5, matching the lock names lock_ms1 / lock_ms2.
        out.kind = CMD_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_SIDE1;
    } else if (streq(name, "side2") || streq(name, "ms2")) {
        out.kind = CMD_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_SIDE2;
    } else if (streq(name, "click")) {
        out.kind = CMD_CLICK;
    } else if (streq(name, "wheel")) {
        out.kind = CMD_WHEEL;
    } else if (streq(name, "pan") || streq(name, "tilt")) {
        out.kind = CMD_PAN;
    } else if (streq(name, "lock_ml")) {
        out.kind = CMD_LOCK_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_LEFT;
    } else if (streq(name, "lock_mr")) {
        out.kind = CMD_LOCK_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_RIGHT;
    } else if (streq(name, "lock_mm")) {
        out.kind = CMD_LOCK_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_MIDDLE;
    } else if (streq(name, "lock_ms1")) {
        out.kind = CMD_LOCK_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_SIDE1;
    } else if (streq(name, "lock_ms2")) {
        out.kind = CMD_LOCK_BUTTON;
        out.button = (uint32_t)KMCMD_BUTTON_SIDE2;
    } else if (classify_axis_lock(name, &out)) {
        out.kind = CMD_LOCK_AXIS;
    } else if (streq(name, "version")) {
        out.kind = CMD_VERSION;
    } else if (streq(name, "echo")) {
        out.kind = CMD_ECHO;
    } else if (streq(name, "buttons")) {
        out.kind = CMD_BUTTONS_STREAM;
    } else if (classify_refusal(name, &out)) {
        out.kind = CMD_REFUSE;
    }
    return out;
}

static classified_t classify_pad(const char *name)
{
    classified_t out = {CMD_UNKNOWN, 0u, NULL};
    static const struct {
        const char *name;
        kmcmd_pad_channel_t channel;
    } axes[] = {
        {"lx", KMCMD_PAD_LX}, {"ly", KMCMD_PAD_LY}, {"rx", KMCMD_PAD_RX},
        {"ry", KMCMD_PAD_RY}, {"lt", KMCMD_PAD_LT}, {"rt", KMCMD_PAD_RT},
    };
    for (uint32_t i = 0u; i < sizeof(axes) / sizeof(axes[0]); ++i) {
        if (streq(name, axes[i].name)) {
            out.kind = CMD_PAD_AXIS;
            out.button = (uint32_t)axes[i].channel;
            return out;
        }
    }
    if (streq(name, "hat")) {
        out.kind = CMD_PAD_HAT;
    } else if (streq(name, "btn")) {
        out.kind = CMD_PAD_BTN;
    } else if (streq(name, "release")) {
        out.kind = CMD_PAD_RELEASE;
    } else if (streq(name, "hold")) {
        out.kind = CMD_PAD_HOLD;
    }
    return out;
}

// --- parsing ----------------------------------------------------------------

// Splits `line` into a namespace, a name and the offset of its argument text.
// Returns false when the line is not shaped like a call at all. The namespace
// decides what an unknown name means: with `km.`, a bare dot or `pad.` it is a
// command for us that we do not support; without one it may be an ordinary
// console command. `.` is not a name character, so `pad.lx(1)` can only reach
// a handler through the prefix test here.
static bool split_call(const char *line, char *name, namespace_t *ns, uint32_t *args_at)
{
    uint32_t i = 0u;

    while (is_space(line[i])) {
        i++;
    }

    *ns = NS_NONE;
    if (line[i] == 'k' && line[i + 1u] == 'm' && line[i + 2u] == '.') {
        i += 3u;
        *ns = NS_KM;
    } else if (line[i] == 'p' && line[i + 1u] == 'a' && line[i + 2u] == 'd' &&
               line[i + 3u] == '.') {
        i += 4u;
        *ns = NS_PAD;
    } else if (line[i] == '.') {
        i += 1u;
        *ns = NS_KM;
    }

    uint32_t n = 0u;
    while (line[i] != '\0' && line[i] != '(') {
        const char c = line[i];
        // Lock targets carry a direction in the NAME (`lock_mx+`), so '+' and
        // '-' are name characters here, not operators.
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || is_digit(c) ||
                        c == '_' || c == '+' || c == '-';
        if (!ok) {
            return false;
        }
        if (n + 1u >= NAME_MAX) {
            return false;
        }
        name[n++] = c;
        i++;
    }
    name[n] = '\0';
    if (n == 0u || line[i] != '(') {
        return false;
    }
    *args_at = i + 1u;
    return true;
}

// Comma-separated signed decimals up to the closing paren. A trailing comma is
// tolerated because MAKCU's own documented sample is `.move(1,1,)`.
static bool parse_args(const char *text, int32_t *args, uint32_t *count)
{
    uint32_t i = 0u;
    *count = 0u;

    for (;;) {
        while (is_space(text[i])) {
            i++;
        }
        if (text[i] == ')') {
            return true;
        }
        if (text[i] == '\0') {
            return false;  // unterminated
        }

        bool negative = false;
        if (text[i] == '+' || text[i] == '-') {
            negative = (text[i] == '-');
            i++;
        }
        if (!is_digit(text[i])) {
            return false;
        }
        int64_t value = 0;
        while (is_digit(text[i])) {
            value = (value * 10) + (text[i] - '0');
            if (value > 2147483647) {
                value = 2147483647;  // saturate rather than wrap
            }
            i++;
        }
        if (*count >= ARGS_MAX) {
            return false;
        }
        args[(*count)++] = negative ? (int32_t)(-value) : (int32_t)value;

        while (is_space(text[i])) {
            i++;
        }
        if (text[i] == ',') {
            i++;
            continue;
        }
        if (text[i] == ')') {
            return true;
        }
        return false;
    }
}

// The `#ID` behind the closing parenthesis, into s_tag: a '#', one to ten
// digits, and nothing after but blanks. Anything else there is not a tag, and
// is ignored as it always was.
static void find_tag(const char *text)
{
    uint32_t i = 0u;
    s_tag[0] = '\0';
    while (text[i] != '\0' && text[i] != ')') {
        i++;
    }
    if (text[i] != ')') {
        return;
    }
    i++;
    while (is_space(text[i])) {
        i++;
    }
    if (text[i] != '#') {
        return;
    }
    uint32_t n = 0u;
    char tag[TAG_MAX];
    tag[n++] = text[i++];
    while (is_digit(text[i]) && n + 1u < TAG_MAX) {
        tag[n++] = text[i++];
    }
    while (is_space(text[i])) {
        i++;
    }
    if (n < 2u || text[i] != '\0') {
        return;
    }
    tag[n] = '\0';
    memcpy(s_tag, tag, n + 1u);
}

// --- the sink ---------------------------------------------------------------

static bool sink_ready(void)
{
    // A NULL ready() is not "ready by default": it means nothing is wired.
    return s_ops.ready != NULL && s_ops.ready(s_ops.ctx);
}

// Whether a motion or button command can be honoured at all. Mirrors
// gateware.py's command_fresh, which gates every RELATIVE / BUTTON_STATE /
// PHYSICAL_MASK / CLEAR on link_ready & session_active & active_valid & a
// matching map generation. Refusing here is what makes that gate visible to a
// host; queueing instead would be motion the FPGA silently discards.
// Whether the ONE op this command needs is wired, not whether any op is.
// The distinction matters because kmcmd_step() bails per-op: a sink with
// buttons but no relative would otherwise ACK a move and then never drain the
// budget, reporting success for motion that can never be emitted.
static kmcmd_device_class_t device_class(void)
{
    // A NULL device_class() is not "unknown device": it means the question is
    // not wired, so only `ready` gates -- the pre-class behaviour.
    if (s_ops.device_class == NULL) {
        return KMCMD_DEVICE_UNKNOWN;
    }
    return s_ops.device_class(s_ops.ctx);
}

// `wants_pad` is the namespace: km.* needs a mouse, pad.* needs a pad. The
// class refusals come before `notready` because waiting will not turn a pad
// into a mouse; UNKNOWN (no verdict yet) falls through to `ready`, which in
// production is false until a layout is adopted and its map committed.
static const char *sink_blocked(bool required_op_present, bool wants_pad)
{
    if (!required_op_present) {
        return "nosink";
    }
    const kmcmd_device_class_t cls = device_class();
    if (cls == KMCMD_DEVICE_PAD && !wants_pad) {
        return "nomouse";
    }
    if (cls == KMCMD_DEVICE_MOUSE && wants_pad) {
        return "nopad";
    }
    if (cls == KMCMD_DEVICE_NONE) {
        return wants_pad ? "nopad" : "nomouse";
    }
    if (!sink_ready()) {
        return "notready";
    }
    return NULL;
}

static int16_t take(int32_t *budget, int32_t cap);

// One step of a move along the straight line it was given, at most `cap` on
// either axis. The wider axis takes the cap, as it always did. The other is
// put where the line says it should be once the wider one has what is left to
// go -- worked out from the whole line every time, so the rounding of one step
// is never carried into the next, and after every step the cursor is within
// half a count of the line.
//
// Taking `cap` from both axes instead, as this used to, spent the shorter one
// first: a move of (100,50) ran diagonally to (50,50) and then sideways.
static void take_along_line(work_t *move, int32_t cap, int16_t *dx, int16_t *dy)
{
    const bool x_wide = abs32(move->line_x) >= abs32(move->line_y);
    int32_t *const wide = x_wide ? &move->x : &move->y;
    int32_t *const narrow = x_wide ? &move->y : &move->x;
    const int32_t wide_line = abs32(x_wide ? move->line_x : move->line_y);
    const int32_t narrow_line = abs32(x_wide ? move->line_y : move->line_x);
    const int32_t wide_left = abs32(*wide);
    const int32_t narrow_left = abs32(*narrow);

    int32_t wide_step = 0;
    int32_t narrow_step = 0;
    if (wide_left == 0 || wide_left > wide_line || narrow_left > narrow_line) {
        // Not on a line this entry knows (it has none, or is past its end):
        // spend what there is, as much as a report carries.
        wide_step = (wide_left > cap) ? cap : wide_left;
        narrow_step = (narrow_left > cap) ? cap : narrow_left;
    } else {
        wide_step = (wide_left > cap) ? cap : wide_left;
        const int32_t wide_after = wide_left - wide_step;
        const int64_t scaled = ((int64_t)narrow_line * (int64_t)wide_after) + (int64_t)(wide_line / 2);
        const int32_t narrow_after = (int32_t)(scaled / (int64_t)wide_line);
        narrow_step = narrow_left - narrow_after;
        if (narrow_step < 0) {
            narrow_step = 0;
        } else if (narrow_step > cap) {
            narrow_step = cap;
        }
    }

    const int32_t wide_signed = (*wide < 0) ? -wide_step : wide_step;
    const int32_t narrow_signed = (*narrow < 0) ? -narrow_step : narrow_step;
    *wide -= wide_signed;
    *narrow -= narrow_signed;
    *dx = (int16_t)(x_wide ? wide_signed : narrow_signed);
    *dy = (int16_t)(x_wide ? narrow_signed : wide_signed);
}

static int16_t take(int32_t *budget, int32_t cap)
{
    int32_t step = *budget;
    if (step > cap) {
        step = cap;
    } else if (step < -cap) {
        step = -cap;
    }
    *budget -= step;
    return (int16_t)step;
}

// --- the pace ---------------------------------------------------------------

static bool pace_bound(void)
{
    return s_ops.slot_clock != NULL && s_ops.reports_seen != NULL;
}

// Slots since the last paced command went out. The clock wraps every 149
// hours; unsigned subtraction makes that invisible.
static uint32_t pace_age(void)
{
    return s_ops.slot_clock(s_ops.ctx) - s_emit_slot;
}

// Note any report the sink has seen since we last looked. Called from every
// kmcmd_step(), which runs several times a slot, so the slot a report is
// noticed in is the slot it arrived in, give or take one.
static void pace_observe(void)
{
    if (!pace_bound() || !s_paced) {
        return;
    }
    const uint32_t reports = s_ops.reports_seen(s_ops.ctx);
    if (reports == s_seen_reports) {
        return;
    }
    s_seen_reports = reports;
    // A report seen this long after the command left the FPGA after the
    // command was in, whatever it shows.
    if (pace_age() >= KMCMD_EDGE_SETTLE_SLOTS) {
        s_emit_shown = true;
        return;
    }
    // One seen sooner may have left before. What it shows settles it: the
    // buttons the edge changed, in their new state -- they were in the other
    // state before, or there would have been no edge -- or, for motion, a
    // report that moved. (A device moving on its own makes the second of
    // those true early; the step then shares a report with what follows it,
    // which is the worst that can come of it.)
    uint32_t buttons = 0u;
    bool motion = false;
    if (s_ops.report_state == NULL || !s_ops.report_state(s_ops.ctx, &buttons, &motion)) {
        return;
    }
    if (s_emit_is_edge) {
        if (((buttons ^ s_emit_mask) & s_emit_changed) == 0u) {
            s_emit_shown = true;
        }
    } else if (motion) {
        s_emit_shown = true;
    }
}

// A paced command has just been taken by the sink.
static void pace_mark(bool is_edge, uint32_t mask, uint32_t changed)
{
    if (!pace_bound()) {
        return;
    }
    s_paced = true;
    s_emit_slot = s_ops.slot_clock(s_ops.ctx);
    s_emit_reports = s_ops.reports_seen(s_ops.ctx);
    s_seen_reports = s_emit_reports;
    s_emit_shown = false;
    s_emit_is_edge = is_edge;
    s_emit_mask = mask;
    s_emit_changed = changed;
}

// A step of motion may go once any report has followed the last command: two
// steps in one report only add up.
static bool pace_motion_open(void)
{
    if (!pace_bound() || !s_paced) {
        return true;
    }
    return s_seen_reports != s_emit_reports || pace_age() >= KMCMD_PACE_TIMEOUT_SLOTS;
}

// A button edge may go once a report has shown the PC everything before it.
static bool pace_edge_open(void)
{
    if (!pace_bound() || !s_paced) {
        return true;
    }
    return s_emit_shown || pace_age() >= KMCMD_PACE_TIMEOUT_SLOTS;
}

// --- the queue --------------------------------------------------------------

static work_t *work_head(void)
{
    return &s_work[s_work_head];
}

static work_t *work_tail(void)
{
    return &s_work[(s_work_head + s_work_count - 1u) % WORK_QUEUE_DEPTH];
}

static void work_pop(void)
{
    s_work_head = (s_work_head + 1u) % WORK_QUEUE_DEPTH;
    s_work_count--;
    s_click_waiting = false;  // it belonged to the entry that just left
}

// A zeroed entry of `kind` at the back, or NULL when all 32 are taken.
static work_t *work_push(work_kind_t kind)
{
    if (s_work_count >= WORK_QUEUE_DEPTH) {
        return NULL;
    }
    work_t *entry = &s_work[(s_work_head + s_work_count) % WORK_QUEUE_DEPTH];
    memset(entry, 0, sizeof(*entry));
    entry->kind = (uint8_t)kind;
    s_work_count++;
    return entry;
}

// The move a new move adds to: the newest entry, when that is a move. Counts
// asked for behind a button edge are a different move and must not be drained
// ahead of it.
static work_t *work_open_move(void)
{
    if (s_work_count != 0u && work_tail()->kind == WORK_MOVE) {
        return work_tail();
    }
    work_t *entry = work_push(WORK_MOVE);
    if (entry != NULL) {
        entry->cap = KMCMD_STEP_MAX;
    }
    return entry;
}

// Hand the sink a button mask. Every one that goes out is a paced command.
static bool send_buttons(uint32_t mask, uint32_t hold)
{
    if (s_ops.buttons == NULL || !s_ops.buttons(s_ops.ctx, mask, hold)) {
        return false;
    }
    const uint32_t changed = mask ^ s_buttons_wire;
    s_buttons_wire = mask;
    pace_mark(true, mask, changed);
    return true;
}

// Queue a whole button mask -- or, with nothing ahead of it and the sink free,
// send it now, which is what a host typing one command at a time sees. False
// only when the queue is full.
static bool submit_buttons(uint32_t mask)
{
    if (s_work_count == 0u && pace_edge_open()) {
        if (send_buttons(mask, 0u)) {
            return true;
        }
        s_dropped++;  // the sink's one slot is taken: wait behind it
    }
    work_t *entry = work_push(WORK_BUTTONS);
    if (entry == NULL) {
        return false;
    }
    entry->mask = mask;
    return true;
}

// The same for a physical mask. Not paced: a mask says what to hide, the last
// one wins, and two in one report are simply the second.
static bool submit_physical(uint32_t mask, uint8_t axis_locks)
{
    if (s_work_count == 0u && s_ops.physical_mask != NULL) {
        if (s_ops.physical_mask(s_ops.ctx, mask, axis_locks)) {
            return true;
        }
        s_dropped++;
    }
    work_t *entry = work_push(WORK_PHYSICAL);
    if (entry == NULL) {
        return false;
    }
    entry->mask = mask;
    entry->axis_locks = axis_locks;
    return true;
}

// --- command handlers -------------------------------------------------------

static void note_accepted(void)
{
    s_accepted++;
}

// The end of every MAKCU-mode answer: the request's tag if it had one, then
// CR LF and the prompt.
static void emit_end(reply_t *reply)
{
    reply_put(reply, s_tag);
    reply_put(reply, "\r\n>>>");
}

static void emit_ack(reply_t *reply, const char *name, const int32_t *args, uint32_t count)
{
    if (s_mode != KMCMD_MODE_MAKCU || (s_echo_off && s_tag[0] == '\0')) {
        // KMBox hosts are fire-and-forget and never drain a reply; MAKCU's
        // echo(0) asks for the same silence explicitly -- except from a
        // request that carried a tag, whose sender is waiting for a line.
        return;
    }
    reply_put(reply, s_prefix);
    reply_put(reply, name);
    reply_put(reply, "(");
    for (uint32_t i = 0u; i < count; ++i) {
        if (i != 0u) {
            reply_put(reply, ",");
        }
        reply_i32(reply, args[i]);
    }
    reply_put(reply, ")");
    emit_end(reply);
}

// A bare getter's answer: `km.name(value)` to a person, and to a request that
// carried a tag the value by itself, which is what its sender compares.
static void emit_value(reply_t *reply, const char *name, int32_t value)
{
    if (s_mode != KMCMD_MODE_MAKCU) {
        return;  // KMBox hosts never read
    }
    if (s_tag[0] != '\0') {
        reply_i32(reply, value);
        emit_end(reply);
        return;
    }
    if (s_echo_off) {
        return;
    }
    reply_put(reply, s_prefix);
    reply_put(reply, name);
    reply_put(reply, "(");
    reply_i32(reply, value);
    reply_put(reply, ")");
    emit_end(reply);
}

// Audible in every mode. Silence is only a correct answer for something that
// worked, and `echo(0)` asks to drop acknowledgements, not errors.
static void emit_refusal(reply_t *reply, const char *name, const char *reason)
{
    s_refused++;
    reply_put(reply, s_prefix);
    reply_put(reply, name);
    reply_put(reply, "(!");
    reply_put(reply, reason);
    reply_put(reply, ")");
    if (s_mode == KMCMD_MODE_MAKCU) {
        emit_end(reply);
    }
}

static void handle_move(reply_t *reply, const char *name, const int32_t *args, uint32_t count)
{
    if (count < 2u) {
        emit_refusal(reply, name, "badargs");
        return;
    }
    const char *blocked = sink_blocked(s_ops.relative != NULL, false);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }
    work_t *move = work_open_move();
    if (move == NULL) {
        emit_refusal(reply, name, "busy");
        return;
    }

    move->x = add_saturating(move->x, args[0]);
    move->y = add_saturating(move->y, args[1]);
    // The line to walk starts where the cursor is now, with whatever an
    // earlier move still owed added in, and ends where both leave it.
    move->line_x = move->x;
    move->line_y = move->y;

    // MAKCU's optional segment count. Honoured as a MINIMUM number of steps:
    // it may subdivide further than the field bound requires but never
    // coarsen past it, because the bound is what keeps a step from being
    // rejected on overflow. Bezier control points (args 3..6) are parsed and
    // discarded -- the displacement is exactly what was asked for, and the
    // shape of the path between two relative deltas is not observable by
    // anything downstream of here.
    int32_t cap = KMCMD_STEP_MAX;
    if (count >= 3u && args[2] > 1) {
        int32_t segments = args[2];
        if (segments > (int32_t)KMCMD_SEGMENTS_MAX) {
            segments = (int32_t)KMCMD_SEGMENTS_MAX;
        }
        int32_t widest = abs32(args[0]);
        if (abs32(args[1]) > widest) {
            widest = abs32(args[1]);
        }
        // Rounded DOWN, so that the steps are at least as many as asked for:
        // rounded up, ten counts in six segments were two a step and five
        // steps. (Rounding up as `widest + segments - 1` also overflowed for
        // the widest moves there are.) A move shorter than its segment count
        // takes one count a step; there is nothing smaller to send.
        int32_t per_segment = widest / segments;
        if (per_segment < 1) {
            per_segment = 1;
        }
        if (per_segment < cap) {
            cap = per_segment;
        }
    }
    move->cap = cap;
    note_accepted();
    emit_ack(reply, name, args, count);
}

// The undrained wheel or pan across every queued move.
static int32_t pending_scroll(bool is_pan)
{
    int32_t total = 0;
    for (uint32_t i = 0u; i < s_work_count; ++i) {
        const work_t *entry = &s_work[(s_work_head + i) % WORK_QUEUE_DEPTH];
        if (entry->kind == WORK_MOVE) {
            total = add_saturating(total, is_pan ? entry->pan : entry->wheel);
        }
    }
    return total;
}

static void handle_scroll(reply_t *reply, const char *name, const int32_t *args, uint32_t count,
                          bool is_pan)
{
    if (count < 1u) {
        // A bare getter. MAKCU's pan()/tilt() query a pending value; ours is
        // the budget still waiting to be spent.
        note_accepted();
        emit_value(reply, name, pending_scroll(is_pan));
        return;
    }
    const char *blocked = sink_blocked(s_ops.relative != NULL, false);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }
    work_t *move = work_open_move();
    if (move == NULL) {
        emit_refusal(reply, name, "busy");
        return;
    }
    if (is_pan) {
        move->pan = add_saturating(move->pan, args[0]);
    } else {
        move->wheel = add_saturating(move->wheel, args[0]);
    }
    note_accepted();
    emit_ack(reply, name, args, count);
}

static void handle_button(reply_t *reply, const char *name, uint32_t bit, const int32_t *args,
                          uint32_t count)
{
    if (count < 1u) {
        // Bare getter. MAKCU answers with a lock indicator; we answer with what
        // we actually know, which is our own injected state, and emit nothing.
        note_accepted();
        emit_value(reply, name, ((s_buttons & bit) != 0u) ? 1 : 0);
        return;
    }

    if (args[0] != 0 && args[0] != 1 && args[0] != 2) {
        emit_refusal(reply, name, "badstate");
        return;
    }

    // MAKCU state 2 is "silent_release": zero the state without emitting a
    // frame, so the change rides out on the next real report instead of
    // provoking one. It still belongs to km.*, so a pad or non-injectable
    // device must refuse it before the shared button mirror can be changed.
    if (args[0] == 2) {
        const kmcmd_device_class_t cls = device_class();
        if (cls == KMCMD_DEVICE_PAD || cls == KMCMD_DEVICE_NONE) {
            emit_refusal(reply, name, "nomouse");
            return;
        }
        s_buttons &= ~bit;
        note_accepted();
        emit_ack(reply, name, args, count);
        return;
    }

    const char *blocked = sink_blocked(s_ops.buttons != NULL, false);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }

    const uint32_t wanted = (args[0] == 1) ? (s_buttons | bit) : (s_buttons & ~bit);
    if (wanted == s_buttons_planned) {
        // The sink holds exactly this mask, or will once the queue has drained.
        // The engine can only ack an unchanged BUTTON_STATE with a redundant
        // report; ack it here instead.
        s_buttons = wanted;
        note_accepted();
        emit_ack(reply, name, args, count);
        return;
    }
    if (!submit_buttons(wanted)) {
        // Thirty-two commands are already waiting. Nothing was changed, so the
        // mirror cannot run ahead of what will reach the FPGA; the host retries.
        emit_refusal(reply, name, "busy");
        return;
    }
    s_buttons = wanted;
    s_buttons_planned = wanted;
    note_accepted();
    emit_ack(reply, name, args, count);
}

static void handle_click(reply_t *reply, const char *name, const int32_t *args, uint32_t count)
{
    if (count < 1u) {
        emit_refusal(reply, name, "badargs");
        return;
    }
    if (args[0] < 1 || args[0] > 5) {
        emit_refusal(reply, name, "nobutton");
        return;
    }
    const uint32_t bit = 1u << (uint32_t)(args[0] - 1);
    uint32_t repeats = 1u;
    if (count >= 2u) {
        if (args[1] < 1) {
            emit_refusal(reply, name, "badargs");
            return;
        }
        repeats = (uint32_t)args[1];
    }

    uint32_t hold = 0u;
    if (count >= 3u) {
        if (args[2] < 0) {
            emit_refusal(reply, name, "badargs");
            return;
        }
        if (s_reports_per_ms == 0u) {
            // No declared report rate, so there is no honest conversion from
            // milliseconds to hold_reports. Refuse rather than invent one.
            emit_refusal(reply, name, "noclock");
            return;
        }
        uint64_t reports = (uint64_t)args[2] * (uint64_t)s_reports_per_ms;
        if (reports > 65535u) {
            reports = 65535u;  // hold_reports is u16 on the wire; clamp, never wrap
        }
        hold = (uint32_t)reports;
        if (repeats > 1u && hold != 0u && s_ops.slot_clock == NULL) {
            // A held click's release is timed by the engine, not by us, so
            // without the link's slot clock we cannot tell when one click ends
            // and the next may begin. Repeating them blind would merge presses.
            emit_refusal(reply, name, "noclock");
            return;
        }
    }

    const char *blocked = sink_blocked(s_ops.buttons != NULL, false);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }

    // A click asked for while the newest entry is a click that has not finished
    // supersedes it: the host changed its mind about how many, and there is no
    // other way to stop a long run. Behind anything else it queues in turn.
    work_t *click = NULL;
    work_t *newest = (s_work_count != 0u) ? work_tail() : NULL;
    if (newest != NULL && newest->kind == WORK_CLICK && !newest->release_owed) {
        // Not pressed just now: take its place.
        click = newest;
        if (newest == work_head()) {
            s_click_waiting = false;
        }
    } else {
        click = work_push(WORK_CLICK);
        if (click != NULL && newest != NULL && newest->kind == WORK_CLICK) {
            // Its press is down and nothing else will lift it: it keeps its
            // entry for the release and gives up the rest of its run.
            newest->repeats = 0u;
        }
    }
    if (click == NULL) {
        emit_refusal(reply, name, "busy");
        return;
    }
    click->mask = bit;
    click->repeats = repeats;
    click->hold = hold;
    click->release_owed = false;
    // A click leaves its button up, whatever it was before.
    s_buttons &= ~bit;
    s_buttons_planned &= ~bit;
    note_accepted();
    emit_ack(reply, name, args, count);
}

// Whether the next press of a repeated timed click may go out. Compared
// modulo 2^32, so the slot counter wrapping (every 149 hours) costs nothing.
static bool click_gap_elapsed(void)
{
    if (!s_click_waiting) {
        return true;
    }
    if (s_ops.slot_clock == NULL) {
        return true;  // unreachable: handle_click refuses the repeat without a clock
    }
    const uint32_t late = s_ops.slot_clock(s_ops.ctx) - s_click_due;
    return late < 0x80000000u;
}

// One half of the click at the head of the queue. True when something went out.
static bool step_click(work_t *click)
{
    if (click->release_owed) {
        if (!pace_edge_open()) {
            return false;
        }
        if (!send_buttons(s_buttons_wire & ~click->mask, 0u)) {
            s_dropped++;
            return false;
        }
        click->release_owed = false;
        if (click->repeats == 0u) {
            work_pop();
        }
        return true;
    }
    if (click->repeats == 0u) {
        work_pop();  // superseded before its first press
        return false;
    }
    if (!click_gap_elapsed() || !pace_edge_open()) {
        return false;
    }
    if (!send_buttons(s_buttons_wire | click->mask, click->hold)) {
        s_dropped++;
        return false;
    }
    click->repeats--;
    if (click->hold == 0u) {
        // Without a hold the release is ours to send, on a later report.
        click->release_owed = true;
        return true;
    }
    // With one, the engine releases the button itself when the hold expires,
    // restoring what was held before, so that is what the sink will have.
    s_buttons_wire &= ~click->mask;
    if (click->repeats == 0u) {
        work_pop();
    } else if (s_ops.slot_clock != NULL) {
        // The next press follows one more hold after this one's release. Both
        // ends count the same link slots, and the command latency (a slot or
        // two) is the same for every press, so the gap the PC sees is the
        // hold, not the hold plus the latency.
        s_click_waiting = true;
        s_click_due = s_ops.slot_clock(s_ops.ctx) + (2u * click->hold);
    }
    return true;
}

static void handle_lock_button(reply_t *reply, const char *name, uint32_t bit, const int32_t *args,
                               uint32_t count)
{
    if (count < 1u) {
        note_accepted();
        emit_value(reply, name, ((s_physical & bit) != 0u) ? 1 : 0);
        return;
    }
    if (args[0] != 0 && args[0] != 1) {
        emit_refusal(reply, name, "badstate");
        return;
    }
    const char *blocked = sink_blocked(s_ops.physical_mask != NULL, false);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }

    const uint32_t previous = s_physical;
    if (args[0] == 1) {
        s_physical |= bit;
    } else {
        s_physical &= ~bit;
    }
    if (s_physical == previous) {
        // As in handle_button.
        note_accepted();
        emit_ack(reply, name, args, count);
        return;
    }
    if (!submit_physical(s_physical, s_axis_locks)) {
        s_physical = previous;  // the queue is full: nothing changed
        emit_refusal(reply, name, "busy");
        return;
    }
    note_accepted();
    emit_ack(reply, name, args, count);
}

// lock_mx(s) and its relatives: `bits` is what the name covers -- both
// directions for the bare axis, one for a `+` or `-` form. 1 sets them and 0
// clears them, leaving every other lock as it was; the frame then carries the
// whole of both sets, exactly as a button lock's does. Bare: 1 only when every
// direction the name covers is locked, so `lock_mx()` answers 0 for an axis
// held in one direction and `lock_mx+()` says which.
static void handle_lock_axis(reply_t *reply, const char *name, uint8_t bits, const int32_t *args,
                             uint32_t count)
{
    if (count < 1u) {
        note_accepted();
        emit_value(reply, name, ((s_axis_locks & bits) == bits) ? 1 : 0);
        return;
    }
    if (args[0] != 0 && args[0] != 1) {
        emit_refusal(reply, name, "badstate");
        return;
    }
    const char *blocked = sink_blocked(s_ops.physical_mask != NULL, false);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }

    const uint8_t previous = s_axis_locks;
    if (args[0] == 1) {
        s_axis_locks = (uint8_t)(s_axis_locks | bits);
    } else {
        s_axis_locks = (uint8_t)(s_axis_locks & (uint8_t)~bits);
    }
    if (s_axis_locks == previous) {
        // As in handle_button: the engine could only ack it with a redundant report.
        note_accepted();
        emit_ack(reply, name, args, count);
        return;
    }
    if (!submit_physical(s_physical, s_axis_locks)) {
        // The queue is full. Rolled back, so the mirror never runs ahead of
        // what will reach the FPGA.
        s_axis_locks = previous;
        emit_refusal(reply, name, "busy");
        return;
    }
    note_accepted();
    emit_ack(reply, name, args, count);
}

// --- pad handlers -----------------------------------------------------------
//
// The held vector is state, exactly as s_buttons is: every setter edits one
// channel and re-sends the whole mask and all seven values. A refusal rolls the
// edit back. A setter that changes nothing is acked without a frame, as an
// unchanged km.left() is -- the FPGA's held state already equals the mirror.

static bool send_absolute(reply_t *reply, const char *name, const int32_t *args, uint32_t count,
                          uint8_t previous_mask, const int16_t previous_values[KMCMD_PAD_CHANNELS])
{
    if (!s_abs_hold_pending && s_abs_mask == previous_mask &&
        memcmp(s_abs_values, previous_values, sizeof(s_abs_values)) == 0) {
        note_accepted();
        emit_ack(reply, name, args, count);
        return true;
    }
    if (s_ops.absolute == NULL || !s_ops.absolute(s_ops.ctx, s_abs_mask, s_abs_values)) {
        s_abs_mask = previous_mask;
        memcpy(s_abs_values, previous_values, sizeof(s_abs_values));
        s_dropped++;
        emit_refusal(reply, name, "busy");
        return false;
    }
    s_abs_hold_pending = false;
    note_accepted();
    emit_ack(reply, name, args, count);
    return true;
}

// pad.lx(v) .. pad.rt(v): hold channel `channel` at v (-32768..32767). Bare:
// answer the held value (0 when released).
static void handle_pad_axis(reply_t *reply, const char *name, uint32_t channel,
                            const int32_t *args, uint32_t count)
{
    if (count < 1u) {
        note_accepted();
        emit_value(reply, name,
                   ((s_abs_mask & (1u << channel)) != 0u) ? s_abs_values[channel] : 0);
        return;
    }
    if (args[0] < -32768 || args[0] > 32767) {
        emit_refusal(reply, name, "badargs");
        return;
    }
    const char *blocked = sink_blocked(s_ops.absolute != NULL, true);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }
    const uint8_t previous_mask = s_abs_mask;
    int16_t previous_values[KMCMD_PAD_CHANNELS];
    memcpy(previous_values, s_abs_values, sizeof(previous_values));
    s_abs_mask |= (uint8_t)(1u << channel);
    s_abs_values[channel] = (int16_t)args[0];
    (void)send_absolute(reply, name, args, count, previous_mask, previous_values);
}

// pad.hat(d): 0..7 are the eight directions clockwise from up; 8 is the null
// (centred) value. Anything else is `badstate`, because the FPGA writes the
// value unclamped and the device's hat has no meaning for it.
static void handle_pad_hat(reply_t *reply, const char *name, const int32_t *args, uint32_t count)
{
    if (count < 1u) {
        note_accepted();
        emit_value(reply, name,
                   ((s_abs_mask & (1u << KMCMD_PAD_HAT)) != 0u) ? s_abs_values[KMCMD_PAD_HAT]
                                                                : KMCMD_PAD_HAT_NULL);
        return;
    }
    if (args[0] < 0 || args[0] > KMCMD_PAD_HAT_NULL) {
        emit_refusal(reply, name, "badstate");
        return;
    }
    const char *blocked = sink_blocked(s_ops.absolute != NULL, true);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }
    const uint8_t previous_mask = s_abs_mask;
    int16_t previous_values[KMCMD_PAD_CHANNELS];
    memcpy(previous_values, s_abs_values, sizeof(previous_values));
    s_abs_mask |= (uint8_t)(1u << KMCMD_PAD_HAT);
    s_abs_values[KMCMD_PAD_HAT] = (int16_t)args[0];
    (void)send_absolute(reply, name, args, count, previous_mask, previous_values);
}

// pad.btn(n, 0|1): button n (1..32) through the same BUTTON_STATE path as
// km.left(); the pad's buttons map as runs exactly like a mouse's.
static void handle_pad_btn(reply_t *reply, const char *name, const int32_t *args, uint32_t count)
{
    if (count < 2u) {
        emit_refusal(reply, name, "badargs");
        return;
    }
    if (args[0] < 1 || args[0] > 32) {
        emit_refusal(reply, name, "nobutton");
        return;
    }
    if (args[1] != 0 && args[1] != 1) {
        emit_refusal(reply, name, "badstate");
        return;
    }
    const char *blocked = sink_blocked(s_ops.buttons != NULL, true);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }
    const uint32_t bit = 1u << (uint32_t)(args[0] - 1);
    const uint32_t wanted = (args[1] == 1) ? (s_buttons | bit) : (s_buttons & ~bit);
    if (wanted == s_buttons_planned) {
        s_buttons = wanted;
        note_accepted();
        emit_ack(reply, name, args, count);
        return;
    }
    if (!submit_buttons(wanted)) {
        emit_refusal(reply, name, "busy");
        return;
    }
    s_buttons = wanted;
    s_buttons_planned = wanted;
    note_accepted();
    emit_ack(reply, name, args, count);
}

// pad.release(): let every channel pass the physical value again -- an
// ABSOLUTE with mask 0. The values are kept so a later setter re-holds one
// channel without disturbing what the others last read.
static void handle_pad_release(reply_t *reply, const char *name, const int32_t *args,
                               uint32_t count)
{
    const char *blocked = sink_blocked(s_ops.absolute != NULL, true);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }
    const uint8_t previous_mask = s_abs_mask;
    int16_t previous_values[KMCMD_PAD_CHANNELS];
    memcpy(previous_values, s_abs_values, sizeof(previous_values));
    s_abs_mask = 0u;
    (void)send_absolute(reply, name, args, count, previous_mask, previous_values);
}

// pad.hold(ms): the sink releases every held channel after `ms`. Our mirror is
// cleared now, as a click with an explicit hold clears s_buttons: the release
// will happen without a command from us, and a mirror that still said "held"
// would ack the next identical setter without a frame.
static void handle_pad_hold(reply_t *reply, const char *name, const int32_t *args, uint32_t count)
{
    if (count < 1u || args[0] < 1) {
        emit_refusal(reply, name, "badargs");
        return;
    }
    const char *blocked = sink_blocked(s_ops.absolute_hold != NULL, true);
    if (blocked != NULL) {
        emit_refusal(reply, name, blocked);
        return;
    }
    if (!s_ops.absolute_hold(s_ops.ctx, (uint32_t)args[0])) {
        s_dropped++;
        emit_refusal(reply, name, "busy");
        return;
    }
    s_abs_mask = 0u;
    s_abs_hold_pending = true;
    note_accepted();
    emit_ack(reply, name, args, count);
}

// --- entry points -----------------------------------------------------------

kmcmd_verdict_t kmcmd_line(const char *line, char *reply, uint32_t reply_size)
{
    reply_t out;
    reply_init(&out, reply, reply_size);

    if (s_mode == KMCMD_MODE_OFF) {
        return KMCMD_NOT_MINE;
    }

    char name[NAME_MAX];
    namespace_t ns = NS_NONE;
    uint32_t args_at = 0u;
    if (!split_call(line, name, &ns, &args_at)) {
        return KMCMD_NOT_MINE;
    }
    s_prefix = (ns == NS_PAD) ? "pad." : "km.";
    find_tag(&line[args_at]);

    const classified_t command = (ns == NS_PAD) ? classify_pad(name) : classify(name);
    if (command.kind == CMD_UNKNOWN) {
        if (ns == NS_NONE) {
            // Shaped like a call but not a name we know and not addressed to
            // us. The console's own dispatch gets it, so a future command
            // there is not shadowed by this parser.
            return KMCMD_NOT_MINE;
        }
        emit_refusal(&out, name, "unknown");
        return KMCMD_HANDLED;
    }
    if (command.kind == CMD_REFUSE) {
        emit_refusal(&out, name, command.reason);
        return KMCMD_HANDLED;
    }

    int32_t args[ARGS_MAX];
    uint32_t count = 0u;
    if (!parse_args(&line[args_at], args, &count)) {
        emit_refusal(&out, name, "badargs");
        return KMCMD_HANDLED;
    }

    switch (command.kind) {
        case CMD_MOVE:
            handle_move(&out, name, args, count);
            break;
        case CMD_BUTTON:
            handle_button(&out, name, command.button, args, count);
            break;
        case CMD_CLICK:
            handle_click(&out, name, args, count);
            break;
        case CMD_WHEEL:
            handle_scroll(&out, name, args, count, false);
            break;
        case CMD_PAN:
            handle_scroll(&out, name, args, count, true);
            break;
        case CMD_LOCK_BUTTON:
            handle_lock_button(&out, name, command.button, args, count);
            break;
        case CMD_LOCK_AXIS:
            handle_lock_axis(&out, name, (uint8_t)command.button, args, count);
            break;
        case CMD_PAD_AXIS:
            handle_pad_axis(&out, name, command.button, args, count);
            break;
        case CMD_PAD_HAT:
            handle_pad_hat(&out, name, args, count);
            break;
        case CMD_PAD_BTN:
            handle_pad_btn(&out, name, args, count);
            break;
        case CMD_PAD_RELEASE:
            handle_pad_release(&out, name, args, count);
            break;
        case CMD_PAD_HOLD:
            handle_pad_hold(&out, name, args, count);
            break;
        case CMD_BUTTONS_STREAM:
            // The MAKCU Python client sends buttons(1) the moment it connects
            // and buttons(0) when it leaves. There is no stream to turn on:
            // the MCU sees reports only as they left for the PC, after locks
            // and injection, which is not what the user's fingers did. Turning
            // off what is already off is honoured; so is asking, with a 0.
            if (count >= 1u && args[0] != 0) {
                emit_refusal(&out, name, "nostream");
                break;
            }
            note_accepted();
            if (count >= 1u) {
                emit_ack(&out, name, args, count);
            } else {
                emit_value(&out, name, 0);
            }
            break;
        case CMD_VERSION:
            note_accepted();
            reply_put(&out, "km.version(hurra-mcxn947 kmcmd 1)");
            if (s_mode == KMCMD_MODE_MAKCU) {
                emit_end(&out);
            }
            break;
        case CMD_ECHO:
            if (count >= 1u) {
                s_echo_off = (args[0] == 0);
            }
            note_accepted();
            // Reported before the new setting takes hold for an enable, and
            // suppressed by it for a disable -- which is what a host toggling
            // echo off expects to see (nothing).
            if (s_mode == KMCMD_MODE_MAKCU && (!s_echo_off || s_tag[0] != '\0')) {
                reply_put(&out, "km.echo(");
                reply_i32(&out, s_echo_off ? 0 : 1);
                reply_put(&out, ")");
                emit_end(&out);
            }
            break;
        default:
            emit_refusal(&out, name, "unknown");
            break;
    }
    return KMCMD_HANDLED;
}

// One bounded step of the move at the head of the queue.
static bool step_move(work_t *move)
{
    if (move->x == 0 && move->y == 0 && move->wheel == 0 && move->pan == 0) {
        work_pop();
        return false;
    }
    if (s_ops.relative == NULL || !pace_motion_open()) {
        return false;
    }

    int32_t cap = move->cap;
    if (cap < 1) {
        cap = KMCMD_STEP_MAX;
    }

    // Snapshot the budget, because a refusing sink must leave every part of it
    // exactly as it found it -- the FPGA's command queue is one deep, so "not
    // now" is routine and must cost nothing.
    const work_t saved = *move;

    int16_t dx = 0;
    int16_t dy = 0;
    take_along_line(move, cap, &dx, &dy);
    // One notch per step. MAKCU documents the wheel as clamped to a single step
    // per command because Windows rejects a multi-step scroll, so the clamp is
    // on the STEP; the remainder stays queued and the total a host asked for
    // still happens.
    const int16_t wheel = take(&move->wheel, 1);
    const int16_t pan = take(&move->pan, 1);

    if (!s_ops.relative(s_ops.ctx, dx, dy, wheel, pan)) {
        *move = saved;
        s_dropped++;
        return false;
    }
    pace_mark(false, 0u, 0u);
    if (move->x == 0 && move->y == 0 && move->wheel == 0 && move->pan == 0) {
        work_pop();
    }
    return true;
}

bool kmcmd_step(void)
{
    pace_observe();
    if (s_work_count == 0u) {
        return false;
    }

    // Only ever the head: what was asked for first goes first, and an entry
    // that is waiting for its report holds back everything behind it.
    work_t *head = work_head();
    switch (head->kind) {
        case WORK_BUTTONS:
            if (!pace_edge_open()) {
                return false;
            }
            if (!send_buttons(head->mask, head->hold)) {
                s_dropped++;
                return false;
            }
            work_pop();
            return true;
        case WORK_PHYSICAL:
            if (s_ops.physical_mask == NULL ||
                !s_ops.physical_mask(s_ops.ctx, head->mask, head->axis_locks)) {
                s_dropped++;
                return false;
            }
            work_pop();
            return true;
        case WORK_CLICK:
            return step_click(head);
        default:
            return step_move(head);
    }
}

bool kmcmd_pending(void)
{
    return s_work_count != 0u;
}

uint32_t kmcmd_pending_counts(void)
{
    uint64_t total = 0u;

    for (uint32_t i = 0u; i < s_work_count; ++i) {
        const work_t *entry = &s_work[(s_work_head + i) % WORK_QUEUE_DEPTH];
        if (entry->kind != WORK_MOVE) {
            continue;
        }
        const int32_t axes[4] = {entry->x, entry->y, entry->wheel, entry->pan};
        for (uint32_t index = 0u; index < 4u; ++index) {
            total += (uint32_t)abs32(axes[index]);
        }
    }
    return (total > UINT32_MAX) ? UINT32_MAX : (uint32_t)total;
}

// Everything that describes a session with the FPGA, as opposed to how the
// console is configured.
static void forget_session(void)
{
    s_work_head = 0u;
    s_work_count = 0u;
    s_click_waiting = false;
    s_click_due = 0u;
    s_paced = false;
    s_emit_slot = 0u;
    s_emit_reports = 0u;
    s_seen_reports = 0u;
    s_emit_shown = false;
    s_emit_is_edge = false;
    s_emit_mask = 0u;
    s_emit_changed = 0u;
    s_buttons = 0u;
    s_buttons_planned = 0u;
    s_buttons_wire = 0u;
    s_physical = 0u;
    s_axis_locks = 0u;
    s_abs_mask = 0u;
    s_abs_hold_pending = false;
    memset(s_abs_values, 0, sizeof(s_abs_values));
}

void kmcmd_set_link(bool up)
{
    if (up) {
        return;
    }
    // The FPGA drops session_active and its RX sequence window with the link,
    // so everything queued and every mask we think we set is void. Replaying
    // them into a fresh session would be a stale move and a stuck button.
    forget_session();
}

void kmcmd_set_mode(kmcmd_mode_t mode)
{
    s_mode = mode;
}

kmcmd_mode_t kmcmd_mode(void)
{
    return s_mode;
}

void kmcmd_set_reports_per_ms(uint32_t reports_per_ms)
{
    s_reports_per_ms = reports_per_ms;
}

void kmcmd_init(const kmcmd_ops_t *ops)
{
    s_ops = *ops;
    s_mode = KMCMD_MODE_OFF;
    s_echo_off = false;
    // The gateware times a hold on its 125 us link slot counter, so 8 to the
    // millisecond whatever the device's speed (see kmcmd.h).
    s_reports_per_ms = 8u;
    forget_session();
    s_accepted = 0u;
    s_refused = 0u;
    s_dropped = 0u;
}

uint32_t kmcmd_accepted(void)
{
    return s_accepted;
}

uint32_t kmcmd_refused(void)
{
    return s_refused;
}

uint32_t kmcmd_dropped(void)
{
    return s_dropped;
}
