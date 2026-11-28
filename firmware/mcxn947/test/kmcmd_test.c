// Host test for src/kmcmd.c -- the KMBox/MAKCU serial command parser.
//
// Like console_test.c this runs with no board attached, and for the same
// reason: kmcmd.c is portable by construction (no MMIO, no TinyUSB, and
// deliberately no injection_wire.h -- see kmcmd.h for why the last one
// matters). The Makefile recipe for this target passes only -Isrc, so a
// wire-header include creeping in breaks the build rather than the product.
//
// What is asserted here is the GRAMMAR and the REFUSALS, not the prose of any
// reply. The grammar is a third-party contract -- existing KMBox/MAKCU host
// tooling is the caller and cannot be changed to suit us -- so every accepted
// spelling in these cases is one a real host is documented to send. The
// refusals matter just as much: this device physically cannot express an
// absolute cursor move, and a parser that accepted one silently would report
// success for motion that never happens.

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "kmcmd.h"

// --- the sink -----------------------------------------------------------------
//
// Stands in for the one-line adapter over inj_session that the integrator
// wires up (kmcmd.h documents it). Records every emitted step so the tests can
// assert on what actually reached the injection layer rather than on what the
// parser said it would do.

#define SINK_MAX 512

typedef struct {
    int16_t dx, dy, wheel, pan;
} step_t;

static step_t g_steps[SINK_MAX];
static uint32_t g_step_count;

static uint32_t g_mask_writes[SINK_MAX];
static uint32_t g_mask_hold[SINK_MAX];
static uint32_t g_mask_count;

static uint32_t g_physical_masks[SINK_MAX];
static uint8_t g_physical_axis_locks[SINK_MAX];
static uint32_t g_physical_count;

static uint8_t g_abs_masks[SINK_MAX];
static int16_t g_abs_values[SINK_MAX][KMCMD_PAD_CHANNELS];
static uint32_t g_abs_count;
static uint32_t g_abs_hold_ms;
static uint32_t g_abs_hold_count;

static bool g_ready;
static kmcmd_device_class_t g_device_class;
// Number of further sink calls that will be refused. The sink is allowed to
// refuse, exactly as the console's writer is: the FPGA has a one-deep command
// queue, so "not now" is a normal answer and must not be retried in a spin.
static uint32_t g_refuse_after;

// Every sink call that was taken, in order: 'R' relative, 'B' buttons,
// 'P' physical mask. What reaches the FPGA is a sequence, and several cases
// below are about nothing else.
static char g_calls[SINK_MAX + 1];
static uint32_t g_call_count;

static void log_call(char kind)
{
    if (g_call_count < SINK_MAX) {
        g_calls[g_call_count++] = kind;
        g_calls[g_call_count] = '\0';
    }
}

static bool sink_relative(void *ctx, int16_t dx, int16_t dy, int16_t wheel, int16_t pan)
{
    (void)ctx;
    if (g_refuse_after == 0u) {
        return false;
    }
    g_refuse_after--;
    log_call('R');
    if (g_step_count < SINK_MAX) {
        g_steps[g_step_count++] = (step_t){dx, dy, wheel, pan};
    }
    return true;
}

static bool sink_buttons(void *ctx, uint32_t mask, uint32_t hold_reports)
{
    (void)ctx;
    if (g_refuse_after == 0u) {
        return false;
    }
    g_refuse_after--;
    log_call('B');
    if (g_mask_count < SINK_MAX) {
        g_mask_hold[g_mask_count] = hold_reports;
        g_mask_writes[g_mask_count++] = mask;
    }
    return true;
}

static bool sink_physical_mask(void *ctx, uint32_t mask, uint8_t axis_locks)
{
    (void)ctx;
    if (g_refuse_after == 0u) {
        return false;
    }
    g_refuse_after--;
    log_call('P');
    if (g_physical_count < SINK_MAX) {
        g_physical_axis_locks[g_physical_count] = axis_locks;
        g_physical_masks[g_physical_count++] = mask;
    }
    return true;
}

static bool sink_ready(void *ctx)
{
    (void)ctx;
    return g_ready;
}

static bool sink_absolute(void *ctx, uint8_t mask, const int16_t normalized[KMCMD_PAD_CHANNELS])
{
    (void)ctx;
    if (g_refuse_after == 0u) {
        return false;
    }
    g_refuse_after--;
    if (g_abs_count < SINK_MAX) {
        g_abs_masks[g_abs_count] = mask;
        memcpy(g_abs_values[g_abs_count], normalized, sizeof(g_abs_values[0]));
        g_abs_count++;
    }
    return true;
}

static bool sink_absolute_hold(void *ctx, uint32_t ms)
{
    (void)ctx;
    if (g_refuse_after == 0u) {
        return false;
    }
    g_refuse_after--;
    g_abs_hold_ms = ms;
    g_abs_hold_count++;
    return true;
}

static kmcmd_device_class_t sink_device_class(void *ctx)
{
    (void)ctx;
    return g_device_class;
}

// The link's slot count, as the test sets it: one tick per 125 us.
static uint32_t g_slot_now;

static uint32_t sink_slot_clock(void *ctx)
{
    (void)ctx;
    return g_slot_now;
}

// Reports of the commanded layout the FPGA has been seen to hand the PC.
static uint32_t g_reports;

static uint32_t sink_reports_seen(void *ctx)
{
    (void)ctx;
    return g_reports;
}

// What the most recent of them showed, when the test says the sink can tell.
static bool g_report_known;
static uint32_t g_report_buttons;
static bool g_report_motion;

static bool sink_report_state(void *ctx, uint32_t *buttons, bool *motion)
{
    (void)ctx;
    *buttons = g_report_buttons;
    *motion = g_report_motion;
    return g_report_known;
}

// One more report has reached the PC, showing these buttons and this much.
static void report_seen(uint32_t buttons, bool motion)
{
    g_report_buttons = buttons;
    g_report_motion = motion;
    g_reports++;
}

static char g_reply[KMCMD_REPLY_MAX];

static void setup(void)
{
    memset(g_steps, 0, sizeof(g_steps));
    g_step_count = 0u;
    memset(g_mask_writes, 0, sizeof(g_mask_writes));
    memset(g_mask_hold, 0, sizeof(g_mask_hold));
    g_mask_count = 0u;
    memset(g_physical_masks, 0, sizeof(g_physical_masks));
    memset(g_physical_axis_locks, 0, sizeof(g_physical_axis_locks));
    g_physical_count = 0u;
    memset(g_abs_masks, 0, sizeof(g_abs_masks));
    memset(g_abs_values, 0, sizeof(g_abs_values));
    g_abs_count = 0u;
    g_abs_hold_ms = 0u;
    g_abs_hold_count = 0u;
    g_ready = true;
    g_device_class = KMCMD_DEVICE_MOUSE;
    g_refuse_after = 0xFFFFFFFFu;
    g_slot_now = 1000u;
    g_reports = 0u;
    g_report_known = false;
    g_report_buttons = 0u;
    g_report_motion = false;
    g_call_count = 0u;
    g_calls[0] = '\0';
    memset(g_reply, 0, sizeof(g_reply));

    const kmcmd_ops_t ops = {
        .relative = sink_relative,
        .buttons = sink_buttons,
        .physical_mask = sink_physical_mask,
        .absolute = sink_absolute,
        .absolute_hold = sink_absolute_hold,
        .ready = sink_ready,
        .device_class = sink_device_class,
        .slot_clock = sink_slot_clock,
        .ctx = NULL,
    };
    kmcmd_init(&ops);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
}

static kmcmd_verdict_t line(const char *text)
{
    memset(g_reply, 0, sizeof(g_reply));
    return kmcmd_line(text, g_reply, sizeof(g_reply));
}

static bool replied(const char *needle)
{
    return strstr(g_reply, needle) != NULL;
}

// Drain the whole pending budget, with a bound so a parser that never
// finishes fails as a hang here rather than in the foreground loop.
static uint32_t drain(void)
{
    uint32_t iterations = 0u;
    while (kmcmd_pending() && iterations < 4096u) {
        (void)kmcmd_step();
        iterations++;
    }
    assert(!kmcmd_pending());
    return iterations;
}

static int32_t total_dx(void)
{
    int32_t sum = 0;
    for (uint32_t i = 0u; i < g_step_count; ++i) {
        sum += g_steps[i].dx;
    }
    return sum;
}

static int32_t total_dy(void)
{
    int32_t sum = 0;
    for (uint32_t i = 0u; i < g_step_count; ++i) {
        sum += g_steps[i].dy;
    }
    return sum;
}

// --- before anything is wired -------------------------------------------------

// The console lives in the image and is reachable before the injection session
// is brought up, so an operator can enable this parser before kmcmd_init() has
// ever run. Every default therefore has to be correct as ZERO-INITIALISED BSS,
// not merely after init. This case must run before any other -- it is the only
// point at which the pre-init state is observable.
//
// The subtle one is the echo flag. Pre-init every SETTER refuses with `nosink`,
// and a refusal is audible whatever echo says, so the ACK branch looks
// unreachable. A bare GETTER is the exception: a query needs no link and so
// takes the reply path, which means a `true`-by-default flag stored as `s_echo`
// would read false here and answer a MAKCU host with silence -- and a MAKCU
// host waits for `>>>`. The flag is therefore stored inverted.
static void test_defaults_are_correct_before_init(void)
{
    char reply[KMCMD_REPLY_MAX];

    // Mode zero must be OFF, so an unwired parser cannot swallow console lines.
    assert(kmcmd_mode() == KMCMD_MODE_OFF);
    memset(reply, 0, sizeof(reply));
    assert(kmcmd_line("km.move(1,1)", reply, sizeof(reply)) == KMCMD_NOT_MINE);

    kmcmd_set_mode(KMCMD_MODE_MAKCU);

    // Switched on but with nothing bound: the refusal must still be audible.
    memset(reply, 0, sizeof(reply));
    assert(kmcmd_line("km.move(1,1)", reply, sizeof(reply)) == KMCMD_HANDLED);
    assert(strstr(reply, "!") != NULL);

    memset(reply, 0, sizeof(reply));
    assert(kmcmd_line("km.version()", reply, sizeof(reply)) == KMCMD_HANDLED);
    assert(strstr(reply, ">>>") != NULL);

    // The getter. Silence here is a hung host, not a quiet one.
    memset(reply, 0, sizeof(reply));
    assert(kmcmd_line("km.left()", reply, sizeof(reply)) == KMCMD_HANDLED);
    assert(strstr(reply, ">>>") != NULL);

    // And a click with a hold must refuse rather than guess a report rate,
    // because an uninitialised rate is zero and there is no honest conversion.
    memset(reply, 0, sizeof(reply));
    assert(kmcmd_line("km.click(1,1,50)", reply, sizeof(reply)) == KMCMD_HANDLED);
    assert(strstr(reply, "!") != NULL);

    assert(!kmcmd_pending());
    assert(!kmcmd_step());
}

// --- what is and is not ours --------------------------------------------------

// The console still has to work. A line that is not a km command must fall
// through untouched so `stats` keeps reaching its own handler.
static void test_non_km_lines_fall_through(void)
{
    setup();
    assert(line("stats") == KMCMD_NOT_MINE);
    assert(line("help") == KMCMD_NOT_MINE);
    assert(line("") == KMCMD_NOT_MINE);
    assert(line("cpu1halt") == KMCMD_NOT_MINE);
    // Looks like a call but is not a name we know: not ours either, so the
    // console can give its own "unknown command" answer.
    assert(line("frobnicate(1)") == KMCMD_NOT_MINE);
    assert(g_step_count == 0u);
}

// MAKCU documents the `km.` prefix as optional on input ("commands sent to the
// device begin with a dot and close with a parenthesis -- the km. prefix is
// optional"); every KMBox host library sends it. Accepting both is what makes
// one parser serve both.
static void test_prefix_is_optional(void)
{
    setup();
    assert(line("km.move(3,4)") == KMCMD_HANDLED);
    assert(drain() > 0u);
    assert(total_dx() == 3 && total_dy() == 4);

    setup();
    assert(line("move(3,4)") == KMCMD_HANDLED);
    drain();
    assert(total_dx() == 3 && total_dy() == 4);

    // MAKCU's own example is `.move(1,1,)` -- leading dot, trailing comma.
    setup();
    assert(line(".move(1,1,)") == KMCMD_HANDLED);
    drain();
    assert(total_dx() == 1 && total_dy() == 1);
}

// A km.-prefixed name we do not know is unambiguously meant for us, so it must
// be refused here rather than handed back to the console to call "unknown
// command". The distinction matters to a host: one means "wrong device", the
// other means "this device, unsupported command".
static void test_unknown_km_command_is_refused_not_passed_on(void)
{
    setup();
    assert(line("km.nosuchthing(1)") == KMCMD_HANDLED);
    assert(replied("!"));
    assert(kmcmd_refused() == 1u);
}

static void test_whitespace_and_signs(void)
{
    setup();
    // MAKCU's documented sample has a space after the comma.
    assert(line("km.move(10, -5)") == KMCMD_HANDLED);
    drain();
    assert(total_dx() == 10 && total_dy() == -5);

    setup();
    assert(line("  km.move( +7 , -8 )  ") == KMCMD_HANDLED);
    drain();
    assert(total_dx() == 7 && total_dy() == -8);
}

static void test_malformed_lines_are_refused(void)
{
    setup();
    assert(line("km.move(1") == KMCMD_HANDLED);  // unterminated
    assert(replied("!"));
    assert(g_step_count == 0u);

    setup();
    assert(line("km.move(1,x)") == KMCMD_HANDLED);  // non-numeric argument
    assert(replied("!"));
    assert(g_step_count == 0u);

    setup();
    assert(line("km.move()") == KMCMD_HANDLED);  // move needs two arguments
    assert(replied("!"));
    assert(g_step_count == 0u);
}

// --- movement -----------------------------------------------------------------

// The whole point. km.move(dx,dy) is a one-shot displacement, and the mapped
// X/Y field is int8 with logical range +/-127 (inj_session.c boot_mouse_entries),
// so a 300-count move cannot ride on one report -- the engine would reject the
// field on overflow and pass the report through unmodified, losing the move
// silently. It has to arrive as several bounded steps that sum to the request.
static void test_large_move_is_split_and_sums_exactly(void)
{
    setup();
    assert(line("km.move(300,-450)") == KMCMD_HANDLED);
    assert(kmcmd_pending());
    drain();

    assert(g_step_count > 1u);
    assert(total_dx() == 300);
    assert(total_dy() == -450);
    for (uint32_t i = 0u; i < g_step_count; ++i) {
        const int16_t dx = g_steps[i].dx;
        const int16_t dy = g_steps[i].dy;
        assert(dx <= (int16_t)KMCMD_STEP_MAX && dx >= -(int16_t)KMCMD_STEP_MAX);
        assert(dy <= (int16_t)KMCMD_STEP_MAX && dy >= -(int16_t)KMCMD_STEP_MAX);
    }
}

// Motion needs `relative`. A sink with buttons but no relative used to pass
// motion_blocked(), which only refused when ALL THREE ops were absent, so the
// host got an ACK for a budget kmcmd_step() would never drain.
static void test_move_is_refused_when_only_buttons_are_wired(void)
{
    char reply[KMCMD_REPLY_MAX];
    const kmcmd_ops_t buttons_only = {
        .relative = NULL,
        .buttons = sink_buttons,
        .physical_mask = NULL,
        .ready = sink_ready,
        .ctx = NULL,
    };

    kmcmd_init(&buttons_only);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    kmcmd_set_link(true);

    memset(reply, 0, sizeof(reply));
    assert(kmcmd_line("km.move(10,10)", reply, sizeof(reply)) == KMCMD_HANDLED);
    assert(strstr(reply, "!") != NULL);
    assert(kmcmd_pending_counts() == 0u);
}

// A keyboard or a pad on TARGET: every mouse command is refused as `nomouse`,
// and that beats `notready` -- waiting will not make a keyboard a mouse. Nothing
// is queued, so no budget survives to land later.
static void test_mouse_commands_are_refused_on_a_device_with_no_mouse(void)
{
    setup();
    g_device_class = KMCMD_DEVICE_NONE;
    g_ready = false;

    const char *commands[] = {
        "km.move(10,10)", "km.wheel(1)", "km.left(1)",    "km.click(1)",
        "km.lock_ml(1)",  "km.lock_mx(1)", "km.lock_my-(1)",
    };
    for (size_t i = 0u; i < sizeof(commands) / sizeof(commands[0]); ++i) {
        assert(line(commands[i]) == KMCMD_HANDLED);
        assert(replied("nomouse"));
    }
    assert(kmcmd_pending_counts() == 0u);
    drain();
    assert(g_step_count == 0u && g_mask_count == 0u && g_physical_count == 0u);
}

// An unwired op still says `nosink`: that is a build problem, and the more
// specific answer.
static void test_nosink_beats_nomouse(void)
{
    char reply[KMCMD_REPLY_MAX];
    const kmcmd_ops_t buttons_only = {
        .buttons = sink_buttons,
        .ready = sink_ready,
        .device_class = sink_device_class,
    };
    g_device_class = KMCMD_DEVICE_NONE;
    kmcmd_init(&buttons_only);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    memset(reply, 0, sizeof(reply));
    assert(kmcmd_line("km.move(10,10)", reply, sizeof(reply)) == KMCMD_HANDLED);
    assert(strstr(reply, "nosink") != NULL);
    g_device_class = KMCMD_DEVICE_MOUSE;
}

// kmcmd_pending() answers yes/no, which cannot distinguish a budget that is
// draining from one that is not draining at all. The magnitude can, so stats
// reports it.
static void test_pending_counts_tracks_the_undrained_budget(void)
{
    setup();
    assert(kmcmd_pending_counts() == 0u);

    line("km.move(300,-450)");
    assert(kmcmd_pending_counts() == 750u);

    (void)kmcmd_step();
    assert(kmcmd_pending_counts() < 750u);

    drain();
    assert(kmcmd_pending_counts() == 0u);

    // Every axis contributes, or a stalled wheel would read as an idle link.
    line("km.wheel(7)");
    assert(kmcmd_pending_counts() == 7u);
}

// One step per call, never a loop that empties the budget in one go. The
// foreground loop also runs link_poll() and ERR051588 recovery; a drain that
// ran to completion inside one call would starve them for the length of the
// move. Same argument console.c makes for bounding console_flood_step().
static void test_step_emits_at_most_one_relative_per_call(void)
{
    setup();
    line("km.move(300,0)");
    (void)kmcmd_step();
    assert(g_step_count == 1u);
    (void)kmcmd_step();
    assert(g_step_count == 2u);
}

// A small move fits in one report and must not be split -- splitting it would
// turn a 5-count flick into several, each on a different report.
static void test_small_move_is_one_step(void)
{
    setup();
    line("km.move(5,-5)");
    assert(kmcmd_step());
    assert(g_step_count == 1u);
    assert(g_steps[0].dx == 5 && g_steps[0].dy == -5);
    assert(!kmcmd_pending());
}

// MAKCU's move() takes an optional segment count (default 1, ceiling 512).
// We honour it as a *minimum* number of steps: it can only ever subdivide
// further, never coarsen past the field bound the split exists to respect.
static void test_segments_subdivide(void)
{
    setup();
    line("km.move(40,0,8)");
    drain();
    assert(g_step_count >= 8u);
    assert(total_dx() == 40);
}

// The segment count is a minimum whatever the distance divides into. Ten
// counts in six segments used to be two counts a step, and five steps.
static void test_a_segment_count_is_a_minimum(void)
{
    static const struct {
        const char *line;
        uint32_t fewest;
        int32_t dx;
    } cases[] = {
        {"km.move(10,0,6)", 6u, 10},
        {"km.move(100,0,8)", 8u, 100},
        {"km.move(-7,0,3)", 3u, -7},
        {"km.move(500,0,250)", 250u, 500},
        {"km.move(3,0,8)", 3u, 3},  // shorter than its count: a count a step
    };
    for (uint32_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        assert(line(cases[i].line) == KMCMD_HANDLED);
        drain();
        assert(g_step_count >= cases[i].fewest);
        assert(total_dx() == cases[i].dx);
    }
}

// The widest move there is, in segments: the step size is worked out without
// adding to a distance that is already INT32_MAX. (Built with a compiler that
// traps signed overflow, this test stopped there.)
static void test_the_widest_move_in_segments_does_not_overflow(void)
{
    setup();
    assert(line("km.move(2147483647,-2147483647,512)") == KMCMD_HANDLED);
    assert(replied("km.move(2147483647,-2147483647,512)"));
    assert(kmcmd_step());
    assert(g_steps[0].dx == KMCMD_STEP_MAX && g_steps[0].dy == -KMCMD_STEP_MAX);
}

// A move is walked along the straight line to its end, whether it is split
// by a segment count or by the 64 counts a report can carry. After every step
// the cursor is within half a count of that line. It used to take the step
// cap from both axes at once, so (100,50) ran diagonally to (50,50) and then
// sideways -- 22 counts off the line it was asked for.
static void test_a_move_walks_the_straight_line(void)
{
    static const struct {
        const char *line;
        int32_t dx;
        int32_t dy;
    } cases[] = {
        {"km.move(100,50,10)", 100, 50},
        {"km.move(300,100)", 300, 100},
        {"km.move(-33,100,10)", -33, 100},
        {"km.move(1000,-7)", 1000, -7},
        {"km.move(5,400,512)", 5, 400},
        {"km.move(300,73,512)", 300, 73},
        {"km.move(-64,64)", -64, 64},
        {"km.move(0,-200,7)", 0, -200},
    };
    for (uint32_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        assert(line(cases[i].line) == KMCMD_HANDLED);
        drain();
        int32_t x = 0;
        int32_t y = 0;
        const int32_t dx = cases[i].dx;
        const int32_t dy = cases[i].dy;
        const int32_t wide = (dx < 0) ? -dx : dx;
        const int32_t tall = (dy < 0) ? -dy : dy;
        const int32_t longer = (wide > tall) ? wide : tall;
        for (uint32_t step = 0u; step < g_step_count; ++step) {
            x += g_steps[step].dx;
            y += g_steps[step].dy;
            // The cross product of (end) and (here), over the longer side of
            // the move, is how far `here` is from the line along the shorter
            // axis. Half a count, doubled to stay in whole numbers.
            const int32_t cross = 2 * ((x * dy) - (y * dx));
            assert(cross <= longer && cross >= -longer);
            assert(g_steps[step].dx <= KMCMD_STEP_MAX && g_steps[step].dx >= -KMCMD_STEP_MAX);
            assert(g_steps[step].dy <= KMCMD_STEP_MAX && g_steps[step].dy >= -KMCMD_STEP_MAX);
        }
        assert(x == dx && y == dy);
    }
}

// Bezier control points are accepted (a real MAKCU host sends them) but the
// path is not curved: we have no cursor position to curve around, and the
// contract has no way to express one. Accepting the arguments and walking a
// straight line is the honest reading -- the displacement is exactly right and
// only the shape of the path differs, which nothing downstream can observe.
static void test_bezier_arguments_are_accepted_as_a_straight_line(void)
{
    setup();
    assert(line("km.move(100,50,8,40,25,80,10)") == KMCMD_HANDLED);
    drain();
    assert(total_dx() == 100);
    assert(total_dy() == 50);
}

// Constraint that cannot be engineered around: the wire's motion command is
// RELATIVE (additive). There is no absolute-position command, and nothing on
// this link ever reports where the cursor is -- so moveto() and getpos() are
// not approximable. They must fail loudly.
static void test_absolute_move_is_refused(void)
{
    setup();
    assert(line("km.moveto(640,360)") == KMCMD_HANDLED);
    assert(replied("!"));
    assert(g_step_count == 0u);
    assert(!kmcmd_pending());
    assert(kmcmd_refused() == 1u);

    setup();
    assert(line("km.getpos()") == KMCMD_HANDLED);
    assert(replied("!"));
}

// --- the ready gate -----------------------------------------------------------

// gateware.py's command_fresh gates every RELATIVE on
// link_ready & session_active & map_store.active_valid & matching generation.
// Queueing motion before a map is committed would be motion that is silently
// dropped by the FPGA, so the refusal has to happen here where a host can see
// it.
static void test_motion_before_the_map_is_committed_is_refused(void)
{
    setup();
    g_ready = false;
    assert(line("km.move(10,10)") == KMCMD_HANDLED);
    assert(replied("!"));
    assert(!kmcmd_pending());
    assert(g_step_count == 0u);

    // And it works again once the session is up, without needing a re-init.
    g_ready = true;
    assert(line("km.move(10,10)") == KMCMD_HANDLED);
    drain();
    assert(total_dx() == 10);
}

// A sink that says "not now" is normal -- the FPGA's command queue is one deep.
// The budget must survive so the move completes on later calls, and the step
// must not spin.
static void test_a_refusing_sink_does_not_lose_the_budget(void)
{
    setup();
    line("km.move(100,0)");
    g_refuse_after = 0u;
    assert(!kmcmd_step());
    assert(g_step_count == 0u);
    assert(kmcmd_pending());
    assert(kmcmd_dropped() == 1u);

    g_refuse_after = 0xFFFFFFFFu;
    drain();
    assert(total_dx() == 100);
}

// A link that drops takes the FPGA's session and RX window with it, so every
// queued count is void. Carrying it over would replay a stale move into a
// fresh session.
static void test_link_loss_discards_the_budget(void)
{
    setup();
    line("km.move(400,400)");
    assert(kmcmd_pending());
    kmcmd_set_link(false);
    assert(!kmcmd_pending());
    assert(g_step_count == 0u);
}

// --- buttons ------------------------------------------------------------------

// The form every KMBox host library sends: km.left(1) down, km.left(0) up.
static void test_button_state_commands(void)
{
    setup();
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(g_mask_count == 1u);
    assert(g_mask_writes[0] == KMCMD_BUTTON_LEFT);

    assert(line("km.right(1)") == KMCMD_HANDLED);
    assert(g_mask_count == 2u);
    // The mask is state, not an event: pressing right while left is held must
    // leave left held.
    assert(g_mask_writes[1] == (KMCMD_BUTTON_LEFT | KMCMD_BUTTON_RIGHT));

    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(g_mask_writes[2] == KMCMD_BUTTON_RIGHT);

    assert(line("km.middle(1)") == KMCMD_HANDLED);
    assert(g_mask_writes[3] == (KMCMD_BUTTON_RIGHT | KMCMD_BUTTON_MIDDLE));

    assert(line("km.side1(1)") == KMCMD_HANDLED);
    assert(line("km.side2(1)") == KMCMD_HANDLED);
    assert(g_mask_writes[5] ==
           (KMCMD_BUTTON_RIGHT | KMCMD_BUTTON_MIDDLE | KMCMD_BUTTON_SIDE1 | KMCMD_BUTTON_SIDE2));
}

// A setter that leaves the mask as it is is acknowledged but sends no frame:
// the engine could only ack it with a redundant report.
static void test_unchanged_button_state_is_acked_without_a_frame(void)
{
    setup();
    assert(line("km.left(0)") == KMCMD_HANDLED);  // already released
    assert(g_mask_count == 0u);
    assert(strstr(g_reply, "(!") == NULL);

    line("km.left(1)");
    assert(g_mask_count == 1u);
    assert(line("km.left(1)") == KMCMD_HANDLED);  // already pressed
    assert(g_mask_count == 1u);
    assert(strstr(g_reply, "(!") == NULL);
}

static void test_unchanged_button_lock_is_acked_without_a_frame(void)
{
    setup();
    assert(line("km.lock_ml(0)") == KMCMD_HANDLED);  // never locked
    assert(g_physical_count == 0u);
    assert(strstr(g_reply, "(!") == NULL);

    line("km.lock_ml(1)");
    assert(g_physical_count == 1u);
    assert(line("km.lock_ml(1)") == KMCMD_HANDLED);
    assert(g_physical_count == 1u);
    assert(strstr(g_reply, "(!") == NULL);
}

// MAKCU documents state 2 as "silent_release": zero the state without emitting
// a frame. Our equivalent is to clear the bit locally and send nothing, so the
// next real report carries the change.
static void test_silent_release_does_not_emit(void)
{
    setup();
    line("km.left(1)");
    const uint32_t before = g_mask_count;
    assert(line("km.left(2)") == KMCMD_HANDLED);
    assert(g_mask_count == before);
    // But the state really did clear: pressing right must not resurrect left.
    line("km.right(1)");
    assert(g_mask_writes[g_mask_count - 1u] == KMCMD_BUTTON_RIGHT);
}

// State 2 only cleared our copy of the mask; the engine still holds the
// button. The explicit release that follows must therefore reach the sink,
// even though kmcmd's own state already reads "released".
static void test_release_after_silent_release_still_emits(void)
{
    setup();
    line("km.left(1)");
    line("km.left(2)");
    const uint32_t before = g_mask_count;
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(g_mask_count == before + 1u);
    assert(g_mask_writes[g_mask_count - 1u] == 0u);
    assert(strstr(g_reply, "(!") == NULL);
}

// A bare getter. MAKCU returns a lock indicator here; we answer with what we
// actually know -- our own injected state -- and must not emit a frame.
static void test_button_query_does_not_emit(void)
{
    setup();
    line("km.left(1)");
    const uint32_t before = g_mask_count;
    assert(line("km.left()") == KMCMD_HANDLED);
    assert(g_mask_count == before);
    assert(g_reply[0] != '\0');
}

// km.click(button[,count]) -- button 1..5. Each click has to be a press on one
// report and a release on a later one; collapsing them into a single mask write
// would be a press the PC never sees end.
static void test_click_presses_and_releases(void)
{
    setup();
    assert(line("km.click(1)") == KMCMD_HANDLED);
    drain();
    assert(g_mask_count >= 2u);
    assert(g_mask_writes[0] == KMCMD_BUTTON_LEFT);
    assert(g_mask_writes[1] == 0u);

    setup();
    assert(line("km.click(2,3)") == KMCMD_HANDLED);
    drain();
    uint32_t presses = 0u;
    for (uint32_t i = 0u; i < g_mask_count; ++i) {
        if (g_mask_writes[i] == KMCMD_BUTTON_RIGHT) {
            presses++;
        }
    }
    assert(presses == 3u);
    // Ends released. A click that left the button down would be a stuck button
    // on the PC with no further command coming.
    assert(g_mask_writes[g_mask_count - 1u] == 0u);
}

// BUTTON_STATE carries hold_reports (u16), so a requested hold has somewhere
// real to go. The conversion needs a report rate, and this module has no clock,
// so the rate is an explicit setting rather than a guess -- see kmcmd.h.
static void test_click_delay_becomes_hold_reports(void)
{
    setup();
    kmcmd_set_reports_per_ms(8u);  // 8 kHz High Speed, per CLAUDE.md
    assert(line("km.click(1,1,50)") == KMCMD_HANDLED);
    drain();
    assert(g_mask_writes[0] == KMCMD_BUTTON_LEFT);
    assert(g_mask_hold[0] == 400u);  // 50 ms * 8 reports/ms
}

// hold_reports is u16 on the wire. A host asking for a minute of hold must be
// clamped, not wrapped -- a wrap would turn a long hold into a short one.
static void test_click_hold_is_clamped_not_wrapped(void)
{
    setup();
    kmcmd_set_reports_per_ms(8u);
    line("km.click(1,1,60000)");  // 480000 reports, far past u16
    drain();
    assert(g_mask_hold[0] == 65535u);
}

// Step until nothing more comes out, with the slot clock standing still.
static void step_until_idle(void)
{
    uint32_t iterations = 0u;
    while (kmcmd_step() && iterations < 4096u) {
        iterations++;
    }
    assert(iterations < 4096u);
}

// km.click(b,n,ms): n presses of `ms`, with `ms` between a release and the next
// press. The FPGA times each hold; kmcmd spaces the presses on the link's slot
// clock, 2 x hold apart. Before the clock existed this answered `noclock`.
static void test_repeated_timed_click_spaces_presses_on_the_slot_clock(void)
{
    setup();
    assert(line("km.click(1,2,20)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.click(1,2,20)\r\n>>>") == 0);

    step_until_idle();
    assert(g_mask_count == 1u);
    assert(g_mask_writes[0] == KMCMD_BUTTON_LEFT);
    assert(g_mask_hold[0] == 160u);  // 20 ms at 8 ticks per ms
    // The second press is owed, and is not sent early.
    assert(kmcmd_pending());

    g_slot_now += 319u;  // one tick short of hold + gap
    step_until_idle();
    assert(g_mask_count == 1u);
    assert(kmcmd_pending());

    g_slot_now += 1u;
    step_until_idle();
    assert(g_mask_count == 2u);
    assert(g_mask_writes[1] == KMCMD_BUTTON_LEFT);
    assert(g_mask_hold[1] == 160u);
    // The engine releases the last press itself: nothing further is owed, and
    // no release frame of ours cuts a hold short.
    assert(!kmcmd_pending());
    g_slot_now += 100000u;
    step_until_idle();
    assert(g_mask_count == 2u);
}

// The slot counter wraps every 149 hours. A gap that spans the wrap still ends
// when it should, and not 149 hours later or at once.
static void test_repeated_timed_click_gap_spans_the_slot_clock_wrap(void)
{
    setup();
    g_slot_now = 0xFFFFFF00u;
    assert(line("km.click(1,3,20)") == KMCMD_HANDLED);
    step_until_idle();
    assert(g_mask_count == 1u);

    g_slot_now = 0xFFFFFFFFu;  // 255 ticks in: not due
    step_until_idle();
    assert(g_mask_count == 1u);
    g_slot_now = 0x0000003Fu;  // 319 ticks in, past the wrap: not due
    step_until_idle();
    assert(g_mask_count == 1u);
    g_slot_now = 0x00000040u;  // 320 ticks in
    step_until_idle();
    assert(g_mask_count == 2u);
    assert(kmcmd_pending());  // the third press is still owed

    g_slot_now += 320u;
    step_until_idle();
    assert(g_mask_count == 3u);
    assert(!kmcmd_pending());
}

// Commands leave in the order they were asked for, so a move asked for while a
// repeated click is still running follows its last press and does not land in
// the middle of the run.
static void test_a_move_asked_for_during_a_repeated_click_follows_it(void)
{
    setup();
    assert(line("km.click(1,2,20)") == KMCMD_HANDLED);
    step_until_idle();
    assert(g_mask_count == 1u);

    assert(line("km.move(10,-3)") == KMCMD_HANDLED);
    assert(!replied("!"));
    step_until_idle();
    assert(g_step_count == 0u);
    assert(g_mask_count == 1u);

    g_slot_now += 320u;
    step_until_idle();
    assert(g_mask_count == 2u);
    assert(g_step_count == 1u);
    assert(g_steps[0].dx == 10 && g_steps[0].dy == -3);
    assert(!kmcmd_pending());
}

// Without the clock there is still no honest way to space the presses, and the
// answer is the same one token as before. A single timed click and an untimed
// repeat never needed it.
static void test_repeated_timed_click_without_a_clock_is_refused(void)
{
    setup();
    const kmcmd_ops_t no_clock = {
        .relative = sink_relative,
        .buttons = sink_buttons,
        .physical_mask = sink_physical_mask,
        .ready = sink_ready,
        .device_class = sink_device_class,
        .ctx = NULL,
    };
    kmcmd_init(&no_clock);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);

    assert(line("km.click(1,2,20)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.click(!noclock)\r\n>>>") == 0);
    assert(!kmcmd_pending());
    assert(g_mask_count == 0u);

    assert(line("km.click(1,1,20)") == KMCMD_HANDLED);
    assert(!replied("!"));
    step_until_idle();
    assert(g_mask_count == 1u && g_mask_hold[0] == 160u);

    assert(line("km.click(1,2)") == KMCMD_HANDLED);
    assert(!replied("!"));
    // A repeat with a zero hold is the untimed form too.
    assert(line("km.click(1,2,0)") == KMCMD_HANDLED);
    assert(!replied("!"));
}

// A new click replaces one still repeating, and a link drop forgets it: the
// FPGA's own hold died with the session, so the presses still owed are void.
static void test_a_repeating_click_is_superseded_and_dropped_with_the_link(void)
{
    setup();
    assert(line("km.click(1,5,20)") == KMCMD_HANDLED);
    step_until_idle();
    assert(g_mask_count == 1u);

    // Superseded: the right button goes down at once, not after the left's gap.
    assert(line("km.click(2,1,20)") == KMCMD_HANDLED);
    step_until_idle();
    assert(g_mask_count == 2u);
    assert(g_mask_writes[1] == KMCMD_BUTTON_RIGHT);
    assert(!kmcmd_pending());

    assert(line("km.click(1,5,20)") == KMCMD_HANDLED);
    step_until_idle();
    assert(g_mask_count == 3u);
    assert(kmcmd_pending());
    kmcmd_set_link(false);
    assert(!kmcmd_pending());
    g_slot_now += 100000u;
    step_until_idle();
    assert(g_mask_count == 3u);
}

// --- order ---------------------------------------------------------------------

// The MAKCU Python client's click() is a press line and a release line with
// nothing between them, so both reach the console in one read. The release
// used to find the sink's one slot still holding the press, was answered
// `busy`, and was never sent: the button stayed down.
static void test_a_release_right_behind_its_press_waits_and_goes_out(void)
{
    setup();
    g_refuse_after = 1u;  // the sink's one slot: free once, then taken
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(1)\r\n>>>") == 0);
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(0)\r\n>>>") == 0);
    assert(g_mask_count == 1u && g_mask_writes[0] == KMCMD_BUTTON_LEFT);
    assert(kmcmd_pending());

    g_refuse_after = 0xFFFFFFFFu;  // the slot frees on the next link slot
    step_until_idle();
    assert(g_mask_count == 2u && g_mask_writes[1] == 0u);
    assert(!kmcmd_pending());
}

// A drag is a press, ALL of a move, then the release. The release used to go
// to the sink the moment it was typed, ahead of whatever was left of the move.
static void test_a_release_follows_all_of_the_move_asked_for_before_it(void)
{
    setup();
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(line("km.move(300,0)") == KMCMD_HANDLED);
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(!replied("!"));
    step_until_idle();
    // 300 counts are five steps of at most 64.
    assert(strcmp(g_calls, "BRRRRRB") == 0);
    assert(g_mask_writes[0] == KMCMD_BUTTON_LEFT && g_mask_writes[1] == 0u);
    int32_t total = 0;
    for (uint32_t i = 0u; i < g_step_count; ++i) {
        total += g_steps[i].dx;
    }
    assert(total == 300);
}

// And motion asked for after an edge is a different move: it does not join
// the one in front of that edge.
static void test_moves_either_side_of_an_edge_stay_either_side(void)
{
    setup();
    assert(line("km.move(10,0)") == KMCMD_HANDLED);
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(line("km.move(0,20)") == KMCMD_HANDLED);
    assert(line("km.move(0,5)") == KMCMD_HANDLED);  // joins the move behind the press
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);
    assert(kmcmd_pending_counts() == 35u);
    step_until_idle();
    assert(strcmp(g_calls, "RBRP") == 0);
    assert(g_steps[0].dx == 10 && g_steps[0].dy == 0);
    assert(g_steps[1].dx == 0 && g_steps[1].dy == 25);
}

// `busy` now means one thing: thirty-two commands are already waiting. The
// command is not taken, and nothing about the state it would have set changes.
static void test_busy_is_only_a_full_queue(void)
{
    setup();
    g_refuse_after = 0u;  // nothing drains
    for (uint32_t i = 0u; i < 32u; ++i) {
        assert(line((i % 2u == 0u) ? "km.left(1)" : "km.left(0)") == KMCMD_HANDLED);
        assert(!replied("!"));
    }
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(!busy)\r\n>>>") == 0);
    assert(line("km.left()") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(0)\r\n>>>") == 0);  // the 32nd edge released it
    assert(line("km.move(1,1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.move(!busy)\r\n>>>") == 0);
    assert(line("km.lock_ml(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.lock_ml(!busy)\r\n>>>") == 0);
    assert(line("km.lock_ml()") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.lock_ml(0)\r\n>>>") == 0);
    assert(line("km.click(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.click(!busy)\r\n>>>") == 0);

    g_refuse_after = 0xFFFFFFFFu;
    step_until_idle();
    assert(g_mask_count == 32u && !kmcmd_pending());
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(1)\r\n>>>") == 0);
}

// A budget is a sum the host chooses the terms of. Two moves of INT32_MAX used
// to overflow a signed int: undefined, and in practice a move the other way.
static void test_a_move_budget_saturates_instead_of_wrapping(void)
{
    setup();
    g_refuse_after = 0u;
    assert(line("km.move(2147483647,-2147483647)") == KMCMD_HANDLED);
    assert(line("km.move(2147483647,-2147483647)") == KMCMD_HANDLED);
    assert(line("km.wheel(2147483647)") == KMCMD_HANDLED);
    assert(line("km.wheel(2147483647)") == KMCMD_HANDLED);
    assert(kmcmd_pending_counts() == 0xFFFFFFFFu);  // itself saturated: 3 x INT32_MAX
    assert(line("km.wheel()") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.wheel(2147483647)\r\n>>>") == 0);
    g_refuse_after = 1u;
    assert(kmcmd_step());
    assert(g_steps[0].dx == 64 && g_steps[0].dy == -64 && g_steps[0].wheel == 1);
}

// --- pace -----------------------------------------------------------------------

// The production sink: it can say how many reports the FPGA has handed the PC.
static void setup_paced(void)
{
    setup();
    const kmcmd_ops_t ops = {
        .relative = sink_relative,
        .buttons = sink_buttons,
        .physical_mask = sink_physical_mask,
        .absolute = sink_absolute,
        .absolute_hold = sink_absolute_hold,
        .ready = sink_ready,
        .device_class = sink_device_class,
        .slot_clock = sink_slot_clock,
        .reports_seen = sink_reports_seen,
        .report_state = sink_report_state,
        .ctx = NULL,
    };
    kmcmd_init(&ops);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
}

// The FPGA shows the PC one report per poll interval and adds up what reaches
// it in between, so a press and a release inside one interval cancel before
// either is seen. The release is held until a report has gone out that left
// the FPGA after the press was in.
static void test_a_button_edge_waits_for_the_report_that_shows_the_last_one(void)
{
    setup_paced();
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(g_mask_count == 1u);  // nothing before it: at once
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(!replied("!"));
    step_until_idle();
    assert(g_mask_count == 1u);

    // A report seen too soon left the FPGA before the press reached it.
    g_slot_now += KMCMD_EDGE_SETTLE_SLOTS - 1u;
    g_reports++;
    step_until_idle();
    assert(g_mask_count == 1u);

    // One seen late enough shows the press: now the release.
    g_slot_now += 1u;
    g_reports++;
    step_until_idle();
    assert(g_mask_count == 2u && g_mask_writes[1] == 0u);
    assert(!kmcmd_pending());
}

// Telemetry is best effort. With no report seen at all, the edge still goes,
// once the FPGA has certainly had its opportunity.
static void test_a_button_edge_goes_anyway_when_no_report_is_seen(void)
{
    setup_paced();
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(line("km.left(0)") == KMCMD_HANDLED);
    g_slot_now += KMCMD_PACE_TIMEOUT_SLOTS - 1u;
    step_until_idle();
    assert(g_mask_count == 1u);
    g_slot_now += 1u;
    step_until_idle();
    assert(g_mask_count == 2u && g_mask_writes[1] == 0u);
}

// km.click(b) is the same two edges, and each of a run of clicks is too.
static void test_each_half_of_a_click_gets_its_own_report(void)
{
    setup_paced();
    assert(line("km.click(1,2)") == KMCMD_HANDLED);
    for (uint32_t edge = 1u; edge <= 4u; ++edge) {
        step_until_idle();
        assert(g_mask_count == edge);
        assert(g_mask_writes[edge - 1u] == ((edge % 2u == 1u) ? KMCMD_BUTTON_LEFT : 0u));
        g_slot_now += KMCMD_EDGE_SETTLE_SLOTS;
        g_reports++;
    }
    step_until_idle();
    assert(g_mask_count == 4u && !kmcmd_pending());
}

// Motion goes a step per report: two steps in one report only add up, so any
// report since the last step will do, however soon.
static void test_motion_goes_one_step_per_report(void)
{
    setup_paced();
    assert(line("km.move(150,0)") == KMCMD_HANDLED);
    step_until_idle();
    assert(g_step_count == 1u && g_steps[0].dx == 64);
    g_reports++;
    step_until_idle();
    assert(g_step_count == 2u);
    step_until_idle();
    assert(g_step_count == 2u);  // not a third without another report
    g_slot_now += KMCMD_PACE_TIMEOUT_SLOTS;  // or the timeout
    step_until_idle();
    assert(g_step_count == 3u && g_steps[2].dx == 22);
    assert(!kmcmd_pending());
}

// The release of a drag waits for a report after the LAST step of its move,
// so the PC has been shown all of the motion before the button comes up.
static void test_a_drag_releases_after_its_last_step_was_shown(void)
{
    setup_paced();
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(line("km.move(100,0)") == KMCMD_HANDLED);
    assert(line("km.left(0)") == KMCMD_HANDLED);
    step_until_idle();
    assert(strcmp(g_calls, "B") == 0);
    g_reports++;  // shows the press, however soon: motion may start
    step_until_idle();
    assert(strcmp(g_calls, "BR") == 0);
    g_reports++;
    step_until_idle();
    assert(strcmp(g_calls, "BRR") == 0);
    g_reports++;  // too soon after the last step to have carried it
    step_until_idle();
    assert(strcmp(g_calls, "BRR") == 0);
    g_slot_now += KMCMD_EDGE_SETTLE_SLOTS;
    g_reports++;
    step_until_idle();
    assert(strcmp(g_calls, "BRRB") == 0);
}

// When the sink can say what a report showed, there is no need to wait and
// see: a report with the button in its new state has shown the edge, however
// soon it comes, and one without it has not, however many there are.
static void test_a_report_that_shows_the_edge_releases_the_next_at_once(void)
{
    setup_paced();
    g_report_known = true;
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(line("km.right(1)") == KMCMD_HANDLED);

    // Two reports that left before the press reached the FPGA: left still up.
    report_seen(0u, false);
    step_until_idle();
    g_slot_now += 1u;
    report_seen(KMCMD_BUTTON_MIDDLE, false);  // another button is not this edge
    step_until_idle();
    assert(g_mask_count == 1u);

    g_slot_now += 1u;
    report_seen(KMCMD_BUTTON_LEFT, false);  // the press, two slots after it was sent
    step_until_idle();
    assert(g_mask_count == 2u && g_mask_writes[1] == 0u);

    // The release is shown by a report with left up; the stale one before it,
    // still showing left down, is not that report.
    report_seen(KMCMD_BUTTON_LEFT, false);
    step_until_idle();
    assert(g_mask_count == 2u);
    report_seen(0u, false);
    step_until_idle();
    assert(g_mask_count == 3u && g_mask_writes[2] == KMCMD_BUTTON_RIGHT);
    assert(!kmcmd_pending());
}

// A button the user is holding never reads as released, so no report will
// show an injected release of it. The timeout still lets the queue move on.
static void test_an_edge_no_report_can_show_falls_back_on_the_timeout(void)
{
    setup_paced();
    g_report_known = true;
    assert(line("km.left(1)") == KMCMD_HANDLED);
    report_seen(KMCMD_BUTTON_LEFT, false);
    step_until_idle();
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(line("km.right(1)") == KMCMD_HANDLED);
    step_until_idle();
    assert(g_mask_count == 2u);  // the release went; the next edge waits on it
    for (uint32_t i = 0u; i < 4u; ++i) {
        g_slot_now += 1u;
        report_seen(KMCMD_BUTTON_LEFT, false);  // held down by hand
        step_until_idle();
    }
    assert(g_mask_count == 2u);
    g_slot_now += KMCMD_EDGE_SETTLE_SLOTS;  // a report this late carried it regardless
    report_seen(KMCMD_BUTTON_LEFT, false);
    step_until_idle();
    assert(g_mask_count == 3u);
}

// The same for motion: a report that moved has carried the step, so the edge
// behind a move need not wait out the settling time on a device lying still.
static void test_a_report_that_moved_shows_the_step_behind_an_edge(void)
{
    setup_paced();
    g_report_known = true;
    assert(line("km.move(10,0)") == KMCMD_HANDLED);
    assert(line("km.left(1)") == KMCMD_HANDLED);
    step_until_idle();
    assert(strcmp(g_calls, "R") == 0);

    report_seen(0u, false);  // one that left before the step was in: nothing moved
    step_until_idle();
    assert(strcmp(g_calls, "R") == 0);
    g_slot_now += 1u;
    report_seen(0u, true);
    step_until_idle();
    assert(strcmp(g_calls, "RB") == 0);
}

// Locks are not paced: the last one wins, and two in one report are simply
// the second. Nor is anything after a link drop, which starts a new session.
static void test_locks_and_a_new_session_are_not_paced(void)
{
    setup_paced();
    assert(line("km.lock_ml(1)") == KMCMD_HANDLED);
    assert(line("km.lock_mr(1)") == KMCMD_HANDLED);
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);
    assert(g_physical_count == 3u);

    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(g_mask_count == 1u && kmcmd_pending());
    kmcmd_set_link(false);
    assert(!kmcmd_pending());
    assert(line("km.right(1)") == KMCMD_HANDLED);
    assert(g_mask_count == 2u);  // the first command of the new session: at once
}

// --- what the MAKCU Python client sends -----------------------------------------
//
// makcu 2.3.1 (PyPI), read from its source, not its documentation: the two
// disagree about replies. It writes most commands and reads nothing. For the
// few it wants an answer to it appends `#<id>`, then takes the FIRST line that
// comes back -- minus a leading `>>> `, and unless that line is exactly the
// command it sent -- and keeps what precedes the first '#'. Lock queries it
// compares with "0" and "1".

// What that client would make of `reply` to `command`: the model above, in
// this file's own words. Empty when it would still be waiting.
static void client_reads(const char *command, const char *reply, char *out, size_t out_size)
{
    out[0] = '\0';
    const char *line = reply;
    while (*line != '\0') {
        const char *end = strstr(line, "\r\n");
        size_t length = (end != NULL) ? (size_t)(end - line) : strlen(line);
        const char *text = line;
        if (length >= 4u && strncmp(text, ">>> ", 4u) == 0) {
            text += 4;
            length -= 4u;
        }
        while (length != 0u && text[length - 1u] == ' ') {
            length--;
        }
        const bool echo = strlen(command) == length && strncmp(text, command, length) == 0;
        if (end != NULL && length != 0u && !echo) {
            size_t n = 0u;
            while (n < length && text[n] != '#' && n + 1u < out_size) {
                out[n] = text[n];
                n++;
            }
            out[n] = '\0';
            return;
        }
        if (end == NULL) {
            return;
        }
        line = end + 2;
    }
}

static const char *client_asks(const char *command, const char *tagged)
{
    static char answer[KMCMD_REPLY_MAX];
    assert(line(tagged) == KMCMD_HANDLED);
    client_reads(command, g_reply, answer, sizeof(answer));
    return answer;
}

// The client's names for MOUSE4 and MOUSE5 are ms1 and ms2.
static void test_the_clients_side_button_names_are_accepted(void)
{
    setup();
    assert(line("km.ms1(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.ms1(1)\r\n>>>") == 0);
    assert(g_mask_writes[0] == KMCMD_BUTTON_SIDE1);
    assert(line("km.ms2(1)") == KMCMD_HANDLED);
    assert(g_mask_writes[1] == (KMCMD_BUTTON_SIDE1 | KMCMD_BUTTON_SIDE2));
    assert(line("km.side1(0)") == KMCMD_HANDLED);  // the two names are one button
    assert(g_mask_writes[2] == KMCMD_BUTTON_SIDE2);
    assert(line("km.ms1()") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.ms1(0)\r\n>>>") == 0);
}

// A tagged getter answers with the value alone and hands the tag back, so the
// client's lock queries get the "0" and "1" they compare against.
static void test_a_tagged_getter_answers_with_the_value(void)
{
    setup();
    assert(line("km.lock_ml()#7") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "0#7\r\n>>>") == 0);
    assert(line("km.lock_ml(1)") == KMCMD_HANDLED);
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);
    assert(strcmp(client_asks("km.lock_ml()", "km.lock_ml()#8"), "1") == 0);
    assert(strcmp(client_asks("km.lock_mr()", "km.lock_mr()#9"), "0") == 0);
    assert(strcmp(client_asks("km.lock_mx()", "km.lock_mx()#10000"), "1") == 0);
    assert(strcmp(client_asks("km.lock_my()", "km.lock_my()#0"), "0") == 0);
    assert(strcmp(client_asks("km.lock_ms1()", "km.lock_ms1()#16"), "0") == 0);
    assert(strcmp(client_asks("km.buttons()", "km.buttons()#2"), "0") == 0);

    // Untagged, a person's question still gets the whole sentence.
    assert(line("km.lock_ml()") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.lock_ml(1)\r\n>>>") == 0);
}

// Everything else that is tagged is answered as it always was, tag behind it,
// and answered even with acknowledgements switched off: its sender waits.
static void test_a_tagged_request_is_always_answered_and_keeps_its_tag(void)
{
    setup();
    assert(strcmp(client_asks("km.version()", "km.version()#42"),
                  "km.version(hurra-mcxn947 kmcmd 1)") == 0);
    assert(strcmp(g_reply, "km.version(hurra-mcxn947 kmcmd 1)#42\r\n>>>") == 0);

    assert(line("km.left(1)#3") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(1)#3\r\n>>>") == 0);
    assert(g_mask_count == 1u);
    assert(line("km.moveto(5,5)#4") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.moveto(!noabsolute)#4\r\n>>>") == 0);
    assert(line("km.move(1)#5") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.move(!badargs)#5\r\n>>>") == 0);
    assert(line("km.nonsense()#6") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.nonsense(!unknown)#6\r\n>>>") == 0);

    assert(line("km.echo(0)") == KMCMD_HANDLED);
    assert(line("km.left(0)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "") == 0);  // silenced, as asked
    assert(line("km.left(1)#7") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(1)#7\r\n>>>") == 0);
    assert(strcmp(client_asks("km.lock_ml()", "km.lock_ml()#8"), "0") == 0);
    assert(line("km.echo()#9") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.echo(0)#9\r\n>>>") == 0);

    // A KMBox host never reads, tag or no tag.
    setup();
    kmcmd_set_mode(KMCMD_MODE_KMBOX);
    assert(line("km.lock_ml()#1") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "") == 0);
}

// Only `#` and one to ten digits at the end of the line is a tag. Anything
// else behind the parenthesis is ignored, as it always has been.
static void test_what_is_not_a_tag_is_not_taken_for_one(void)
{
    setup();
    static const char *const untagged[] = {
        "km.left()#",            // no digits
        "km.left()#12x",         // not all digits
        "km.left()#12345678901", // eleven digits
        "km.left() # 3",         // the digits must follow the '#'
        "km.left()junk",
    };
    for (uint32_t i = 0u; i < sizeof(untagged) / sizeof(untagged[0]); ++i) {
        assert(line(untagged[i]) == KMCMD_HANDLED);
        assert(strcmp(g_reply, "km.left(0)\r\n>>>") == 0);
    }
    assert(line("km.left() #1234567890  ") == KMCMD_HANDLED);  // blanks around it are fine
    assert(strcmp(g_reply, "0#1234567890\r\n>>>") == 0);
    // One line's tag does not linger into the next.
    assert(line("km.left()") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.left(0)\r\n>>>") == 0);
}

// The client turns button monitoring on when it connects and off when it
// leaves. There is nothing to turn on, and saying so is one stable token.
static void test_the_button_stream_is_refused_and_switching_it_off_is_not(void)
{
    setup();
    assert(line("km.buttons(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.buttons(!nostream)\r\n>>>") == 0);
    assert(line("km.buttons(0)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.buttons(0)\r\n>>>") == 0);
    assert(line("km.buttons()") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.buttons(0)\r\n>>>") == 0);
    assert(g_mask_count == 0u && g_step_count == 0u);
}

// Every refusal is `km.<name>(!<token>)`, one token per reason, spelled the
// same every time. A host can match on them.
static void test_every_refusal_is_one_stable_token(void)
{
    static const struct {
        const char *line;
        const char *reply;
    } cases[] = {
        {"km.moveto(1,2)", "km.moveto(!noabsolute)\r\n>>>"},
        {"km.getpos()", "km.getpos(!nopos)\r\n>>>"},
        {"km.catch_ml(1)", "km.catch_ml(!nocatch)\r\n>>>"},
        {"km.press(4)", "km.press(!nokeyboard)\r\n>>>"},
        {"km.axis(1)", "km.axis(!nostream)\r\n>>>"},
        {"km.buttons(1)", "km.buttons(!nostream)\r\n>>>"},
        {"km.serial(0)", "km.serial(!nodevice)\r\n>>>"},
        {"km.serial('ABC123')", "km.serial(!nodevice)\r\n>>>"},  // refused before its argument is read
        {"km.frobnicate(1)", "km.frobnicate(!unknown)\r\n>>>"},
        {"km.move(1)", "km.move(!badargs)\r\n>>>"},
        {"km.left(7)", "km.left(!badstate)\r\n>>>"},
        {"km.click(9)", "km.click(!nobutton)\r\n>>>"},
        {"pad.hat(9)", "pad.hat(!badstate)\r\n>>>"},
        {"pad.lx(1)", "pad.lx(!nopad)\r\n>>>"},
    };
    setup();
    for (uint32_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        assert(line(cases[i].line) == KMCMD_HANDLED);
        assert(strcmp(g_reply, cases[i].reply) == 0);
    }
    g_ready = false;
    assert(line("km.move(1,1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.move(!notready)\r\n>>>") == 0);
    g_ready = true;
    g_device_class = KMCMD_DEVICE_PAD;
    assert(line("km.move(1,1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.move(!nomouse)\r\n>>>") == 0);
}

static void test_click_rejects_an_unknown_button(void)
{
    setup();
    assert(line("km.click(9)") == KMCMD_HANDLED);
    assert(replied("!"));
    assert(g_mask_count == 0u);
}

// --- wheel and pan ------------------------------------------------------------

// MAKCU: "delta is clamped to +/-1 step (positive for scroll up, negative for
// scroll down)" because Windows rejects multi-step scrolls in one command --
// so km.wheel(-5) is documented to move one notch down. We do NOT clamp the
// request away: we clamp each STEP to one notch and queue the rest, so the
// total scroll a host asked for actually happens.
static void test_wheel_is_one_notch_per_step_but_keeps_the_total(void)
{
    setup();
    assert(line("km.wheel(-5)") == KMCMD_HANDLED);
    drain();
    int32_t total = 0;
    for (uint32_t i = 0u; i < g_step_count; ++i) {
        assert(g_steps[i].wheel >= -1 && g_steps[i].wheel <= 1);
        total += g_steps[i].wheel;
    }
    assert(total == -5);
    assert(g_step_count == 5u);
}

static void test_pan_is_accepted(void)
{
    setup();
    assert(line("km.pan(3)") == KMCMD_HANDLED);
    drain();
    int32_t total = 0;
    for (uint32_t i = 0u; i < g_step_count; ++i) {
        total += g_steps[i].pan;
    }
    assert(total == 3);
}

// Motion and scroll queued together must not serialise into separate reports
// when they could share one -- the RELATIVE payload carries x, y, wheel and pan
// in the same command.
static void test_move_and_wheel_share_a_step(void)
{
    setup();
    line("km.move(4,4)");
    line("km.wheel(1)");
    assert(kmcmd_step());
    assert(g_step_count == 1u);
    assert(g_steps[0].dx == 4);
    assert(g_steps[0].dy == 4);
    assert(g_steps[0].wheel == 1);
}

// --- locks --------------------------------------------------------------------

// Button locks map onto PHYSICAL_MASK's button mask.
static void test_button_locks_reach_the_physical_mask(void)
{
    setup();
    assert(line("km.lock_ml(1)") == KMCMD_HANDLED);
    assert(g_physical_count == 1u);
    assert(g_physical_masks[0] == KMCMD_BUTTON_LEFT);
    assert(g_physical_axis_locks[0] == 0u);

    assert(line("km.lock_mr(1)") == KMCMD_HANDLED);
    assert(g_physical_masks[1] == (KMCMD_BUTTON_LEFT | KMCMD_BUTTON_RIGHT));

    assert(line("km.lock_ml(0)") == KMCMD_HANDLED);
    assert(g_physical_masks[2] == KMCMD_BUTTON_RIGHT);
}

// Axis locks used to be refused (`noaxismask`): PHYSICAL_MASK had no motion
// field, and a parser that accepted them would have reported success for a
// lock that never happened. The contract now defines its flags byte as a lock
// bit per direction of each relative axis, and the engine implements it
// (tests/test_axis_lock.py), so the nine documented names are real commands.
// What is pinned here is the mapping from each name to its bits.
static void test_each_axis_lock_name_sets_exactly_its_bits(void)
{
    static const struct {
        const char *command;
        uint8_t bits;
    } cases[] = {
        {"km.lock_mx(1)", KMCMD_LOCK_X_POSITIVE | KMCMD_LOCK_X_NEGATIVE},
        {"km.lock_mx+(1)", KMCMD_LOCK_X_POSITIVE},
        {"km.lock_mx-(1)", KMCMD_LOCK_X_NEGATIVE},
        {"km.lock_my(1)", KMCMD_LOCK_Y_POSITIVE | KMCMD_LOCK_Y_NEGATIVE},
        {"km.lock_my+(1)", KMCMD_LOCK_Y_POSITIVE},
        {"km.lock_my-(1)", KMCMD_LOCK_Y_NEGATIVE},
        {"km.lock_mw(1)", KMCMD_LOCK_WHEEL_POSITIVE | KMCMD_LOCK_WHEEL_NEGATIVE},
        {"km.lock_mw+(1)", KMCMD_LOCK_WHEEL_POSITIVE},
        {"km.lock_mw-(1)", KMCMD_LOCK_WHEEL_NEGATIVE},
    };
    for (uint32_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        assert(line(cases[i].command) == KMCMD_HANDLED);
        assert(strstr(g_reply, "(!") == NULL);
        assert(replied(">>>"));
        assert(g_physical_count == 1u);
        assert(g_physical_axis_locks[0] == cases[i].bits);
        assert(g_physical_masks[0] == 0u);  // a lock on motion hides no button
        assert(kmcmd_refused() == 0u && kmcmd_accepted() == 1u);
        // No motion, no button state: a lock is not an injection.
        assert(g_step_count == 0u && g_mask_count == 0u && !kmcmd_pending());
    }

    // The bit values are the wire's (usb_console.c static-asserts the two
    // against each other; this pins kmcmd's own side of that).
    assert(KMCMD_LOCK_X_POSITIVE == 1 && KMCMD_LOCK_X_NEGATIVE == 2);
    assert(KMCMD_LOCK_Y_POSITIVE == 4 && KMCMD_LOCK_Y_NEGATIVE == 8);
    assert(KMCMD_LOCK_WHEEL_POSITIVE == 16 && KMCMD_LOCK_WHEEL_NEGATIVE == 32);
}

// The locks are state, as the button mask is: each command edits its own bits
// and the sink sees the whole set every time.
static void test_axis_locks_accumulate_and_release_by_direction(void)
{
    setup();
    line("km.lock_mx(1)");
    line("km.lock_my-(1)");
    assert(g_physical_count == 2u);
    assert(g_physical_axis_locks[1] ==
           (KMCMD_LOCK_X_POSITIVE | KMCMD_LOCK_X_NEGATIVE | KMCMD_LOCK_Y_NEGATIVE));

    // Releasing one direction of a fully locked axis leaves the other held.
    assert(line("km.lock_mx+(0)") == KMCMD_HANDLED);
    assert(g_physical_axis_locks[2] == (KMCMD_LOCK_X_NEGATIVE | KMCMD_LOCK_Y_NEGATIVE));

    // Releasing the whole axis clears whatever of it is left, and only that.
    assert(line("km.lock_mx(0)") == KMCMD_HANDLED);
    assert(g_physical_axis_locks[3] == KMCMD_LOCK_Y_NEGATIVE);

    assert(line("km.lock_my(0)") == KMCMD_HANDLED);
    assert(g_physical_count == 5u);
    assert(g_physical_axis_locks[4] == 0u);  // zero is a real command: the release
}

// One frame carries both sets, so a button lock must restate the axis locks
// and an axis lock the button mask, or each would silently undo the other.
static void test_button_and_axis_locks_travel_together(void)
{
    setup();
    line("km.lock_ml(1)");
    line("km.lock_my(1)");
    assert(g_physical_count == 2u);
    assert(g_physical_masks[1] == KMCMD_BUTTON_LEFT);
    assert(g_physical_axis_locks[1] == (KMCMD_LOCK_Y_POSITIVE | KMCMD_LOCK_Y_NEGATIVE));

    line("km.lock_mr(1)");
    assert(g_physical_masks[2] == (KMCMD_BUTTON_LEFT | KMCMD_BUTTON_RIGHT));
    assert(g_physical_axis_locks[2] == (KMCMD_LOCK_Y_POSITIVE | KMCMD_LOCK_Y_NEGATIVE));

    line("km.lock_my(0)");
    assert(g_physical_masks[3] == (KMCMD_BUTTON_LEFT | KMCMD_BUTTON_RIGHT));
    assert(g_physical_axis_locks[3] == 0u);
}

static void test_unchanged_axis_lock_is_acked_without_a_frame(void)
{
    setup();
    assert(line("km.lock_mx(0)") == KMCMD_HANDLED);  // never locked
    assert(g_physical_count == 0u);
    assert(strstr(g_reply, "(!") == NULL);

    line("km.lock_mx(1)");
    assert(g_physical_count == 1u);
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);
    assert(line("km.lock_mx+(1)") == KMCMD_HANDLED);  // already covered by the axis lock
    assert(g_physical_count == 1u);
    assert(strstr(g_reply, "(!") == NULL);
}

// A bare getter answers 1 only when everything the name covers is locked, and
// emits nothing.
static void test_axis_lock_getters_answer_the_held_state(void)
{
    setup();
    assert(line("km.lock_mx()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(0)"));
    assert(line("km.lock_mx-()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx-(0)"));

    line("km.lock_mx-(1)");
    const uint32_t before = g_physical_count;
    assert(line("km.lock_mx-()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx-(1)"));
    assert(line("km.lock_mx+()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx+(0)"));
    assert(line("km.lock_mx()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(0)"));  // only half of the axis is held

    line("km.lock_mx+(1)");
    assert(line("km.lock_mx()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(1)"));
    assert(line("km.lock_my()") == KMCMD_HANDLED);
    assert(replied("km.lock_my(0)"));
    assert(g_physical_count == before + 1u);  // the one setter; queries emit nothing
}

static void test_axis_lock_rejects_a_bad_state_and_waits_out_a_busy_sink(void)
{
    setup();
    assert(line("km.lock_mx(2)") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(!badstate)"));
    assert(line("km.lock_mx(-1)") == KMCMD_HANDLED);
    assert(replied("badstate"));
    assert(g_physical_count == 0u);

    // A sink whose one slot still holds the last frame. The lock is not
    // refused: it waits its turn and goes out when the slot frees, carrying
    // the whole of both sets. The mirror says what WILL hold, and the next
    // edit builds on it.
    line("km.lock_my(1)");
    g_refuse_after = 0u;
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);
    assert(strcmp(g_reply, "km.lock_mx(1)\r\n>>>") == 0);
    assert(kmcmd_dropped() == 1u);
    assert(g_physical_count == 1u && kmcmd_pending());
    assert(line("km.lock_mx()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(1)"));
    assert(line("km.lock_mw+(1)") == KMCMD_HANDLED);
    assert(g_physical_count == 1u);

    g_refuse_after = 0xFFFFFFFFu;
    step_until_idle();
    assert(!kmcmd_pending());
    assert(g_physical_count == 3u);
    assert(g_physical_axis_locks[1] ==
           (KMCMD_LOCK_Y_POSITIVE | KMCMD_LOCK_Y_NEGATIVE | KMCMD_LOCK_X_POSITIVE |
            KMCMD_LOCK_X_NEGATIVE));
    assert(g_physical_axis_locks[2] ==
           (KMCMD_LOCK_Y_POSITIVE | KMCMD_LOCK_Y_NEGATIVE | KMCMD_LOCK_X_POSITIVE |
            KMCMD_LOCK_X_NEGATIVE | KMCMD_LOCK_WHEEL_POSITIVE));
}

// The same gates as every other km.* setter: a pad has no relative axes to
// lock, a session that is not up cannot hold one, and an unwired op is a build
// problem. A getter needs none of them.
static void test_axis_locks_obey_the_device_and_ready_gates(void)
{
    setup();
    g_device_class = KMCMD_DEVICE_PAD;
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(!nomouse)"));

    setup();
    g_device_class = KMCMD_DEVICE_UNKNOWN;
    g_ready = false;
    assert(line("km.lock_my+(1)") == KMCMD_HANDLED);
    assert(replied("km.lock_my+(!notready)"));
    assert(line("km.lock_my+()") == KMCMD_HANDLED);
    assert(replied("km.lock_my+(0)"));
    assert(g_physical_count == 0u);

    const kmcmd_ops_t no_mask = {
        .relative = sink_relative,
        .buttons = sink_buttons,
        .ready = sink_ready,
        .device_class = sink_device_class,
    };
    g_device_class = KMCMD_DEVICE_MOUSE;
    g_ready = true;
    kmcmd_init(&no_mask);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    assert(line("km.lock_mw(1)") == KMCMD_HANDLED);
    assert(replied("km.lock_mw(!nosink)"));

    // KMBox mode: silent on success, audible on refusal, like every setter.
    setup();
    kmcmd_set_mode(KMCMD_MODE_KMBOX);
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);
    assert(g_reply[0] == '\0');
    assert(g_physical_count == 1u);
    assert(line("km.lock_mx(7)") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(!badstate)"));
}

// The link dropping voids the locks exactly as it voids the button mask: the
// FPGA's session is gone, so the mirror must not claim they are still held.
static void test_link_loss_clears_the_axis_locks(void)
{
    setup();
    line("km.lock_mx(1)");
    line("km.lock_ml(1)");
    kmcmd_set_link(false);
    kmcmd_set_link(true);
    assert(line("km.lock_mx()") == KMCMD_HANDLED);
    assert(replied("km.lock_mx(0)"));
    const uint32_t before = g_physical_count;
    assert(line("km.lock_mx(1)") == KMCMD_HANDLED);  // a change again: it goes out
    assert(g_physical_count == before + 1u);
    assert(g_physical_masks[before] == 0u);  // and the button lock went with the link too
}

// catch_<target> requires the device to divert a physical event to the host
// rather than to the PC. There is no FPGA->MCU command for that, so it cannot
// work; the MCU sees reports only as REPORT_FRAGMENT telemetry, which is a
// copy, not an interception.
static void test_catch_is_refused(void)
{
    setup();
    assert(line("km.catch_ml(1)") == KMCMD_HANDLED);
    assert(replied("!"));
}

// --- keyboard -----------------------------------------------------------------

// The FPGA enumerates and clones a HID *boot mouse* (descriptors.py refuses a
// capture without bInterfaceProtocol == 2). There is no keyboard interface to
// inject into, so MAKCU's keyboard half must be refused rather than accepted
// into a void.
static void test_keyboard_commands_are_refused(void)
{
    const char *const keys[] = {
        "km.press('a')", "km.down('shift')", "km.up(\"ctrl\")", "km.string(\"Hello\")",
    };
    for (uint32_t i = 0u; i < sizeof(keys) / sizeof(keys[0]); ++i) {
        setup();
        assert(line(keys[i]) == KMCMD_HANDLED);
        assert(replied("!"));
    }
}

// --- reply framing: the one place the two protocols genuinely conflict --------
//
// MAKCU specifies a reply for every setter: "all responses start with km. and
// end with CRLF followed by the prompt >>>", and echo(0) turns the setter ACK
// off. KMBox host libraries are fire-and-forget and read nothing back. A single
// framing cannot satisfy both, so the mode picks one.

static void test_makcu_mode_acks_setters_with_the_prompt(void)
{
    setup();
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    line("km.move(1,2)");
    assert(replied("km."));
    assert(replied(">>>"));
}

static void test_kmbox_mode_is_silent_on_accepted_setters(void)
{
    setup();
    kmcmd_set_mode(KMCMD_MODE_KMBOX);
    line("km.move(1,2)");
    assert(g_reply[0] == '\0');
    drain();
    assert(total_dx() == 1);
}

// Silence is only correct for something that worked. A refusal has to be
// audible in every mode, or an unsupported command looks like a successful one.
static void test_refusals_are_reported_even_in_kmbox_mode(void)
{
    setup();
    kmcmd_set_mode(KMCMD_MODE_KMBOX);
    assert(line("km.moveto(1,2)") == KMCMD_HANDLED);
    assert(replied("!"));
}

// MAKCU's echo(0) suppresses setter ACKs. It must not suppress refusals for
// the same reason.
static void test_echo_off_suppresses_acks_only(void)
{
    setup();
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    assert(line("km.echo(0)") == KMCMD_HANDLED);

    line("km.move(1,2)");
    assert(g_reply[0] == '\0');

    assert(line("km.moveto(1,2)") == KMCMD_HANDLED);
    assert(replied("!"));

    assert(line("km.echo(1)") == KMCMD_HANDLED);
    line("km.move(1,2)");
    assert(replied(">>>"));
}

// With the parser off, km lines must fall through so the console answers them
// itself. This is the escape hatch for an operator who typed something that
// only looks like a km command.
static void test_off_mode_passes_everything_through(void)
{
    setup();
    kmcmd_set_mode(KMCMD_MODE_OFF);
    assert(line("km.move(1,2)") == KMCMD_NOT_MINE);
    assert(g_step_count == 0u);
    assert(!kmcmd_pending());
}

static void test_version_answers_locally(void)
{
    setup();
    assert(line("km.version()") == KMCMD_HANDLED);
    assert(g_reply[0] != '\0');
    assert(replied("km."));
}

// --- no sink bound ------------------------------------------------------------

// The console is brought up before the injection session is wired, and an
// operator can type into it at any time. A parse with no sink must answer
// rather than fault, and must not pretend the motion happened.
static void test_no_sink_is_survivable(void)
{
    const kmcmd_ops_t ops = {
        .relative = NULL,
        .buttons = NULL,
        .physical_mask = NULL,
        .ready = NULL,
        .ctx = NULL,
    };
    kmcmd_init(&ops);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    memset(g_reply, 0, sizeof(g_reply));
    assert(kmcmd_line("km.move(10,10)", g_reply, sizeof(g_reply)) == KMCMD_HANDLED);
    // A NULL ready() cannot be assumed ready: it means nothing is wired.
    assert(strstr(g_reply, "!") != NULL);
    (void)kmcmd_step();
}

// A reply buffer too small for the answer must be truncated and NUL terminated,
// never overrun. The console's own writer may take fewer bytes than offered,
// and this is the same bargain one layer up.
static void test_reply_buffer_is_never_overrun(void)
{
    setup();
    char small[8];
    memset(small, 0x5A, sizeof(small));
    (void)kmcmd_line("km.move(123456,123456)", small, sizeof(small));
    bool terminated = false;
    for (uint32_t i = 0u; i < sizeof(small); ++i) {
        if (small[i] == '\0') {
            terminated = true;
            break;
        }
    }
    assert(terminated);

    // And a zero-length buffer must simply write nothing.
    (void)kmcmd_line("km.move(1,1)", small, 0u);
}

// --- pad.* --------------------------------------------------------------------
//
// The pad namespace drives ABSOLUTE through the `absolute` op. The vector is
// state, as the button mask is: a setter edits one channel and the sink sees
// the whole mask and all seven values every time.

static void pad_setup(void)
{
    setup();
    g_device_class = KMCMD_DEVICE_PAD;
}

static void test_pad_axis_setters_hold_one_channel_and_resend_the_vector(void)
{
    pad_setup();
    assert(line("pad.lx(1000)") == KMCMD_HANDLED);
    assert(g_abs_count == 1u);
    assert(g_abs_masks[0] == (1u << KMCMD_PAD_LX));
    assert(g_abs_values[0][KMCMD_PAD_LX] == 1000);
    assert(replied("pad.lx(1000)") && replied(">>>"));

    assert(line("pad.ry(-32768)") == KMCMD_HANDLED);
    assert(g_abs_count == 2u);
    // lx stays held: the mask is state, not an event.
    assert(g_abs_masks[1] == ((1u << KMCMD_PAD_LX) | (1u << KMCMD_PAD_RY)));
    assert(g_abs_values[1][KMCMD_PAD_LX] == 1000);
    assert(g_abs_values[1][KMCMD_PAD_RY] == -32768);

    assert(line("pad.rt(32767)") == KMCMD_HANDLED);
    assert(g_abs_values[2][KMCMD_PAD_RT] == 32767);
    assert(g_abs_masks[2] == ((1u << KMCMD_PAD_LX) | (1u << KMCMD_PAD_RY) | (1u << KMCMD_PAD_RT)));

    // Out of the normalized range: refused, nothing sent, mirror untouched.
    assert(line("pad.lx(32768)") == KMCMD_HANDLED);
    assert(replied("badargs"));
    assert(g_abs_count == 3u);
    assert(line("pad.ly(-32769)") == KMCMD_HANDLED);
    assert(replied("badargs"));
    assert(g_abs_count == 3u);
}

static void test_pad_hat_accepts_0_to_8_only(void)
{
    pad_setup();
    assert(line("pad.hat(3)") == KMCMD_HANDLED);
    assert(g_abs_count == 1u);
    assert(g_abs_masks[0] == (1u << KMCMD_PAD_HAT));
    assert(g_abs_values[0][KMCMD_PAD_HAT] == 3);

    assert(line("pad.hat(8)") == KMCMD_HANDLED);  // the null (centred) value is a held value too
    assert(g_abs_count == 2u);
    assert(g_abs_values[1][KMCMD_PAD_HAT] == KMCMD_PAD_HAT_NULL);

    assert(line("pad.hat(9)") == KMCMD_HANDLED);
    assert(replied("badstate"));
    assert(line("pad.hat(-1)") == KMCMD_HANDLED);
    assert(replied("badstate"));
    assert(g_abs_count == 2u);
}

// A setter that changes nothing is acked but sends no frame, as km.left(1)
// twice does: the FPGA already holds exactly this.
static void test_pad_unchanged_setter_is_acked_without_a_frame(void)
{
    pad_setup();
    line("pad.lx(5)");
    assert(g_abs_count == 1u);
    assert(line("pad.lx(5)") == KMCMD_HANDLED);
    assert(g_abs_count == 1u);
    assert(strstr(g_reply, "(!") == NULL);
    assert(line("pad.lx(6)") == KMCMD_HANDLED);  // a new value is a change
    assert(g_abs_count == 2u);

    // pad.release() with nothing held is likewise acked silently.
    pad_setup();
    assert(line("pad.release()") == KMCMD_HANDLED);
    assert(g_abs_count == 0u);
    assert(strstr(g_reply, "(!") == NULL);
}

static void test_pad_release_sends_mask_zero_and_keeps_the_values(void)
{
    pad_setup();
    line("pad.lx(700)");
    line("pad.hat(2)");
    assert(line("pad.release()") == KMCMD_HANDLED);
    assert(g_abs_count == 3u);
    assert(g_abs_masks[2] == 0u);
    // Re-holding one channel does not resurrect the other.
    assert(line("pad.lx(700)") == KMCMD_HANDLED);
    assert(g_abs_masks[3] == (1u << KMCMD_PAD_LX));
    assert(g_abs_values[3][KMCMD_PAD_LX] == 700);
}

// A refusing sink rolls the edit back, as handle_button does: the mirror must
// never run ahead of what the FPGA holds.
static void test_pad_refused_setter_rolls_back(void)
{
    pad_setup();
    line("pad.lx(100)");
    g_refuse_after = 0u;
    assert(line("pad.ly(200)") == KMCMD_HANDLED);
    assert(replied("busy"));
    assert(kmcmd_dropped() == 1u);
    g_refuse_after = 0xFFFFFFFFu;
    // The next edit carries the rolled-back vector: lx held, ly not.
    assert(line("pad.rx(1)") == KMCMD_HANDLED);
    assert(g_abs_masks[g_abs_count - 1u] == ((1u << KMCMD_PAD_LX) | (1u << KMCMD_PAD_RX)));
    assert(g_abs_values[g_abs_count - 1u][KMCMD_PAD_LY] == 0);
}

static void test_pad_btn_reuses_the_button_mask(void)
{
    pad_setup();
    assert(line("pad.btn(1,1)") == KMCMD_HANDLED);
    assert(g_mask_count == 1u && g_mask_writes[0] == 0x1u);
    assert(line("pad.btn(14,1)") == KMCMD_HANDLED);
    assert(g_mask_writes[1] == (0x1u | (1u << 13)));
    assert(line("pad.btn(1,0)") == KMCMD_HANDLED);
    assert(g_mask_writes[2] == (1u << 13));
    assert(line("pad.btn(32,1)") == KMCMD_HANDLED);
    assert(g_mask_writes[3] == ((1u << 13) | 0x80000000u));

    assert(line("pad.btn(0,1)") == KMCMD_HANDLED);
    assert(replied("nobutton"));
    assert(line("pad.btn(33,1)") == KMCMD_HANDLED);
    assert(replied("nobutton"));
    assert(line("pad.btn(2,2)") == KMCMD_HANDLED);
    assert(replied("badstate"));
    assert(line("pad.btn(2)") == KMCMD_HANDLED);
    assert(replied("badargs"));
    assert(g_mask_count == 4u);
}

static void test_pad_hold_arms_the_sink_timer_and_clears_the_mirror(void)
{
    pad_setup();
    line("pad.lx(300)");
    assert(line("pad.hold(250)") == KMCMD_HANDLED);
    assert(g_abs_hold_count == 1u && g_abs_hold_ms == 250u);
    assert(g_abs_count == 1u);  // the release is the sink's, not a frame from here
    // Even though the mirror says released, an explicit release must reach the
    // sink so it can supersede the pending timed release.
    assert(line("pad.release()") == KMCMD_HANDLED);
    assert(g_abs_count == 2u);
    assert(g_abs_masks[1] == 0u);

    pad_setup();
    line("pad.lx(300)");
    assert(line("pad.hold(250)") == KMCMD_HANDLED);
    // Re-holding the same value during the hold window must also reach the sink.
    assert(line("pad.lx(300)") == KMCMD_HANDLED);
    assert(g_abs_count == 2u);
    assert(g_abs_masks[1] == (1u << KMCMD_PAD_LX));

    assert(line("pad.hold(0)") == KMCMD_HANDLED);
    assert(replied("badargs"));
    assert(line("pad.hold()") == KMCMD_HANDLED);
    assert(replied("badargs"));
}

static void test_pad_getters_answer_the_held_state(void)
{
    pad_setup();
    assert(line("pad.lx()") == KMCMD_HANDLED);
    assert(replied("pad.lx(0)"));
    assert(line("pad.hat()") == KMCMD_HANDLED);
    assert(replied("pad.hat(8)"));  // released: centred
    line("pad.lx(-7)");
    line("pad.hat(5)");
    const uint32_t before = g_abs_count;
    assert(line("pad.lx()") == KMCMD_HANDLED);
    assert(replied("pad.lx(-7)"));
    assert(line("pad.hat()") == KMCMD_HANDLED);
    assert(replied("pad.hat(5)"));
    assert(g_abs_count == before);  // a query emits nothing
}

// The refusal matrix. km.* on a pad and pad.* on a mouse are refused by class,
// ahead of `notready`; NONE refuses both; UNKNOWN defers to `ready`.
static void test_pad_and_mouse_refusal_matrix(void)
{
    setup();
    g_device_class = KMCMD_DEVICE_PAD;
    assert(line("km.move(1,1)") == KMCMD_HANDLED);
    assert(replied("nomouse"));
    assert(line("km.left(1)") == KMCMD_HANDLED);
    assert(replied("nomouse"));
    assert(line("pad.btn(1,1)") == KMCMD_HANDLED);
    assert(g_mask_count == 1u && g_mask_writes[0] == 0x1u);
    assert(line("km.left(2)") == KMCMD_HANDLED);
    assert(replied("nomouse"));
    assert(line("pad.btn(2,1)") == KMCMD_HANDLED);
    assert(g_mask_count == 2u && g_mask_writes[1] == 0x3u);
    assert(!kmcmd_pending());

    setup();
    g_device_class = KMCMD_DEVICE_MOUSE;
    assert(line("pad.lx(1)") == KMCMD_HANDLED);
    assert(replied("nopad"));
    assert(line("pad.btn(1,1)") == KMCMD_HANDLED);
    assert(replied("nopad"));
    assert(line("pad.release()") == KMCMD_HANDLED);
    assert(replied("nopad"));
    assert(g_abs_count == 0u && g_mask_count == 0u);

    setup();
    g_device_class = KMCMD_DEVICE_NONE;
    assert(line("pad.lx(1)") == KMCMD_HANDLED);
    assert(replied("nopad"));
    assert(line("km.move(1,1)") == KMCMD_HANDLED);
    assert(replied("nomouse"));

    setup();
    g_device_class = KMCMD_DEVICE_UNKNOWN;
    g_ready = false;
    assert(line("pad.lx(1)") == KMCMD_HANDLED);
    assert(replied("notready"));
    assert(line("km.move(1,1)") == KMCMD_HANDLED);
    assert(replied("notready"));

    // An absent `absolute` op is a build problem and the more specific answer.
    const kmcmd_ops_t no_abs = {
        .buttons = sink_buttons,
        .ready = sink_ready,
        .device_class = sink_device_class,
    };
    g_device_class = KMCMD_DEVICE_PAD;
    kmcmd_init(&no_abs);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    assert(line("pad.lx(1)") == KMCMD_HANDLED);
    assert(replied("nosink"));
}

// pad.* obeys the km mode gate and reply framing: OFF -> NOT_MINE, KMBOX ->
// silent acks, unknown pad name -> refused here (it is addressed to us).
static void test_pad_namespace_framing_and_mode_gate(void)
{
    pad_setup();
    kmcmd_set_mode(KMCMD_MODE_OFF);
    assert(line("pad.lx(1)") == KMCMD_NOT_MINE);
    assert(g_abs_count == 0u);

    kmcmd_set_mode(KMCMD_MODE_KMBOX);
    assert(line("pad.lx(1)") == KMCMD_HANDLED);
    assert(g_reply[0] == '\0');
    assert(g_abs_count == 1u);
    assert(line("pad.hat(9)") == KMCMD_HANDLED);  // refusals are audible in every mode
    assert(replied("pad.hat(!badstate)"));

    kmcmd_set_mode(KMCMD_MODE_MAKCU);
    assert(line("pad.nosuch(1)") == KMCMD_HANDLED);
    assert(replied("pad.nosuch(!unknown)"));
    // The pad namespace does not leak km names, nor km the pad ones.
    assert(line("pad.move(1,1)") == KMCMD_HANDLED);
    assert(replied("!unknown"));
    assert(line("km.lx(1)") == KMCMD_HANDLED);
    assert(replied("km.lx(!unknown)"));
    // And a bare `lx(1)` is not ours at all.
    assert(line("lx(1)") == KMCMD_NOT_MINE);
}

// The link dropping voids the held vector exactly as it voids the button mask.
static void test_pad_link_loss_clears_the_held_vector(void)
{
    pad_setup();
    line("pad.lx(9)");
    kmcmd_set_link(false);
    kmcmd_set_link(true);
    assert(line("pad.lx()") == KMCMD_HANDLED);
    assert(replied("pad.lx(0)"));
    assert(line("pad.lx(9)") == KMCMD_HANDLED);  // a change again: it goes out
    assert(g_abs_count == 2u);
}

// --- counters -----------------------------------------------------------------

static void test_counters_separate_accepted_from_refused(void)
{
    setup();
    line("km.move(1,1)");
    line("km.left(1)");
    assert(kmcmd_accepted() == 2u);
    assert(kmcmd_refused() == 0u);

    line("km.moveto(1,1)");
    line("km.getpos()");
    assert(kmcmd_refused() == 2u);
    assert(kmcmd_accepted() == 2u);
}

int main(void)
{
    // Must be first: it is the only point at which BSS defaults are visible.
    test_defaults_are_correct_before_init();

    test_non_km_lines_fall_through();
    test_prefix_is_optional();
    test_unknown_km_command_is_refused_not_passed_on();
    test_whitespace_and_signs();
    test_malformed_lines_are_refused();

    test_large_move_is_split_and_sums_exactly();
    test_move_is_refused_when_only_buttons_are_wired();
    test_mouse_commands_are_refused_on_a_device_with_no_mouse();
    test_nosink_beats_nomouse();
    test_pending_counts_tracks_the_undrained_budget();
    test_step_emits_at_most_one_relative_per_call();
    test_small_move_is_one_step();
    test_segments_subdivide();
    test_a_move_walks_the_straight_line();
    test_a_segment_count_is_a_minimum();
    test_the_widest_move_in_segments_does_not_overflow();
    test_bezier_arguments_are_accepted_as_a_straight_line();
    test_absolute_move_is_refused();

    test_motion_before_the_map_is_committed_is_refused();
    test_a_refusing_sink_does_not_lose_the_budget();
    test_link_loss_discards_the_budget();

    test_button_state_commands();
    test_unchanged_button_state_is_acked_without_a_frame();
    test_unchanged_button_lock_is_acked_without_a_frame();
    test_silent_release_does_not_emit();
    test_release_after_silent_release_still_emits();
    test_button_query_does_not_emit();
    test_click_presses_and_releases();
    test_click_delay_becomes_hold_reports();
    test_click_hold_is_clamped_not_wrapped();
    test_repeated_timed_click_spaces_presses_on_the_slot_clock();
    test_repeated_timed_click_gap_spans_the_slot_clock_wrap();
    test_a_move_asked_for_during_a_repeated_click_follows_it();
    test_repeated_timed_click_without_a_clock_is_refused();
    test_a_repeating_click_is_superseded_and_dropped_with_the_link();
    test_click_rejects_an_unknown_button();
    test_the_clients_side_button_names_are_accepted();
    test_a_tagged_getter_answers_with_the_value();
    test_a_tagged_request_is_always_answered_and_keeps_its_tag();
    test_what_is_not_a_tag_is_not_taken_for_one();
    test_the_button_stream_is_refused_and_switching_it_off_is_not();
    test_every_refusal_is_one_stable_token();
    test_a_release_right_behind_its_press_waits_and_goes_out();
    test_a_release_follows_all_of_the_move_asked_for_before_it();
    test_moves_either_side_of_an_edge_stay_either_side();
    test_busy_is_only_a_full_queue();
    test_a_move_budget_saturates_instead_of_wrapping();
    test_a_button_edge_waits_for_the_report_that_shows_the_last_one();
    test_a_button_edge_goes_anyway_when_no_report_is_seen();
    test_each_half_of_a_click_gets_its_own_report();
    test_motion_goes_one_step_per_report();
    test_a_drag_releases_after_its_last_step_was_shown();
    test_a_report_that_shows_the_edge_releases_the_next_at_once();
    test_an_edge_no_report_can_show_falls_back_on_the_timeout();
    test_a_report_that_moved_shows_the_step_behind_an_edge();
    test_locks_and_a_new_session_are_not_paced();

    test_wheel_is_one_notch_per_step_but_keeps_the_total();
    test_pan_is_accepted();
    test_move_and_wheel_share_a_step();

    test_button_locks_reach_the_physical_mask();
    test_each_axis_lock_name_sets_exactly_its_bits();
    test_axis_locks_accumulate_and_release_by_direction();
    test_button_and_axis_locks_travel_together();
    test_unchanged_axis_lock_is_acked_without_a_frame();
    test_axis_lock_getters_answer_the_held_state();
    test_axis_lock_rejects_a_bad_state_and_waits_out_a_busy_sink();
    test_axis_locks_obey_the_device_and_ready_gates();
    test_link_loss_clears_the_axis_locks();
    test_catch_is_refused();
    test_keyboard_commands_are_refused();

    test_makcu_mode_acks_setters_with_the_prompt();
    test_kmbox_mode_is_silent_on_accepted_setters();
    test_refusals_are_reported_even_in_kmbox_mode();
    test_echo_off_suppresses_acks_only();
    test_off_mode_passes_everything_through();
    test_version_answers_locally();

    test_no_sink_is_survivable();
    test_reply_buffer_is_never_overrun();
    test_pad_axis_setters_hold_one_channel_and_resend_the_vector();
    test_pad_hat_accepts_0_to_8_only();
    test_pad_unchanged_setter_is_acked_without_a_frame();
    test_pad_release_sends_mask_zero_and_keeps_the_values();
    test_pad_refused_setter_rolls_back();
    test_pad_btn_reuses_the_button_mask();
    test_pad_hold_arms_the_sink_timer_and_clears_the_mirror();
    test_pad_getters_answer_the_held_state();
    test_pad_and_mouse_refusal_matrix();
    test_pad_namespace_framing_and_mode_gate();
    test_pad_link_loss_clears_the_held_vector();
    test_counters_separate_accepted_from_refused();

    printf("kmcmd_test: all cases passed\n");
    return 0;
}
