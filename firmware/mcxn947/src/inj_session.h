// Injection session: the MCU-side policy that turns a live, enumerated mouse
// into injected motion on the wire. It is the driver that sits above the
// transport (link.c / link_retire.c) and the frame builders (inj_command.c).
//
// The FPGA only acts on a RELATIVE command when a field map is committed and
// active and the command cites that map's generation (gateware.py command_fresh:
// link_ready & session_active & map_store.active_valid & rx_map_generation ==
// active_generation). So this session enforces the mandatory order:
//
//   WAIT_LINK -> WAIT_DESCRIPTOR -> WAIT_REPORT -> SEND_BEGIN/ENTRY/COMMIT
//             -> WAIT_COMMIT -> INJECTING
//
// (WAIT_REPORT keeps its name: it is still where the session waits when the
// FPGA has not named the endpoint, and between retries.)
//
// The map is COMPILED from the device's own report descriptor, never assumed.
// Enumeration accepts any HID device, and a fixed boot-mouse map laid over a
// keyboard types keys, over a game pad moves a stick, and over a report-ID or
// 16-bit mouse lands in the wrong bytes. The foreground compiles each
// interface's descriptor (hid_mouse_layout.c) and offers the verdict here; only
// an interface inside a Generic Desktop / Mouse application ever gets a map. A
// device with none ends in NO_MOUSE, which kmcmd reports as `nomouse`.
//
// A map is addressed by interface, endpoint and report length. The report
// descriptor gives the interface and a length; the endpoint comes with the
// descriptor too, in DESCRIPTOR_FRAGMENT.endpoint_number, which the FPGA fills
// from the configuration descriptor it captured. With all three in hand the
// map is uploaded at once -- WAIT_REPORT lasts one slot -- so a device that is
// lying still is commanded as readily as one that is moving, straight after
// enumeration and again after a link drop.
//
// The first report of the layout is still listened for, because it is the
// only evidence of the length the device actually SENDS. If that differs from
// the descriptor's figure and still reaches every mapped field, the map is
// uploaded again with the real length; if it cannot reach them the layout is
// wrong for the device and the session stops commanding it. An FPGA image that
// predates the endpoint field sends 0 there, and the session then waits for
// the first report to learn both, exactly as it always did.
//
// Everything here is portable and MMIO-free; link.c calls inj_session_fill_tx()
// when it would otherwise stage an IDLE slot, and feeds observed telemetry in
// through the observe_* entry points.
//
// The optional bench-demo drift is intentionally static (a steady
// counter-drift, tunable below): it proves injection reaches live traffic, and
// a fixed value keeps the effect and the tests deterministic. Shipped images
// leave it off unless HURRA_DEMO is enabled at build time.

#ifndef INJ_SESSION_H
#define INJ_SESSION_H

#include <stdbool.h>
#include <stdint.h>

#include "hid_layout.h"
#include "injection_wire.h"

// How long descriptor traffic must be quiet, in retired slots (~8 kHz, so
// ~64 ms), before a device whose every completed descriptor was judged "not a
// mouse" is declared NO_MOUSE. The FPGA sends no "export finished" marker, and a
// composite device's mouse descriptor may still be in flight behind its
// keyboard's; declaring earlier would answer `nomouse` for a mouse.
#define INJ_SESSION_SETTLE_SLOTS 512u

// How long to wait for the FPGA's MAP_STATUS after MAP_COMMIT, in retired
// slots (~0.5 s). It normally answers within a few slots; a lost status frame
// would otherwise park the session in WAIT_COMMIT until the link dropped.
#define INJ_SESSION_COMMIT_TIMEOUT_SLOTS 4096u

// How long to wait, in retired slots (~100 ms), before uploading again on our
// own after a rejected or unanswered map. A report of the layout arriving
// sooner starts the retry at once, as it always did.
#define INJ_SESSION_RETRY_SLOTS 800u

// Uploads the session will start without a report to prompt them, per device
// and per link-up. A map the FPGA rejects for what it says is rejected again
// every time, and retrying it for ever is traffic with no purpose; a lost
// MAP_STATUS is rare and needs one retry. Reports still prompt uploads after
// the budget is spent.
#define INJ_SESSION_UNPROMPTED_UPLOADS 8u

// Steady injected deltas, added to every targeted report's X/Y. The bench demo
// opts into a slow up-and-left drift; production defaults to no unsolicited
// motion. Additive with per-field overflow rejection, so an out-of-range sum
// simply passes that report through.
#if HURRA_DEMO
#define INJ_SESSION_DEFAULT_X (-2)
#define INJ_SESSION_DEFAULT_Y (-2)
#else
#define INJ_SESSION_DEFAULT_X 0
#define INJ_SESSION_DEFAULT_Y 0
#endif

// Emit one RELATIVE every Nth fill_tx opportunity. At 8 kHz any sustained delta
// accumulates hard: a period of 4 would be ~2000 injections/s (~4000 counts/s per axis)
// and fling the cursor off-screen. Period 200 is ~40/s; when the bench demo is
// enabled, its -2 deltas give ~-80 counts/s per axis -- a gentle drift
// comparable to the slow-circle test mouse. The pace also applies to any drift
// a caller sets and remains far below the FPGA's one-deep command queue retire
// rate.
#define INJ_SESSION_DEFAULT_PACE 200u

// Which kind of command occupies the single request slot. All four share it
// because the FPGA's command queue is one deep.
#define INJ_SESSION_REQ_NONE 0u
#define INJ_SESSION_REQ_RELATIVE 1u
#define INJ_SESSION_REQ_BUTTONS 2u
#define INJ_SESSION_REQ_PHYSICAL_MASK 3u
#define INJ_SESSION_REQ_ABSOLUTE 4u

// Held pad channels in an ABSOLUTE, indexed by MAP_ENTRY_CHANNEL.
#define INJ_SESSION_PAD_CHANNELS 7u

// What the adopted layout is, as the console needs to know it. UNKNOWN until a
// verdict; NONE is the NO_MOUSE verdict (nothing injectable: a keyboard).
typedef enum {
    INJ_DEVICE_CLASS_UNKNOWN = 0,
    INJ_DEVICE_CLASS_NONE,
    INJ_DEVICE_CLASS_MOUSE,
    INJ_DEVICE_CLASS_PAD,
} inj_device_class_t;

typedef enum {
    INJ_PHASE_WAIT_LINK = 0,   // Transport down; nothing to send.
    INJ_PHASE_WAIT_DESCRIPTOR, // Up; no mouse layout offered yet, verdict pending.
    INJ_PHASE_NO_MOUSE,        // Every completed descriptor judged; none injectable.
    INJ_PHASE_WAIT_REPORT,     // Layout adopted; no upload in flight (see fill_tx).
    INJ_PHASE_SEND_BEGIN,      // Next fill emits MAP_BEGIN.
    INJ_PHASE_SEND_ENTRY,      // Next fill emits the entry at entry_cursor.
    INJ_PHASE_SEND_COMMIT,     // Next fill emits MAP_COMMIT.
    INJ_PHASE_WAIT_COMMIT,     // Awaiting MAP_STATUS commit acceptance.
    INJ_PHASE_INJECTING,       // Emitting RELATIVE motion.
} inj_phase_t;

typedef struct {
    inj_phase_t phase;

    // The device the session is working against. A DESCRIPTOR_FRAGMENT of
    // another generation means it re-enumerated: everything learned is dropped.
    // Reports of another generation are ignored (see adopt_generation).
    uint16_t descriptor_generation;
    bool have_generation;

    // The adopted layout (mouse or pad; layout.device_class says which) and
    // the interface it came from. Composite devices: the FIRST interface
    // offered with a layout wins -- link.c compiles mouse before pad, so a
    // device with both is a mouse.
    hid_layout_t layout;
    bool have_layout;
    uint8_t device_class;  // inj_device_class_t of `layout`; UNKNOWN until adopted
    // Descriptor-set slots (hid_descriptor_set.h), not interface numbers:
    uint8_t complete_mask;  // slots whose descriptor completed this generation
    uint8_t judged_mask;    // ... and have been offered a verdict
    uint16_t settle_slots;  // quiet descriptor traffic, while WAIT_DESCRIPTOR
    uint16_t commit_wait_slots;  // time in WAIT_COMMIT
    bool no_mouse_verdict;  // NO_MOUSE was reached this generation; kept across link drops

    // Addressing of the target report: the interface the layout came from, and
    // its endpoint -- as the FPGA named it beside the descriptor, or as a
    // report was seen on it, which wins. 0 is "not known": no endpoint 0 ever
    // carries a report. The report ID is the layout's.
    uint8_t interface_number;
    uint8_t endpoint_number;
    // The report length the map cites: the descriptor's figure until a report
    // of the layout says what the device really sends (length_confirmed).
    uint8_t report_length;
    bool length_confirmed;
    // The device's reports cannot reach the layout's fields. No upload is
    // started unprompted while this stands; an acceptable report clears it.
    bool length_conflict;
    // Slots to let pass before an unprompted (re)upload, and how many of
    // those this device has had since the link came up.
    uint16_t upload_wait_slots;
    uint8_t unprompted_uploads;

    // The map being uploaded, built once per attempt (and its CRC with it).
    inj_map_entry_payload_t entries[HID_LAYOUT_MAX_FIELDS];
    uint8_t entry_count;
    uint32_t entries_crc32;

    // Map identity. map_generation is what we propose; it increments on every
    // (re)attempt so a retry can never be mistaken for the rejected map.
    uint16_t map_generation;
    uint16_t active_map_generation;

    // Sequencing. tx_frame_seq is the link-level frame sequence (slot byte 2)
    // and only advances on emitted command frames; IDLE keeps sequence 0 and is
    // filtered by the FPGA before its RX window. command_sequence is the
    // injection-level counter inside the RELATIVE payload.
    uint8_t tx_frame_seq;
    uint16_t command_sequence;
    uint8_t entry_cursor;

    // Injection pattern and pacing. inject_x/y of (0,0) silences the paced
    // RELATIVE entirely rather than emitting an additive no-op -- see
    // inj_session_set_drift.
    uint16_t pace_period;
    uint16_t pace_counter;
    int16_t inject_x;
    int16_t inject_y;

    // One-deep external command request: written by whoever drives injection
    // from outside (the foreground loop, via kmcmd) and consumed by
    // inj_session_fill_tx(), which runs in the 8 kHz RX ISR. It is ONE slot
    // because the FPGA's command queue is one deep, so a second pending
    // request would have nowhere to go; see inj_session_request_relative.
    //
    // This field is touched from two contexts. The writer must mask the
    // retirement interrupt around the whole request, because a request is only
    // consistent once every req_* field and the kind tag are written together.
    //
    // req_pending is a KIND, not a bitmask: all four request kinds share the
    // one slot, so at most one can ever be in flight and a bitmask would imply
    // otherwise.
    int16_t req_x;
    int16_t req_y;
    int16_t req_wheel;
    int16_t req_pan;
    uint64_t req_buttons;
    uint64_t req_button_mask;
    uint16_t req_hold_reports;
    int16_t req_abs_values[INJ_SESSION_PAD_CHANNELS];  // in the fields' logical units
    uint8_t req_abs_mask;
    uint8_t req_axis_locks;  // INJ_PHYSICAL_MASK_FLAG_* bits riding the mask request
    uint8_t req_pending;  // INJ_SESSION_REQ_*

    // The axis-lock bits the FPGA last received on this map. A mask frame with
    // no locks in it still has to go out while these are non-zero: it is how
    // they are released.
    uint8_t axis_locks_sent;

    // pad.hold: slots until fill_tx emits an ABSOLUTE with mask 0 by itself.
    // 0 = disarmed. Written by the foreground (masked), counted down in the
    // ISR on every slot, with or without a request in it; it parks at 1 while
    // a request holds the slot the release is due in, so the release goes out
    // in the next free one.
    uint32_t abs_release_slots;

    // Diagnostics (monotonic; cleared only by init).
    uint32_t requests_sent;
    uint32_t requests_refused;
    uint32_t maps_committed;
    uint32_t map_rejections;
    uint32_t relatives_sent;
    // The device's report was a different length from its descriptor's figure:
    // adopted when it still reaches every mapped field, refused otherwise. The
    // FPGA binds a layout only on an exact length match, so a silent mismatch
    // would be a map that commits and never applies.
    uint32_t length_overrides;
    uint32_t length_conflicts;
    // Requested wheel/pan components, or axis locks, dropped because the layout
    // has no such axis.
    uint32_t axis_drops;
    // BUTTON_STATE / PHYSICAL_MASK requests dropped because the layout maps no
    // buttons (and, for a mask, there was no axis lock to set or release).
    uint32_t button_drops;
    // MAP_COMMITs abandoned for want of a MAP_STATUS.
    uint32_t commit_timeouts;
    // Uploads started from the descriptor alone, with no report to prompt them.
    uint32_t uploads_unprompted;
    // Reports of the adopted layout seen in the FPGA's telemetry: what it
    // handed the PC, the device's own and its stationary ones alike. Free
    // running; the console paces its commands on it advancing. Telemetry is
    // best effort, so this can undercount and nothing may wait on it for ever.
    uint32_t layout_reports_seen;
    // What the most recent of them showed, read with the layout: its buttons
    // (button n in bit n-1) and whether any relative axis in it was non-zero.
    // seen_known is false until one is seen, and whenever a mapped field lies
    // past the bytes one fragment carries.
    uint32_t seen_buttons;
    bool seen_motion;
    bool seen_known;
    // ABSOLUTE frames emitted by the hold timer (not counted in requests_sent).
    uint32_t absolute_releases;
} inj_session_t;

// Reset to WAIT_LINK and load the default pattern/pacing.
void inj_session_init(inj_session_t *s);

// Transport up/down, driven from link.c's mcu_ready. A falling edge returns to
// WAIT_LINK and voids everything tied to the FPGA's session (map, sequences,
// queued request), since the FPGA tears both down with the link. The layout and
// the NO_MOUSE verdict are kept: the FPGA re-exports the same generation's
// descriptors on link-up, which are not new completions and are never
// re-judged. A rising edge resumes at WAIT_REPORT, NO_MOUSE or WAIT_DESCRIPTOR.
void inj_session_set_link(inj_session_t *s, bool up);

// Feed one observed FPGA->MCU telemetry frame. Non-matching phases ignore it.
void inj_session_observe_report(inj_session_t *s, const inj_report_fragment_payload_t *frag);
void inj_session_observe_map_status(inj_session_t *s, const inj_map_status_payload_t *status);

// One DESCRIPTOR_FRAGMENT was retired (ISR context) into descriptor-set slot
// `slot`. `complete_edge` is true when it completed that slot's descriptor
// (hid_descriptor_set_push()).
void inj_session_observe_descriptor(inj_session_t *s, uint16_t generation, uint8_t slot,
                                    bool complete_edge);

// Reconcile with what the descriptor set holds for `generation` (foreground,
// masked): `complete_now` has bit i set when slot i's descriptor is complete.
// A slot that is no longer complete stops counting as one the verdict must
// wait for, and loses any judgement it had.
void inj_session_sync_descriptors(inj_session_t *s, uint16_t generation, uint8_t complete_now);

// The foreground's verdict on one slot's compiled descriptor, which belongs to
// interface `interface_number`; call it with the retirement ISR masked.
// `endpoint_number` is the interrupt-IN endpoint the FPGA named for that
// interface (1..15), or 0 when it did not. `layout` is NULL for "not
// injectable"; otherwise its device_class (MOUSE or PAD) is adopted with it. A
// verdict for any generation but the current one is stale and ignored.
void inj_session_offer_layout(inj_session_t *s, uint16_t generation, uint8_t slot,
                              uint8_t interface_number, uint8_t endpoint_number,
                              const hid_layout_t *layout);

// Stage the next TX slot. Returns true and writes a command frame into `slot`
// when the session has one to send this slot; returns false when the caller
// should stage an IDLE keepalive instead.
bool inj_session_fill_tx(inj_session_t *s, uint8_t slot[INJ_FRAME_SIZE]);

// Queue one one-shot RELATIVE, to be emitted on the next TX slot ahead of the
// paced drift. Each argument is added to whatever the physical device reports
// on the same report, within the mapped field's logical range (at least
// +/-127 for X/Y, see hid_mouse_layout.c) -- an out-of-range sum is REJECTED by
// the engine and the report passes through unmodified, so an oversized value
// does not clip, it vanishes. A wheel or pan the mouse does not have is dropped
// at emission and counted in axis_drops. Callers must
// therefore split a large displacement into bounded steps; kmcmd.h explains the
// step cap it uses and why.
//
// Returns false, and queues nothing, when a request is already pending or the
// session is not INJECTING. Both are refusals rather than overwrites: the FPGA
// honours a command only while command_fresh holds (link up, session active,
// map committed, generation matching), and its queue is one deep. A caller that
// is draining a budget should keep the count and retry on its next step.
//
// Not reentrant, and the callers are in different contexts -- see req_pending.
bool inj_session_request_relative(inj_session_t *s, int16_t x, int16_t y,
                                  int16_t wheel, int16_t pan);

// Queue the injected button mask (BUTTON_STATE). `hold_reports` is 0 for a
// plain state change and non-zero for a click's press half -- it is the only
// self-timing field on this link, because engine.button_hold_reports is the
// ONLY hold_reports the gateware wires (RELATIVE's is defined in the contract
// and connected to nothing, so one RELATIVE affects exactly one report).
//
// A mask of 0 is a real command, not an empty one: it is how a held button is
// released. Unlike the RELATIVE path, this is never dropped as a no-op.
bool inj_session_request_buttons(inj_session_t *s, uint64_t mask, uint16_t hold_reports);

// Queue what of the REAL device is suppressed on the way to the PC
// (PHYSICAL_MASK): `button_mask` hides its buttons, and `axis_locks`
// (INJ_PHYSICAL_MASK_FLAG_* bits) drops its own motion per axis and direction
// while injected motion still passes. Both are the whole set, not an edit, and
// zero is a real command: it is how a lock is released. Locks on an axis the
// layout does not have are dropped at emission and counted in axis_drops; a
// mask with no buttons to act on and no lock to set or release is dropped and
// counted in button_drops.
bool inj_session_request_physical_mask(inj_session_t *s, uint64_t button_mask,
                                       uint8_t axis_locks);

// Queue the held pad vector (ABSOLUTE). `mask` bit k holds channel k at
// values[k], already scaled to that field's logical range by the caller (the
// link sink, which has the layout); a clear bit releases the channel and its
// value is ignored. Channels the layout does not map are dropped from the mask
// and counted in axis_drops. Mask 0 is a real command: it is how every channel
// is released. Refused unless the adopted layout is a pad.
bool inj_session_request_absolute(inj_session_t *s, uint8_t mask,
                                  const int16_t values[INJ_SESSION_PAD_CHANNELS]);

// Arm (or with 0, disarm) the release timer: after `slots` retired slots
// (125 us each) fill_tx emits an ABSOLUTE with mask 0 on its own. Refused
// unless INJECTING with a pad layout. Does not occupy the request slot.
bool inj_session_request_absolute_release_in(inj_session_t *s, uint32_t slots);

// True while a queued request has not yet been emitted. All four request kinds
// share the one slot, so this is what a caller checks before queuing any of
// them.
bool inj_session_pending_request(const inj_session_t *s);

// Replace the steady drift. (0,0) silences the paced RELATIVE completely
// instead of emitting a command whose every field adds zero: that would spend a
// slot and a command sequence number, and burn the FPGA's one-deep queue
// against an externally driven move that actually wants it. Requests are
// unaffected -- this silences the demo pattern, not the session.
void inj_session_set_drift(inj_session_t *s, int16_t x, int16_t y);

static inline inj_phase_t inj_session_phase(const inj_session_t *s)
{
    return s->phase;
}

// What is attached, as far as the session knows: UNKNOWN while the link is
// down or no verdict has landed, NONE on the NO_MOUSE verdict, else the
// adopted layout's class.
inj_device_class_t inj_session_device_class(const inj_session_t *s);

// What the last observed report of the layout showed the PC; see seen_buttons.
// False when that is not known. The console uses it to tell that a command it
// sent has reached a report.
bool inj_session_report_state(const inj_session_t *s, uint32_t *buttons, bool *motion);

// The attached device is known to have nothing to inject into.
static inline bool inj_session_no_mouse(const inj_session_t *s)
{
    return inj_session_device_class(s) == INJ_DEVICE_CLASS_NONE;
}

#endif  // INJ_SESSION_H
