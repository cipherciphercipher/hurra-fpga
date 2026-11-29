// The controller, running on a core inside the Cynthion's FPGA.
//
// Everything that decides behaviour is the MCXN947 firmware's own source,
// compiled unmodified for RISC-V: inj_session.c, kmcmd.c, console.c, the
// layout compilers and the frame builders. What is new here is the glue that
// link.c and usb_console.c keep in translation units full of NXP registers,
// restated against the registers in softcore_regs.h (generated from
// src/hurra_cynthion/softcore_regs.py):
//
//   descriptor_step()     link.c    link_inject_consume() DESCRIPTOR_FRAGMENT arm
//                                   and link_descriptor_service()
//   report_service()      link.c    link_inject_consume(), REPORT_FRAGMENT arm
//   map_status_service()  link.c    link_inject_consume(), MAP_STATUS arm
//   slot_service()        link.c    link_inject_refill_tx(), once per slot
//   sink_*()              usb_console.c  km_*()  over  link.c  link_inject_*()
//   console_service()     usb_console.c  usb_console_poll()
//
// It follows tests/_mcu_session_bridge.c, which restates the same glue for a
// host build, and a change to link.c or usb_console.c has to be made in all
// three. There is no interrupt here: nothing in this loop has a deadline. The
// FPGA does everything that is timed, and stops acting on this core's word
// altogether when the loop stops writing CTRL.alive.
//
// One thing is not carried over: the descriptor set and its reassembler
// (hid_descriptor_set.c, hid_descriptor_reassembly.c). They exist to put
// 18-byte fragments back together, into four 2 KB buffers. There are no
// fragments any more -- a descriptor is read out of the FPGA's own descriptor
// store, whole -- so one buffer does, and 7 KB of memory is not needed.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "console.h"
#include "hid_mouse_layout.h"
#include "hid_pad_layout.h"
#include "inj_session.h"
#include "kmcmd.h"
#include "link.h"
#include "softcore_regs.h"

#define FIELD(value, name) (((value) & SOC_##name##_MASK) >> SOC_##name##_SHIFT)

// The slot timers of inj_session count calls to inj_session_fill_tx(). A pass
// that arrives late catches up, but only this far: a core too slow to keep up
// with 8 kHz then runs those timers slow rather than spending all its time on
// them.
#define SLOT_CATCH_UP_MAX 8u

// Console output waits here for the UART. Sized for the longest thing the
// console prints in one go (`stats`, about 600 bytes), so a person reading
// `stats` at 115200 baud loses none of it.
#define TX_RING_SIZE 1024u

// Bit time of the console UART in clock cycles, written to the UART's divisor
// at start; 0 leaves the gateware's reset value, 115200 baud. A build
// constant kept in the data image, where the simulator can set it to try
// other rates without a firmware command for it.
volatile const uint32_t g_console_divisor = 0u;

static inj_session_t s_inj;
static hid_layout_t s_compiled;

static bool s_link_up;
static uint32_t s_slots_done;

// The FPGA's count of the layout's reports, as of the one last handed to the
// session; see report_service().
static uint32_t s_tap_seen;

// --- descriptors: read whole from the FPGA's store, then judged -------------------
//
// The gateware's DescriptorExportEngine walked the store's twelve slots and
// sent every HID report descriptor it found. The same walk happens here, one
// short step per pass so that a 2 KB descriptor never holds the loop, and each
// descriptor found is handed to the session the way link.c hands over one the
// reassembler has just completed.

#define DESCRIPTOR_SLOTS 12u
#define HID_REPORT_DESCRIPTOR 0x22u
#define DESCRIPTOR_BYTES_PER_PASS 64u

typedef enum {
    SCAN_IDLE = 0,
    SCAN_SELECT,
    SCAN_WAIT,
    SCAN_READ,
    SCAN_JUDGE,
} scan_phase_t;

static struct {
    scan_phase_t phase;
    bool session_was_active;
    bool have_generation;
    uint16_t seen_generation;  // the store's generation when last looked at
    uint16_t generation;       // the generation the running scan describes
    uint8_t store_slot;
    uint8_t found;             // report descriptors judged so far this scan
    uint16_t offset;
    uint16_t length;
    uint8_t interface_number;
    uint8_t endpoint_number;
} s_scan;

static uint8_t s_descriptor[INJ_MAX_DESCRIPTOR_BYTES_PER_INTERFACE];

static uint16_t store_generation(void)
{
    return (uint16_t)FIELD(SOC_REG(SOC_DESC_IDENT), DESC_IDENT_GENERATION);
}

// The endpoint an interface reports on: the lowest entry of the host's table
// that names it, 0 when none does. DescriptorExportEngine's endpoint_lookup.
static uint8_t endpoint_for_interface(uint8_t interface_number)
{
    const uint32_t interfaces = SOC_REG(SOC_EP_TABLE0);
    const uint32_t table = SOC_REG(SOC_EP_TABLE1);
    const uint32_t count = FIELD(table, EP_TABLE1_COUNT);
    for (uint32_t k = 0u; k < count && k < 4u; ++k) {
        if (((interfaces >> (8u * k)) & 0xFFu) == interface_number) {
            return (uint8_t)((table >> (4u * k)) & 0xFu);
        }
    }
    return 0u;
}

static void scan_next_slot(void)
{
    s_scan.store_slot++;
    s_scan.phase = (s_scan.store_slot >= DESCRIPTOR_SLOTS) ? SCAN_IDLE : SCAN_SELECT;
}

static void scan_restart(uint16_t generation)
{
    s_scan.generation = generation;
    s_scan.store_slot = 0u;
    s_scan.found = 0u;
    s_scan.phase = SCAN_SELECT;
}

static void descriptor_step(bool session_active)
{
    // gateware.py export_trigger: a new link, session or descriptor epoch.
    const uint16_t generation = store_generation();
    const bool changed = !s_scan.have_generation || generation != s_scan.seen_generation;
    if (changed) {
        // Reports counted before this point belong to the previous device.
        s_tap_seen = SOC_REG(SOC_TAP_COUNT);
    }
    const bool start = session_active && (!s_scan.session_was_active || changed);
    s_scan.session_was_active = session_active;
    s_scan.seen_generation = generation;
    s_scan.have_generation = true;

    if (!session_active) {
        s_scan.phase = SCAN_IDLE;
        return;
    }
    if (start) {
        scan_restart(generation);
    }

    switch (s_scan.phase) {
    case SCAN_SELECT:
        SOC_REG(SOC_DESC_SELECT) = s_scan.store_slot;
        s_scan.phase = SCAN_WAIT;
        break;
    case SCAN_WAIT: {
        const uint32_t info = SOC_REG(SOC_DESC_INFO);
        if (FIELD(info, DESC_INFO_BUSY) != 0u) {
            break;
        }
        const uint32_t length = FIELD(info, DESC_INFO_LENGTH);
        if (FIELD(info, DESC_INFO_VALID) == 0u ||
            FIELD(info, DESC_INFO_TYPE) != HID_REPORT_DESCRIPTOR || length == 0u ||
            length > sizeof(s_descriptor) || s_scan.found >= INJ_MAX_INTERFACES) {
            scan_next_slot();
            break;
        }
        s_scan.length = (uint16_t)length;
        s_scan.interface_number =
            (uint8_t)(FIELD(SOC_REG(SOC_DESC_IDENT), DESC_IDENT_W_INDEX) & 0xFFu);
        s_scan.endpoint_number = endpoint_for_interface(s_scan.interface_number);
        s_scan.offset = 0u;
        SOC_REG(SOC_DESC_DATA) = 0u;
        s_scan.phase = SCAN_READ;
        break;
    }
    case SCAN_READ: {
        uint32_t count = (uint32_t)s_scan.length - s_scan.offset;
        if (count > DESCRIPTOR_BYTES_PER_PASS) {
            count = DESCRIPTOR_BYTES_PER_PASS;
        }
        for (uint32_t i = 0u; i < count; ++i) {
            s_descriptor[s_scan.offset + i] =
                (uint8_t)FIELD(SOC_REG(SOC_DESC_DATA), DESC_DATA_BYTE);
        }
        s_scan.offset = (uint16_t)(s_scan.offset + count);
        if (s_scan.offset >= s_scan.length) {
            s_scan.phase = SCAN_JUDGE;
        }
        break;
    }
    case SCAN_JUDGE: {
        // Snapshot and validate, as link_descriptor_service() does: bytes read
        // across a re-enumeration belong to no device, and that scan is
        // already being run again.
        if (store_generation() != s_scan.generation) {
            break;
        }
        const uint8_t slot = s_scan.found++;
        inj_session_observe_descriptor(&s_inj, s_scan.generation, slot, true);
        const hid_mouse_status_t verdict =
            hid_mouse_compile(s_descriptor, s_scan.length, &s_compiled);
        bool injectable = verdict == HID_MOUSE_OK;
        if (verdict == HID_MOUSE_NOT_MOUSE) {
            injectable = hid_pad_compile(s_descriptor, s_scan.length, &s_compiled) == HID_PAD_OK;
        }
        inj_session_offer_layout(&s_inj, s_scan.generation, slot, s_scan.interface_number,
                                 s_scan.endpoint_number, injectable ? &s_compiled : NULL);
        scan_next_slot();
        break;
    }
    default:
        break;
    }
}

// --- link.c: link_inject_consume(), with the report tap for REPORT_FRAGMENT ------
//
// The FPGA counts the reports of the commanded layout it hands the PC and
// keeps the newest one's first bytes. The count cannot miss one however slowly
// this loop runs; the bytes are what a REPORT_FRAGMENT at offset 0 carried.

static uint32_t s_tap_filter = UINT32_MAX;

static void report_service(void)
{
    if (!s_inj.have_layout) {
        return;
    }
    // Point the tap at the adopted layout's report: its interface, and its
    // report ID where it has one (inj_session.c is_layout_report()).
    const uint32_t filter =
        ((uint32_t)s_inj.interface_number << SOC_TAP_FILTER_INTERFACE_SHIFT) |
        ((uint32_t)s_inj.layout.report_id << SOC_TAP_FILTER_REPORT_ID_SHIFT) |
        (s_inj.layout.report_id != 0u ? SOC_TAP_FILTER_MATCH_ID_MASK : 0u);
    if (filter != s_tap_filter) {
        SOC_REG(SOC_TAP_FILTER) = filter;
        s_tap_filter = filter;
        s_tap_seen = SOC_REG(SOC_TAP_COUNT);
        return;
    }

    uint32_t count = SOC_REG(SOC_TAP_COUNT);
    if (count == s_tap_seen) {
        return;
    }
    // The bytes are stable from the end of one matching report to the start
    // of the next; a read that straddles either is taken again.
    uint32_t meta = 0u;
    uint32_t words[SOC_TAP_BYTES / 4u];
    bool stable = false;
    for (uint32_t attempt = 0u; attempt < 4u && !stable; ++attempt) {
        meta = SOC_REG(SOC_TAP_META);
        for (uint32_t i = 0u; i < SOC_TAP_BYTES / 4u; ++i) {
            words[i] = SOC_REG(SOC_TAP_DATA0 + i);
        }
        const uint32_t after = SOC_REG(SOC_TAP_COUNT);
        stable = after == count && FIELD(meta, TAP_META_BUSY) == 0u &&
                 FIELD(SOC_REG(SOC_TAP_META), TAP_META_BUSY) == 0u;
        count = after;
    }
    if (!stable) {
        return;  // a busier bus than this loop can read; try again next pass
    }
    s_tap_seen = count;

    inj_report_fragment_payload_t fragment;
    memset(&fragment, 0, sizeof(fragment));
    fragment.descriptor_generation = s_scan.seen_generation;
    fragment.interface_number = s_inj.interface_number;
    fragment.endpoint_number = (uint8_t)FIELD(meta, TAP_META_ENDPOINT);
    fragment.offset = 0u;
    fragment.total = (uint16_t)FIELD(meta, TAP_META_LENGTH);
    memcpy(fragment.data, words, sizeof(fragment.data));
    inj_session_observe_report(&s_inj, &fragment);
}

static void map_status_service(uint32_t ctrl)
{
    if (FIELD(ctrl, CTRL_MAP_STATUS_PENDING) == 0u) {
        return;
    }
    const uint32_t word0 = SOC_REG(SOC_MAP_STATUS0);
    const uint32_t word1 = SOC_REG(SOC_MAP_STATUS1);
    SOC_REG(SOC_MAP_STATUS0) = 0u;  // read: the next answer may land

    inj_map_status_payload_t status;
    memset(&status, 0, sizeof(status));
    status.descriptor_generation = s_scan.seen_generation;
    status.map_generation = (uint16_t)FIELD(word1, MAP_STATUS1_MAP_GENERATION);
    status.active_map_generation = (uint16_t)FIELD(word1, MAP_STATUS1_ACTIVE_GENERATION);
    status.entry_index = (uint8_t)FIELD(word0, MAP_STATUS0_ENTRY_INDEX);
    status.status = (uint8_t)FIELD(word0, MAP_STATUS0_STATUS);
    status.error = (uint8_t)FIELD(word0, MAP_STATUS0_ERROR);
    inj_session_observe_map_status(&s_inj, &status);
}

// --- link.c: link_inject_refill_tx(), once per 125 us slot ------------------------

static void command_write(const uint8_t frame[INJ_FRAME_SIZE])
{
    // The session builds a whole SPI frame. Its payload is what the registers
    // take; the start marker, sequence, length and CRC around it stay here.
    uint32_t words[SOC_CMD_PAYLOAD_WORDS];
    memset(words, 0, sizeof(words));
    memcpy(words, &frame[INJ_FRAME_HEADER_SIZE], INJ_FRAME_PAYLOAD_SIZE);
    for (uint32_t i = 0u; i < SOC_CMD_PAYLOAD_WORDS; ++i) {
        SOC_REG(SOC_CMD_PAYLOAD0 + i) = words[i];
    }
    SOC_REG(SOC_CMD_TYPE) = frame[SPI_FRAME_OFF_TYPE];
}

static void slot_service(void)
{
    const uint32_t now = SOC_REG(SOC_SLOT_COUNT);
    if (now - s_slots_done > SLOT_CATCH_UP_MAX) {
        s_slots_done = now - SLOT_CATCH_UP_MAX;
    }
    while (s_slots_done != now) {
        if (FIELD(SOC_REG(SOC_CTRL), CTRL_CMD_PENDING) != 0u) {
            return;  // the engine still holds the last command; this slot waits
        }
        s_slots_done++;
        uint8_t frame[INJ_FRAME_SIZE];
        if (s_link_up && inj_session_fill_tx(&s_inj, frame)) {
            command_write(frame);
        }
    }
}

// --- usb_console.c km_*() over link.c link_inject_*() ---------------------------

static bool inject_ready(void)
{
    return s_link_up && (inj_session_phase(&s_inj) == INJ_PHASE_INJECTING);
}

static bool sink_relative(void *ctx, int16_t dx, int16_t dy, int16_t wheel, int16_t pan)
{
    (void)ctx;
    return inj_session_request_relative(&s_inj, dx, dy, wheel, pan);
}

static bool sink_buttons(void *ctx, uint32_t mask, uint32_t hold_reports)
{
    (void)ctx;
    const uint32_t hold = (hold_reports > 0xffffu) ? 0xffffu : hold_reports;
    return inj_session_request_buttons(&s_inj, (uint64_t)mask, (uint16_t)hold);
}

static bool sink_physical_mask(void *ctx, uint32_t mask, uint8_t axis_locks)
{
    (void)ctx;
    return inj_session_request_physical_mask(&s_inj, (uint64_t)mask, axis_locks);
}

static const hid_layout_field_t *layout_channel(const hid_layout_t *layout, uint8_t channel)
{
    if (layout->device_class != HID_DEVICE_CLASS_PAD) {
        return NULL;
    }
    for (uint8_t i = 0u; i < layout->field_count; ++i) {
        if (layout->fields[i].kind == channel) {
            return &layout->fields[i];
        }
    }
    return NULL;
}

static bool sink_absolute(void *ctx, uint8_t mask, const int16_t normalized[KMCMD_PAD_CHANNELS])
{
    (void)ctx;
    int16_t scaled[LINK_PAD_CHANNELS];
    for (uint8_t channel = 0u; channel < LINK_PAD_CHANNELS; ++channel) {
        scaled[channel] = normalized[channel];
        if (channel == INJ_MAP_ENTRY_CHANNEL_HAT || (mask & (1u << channel)) == 0u) {
            continue;
        }
        const hid_layout_field_t *field = layout_channel(&s_inj.layout, channel);
        if (field != NULL) {
            scaled[channel] = link_scale_absolute(normalized[channel], field->logical_minimum,
                                                  field->logical_maximum);
        }
    }
    return inj_session_request_absolute(&s_inj, mask, scaled);
}

static bool sink_absolute_hold(void *ctx, uint32_t ms)
{
    (void)ctx;
    const uint32_t capped = ms > (UINT32_MAX / 8u) ? (UINT32_MAX / 8u) : ms;
    return inj_session_request_absolute_release_in(&s_inj, capped * 8u);
}

static bool sink_ready(void *ctx)
{
    (void)ctx;
    return inject_ready();
}

static kmcmd_device_class_t sink_device_class(void *ctx)
{
    (void)ctx;
    if (!s_link_up) {
        return KMCMD_DEVICE_UNKNOWN;
    }
    return (kmcmd_device_class_t)inj_session_device_class(&s_inj);
}

static uint32_t sink_slot_clock(void *ctx)
{
    (void)ctx;
    return SOC_REG(SOC_SLOT_COUNT);
}

static uint32_t sink_reports_seen(void *ctx)
{
    (void)ctx;
    // The FPGA's own count, as of the report last handed to the session, so
    // it and sink_report_state() always describe the same report.
    return s_tap_seen;
}

static bool sink_report_state(void *ctx, uint32_t *buttons, bool *motion)
{
    (void)ctx;
    return inj_session_report_state(&s_inj, buttons, motion);
}

static const kmcmd_ops_t s_kmcmd_ops = {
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

// --- usb_console.c: the console's transport, a UART instead of USB CDC ------------

static char s_tx_ring[TX_RING_SIZE];
static uint32_t s_tx_head;  // next byte to send
static uint32_t s_tx_tail;  // next free place

static uint32_t console_write(void *ctx, const char *data, uint32_t length)
{
    (void)ctx;
    uint32_t taken = 0u;
    while (taken < length) {
        const uint32_t next = (s_tx_tail + 1u) % TX_RING_SIZE;
        if (next == s_tx_head) {
            break;  // full: console.c counts the rest in txdrop
        }
        s_tx_ring[s_tx_tail] = data[taken++];
        s_tx_tail = next;
    }
    return taken;
}

static void console_stats(void *ctx, console_stats_t *out)
{
    (void)ctx;
    const uint32_t slots = SOC_REG(SOC_SLOT_COUNT);
    out->slots = slots;
    out->uptime_ms = slots / 8u;
    out->link_ready = FIELD(SOC_REG(SOC_CTRL), CTRL_ALIVE) != 0u;
}

static const console_ops_t s_console_ops = {
    .write = console_write,
    .stats = console_stats,
    .cpu1_halt = NULL,
    .cpu1_start = NULL,
    .fault_inject = NULL,
    .ctx = NULL,
};

static void console_service(void)
{
    // Received bytes, in bounded bites as usb_console_poll() takes them.
    uint8_t buffer[16];
    uint32_t count = 0u;
    while (count < sizeof(buffer)) {
        const uint32_t word = SOC_REG(SOC_UART_DATA);
        if (FIELD(word, UART_DATA_VALID) == 0u) {
            break;
        }
        buffer[count++] = (uint8_t)FIELD(word, UART_DATA_BYTE);
    }
    if (count != 0u) {
        console_feed(buffer, count);
    }
    console_flood_step();

    if (s_tx_head != s_tx_tail && FIELD(SOC_REG(SOC_UART_STATUS), UART_STATUS_TX_READY) != 0u) {
        SOC_REG(SOC_UART_DATA) = (uint8_t)s_tx_ring[s_tx_head];
        s_tx_head = (s_tx_head + 1u) % TX_RING_SIZE;
    }
}

// --- the loop --------------------------------------------------------------------

int main(void)
{
    // A restart keeps the RAM as it was, and only .bss is cleared on the way
    // in: anything with an initial value that this file changes is set here.
    s_tap_filter = UINT32_MAX;
    inj_session_init(&s_inj);
    console_init(&s_console_ops);
    kmcmd_init(&s_kmcmd_ops);
    // The gateware times a click's hold on its slot counter, 8 ticks to the
    // millisecond; see usb_console_init().
    kmcmd_set_reports_per_ms(8u);

    if (g_console_divisor != 0u) {
        SOC_REG(SOC_UART_DIVISOR) = g_console_divisor;
    }
    s_slots_done = SOC_REG(SOC_SLOT_COUNT);
    console_greet();

    bool km_was_ready = false;
    for (;;) {
        // Say "alive", and notice when the FPGA stopped believing it: a pass
        // that took longer than the watchdog allows cost the plane its map,
        // which is what a dropped link was on the MCU.
        const uint32_t ctrl = SOC_REG(SOC_CTRL);
        const bool alive = FIELD(ctrl, CTRL_ALIVE) != 0u;
        s_link_up = !(s_link_up && !alive);
        SOC_REG(SOC_CTRL) = SOC_CTRL_ALIVE_MASK;
        // Reflect the link into the session first, on every pass, as
        // link_drain_rx() does before it consumes anything: a verdict offered
        // to a session still in WAIT_LINK is one it ignores.
        inj_session_set_link(&s_inj, s_link_up);

        console_service();
        if (s_link_up) {
            // link_drain_rx(): telemetry is only consumed while the link is up.
            descriptor_step(FIELD(ctrl, CTRL_SESSION_ACTIVE) != 0u);
            report_service();
            map_status_service(ctrl);
        }

        // usb_console_poll(): tell kmcmd when the session stops or starts
        // being able to honour commands, then drain one step.
        const bool km_ready_now = inject_ready();
        if (km_ready_now != km_was_ready) {
            kmcmd_set_link(km_ready_now);
            km_was_ready = km_ready_now;
        }
        (void)kmcmd_step();

        slot_service();
    }
}
