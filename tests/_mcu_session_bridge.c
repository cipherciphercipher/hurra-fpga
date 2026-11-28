// The MCXN947's injection session and console grammar, driven a slot at a time
// over stdin/stdout so a Python test can run them against the simulated
// gateware.
//
// Everything that decides behaviour is the firmware's own source, compiled
// unmodified: inj_session.c, kmcmd.c, the descriptor set and reassembler, the
// layout compilers and the frame builders. What is restated here is the glue
// that link.c and usb_console.c keep in translation units full of MMIO, which
// no host can compile:
//
//   consume()             link.c  link_inject_consume()
//   descriptor_service()  link.c  link_descriptor_service()
//   sink_*()              usb_console.c  km_*()  over  link.c  link_inject_*()
//   the edge tracking in tick()      usb_console.c  usb_console_poll()
//
// It is kept line for line as close to those as a host build allows, and a
// change to either of them has to be made here too.
//
// Protocol, one request per line, one reply line each:
//
//   L <0|1>                      link down / up                 -> ok
//   RX <type> <52 hex digits>    one FPGA->MCU frame            -> ok
//   K <console line>             one km.* / pad.* line          -> K <verdict> <reply>
//   T                            one 125 us slot                -> TX <type> <seq> <52 hex> ...
//                                                               or IDLE ...
//   Q                            quit
//
// Every T reply ends with ` phase=<n> ready=<0|1> class=<n>`. In a K reply the
// CR and LF of the firmware's answer are written as \r and \n.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hid_descriptor_set.h"
#include "hid_mouse_layout.h"
#include "hid_pad_layout.h"
#include "inj_session.h"
#include "kmcmd.h"
#include "link.h"
#include "spi_frame.h"

static inj_session_t s_inj;
static hid_descriptor_set_t s_descset;
static hid_layout_t s_compiled;
static bool s_link_up;
static uint32_t s_slots;

// --- link.c: link_inject_consume() ---------------------------------------------

static void consume(uint8_t type, const uint8_t payload[INJ_FRAME_PAYLOAD_SIZE])
{
    if (type == INJ_TYPE_REPORT_FRAGMENT) {
        inj_report_fragment_payload_t fragment;
        memcpy(&fragment, payload, sizeof(fragment));
        inj_session_observe_report(&s_inj, &fragment);
    } else if (type == INJ_TYPE_MAP_STATUS) {
        inj_map_status_payload_t status;
        memcpy(&status, payload, sizeof(status));
        inj_session_observe_map_status(&s_inj, &status);
    } else if (type == INJ_TYPE_DESCRIPTOR_FRAGMENT) {
        inj_descriptor_fragment_payload_t fragment;
        memcpy(&fragment, payload, sizeof(fragment));
        const hid_descriptor_set_push_t pushed = hid_descriptor_set_push(&s_descset, &fragment);
        if (pushed.result != HID_DESCRIPTOR_FRAGMENT_IGNORED_INTERFACE) {
            inj_session_observe_descriptor(&s_inj, fragment.descriptor_generation, pushed.slot,
                                           pushed.newly_complete);
        }
    }
}

// --- link.c: link_descriptor_service() -----------------------------------------

static void descriptor_service(void)
{
    if (s_descset.have_generation) {
        const uint8_t complete = hid_descriptor_set_complete_mask(&s_descset);
        inj_session_sync_descriptors(&s_inj, s_descset.generation, complete);
        if (s_inj.have_generation && s_inj.descriptor_generation == s_descset.generation) {
            hid_descriptor_set_redirty(&s_descset, (uint8_t)(complete & ~s_inj.judged_mask));
        }
    }
    uint8_t slot = 0u;
    hid_descriptor_snapshot_t snap;
    if (!hid_descriptor_set_take_dirty(&s_descset, &slot) ||
        !hid_descriptor_set_snapshot(&s_descset, slot, &snap)) {
        return;
    }
    const hid_mouse_status_t verdict = hid_mouse_compile(snap.bytes, snap.length, &s_compiled);
    bool injectable = verdict == HID_MOUSE_OK;
    if (verdict == HID_MOUSE_NOT_MOUSE) {
        injectable = hid_pad_compile(snap.bytes, snap.length, &s_compiled) == HID_PAD_OK;
    }
    if (hid_descriptor_set_snapshot_valid(&s_descset, &snap)) {
        inj_session_offer_layout(&s_inj, snap.generation, snap.slot, snap.interface_number,
                                 snap.endpoint_number, injectable ? &s_compiled : NULL);
    }
}

// --- usb_console.c km_*() over link.c link_inject_*() --------------------------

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
    return s_slots;
}

static uint32_t sink_reports_seen(void *ctx)
{
    (void)ctx;
    return s_inj.layout_reports_seen;
}

static bool sink_report_state(void *ctx, uint32_t *buttons, bool *motion)
{
    (void)ctx;
    return inj_session_report_state(&s_inj, buttons, motion);
}

static const kmcmd_ops_t s_ops = {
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

// --- one slot --------------------------------------------------------------------

static void print_hex(const uint8_t *bytes, size_t count)
{
    for (size_t i = 0u; i < count; ++i) {
        printf("%02x", bytes[i]);
    }
}

static void tick(void)
{
    // The foreground loop: compile what completed, tell kmcmd when the session
    // stops or starts being able to honour commands, drain one step.
    descriptor_service();
    static bool s_km_was_ready;
    const bool km_ready_now = inject_ready();
    if (km_ready_now != s_km_was_ready) {
        kmcmd_set_link(km_ready_now);
        s_km_was_ready = km_ready_now;
    }
    (void)kmcmd_step();

    // The retirement interrupt: one slot retired, the next staged.
    s_slots++;
    inj_session_set_link(&s_inj, s_link_up);
    uint8_t slot[INJ_FRAME_SIZE];
    if (inj_session_fill_tx(&s_inj, slot)) {
        uint8_t type = 0u;
        uint8_t sequence = 0u;
        const uint8_t *payload = NULL;
        uint8_t length = 0u;
        if (spi_frame_unpack(slot, &type, &sequence, &payload, &length) != SPI_FRAME_OK ||
            length != INJ_FRAME_PAYLOAD_SIZE) {
            printf("ERROR the session staged a frame that does not unpack\n");
            return;
        }
        printf("TX %02x %02x ", type, sequence);
        print_hex(payload, INJ_FRAME_PAYLOAD_SIZE);
    } else {
        printf("IDLE");
    }
    printf(" phase=%d ready=%d class=%d\n", (int)inj_session_phase(&s_inj), inject_ready() ? 1 : 0,
           (int)sink_device_class(NULL));
}

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

static bool parse_hex(const char *text, uint8_t *out, size_t count)
{
    for (size_t i = 0u; i < count; ++i) {
        const int high = hex_digit(text[2u * i]);
        const int low = (high < 0) ? -1 : hex_digit(text[2u * i + 1u]);
        if (low < 0) {
            return false;
        }
        out[i] = (uint8_t)((high << 4) | low);
    }
    return true;
}

int main(void)
{
    static char line[512];

    inj_session_init(&s_inj);
    hid_descriptor_set_init(&s_descset);
    kmcmd_init(&s_ops);
    kmcmd_set_mode(KMCMD_MODE_MAKCU);

    while (fgets(line, sizeof(line), stdin) != NULL) {
        size_t length = strlen(line);
        while (length != 0u && (line[length - 1u] == '\n' || line[length - 1u] == '\r')) {
            line[--length] = '\0';
        }
        if (line[0] == 'Q') {
            break;
        }
        if (line[0] == 'L' && line[1] == ' ') {
            s_link_up = line[2] == '1';
            inj_session_set_link(&s_inj, s_link_up);
            printf("ok\n");
        } else if (line[0] == 'R' && line[1] == 'X' && length == 3u + 2u + 1u + 52u) {
            uint8_t type = 0u;
            uint8_t payload[INJ_FRAME_PAYLOAD_SIZE];
            if (parse_hex(&line[3], &type, 1u) && parse_hex(&line[6], payload, sizeof(payload))) {
                consume(type, payload);
                printf("ok\n");
            } else {
                printf("ERROR bad hex\n");
            }
        } else if (line[0] == 'K' && line[1] == ' ') {
            char reply[KMCMD_REPLY_MAX];
            const kmcmd_verdict_t verdict = kmcmd_line(&line[2], reply, sizeof(reply));
            printf("K %d ", (int)verdict);
            for (size_t i = 0u; reply[i] != '\0'; ++i) {
                if (reply[i] == '\r') {
                    printf("\\r");
                } else if (reply[i] == '\n') {
                    printf("\\n");
                } else {
                    putchar(reply[i]);
                }
            }
            printf("\n");
        } else if (line[0] == 'T' && length == 1u) {
            tick();
        } else {
            printf("ERROR unknown request\n");
        }
        fflush(stdout);
    }
    return 0;
}
