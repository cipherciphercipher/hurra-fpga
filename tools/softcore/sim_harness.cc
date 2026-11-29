// Testbench harness for the whole-system simulation (see build_sim.py).
//
// The model is yosys' CXXRTL translation of sim_top.py: the controller core,
// its memories with the firmware in them, the registers, the injection plane,
// the descriptor store, the relay and the opportunity tracker. This file is
// everything outside that: a clock, a serial terminal on the console's UART,
// a mouse (its report descriptor, its polls, its reports or its NAKs) and a
// recorder for what the plane hands the clone. run_e2e.py drives it through
// the small C interface at the bottom.
//
// Nothing here knows what the firmware is supposed to do. It moves bytes and
// writes down when things happened, in clock cycles.

#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "sim_top.h"

// Where the model keeps the core's memories, and the signals inside each core
// that say "an instruction completes this cycle" and where it was. yosys kept
// the module hierarchy (build_sim.py), so they are members of nested objects.
#define CORE_ROM(top) (top).cell_p_controller.memory_p_rom
#define CORE_RAM(top) (top).cell_p_controller.memory_p_ram
#define CORE_CPU(top) (top).cell_p_controller.cell_p_cpu
#if defined(CORE_VEXRISCV)
// An instruction is in the last pipeline stage for exactly one cycle.
#define CORE_RETIRING(top) read(CORE_CPU(top).p_writeBack__arbitration__isValid)
#define CORE_RETIRING_PC(top) read(CORE_CPU(top).p_memory__to__writeBack__PC)
#elif defined(CORE_PICORV32)
// decoder_trigger pulses once as each instruction is decoded; the pseudo
// trigger re-arms it after a load or store, which is not a new instruction.
#define CORE_RETIRING(top) \
    (read(CORE_CPU(top).p_decoder__trigger) && !read(CORE_CPU(top).p_decoder__pseudo__trigger))
#define CORE_RETIRING_PC(top) read(CORE_CPU(top).p_reg__next__pc)
#endif

namespace {

// A port of the model is a value<> or a wire<> depending on how yosys chose
// to compute it; read either the same way.
template <size_t Bits>
uint32_t read(const cxxrtl::value<Bits> &port) { return port.template get<uint32_t>(); }
template <size_t Bits>
uint32_t read(const cxxrtl::wire<Bits> &port) { return port.curr.template get<uint32_t>(); }

// softcore_regs.py word indices this harness looks for in the bus trace.
const uint32_t REG_UART_DATA = 0;
const uint32_t REG_CTRL = 5;

struct Report {
    uint64_t cycle;
    std::vector<uint8_t> bytes;
};

struct BusWrite {
    uint64_t cycle;
    uint32_t address;
    uint32_t data;
};

struct Sim {
    cxxrtl_design::p_top top;
    uint64_t cycle = 0;

    // Serial terminal, host to core.
    uint32_t divisor = 521;
    std::deque<uint8_t> rx_queue;
    int rx_bit = -1;          // -1 idle, 0 start, 1..8 data, 9 stop
    uint32_t rx_timer = 0;
    uint8_t rx_byte = 0;
    uint64_t rx_last_done = 0;  // cycle the stop bit of the last byte ended

    // Serial terminal, core to host.
    std::vector<uint8_t> tx_bytes;
    std::vector<uint64_t> tx_cycles;
    int tx_bit = -1;
    uint32_t tx_timer = 0;
    uint8_t tx_byte = 0;

    // The mouse.
    uint32_t poll_period = 0;   // cycles between polls; 0 = never polled
    uint32_t poll_answer = 600; // cycles from a poll to its report or NAK
    uint32_t poll_endpoint = 1;
    uint32_t report_interface = 0;
    bool moving = false;        // answer every poll with `moving_report`
    std::vector<uint8_t> moving_report;
    std::deque<std::vector<uint8_t>> native_queue;  // one-off reports
    std::vector<uint8_t> native_now;
    size_t native_position = 0;
    bool native_active = false;
    uint64_t next_poll = 0;
    int64_t answer_at = -1;
    uint64_t polls = 0;
    uint64_t naks = 0;

    // What reached the clone's relay.
    std::vector<Report> reports;
    std::vector<uint8_t> current;

    // What the core did.
    std::vector<BusWrite> writes;
    uint64_t register_reads[32] = {};
    uint64_t register_writes[32] = {};
    uint64_t instructions = 0;
    std::vector<uint32_t> pc_histogram;

    // Every named signal of the model, for sim_peek(); filled on first use.
    cxxrtl::debug_items items;
    bool items_ready = false;

    Sim() : pc_histogram(1u << 15, 0) {}

    void low_phase() {
        top.p_clk.set<bool>(false);
        top.step();
    }

    void drive_terminal() {
        bool level = true;
        if (rx_bit < 0 && !rx_queue.empty()) {
            rx_byte = rx_queue.front();
            rx_queue.pop_front();
            rx_bit = 0;
            rx_timer = divisor;
        }
        if (rx_bit >= 0) {
            if (rx_bit == 0) {
                level = false;
            } else if (rx_bit <= 8) {
                level = ((rx_byte >> (rx_bit - 1)) & 1) != 0;
            }
            if (--rx_timer == 0) {
                rx_timer = divisor;
                if (++rx_bit == 10) {
                    rx_bit = -1;
                    rx_last_done = cycle;
                }
            }
        }
        top.p_uart__rx.set<bool>(level);
    }

    void watch_terminal() {
        const bool level = read(top.p_uart__tx);
        if (tx_bit < 0) {
            if (!level) {
                tx_bit = 0;
                tx_timer = divisor / 2;
                tx_byte = 0;
            }
            return;
        }
        if (--tx_timer != 0) {
            return;
        }
        tx_timer = divisor;
        if (tx_bit == 0) {
            tx_bit = level ? -1 : 1;  // a start bit that did not last was a glitch
        } else if (tx_bit <= 8) {
            if (level) {
                tx_byte |= (uint8_t)(1u << (tx_bit - 1));
            }
            tx_bit++;
        } else {
            if (level) {
                tx_bytes.push_back(tx_byte);
                tx_cycles.push_back(cycle);
            }
            tx_bit = -1;
        }
    }

    // Inputs for this cycle, set before the low phase so that the plane's
    // combinational `report_ready` answers them before the clock edge.
    void drive_mouse() {
        top.p_poll__start.set<bool>(false);
        top.p_poll__nak.set<bool>(false);
        top.p_poll__endpoint.set<uint32_t>(poll_endpoint);
        if (poll_period != 0 && cycle >= next_poll && answer_at < 0 && !native_active) {
            next_poll = cycle + poll_period;
            top.p_poll__start.set<bool>(true);
            answer_at = (int64_t)(cycle + poll_answer);
            polls++;
        } else if (answer_at >= 0 && (int64_t)cycle >= answer_at && !native_active) {
            answer_at = -1;
            if (!native_queue.empty()) {
                native_now = native_queue.front();
                native_queue.pop_front();
                native_active = true;
            } else if (moving) {
                native_now = moving_report;
                native_active = true;
            } else {
                top.p_poll__nak.set<bool>(true);
                naks++;
            }
            native_position = 0;
        }
        if (native_active) {
            top.p_report__valid.set<bool>(true);
            top.p_report__data.set<uint32_t>(native_now[native_position]);
            top.p_report__first.set<bool>(native_position == 0);
            top.p_report__last.set<bool>(native_position + 1 == native_now.size());
            top.p_report__interface.set<uint32_t>(report_interface);
            top.p_report__endpoint.set<uint32_t>(poll_endpoint);
        } else {
            top.p_report__valid.set<bool>(false);
            top.p_report__first.set<bool>(false);
            top.p_report__last.set<bool>(false);
        }
    }

    void tick() {
        drive_terminal();
        drive_mouse();
        low_phase();
        const bool taken = native_active && read(top.p_report__ready);

        top.p_clk.set<bool>(true);
        top.step();

        if (taken && ++native_position == native_now.size()) {
            native_active = false;
        }
        watch_terminal();
        if (read(top.p_out__valid)) {
            current.push_back(read(top.p_out__data));
            if (read(top.p_out__last)) {
                reports.push_back({cycle, current});
                current.clear();
            }
        }
        if (read(top.p_bus__ack)) {
            const uint32_t address = read(top.p_bus__adr);
            if (read(top.p_bus__we)) {
                register_writes[address]++;
                if (address != REG_CTRL && address != REG_UART_DATA) {
                    writes.push_back({cycle, address, read(top.p_bus__wdata)});
                }
            } else {
                register_reads[address]++;
            }
        }
#if defined(CORE_RETIRING)
        if (CORE_RETIRING(top)) {
            instructions++;
            const uint32_t pc = CORE_RETIRING_PC(top);
            if ((pc >> 1) < pc_histogram.size()) {
                pc_histogram[pc >> 1]++;
            }
        }
#endif
        cycle++;
    }
};

}  // namespace

#define API extern "C" __declspec(dllexport)

API void *sim_create() { return new Sim(); }
API void sim_destroy(void *handle) { delete (Sim *)handle; }

API void sim_run(void *handle, uint64_t cycles) {
    Sim *sim = (Sim *)handle;
    for (uint64_t i = 0; i < cycles; ++i) {
        sim->tick();
    }
}

API void sim_reset(void *handle, uint32_t cycles) {
    Sim *sim = (Sim *)handle;
    sim->top.p_rst.set<bool>(true);
    sim_run(handle, cycles);
    sim->top.p_rst.set<bool>(false);
}

enum {
    SET_HOLD_CORE = 0,
    SET_SESSION_ACTIVE,
    SET_ENDPOINT_COUNT,
    SET_ENDPOINT_INTERFACE0,
    SET_ENDPOINT_NUMBER0,
    SET_UART_DIVISOR,
    SET_POLL_PERIOD,
    SET_POLL_ANSWER,
    SET_MOVING,
};

API void sim_set(void *handle, int which, uint32_t value) {
    Sim *sim = (Sim *)handle;
    switch (which) {
    case SET_HOLD_CORE: sim->top.p_hold__core.set<bool>(value != 0); break;
    case SET_SESSION_ACTIVE: sim->top.p_session__active.set<bool>(value != 0); break;
    case SET_ENDPOINT_COUNT: sim->top.p_endpoint__count.set<uint32_t>(value); break;
    case SET_ENDPOINT_INTERFACE0: sim->top.p_endpoint__interface__0.set<uint32_t>(value); break;
    case SET_ENDPOINT_NUMBER0:
        sim->top.p_endpoint__number__0.set<uint32_t>(value);
        sim->poll_endpoint = value;
        break;
    case SET_UART_DIVISOR: sim->divisor = value; break;
    case SET_POLL_PERIOD:
        sim->poll_period = value;
        sim->next_poll = sim->cycle;
        break;
    case SET_POLL_ANSWER: sim->poll_answer = value; break;
    case SET_MOVING: sim->moving = value != 0; break;
    default: break;
    }
}

enum {
    GET_CYCLE = 0,
    GET_LINK_READY,
    GET_MAP_ACTIVE,
    GET_SLOT_COUNTER,
    GET_NATIVE_REPORTS,
    GET_SYNTHESIZED_REPORTS,
    GET_MUTATED_REPORTS,
    GET_COMMAND_COMMITS,
    GET_INVALID_COMMANDS,
    GET_INSTRUCTIONS,
    GET_POLLS,
    GET_NAKS,
    GET_RX_IDLE,
    GET_RX_LAST_DONE,
};

API uint64_t sim_get(void *handle, int which) {
    Sim *sim = (Sim *)handle;
    switch (which) {
    case GET_CYCLE: return sim->cycle;
    case GET_LINK_READY: return read(sim->top.p_link__ready);
    case GET_MAP_ACTIVE: return read(sim->top.p_map__active);
    case GET_SLOT_COUNTER: return read(sim->top.p_slot__counter);
    case GET_NATIVE_REPORTS: return read(sim->top.p_native__reports);
    case GET_SYNTHESIZED_REPORTS: return read(sim->top.p_synthesized__reports);
    case GET_MUTATED_REPORTS: return read(sim->top.p_mutated__reports);
    case GET_COMMAND_COMMITS: return read(sim->top.p_command__commits);
    case GET_INVALID_COMMANDS: return read(sim->top.p_invalid__commands);
    case GET_INSTRUCTIONS: return sim->instructions;
    case GET_POLLS: return sim->polls;
    case GET_NAKS: return sim->naks;
    case GET_RX_IDLE: return sim->rx_bit < 0 && sim->rx_queue.empty();
    case GET_RX_LAST_DONE: return sim->rx_last_done;
    default: return 0;
    }
}

// Load the firmware: the program into the core's ROM and the data image into
// its RAM, as the bitstream's memory initialisation does on the board. The
// rest of the RAM is zeroed. Call before the reset.
API void sim_load(void *handle, const uint32_t *rom, uint32_t rom_words, const uint32_t *ram,
                  uint32_t ram_words) {
    Sim *sim = (Sim *)handle;
    auto &rom_memory = CORE_ROM(sim->top);
    auto &ram_memory = CORE_RAM(sim->top);
    for (uint32_t i = 0; i < rom_memory.depth; ++i) {
        rom_memory[i].set<uint32_t>(i < rom_words ? rom[i] : 0u);
    }
    for (uint32_t i = 0; i < ram_memory.depth; ++i) {
        ram_memory[i].set<uint32_t>(i < ram_words ? ram[i] : 0u);
    }
}

// Replace the program alone, while the core runs: how a test breaks the
// firmware (all zeroes is an illegal instruction everywhere) and mends it.
API void sim_load_rom(void *handle, const uint32_t *rom, uint32_t rom_words) {
    Sim *sim = (Sim *)handle;
    auto &rom_memory = CORE_ROM(sim->top);
    for (uint32_t i = 0; i < rom_memory.depth; ++i) {
        rom_memory[i].set<uint32_t>(i < rom_words ? rom[i] : 0u);
    }
}

// One word of the core's RAM as it is now (for measuring the stack's depth).
API uint32_t sim_peek_ram(void *handle, uint32_t word) {
    Sim *sim = (Sim *)handle;
    auto &ram_memory = CORE_RAM(sim->top);
    return word < ram_memory.depth ? ram_memory[word].get<uint32_t>() : 0u;
}

// Put one descriptor into the descriptor store through its capture port, as
// the enumerator does (tests/_descriptor_store_helpers.py seed_descriptor).
API int sim_seed_descriptor(void *handle, uint32_t type, uint32_t index, uint32_t w_index,
                            const uint8_t *data, uint32_t length) {
    Sim *sim = (Sim *)handle;
    auto &top = sim->top;
    top.p_capture__type.set<uint32_t>(type);
    top.p_capture__index.set<uint32_t>(index);
    top.p_capture__w__index.set<uint32_t>(w_index);
    top.p_capture__start.set<bool>(true);
    sim->tick();
    top.p_capture__start.set<bool>(false);
    for (uint32_t i = 0; i < length; ++i) {
        top.p_capture__data.set<uint32_t>(data[i]);
        top.p_capture__valid.set<bool>(true);
        uint32_t waited = 0;
        for (;;) {
            sim->low_phase();
            if (read(top.p_capture__ready)) {
                break;
            }
            sim->tick();
            if (++waited > 100000) {
                return -1;
            }
        }
        sim->tick();
    }
    top.p_capture__valid.set<bool>(false);
    top.p_capture__commit.set<bool>(true);
    sim->tick();
    top.p_capture__commit.set<bool>(false);
    sim->tick();
    return 0;
}

API void sim_uart_send(void *handle, const uint8_t *data, uint32_t length) {
    Sim *sim = (Sim *)handle;
    sim->rx_queue.insert(sim->rx_queue.end(), data, data + length);
}

API void sim_native_report(void *handle, const uint8_t *data, uint32_t length) {
    Sim *sim = (Sim *)handle;
    sim->native_queue.emplace_back(data, data + length);
}

API void sim_moving_report(void *handle, const uint8_t *data, uint32_t length) {
    Sim *sim = (Sim *)handle;
    sim->moving_report.assign(data, data + length);
}

// Take what the console printed since the last call: bytes, and the cycle
// each one's stop bit ended in.
API uint32_t sim_take_uart(void *handle, uint8_t *bytes, uint64_t *cycles, uint32_t capacity) {
    Sim *sim = (Sim *)handle;
    const uint32_t count = (uint32_t)(sim->tx_bytes.size() < capacity ? sim->tx_bytes.size() : capacity);
    for (uint32_t i = 0; i < count; ++i) {
        bytes[i] = sim->tx_bytes[i];
        cycles[i] = sim->tx_cycles[i];
    }
    sim->tx_bytes.erase(sim->tx_bytes.begin(), sim->tx_bytes.begin() + count);
    sim->tx_cycles.erase(sim->tx_cycles.begin(), sim->tx_cycles.begin() + count);
    return count;
}

// Take the reports handed to the clone since the last call, as records of
// [cycle: 8 bytes][length: 1 byte][bytes]. Returns the bytes written.
API uint32_t sim_take_reports(void *handle, uint8_t *out, uint32_t capacity) {
    Sim *sim = (Sim *)handle;
    uint32_t used = 0;
    size_t taken = 0;
    for (const Report &report : sim->reports) {
        const uint32_t need = 9u + (uint32_t)report.bytes.size();
        if (used + need > capacity) {
            break;
        }
        std::memcpy(out + used, &report.cycle, 8);
        out[used + 8] = (uint8_t)report.bytes.size();
        std::memcpy(out + used + 9, report.bytes.data(), report.bytes.size());
        used += need;
        taken++;
    }
    sim->reports.erase(sim->reports.begin(), sim->reports.begin() + taken);
    return used;
}

// Take the register writes since the last call (all but CTRL and UART_DATA),
// three 64-bit words each: cycle, register index, data.
API uint32_t sim_take_writes(void *handle, uint64_t *out, uint32_t capacity) {
    Sim *sim = (Sim *)handle;
    const uint32_t count = (uint32_t)(sim->writes.size() < capacity ? sim->writes.size() : capacity);
    for (uint32_t i = 0; i < count; ++i) {
        out[3 * i] = sim->writes[i].cycle;
        out[3 * i + 1] = sim->writes[i].address;
        out[3 * i + 2] = sim->writes[i].data;
    }
    sim->writes.erase(sim->writes.begin(), sim->writes.begin() + count);
    return count;
}

// reads[32] then writes[32]: acknowledged accesses per register so far.
API void sim_register_counts(void *handle, uint64_t *out) {
    Sim *sim = (Sim *)handle;
    std::memcpy(out, sim->register_reads, sizeof(sim->register_reads));
    std::memcpy(out + 32, sim->register_writes, sizeof(sim->register_writes));
}

// Instructions retired per program address (index = address / 2); optionally
// cleared, so a caller can profile one stretch of the run.
API uint32_t sim_profile(void *handle, uint32_t *out, uint32_t capacity, int clear) {
    Sim *sim = (Sim *)handle;
    const uint32_t count =
        (uint32_t)(sim->pc_histogram.size() < capacity ? sim->pc_histogram.size() : capacity);
    std::memcpy(out, sim->pc_histogram.data(), count * sizeof(uint32_t));
    if (clear) {
        std::fill(sim->pc_histogram.begin(), sim->pc_histogram.end(), 0u);
    }
    return count;
}

// Read any named signal of the model as it stands now, 32 bits per word, low
// word first. The name is the hierarchical path with spaces between levels
// ("plane engine output_data"). Returns the signal's width in bits, -1 when
// there is no such signal, -2 when the model does not keep its value.
API int sim_peek(void *handle, const char *name, uint32_t *out, uint32_t capacity) {
    Sim *sim = (Sim *)handle;
    if (!sim->items_ready) {
        sim->top.debug_info(&sim->items, nullptr, "");
        sim->items_ready = true;
    }
    if (sim->items.count(name) == 0) {
        return -1;
    }
    const cxxrtl::debug_item &item = sim->items.at(name)[0];
    if (item.outline != nullptr) {
        item.outline->eval();
    }
    if (item.curr == nullptr) {
        return -2;
    }
    const uint32_t words = (uint32_t)((item.width + 31) / 32);
    for (uint32_t i = 0; i < words && i < capacity; ++i) {
        out[i] = item.curr[i];
    }
    return (int)item.width;
}

// The names sim_peek() knows that contain `fragment`, one per line.
API uint32_t sim_names(void *handle, const char *fragment, char *out, uint32_t capacity) {
    Sim *sim = (Sim *)handle;
    if (!sim->items_ready) {
        sim->top.debug_info(&sim->items, nullptr, "");
        sim->items_ready = true;
    }
    std::string found;
    for (const auto &entry : sim->items.table) {
        if (entry.first.find(fragment) != std::string::npos) {
            found += entry.first;
            found += '\n';
        }
    }
    const uint32_t count = (uint32_t)(found.size() < capacity ? found.size() : capacity - 1);
    std::memcpy(out, found.data(), count);
    out[count] = 0;
    return (uint32_t)found.size();
}
