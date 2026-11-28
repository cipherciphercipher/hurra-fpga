"""Axis locks: PHYSICAL_MASK.flags drops the device's own motion.

Each relative axis has a positive and a negative lock bit. While one is set,
the device's own motion in that direction reads as zero on its way to the PC;
motion injected by RELATIVE commands still passes, clamped and carried over
exactly as it is on a device that is lying still. This is ``km.lock_mx`` and
its relatives, the motion counterpart of the button mask.
"""

import random
from dataclasses import replace

import pytest
from amaranth.sim import Simulator
from test_click_hold_e2e import RelayLog, mouse_entries, run_frames
from test_injection import (
    InjectionHarness,
    commit_map,
    drain_report,
    extract_signed,
    insert_bits,
    map_entry,
    pulse_sof,
    push_report,
    wait_for_output,
)
from test_injection_e2e import IntegrationHarness, commit_entries, initialize, send_rx
from test_mcu_compiled_map_e2e import _compile_and_run, needs_cc

from hurra_cynthion.injection import AXIS_LOCK_BITS, AXIS_LOCK_PAIRS
from hurra_cynthion.injection_wire import (
    FIELD_ALLOWED_MASKS,
    INJ_CLEAR_FLAG_MOTION,
    INJ_CLEAR_FLAG_PHYSICAL_MASKS,
    INJ_MAP_ENTRY_FLAG_BUTTON,
    INJ_MAP_ENTRY_FLAG_PAN,
    INJ_MAP_ENTRY_FLAG_RELATIVE,
    INJ_MAP_ENTRY_FLAG_SIGNED,
    INJ_MAP_ENTRY_FLAG_WHEEL,
    INJ_MAP_ENTRY_FLAG_X,
    INJ_MAP_ENTRY_FLAG_Y,
    INJ_PHYSICAL_MASK_FLAG_PAN_NEGATIVE,
    INJ_PHYSICAL_MASK_FLAG_PAN_POSITIVE,
    INJ_PHYSICAL_MASK_FLAG_WHEEL_NEGATIVE,
    INJ_PHYSICAL_MASK_FLAG_WHEEL_POSITIVE,
    INJ_PHYSICAL_MASK_FLAG_X_NEGATIVE,
    INJ_PHYSICAL_MASK_FLAG_X_POSITIVE,
    INJ_PHYSICAL_MASK_FLAG_Y_NEGATIVE,
    INJ_PHYSICAL_MASK_FLAG_Y_POSITIVE,
    INJ_RELATIVE_FLAG_X,
    INJ_RELATIVE_FLAG_Y,
    INJ_TYPE_PHYSICAL_MASK,
    INJ_TYPE_RELATIVE,
    PhysicalMaskPayload,
    RelativePayload,
    unpack_slot,
)

LOCK_X = INJ_PHYSICAL_MASK_FLAG_X_POSITIVE | INJ_PHYSICAL_MASK_FLAG_X_NEGATIVE
LOCK_Y = INJ_PHYSICAL_MASK_FLAG_Y_POSITIVE | INJ_PHYSICAL_MASK_FLAG_Y_NEGATIVE
LOCK_WHEEL = INJ_PHYSICAL_MASK_FLAG_WHEEL_POSITIVE | INJ_PHYSICAL_MASK_FLAG_WHEEL_NEGATIVE
LOCK_PAN = INJ_PHYSICAL_MASK_FLAG_PAN_POSITIVE | INJ_PHYSICAL_MASK_FLAG_PAN_NEGATIVE

RELATIVE = INJ_MAP_ENTRY_FLAG_SIGNED | INJ_MAP_ENTRY_FLAG_RELATIVE

#: A five-byte report with nothing byte-aligned in its first three bytes:
#: 12-bit X and Y share the middle byte, then an 8-bit wheel and an 8-bit pan.
AXES = {
    "x": (0, 12, INJ_MAP_ENTRY_FLAG_X, 0x30),
    "y": (12, 12, INJ_MAP_ENTRY_FLAG_Y, 0x31),
    "wheel": (24, 8, INJ_MAP_ENTRY_FLAG_WHEEL, 0x38),
    "pan": (32, 8, INJ_MAP_ENTRY_FLAG_PAN, 0x3C),
}
REPORT_LENGTH = 5


def four_axis_entries():
    return [
        map_entry(
            bit_offset=offset,
            bit_width=width,
            flags=RELATIVE | axis_flag,
            logical_minimum=-(1 << (width - 1)) + 1,
            logical_maximum=(1 << (width - 1)) - 1,
            report_length=REPORT_LENGTH,
            usage=usage,
            entry_index=index,
        )
        for index, (offset, width, axis_flag, usage) in enumerate(AXES.values())
    ]


def encode(**motion: int) -> bytes:
    report = bytearray(REPORT_LENGTH)
    for name, value in motion.items():
        offset, width, _flag, _usage = AXES[name]
        insert_bits(report, offset, width, value)
    return bytes(report)


def decode(report: bytes) -> dict[str, int]:
    return {
        name: extract_signed(report, offset, width)
        for name, (offset, width, _flag, _usage) in AXES.items()
    }


def expect_locked(motion: dict[str, int], locks: int) -> dict[str, int]:
    """The reference model: a locked direction reads zero, everything else passes."""
    result = {}
    for (name, value), (positive, negative) in zip(motion.items(), AXIS_LOCK_PAIRS, strict=True):
        dropped = bool(locks & negative) if value < 0 else bool(locks & positive)
        result[name] = 0 if dropped else value
    return result


def set_mask(ctx, engine, *, axis_locks: int, buttons: int = 0, sequence: int, report_id: int = 0):
    ctx.set(engine.mask_valid, 1)
    ctx.set(engine.mask_interface, 0)
    ctx.set(engine.mask_endpoint, 1)
    ctx.set(engine.mask_report_id, report_id)
    ctx.set(engine.mask_buttons, buttons)
    ctx.set(engine.mask_axis_locks, axis_locks)
    ctx.set(engine.mask_command_sequence, sequence)


def set_relative(ctx, engine, *, x: int = 0, y: int = 0, sequence: int) -> None:
    ctx.set(engine.relative_valid, 1)
    ctx.set(engine.relative_interface, 0)
    ctx.set(engine.relative_endpoint, 1)
    ctx.set(engine.relative_report_id, 0)
    ctx.set(engine.relative_flags, INJ_RELATIVE_FLAG_X | INJ_RELATIVE_FLAG_Y)
    ctx.set(engine.relative_x, x)
    ctx.set(engine.relative_y, y)
    ctx.set(engine.relative_command_sequence, sequence)


async def exchange(ctx, engine, native: bytes) -> tuple[bytes, set[str]]:
    await push_report(ctx, engine, native)
    return await drain_report(ctx, engine, len(native))


async def lock(ctx, engine, axis_locks: int, *, sequence: int, report_id: int = 0) -> None:
    """Commit an axis-lock set through a synthesised report, as on a still device."""
    set_mask(ctx, engine, axis_locks=axis_locks, sequence=sequence, report_id=report_id)
    await pulse_sof(ctx, engine)
    await wait_for_output(ctx, engine)
    length = REPORT_LENGTH if report_id == 0 else 2
    _emitted, acknowledgements = await drain_report(ctx, engine, length)
    ctx.set(engine.mask_valid, 0)
    assert acknowledgements == {"mask"}


def run_engine(bench) -> None:
    harness = InjectionHarness()
    simulation = Simulator(harness)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(ctx) -> None:
        await bench(ctx, harness)

    simulation.add_testbench(wrapped)
    simulation.run()


def test_the_contract_assigns_every_physical_mask_flag_to_an_axis_lock() -> None:
    assert AXIS_LOCK_BITS == 8
    assert FIELD_ALLOWED_MASKS["PHYSICAL_MASK"]["flags"] == (11, 1, 0xFF)
    assert LOCK_X | LOCK_Y | LOCK_WHEEL | LOCK_PAN == 0xFF
    assert [positive | negative for positive, negative in AXIS_LOCK_PAIRS] == [
        LOCK_X,
        LOCK_Y,
        LOCK_WHEEL,
        LOCK_PAN,
    ]


def test_an_unlocked_device_passes_every_axis_untouched() -> None:
    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, four_axis_entries())
        native = encode(x=-700, y=1234, wheel=-5, pan=9)
        emitted, acknowledgements = await exchange(ctx, engine, native)
        assert emitted == native
        assert not acknowledgements
        assert ctx.get(engine.physical_axis_locks) == 0

    run_engine(bench)


def test_a_locked_axis_drops_the_devices_own_motion_in_both_directions() -> None:
    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, four_axis_entries())

        # The lock rides the very report it is acked on.
        set_mask(ctx, engine, axis_locks=LOCK_X, sequence=0x41)
        emitted, acknowledgements = await exchange(ctx, engine, encode(x=5, y=7, wheel=1, pan=-1))
        ctx.set(engine.mask_valid, 0)
        assert acknowledgements == {"mask"}
        assert decode(emitted) == {"x": 0, "y": 7, "wheel": 1, "pan": -1}
        assert ctx.get(engine.physical_axis_locks) == LOCK_X
        assert ctx.get(engine.last_committed_command_sequence) == 0x41

        # And it holds for every later report, with no command pending.
        for x in (-9, 2047, -2047, 1):
            emitted, acknowledgements = await exchange(ctx, engine, encode(x=x, y=-3, wheel=x % 5))
            assert not acknowledgements
            assert decode(emitted) == {"x": 0, "y": -3, "wheel": x % 5, "pan": 0}

    run_engine(bench)


@pytest.mark.parametrize(
    ("flag", "axis", "dropped", "passed"),
    [
        (INJ_PHYSICAL_MASK_FLAG_X_POSITIVE, "x", 5, -5),
        (INJ_PHYSICAL_MASK_FLAG_X_NEGATIVE, "x", -5, 5),
        (INJ_PHYSICAL_MASK_FLAG_Y_POSITIVE, "y", 2047, -2047),
        (INJ_PHYSICAL_MASK_FLAG_Y_NEGATIVE, "y", -1, 1),
        (INJ_PHYSICAL_MASK_FLAG_WHEEL_POSITIVE, "wheel", 1, -1),
        (INJ_PHYSICAL_MASK_FLAG_WHEEL_NEGATIVE, "wheel", -128, 127),
        (INJ_PHYSICAL_MASK_FLAG_PAN_POSITIVE, "pan", 127, -127),
        (INJ_PHYSICAL_MASK_FLAG_PAN_NEGATIVE, "pan", -3, 3),
    ],
)
def test_each_flag_drops_exactly_one_direction_of_one_axis(flag, axis, dropped, passed) -> None:
    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, four_axis_entries())
        await lock(ctx, engine, flag, sequence=0x41)

        # Every other axis moves both ways and must come through untouched.
        others = {name: 3 for name in AXES if name != axis}
        emitted, _ = await exchange(ctx, engine, encode(**{axis: dropped}, **others))
        assert decode(emitted) == {**others, axis: 0}
        emitted, _ = await exchange(ctx, engine, encode(**{axis: passed}, **others))
        assert decode(emitted) == {**others, axis: passed}
        others = {name: -3 for name in AXES if name != axis}
        emitted, _ = await exchange(ctx, engine, encode(**{axis: dropped}, **others))
        assert decode(emitted) == {**others, axis: 0}

    run_engine(bench)


def test_random_locks_and_motion_match_the_reference_model() -> None:
    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, four_axis_entries())
        source = random.Random(0xA715)
        for sequence in range(1, 13):
            locks = source.randrange(256)
            await lock(ctx, engine, locks, sequence=sequence)
            assert ctx.get(engine.physical_axis_locks) == locks
            for _ in range(4):
                motion = {
                    "x": source.randint(-2047, 2047),
                    "y": source.randint(-2047, 2047),
                    "wheel": source.randint(-127, 127),
                    "pan": source.randint(-127, 127),
                }
                emitted, _ = await exchange(ctx, engine, encode(**motion))
                assert decode(emitted) == expect_locked(motion, locks), (hex(locks), motion)

    run_engine(bench)


def test_injected_motion_passes_a_lock_and_keeps_its_residual() -> None:
    """A locked axis behaves as a still device: injection alone, clamped, carried over."""

    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, four_axis_entries())
        await lock(ctx, engine, LOCK_X, sequence=0x41)

        # 5,000 counts through a field that holds 2,047, while the device itself
        # moves 300 a report on the locked axis and 40 on the free one.
        set_relative(ctx, engine, x=5_000, y=10, sequence=0x42)
        emitted, acknowledgements = await exchange(ctx, engine, encode(x=300, y=40))
        ctx.set(engine.relative_valid, 0)
        assert acknowledgements == {"relative"}
        assert decode(emitted) == {"x": 2047, "y": 50, "wheel": 0, "pan": 0}
        assert ctx.get(engine.pending_x) == 5_000 - 2047
        assert ctx.get(engine.pending_y) == 0

        emitted, _ = await exchange(ctx, engine, encode(x=300, y=40))
        assert decode(emitted) == {"x": 2047, "y": 40, "wheel": 0, "pan": 0}
        assert ctx.get(engine.pending_x) == 5_000 - 2 * 2047

        emitted, _ = await exchange(ctx, engine, encode(x=-300, y=40))
        assert decode(emitted) == {"x": 5_000 - 2 * 2047, "y": 40, "wheel": 0, "pan": 0}
        assert ctx.get(engine.pending_x) == 0

        emitted, _ = await exchange(ctx, engine, encode(x=300, y=40))
        assert decode(emitted) == {"x": 0, "y": 40, "wheel": 0, "pan": 0}

    run_engine(bench)


def test_a_new_mask_replaces_the_locks_and_clear_releases_them() -> None:
    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, four_axis_entries())
        moving = encode(x=11, y=-22, wheel=3, pan=-4)
        free = decode(moving)

        await lock(ctx, engine, LOCK_X | LOCK_WHEEL, sequence=0x41)
        emitted, _ = await exchange(ctx, engine, moving)
        assert decode(emitted) == {**free, "x": 0, "wheel": 0}

        # The command carries the full set: Y replaces X and wheel, not adds to them.
        await lock(ctx, engine, LOCK_Y, sequence=0x42)
        emitted, _ = await exchange(ctx, engine, moving)
        assert decode(emitted) == {**free, "y": 0}

        # A CLEAR that does not name the masks leaves them alone ...
        ctx.set(engine.clear_valid, 1)
        ctx.set(engine.clear_flags, INJ_CLEAR_FLAG_MOTION)
        ctx.set(engine.clear_command_sequence, 0x43)
        emitted, acknowledgements = await exchange(ctx, engine, moving)
        ctx.set(engine.clear_valid, 0)
        assert acknowledgements == {"clear"}
        assert decode(emitted) == {**free, "y": 0}
        assert ctx.get(engine.physical_axis_locks) == LOCK_Y

        # ... and one that does releases them on the report it is acked on.
        ctx.set(engine.clear_valid, 1)
        ctx.set(engine.clear_flags, INJ_CLEAR_FLAG_PHYSICAL_MASKS)
        ctx.set(engine.clear_command_sequence, 0x44)
        emitted, acknowledgements = await exchange(ctx, engine, moving)
        ctx.set(engine.clear_valid, 0)
        assert acknowledgements == {"clear"}
        assert emitted == moving
        assert ctx.get(engine.physical_axis_locks) == 0

        emitted, _ = await exchange(ctx, engine, moving)
        assert emitted == moving

    run_engine(bench)


def test_a_button_mask_and_an_axis_lock_travel_in_one_command() -> None:
    entries = [
        map_entry(
            bit_offset=0,
            bit_width=8,
            flags=INJ_MAP_ENTRY_FLAG_BUTTON,
            logical_minimum=0,
            logical_maximum=1,
            report_length=2,
            usage=1,
            entry_index=0,
        ),
        map_entry(
            bit_offset=8,
            bit_width=8,
            flags=RELATIVE | INJ_MAP_ENTRY_FLAG_X,
            logical_minimum=-127,
            logical_maximum=127,
            report_length=2,
            entry_index=1,
        ),
    ]

    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, entries)

        set_mask(ctx, engine, axis_locks=LOCK_X, buttons=0b01, sequence=0x41)
        emitted, acknowledgements = await exchange(ctx, engine, bytes([0b11, 9]))
        ctx.set(engine.mask_valid, 0)
        assert acknowledgements == {"mask"}
        assert emitted == bytes([0b10, 0])
        assert ctx.get(engine.physical_mask) == 0b01
        assert ctx.get(engine.physical_axis_locks) == LOCK_X

        # Dropping the lock keeps the button mask the same command restates.
        set_mask(ctx, engine, axis_locks=0, buttons=0b01, sequence=0x42)
        emitted, _ = await exchange(ctx, engine, bytes([0b11, 9]))
        ctx.set(engine.mask_valid, 0)
        assert emitted == bytes([0b10, 9])

    run_engine(bench)


def test_locks_are_kept_per_layout() -> None:
    def layout(report_id: int, entry_index: int):
        return map_entry(
            bit_offset=8,
            bit_width=8,
            flags=RELATIVE | INJ_MAP_ENTRY_FLAG_X,
            logical_minimum=-127,
            logical_maximum=127,
            report_length=2,
            report_id=report_id,
            entry_index=entry_index,
        )

    async def bench(ctx, harness) -> None:
        engine = harness.engine
        await commit_map(ctx, harness.map_store, [layout(1, 0), layout(2, 1)])
        await lock(ctx, engine, LOCK_X, sequence=0x41, report_id=1)

        for _ in range(2):
            emitted, _ = await exchange(ctx, engine, bytes([1, 50]))
            assert emitted == bytes([1, 0])
            emitted, _ = await exchange(ctx, engine, bytes([2, 50]))
            assert emitted == bytes([2, 50])

    run_engine(bench)


# --- Through the real decode path -------------------------------------------------


async def send_mask(ctx, plane, *, flags: int, buttons: int = 0, sequence: int) -> None:
    payload = PhysicalMaskPayload(
        lease_generation=1,
        map_generation=1,
        command_sequence=sequence,
        target_frame=0,
        interface_number=0,
        endpoint_number=1,
        report_id=0,
        flags=flags,
        button_mask=buttons,
    ).to_bytes()
    await send_rx(ctx, plane, INJ_TYPE_PHYSICAL_MASK, payload, sequence=sequence & 0xFF)


async def send_relative(ctx, plane, *, x: int, sequence: int) -> None:
    payload = RelativePayload(
        lease_generation=1,
        map_generation=1,
        command_sequence=sequence,
        target_frame=0,
        interface_number=0,
        endpoint_number=1,
        report_id=0,
        flags=INJ_RELATIVE_FLAG_X,
        x=x,
        y=0,
        wheel=0,
        pan=0,
        hold_reports=0,
    ).to_bytes()
    await send_rx(ctx, plane, INJ_TYPE_RELATIVE, payload, sequence=sequence & 0xFF)


def run_plane(bench) -> None:
    harness = IntegrationHarness()
    simulation = Simulator(harness)
    simulation.add_clock(1e-6, domain="usb")

    async def wrapped(raw_ctx) -> None:
        plane = harness.plane
        ctx = RelayLog(raw_ctx, plane)
        await initialize(ctx, plane)
        entries = mouse_entries(descriptor_generation=ctx.get(harness.store.descriptor_generation))
        await commit_entries(ctx, harness, entries)
        await bench(ctx, harness)

    simulation.add_testbench(wrapped)
    simulation.run()


def test_physical_mask_flags_are_decoded_from_the_wire_as_axis_locks() -> None:
    async def bench(ctx, harness) -> None:
        plane = harness.plane
        moving = bytes([0b101, 6, 0xF9])  # two buttons down, x = +6, y = -7
        await run_frames(ctx, plane, 2, native=moving)
        assert [report for _, report in ctx.reports] == [moving] * 2
        ctx.reports.clear()

        await send_mask(ctx, plane, flags=LOCK_Y, sequence=0x21)
        await run_frames(ctx, plane, 4, native=moving)
        assert ctx.get(plane.engine.physical_axis_locks) == LOCK_Y
        assert ctx.get(plane.invalid_rx_count) == 0
        # The command is acked on a report synthesised at the start of the
        # frame (no motion at all); the four native ones follow it.
        reports = [report for _, report in ctx.reports]
        assert reports[0] == bytes([0b101, 0, 0])
        assert reports[1:] == [bytes([0b101, 6, 0])] * 4

        # A lock is not a button mask: the buttons were never touched.
        assert ctx.get(plane.engine.physical_mask) == 0

    run_plane(bench)


def test_a_lock_is_acked_on_a_still_device_and_carries_injection_end_to_end() -> None:
    async def bench(ctx, harness) -> None:
        plane = harness.plane
        await send_mask(ctx, plane, flags=LOCK_X, sequence=0x21)
        await run_frames(ctx, plane, 3)
        # Acked through one synthesised report; nothing native was needed.
        assert [report for _, report in ctx.reports] == [bytes(3)]
        assert ctx.get(plane.command_commit_count) == 1
        assert ctx.get(plane.engine.physical_axis_locks) == LOCK_X
        ctx.reports.clear()

        await send_relative(ctx, plane, x=10, sequence=0x22)
        await run_frames(ctx, plane, 3, native=bytes([0, 3, 4]))
        injected = [report for _, report in ctx.reports if report[1] == 10]
        assert len(injected) == 1, ctx.reports
        # Every native report lost its own X and kept its Y.
        natives = [report for _, report in ctx.reports if report[2] == 4]
        assert len(natives) == 3
        assert all(report[1] in (0, 10) for report in natives)
        assert ctx.get(plane.engine.pending_x) == 0

    run_plane(bench)


def test_a_replugged_device_starts_with_nothing_locked() -> None:
    """Detaching the device voids the map, and every lock and mask with it.

    The enumerator clears the descriptor store when the device goes away, which
    is a new descriptor generation. The MCU sees that generation on the next
    export, leaves INJECTING, and its console zeroes its own copy of the locks
    (usb_console.c drives kmcmd_set_link() from that edge), so both ends start
    again from nothing and a lock has to be sent again.
    """

    async def bench(ctx, harness) -> None:
        plane = harness.plane
        moving = bytes([0b01, 6, 0xF9])  # left button down, x = +6, y = -7
        await send_mask(ctx, plane, flags=LOCK_X | LOCK_Y, buttons=0b01, sequence=0x21)
        await run_frames(ctx, plane, 2, native=moving)
        assert ctx.reports[-1][1] == bytes(3)  # button hidden, both axes dropped
        assert ctx.get(plane.engine.physical_axis_locks) == LOCK_X | LOCK_Y
        ctx.reports.clear()

        before = ctx.get(harness.store.descriptor_generation)
        ctx.set(harness.store.clear, 1)
        await ctx.tick("usb")
        ctx.set(harness.store.clear, 0)
        await ctx.tick("usb")
        assert ctx.get(harness.store.descriptor_generation) != before
        assert not ctx.get(plane.map_store.active_valid)

        # No map: the device's reports pass exactly as it sent them.
        await run_frames(ctx, plane, 2, native=moving)
        assert [report for _, report in ctx.reports] == [moving] * 2
        ctx.reports.clear()

        # The MCU's next map, for the new generation, inherits nothing.
        entries = [
            replace(entry, map_generation=2)
            for entry in mouse_entries(
                descriptor_generation=ctx.get(harness.store.descriptor_generation)
            )
        ]
        await commit_entries(ctx, harness, entries, sequence_start=0x30)
        await run_frames(ctx, plane, 3, native=moving)
        assert [report for _, report in ctx.reports] == [moving] * 3
        assert ctx.get(plane.engine.physical_axis_locks) == 0
        assert ctx.get(plane.engine.physical_mask) == 0

    run_plane(bench)


# --- The firmware's own bytes -------------------------------------------------------
#
# Everything above builds its frames with the Python reference. The MCU builds
# them from a packed C struct, so the last seam is closed by compiling the
# firmware's real frame builder, taking the slot it emits and handing exactly
# those bytes to the gateware.

_MASK_FRAME_HARNESS = """
#include <stdio.h>
#include <string.h>

#include "inj_command.h"

int main(void)
{
    inj_physical_mask_payload_t mask;
    memset(&mask, 0, sizeof(mask));
    mask.lease_generation = 1u;
    mask.map_generation = 1u;
    mask.command_sequence = 0x21u;
    mask.interface_number = 0u;
    mask.endpoint_number = 1u;
    mask.report_id = 0u;
    mask.flags = INJ_PHYSICAL_MASK_FLAG_Y_POSITIVE | INJ_PHYSICAL_MASK_FLAG_Y_NEGATIVE;
    mask.button_mask = 0x1u;

    uint8_t slot[INJ_FRAME_SIZE];
    if (inj_build_physical_mask(slot, 0x21u, &mask) != SPI_FRAME_OK) {
        return 1;
    }
    for (size_t i = 0u; i < sizeof(slot); ++i) {
        printf("%02x", slot[i]);
    }
    printf("\\n");
    return 0;
}
"""


@needs_cc
def test_a_mask_frame_built_by_the_firmware_locks_the_axis_in_the_gateware(tmp_path) -> None:
    # The helper's fixture define is unused by this harness; any name will do.
    emitted = _compile_and_run(tmp_path, _MASK_FRAME_HARNESS, "HID_FIXTURE_BOOT_MOUSE")
    frame = unpack_slot(bytes.fromhex(emitted.strip()))
    assert frame.type_ == INJ_TYPE_PHYSICAL_MASK
    assert PhysicalMaskPayload.from_bytes(frame.payload).flags == LOCK_Y

    async def bench(ctx, harness) -> None:
        plane = harness.plane
        await send_rx(ctx, plane, frame.type_, frame.payload, sequence=frame.seq)
        moving = bytes([0b11, 6, 0xF9])  # two buttons down, x = +6, y = -7
        await run_frames(ctx, plane, 3, native=moving)

        assert ctx.get(plane.invalid_rx_count) == 0
        assert ctx.get(plane.engine.physical_axis_locks) == LOCK_Y
        assert ctx.get(plane.engine.physical_mask) == 0x1
        natives = [report for _, report in ctx.reports if report[1] == 6]
        # Left button hidden, Y dropped, X and the right button untouched.
        assert natives == [bytes([0b10, 6, 0])] * 3

    run_plane(bench)
