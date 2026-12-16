# SPDX-License-Identifier: Apache-2.0
"""CAN transmitter firmware, checked on the CAN_TX pin by the decoder in pinmon/can.py.

test_can_decoder_*  decoder self-tests on generated waveforms (the chip is not used)
test_can_control_*  prove that the capture, the decoder and the frame contents are right,
                    so a failing F1 test points at the firmware
test_F1_*           regression tests for defect F1, one test per symptom. Each has one
                    `assert`, for its own symptom. Anything else that goes wrong raises
                    CheckError.
test_can_tx_*       the rest of the firmware's interface: payload length, stuffing corner
                    cases, bit rate, FIFO timing and the pin before the first frame
"""

import itertools
import random
import re

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

from pinmon import can
from test import (CSR_MAP, FW_DIR, GADDR_FIFO_STAT, assemble, load_fw, pack_crc_cfg,
                  pack_pin_cfg, reset_dut)

CLK_NS = 16.666             # reset_dut() runs the clock at this period
CAN_TX = 1                  # uo_out bit driven by VOUT[8]
BIT_CLOCKS = 120            # can_tx.asm as shipped: 500 kbit/s at 60 MHz
FIFO_DEPTH = 4

# Remote frames with DLC 8 have a header without five equal bits, so stuffing can be
# placed exactly where a test needs it. (identifier, data, rtr, dlc)
NO_STUFFING = (0x0A6, b"", 1, 8)       # no five equal bits anywhere
STUFF_IN_CRC = (0x085, b"", 1, 8)      # six equal bits, all inside the CRC sequence
STUFF_BIT_COUNTS = (0x07E, b"", 1, 8)  # 00000 [1] 111111: the stuff bit starts the next run


class CheckError(RuntimeError):
    """The test could not reach its own question. Never an expected failure."""


def require(condition, message):
    if not condition:
        raise CheckError(message)


def report(result):
    return "\n".join(str(v) for v in result.violations) or "no violations"


def longest_run(bits):
    best = run = 1
    for a, b in zip(bits, bits[1:]):
        run = run + 1 if a == b else 1
        best = max(best, run)
    return best


# ---------------------------------------------------------------------------
# Pins and firmware interface
# ---------------------------------------------------------------------------

async def setup_core(host, program, out_base=8, oe_mask=0):
    """Load and configure core 0 without starting it."""
    await host.write_imem(0, 0, program)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=out_base))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << out_base)
    await host.write_csr(0, CSR_MAP["OE_MASK"], oe_mask)
    await host.write_csr(0, CSR_MAP["CRC_POLY"], 0x4599)
    await host.write_csr(0, CSR_MAP["CRC_INIT"], 0)
    await host.write_csr(0, CSR_MAP["CRC_XOR"], 0)
    await host.write_csr(0, CSR_MAP["CRC_CFG"],
                         pack_crc_cfg(lsb_first=0, width=15, stuff_lim=5, stuff_mode=1))


def can_tx_level(dut):
    return (int(dut.uo_out.value) >> CAN_TX) & 1


async def record(dut, samples, quiet, limit, level=can_tx_level):
    """Append one pin level per clock until the bus was recessive for `quiet` clocks after
    the last frame."""
    recessive = 0
    started = False
    while len(samples) < limit and not (started and recessive >= quiet):
        await RisingEdge(dut.clk)
        samples.append(level(dut))
        started = started or (not samples[-1] and 1 in samples[-2:-1])
        recessive = recessive + 1 if samples[-1] else 0


async def push_frames(host, word_groups):
    """Push one group of words per frame, each only when it fits: the FIFO drops the excess."""
    for words in word_groups:
        require(len(words) <= FIFO_DEPTH, f"a frame of {len(words)} words does not fit the FIFO")
        while True:
            full, _, level = fifo_level((await host.read_bus(GADDR_FIFO_STAT, 1))[0])
            if (FIFO_DEPTH if full else level) + len(words) <= FIFO_DEPTH:
                break
        await host.push_tx_fifo(0, words)


def fifo_level(status):
    """(full, empty, level modulo 4) of core 0's TX FIFO."""
    return (status >> 7) & 1, (status >> 6) & 1, (status >> 4) & 3


async def capture_can_tx(dut, program, word_groups, idle=6000, quiet=8000, limit=120_000):
    """Run `program` on core 0 and record CAN_TX on every clock. At 125 kbit/s (480 clocks
    per bit), `idle` is longer than the 11 recessive bits needed before the first frame, and
    `quiet` is longer than the 13 that follow the last one."""
    host = await reset_dut(dut)
    await setup_core(host, program)
    await host.set_run(0x01)
    await ClockCycles(dut.clk, 30)

    samples = []
    task = cocotb.start_soon(record(dut, samples, quiet, limit))
    if word_groups:
        await ClockCycles(dut.clk, idle)
        await push_frames(host, word_groups)
    await task
    return samples


def fifo_words(frame):
    """can_tx.asm takes the first 32 unstuffed SOF..data bits, left-aligned, then the number
    of these bits, then the remaining bits."""
    bits = can.frame_bits(*frame)[:-can.CRC_BITS]
    words = [int("".join(map(str, bits[i:i + 32])).ljust(32, "0"), 2)
             for i in range(0, len(bits), 32)]
    return [words[0], len(bits)] + words[1:]


def content(frame):
    return (frame.can_id, frame.data, frame.rtr, frame.dlc)


async def send(dut, *frames):
    """Send frames back to back through the firmware and decode the pin."""
    words = [fifo_words(f) for f in frames]
    return judge_capture(dut, await capture_can_tx(dut, load_fw("can_tx.asm"), words))


def judge_capture(dut, samples):
    result = can.decode(samples, CLK_NS)
    for f in result.frames:
        dut._log.info(f"CAN_TX id=0x{f.can_id or 0:03X} dlc={f.dlc} data={f.data} "
                      f"crc={f.crc} stuff_bits={f.stuff_bits}")
    if result.bit_rate:
        dut._log.info(f"CAN_TX measured bit rate {result.bit_rate / 1e6:.3f} Mbit/s")
        if result.bit_rate > can.MAX_BIT_RATE * (1 + can.MAX_CLOCK_TOLERANCE):
            dut._log.warning("CAN_TX is faster than the 1 Mbit/s limit of classical CAN")
    dut._log.info("CAN_TX violations:\n" + report(result))
    return result


# ---------------------------------------------------------------------------
# Decoder self-tests
# ---------------------------------------------------------------------------

BIT, STEP = 1000.0, 50.0     # 1 Mbit/s, 20 samples per bit


def judge(bits, bit_ns=BIT, nominal=BIT, idle_bits=20):
    return can.decode(can.waveform(bits, bit_ns, STEP, idle_bits), STEP, nominal)


def codes(result):
    return [v.code for v in result.violations]


@cocotb.test()
async def test_can_decoder_reference_vectors(dut):
    """CRC-15/CAN has the published check value 0x059E for the ASCII digits 1 to 9."""
    digits = [int(c) for byte in b"123456789" for c in f"{byte:08b}"]
    assert can.crc15(digits) == 0x059E
    # Stuffing written out by hand: the stuff bit is the first bit of the next run.
    assert can.stuff([0, 0, 0, 0, 0, 1, 1, 1, 1, 0]) == [0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0]
    assert can.stuff([1, 1, 1, 1, 1]) == [1, 1, 1, 1, 1, 0]


@cocotb.test()
async def test_can_decoder_accepts_valid_frames(dut):
    rng = random.Random(1)
    ends_with_stuff_bit = 0
    for n in range(400):
        data = bytes(rng.choice((0x00, 0xFF, rng.getrandbits(8))) for _ in range(rng.randint(0, 8)))
        can_id = rng.choice((0x000, 0x7FF, rng.getrandbits(11)))
        ack = bool(n & 1)
        ends_with_stuff_bit += longest_run(can.stuff(can.frame_bits(can_id, data))[-6:-1]) == 5
        # Half of the frames use the estimated bit time, as the firmware tests do.
        result = judge(can.wire_bits(can_id, data, ack=ack), nominal=BIT if n & 2 else None)
        assert not result.violations, f"0x{can_id:03X} {data.hex()}: {report(result)}"
        assert [content(f) for f in result.frames] == [(can_id, data, 0, len(data))]
        assert result.frames[0].acked == ack
        assert abs(result.bit_ns - BIT) < 1e-6
    assert ends_with_stuff_bit, "no frame covered a stuff bit after the last CRC bit"


@cocotb.test()
async def test_can_decoder_accepts_remote_back_to_back_and_clock_offset(dut):
    two = can.wire_bits(0x123, rtr=1, dlc=8) + can.wire_bits(0x2AA, b"\xA5")
    result = judge(two)
    assert not result.violations, report(result)
    assert [content(f) for f in result.frames] == [(0x123, b"", 1, 8), (0x2AA, b"\xA5", 0, 1)]
    for rate in (125e3, 500e3, 1e6):
        result = can.decode(can.waveform(can.wire_bits(0x2AA, b"\xA5"), 1e9 / rate, 10), 10)
        assert not result.violations, report(result)
        assert abs(result.bit_rate / rate - 1) < 1e-3
    for offset in (-0.015, 0.015):
        wave = can.waveform(can.wire_bits(0x2AA, b"\xA5"), BIT * (1 + offset), 1)
        assert not can.decode(wave, 1, BIT).violations


@cocotb.test()
async def test_can_decoder_rejects_stuffing_errors(dut):
    plain = can.frame_bits(*STUFF_IN_CRC)
    tail = [1] * 13

    # CRC sequence sent without stuffing
    result = judge(plain + tail)
    assert codes(result)[0] == "stuff" and result.violations[0].field == "CRC sequence", report(result)

    # Stuff bit not counted as the first bit of the next run
    wrong, run = [], []
    for b in can.frame_bits(*STUFF_BIT_COUNTS):
        wrong.append(b)
        run = run + [b] if run and run[-1] == b else [b]
        if len(run) == 5:
            wrong.append(1 - b)
            run = []
    result = judge(wrong + tail)
    assert codes(result)[0] == "stuff" and result.violations[0].field == "identifier", report(result)

    # The stuff bit that follows the last CRC bit is missing. Use a CRC that ends in five
    # ones: after five zeros the missing bit is recessive and merges with the idle bus.
    can_id = next(i for i in range(2048) if can.stuff(can.frame_bits(i))[-6:] == [1] * 5 + [0])
    good = can.stuff(can.frame_bits(can_id))
    assert not judge(good + tail).violations
    result = judge(good[:-1] + tail)
    assert [(v.code, v.field) for v in result.violations] == [("stuff", "CRC sequence")], report(result)


@cocotb.test()
async def test_can_decoder_rejects_every_flipped_bit(dut):
    """A single wrong bit anywhere from SOF to the end of frame must be noticed. The ACK
    slot is skipped, since both levels are legal there."""
    for frame in (NO_STUFFING, (0x2AA, b"\xA5", 0, 1), (0x000, b"\x00\xFF", 0, 2)):
        good = can.wire_bits(*frame)
        ack_slot = len(good) - 12
        for i in range(len(good)):
            if i == ack_slot:
                continue
            bad = list(good)
            bad[i] ^= 1
            result = judge(bad)
            ok = not result.violations and [content(f) for f in result.frames] == [frame]
            assert not ok, f"bit {i} flipped in {frame} was accepted"


@cocotb.test()
async def test_can_decoder_rejects_crc_form_and_reserved_errors(dut):
    bits = can.frame_bits(*NO_STUFFING)
    tail = [1] * 13
    assert longest_run(bits) < 5 and not judge(bits + tail).violations

    # A wrong but correctly stuffed CRC
    wrong = can.stuff(bits[:-1] + [1 - bits[-1]])
    assert codes(judge(wrong + tail)) == ["crc"]

    for index, where in ((0, "CRC delimiter"), (2, "ACK delimiter"), (3, "end of frame bit 1 of 7"),
                         (9, "end of frame bit 7 of 7"), (12, "intermission bit 3 of 3")):
        bad = list(tail)
        bad[index] = 0
        first = judge(bits + bad).frames[0].violations
        assert [(v.code, v.field) for v in first] == [("form", where)], (where, first)

    # A second frame that starts after only 4 recessive bit times
    result = judge(bits + [1] * 4 + bits + tail)
    assert len(result.frames) == 2 and codes(result) == ["form"], report(result)

    def rebuilt(position):
        header = bits[:can.HEADER_BITS]
        header[position] = 1
        return can.stuff(header + [int(c) for c in f"{can.crc15(header):015b}"]) + tail

    assert codes(judge(rebuilt(14))) == ["reserved"]
    assert "unsupported" in codes(judge(rebuilt(13)))


@cocotb.test()
async def test_can_decoder_rejects_timing_errors(dut):
    bits = can.wire_bits(0x2AA, b"\xA5")
    n = len(can.stuff(can.frame_bits(0x2AA, b"\xA5")))
    # One bit 5 % short, and the whole CRC sequence 5 % short
    for short in (range(6, 7), range(n - 15, n)):
        widths = [BIT * (0.95 if i in short else 1.0) for i in range(len(bits))]
        for nominal in (BIT, None):
            assert codes(judge(bits, widths, nominal)) == ["timing"]
    # Uniform, but 3 % away from the configured rate
    assert "timing" in codes(judge(bits, BIT * 1.03))
    # A glitch much shorter than a bit
    wave = can.waveform(bits, BIT, STEP)
    wave[30 * 20 + 10] ^= 1
    assert can.decode(wave, STEP, BIT).violations


@cocotb.test()
async def test_can_decoder_rejects_incomplete_captures(dut):
    bits = can.wire_bits(0x2AA, b"\xA5")
    wave = can.waveform(bits, BIT, STEP, idle_bits=20)
    for keep in (25, 45, 60):
        assert "truncated" in codes(can.decode(wave[:keep * 20], STEP, BIT)), keep
    assert "idle" in codes(judge(bits, idle_bits=5))
    assert can.decode([1] * 1000, STEP).frames == []
    assert can.decode([0] * 1000, STEP).frames == []


# ---------------------------------------------------------------------------
# Controls
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_can_control_ideal_frames_from_the_chip(dut):
    """The chip plays reference bits at 1 Mbit/s from a program written for this test.
    The same capture path and decoder must find nothing wrong, including the frame spacing."""
    frames = (STUFF_IN_CRC, STUFF_BIT_COUNTS)
    bits = [b for f in frames for b in can.wire_bits(*f)]
    source = ["out_pin 0, 1 [31]"] * 60
    for b in bits:
        source += [f"out_pin 0, {b} [31]", "nop [27]"]      # 32 + 28 = 60 clocks
    source.append("halt")
    result = can.decode(await capture_can_tx(dut, assemble("\n".join(source)), None), CLK_NS)
    assert not result.violations, report(result)
    assert [content(f) for f in result.frames] == list(frames)
    assert abs(result.bit_rate - 1e6) < 100


@cocotb.test()
async def test_can_control_frame_contents(dut):
    """The firmware's frame contents are right when no defect is in the way: no stuffing
    needed, and stuffing needed only in the header."""
    for frame in (NO_STUFFING, (0x2AA, b"\xA5", 0, 1), (0x000, b"\x00", 0, 1)):
        result = await send(dut, frame)
        assert [content(f) for f in result.frames] == [frame], report(result)
        assert not result.having("stuff", "crc", "form", "reserved", "idle", "truncated"), report(result)
        assert result.frames[0].acked is False, "a transmitter must leave the ACK slot recessive"


# ---------------------------------------------------------------------------
# Defect F1
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_F1_can_crc_sequence_is_stuffed(dut):
    bits = can.frame_bits(*STUFF_IN_CRC)
    require(longest_run(bits[:-can.CRC_BITS + 4]) < 5 and longest_run(bits) > 5, "wrong test frame")
    result = await send(dut, STUFF_IN_CRC)
    errors = result.having("stuff")
    assert not errors, f"F1: CRC sequence is not bit-stuffed: {errors[0]}"
    require([content(f) for f in result.frames] == [STUFF_IN_CRC] and not result.having("crc"),
            report(result))


@cocotb.test()
async def test_F1_can_stuff_bit_counts_towards_next_run(dut):
    bits = can.frame_bits(*STUFF_BIT_COUNTS)
    require(bits[:11] == [0] * 5 + [1] * 6 and longest_run(bits[11:]) < 5, "wrong test frame")
    result = await send(dut, STUFF_BIT_COUNTS)
    errors = result.having("stuff")
    assert not errors, f"F1: stuff bit is not counted in the next run: {errors[0]}"
    require([content(f) for f in result.frames] == [STUFF_BIT_COUNTS] and not result.having("crc"),
            report(result))


@cocotb.test()
async def test_F1_can_bit_time_is_uniform(dut):
    result = await send(dut, NO_STUFFING)
    require([content(f) for f in result.frames] == [NO_STUFFING] and not result.having("crc", "stuff"),
            report(result))
    errors = result.having("timing")
    assert not errors, f"F1: uneven bit times: {errors[0]}"


@cocotb.test()
async def test_F1_can_end_of_frame_is_complete(dut):
    """CRC delimiter, ACK slot, ACK delimiter, 7 end-of-frame and 3 intermission bits must
    pass before the next frame. Only visible when a second frame is already waiting."""
    result = await send(dut, NO_STUFFING, NO_STUFFING)
    require([content(f) for f in result.frames] == [NO_STUFFING] * 2 and not result.having("crc", "stuff"),
            report(result))
    errors = result.having("form")
    assert not errors, f"F1: end of frame is too short: {errors[0]}"


# ---------------------------------------------------------------------------
# The rest of the firmware's interface
# ---------------------------------------------------------------------------

def can_tx_source(hold=None):
    """can_tx.asm, optionally with another value for its bit time constant."""
    source = (FW_DIR / "can_tx.asm").read_text()
    if hold is not None:
        require(source.count("\n.equ HOLD, ") == 1, "HOLD is not defined exactly once")
        source = re.sub(r"\n\.equ HOLD, \d+", f"\n.equ HOLD, {hold}", source)
    return source


def runs_of(samples):
    """[(level, clocks)]"""
    return [(level, len(list(group))) for level, group in itertools.groupby(samples)]


def uneven_runs(samples, bit_clocks):
    """Runs inside frames that are not a whole number of bits, to the clock. The decoder
    accepts 1.58 %, which hides an error of one clock."""
    return [(level, n) for level, n in runs_of(samples)[1:-1]
            if n < can.IDLE_BITS * bit_clocks and n % bit_clocks]


def check_frames(dut, samples, frames, bit_clocks=BIT_CLOCKS):
    """Every frame arrived, nothing is wrong with any of them, every bit is exact."""
    result = judge_capture(dut, samples)
    assert [content(f) for f in result.frames] == list(frames), report(result)
    assert not result.violations, report(result)
    uneven = uneven_runs(samples, bit_clocks)
    assert not uneven, f"not a multiple of {bit_clocks} clocks: {uneven[:8]}"
    assert abs(result.bit_ns / (bit_clocks * CLK_NS) - 1) < 1e-6
    assert result.bit_rate < can.MAX_BIT_RATE * 1.001
    return result


def stuffed_after(bits):
    """Indices of the unstuffed bits that are followed by a stuff bit."""
    out, last, same = [], None, 0
    for i, b in enumerate(bits):
        same = same + 1 if b == last else 1
        last = b
        if same == can.STUFF_RUN:
            out.append(i)
            last, same = 1 - b, 1
    return out


@cocotb.test()
async def test_can_tx_0_to_8_data_bytes(dut):
    """Every data length, sent back to back while the host refills the FIFO."""
    rng = random.Random(8)
    frames = [(rng.getrandbits(11), rng.randbytes(n), 0, n) for n in range(9)]
    samples = await capture_can_tx(dut, load_fw("can_tx.asm"), [fifo_words(f) for f in frames],
                                   limit=200_000)
    check_frames(dut, samples, frames)
    gaps = [n for level, n in runs_of(samples)[1:-1] if level and n >= can.IDLE_BITS * BIT_CLOCKS]
    assert len(gaps) == len(frames) - 1


@cocotb.test()
async def test_can_tx_stuffing_corner_cases(dut):
    """A stuff bit at every place where the firmware changes state, for both levels."""
    crc = -can.CRC_BITS
    cases = (   # identifier, data, level before the stuff bit, range of its unstuffed index
        (0x501, "0000ff42", 0, (31, 32)),               # last bit of a FIFO word
        (0x3C8, "98ffff", 1, (31, 32)),
        (0x3CF, "65003b2663030028", 0, (63, 64)),
        (0x109, "ffffffffffffff00", 1, (63, 64)),
        (0x5E7, "0000f4", 0, (32, 35)),                 # run that spans two FIFO words
        (0x5BF, "ffff0000", 1, (32, 35)),
        (0x3E6, "a0", 0, (crc - 1, crc)),               # last data bit
        (0x73C, "921a00a2ff007bff", 1, (crc - 1, crc)),
        (0x501, "0000ff42", 0, (crc, crc + 4)),         # run that spans data and CRC
        (0x284, "ff9d000fffffff9b", 1, (crc, crc + 4)),
        (0x764, "ff00ff002b000086", 0, (-1, 0)),        # last CRC bit
        (0x0BF, "0e0097", 1, (-1, 0)),
    )
    frames = []
    for can_id, text, level, (first, end) in cases:
        data = bytes.fromhex(text)
        bits = can.frame_bits(can_id, data)
        if first < 0:
            first, end = first + len(bits), end + len(bits)
        require(any(first <= i < end and bits[i] == level for i in stuffed_after(bits)),
                f"0x{can_id:03X} {text} has no stuff bit after {level} at {first}..{end - 1}")
        frames.append((can_id, data, 0, len(data)))
    # A stuff bit and the four bits after it are equal, so they need a stuff bit of their own:
    # level before the first stuff bit, in the data field or in the CRC sequence
    for can_id, text, level, field in ((0x168, "0e41f9", 0, "data"), (0x59C, "7c0c", 1, "data"),
                                       (0x10B, "fb", 0, "crc"), (0x33A, "e625", 1, "crc")):
        data = bytes.fromhex(text)
        bits = can.frame_bits(can_id, data)
        after = stuffed_after(bits)
        crc_start = len(bits) - can.CRC_BITS
        first, end = (crc_start, len(bits)) if field == "crc" else (can.HEADER_BITS, crc_start)
        require(any(first <= i and i + 4 < end and i + 4 in after and bits[i] == level
                    for i in after), f"0x{can_id:03X} {text} has no chained stuff bits")
        frames.append((can_id, data, 0, len(data)))
    # The most stuff bits possible, and remote frames
    frames += [(0x000, bytes(8), 0, 8), (0x7FF, b"\xFF" * 8, 0, 8), (0x000, b"", 1, 0),
               (0x7FF, b"", 1, 8)]
    samples = await capture_can_tx(dut, load_fw("can_tx.asm"), [fifo_words(f) for f in frames],
                                   limit=400_000)
    check_frames(dut, samples, frames)


@cocotb.test()
async def test_can_tx_bit_rates(dut):
    """The values listed in can_tx.asm for its one bit time constant."""
    frame = (0x2AA, b"\x00\xFF\xA5", 0, 3)
    for hold, bit_clocks in ((23, 60), (53, 120), (113, 240), (233, 480)):
        program = assemble(can_tx_source(hold))
        # The gap between frames can be 18 bits long: up to 5 equal CRC bits and the 13 after them.
        samples = await capture_can_tx(dut, program, [fifo_words(frame)] * 2, quiet=20 * 480)
        check_frames(dut, samples, [frame] * 2, bit_clocks)
    assert assemble(can_tx_source(53)) == load_fw("can_tx.asm"), "BIT_CLOCKS is out of date"


@cocotb.test()
async def test_can_tx_waits_for_the_whole_frame(dut):
    """A slow host must not stretch a bit: the frame starts after its last word."""
    frame = (0x2AA, bytes(range(8)), 0, 8)
    words = fifo_words(frame)
    require(len(words) == 4, "wrong test frame")
    host = await reset_dut(dut)
    await setup_core(host, load_fw("can_tx.asm"))
    await host.set_run(0x01)
    await ClockCycles(dut.clk, 30)
    samples = []
    task = cocotb.start_soon(record(dut, samples, 8000, 120_000))
    await ClockCycles(dut.clk, 2000)
    for group in (words[:1], words[1:2], words[2:3]):
        await host.push_tx_fifo(0, group)
        await ClockCycles(dut.clk, 3000)
        assert 0 not in samples, "frame started before all of its words had arrived"
    await host.push_tx_fifo(0, words[3:])
    await task
    check_frames(dut, samples, [frame])


@cocotb.test()
async def test_can_tx_frame_queued_before_start(dut):
    """The pin turns recessive within a few clocks of the start, and a frame that is already
    waiting still leaves the bus recessive for 11 bit times."""
    frame = (0x123, b"\x42", 0, 1)
    host = await reset_dut(dut)
    await setup_core(host, load_fw("can_tx.asm"))
    await push_frames(host, [fifo_words(frame)])
    samples = []
    task = cocotb.start_soon(record(dut, samples, 8000, 120_000))
    await ClockCycles(dut.clk, 10)
    require(1 not in samples, "the core is already running")
    await host.set_run(0x01)        # returns 11 clocks after the last bit of the command
    require(samples[-1] == 1, "CAN_TX is still dominant after the start command")
    await task
    idle = runs_of(samples)[1][1]
    dut._log.info(f"CAN_TX recessive for {idle} clocks before the first SOF")
    assert idle >= can.IDLE_BITS * BIT_CLOCKS
    check_frames(dut, samples, [frame])


@cocotb.test()
async def test_can_tx_on_uio_pin_is_never_dominant_before_the_first_frame(dut):
    """On a uio pin with a pull-up, TXD is recessive from reset to the first SOF."""
    pin, frame = 4, (0x2AA, b"\xA5", 0, 1)

    def txd(dut):
        driven = (int(dut.uio_oe.value) >> pin) & 1
        return (int(dut.uio_out.value) >> pin) & 1 if driven else 1

    host = await reset_dut(dut)
    samples = []
    task = cocotb.start_soon(record(dut, samples, 8000, 120_000, txd))
    await setup_core(host, load_fw("can_tx.asm"), out_base=pin, oe_mask=1 << pin)
    await host.set_run(0x01)
    await ClockCycles(dut.clk, 6000)
    assert 0 not in samples, "TXD was dominant before the first frame"
    assert (int(dut.uio_oe.value) >> pin) & 1, "the firmware does not drive the uio pin"
    await push_frames(host, [fifo_words(frame)])
    await task
    check_frames(dut, samples, [frame])
