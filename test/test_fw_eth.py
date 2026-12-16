# SPDX-License-Identifier: Apache-2.0
"""10BASE-T transmitter firmware, checked on the TX+/TX- pins by the decoder in pinmon/eth.py.

test_eth_decoder_*  decoder self-tests on generated waveforms (the chip is not used)
test_eth_control_*  must pass: they prove that the capture, the decoder and the frame
                    contents are right, so a failing F2 test points at the firmware
test_F2_*           regression test for defect F2, a gap in the middle of the preamble
test_eth_*          further requirements on the firmware

test_eth_receiver_jitter_5ns requires frames with +/-5 ns of edge jitter to be received.
test_eth_receiver_tolerance also measures how much more jitter the receiver takes. The result
is only logged. Set RX_SEEDS to the number of frames per point, e.g. RX_SEEDS=40.
"""

import os
import random
import zlib

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon import eth
from test import CSR_MAP, assemble, load_fw, pack_crc_cfg, pack_pin_cfg, reset_dut

CLK_NS = 16.666             # reset_dut() runs the clock at this period
TX_P, TX_M = 1, 2           # uo_out bits driven by VOUT[8] and VOUT[9]

# Shortest legal frame: addresses, type and 46 data octets, then 4 octets of FCS
FRAME = (bytes.fromhex("ffffffffffff" "020000000001" "88b5")
         + random.Random(802).randbytes(46))


class CheckError(RuntimeError):
    """The test could not reach its own question."""


def require(condition, message):
    if not condition:
        raise CheckError(message)


def report(result):
    return "\n".join(str(v) for v in result.violations) or "no violations"


# ---------------------------------------------------------------------------
# Pins and firmware interface
# ---------------------------------------------------------------------------

# Core 1 moves words from shared SRAM to core 0's TX FIFO, because the host SPI is slower
# than the line. It waits for room (FIFO_STAT bit 7: core 0 TX FIFO full) before each word.
FEEDER = """
    movi r3, 0
    movi r2, {count}
next:
    ldw_post r0, r3
wait:
    mov32 r1, 0x208
    ldw r1, r1, 0
    bit_test r1, 7
    jnz wait
    mov32 r1, 0x200
    stw r0, r1, 0
    djnz r2, next
    halt
"""

# Plays {last} + 1 bits from the FIFO as Manchester code, then the idle signal.
PLAYER = """
    out_diff_set 0
    mov32 r2, {last}
    pull r0
    loop_r2 last
    shout_lsb_diff_auto r0, 0, inv [2]
last:
    out_last_diff 0 [2]
    shout_lsb_diff r0, 0, inv [2]
    out_last_diff 0 [2]
    out_diff_set 1 [15]
    out_diff_set 0
    halt
"""


def words(octets):
    require(len(octets) % 4 == 0, "the FIFO interface takes whole 32-bit words")
    return [int.from_bytes(octets[i:i + 4], "little") for i in range(0, len(octets), 4)]


async def capture_eth_tx(dut, program, fifo_words, quiet=600, limit=20_000):
    """Run `program` on core 0, feed it, and record (TX+, TX-) on every clock until the line
    has been idle for `quiet` clocks (more than one interframe gap)."""
    host = await reset_dut(dut)
    await host.write_imem(0, 0, program)
    await host.write_imem(1, 0, assemble(FEEDER.format(count=len(fifo_words))))
    await host.write_bus(0x000, fifo_words)
    await host.write_csr(0, CSR_MAP["CRC_POLY"], 0xEDB88320)
    await host.write_csr(0, CSR_MAP["CRC_INIT"], 0xFFFFFFFF)
    await host.write_csr(0, CSR_MAP["CRC_XOR"], 0xFFFFFFFF)
    await host.write_csr(0, CSR_MAP["CRC_CFG"], pack_crc_cfg(lsb_first=1, width=32))
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 3 << 8)

    samples = []

    async def record():
        idle = 0
        started = False
        while len(samples) < limit and not (started and idle >= quiet):
            await RisingEdge(dut.clk)
            uo = int(dut.uo_out.value)
            pins = ((uo >> TX_P) & 1, (uo >> TX_M) & 1)
            samples.append(pins)
            started = started or pins != (0, 0)
            idle = idle + 1 if pins == (0, 0) else 0

    task = cocotb.start_soon(record())
    # Core 1 first, so that the FIFO is full before the player starts.
    await host.set_run(0x02)
    await host.set_run(0x03)
    await task
    return samples


def idle_runs(samples):
    """[(first, end)] sample numbers of every stretch with both pins low."""
    edges = [0] + [i for i in range(1, len(samples)) if samples[i] != samples[i - 1]] + [len(samples)]
    return [(a, b) for a, b in zip(edges, edges[1:]) if samples[a] == (0, 0)]


async def send(dut, octets):
    """Send one frame through the firmware and decode the pins."""
    fifo = [len(octets) // 4] + words(octets)
    result = eth.decode(await capture_eth_tx(dut, load_fw("eth10b_tx.asm"), fifo), CLK_NS)
    for f in result.frames:
        dut._log.info(f"TX frame: {f.preamble_bits} preamble bits, "
                      f"{len(f.octets or b'')} octets + FCS {f.fcs}, "
                      f"mean bit {f.mean_bit_ns} ns, idle high {f.idle_high_ns} ns")
    dut._log.info("TX violations:\n" + report(result))
    return result


# ---------------------------------------------------------------------------
# Decoder self-tests
# ---------------------------------------------------------------------------

STEP = 5.0                  # 20 samples per bit


def judge(parts, **kwargs):
    return eth.decode(eth.waveform(parts, STEP, **kwargs), STEP)


def codes(result):
    return [v.code for v in result.violations]


@cocotb.test()
async def test_eth_decoder_reference_vectors(dut):
    assert eth.crc32(b"123456789") == 0xCBF43926      # published CRC-32 check value
    assert eth.crc32(FRAME) == zlib.crc32(FRAME)
    # 1 is low then high, 0 is high then low; least significant bit first
    assert eth.segments([1, 0])[:4] == [(-1, 50.0), (1, 50.0), (1, 50.0), (-1, 50.0)]
    bits = eth.frame_bits(b"\x01" + FRAME)
    assert bits[:8] == [1, 0] * 4 and bits[56:64] == [1, 0, 1, 0, 1, 0, 1, 1]
    assert bits[64:72] == [1, 0, 0, 0, 0, 0, 0, 0]


@cocotb.test()
async def test_eth_decoder_accepts_valid_frames(dut):
    rng = random.Random(3)
    last_bits = set()
    for n in range(60):
        octets = rng.randbytes(1514 if n == 0 else rng.randint(60, 200))
        bits = eth.frame_bits(octets)
        last_bits.add(bits[-1])
        result = judge(eth.segments(bits))
        assert not result.violations, report(result)
        assert [f.octets for f in result.frames] == [octets]
        assert result.frames[0].fcs == zlib.crc32(octets)
        # Edges within the jitter limit, sampled by an unrelated 1 ns clock
        wave = eth.waveform(eth.segments(bits), 1.0, jitter=lambda: rng.uniform(-5, 5))
        result = eth.decode(wave, 1.0, resolution_ns=1.0)
        assert not result.violations, report(result)
    assert last_bits == {0, 1}, "both ways of entering idle must be covered"
    # Two frames, 9.6 us apart
    one = eth.segments(eth.frame_bits(FRAME))
    result = judge(one + [(0, 9600.0)] + one)
    assert not result.violations and [f.octets for f in result.frames] == [FRAME, FRAME]


@cocotb.test()
async def test_eth_decoder_rejects_timing_errors(dut):
    good = eth.segments(eth.frame_bits(FRAME))
    assert not judge(good).violations

    # One half-bit stretched by 15 ns, in the preamble and in the data
    for index in (40, 400):
        bad = list(good)
        bad[index] = (bad[index][0], bad[index][1] + 15)
        assert set(codes(judge(bad))) == {"interval"}

    # The line holds still for one extra bit time in the middle of the preamble
    bad = list(good)
    bad[63] = (bad[63][0], bad[63][1] + 100)
    result = judge(bad)
    assert codes(result) == ["interval"], report(result)
    assert result.violations[0].field == "preamble bit 32" and "200.0 ns" in result.violations[0].text

    # Whole frame 0.1 % slow
    wave = eth.waveform([(v, ns * 1.001) for v, ns in good], 1.0)
    assert "rate" in codes(eth.decode(wave, 1.0, resolution_ns=1.0))


@cocotb.test()
async def test_eth_decoder_rejects_coding_errors(dut):
    good = eth.segments(eth.frame_bits(FRAME))
    # A data bit without an edge in its middle, of either level
    for level in (-1, 1):
        bad = list(good)
        bad[300] = (level, 50.0)
        bad[301] = (level, 50.0)
        assert {"interval", "code"} & set(codes(judge(bad))), level
    # Inverted pair: ones and zeros swap
    assert "preamble" in codes(judge([(-v, ns) for v, ns in good]))
    # TX- follows TX+ instead of its complement for a few samples
    wave = eth.waveform(good, STEP)
    at = next(i for i in range(800, len(wave)) if wave[i] == (1, 0))
    wave[at] = (1, 1)
    assert "pair" in codes(eth.decode(wave, STEP))


@cocotb.test()
async def test_eth_decoder_rejects_framing_errors(dut):
    def verdict(bits, idle_high_ns=300.0):
        return codes(judge(eth.segments(bits, idle_high_ns)))

    bits = eth.frame_bits(FRAME)
    assert verdict(bits) == []
    for i in (64, 200, 64 + 60 * 8, len(bits) - 1):
        flipped = list(bits)
        flipped[i] ^= 1
        assert verdict(flipped) == ["fcs"], i
    assert verdict(eth.frame_bits(FRAME, fcs=zlib.crc32(FRAME) ^ 0xFFFFFFFF)) == ["fcs"]
    assert verdict(eth.frame_bits(FRAME, preamble_bits=48)) == ["preamble"]
    assert verdict([1, 0] * 32) == ["preamble"]
    assert verdict(eth.frame_bits(FRAME[:-1])) == ["length"]
    assert verdict(eth.frame_bits(FRAME + bytes(1455))) == ["length"]
    assert "align" in verdict(bits + [0, 1, 0])
    assert verdict(bits, idle_high_ns=200.0) == ["idle"]

    good = eth.segments(bits)
    without_idle = good[:-1] + ([(-1, 50.0)] if bits[-1] else [])
    assert "idle" in codes(judge(without_idle))
    assert codes(judge(good + [(0, 5000.0)] + good)) == ["gap"]
    wave = eth.waveform(good, STEP)
    assert "truncated" in codes(eth.decode(wave[:len(wave) // 2], STEP))
    assert eth.decode([(0, 0)] * 1000, STEP).frames == []


# ---------------------------------------------------------------------------
# Controls
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_eth_control_ideal_frame_from_the_chip(dut):
    """The chip plays a whole reference frame, preamble and FCS included, from a program
    written for this test. The same capture path and decoder must find nothing wrong."""
    bits = eth.frame_bits(FRAME)
    raw = bytes(sum(b << k for k, b in enumerate(bits[i:i + 8])) for i in range(0, len(bits), 8))
    program = assemble(PLAYER.format(last=len(bits) - 1))
    result = eth.decode(await capture_eth_tx(dut, program, words(raw)), CLK_NS)
    assert not result.violations, report(result)
    assert [f.octets for f in result.frames] == [FRAME]


@cocotb.test()
async def test_eth_control_frame_contents(dut):
    """Everything in the firmware's frame apart from the preamble timing, which has its own
    test: delimiter, data, FCS, bit timing after the preamble, and the idle signal."""
    result = await send(dut, FRAME)
    assert [f.octets for f in result.frames] == [FRAME], report(result)
    assert result.frames[0].fcs == zlib.crc32(FRAME)
    others = [v for v in result.violations
              if not (v.code == "interval" and v.field.startswith("preamble"))]
    assert not others, report(result)


# ---------------------------------------------------------------------------
# Defect F2
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_F2_eth_preamble_intervals(dut):
    result = await send(dut, FRAME)
    require([f.octets for f in result.frames] == [FRAME], report(result))
    errors = [v for v in result.having("interval") if v.field.startswith("preamble")]
    assert not errors, f"F2: gap in the preamble: {errors[0]}"
    require(not result.violations, report(result))


# ---------------------------------------------------------------------------
# Interframe gap
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_eth_interframe_gap(dut):
    """Frames that are already queued still leave at least 9.6 us apart, whichever way the
    line enters idle, and every one of them is complete."""
    rng = random.Random(96)
    frames = [rng.randbytes(60) for _ in range(4)]
    require({eth.frame_bits(f)[-1] for f in frames[:-1]} == {0, 1}, "pick another seed")
    fifo = [w for f in frames for w in [len(f) // 4] + words(f)]
    samples = await capture_eth_tx(dut, load_fw("eth10b_tx.asm"), fifo, quiet=2000,
                                   limit=20_000 * len(frames))
    result = eth.decode(samples, CLK_NS)
    require([f.octets for f in result.frames] == frames, report(result))
    gaps = [b - a for a, b in idle_runs(samples)[1:-1]]
    dut._log.info(f"{len(frames)} queued frames, line idle between them for {gaps} clocks")
    errors = result.having("gap")
    assert not errors, f"frames too close together:\n" + "\n".join(map(str, errors))
    assert not result.violations, report(result)


# ---------------------------------------------------------------------------
# Receiver
# ---------------------------------------------------------------------------

# Core 0 moves everything the receiver pushes from core 1's RX FIFO to shared SRAM
# (FIFO_STAT bit 10: core 1 RX FIFO empty). The number of words ends up in word 0x1FF.
DRAIN = """
    mov32 r3, 0x208
    mov32 r2, 0x1FF
    movi r1, 0
next:
    stw r1, r2, 0
wait:
    ldw r0, r3, 0
    bit_test r0, 10
    jnz wait
    mov32 r0, 0x205
    ldw r0, r0, 0
    stw_post r0, r1
    jmp next
"""
RESIDUE = 0xDEBB20E3        # CRC register after a good frame and its FCS, without final XOR
CLK_PS = 16_666             # reset_dut() runs the clock at this period


async def receive(dut, host, octets, ppm, jitter_ns, rng):
    """Play one ideal frame on RX+ and return the words the firmware delivers. The bit time
    differs by `ppm` from 6 clocks of the chip, the frame starts at a random clock phase,
    and every edge moves by its own uniform +/-`jitter_ns`."""
    await host.set_run(0, reset_mask=3)
    await host.write_csr(1, CSR_MAP["CRC_XOR"], 0)
    await host.write_csr(1, CSR_MAP["CRC_CFG"], pack_crc_cfg(lsb_first=1, width=32))
    await host.write_csr(1, CSR_MAP["PIN_CFG"], pack_pin_cfg(in_base=0))
    await host.write_csr(1, CSR_MAP["WAIT_TMO"], 10)
    await host.set_run(0x03)
    await ClockCycles(dut.clk, 20)

    await Timer(rng.randrange(1, CLK_PS), unit="ps")
    scale = 6 * CLK_PS / eth.BIT_NS * (1 + ppm * 1e-6)      # ps per nominal ns
    parts = eth.segments(eth.frame_bits(octets))
    now = edge = 0
    level = 0
    for (value, ns), (following, _) in zip(parts, parts[1:] + [(0, 0.0)]):
        if value != level:
            dut.uio_in.value = int(value > 0)
            level = value
        edge += ns * scale
        if following != value:
            target = round(edge + 1000 * rng.uniform(-jitter_ns, jitter_ns))
            await Timer(target - now, unit="ps")
            now = target
    dut.uio_in.value = 0
    await Timer(1, unit="us")
    await RisingEdge(dut.clk)
    count = (await host.read_bus(0x1FF, 1))[0]
    return await host.read_bus(0x000, min(count, 64)) if count else []


async def start_receiver(dut):
    host = await reset_dut(dut)
    await host.write_imem(0, 0, assemble(DRAIN))
    await host.write_imem(1, 0, load_fw("eth10b_rx.asm"))
    return host


async def good_seeds(dut, host, ppm, jitter_ns, seeds):
    """Send one frame per seed and return the seeds whose frame arrived complete: all data,
    the FCS and the CRC residue."""
    good = []
    for seed in seeds:
        rng = random.Random(seed)
        octets = rng.randbytes(60)
        got = await receive(dut, host, octets, ppm, jitter_ns, rng)
        if got == words(octets) + [zlib.crc32(octets), RESIDUE]:
            good.append(seed)
    return good


# Seeds 8, 10, 22 and 28 put a late bit boundary after the first data bit. A receiver that waits
# for the next edge 4 clocks after that bit's edge, not 5, takes the boundary for a data bit.
JITTER_SEEDS = (0, 1, 2, 3, 8, 10, 22, 28)


@cocotb.test()
async def test_eth_receiver_jitter_5ns(dut):
    """With every edge moved by up to +/-5 ns, a bit boundary comes at most 60 ns (3.6 clocks)
    after the last mid-bit edge and the next mid-bit edge at least 90 ns (5.4 clocks) after it.
    The receiver can tell them apart, so it must not lose a frame."""
    host = await start_receiver(dut)
    lost = {}
    for ppm in (0, 100, -100):
        good = await good_seeds(dut, host, ppm, 5, JITTER_SEEDS)
        dut._log.info(f"RX {ppm:+d} ppm, jitter +/-5 ns: {len(good)}/{len(JITTER_SEEDS)} frames good")
        if len(good) < len(JITTER_SEEDS):
            lost[ppm] = [seed for seed in JITTER_SEEDS if seed not in good]
    assert not lost, f"frames lost at +/-5 ns jitter, {{ppm: seeds}}: {lost}"


@cocotb.test()
async def test_eth_receiver_tolerance(dut):
    seeds = int(os.environ.get("RX_SEEDS", "0"))
    points = [(ppm, jitter, seeds or 4, jitter == 0) for ppm in (0, 100, -100)
              for jitter in ((0, 5, 10, 15) if seeds else (0,))]
    host = await start_receiver(dut)
    failed = []
    for ppm, jitter, n, must_pass in points:
        good = await good_seeds(dut, host, ppm, jitter, range(n))
        dut._log.info(f"RX {ppm:+d} ppm, jitter +/-{jitter} ns: {len(good)}/{n} frames good, "
                      f"seeds 0 to {n - 1}, good seeds {good}")
        if must_pass and len(good) < n:
            failed.append((ppm, jitter, len(good), n))
    assert not failed, f"clean frames lost (ppm, jitter, good, sent): {failed}"
