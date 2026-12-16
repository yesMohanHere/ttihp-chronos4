# SPDX-License-Identifier: Apache-2.0
"""Low-speed USB transmitter firmware, checked on D+/D- by the decoder in pinmon/usb.py.

test_usb_decoder_*  decoder self-tests on generated waveforms (the chip is not used)
test_usb_control_*  must pass: they prove that the capture, the decoder and the packet
                    contents are right, so a failing F3 test points at the firmware
test_F3_*           regression tests for defect F3, uneven bits and no output enable
test_usb_*          further requirements on the firmware

test_usb_receiver_tolerance also measures how much clock offset the receiver takes. The
result is only logged. Set RX_SEEDS to the number of packets per point, e.g. RX_SEEDS=40.

D+ and D- are on uio[0] and uio[1], the only pins that have an output enable. A real bus
cannot be shared without one.
"""

import os
import random

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon import usb
from test import CSR_MAP, assemble, load_fw, pack_crc_cfg, pack_pin_cfg, reset_dut

CLK_NS = 16.666             # reset_dut() runs the clock at this period
DATA0, DATA1 = 0xC3, 0x4B

PACKETS = (
    (DATA0, b"\xFF\x5A"),                              # stuff bits in the data
    (DATA0, bytes.fromhex("8006000100004000")),        # GET_DESCRIPTOR, 8 bytes
    (DATA1, b"\x3F\xFC"),
    (DATA1, b""),                                      # zero-length data packet
)


class CheckError(RuntimeError):
    """The test could not reach its own question."""


def require(condition, message):
    if not condition:
        raise CheckError(message)


def report(violations):
    return "\n".join(str(v) for v in violations) or "no violations"


# ---------------------------------------------------------------------------
# Pins and firmware interface
# ---------------------------------------------------------------------------

# Core 1 moves words from shared SRAM to core 0's TX FIFO, because a packet does not fit in
# the FIFO. It waits for room (FIFO_STAT bit 7: core 0 TX FIFO full) before each word.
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


class Capture:
    def __init__(self):
        self.out = []        # (D+, D-) output values
        self.oe = []         # (D+, D-) output enables

    def line(self):
        """What the bus sees, with the pull resistors holding idle when nobody drives."""
        return [usb.resolve(o, e) for o, e in zip(self.out, self.oe)]


async def capture_usb_tx(dut, program, fifo_words=(), quiet=1200, limit=40_000):
    """Run `program` on core 0, feed it, and record both pins on every clock until they have
    not changed for `quiet` clocks, which is 30 bit times, after the first activity."""
    host = await reset_dut(dut)
    await host.write_imem(0, 0, program)
    if fifo_words:
        await host.write_imem(1, 0, assemble(FEEDER.format(count=len(fifo_words))))
        await host.write_bus(0x000, list(fifo_words))
    await host.write_csr(0, CSR_MAP["CRC_POLY"], 0xA001)
    await host.write_csr(0, CSR_MAP["CRC_INIT"], 0xFFFF)
    await host.write_csr(0, CSR_MAP["CRC_XOR"], 0xFFFF)
    await host.write_csr(0, CSR_MAP["CRC_CFG"], pack_crc_cfg(lsb_first=1, width=16, stuff_lim=6))
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=0))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 0x3)
    await host.write_csr(0, CSR_MAP["OE_MASK"], 0x3)
    await host.set_run(0x01)           # core 0 drives idle J before anything is sent

    cap = Capture()

    async def record():
        still = 0
        started = False
        while len(cap.out) < limit and not (started and still >= quiet):
            await RisingEdge(dut.clk)
            out, oe = int(dut.uio_out.value), int(dut.uio_oe.value)
            pins = (out & 1, (out >> 1) & 1)
            changed = bool(cap.out) and pins != cap.out[-1]
            cap.out.append(pins)
            cap.oe.append((oe & 1, (oe >> 1) & 1))
            started = started or changed
            still = 0 if changed else still + 1

    task = cocotb.start_soon(record())
    if fifo_words:
        await host.set_run(0x03)
    await task
    return cap


def contents(result):
    return [(p.pid, p.payload) for p in result.packets]


async def send(dut, pid, data):
    """Send one data packet through the firmware. usb_ls_tx.asm takes the number of bytes,
    PID included, then one byte per word, and adds SYNC, CRC16 and the end of packet."""
    cap = await capture_usb_tx(dut, load_fw("usb_ls_tx.asm"), [1 + len(data), pid, *data])
    result = usb.decode(cap.out, CLK_NS, "downstream")
    device = usb.decode(cap.out, CLK_NS, "upstream")
    for p in result.packets:
        dut._log.info(f"TX pid=0x{p.pid or 0:02X} data={p.payload} crc={p.crc} "
                      f"stuff_bits={p.stuff_bits} worst edge error: next {p.worst_next_ns:.1f} ns, "
                      f"paired {p.worst_paired_ns:.1f} ns")
    dut._log.info("TX violations, limits for a host:\n" + report(result.violations))
    dut._log.info("TX violations, limits for a device:\n" + report(device.violations))
    return cap, result


# ---------------------------------------------------------------------------
# Decoder self-tests
# ---------------------------------------------------------------------------

BIT = usb.BIT_NS
STEP = BIT / 40


def good_parts(pid=DATA0, payload=b"\xFF\x5A"):
    return usb.segments(usb.stuff(usb.packet_bits(pid, payload)))


def judge(parts, port="downstream", step=STEP, **kwargs):
    return usb.decode(usb.waveform(parts, step, **kwargs), step, port)


def codes(result):
    return [v.code for v in result.violations]


def stretched(parts, index, ns):
    out = list(parts)
    out[index] = (out[index][0], out[index][1] + ns)
    return out


@cocotb.test()
async def test_usb_decoder_reference_vectors(dut):
    # Published check values for the ASCII digits 1 to 9
    assert usb.crc16(usb.to_bits(b"123456789")) == 0xB4C8
    assert usb.crc5(usb.to_bits(b"123456789")) == 0x19
    # SYNC is KJKJKJKK
    assert [s for s, _ in good_parts()[:8]] == [usb.K, usb.J] * 3 + [usb.K, usb.K]
    # Well-known packets: SETUP to address 0, and the GET_DESCRIPTOR request after it
    for bits, expected in ((usb.packet_bits(0x2D, (0, 0)), "2d0010"),
                           (usb.packet_bits(DATA0, bytes.fromhex("8006000100004000")),
                            "c38006000100004000dd94")):
        octets = bytes(sum(b << k for k, b in enumerate(bits[i:i + 8])) for i in range(8, len(bits), 8))
        assert octets.hex() == expected
    assert usb.stuff([1] * 7) == [1] * 6 + [0, 1]


@cocotb.test()
async def test_usb_decoder_accepts_valid_packets(dut):
    rng = random.Random(6)
    packets = [(rng.choice((DATA0, DATA1)),
                bytes(rng.choice((0x00, 0xFF, rng.getrandbits(8))) for _ in range(rng.randint(0, 8))))
               for _ in range(400)]
    # CRCs that end in six 1s are rare, so add packets with a stuff bit right before the end.
    packets += [(DATA0, data) for data in (i.to_bytes(2, "little") for i in range(0, 65536, 17))
                if usb.stuff(usb.packet_bits(DATA0, data))[-7:] == [1] * 6 + [0]]
    assert len(packets) > 400
    for pid, data in packets:
        result = judge(good_parts(pid, data))
        assert not result.violations, f"{data.hex()}: {report(result.violations)}"
        assert contents(result) == [(pid, data)]

    for pid, payload in ((0x2D, (0x15, 0xE)), (0x69, (0x7F, 1)), (0xD2, b""), (0x5A, b"")):
        result = judge(good_parts(pid, payload))
        assert not result.violations and result.packets[0].pid == pid, report(result.violations)

    # Two packets, two bit times apart
    two = good_parts()[:-1] + [(usb.J, 2 * BIT)] + good_parts(DATA1, b"")
    result = judge(two)
    assert not result.violations and len(result.packets) == 2, report(result.violations)


@cocotb.test()
async def test_usb_decoder_accepts_legal_jitter(dut):
    """Edges within the limits, sampled by an unrelated 1 ns clock."""
    rng = random.Random(7)
    for port, spread, offset in (("downstream", 6, 0.0005), ("upstream", 40, 0.0)):
        for sign in (-1, 1):
            parts = [(s, ns * (1 + sign * offset)) for s, ns in good_parts()]
            wave = usb.waveform(parts, 1.0, jitter=lambda: rng.uniform(-spread, spread))
            result = usb.decode(wave, 1.0, port, resolution_ns=1.0)
            assert not result.violations, report(result.violations)


@cocotb.test()
async def test_usb_decoder_rejects_timing_errors(dut):
    good = good_parts()
    assert not judge(good).violations
    # One bit 5/40 of a bit long (83 ns): too much for a host, allowed for a device
    late = stretched(good, 12, 5 * STEP)
    assert set(codes(judge(late))) == {"interval"}
    assert not judge(late, "upstream").violations
    assert set(codes(judge(stretched(good, 12, 12 * STEP), "upstream"))) == {"interval"}
    # 1/40 of a bit is inside the next-edge limit but outside the paired limit
    assert codes(judge(stretched(good, 12, STEP))) == ["interval"]
    # Clock 4 % slow
    slow = [(s, ns * 1.04) for s, ns in good]
    assert "rate" in codes(judge(slow, step=BIT / 400))


@cocotb.test()
async def test_usb_decoder_rejects_contents_errors(dut):
    def verdict(stuffed):
        return codes(judge(usb.segments(stuffed)))

    plain = usb.packet_bits(DATA0, b"\xFF\x5A")
    assert verdict(usb.stuff(plain)) == []
    assert verdict(plain) == ["stuff"]                          # stuffing left out
    for i in (16, 25, len(plain) - 1):
        flipped = list(plain)
        flipped[i] ^= 1
        assert verdict(usb.stuff(flipped)) == ["crc"], i
    flipped = list(plain)
    flipped[12] ^= 1
    assert verdict(usb.stuff(flipped)) == ["pid"]
    assert verdict(usb.stuff([0, 1] + plain[2:])) == ["sync"]
    assert verdict(usb.stuff(plain + [0, 1, 0])) == ["align"]
    assert verdict(usb.stuff(usb.packet_bits(DATA0, bytes(9)))) == ["length"]
    assert verdict(usb.stuff(usb.packet_bits(0xD2) + [0] * 8)) == ["length"]
    token = usb.packet_bits(0x2D, (5, 1))
    token[-1] ^= 1
    assert verdict(usb.stuff(token)) == ["crc"]

    # The stuff bit right before the end of packet is missing
    data = next(bytes([i, j]) for i in range(256) for j in range(256)
                if usb.stuff(usb.packet_bits(DATA0, bytes([i, j])))[-7:] == [1] * 6 + [0])
    stuffed = usb.stuff(usb.packet_bits(DATA0, data))
    assert verdict(stuffed) == [] and verdict(stuffed[:-1]) == ["stuff"]


@cocotb.test()
async def test_usb_decoder_rejects_end_of_packet_errors(dut):
    bits = usb.stuff(usb.packet_bits(DATA0, b"\xFF\x5A"))
    assert codes(judge(usb.segments(bits, se0_ns=BIT))) == ["eop"]
    assert codes(judge(usb.segments(bits, se0_ns=3 * BIT))) == ["eop"]
    assert codes(judge(usb.segments(bits)[:-1] + [(usb.K, BIT)]))[0] == "eop"
    last = len(bits) - 1
    assert "eop" in codes(judge(stretched(usb.segments(bits), last, -5 * STEP)))
    close = usb.segments(bits) + usb.segments(bits)             # only one bit time apart
    assert codes(judge(close)) == ["gap"]
    wave = usb.waveform(usb.segments(bits), STEP)
    assert codes(usb.decode(wave[:len(wave) // 2], STEP)) == ["truncated"]
    wave[len(wave) // 2] = usb.SE1
    assert "se1" in codes(usb.decode(wave, STEP))
    assert usb.decode([usb.J] * 1000, STEP).packets == []


@cocotb.test()
async def test_usb_decoder_checks_output_enable(dut):
    wave = usb.waveform(good_parts(), STEP)
    result = usb.decode(wave, STEP)
    start = round(result.packets[0].start_ns / STEP)
    end = round(result.packets[0].end_ns / STEP)

    def verdict(on, off, pins=(1, 1)):
        oe = [pins if on <= k < off else (0, 0) for k in range(len(wave))]
        return [v.code for v in usb.check_drive(result, oe, STEP)]

    assert verdict(start, end + 40) == [] and verdict(start - 40, end + 60) == []
    assert verdict(0, 0) == ["undriven"]                        # never enabled
    assert verdict(0, len(wave)) == ["not_released", "not_released"]
    assert verdict(start + 40, end + 40) == ["undriven"]        # enabled one bit late
    assert verdict(start, end) == ["undriven"]                  # J not driven after SE0
    assert verdict(start, end + 120) == ["not_released"]        # released one bit late
    assert verdict(start, end + 40, (1, 0)) == ["undriven"]     # D- never enabled


# ---------------------------------------------------------------------------
# Controls
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_usb_control_ideal_packet_from_the_chip(dut):
    """The chip plays a reference packet, and its output enables, from a program written for
    this test. The same capture path and decoder must find nothing wrong."""
    pid, data = PACKETS[0]
    value = {usb.J: 2, usb.K: 1, usb.SE0: 0}
    source = ["out_diff_set 2 [31]"] * 30 + ["movi r0, 3", "out_oe_reg r0, 2"]
    for state, ns in usb.segments(usb.stuff(usb.packet_bits(pid, data)), j_ns=BIT):
        for _ in range(round(ns / BIT)):
            source += [f"out_diff_set {value[state]} [31]", "nop [7]"]     # 40 clocks
    source += ["movi r0, 0", "out_oe_reg r0, 2", "halt"]
    cap = await capture_usb_tx(dut, assemble("\n".join(source)))
    result = usb.decode(cap.out, CLK_NS)
    drive = usb.check_drive(result, cap.oe, CLK_NS)
    assert not result.violations and not drive, report(result.violations + drive)
    assert contents(result) == [(pid, data)]
    # The same packet must be visible on a bus that is driven only while enabled.
    on_bus = usb.decode(cap.line(), CLK_NS)
    assert not on_bus.violations and contents(on_bus) == [(pid, data)], report(on_bus.violations)


@cocotb.test()
async def test_usb_control_packet_contents(dut):
    """Apart from the edge timing, the output values are right: SYNC, PID, data, bit
    stuffing, CRC16 and the end of packet."""
    for pid, data in PACKETS:
        _, result = await send(dut, pid, data)
        assert contents(result) == [(pid, data)], report(result.violations)
        others = [v for v in result.violations if v.code != "interval"]
        assert not others, report(result.violations)


# ---------------------------------------------------------------------------
# Defect F3
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_F3_usb_bit_intervals(dut):
    """Limits of a downstream-facing port, since the firmware does not restrict its role.
    A fixed firmware may send the exact bit time, so nothing here needs the wider limits."""
    errors = []
    for pid, data in PACKETS:
        _, result = await send(dut, pid, data)
        require(contents(result) == [(pid, data)], report(result.violations))
        errors += result.having("interval")
    assert not errors, f"F3: uneven bit times:\n{report(errors)}"


@cocotb.test()
async def test_F3_usb_output_enable(dut):
    pid, data = PACKETS[0]
    cap, result = await send(dut, pid, data)
    require(contents(result) == [(pid, data)], report(result.violations))
    errors = usb.check_drive(result, cap.oe, CLK_NS)
    assert not errors, f"F3: output enable is not driven: {report(errors)}"
    require(contents(usb.decode(cap.line(), CLK_NS)) == [(pid, data)], "packet not visible on the bus")


# ---------------------------------------------------------------------------
# Exact timing
# ---------------------------------------------------------------------------

BIT_CLKS = 40


def stuff_places(pid, data):
    """Where the stuff bits of a packet fall: (field, right after the last bit of a byte).
    Every place takes another path through the firmware."""
    places = set()
    ones = 0
    bits = usb.packet_bits(pid, data)[8:]
    for i, b in enumerate([1] + bits):          # the 1 that ends SYNC counts
        ones = ones + 1 if b else 0
        if ones == 6:
            ones = 0
            byte = (i - 1) // 8
            field = ("PID" if byte == 0 else "data" if byte < len(data) else
                     "last data" if byte == len(data) else
                     "CRC low" if byte == len(data) + 1 else "CRC high")
            places.add((field, i % 8 == 0))
    return places


def timing_packets():
    """Data packets of every length that together have a stuff bit in every possible place.
    The PID cannot hold six 1s, so it never has one."""
    wanted = {(field, end) for field in ("data", "last data", "CRC low", "CRC high")
              for end in (False, True)}
    packets = [(DATA0, bytes(n)) for n in range(9)]
    rng = random.Random(40)
    while wanted:
        data = bytes(rng.choice((0xFF, 0xFC, 0x3F, rng.getrandbits(8))) for _ in range(rng.randint(1, 8)))
        found = stuff_places(DATA1, data) & wanted
        if found:
            packets.append((DATA1, data))
            wanted -= found
    return packets


@cocotb.test()
async def test_usb_exact_timing(dut):
    """Queued packets with a stuff bit in every possible place: every interval on the pins is
    a whole number of 40-clock bits, SE0 is 80 clocks, and the drivers switch off 40 clocks
    later. The limits of the decoder would let single clocks pass."""
    packets = timing_packets()
    fifo = [w for pid, data in packets for w in (1 + len(data), pid, *data)]
    cap = await capture_usb_tx(dut, load_fw("usb_ls_tx.asm"), fifo, limit=200_000)
    result = usb.decode(cap.out, CLK_NS)
    require(contents(result) == packets, report(result.violations))

    edges = [i for i in range(1, len(cap.out)) if cap.out[i] != cap.out[i - 1]]
    errors = []
    gaps = []
    for a, b in zip(edges, edges[1:]):
        if cap.out[a] == usb.SE0:
            if b - a != 2 * BIT_CLKS:
                errors.append(f"clock {a}: SE0 lasts {b - a} clocks")
        elif cap.out[a - 1] == usb.SE0:
            gaps.append(b - a)                  # idle J between two packets
        elif (b - a) % BIT_CLKS:
            errors.append(f"clock {a}: {b - a} clocks between edges")
    starts = [round(p.start_ns / CLK_NS) for p in result.packets]
    ends = [round(p.end_ns / CLK_NS) for p in result.packets]
    on = [i for i in range(1, len(cap.oe)) if cap.oe[i] != (0, 0) and cap.oe[i - 1] == (0, 0)]
    off = [i for i in range(1, len(cap.oe)) if cap.oe[i] == (0, 0) and cap.oe[i - 1] != (0, 0)]
    dut._log.info(f"{len(packets)} packets, {sum(p.stuff_bits for p in result.packets)} stuff bits, "
                  f"{len(edges)} edges; idle J between packets {sorted(set(gaps))} clocks; drivers on "
                  f"{sorted({s - i for s, i in zip(starts, on)})} clocks before the first K, off "
                  f"{sorted({i - e for e, i in zip(ends, off)})} clocks after SE0")
    assert not errors, f"{len(errors)} intervals are not exact:\n" + "\n".join(errors[:20])
    assert len(on) == len(packets) and [i - e for e, i in zip(ends, off)] == [BIT_CLKS] * len(packets)
    errors = result.violations + usb.check_drive(result, cap.oe, CLK_NS)
    assert not errors, report(errors)
    on_bus = usb.decode(cap.line(), CLK_NS)
    assert contents(on_bus) == packets and not on_bus.violations, report(on_bus.violations)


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
EOP_WORD = 0xE0F04FFE       # marker, and the CRC16 after a good packet and its CRC
CLK_PS = 16_666             # reset_dut() runs the clock at this period


async def receive(dut, host, pid, data, offset, rng):
    """Play one ideal packet on D+/D- and return the words the firmware delivers. The bit
    time differs by `offset` from 40 clocks of the chip, and the packet starts at a random
    clock phase."""
    await host.set_run(0, reset_mask=3)
    await host.write_csr(1, CSR_MAP["CRC_POLY"], 0xA001)
    await host.write_csr(1, CSR_MAP["CRC_CFG"], pack_crc_cfg(lsb_first=1, width=16, stuff_lim=6))
    await host.write_csr(1, CSR_MAP["PIN_CFG"], pack_pin_cfg(in_base=0))
    dut.uio_in.value = 0b10                     # idle J
    await host.set_run(0x03)
    await ClockCycles(dut.clk, 20)

    await Timer(rng.randrange(1, CLK_PS), unit="ps")
    now = edge = 0
    for (dp, dm), ns in usb.segments(usb.stuff(usb.packet_bits(pid, data))):
        dut.uio_in.value = dp | dm << 1
        edge += ns / usb.BIT_NS * BIT_CLKS * CLK_PS * (1 + offset)
        await Timer(round(edge) - now, unit="ps")
        now = round(edge)
    await Timer(5, unit="us")
    await RisingEdge(dut.clk)
    count = (await host.read_bus(0x1FF, 1))[0]
    return await host.read_bus(0x000, min(count, 64)) if count else []


@cocotb.test()
async def test_usb_receiver_tolerance(dut):
    seeds = int(os.environ.get("RX_SEEDS", "0"))
    offsets = (0, 0.0025, -0.0025, 0.005, -0.005, 0.01, -0.01, 0.015, -0.015) if seeds else (0,)
    host = await reset_dut(dut)
    await host.write_imem(0, 0, assemble(DRAIN))
    await host.write_imem(1, 0, load_fw("usb_ls_rx.asm"))
    failed = []
    for size in (2, 8):
        for offset in offsets:
            n = seeds or 8
            good = []
            for seed in range(n):
                rng = random.Random(seed)
                pid, data = rng.choice((DATA0, DATA1)), rng.randbytes(size)
                crc = usb.crc16(usb.to_bits(data))
                got = await receive(dut, host, pid, data, offset, rng)
                if got == [pid, *data, crc & 0xFF, crc >> 8, EOP_WORD]:
                    good.append(seed)
            dut._log.info(f"RX {size} data bytes, bit time {100 * offset:+.2f} %: {len(good)}/{n} packets "
                          f"good, seeds 0 to {n - 1}, good seeds {good}")
            if offset == 0 and len(good) < n:
                failed.append((size, len(good), n))
    assert not failed, f"packets lost without a clock offset (bytes, good, sent): {failed}"
