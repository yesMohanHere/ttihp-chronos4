# SPDX-License-Identifier: Apache-2.0
"""Low-speed USB transmitter firmware, checked on D+/D- by the decoder in pinmon/usb.py.

test_usb_decoder_*  decoder self-tests on generated waveforms (the chip is not used)
test_usb_control_*  must pass: they prove that the capture, the decoder and the packet
                    contents are right, so a failing F3 test points at the firmware
test_F3_*           defect F3, one test per symptom. Each has one `assert`, for its own
                    symptom. Anything else that goes wrong raises CheckError, which cocotb
                    does not accept as an expected failure.

The fix for F3 removes the two expect_fail markers.

D+ and D- are on uio[0] and uio[1], the only pins that have an output enable. A real bus
cannot be shared without one.
"""

import random

import cocotb
from cocotb.triggers import RisingEdge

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
    """The test could not reach its own question. Never an expected failure."""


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
# Controls: pass today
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

@cocotb.test(expect_fail=True)
async def test_F3_usb_bit_intervals(dut):
    """Limits of a downstream-facing port, since the firmware does not restrict its role.
    A fixed firmware may send the exact bit time, so nothing here needs the wider limits."""
    errors = []
    for pid, data in PACKETS:
        _, result = await send(dut, pid, data)
        require(contents(result) == [(pid, data)], report(result.violations))
        errors += result.having("interval")
    assert not errors, f"F3: uneven bit times:\n{report(errors)}"


@cocotb.test(expect_fail=True)
async def test_F3_usb_output_enable(dut):
    pid, data = PACKETS[0]
    cap, result = await send(dut, pid, data)
    require(contents(result) == [(pid, data)], report(result.violations))
    errors = usb.check_drive(result, cap.oe, CLK_NS)
    assert not errors, f"F3: output enable is not driven: {report(errors)}"
    require(contents(usb.decode(cap.line(), CLK_NS)) == [(pid, data)], "packet not visible on the bus")
