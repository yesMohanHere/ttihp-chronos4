# SPDX-License-Identifier: Apache-2.0
"""Low-speed USB decoder and reference generator for raw D+/D- pin samples.

Written from the USB 2.0 specification, chapters 7 (signalling) and 8 (packets). It knows
nothing about the chip or its firmware: the only inputs are the pin levels, the output
enables and the time between samples. Low speed: J is D- high, K is D+ high, 1.5 Mbit/s.

Rules checked by decode(), and the violation code each one reports:
  interval   Edges are whole bit times apart. The limit depends on the transmitting port
             (Table 7-10, frequency error included). Downstream-facing, a host: +/-25 ns
             to the next edge and +/-14 ns for paired edges (K-to-J to the next K-to-J, or
             the reverse). Upstream-facing, a device: +/-95 ns and +/-150 ns.
  rate       The mean bit time is within 1.5 % of 666.67 ns.
  sync       The packet starts with KJKJKJKK.
  stuff      A 0 follows every six 1s, counting the 1 that ends SYNC, even right before the
             end of the packet.
  pid        The upper four PID bits are the complement of the lower four.
  align      The packet is a whole number of bytes.
  length     Bytes as the PID requires; at most 8 data bytes at low speed.
  crc        CRC16 of data packets, CRC5 of token packets.
  eop        SE0 for 1.25 to 1.50 us, starting -40 to +100 ns from the end of the last
             bit, then J for at least one bit time.
  gap        At least two bit times from the end of SE0 to the next packet.
  se1        D+ and D- are never high together.
  truncated  The capture ends inside a packet.

Rules checked by check_drive(), from the output enables:
  undriven      Both lines are driven from the first K to one bit time after SE0.
  not_released  Both drivers are off at the latest two bit times after SE0, when the other
                side may start to answer, and stay off until two bit times before the next
                packet.
"""

from __future__ import annotations

from dataclasses import dataclass, field

BIT_NS = 1e9 / 1.5e6
RATE_TOLERANCE = 0.015
JITTER_NS = {"downstream": (25.0, 14.0), "upstream": (95.0, 150.0)}   # (next, paired)
EOP_SKEW_NS = (-40.0, 100.0)
SE0_NS = (1250.0, 1500.0)
MAX_DATA = 8
SLACK_NS = 25.0              # on "one bit time" of J, for which the text gives no tolerance

J, K, SE0, SE1 = (0, 1), (1, 0), (0, 0), (1, 1)
TOKEN, HANDSHAKE, DATA = 1, 2, 3      # two low PID bits


@dataclass(frozen=True)
class Violation:
    code: str
    field: str
    t_ns: float
    text: str

    def __str__(self):
        return f"[{self.code}] {self.field} at {self.t_ns:.1f} ns: {self.text}"


@dataclass
class Packet:
    start_ns: float                  # first J-to-K edge
    se0_ns: float | None = None      # start of SE0
    end_ns: float | None = None      # SE0-to-J edge
    pid: int | None = None
    payload: bytes | None = None     # bytes between PID and CRC
    crc: int | None = None
    crc_expected: int | None = None
    stuff_bits: int = 0
    worst_next_ns: float = 0.0       # largest deviation between neighbouring edges
    worst_paired_ns: float = 0.0
    violations: list[Violation] = field(default_factory=list)


@dataclass
class Result:
    packets: list[Packet]

    @property
    def violations(self):
        return [v for p in self.packets for v in p.violations]

    def having(self, *codes):
        return [v for v in self.violations if v.code in codes]


def _crc_lsb_first(bits, poly, width):
    """Shift register form: start with ones, shift right, send the complement."""
    reg = (1 << width) - 1
    for b in bits:
        out = (reg & 1) ^ b
        reg >>= 1
        if out:
            reg ^= poly
    return reg ^ ((1 << width) - 1)


def crc16(bits):
    return _crc_lsb_first(bits, 0xA001, 16)      # x^16 + x^15 + x^2 + 1


def crc5(bits):
    return _crc_lsb_first(bits, 0x14, 5)         # x^5 + x^2 + 1


def to_bits(data):
    return [(byte >> i) & 1 for byte in data for i in range(8)]


def _to_int(bits):
    return sum(b << i for i, b in enumerate(bits))


def resolve(out, oe):
    """Line level when each pin is driven only while its output enable is on. Otherwise
    the resistors hold the bus in the low-speed idle state: D+ low, D- high."""
    return (out[0] if oe[0] else J[0], out[1] if oe[1] else J[1])


def _runs(samples, sample_ns):
    out = []
    start = 0
    for i in range(1, len(samples) + 1):
        if i == len(samples) or samples[i] != samples[start]:
            out.append((samples[start], start * sample_ns, i * sample_ns))
            start = i
    return out


def _check_edges(edges, port, resolution_ns, packet):
    """`edges` are the J/K edge times of one packet, from the first K on."""
    limit_next, limit_paired = JITTER_NS[port]
    for distance, limit, name in ((1, limit_next, "next edge"), (2, limit_paired, "paired edges")):
        found = []
        for a, b in zip(edges, edges[distance:]):
            n = max(distance, round((b - a) / BIT_NS))
            off = (b - a) - n * BIT_NS
            if distance == 1:
                packet.worst_next_ns = max(packet.worst_next_ns, off, -off)
            else:
                packet.worst_paired_ns = max(packet.worst_paired_ns, off, -off)
            if abs(off) > limit + resolution_ns:
                found.append((a, b - a, n, off))
        if found:
            a, width, n, off = max(found, key=lambda x: abs(x[3]))
            bit = round((a - edges[0]) / BIT_NS)
            packet.violations.append(Violation(
                "interval", f"bit {bit}", a,
                f"{width:.1f} ns for {n} bit times, {off:+.1f} ns off ({name}, {port}-facing limit "
                f"+/-{limit:.0f} ns; {len(found)} such interval(s))"))


def _unstuff(bits, t_of, packet):
    """Remove stuff bits. `bits` starts with SYNC, whose last 1 is already counted."""
    out = []
    ones = 0
    for i, b in enumerate(bits):
        if ones == 6:
            ones = 0
            if b == 1:
                packet.violations.append(Violation("stuff", f"bit {i}", t_of(i),
                                                   "seven 1s in a row, expected a stuff bit after six"))
                return None
            packet.stuff_bits += 1
            continue
        out.append(b)
        ones = ones + 1 if b else 0
    if ones == 6:
        packet.violations.append(Violation("stuff", f"bit {len(bits)}", t_of(len(bits)),
                                           "packet ends after six 1s without a stuff bit"))
    return out


def _check_contents(bits, packet):
    bad = packet.violations
    t = packet.start_ns
    if bits[:8] != [0] * 7 + [1]:
        bad.append(Violation("sync", "SYNC", t, f"got {bits[:8]}, expected KJKJKJKK"))
        return
    body = bits[8:]
    if len(body) % 8 or len(body) < 8:
        bad.append(Violation("align", "packet", t, f"{len(body)} bits after SYNC"))
        return
    packet.pid = _to_int(body[:8])
    if (packet.pid & 15) ^ (packet.pid >> 4) != 15:
        bad.append(Violation("pid", "PID", t, f"0x{packet.pid:02X}: check bits do not match"))
        return
    rest = body[8:]
    n = len(rest) // 8
    kind = packet.pid & 3
    if kind == DATA:
        if not 2 <= n <= MAX_DATA + 2:
            bad.append(Violation("length", "data packet", t, f"{n} bytes after the PID"))
            return
        split, crc = len(rest) - 16, crc16
    elif kind == TOKEN:
        if n != 2:
            bad.append(Violation("length", "token packet", t, f"{n} bytes after the PID"))
            return
        split, crc = 11, crc5
    else:
        packet.payload = b""
        if n:
            bad.append(Violation("length", "handshake packet", t, f"{n} bytes after the PID"))
        return
    data = rest[:split]
    packet.payload = bytes(_to_int(data[i:i + 8]) for i in range(0, len(data), 8))
    packet.crc = _to_int(rest[split:])
    packet.crc_expected = crc(data)
    if packet.crc != packet.crc_expected:
        bad.append(Violation("crc", "CRC", t, f"received 0x{packet.crc:X}, "
                                              f"computed 0x{packet.crc_expected:X}"))


def _decode_packet(runs, first, port, resolution_ns):
    """Decode the packet whose first K is runs[first]. Returns (packet, next run)."""
    packet = Packet(start_ns=runs[first][1])
    bad = packet.violations
    end = first
    while end < len(runs) and runs[end][0] in (J, K):
        end += 1
    body = runs[first:end]
    if end == len(runs):
        bad.append(Violation("truncated", "packet", runs[-1][2], "capture ends before SE0"))
        return packet, end
    edges = [a for _, a, _ in body]
    if len(edges) > 1:
        _check_edges(edges, port, resolution_ns, packet)

    bits = []
    for _, a, b in body:
        n = max(1, round((b - a) / BIT_NS))
        bits += [0] + [1] * (n - 1)
    _, a, b = body[-1]
    skew = (b - a) - max(1, round((b - a) / BIT_NS)) * BIT_NS
    if not EOP_SKEW_NS[0] - resolution_ns <= skew <= EOP_SKEW_NS[1] + resolution_ns:
        bad.append(Violation("eop", "last bit", a, f"SE0 starts {skew:+.1f} ns from the end of the last "
                                                   f"bit, -40 to +100 ns is legal"))
    if len(edges) > 1:
        # Count bits interval by interval: over a whole packet, a wrong rate would round away.
        n_bits = sum(max(1, round((b - a) / BIT_NS)) for a, b in zip(edges, edges[1:]))
        mean = (edges[-1] - edges[0]) / n_bits if n_bits else 0.0
        if n_bits >= 16 and abs(mean - BIT_NS) > RATE_TOLERANCE * BIT_NS:
            bad.append(Violation("rate", "packet", edges[0], f"mean bit time {mean:.2f} ns"))

    plain = _unstuff(bits, lambda i: packet.start_ns + i * BIT_NS, packet)
    if plain is not None:
        _check_contents(plain, packet)

    # End of packet
    state, a, b = runs[end]
    if state != SE0:
        return packet, end + 1          # SE1 is reported by decode()
    packet.se0_ns = a
    if end + 1 == len(runs):
        bad.append(Violation("truncated", "end of packet", b, "capture ends inside SE0"))
        return packet, end + 1
    if not SE0_NS[0] - resolution_ns <= b - a <= SE0_NS[1] + resolution_ns:
        bad.append(Violation("eop", "SE0", a, f"SE0 lasts {b - a:.1f} ns, 1250 to 1500 ns is legal"))
    packet.end_ns = b
    state, a, b = runs[end + 1]
    if state != J:
        bad.append(Violation("eop", "after SE0", a, "SE0 is not followed by J"))
        return packet, end + 1
    if b - a < BIT_NS - SLACK_NS:
        where = "truncated" if end + 2 == len(runs) else "eop"
        bad.append(Violation(where, "after SE0", a, f"J lasts only {b - a:.1f} ns"))
    return packet, end + 2


def decode(samples, sample_ns, port="downstream", resolution_ns=0.0):
    """Decode (D+, D-) samples taken every `sample_ns`.

    `port` selects the jitter limits. `resolution_ns` is the error of an edge time caused by
    sampling. It is 0 when the pins are sampled with the clock that drives them, and one
    sample period otherwise."""
    runs = _runs(list(samples), sample_ns)
    result = Result([])
    i = 0
    while i < len(runs) and runs[i][0] != J:      # wait for an idle bus
        i += 1
    previous_end = None
    while i < len(runs):
        state, a, _ = runs[i]
        if state == K and runs[i - 1][0] == J:
            packet, i = _decode_packet(runs, i, port, resolution_ns)
            if previous_end is not None and a - previous_end < 2 * BIT_NS - SLACK_NS - resolution_ns:
                packet.violations.append(Violation("gap", "before the packet", a,
                                                   f"{a - previous_end:.0f} ns after the previous packet"))
            previous_end = packet.end_ns
            result.packets.append(packet)
        else:
            if state == SE0:
                result.packets.append(Packet(a, violations=[
                    Violation("eop", "idle bus", a, "SE0 without a packet")]))
            i += 1
    for state, a, _ in runs:
        if state == SE1:
            if not result.packets:
                result.packets.append(Packet(a))
            result.packets[0].violations.append(Violation("se1", "line", a, "D+ and D- both high"))
            break
    return result


def check_drive(result, enables, sample_ns):
    """Check (D+ enable, D- enable) samples against packets decoded from the same capture."""
    bad = []
    n = len(enables)
    off_since = 0.0           # drivers must be off from here to the next packet
    for p in result.packets:
        end = p.end_ns if p.end_ns is not None else n * sample_ns

        def count(t0, t1, wrong):
            lo, hi = max(0, round(t0 / sample_ns)), min(n, round(t1 / sample_ns))
            return sum(1 for k in range(lo, hi) if wrong(enables[k])), hi - lo

        missing, total = count(p.start_ns, end + BIT_NS - SLACK_NS, lambda e: e != (1, 1))
        if missing:
            bad.append(Violation("undriven", "packet", p.start_ns,
                                 f"D+ and D- drivers are not both enabled for {missing * sample_ns:.0f} ns "
                                 f"of the {total * sample_ns:.0f} ns packet"))
        held, _ = count(off_since, p.start_ns - 2 * BIT_NS, lambda e: e != (0, 0))
        if held:
            bad.append(Violation("not_released", "idle bus", off_since,
                                 f"a driver is enabled for {held * sample_ns:.0f} ns between packets"))
        off_since = end + 2 * BIT_NS
    held = sum(1 for k in range(round(off_since / sample_ns), n) if enables[k] != (0, 0))
    if held:
        bad.append(Violation("not_released", "idle bus", off_since,
                             f"a driver is still enabled for {held * sample_ns:.0f} ns after the last packet"))
    return bad


# ---------------------------------------------------------------------------
# Reference generator
# ---------------------------------------------------------------------------

def _divide(bits, poly, width):
    """CRC by polynomial long division: the first `width` bits are complemented, and so is
    the remainder. Deliberately not the shift register used by the decoder. Returns the CRC
    bits in the order they are sent."""
    value = 0
    for b in bits:
        value = (value << 1) | b
    value = (value << width) ^ (((1 << width) - 1) << len(bits))
    generator = (1 << width) | poly
    while value.bit_length() > width:
        value ^= generator << (value.bit_length() - width - 1)
    return [1 - int(c) for c in f"{value:0{width}b}"]


def packet_bits(pid, payload=b""):
    """SYNC, PID, payload and CRC before bit stuffing. A token payload is (address, endpoint)."""
    out = [0] * 7 + [1] + to_bits([pid])
    if pid & 3 == DATA:
        out += to_bits(payload) + _divide(to_bits(payload), 0x8005, 16)
    elif pid & 3 == TOKEN:
        address, endpoint = payload
        field11 = [(address >> i) & 1 for i in range(7)] + [(endpoint >> i) & 1 for i in range(4)]
        out += field11 + _divide(field11, 0x05, 5)
    return out


def stuff(bits):
    out = []
    ones = 0
    for b in bits:
        out.append(b)
        ones = ones + 1 if b else 0
        if ones == 6:
            out.append(0)
            ones = 0
    return out


def segments(bits, se0_ns=2 * BIT_NS, j_ns=BIT_NS):
    """[(state, ns)] for stuffed bits, NRZI coded from idle, and the end of the packet."""
    out = []
    state = J
    for b in bits:
        if not b:
            state = K if state == J else J
        out.append((state, BIT_NS))
    return out + [(SE0, se0_ns), (J, j_ns)]


def waveform(parts, sample_ns, idle_ns=5000.0, jitter=None):
    """Sample [(state, ns)] with idle bus on both sides. `jitter()` moves each edge."""
    idle = [J] * round(idle_ns / sample_ns)
    out = []
    edge = 0.0
    for state, ns in parts:
        edge += ns
        stop = edge + (jitter() if jitter else 0.0)
        out += [state] * (round(stop / sample_ns) - len(out))
    return idle + out + idle
