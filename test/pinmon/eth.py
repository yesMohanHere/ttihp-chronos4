# SPDX-License-Identifier: Apache-2.0
"""10BASE-T decoder and reference generator for raw TX+/TX- pin samples.

Written from IEEE 802.3 clauses 3 (frame), 7 (Manchester) and 14 (10BASE-T). It knows
nothing about the chip or its firmware: the only inputs are the two pin levels and the
time between samples. The line level is +1 (TX+ high), -1 (TX- high) or 0 (idle).

A 1 is sent as low then high, a 0 as high then low, 100 ns per bit. So every bit has an
edge in its middle, and edges are always 50 or 100 ns apart.

Rules checked, and the violation code each one reports:
  pair       TX+ and TX- are never high together.
  interval   Edges are 50 or 100 ns apart, within +/-11 ns. That is the output jitter limit
             of 14.3.1.2.3 (measured there 8 and 8.5 bit times apart).
  code       A bit has no edge in its middle: a 100 ns interval starts at a bit boundary.
  rate       The mean bit time is 100 ns +/-0.01 %, after allowing for jitter on the two
             edges it is measured between.
  preamble   56 alternating bits starting with 1, then the delimiter 10101011.
  align      The frame is a whole number of octets.
  length     64 to 1518 octets, from destination address to FCS.
  fcs        CRC-32 over everything before the last four octets.
  idle       The end-of-frame idle signal starts high and stays high for at least 250 ns
             after the last rising edge; then the line returns to 0.
  gap        Frames are at least 9.6 us apart.
  truncated  The capture ends inside a frame.

Not checked: link test pulses, voltages and pulse shape.
"""

from __future__ import annotations

from dataclasses import dataclass, field

BIT_NS = 100.0
HALF_NS = BIT_NS / 2
JITTER_NS = 11.0
RATE_TOLERANCE = 1e-4
IDLE_HIGH_NS = 250.0
FRAME_GAP_NS = 9600.0
PREAMBLE_BITS = 56
SFD_BITS = 8
MIN_OCTETS, MAX_OCTETS = 64, 1518


@dataclass(frozen=True)
class Violation:
    code: str
    field: str
    t_ns: float
    text: str

    def __str__(self):
        return f"[{self.code}] {self.field} at {self.t_ns:.1f} ns: {self.text}"


@dataclass
class Frame:
    start_ns: float
    preamble_bits: int | None = None     # alternating bits before the delimiter
    octets: bytes | None = None          # destination address up to, not including, the FCS
    fcs: int | None = None
    fcs_expected: int | None = None
    mean_bit_ns: float | None = None
    idle_high_ns: float | None = None
    violations: list[Violation] = field(default_factory=list)


@dataclass
class Result:
    frames: list[Frame]

    @property
    def violations(self):
        return [v for f in self.frames for v in f.violations]

    def having(self, *codes):
        return [v for v in self.violations if v.code in codes]


def crc32(octets):
    """IEEE 802.3 CRC-32, one bit at a time."""
    reg = 0xFFFFFFFF
    for octet in octets:
        for i in range(8):
            bit = (reg ^ (octet >> i)) & 1
            reg = (reg >> 1) ^ (0xEDB88320 if bit else 0)
    return reg ^ 0xFFFFFFFF


def _runs(levels, sample_ns):
    out = []
    start = 0
    for i in range(1, len(levels) + 1):
        if i == len(levels) or levels[i] != levels[start]:
            out.append((levels[start], start * sample_ns, i * sample_ns))
            start = i
    return out


def _place(n_bits):
    if n_bits < PREAMBLE_BITS:
        return f"preamble bit {n_bits}"
    if n_bits < PREAMBLE_BITS + SFD_BITS:
        return f"start delimiter bit {n_bits - PREAMBLE_BITS}"
    octet, bit = divmod(n_bits - PREAMBLE_BITS - SFD_BITS, 8)
    return f"octet {octet} bit {bit}"


def _decode_frame(runs, complete, resolution_ns):
    """`runs` are the +1/-1 runs of one frame. `complete` says the line returned to idle."""
    frame = Frame(start_ns=runs[0][1])
    bad = frame.violations
    if not complete:
        bad.append(Violation("truncated", "frame", runs[-1][2], "capture ends inside the frame"))

    # Walk the edges. `middle` tells whether the previous edge was in the middle of a bit.
    # The first run is the first half of the first bit, so the first edge is a middle.
    bits = []
    centres = []
    middle = False
    body = runs[:-1]
    for i, (level, a, b) in enumerate(body):
        width = b - a
        halves = max(1, round(width / HALF_NS))
        # An edge inside this interval would belong to bit number len(bits) - middle.
        where = _place(len(bits))
        if halves > 2 or abs(width - halves * HALF_NS) > JITTER_NS + resolution_ns:
            bad.append(Violation("interval", where, a,
                                 f"{width:.1f} ns between edges, only 50 or 100 ns "
                                 f"(+/-{JITTER_NS:.0f} ns) is legal"))
        if halves % 2 == 1:
            middle = not middle
        elif not middle:
            bad.append(Violation("code", where, a, "no edge in the middle of the bit"))
            middle = True       # lock on again: the next edge is taken as a middle
        if middle:
            bits.append(1 if level < 0 else 0)
            centres.append(b)

    # The last run is the idle signal: high since the last rising edge.
    level, a, b = runs[-1]
    if complete:
        if level < 0:
            bad.append(Violation("idle", "end of frame", a, "line was low before it went idle"))
        else:
            frame.idle_high_ns = b - a
            if b - a < IDLE_HIGH_NS - resolution_ns:
                bad.append(Violation("idle", "end of frame", a,
                                     f"high for {b - a:.1f} ns, at least 250 ns needed"))

    # Preamble and start frame delimiter: alternating bits from 1, then the first 11.
    sfd = next((i for i in range(1, len(bits)) if bits[i - 1] == bits[i] == 1), None)
    if sfd is None:
        bad.append(Violation("preamble", "preamble", frame.start_ns, "no start frame delimiter"))
        return frame
    head = bits[:sfd + 1]
    frame.preamble_bits = len(head) - SFD_BITS
    if head != [1, 0] * (PREAMBLE_BITS // 2) + [1, 0, 1, 0, 1, 0, 1, 1]:
        bad.append(Violation("preamble", "preamble", frame.start_ns,
                             f"{frame.preamble_bits} preamble bits before the delimiter, "
                             f"expected {PREAMBLE_BITS} alternating bits"))

    # Rate, from the delimiter to the last bit
    n = len(centres) - 1 - sfd
    if n > 0:
        span = centres[-1] - centres[sfd]
        frame.mean_bit_ns = span / n
        allowed = n * BIT_NS * RATE_TOLERANCE + JITTER_NS + resolution_ns
        if abs(span - n * BIT_NS) > allowed:
            bad.append(Violation("rate", "frame", centres[sfd],
                                 f"mean bit time {span / n:.4f} ns, expected 100 ns +/-0.01 %"))

    data = bits[sfd + 1:]
    if len(data) % 8:
        bad.append(Violation("align", "frame", frame.start_ns,
                             f"{len(data)} bits are not a whole number of octets"))
    octets = bytes(sum(b << k for k, b in enumerate(data[i:i + 8]))
                   for i in range(0, len(data) - len(data) % 8, 8))
    if not MIN_OCTETS <= len(octets) <= MAX_OCTETS:
        bad.append(Violation("length", "frame", frame.start_ns,
                             f"{len(octets)} octets, {MIN_OCTETS} to {MAX_OCTETS} are legal"))
    if len(octets) >= 4:
        frame.octets = octets[:-4]
        frame.fcs = int.from_bytes(octets[-4:], "little")
        frame.fcs_expected = crc32(frame.octets)
        if frame.fcs != frame.fcs_expected:
            bad.append(Violation("fcs", "FCS", centres[-1],
                                 f"received 0x{frame.fcs:08X}, computed 0x{frame.fcs_expected:08X}"))
    return frame


def decode(samples, sample_ns, resolution_ns=0.0):
    """Decode (TX+, TX-) samples taken every `sample_ns`.

    `resolution_ns` is the error of an edge time caused by sampling. It is 0 when the pins
    are sampled with the clock that drives them, and one sample period otherwise."""
    samples = list(samples)
    levels = [p - m for p, m in samples]
    runs = _runs(levels, sample_ns)
    result = Result([])
    i = 0
    # Skip a frame that was already running when the capture began.
    while i < len(runs) and runs[i][0] != 0:
        i += 1
    while i < len(runs):
        if runs[i][0] == 0:
            i += 1
            continue
        j = i
        while j < len(runs) and runs[j][0] != 0:
            j += 1
        frame = _decode_frame(runs[i:j], j < len(runs), resolution_ns)
        gap = runs[i][1] - runs[i - 1][1]
        if result.frames and gap < FRAME_GAP_NS - resolution_ns:
            frame.violations.append(Violation("gap", "before the frame", runs[i][1],
                                              f"{gap:.0f} ns after the previous frame, "
                                              f"at least {FRAME_GAP_NS:.0f} ns needed"))
        first, last = runs[i][1] / sample_ns, runs[j - 1][2] / sample_ns
        both = next((k for k in range(round(first), round(last)) if samples[k] == (1, 1)), None)
        if both is not None:
            frame.violations.append(Violation("pair", "frame", both * sample_ns, "TX+ and TX- both high"))
        result.frames.append(frame)
        i = j
    both = next((k for k, s in enumerate(samples) if s == (1, 1)), None)
    if both is not None and not result.having("pair"):
        v = Violation("pair", "line", both * sample_ns, "TX+ and TX- both high")
        if result.frames:
            result.frames[0].violations.append(v)
        else:
            result.frames.append(Frame(start_ns=both * sample_ns, violations=[v]))
    return result


# ---------------------------------------------------------------------------
# Reference generator
# ---------------------------------------------------------------------------

def frame_bits(octets, fcs=None, preamble_bits=PREAMBLE_BITS):
    """Bits on the wire from the preamble to the FCS."""
    body = bytes(octets) + (crc32(octets) if fcs is None else fcs).to_bytes(4, "little")
    out = [1 - (i & 1) for i in range(preamble_bits)] + [1, 0, 1, 0, 1, 0, 1, 1]
    for octet in body:
        out += [(octet >> i) & 1 for i in range(8)]
    return out


def segments(bits, idle_high_ns=300.0):
    """[(level, ns)] half-bit by half-bit, ending with the high part of the idle signal."""
    out = []
    for b in bits:
        out += [(-1, HALF_NS), (1, HALF_NS)] if b else [(1, HALF_NS), (-1, HALF_NS)]
    # The idle signal is measured from the last rising edge, which is in the middle of a
    # final 1 and at the end of a final 0.
    return out + [(1, idle_high_ns - (HALF_NS if bits[-1] else 0.0))]


def waveform(parts, sample_ns, idle_ns=1000.0, jitter=None):
    """Sample [(level, ns)] with idle line on both sides. `jitter()` moves each edge."""
    pins = {1: (1, 0), -1: (0, 1), 0: (0, 0)}
    idle = [(0, 0)] * round(idle_ns / sample_ns)
    out = []
    edge = 0.0
    for level, ns in parts:
        edge += ns
        stop = edge + (jitter() if jitter else 0.0)
        out += [pins[level]] * (round(stop / sample_ns) - len(out))
    return idle + out + idle
