# SPDX-License-Identifier: Apache-2.0
"""Classical CAN (base format) decoder and reference generator for raw pin samples.

Written from the Bosch CAN 2.0 / ISO 11898-1 frame definition. It knows nothing about
the chip or its firmware: the only inputs are pin levels and the time between samples.

Rules checked, and the violation code each one reports:
  timing     "In a given system the bit-rate is uniform and fixed." Every interval
             between edges from SOF to the end of the CRC sequence must be a whole number
             of bit times, within the largest clock tolerance CAN allows (1.58 %).
  stuff      SOF through the CRC sequence: after five equal bits, stuff bits included,
             the transmitter inserts one complementary bit. This also applies when the
             fifth bit is the last bit of the CRC sequence.
  crc        CRC-15, x^15+x^14+x^10+x^8+x^7+x^4+x^3+1, over the unstuffed SOF..data bits.
  form       CRC delimiter, ACK delimiter, 7 end-of-frame bits and 3 intermission bits
             are recessive.
  reserved   Reserved bit r0 is dominant.
  idle       The first frame follows at least 11 recessive bits.
  truncated  The capture ends inside a frame.
  unsupported  Extended format (29-bit identifier) is not decoded.

Either level is accepted in the ACK slot and reported as `acked`. `bit_ns` is the measured
bit time: CAN fixes no single rate, so a rate above the 1 Mbit/s maximum of classical CAN
is visible in `Result.bit_rate` but is not a violation.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from statistics import median

DOMINANT, RECESSIVE = 0, 1
MAX_CLOCK_TOLERANCE = 0.0158
MAX_BIT_RATE = 1_000_000
CRC_POLY = 0x4599
HEADER_BITS = 19            # SOF, 11 ID, RTR, IDE, r0, 4 DLC
CRC_BITS = 15
STUFF_RUN = 5
EOF_BITS = 7
INTERMISSION_BITS = 3
IDLE_BITS = 11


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
    can_id: int | None = None
    rtr: int | None = None
    dlc: int | None = None
    data: bytes | None = None
    crc: int | None = None
    crc_expected: int | None = None
    acked: bool | None = None
    stuff_bits: int = 0
    violations: list[Violation] = field(default_factory=list)


@dataclass
class Result:
    bit_ns: float | None
    frames: list[Frame]

    @property
    def violations(self):
        return [v for f in self.frames for v in f.violations]

    @property
    def bit_rate(self):
        return None if not self.bit_ns else 1e9 / self.bit_ns

    def having(self, *codes):
        return [v for v in self.violations if v.code in codes]


def crc15(bits):
    """Remainder of bits * x^15 divided by the CAN generator polynomial."""
    reg = 0
    for b in bits:
        top = (reg >> 14) & 1
        reg = (reg << 1) & 0x7FFF
        if top ^ b:
            reg ^= CRC_POLY
    return reg


def _to_int(bits):
    v = 0
    for b in bits:
        v = (v << 1) | b
    return v


def _runs(samples, sample_ns):
    """[(level, t_start, t_end)], covering the whole capture."""
    out = []
    start = 0
    for i in range(1, len(samples) + 1):
        if i == len(samples) or samples[i] != samples[start]:
            out.append((samples[start], start * sample_ns, i * sample_ns))
            start = i
    return out


def estimate_bit_ns(runs):
    """Bit time from the edge intervals alone. First and last runs have no known length."""
    lengths = [b - a for _, a, b in runs[1:-1]]
    if not lengths:
        return None
    shortest = min(lengths)
    inside = [x for x in lengths if x < IDLE_BITS * shortest]
    return median(x / round(x / shortest) for x in inside)


def _field_name(index, crc_start):
    for name, end in (("SOF", 1), ("identifier", 12), ("RTR", 13), ("IDE", 14),
                      ("r0", 15), ("DLC", HEADER_BITS)):
        if index < end:
            return name
    return "data field" if index < crc_start else "CRC sequence"


class _Bits:
    """Raw bits from SOF on. Resynchronises at every edge, so each bit comes from the run
    it is in and a wrong bit time in one place cannot shift the rest of the frame."""

    def __init__(self, runs, first, bit_ns):
        self.items = []      # (level, t_start, run index)
        need = HEADER_BITS + 64 + CRC_BITS + 3 + EOF_BITS + INTERMISSION_BITS
        need += need // (STUFF_RUN - 1)
        for r in range(first, len(runs)):
            level, a, b = runs[r]
            n = (b - a) / bit_ns
            # The last run is cut off by the end of the capture: count whole bits only.
            n = int(n + 0.01) if r == len(runs) - 1 else round(n)
            for k in range(min(n, need)):
                self.items.append((level, a + k * bit_ns, r))
            if len(self.items) >= need:
                break
        self.pos = 0

    def next(self):
        if self.pos >= len(self.items):
            return None
        self.pos += 1
        return self.items[self.pos - 1]


def _decode_frame(runs, first, bit_ns):
    """Decode one frame whose SOF is runs[first]. Returns (frame, next run, must be idle)."""
    frame = Frame(start_ns=runs[first][1])
    bits = _Bits(runs, first, bit_ns)
    bad = frame.violations
    plain = []
    total = None
    crc_start = 10**9
    last, same = None, 0
    cur_run = first

    def truncated(where):
        bad.append(Violation("truncated", where, runs[-1][2], "capture ends inside the frame"))
        return frame, len(runs), True

    while total is None or len(plain) < total or same == STUFF_RUN:
        where = _field_name(len(plain) if total is None or len(plain) < total else total - 1,
                            crc_start)
        item = bits.next()
        if item is None:
            return truncated(where)
        level, t, cur_run = item
        if same == STUFF_RUN:
            if level == last:
                name = "dominant" if level == DOMINANT else "recessive"
                bad.append(Violation("stuff", where, t,
                                     f"six consecutive {name} bits, expected a stuff bit "
                                     f"after the fifth"))
                _audit_timing(runs, first, cur_run, bit_ns, bad)
                return frame, cur_run + 1, True
            frame.stuff_bits += 1
            last, same = level, 1
            continue
        plain.append(level)
        same = same + 1 if level == last else 1
        last = level
        if len(plain) == HEADER_BITS:
            frame.can_id = _to_int(plain[1:12])
            frame.rtr = plain[12]
            if plain[13] == RECESSIVE:
                bad.append(Violation("unsupported", "IDE", t, "extended frame format"))
                return frame, cur_run + 1, True
            if plain[14] == RECESSIVE:
                bad.append(Violation("reserved", "r0", t, "reserved bit is recessive"))
            frame.dlc = _to_int(plain[15:19])
            n_data = 0 if frame.rtr else 8 * min(frame.dlc, 8)
            crc_start = HEADER_BITS + n_data
            total = crc_start + CRC_BITS

    payload = plain[HEADER_BITS:crc_start]
    frame.data = bytes(_to_int(payload[i:i + 8]) for i in range(0, len(payload), 8))
    frame.crc = _to_int(plain[crc_start:])
    frame.crc_expected = crc15(plain[:crc_start])
    if frame.crc != frame.crc_expected:
        bad.append(Violation("crc", "CRC sequence", t,
                             f"received 0x{frame.crc:04X}, computed 0x{frame.crc_expected:04X}"))
    _audit_timing(runs, first, cur_run, bit_ns, bad)

    tail = (["CRC delimiter", "ACK slot", "ACK delimiter"]
            + [f"end of frame bit {i + 1} of {EOF_BITS}" for i in range(EOF_BITS)]
            + [f"intermission bit {i + 1} of {INTERMISSION_BITS}"
               for i in range(INTERMISSION_BITS)])
    for i, where in enumerate(tail):
        item = bits.next()
        if item is None:
            return truncated(where)
        level, t, cur_run = item
        if where == "ACK slot":
            frame.acked = level == DOMINANT
        elif level == DOMINANT:
            bad.append(Violation("form", where, t,
                                 f"dominant, but must be recessive: only {i} of the {len(tail)} "
                                 f"bit times that must follow the CRC sequence had passed"))
            # Could be the SOF of a frame sent too early, so try to decode from here.
            return frame, cur_run, False
    return frame, cur_run + 1, False


def _audit_timing(runs, first, last, bit_ns, bad):
    """Check every complete run first..last. The run that holds the last CRC bit only
    counts if it is dominant: a recessive one continues into the CRC delimiter."""
    worst = []
    for r in range(first, min(last, len(runs) - 2) + 1):
        level, a, b = runs[r]
        if r == last and level == RECESSIVE:
            continue
        n = max(1, round((b - a) / bit_ns))
        if abs((b - a) / n - bit_ns) > MAX_CLOCK_TOLERANCE * bit_ns:
            worst.append((a, b - a, n))
    if worst:
        shown = ", ".join(f"{n} bit(s) in {w:.1f} ns at {a:.1f} ns" for a, w, n in worst[:4])
        bad.append(Violation("timing", "SOF..CRC sequence", worst[0][0],
                             f"bit time is not uniform: nominal {bit_ns:.1f} ns, but {len(worst)} "
                             f"interval(s) are off by more than "
                             f"{100 * MAX_CLOCK_TOLERANCE:.2f} %: {shown}"))


def decode(samples, sample_ns, bit_ns=None):
    """Decode every frame in a list of pin levels taken every `sample_ns`."""
    samples = list(samples)
    runs = _runs(samples, sample_ns)
    if bit_ns is None:
        bit_ns = estimate_bit_ns(runs)
    frames = []
    if bit_ns is None:
        return Result(None, frames)
    r, need_idle = 0, True
    while r < len(runs):
        level, a, _ = runs[r]
        if level == RECESSIVE or r == 0:
            r += 1
            continue
        quiet = a - runs[r - 1][1]
        if need_idle and frames and quiet < (IDLE_BITS - 0.5) * bit_ns:
            r += 1           # still inside a frame that was abandoned after an error
            continue
        frame, nxt, need_idle = _decode_frame(runs, r, bit_ns)
        if not frames and quiet < (IDLE_BITS - 0.5) * bit_ns:
            frame.violations.insert(0, Violation(
                "idle", "before SOF", a, f"only {quiet / bit_ns:.1f} recessive bit times"))
        frames.append(frame)
        r = max(nxt, r + 1)
    return Result(bit_ns, frames)


# ---------------------------------------------------------------------------
# Reference generator
# ---------------------------------------------------------------------------

def frame_bits(can_id, data=b"", rtr=0, dlc=None):
    """Unstuffed SOF..CRC bits of a base-format frame."""
    data = bytes(data)
    dlc = len(data) if dlc is None else dlc
    assert 0 <= can_id < 2**11 and len(data) <= 8 and (not rtr or not data)
    text = f"0{can_id:011b}{rtr}00{dlc:04b}" + "".join(f"{b:08b}" for b in data)
    # Polynomial long division, deliberately not the shift register used by the decoder.
    rest = int(text, 2) << CRC_BITS
    gen = (1 << CRC_BITS) | CRC_POLY
    while rest.bit_length() > CRC_BITS:
        rest ^= gen << (rest.bit_length() - CRC_BITS - 1)
    return [int(c) for c in text + f"{rest:015b}"]


def stuff(bits):
    out = []
    for b in bits:
        out.append(b)
        # out[-5:] includes earlier stuff bits, as the rule requires
        while len(out) >= STUFF_RUN and len(set(out[-STUFF_RUN:])) == 1:
            out.append(1 - out[-1])
    return out


def wire_bits(can_id, data=b"", rtr=0, dlc=None, ack=False):
    """Everything from SOF to the end of the intermission."""
    tail = [1, DOMINANT if ack else RECESSIVE, 1] + [1] * EOF_BITS + [1] * INTERMISSION_BITS
    return stuff(frame_bits(can_id, data, rtr, dlc)) + tail


def waveform(bits, bit_ns, sample_ns, idle_bits=20):
    """Sample `bits`, with idle bus on both sides. `bit_ns` may be one value or one per bit."""
    widths = list(bit_ns) if isinstance(bit_ns, (list, tuple)) else [bit_ns] * len(bits)
    idle = [1] * round(idle_bits * widths[0] / sample_ns)
    out = []
    edge = 0.0
    for level, width in zip(bits, widths):
        edge += width
        out += [level] * (round(edge / sample_ns) - len(out))
    return idle + out + idle
