"""JTAG shift decoder for sampled TCK, TDI, TMS and TDO pins.

Rules taken from IEEE 1149.1, not from any firmware:

* TDI and TMS are sampled on the rising TCK edge. They must be stable before it and
  must hold until TCK falls again.
* TDO changes only while TCK is low, after the falling edge, and is read on the
  rising edge.
* TCK rests low before the first and after the last pulse.

This checks bit shifting only. It does not follow the TAP controller's states, and
JTAGShiftTarget is a plain shift register, not a TAP.
"""

from dataclasses import dataclass
from typing import Iterable

Sample = tuple[int, int, int, int, int]  # (time, TCK, TDI, TMS, TDO)


@dataclass(frozen=True)
class JTAGCapture:
    tdi: tuple[int, ...]
    tms: tuple[int, ...]
    tdo: tuple[int, ...]


def decode(samples: Iterable[Sample]) -> JTAGCapture:
    """Decode (time, TCK, TDI, TMS, TDO) samples; raise ValueError on a violation."""
    points = list(samples)
    if len(points) < 2:
        raise ValueError("JTAG trace needs at least two samples")
    if any(pin not in (0, 1) for point in points for pin in point[1:]):
        raise ValueError("JTAG pins must be 0 or 1")
    if points[0][1] or points[-1][1]:
        raise ValueError("JTAG trace must start and end with TCK low")
    tdi_bits, tms_bits, tdo_bits = [], [], []
    for previous, current in zip(points, points[1:]):
        prev_t, prev_tck, prev_tdi, prev_tms, prev_tdo = previous
        t, tck, tdi, tms, tdo = current
        if t <= prev_t:
            raise ValueError("JTAG samples must have increasing time")
        if not tck:
            continue
        where = "while TCK is high" if prev_tck else "on the rising TCK edge"
        for name, old, new in (("TDI", prev_tdi, tdi), ("TMS", prev_tms, tms),
                               ("TDO", prev_tdo, tdo)):
            if old != new:
                raise ValueError(f"JTAG {name} changes {where} at {t}")
        if not prev_tck:
            tdi_bits.append(tdi)
            tms_bits.append(tms)
            tdo_bits.append(tdo)
    return JTAGCapture(tuple(tdi_bits), tuple(tms_bits), tuple(tdo_bits))


def validate(samples: Iterable[Sample], *, bits: int, tdi: int, tms: int,
             tdo: int) -> JTAGCapture:
    """Decode and require exactly `bits` TCK pulses carrying these LSB-first values."""
    capture = decode(samples)
    if len(capture.tdi) != bits:
        raise ValueError(f"JTAG trace has {len(capture.tdi)} TCK pulses, expected {bits}")
    for name, got, value in (("TDI", capture.tdi, tdi), ("TMS", capture.tms, tms),
                             ("TDO", capture.tdo, tdo)):
        if got != to_bits(value, bits):
            raise ValueError(f"JTAG {name} mismatch: got {got}, expected {to_bits(value, bits)}")
    return capture


def to_bits(value: int, count: int) -> tuple[int, ...]:
    return tuple((value >> bit) & 1 for bit in range(count))


class JTAGShiftTarget:
    """Shift register that updates TDO only on falling TCK edges.

    Call step() once per sample; it returns TDO. The first bit is already on TDO, and
    the inverse of the last bit follows it, so a controller that reads one edge too
    late gets wrong data.
    """

    def __init__(self, value: int, bits: int):
        self._out = to_bits(value, bits)
        self._out += (1 - self._out[-1],)
        self._index = 0
        self._tck = 0
        self.rising_edges = 0

    def step(self, tck: int) -> int:
        if tck and not self._tck:
            self.rising_edges += 1
        elif self._tck and not tck:
            self._index = min(self._index + 1, len(self._out) - 1)
        self._tck = tck
        return self._out[self._index]


# --- Self-test -----------------------------------------------------------------

_BITS = 8
_EXPECTED = {"bits": _BITS, "tdi": 0xB1, "tms": 0x6C, "tdo": 0x5C}  # none is symmetric


def _waveform(*, half: int = 3, pulses: int = _BITS, tdi=0xB1, tms=0x6C, tdo=0x5C,
              launch: dict[str, str] | None = None) -> list[Sample]:
    """Build a waveform from the standard. Data changes on the falling edge.

    launch moves one line's changes: "rise" onto the rising edge, "high" one sample
    after it.
    """
    lines = {name: to_bits(value, _BITS) + (0,) * 2
             for name, value in (("tdi", tdi), ("tms", tms), ("tdo", tdo))}
    out: list[Sample] = []

    def emit(tck, index, phase, count):
        for _ in range(count):
            pins = []
            for name, bits in lines.items():
                early = (launch or {}).get(name)
                ahead = (early == "rise" and phase in ("rise", "high")
                         or early == "high" and phase == "high")
                pins.append(bits[index + 1] if ahead else bits[index])
            out.append((len(out), tck, *pins))

    for index in range(pulses):
        emit(0, index, "low", half)
        emit(1, index, "rise", 1)
        emit(1, index, "high", half - 1)
    emit(0, pulses, "low", half)
    return out


def _must_reject(what: str, reason: str, samples) -> None:
    try:
        validate(samples, **_EXPECTED)
    except ValueError as error:
        assert reason in str(error), f"JTAG decoder rejected {what} for the wrong reason: {error}"
    else:
        raise AssertionError(f"JTAG decoder accepted {what}")


def self_test() -> None:
    for half in (1, 2, 3, 50):
        good = _waveform(half=half)
        validate(good, **_EXPECTED)
        target = JTAGShiftTarget(_EXPECTED["tdo"], _BITS)
        validate([(t, tck, tdi, tms, target.step(tck)) for t, tck, tdi, tms, _ in good],
                 **_EXPECTED)
        assert target.rising_edges == _BITS

    good = _waveform()
    _must_reject("a missing last TCK pulse", "7 TCK pulses, expected 8", _waveform(pulses=7))
    pulse = [i for i, point in enumerate(good) if point[1]][3:6]  # the second pulse
    _must_reject("a missing TCK pulse in the middle", "7 TCK pulses, expected 8",
                 [(p[0], 0, *p[2:]) if i in pulse else p for i, p in enumerate(good)])
    _must_reject("an extra TCK pulse", "9 TCK pulses, expected 8", _waveform(pulses=9))
    _must_reject("no TCK at all", "0 TCK pulses, expected 8", [(p[0], 0, *p[2:]) for p in good])
    _must_reject("a trace cut during a pulse", "start and end with TCK low", good[:-3])
    _must_reject("inverted TCK", "start and end with TCK low",
                 [(p[0], 1 - p[1], *p[2:]) for p in good])
    for name in ("tdi", "tms", "tdo"):
        line = name.upper()
        _must_reject(f"{line} changing on the rising TCK edge",
                     f"{line} changes on the rising TCK edge", _waveform(launch={name: "rise"}))
        _must_reject(f"{line} changing while TCK is high",
                     f"{line} changes while TCK is high", _waveform(launch={name: "high"}))
        wrong = _EXPECTED[name] ^ 0x10
        _must_reject(f"one wrong {line} bit", f"{line} mismatch", _waveform(**{name: wrong}))
    _must_reject("MSB-first TDI", "TDI mismatch", _waveform(tdi=0x8D))
