"""I2C checks over timestamped SDA/SCL pin samples (UM10204 timing rules)."""

from dataclasses import dataclass
from typing import Iterable


@dataclass(frozen=True)
class I2CTrace:
    starts: int
    repeated_starts: int
    stops: int
    rising_edges: tuple[int, ...]
    bytes: tuple[int, ...]


def decode(samples: Iterable[tuple[int, int, int]]) -> I2CTrace:
    """Decode (time, SDA, SCL) samples; pin values must be resolved bus values."""
    points = list(samples)
    if len(points) < 2:
        raise ValueError("I2C trace needs at least two samples")
    starts = repeated = stops = 0
    rising: list[int] = []
    bytes_out: list[int] = []
    active = False
    bits: list[int] = []
    prev_t, prev_sda, prev_scl = points[0]
    for t, sda, scl in points[1:]:
        if t <= prev_t or sda not in (0, 1) or scl not in (0, 1):
            raise ValueError("I2C samples must have increasing time and binary pins")
        if prev_scl and scl:
            if prev_sda and not sda:
                starts += 1
                if active:
                    repeated += 1
                active = True
                bits = []
            elif not prev_sda and sda:
                stops += 1
                active = False
                bits = []
        if not prev_scl and scl:
            rising.append(t)
            if active:
                bits.append(sda)
                if len(bits) == 9:
                    value = 0
                    for bit in bits[:8]:
                        value = (value << 1) | bit
                    bytes_out.append(value)
                    bits = []
        prev_t, prev_sda, prev_scl = t, sda, scl
    return I2CTrace(starts, repeated, stops, tuple(rising), tuple(bytes_out))


def validate(samples: Iterable[tuple[int, int, int]], *, fclk_hz: int,
             max_hz: int = 400_000) -> I2CTrace:
    """Require an I2C transfer within Fast-mode timing and clean START/STOP."""
    trace = decode(samples)
    if trace.starts < 1 or trace.stops < 1:
        raise ValueError(f"I2C framing needs START and STOP (starts={trace.starts}, stops={trace.stops})")
    if len(trace.rising_edges) < 2:
        raise ValueError("I2C transfer has fewer than two SCL rising edges")
    periods = [b - a for a, b in zip(trace.rising_edges, trace.rising_edges[1:])]
    fastest = max_hz
    for cycles in periods:
        if cycles <= 0 or fclk_hz > max_hz * cycles:
            fastest = max(fastest, (fclk_hz + cycles - 1) // cycles)
    if fastest > max_hz:
        raise ValueError(f"I2C SCL exceeds Fast-mode {max_hz} Hz: measured up to {fastest} Hz")
    return trace


def _waveform(*, period: int = 600, value: int = 0xA0, include_stop: bool = True):
    out = [(0, 1, 1), (period // 4, 0, 1), (period // 2, 0, 0)]
    t = period // 2
    for bit in [(value >> n) & 1 for n in range(7, -1, -1)] + [1]:
        out.extend(((t + period // 4, bit, 0), (t + period // 2, bit, 1),
                    (t + 3 * period // 4, bit, 1), (t + period, bit, 0)))
        t += period
    if include_stop:
        out.extend(((t + period // 4, 0, 0), (t + period // 2, 0, 1),
                    (t + 3 * period // 4, 1, 1)))
    return out


def self_test() -> None:
    good = _waveform()
    trace = validate(good, fclk_hz=60_000_000)
    assert trace.starts == 1 and trace.stops == 1 and trace.bytes == (0xA0,)
    for bad, reason in ((_waveform(period=20), "rate"),
                        (_waveform(include_stop=False), "framing"),
                        (_waveform(value=0xA1), "data")):
        try:
            result = validate(bad, fclk_hz=60_000_000)
            if reason == "data" and result.bytes != (0xA0,):
                continue
        except ValueError:
            continue
        raise AssertionError(f"I2C decoder accepted corrupted {reason} waveform")
