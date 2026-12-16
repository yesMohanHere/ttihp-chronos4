"""UART 8N1 decoder operating only on timestamped RX pin samples."""

from dataclasses import dataclass
from statistics import median
from typing import Iterable
from bisect import bisect_right


@dataclass(frozen=True)
class UARTFrame:
    value: int
    start_cycle: int
    baud_hz: float


def decode(samples: Iterable[tuple[int, int]], *, fclk_hz: int,
           expected_baud: int) -> tuple[UARTFrame, ...]:
    """Decode (cycle, RX) samples into 8N1 frames, measuring each bit period."""
    points = list(samples)
    if len(points) < 2 or any(b[0] <= a[0] for a, b in zip(points, points[1:])):
        raise ValueError("UART samples need increasing timestamps")
    if any(level not in (0, 1) for _, level in points):
        raise ValueError("UART pin samples must be binary")
    times = [p[0] for p in points]
    levels = [p[1] for p in points]
    transitions = [(times[i], levels[i]) for i in range(1, len(points))
                   if levels[i] != levels[i - 1]]
    starts = [t for t, level in transitions if level == 0]
    nominal = fclk_hz / expected_baud
    frames: list[UARTFrame] = []
    next_start = -1
    for start in starts:
        if start < next_start:
            continue
        if _level_at(start + nominal / 2, times, levels) != 0:
            continue
        value = 0
        bits = []
        for bit in range(8):
            sample_cycle = start + nominal * (1.5 + bit)
            bit_value = _level_at(sample_cycle, times, levels)
            bits.append(bit_value)
            value |= bit_value << bit
        if _level_at(start + nominal * 9.5, times, levels) != 1:
            raise ValueError(f"UART stop bit is low at cycle {start}")
        expected_levels = [0] + bits + [1]
        period_estimates = []
        for k in range(1, 10):
            if expected_levels[k] == expected_levels[k - 1]:
                continue
            target = start + nominal * k
            edge = min((t for t, _ in transitions if abs(t - target) <= nominal * 0.25),
                       key=lambda t: abs(t - target), default=None)
            if edge is not None and k > 0:
                period_estimates.append((edge - start) / k)
        measured_period = median(period_estimates) if period_estimates else nominal
        frames.append(UARTFrame(value, start, fclk_hz / measured_period))
        next_start = start + nominal * 9.5
    return tuple(frames)


def validate(samples: Iterable[tuple[int, int]], *, fclk_hz: int, expected_baud: int,
             expected: tuple[int, ...] | None = None, tolerance: float = 0.02):
    frames = decode(samples, fclk_hz=fclk_hz, expected_baud=expected_baud)
    if not frames:
        raise ValueError("UART trace contains no complete 8N1 frame")
    values = tuple(frame.value for frame in frames)
    if expected is not None and values != expected:
        raise ValueError(f"UART data mismatch: got {values}, expected {expected}")
    for frame in frames:
        error = abs(frame.baud_hz - expected_baud) / expected_baud
        if error > tolerance:
            raise ValueError(f"UART baud error {error:.2%}: measured {frame.baud_hz:.1f}, expected {expected_baud}")
    return frames


def _level_at(cycle: float, times: list[int], levels: list[int]) -> int:
    index = bisect_right(times, cycle) - 1
    if index < 0:
        return levels[0]
    return levels[index]


def _waveform(value=0x55, *, fclk_hz=60_000_000, baud=9_600,
              stop=1, idle=100):
    period = fclk_hz / baud
    points = [(0, 1), (idle, 0)]
    symbols = [0] + [(value >> bit) & 1 for bit in range(8)] + [stop]
    for boundary in range(1, len(symbols)):
        if symbols[boundary] != symbols[boundary - 1]:
            points.append((round(idle + boundary * period), symbols[boundary]))
    end = round(idle + 10 * period)
    if points[-1][1] != 1:
        points.append((end, 1))
    else:
        points.append((end, 1))
    return points


def self_test() -> None:
    good = _waveform()
    frames = validate(good, fclk_hz=60_000_000, expected_baud=9_600, expected=(0x55,))
    assert frames[0].baud_hz == 9_600
    for bad, reason in ((_waveform(baud=9_155), "rate"),
                        (_waveform(stop=0), "stop"),
                        (_waveform(value=0x54), "data")):
        try:
            validate(bad, fclk_hz=60_000_000, expected_baud=9_600,
                     expected=(0x55,))
        except ValueError:
            continue
        raise AssertionError(f"UART decoder accepted corrupted {reason} waveform")
