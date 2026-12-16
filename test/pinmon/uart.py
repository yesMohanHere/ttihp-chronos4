"""UART 8N1 decoder operating only on timestamped RX pin samples."""

from dataclasses import dataclass
from typing import Iterable
import re


@dataclass(frozen=True)
class UARTFrame:
    value: int
    start_cycle: int
    # Every measured edge as (bit periods after the start edge, cycles after it).
    edges: tuple[tuple[int, int], ...]
    # Baud rate implied by the edge that is furthest from the expected rate.
    baud_hz: float


def decode(samples: Iterable[tuple[int, int]], *, fclk_hz: int,
           expected_baud: int) -> tuple[UARTFrame, ...]:
    """Decode (cycle, RX) samples into 8N1 frames, measuring every edge.

    A sample gives the level from its cycle until the next sample, so the last
    sample must mark the end of the observation, not the last level change.
    """
    points = list(samples)
    if len(points) < 2 or any(b[0] <= a[0] for a, b in zip(points, points[1:])):
        raise ValueError("UART samples need increasing timestamps")
    if any(level not in (0, 1) for _, level in points):
        raise ValueError("UART pin samples must be binary")
    if points[0][1] != 1:
        raise ValueError("UART trace does not begin with an idle line")
    # Levels alternate from idle high, so changes[0], [2], ... are falling edges.
    changes = [b[0] for a, b in zip(points, points[1:]) if a[1] != b[1]]
    end = points[-1][0]
    nominal = fclk_hz / expected_baud
    frames: list[UARTFrame] = []
    i = 0
    while i < len(changes):
        start = changes[i]
        i += 1
        level = 0
        bits = []
        edges = []
        # Between two neighbouring bit centers the line changes exactly once if
        # the bits differ and not at all if they are equal.
        for k in range(10):
            center = start + nominal * (k + 0.5)
            if end < center:
                raise ValueError(f"UART trace ends inside the frame at cycle {start}")
            seen = []
            while i < len(changes) and changes[i] <= center:
                seen.append(changes[i])
                i += 1
            if len(seen) > 1 or (k == 0 and seen):
                raise ValueError(f"UART glitch in bit {k} of the frame at cycle {start}")
            if seen:
                level ^= 1
                edges.append((k, seen[0] - start))
            bits.append(level)
        if bits[9] != 1:
            raise ValueError(f"UART stop bit is low at cycle {start}")
        frame_end = start + nominal * 10
        if i < len(changes) and changes[i] < frame_end:
            edges.append((10, changes[i] - start))  # next start bit cuts the stop bit short
        elif end < frame_end - 1:
            raise ValueError(f"UART trace ends inside the frame at cycle {start}")
        if not edges:
            raise ValueError(f"UART baud rate cannot be measured at cycle {start}")
        value = sum(bit << n for n, bit in enumerate(bits[1:9]))
        rates = [fclk_hz * k / cycles for k, cycles in edges]
        frames.append(UARTFrame(value, start, tuple(edges),
                                max(rates, key=lambda r: abs(r - expected_baud))))
    return tuple(frames)


def validate(samples: Iterable[tuple[int, int]], *, fclk_hz: int, expected_baud: int,
             expected: tuple[int, ...] | None = None, tolerance: float = 0.02,
             edge_slack_cycles: int = 0):
    """Decode, then check the data and the position of every edge.

    An edge may be off by `tolerance` of its distance from the start edge.
    `edge_slack_cycles` adds a fixed allowance for baud rates so high that one
    clock cycle is already a large part of a bit.
    """
    frames = decode(samples, fclk_hz=fclk_hz, expected_baud=expected_baud)
    if not frames:
        raise ValueError("UART trace contains no complete 8N1 frame")
    values = tuple(frame.value for frame in frames)
    if expected is not None and values != expected:
        raise ValueError(f"UART data mismatch: got {values}, expected {expected}")
    for frame in frames:
        for k, cycles in frame.edges:
            ideal = k * fclk_hz / expected_baud
            if abs(cycles - ideal) > tolerance * ideal + edge_slack_cycles:
                measured = fclk_hz * k / cycles
                raise ValueError(
                    f"UART baud error {abs(measured - expected_baud) / expected_baud:.2%}: "
                    f"measured {measured:.1f}, expected {expected_baud} "
                    f"(edge {k} of byte {frame.value:#04x} at cycle {frame.start_cycle})")
    return frames


def _waveform(values=(0x55,), *, fclk_hz=60_000_000, baud=9_600, stop=1, idle=100,
              stop_bits=1.0, tail_bits=2.0, moved=None, glitch=None):
    """Generate 8N1 frames. `moved` = (boundary, bits) displaces that boundary of the
    first frame; `glitch` = (position in bits, cycles) inverts the line for a moment."""
    period = fclk_hz / baud
    levels = []   # (time in bits after the first start edge, level from then on)
    origin = 0.0
    for value in values:
        symbols = [0] + [(value >> bit) & 1 for bit in range(8)] + [stop]
        levels += [(origin + k, symbol) for k, symbol in enumerate(symbols)]
        origin += 9 + stop_bits
        levels.append((origin, 1))
    if moved:
        boundary, shift = moved
        levels[boundary] = (levels[boundary][0] + shift, levels[boundary][1])
    points = [(0, 1)] + [(round(idle + t * period), level) for t, level in levels]
    # A frame that starts right away replaces the idle sample at the same time.
    points = [p for p, after in zip(points, points[1:] + [(None, None)]) if p[0] != after[0]]
    if glitch:
        position, width = glitch
        at = round(idle + position * period)
        level = [lv for t, lv in points if t <= at][-1]
        points = sorted(points + [(at, level ^ 1), (at + width, level)])
    points.append((round(idle + (origin + tail_bits) * period), 1))
    return points


def self_test() -> None:
    clock = {"fclk_hz": 60_000_000, "expected_baud": 9_600}

    # Every byte value decodes, and its baud rate is measured, not assumed.
    for value in range(256):
        for baud in (9_155, 9_500, 9_600, 9_700):
            (frame,) = decode(_waveform((value,), baud=baud), **clock)
            assert frame.value == value, f"decoded {frame.value:#04x} for {value:#04x}"
            assert abs(frame.baud_hz - baud) < 2, f"measured {frame.baud_hz} for {baud} baud"

    good = (0x00, 0xFF, 0x55, 0x80, 0xA3)
    for baud in (9_500, 9_600, 9_700):
        validate(_waveform(good, baud=baud), expected=good, **clock)
    validate(_waveform(good, stop_bits=1.5), expected=good, **clock)

    full = _waveform()
    data_low = _waveform((0x80,))
    bad = {
        "slow, byte 0x55": (_waveform(baud=9_155), r"baud error 4\.6"),
        "slow, byte 0x00": (_waveform((0x00,), baud=9_155), r"baud error 4\.6"),
        "slow, byte 0x80": (_waveform((0x80,), baud=9_155), r"baud error 4\.6"),
        "fast": (_waveform(baud=10_000), r"baud error 4\.1"),
        "one late edge": (_waveform(moved=(4, 0.38)), r"baud error .*edge 4 "),
        "one early edge": (_waveform(moved=(4, -0.38)), r"baud error .*edge 4 "),
        "short stop bit": (_waveform(good, stop_bits=0.75), r"baud error .*edge 10 "),
        "low stop bit": (_waveform(stop=0), r"stop bit is low"),
        "glitch in a data bit": (_waveform((0x00,), glitch=(4.1, 20)), r"glitch in bit 4"),
        "glitch on an idle line": ([(0, 1), (100, 0), (120, 1), (90_000, 1)], r"glitch in bit 0"),
        "trace ends in a data bit": (full[:5], r"ends inside the frame"),
        "trace ends at the stop edge": (data_low[:-2], r"ends inside the frame"),
        "trace ends mid stop bit": (full[:-2] + [(full[0][0] + 100 + 59_500, 1)],
                                    r"ends inside the frame"),
        "trace begins low": ([(0, 0), (100, 1), (90_000, 1)], r"begin with an idle line"),
        "no frame": ([(0, 1), (90_000, 1)], r"no complete 8N1 frame"),
    }
    for name, (waveform, reason) in bad.items():
        try:
            validate(waveform, **clock)
        except ValueError as exc:
            assert re.search(reason, str(exc)), f"{name}: rejected for the wrong reason: {exc}"
        else:
            raise AssertionError(f"UART decoder accepted: {name}")
    for expected in ((0x54,), (0x55, 0x55)):
        try:
            validate(full, expected=expected, **clock)
        except ValueError as exc:
            assert "data mismatch" in str(exc), exc
        else:
            raise AssertionError("UART validator accepted the wrong data")
