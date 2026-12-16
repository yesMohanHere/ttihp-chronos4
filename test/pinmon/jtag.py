"""JTAG TAP pin sampler; TDI/TMS and TDO are sampled on TCK rising edges."""

from dataclasses import dataclass
from typing import Iterable


@dataclass(frozen=True)
class JTAGCapture:
    tdi: tuple[int, ...]
    tms: tuple[int, ...]
    tdo: tuple[int, ...]


def decode(samples: Iterable[tuple[int, int, int, int, int]]) -> JTAGCapture:
    """Decode (time, TCK, TDI, TMS, TDO) pin samples; enforce falling-edge TDO changes."""
    points = list(samples)
    if len(points) < 2:
        raise ValueError("JTAG trace needs at least two samples")
    tdi_bits, tms_bits, tdo_bits = [], [], []
    prev_t, prev_tck, prev_tdo = points[0][0], points[0][1], points[0][4]
    for t, tck, tdi, tms, tdo in points[1:]:
        if t <= prev_t or any(pin not in (0, 1) for pin in (tck, tdi, tms, tdo)):
            raise ValueError("JTAG samples must have increasing time and binary pins")
        if tdo != prev_tdo and tck != 0:
            raise ValueError(f"JTAG TDO changed while TCK high at cycle {t}")
        if not prev_tck and tck:
            tdi_bits.append(tdi)
            tms_bits.append(tms)
            tdo_bits.append(tdo)
        prev_t, prev_tck, prev_tdo = t, tck, tdo
    return JTAGCapture(tuple(tdi_bits), tuple(tms_bits), tuple(tdo_bits))


def _bits(value: int, count: int):
    return tuple((value >> bit) & 1 for bit in range(count))


def _waveform(tdi=0xA5, tms=0x3C, tdo=0x96, *, corrupt=False):
    data = [(0, 0, 0, 0, _bits(tdo, 8)[0])]
    t = 1
    for index in range(8):
        a, b = _bits(tdi, 8)[index], _bits(tms, 8)[index]
        data.append((t, 0, a, b, _bits(tdo, 8)[index])); t += 1
        data.append((t, 1, a, b, _bits(tdo, 8)[index])); t += 1
        if corrupt and index == 0:
            data.append((t, 1, a, b, _bits(tdo, 8)[index + 1])); t += 1
        data.append((t, 0, a, b, _bits(tdo, 8)[index])); t += 1
        if index < 7:
            data.append((t, 0, a, b, _bits(tdo, 8)[index + 1])); t += 1
    return data


def self_test() -> None:
    good = decode(_waveform())
    assert good.tdi == _bits(0xA5, 8)
    assert good.tms == _bits(0x3C, 8)
    assert good.tdo == _bits(0x96, 8)
    try:
        decode(_waveform(corrupt=True))
    except ValueError:
        pass
    else:
        raise AssertionError("JTAG decoder accepted TDO changing while TCK is high")
    missing = decode(_waveform(tdo=0x00))
    assert missing.tdo != _bits(0x96, 8), "JTAG decoder missed corrupted TDO data"
