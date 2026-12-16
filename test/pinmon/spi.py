"""SPI decoder for sampled CS, SCK, MOSI and MISO pins (CPOL/CPHA modes 0-3)."""

from dataclasses import dataclass
from typing import Iterable


@dataclass(frozen=True)
class SPIFrame:
    tx: tuple[int, ...]
    rx: tuple[int, ...]


def decode(samples: Iterable[tuple[int, int, int, int, int]], *, mode: int) -> tuple[SPIFrame, ...]:
    """Decode (time, CS_n, SCK, MOSI, MISO) samples, MSB first."""
    if mode not in range(4):
        raise ValueError(f"invalid SPI mode {mode}")
    points = list(samples)
    if len(points) < 2:
        raise ValueError("SPI trace needs at least two samples")
    cpol, cpha = mode >> 1, mode & 1
    frames: list[SPIFrame] = []
    active = False
    tx_bits: list[int] = []
    rx_bits: list[int] = []
    prev_t, prev_cs, prev_sck, _, _ = points[0]
    for t, cs_n, sck, mosi, miso in points[1:]:
        if t <= prev_t or any(pin not in (0, 1) for pin in (cs_n, sck, mosi, miso)):
            raise ValueError("SPI samples must have increasing time and binary pins")
        if prev_cs and not cs_n:
            if sck != cpol:
                raise ValueError("SPI clock does not idle at CPOL when CS asserts")
            active, tx_bits, rx_bits = True, [], []
        elif not prev_cs and cs_n:
            if active:
                frames.append(_frame(tx_bits, rx_bits))
            active = False
        if active and prev_sck != sck:
            leading = prev_sck == cpol and sck != cpol
            sample_edge = leading if cpha == 0 else not leading
            if sample_edge:
                tx_bits.append(mosi)
                rx_bits.append(miso)
        prev_t, prev_cs, prev_sck = t, cs_n, sck
    if active:
        frames.append(_frame(tx_bits, rx_bits))
    return tuple(frames)


def _frame(tx_bits: list[int], rx_bits: list[int]) -> SPIFrame:
    if len(tx_bits) % 8:
        raise ValueError(f"SPI frame has {len(tx_bits)} sampled bits, not whole bytes")
    def pack(bits):
        return tuple(sum(bit << (7 - i) for i, bit in enumerate(bits[n:n + 8]))
                     for n in range(0, len(bits), 8))
    return SPIFrame(pack(tx_bits), pack(rx_bits))


def validate(samples: Iterable[tuple[int, int, int, int, int]], *, mode: int,
             tx: tuple[int, ...] | None = None, rx: tuple[int, ...] | None = None,
             one_frame: bool = False) -> tuple[SPIFrame, ...]:
    frames = decode(samples, mode=mode)
    if not frames or any(not frame.tx for frame in frames):
        raise ValueError("SPI trace contains no complete clocked byte")
    if one_frame and len(frames) != 1:
        raise ValueError(f"SPI chip select split transfer into {len(frames)} frames")
    got_tx = tuple(byte for frame in frames for byte in frame.tx)
    got_rx = tuple(byte for frame in frames for byte in frame.rx)
    if tx is not None and got_tx != tx:
        raise ValueError(f"SPI MOSI mismatch: got {got_tx}, expected {tx}")
    if rx is not None and got_rx != rx:
        raise ValueError(f"SPI MISO mismatch: got {got_rx}, expected {rx}")
    return frames


def _waveform(mode: int, payload=(0xA5, 0x3C), *, split=False, corrupt=False):
    cpol, cpha = mode >> 1, mode & 1
    out = [(0, 1, cpol, 0, 0)]
    t = 1
    for byte_index, byte in enumerate(payload):
        if split and byte_index:
            out.append((t, 1, cpol, 0, 0)); t += 1
        out.append((t, 0, cpol, 0, 0)); t += 1
        for bit_index in range(8):
            bit = (byte >> (7 - bit_index)) & 1
            if corrupt and byte_index == 0 and bit_index == 0:
                bit ^= 1
            miso = ((0x5A >> (7 - bit_index)) & 1)
            leading = 1 - cpol
            trailing = cpol
            if cpha == 0:
                out.append((t, 0, cpol, bit, miso)); t += 1
                out.append((t, 0, leading, bit, miso)); t += 1
                out.append((t, 0, trailing, bit, miso)); t += 1
            else:
                out.append((t, 0, leading, bit, miso)); t += 1
                out.append((t, 0, trailing, bit, miso)); t += 1
        if split:
            out.append((t, 1, cpol, 0, 0)); t += 1
    out.append((t, 1, cpol, 0, 0))
    return out


def self_test() -> None:
    for mode in range(4):
        good = _waveform(mode)
        frames = validate(good, mode=mode, tx=(0xA5, 0x3C), one_frame=True)
        assert len(frames) == 1 and frames[0].rx == (0x5A, 0x5A)
    try:
        validate(_waveform(0, split=True), mode=0, one_frame=True)
    except ValueError:
        pass
    else:
        raise AssertionError("SPI decoder accepted CS splitting a multi-byte transfer")
    try:
        validate(_waveform(0, corrupt=True), mode=0, tx=(0xA5, 0x3C))
    except ValueError:
        pass
    else:
        raise AssertionError("SPI decoder accepted corrupted MOSI")
    try:
        validate(_waveform(0), mode=2, tx=(0xA5, 0x3C))
    except ValueError:
        pass
    else:
        raise AssertionError("SPI decoder accepted a waveform with the wrong clock polarity")
