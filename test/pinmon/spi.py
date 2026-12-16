"""SPI decoder for sampled CS_n, SCK, MOSI and MISO pins (modes 0-3, MSB first).

Rules taken from the SPI mode definition, not from any firmware:

* SCK rests at CPOL while the target is deselected, and is at CPOL when CS_n
  falls and when it rises. No clock edge coincides with a CS_n edge.
* CPHA = 0: data is sampled on the leading SCK edge and launched on the trailing
  one (the first bit is launched by CS_n falling). CPHA = 1: launched on the
  leading edge, sampled on the trailing one.
* Data is stable before the sampling edge, and stays put from that edge until the
  next launching edge (or CS_n rising).
* A frame runs from CS_n falling to CS_n rising and holds whole bytes.

There is no minimum or maximum clock rate: SPI does not define one.
"""

from dataclasses import dataclass
from typing import Iterable

Sample = tuple[int, int, int, int, int]  # (time, CS_n, SCK, MOSI, MISO)


@dataclass(frozen=True)
class SPIFrame:
    tx: tuple[int, ...]
    rx: tuple[int, ...]


def decode(samples: Iterable[Sample], *, mode: int) -> tuple[SPIFrame, ...]:
    """Decode (time, CS_n, SCK, MOSI, MISO) samples; raise ValueError on a violation."""
    if mode not in range(4):
        raise ValueError(f"invalid SPI mode {mode}")
    points = list(samples)
    if len(points) < 2:
        raise ValueError("SPI trace needs at least two samples")
    if any(pin not in (0, 1) for point in points for pin in point[1:]):
        raise ValueError("SPI pins must be 0 or 1")
    if not points[0][1]:
        raise ValueError("SPI trace starts with CS asserted: start of frame not seen")

    cpol, cpha = mode >> 1, mode & 1
    frames: list[SPIFrame] = []
    tx_bits: list[int] = []
    rx_bits: list[int] = []
    holding = False  # between a sampling edge and the next launching edge
    for previous, current in zip(points, points[1:]):
        prev_t, prev_cs, prev_sck, prev_mosi, prev_miso = previous
        t, cs_n, sck, mosi, miso = current
        if t <= prev_t:
            raise ValueError("SPI samples must have increasing time")
        clock_edge = sck != prev_sck

        if cs_n != prev_cs:
            name = "deasserts" if cs_n else "asserts"
            if clock_edge:
                raise ValueError(f"SPI clock edge coincides with CS edge at {t}")
            if sck != cpol:
                raise ValueError(f"SPI clock is not idle at CPOL={cpol} when CS {name} at {t}")
            if cs_n:
                frames.append(_frame(tx_bits, rx_bits))
            tx_bits, rx_bits, holding = [], [], False
            continue
        if cs_n:
            # Before the first frame the clock may still settle to its idle level.
            if clock_edge and frames:
                raise ValueError(f"SPI clock toggles while CS is deasserted at {t}")
            continue

        changed = [name for name, old, new in
                   (("MOSI", prev_mosi, mosi), ("MISO", prev_miso, miso)) if old != new]
        if clock_edge:
            leading = sck != cpol
            holding = leading != bool(cpha)  # True on the sampling edge
            if holding:
                if changed:
                    raise ValueError(f"SPI {changed[0]} changes on the sampling edge at {t}")
                tx_bits.append(mosi)
                rx_bits.append(miso)
        elif holding and changed:
            raise ValueError(
                f"SPI {changed[0]} changes between the sampling and launching edges at {t}")
    if not points[-1][1]:
        raise ValueError("SPI trace ends with CS asserted: frame is not terminated")
    return tuple(frames)


def _frame(tx_bits: list[int], rx_bits: list[int]) -> SPIFrame:
    if not tx_bits or len(tx_bits) % 8:
        raise ValueError(f"SPI frame has {len(tx_bits)} sampled bits, not whole bytes")

    def pack(bits):
        return tuple(sum(bit << (7 - i) for i, bit in enumerate(bits[n:n + 8]))
                     for n in range(0, len(bits), 8))
    return SPIFrame(pack(tx_bits), pack(rx_bits))


def validate(samples: Iterable[Sample], *, mode: int,
             tx: tuple[int, ...] | None = None, rx: tuple[int, ...] | None = None,
             one_frame: bool = False) -> tuple[SPIFrame, ...]:
    """Decode and compare with the expected bytes; raise ValueError on any difference."""
    frames = decode(samples, mode=mode)
    if not frames:
        raise ValueError("SPI trace contains no frame")
    got_tx = tuple(byte for frame in frames for byte in frame.tx)
    got_rx = tuple(byte for frame in frames for byte in frame.rx)
    if tx is not None and got_tx != tuple(tx):
        raise ValueError(f"SPI MOSI mismatch: got {_hex(got_tx)}, expected {_hex(tx)}")
    if one_frame and len(frames) != 1:
        raise ValueError(
            f"SPI chip select deasserted between adjacent bytes: "
            f"observed {len(frames)} CS frames for {len(got_tx)} bytes")
    if rx is not None and got_rx != tuple(rx):
        raise ValueError(f"SPI MISO mismatch: got {_hex(got_rx)}, expected {_hex(rx)}")
    return frames


def modes_on_wire(samples: Iterable[Sample]) -> tuple[int, ...]:
    """Return every mode the controller's pins obey (one, if MOSI has transitions).

    MISO is ignored: the target drives it, for the mode that was asked for.
    """
    points = [(t, cs_n, sck, mosi, 0) for t, cs_n, sck, mosi, _ in samples]
    found = []
    for mode in range(4):
        try:
            if decode(points, mode=mode):
                found.append(mode)
        except ValueError:
            pass
    return tuple(found)


def _hex(values) -> str:
    return "[" + " ".join(f"{value:02X}" for value in values) + "]"


def _to_bits(values) -> list[int]:
    return [(value >> (7 - i)) & 1 for value in values for i in range(8)]


class SPITarget:
    """SPI target for one mode. Call step() once per sample; it returns MISO.

    MISO carries the inverse of the neighbouring reply bit whenever no reply bit is
    due, so a controller that samples one edge too early or too late reads wrong data.
    """

    def __init__(self, mode: int, reply: tuple[int, ...]):
        self._cpol, self._cpha = mode >> 1, mode & 1
        self._reply = _to_bits(reply)
        self._cs_n, self._sck = 1, self._cpol
        self._index = -1
        self._bits: list[int] = []
        self.received: list[int] = []

    def step(self, cs_n: int, sck: int, mosi: int) -> int:
        if cs_n:
            self._index, self._bits = -1, []
        elif self._cs_n:
            self._index = -1 if self._cpha else 0
        elif sck != self._sck:
            if (sck != self._cpol) != bool(self._cpha):
                self._bits.append(mosi)
                if len(self._bits) == 8:
                    self.received.append(int("".join(map(str, self._bits)), 2))
                    self._bits = []
            else:
                self._index += 1
        self._cs_n, self._sck = cs_n, sck
        if self._index < 0:
            return 1 - self._reply[0]
        if self._index >= len(self._reply):
            return 1 - self._reply[-1]
        return self._reply[self._index]


# --- Self-test -----------------------------------------------------------------

_TX, _RX = (0xB1, 0x6C), (0x5C, 0xE3)  # none reads the same in both bit orders


def _waveform(mode: int, *, half: int = 3, tx=_TX, rx=_RX, launch: str = "shift",
              split: bool = False, clocks: int | None = None) -> list[Sample]:
    """Build a master/target waveform from the mode definition.

    launch="shift" is correct. "sample" moves every data change onto the sampling
    edge and "hold" one sample after it. clocks overrides the number of SCK pulses.
    """
    cpol, cpha = mode >> 1, mode & 1
    out: list[Sample] = []

    def emit(cs_n, sck, data, count=half):
        for _ in range(count):
            out.append((len(out), cs_n, sck, *data))

    bits = list(zip(_to_bits(tx), _to_bits(rx)))
    pulses = len(bits) if clocks is None else clocks
    bits += [bits[-1]] * max(0, pulses - len(bits))
    before_first = (1 - bits[0][0], 1 - bits[0][1])
    emit(1, cpol, (0, 0))
    emit(0, cpol, before_first if cpha else bits[0])
    for index in range(pulses):
        bit = bits[index]
        following = bits[index + 1] if index + 1 < len(bits) else bit
        earlier = bits[index - 1] if index else before_first
        if cpha == 0:
            phases = {"shift": ((bit, bit), following),
                      "sample": ((following, following), following),
                      "hold": ((bit, following), following)}[launch]
            emit(0, 1 - cpol, phases[0][0], 1)
            emit(0, 1 - cpol, phases[0][1], half - 1)
            emit(0, cpol, phases[1])
        else:
            lead, first, rest = {"shift": (bit, bit, bit),
                                 "sample": (earlier, bit, bit),
                                 "hold": (bit, bit, following)}[launch]
            emit(0, 1 - cpol, lead)
            emit(0, cpol, first, 1)
            emit(0, cpol, rest, half - 1)
        if split and index % 8 == 7 and index + 1 < pulses:
            emit(1, cpol, (0, 0))
            emit(0, cpol, before_first if cpha else following)
    emit(1, cpol, (0, 0))
    return out


def _must_reject(what: str, reason: str, samples, **kwargs) -> None:
    try:
        validate(samples, **kwargs)
    except ValueError as error:
        assert reason in str(error), f"SPI decoder rejected {what} for the wrong reason: {error}"
    else:
        raise AssertionError(f"SPI decoder accepted {what}")


def self_test() -> None:
    for mode in range(4):
        cpol = mode >> 1
        for half in (1, 2, 3, 50):
            good = _waveform(mode, half=half)
            frames = validate(good, mode=mode, tx=_TX, rx=_RX, one_frame=True)
            assert frames == (SPIFrame(_TX, _RX),)
            # The wrong CPOL or CPHA is rejected by the edge rules alone.
            assert modes_on_wire(good) == (mode,), f"mode {mode} read as {modes_on_wire(good)}"
            target = SPITarget(mode, _RX)
            answered = [(t, cs, sck, mosi, target.step(cs, sck, mosi))
                        for t, cs, sck, mosi, _ in good]
            validate(answered, mode=mode, tx=_TX, rx=_RX, one_frame=True)
            assert tuple(target.received) == _TX

        good = _waveform(mode)
        last_low = max(i for i, point in enumerate(good) if not point[1])
        release = last_low + 1  # index of the sample where CS rises
        _must_reject("data changing on the sampling edge", "changes on the sampling edge",
                     _waveform(mode, launch="sample"), mode=mode)
        _must_reject("data changing right after the sampling edge",
                     "changes between the sampling and launching edges",
                     _waveform(mode, launch="hold"), mode=mode)
        for column, name in ((3, "MOSI"), (4, "MISO")):
            # Only one of the two lines is late, and only for one bit.
            late = _waveform(mode, launch="sample")
            mixed = [tuple(bad[i] if i == column else ok[i] for i in range(5))
                     for ok, bad in zip(good, late)]
            _must_reject(f"late {name}", f"{name} changes on the sampling edge", mixed, mode=mode)
        _must_reject("a frame that never ends", "not terminated", good[:release], mode=mode)
        _must_reject("CS stuck low", "starts with CS asserted",
                     [(t, 0, *rest) for t, _, *rest in good], mode=mode)
        _must_reject("CS stuck high", "contains no frame",
                     [(t, 1, *rest) for t, _, *rest in good], mode=mode)
        _must_reject("a missing clock", "not whole bytes", _waveform(mode, clocks=15), mode=mode)
        _must_reject("an extra clock", "not whole bytes", _waveform(mode, clocks=17), mode=mode)
        _must_reject("CS released between bytes", "observed 2 CS frames for 2 bytes",
                     _waveform(mode, split=True), mode=mode, one_frame=True)
        data = good[last_low][3:]
        _must_reject("CS released with SCK away from idle", "not idle at CPOL",
                     good[:release] + [(release, 0, 1 - cpol, *data),
                                       (release + 1, 1, 1 - cpol, *data)], mode=mode)
        _must_reject("a clock edge together with CS", "coincides with CS edge",
                     good[:release] + [(release, 1, 1 - cpol, *data)], mode=mode)
        _must_reject("clocks while CS is high", "toggles while CS is deasserted",
                     good + [(len(good), 1, 1 - cpol, 0, 0), (len(good) + 1, 1, cpol, 0, 0)],
                     mode=mode)
        _must_reject("a wrong MOSI bit", "MOSI mismatch",
                     _waveform(mode, tx=(0xB1, 0x6D)), mode=mode, tx=_TX)
        _must_reject("a wrong MISO bit", "MISO mismatch",
                     _waveform(mode, rx=(0x5C, 0x63)), mode=mode, rx=_RX)
        _must_reject("LSB-first data", "MOSI mismatch",
                     _waveform(mode, tx=(0x8D, 0x36)), mode=mode, tx=_TX)
