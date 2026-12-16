"""I2C bus decoder, timing checker and target model, written from NXP UM10204.

Everything here works on resolved (wired-AND) bus levels, as ``(time, SDA, SCL)``
samples with ``time`` in clock cycles. Nothing here knows how the firmware works.

``validate`` is the single entry point for a complete check. It raises one of
three errors, always in this order, so that a caller can tell them apart:

* ``I2CFramingError``  the samples are not a complete, well-formed transfer;
* ``I2CContentError``  well-formed, but not the expected transfer;
* ``I2CTimingError``   the expected transfer, but outside the UM10204 limits.

A transfer is written as text: ``S A0/ACK 10/ACK Sr A1/ACK 96/NACK P``.
"""

from dataclasses import astuple, dataclass, replace
from typing import Iterable, Iterator, Sequence

Sample = tuple[int, int, int]


class I2CError(ValueError):
    """Base class. Not an AssertionError, so cocotb's expect_fail never hides it."""


class I2CFramingError(I2CError):
    pass


class I2CContentError(I2CError):
    pass


class I2CTimingError(I2CError):
    pass


@dataclass(frozen=True)
class Mode:
    name: str
    max_hz: int
    min_ns: dict[str, int]


# UM10204 rev. 7, Table 11. tHD;DAT has a minimum of 0, so it needs no entry.
MODES = {
    "standard": Mode("Standard-mode", 100_000, {
        "tLOW": 4700, "tHIGH": 4000, "tHD;STA": 4000, "tSU;STA": 4700,
        "tSU;DAT": 250, "tSU;STO": 4000, "tBUF": 4700}),
    "fast": Mode("Fast-mode", 400_000, {
        "tLOW": 1300, "tHIGH": 600, "tHD;STA": 600, "tSU;STA": 600,
        "tSU;DAT": 100, "tSU;STO": 600, "tBUF": 1300}),
}


@dataclass(frozen=True)
class I2CByte:
    value: int
    ack: bool  # True when SDA was low on the ninth clock


@dataclass(frozen=True)
class I2CTrace:
    # transfers[i] is one START..STOP; its messages are separated by repeated STARTs.
    transfers: tuple[tuple[tuple[I2CByte, ...], ...], ...]
    # Every measured interval: (UM10204 parameter or "period", cycles).
    intervals: tuple[tuple[str, int], ...]

    @property
    def text(self) -> str:
        return " ".join(
            "S " + " Sr ".join(
                " ".join(f"{b.value:02X}/{'ACK' if b.ack else 'NACK'}" for b in message)
                for message in transfer) + " P"
            for transfer in self.transfers)


def decode(samples: Iterable[Sample]) -> I2CTrace:
    """Decode whole transfers; raise I2CFramingError for anything malformed."""
    points = iter(samples)
    first = next(points, None)
    if first is None:
        raise I2CFramingError("I2C trace is empty")
    prev_t, prev_sda, prev_scl = first
    if (prev_sda, prev_scl) != (1, 1):
        raise I2CFramingError("I2C trace must begin with an idle bus (SDA=SCL=1)")

    transfers: list[tuple[tuple[I2CByte, ...], ...]] = []
    messages: list[tuple[I2CByte, ...]] = []
    current: list[I2CByte] = []
    intervals: list[tuple[str, int]] = []
    bits: list[int] = []
    active = False
    start = None        # time of a (repeated) START whose SCL fall is still to come
    rise = None         # last SCL rise inside this transfer
    fall = 0            # last SCL fall
    sda_change = -1     # last SDA change
    stop = None         # last STOP

    def close_message(what: str, t: int) -> None:
        # SCL has to rise once to make a STOP or repeated START possible. The decoder
        # sees that rise as the first bit of a new byte, hence exactly one bit.
        if len(bits) != 1 or not current:
            clocks = len(bits) or (9 if current else 0)
            raise I2CFramingError(
                f"I2C {what} at t={t} is not on a byte boundary: SDA changed while SCL was "
                f"high, {clocks} clock(s) into a 9-clock group, after "
                f"{len(current)} whole byte(s)")
        messages.append(tuple(current))
        current.clear()
        bits.clear()

    for t, sda, scl in points:
        if t <= prev_t or sda not in (0, 1) or scl not in (0, 1):
            raise I2CFramingError("I2C samples must have increasing time and binary pins")
        sda_changed = sda != prev_sda
        if scl and not prev_scl:
            if sda_changed:
                raise I2CFramingError(f"I2C SDA changed together with the SCL rise at t={t}")
            intervals.append(("tLOW", t - fall))
            if sda_change >= fall:
                intervals.append(("tSU;DAT", t - sda_change))
            if rise is not None:
                intervals.append(("period", t - rise))
            rise = t
            bits.append(sda)
            if len(bits) == 9:
                value = int("".join(map(str, bits[:8])), 2)
                current.append(I2CByte(value, ack=not bits[8]))
                bits.clear()
        elif prev_scl and not scl:
            if not active:
                raise I2CFramingError(f"I2C SCL fell at t={t} without a START before it")
            if start is not None:
                intervals.append(("tHD;STA", t - start))
                start = None
            else:
                intervals.append(("tHIGH", t - rise))
            fall = t
        elif scl and sda_changed and not sda:
            if active:
                close_message("repeated START", t)
                intervals.append(("tSU;STA", t - rise))
            elif stop is not None:
                intervals.append(("tBUF", t - stop))
            active = True
            start = t
        elif scl and sda_changed:
            close_message("STOP", t)
            intervals.append(("tSU;STO", t - rise))
            transfers.append(tuple(messages))
            messages.clear()
            active = False
            rise = None
            stop = t
        if sda_changed:
            sda_change = t
        prev_t, prev_sda, prev_scl = t, sda, scl

    if active:
        raise I2CFramingError(
            f"I2C trace ends inside a transfer, with no STOP: {len(transfers)} complete "
            f"transfer(s), then {sum(map(len, messages)) + len(current)} byte(s) and "
            f"{len(bits)} clock(s)")
    if not transfers:
        raise I2CFramingError("I2C trace has no START")
    return I2CTrace(tuple(transfers), tuple(intervals))


def check_content(trace: I2CTrace, expected: str) -> None:
    """Require exactly the expected STARTs, bytes, ACKs, repeated STARTs and STOPs."""
    if trace.text != expected:
        raise I2CContentError(
            f"I2C transfer differs: expected '{expected}', pins carried '{trace.text}'")


def check_timing(trace: I2CTrace, *, fclk_hz: int, mode: str = "fast") -> None:
    """Check every interval; report the worst case of each violated limit."""
    limits = MODES[mode]
    worst: dict[str, int] = {}
    for name, cycles in trace.intervals:
        worst[name] = min(cycles, worst.get(name, cycles))
    problems = []
    period = worst.pop("period", None)
    if period is None:
        raise I2CTimingError("I2C SCL rate cannot be measured")
    if limits.max_hz * period < fclk_hz:
        problems.append(f"SCL exceeds {limits.name} {limits.max_hz} Hz: measured up to "
                        f"{-(-fclk_hz // period)} Hz")
    for name, minimum in limits.min_ns.items():
        cycles = worst.get(name)
        if cycles is not None and cycles * 1_000_000_000 < minimum * fclk_hz:
            problems.append(f"{name} {cycles * 1_000_000_000 // fclk_hz} ns < {minimum} ns")
    if problems:
        raise I2CTimingError("I2C " + "; ".join(problems))


def validate(samples: Iterable[Sample], expected: str, *, fclk_hz: int,
             mode: str = "fast") -> I2CTrace:
    """Framing, then content, then timing."""
    trace = decode(samples)
    check_content(trace, expected)
    check_timing(trace, fclk_hz=fclk_hz, mode=mode)
    return trace


class I2CTarget:
    """A target at one 7-bit address: ACKs its address and writes, and serves reads.

    Call ``step`` with the bus levels once per clock cycle, then pull SDA low while
    ``pull_low`` is true. SDA changes ``hold`` cycles after SCL falls.
    """

    def __init__(self, address: int, read_data: Sequence[int] = (), hold: int = 2):
        self.address = address
        self.read_data = list(read_data)
        self.hold = hold
        self.pull_low = False
        self.stops = 0
        self._sda = self._scl = 1
        self._role = "idle"     # idle, address, write or read
        self._bits: list[int] = []
        self._out = 0xFF
        self._timer = 0
        self._next = False

    def step(self, sda: int, scl: int) -> None:
        if self._timer:
            self._timer -= 1
            if not self._timer:
                self.pull_low = self._next
        if scl and self._scl and sda != self._sda:
            self._role = "idle" if sda else "address"
            self.stops += sda
            self._bits = []
            self._timer = 0
            self.pull_low = False
        elif scl and not self._scl:
            self._bits.append(sda)
        elif self._scl and not scl:
            self._schedule(self._after_fall())
        self._sda, self._scl = sda, scl

    def _schedule(self, pull_low: bool) -> None:
        self._next = pull_low
        self._timer = self.hold

    def _after_fall(self) -> bool:
        """Choose SDA for the clock that follows this SCL fall."""
        if len(self._bits) == 9:
            nack = self._bits[8]
            address = self._role == "address"
            if address:
                value = int("".join(map(str, self._bits[:8])), 2)
                self._role = "read" if value & 1 else "write"
            self._bits = []
            if nack and (address or self._role == "read"):
                self._role = "idle"
            elif self._role == "read":
                self._out = self.read_data.pop(0) if self.read_data else 0xFF
        if self._role == "read":
            n = len(self._bits)
            return n < 8 and not (self._out >> (7 - n)) & 1
        if len(self._bits) != 8 or self._role == "idle":
            return False
        if self._role == "address":
            return int("".join(map(str, self._bits[:7])), 2) == self.address
        return True


# ---------------------------------------------------------------------------
# Self-test: an ideal controller, clocked cycle by cycle against I2CTarget.
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class _Shape:
    """Controller timing in clock cycles."""
    low: int
    high: int
    hd_sta: int
    su_sta: int
    su_dat: int
    su_sto: int
    buf: int


_FCLK_HZ = 60_000_000
# The fastest legal waveform in 60 MHz cycles: every parameter at its minimum, except
# tHIGH, which fills up the SCL period. Written out rather than computed from MODES, so
# that a wrong number in MODES fails the self-test.
_FASTEST = {
    "standard": _Shape(low=282, high=318, hd_sta=240, su_sta=282, su_dat=15, su_sto=240, buf=282),
    "fast": _Shape(low=78, high=72, hd_sta=36, su_sta=36, su_dat=6, su_sto=36, buf=78),
}
_MIN_HIGH = {"standard": 240, "fast": 36}


def _controller(ops: Sequence[int | str], s: _Shape) -> Iterator[tuple[int, int, int]]:
    """Yield (cycles, SDA, SCL) as released by the controller.

    ops: "S", "Sr", "P", a byte to write, "ACK"/"NACK" to read a byte and answer it,
    or "bits:0101" for raw clocks.
    """
    sda = 1

    def clock_low(value: int) -> Iterator[tuple[int, int, int]]:
        yield s.low - s.su_dat, sda, 0
        yield s.su_dat, value, 0

    yield s.buf, 1, 1
    for op in ops:
        if op == "S":
            yield s.hd_sta, 0, 1
            sda = 0
        elif op == "Sr":
            yield from clock_low(1)
            yield s.su_sta, 1, 1
            yield s.hd_sta, 0, 1
            sda = 0
        elif op == "P":
            yield from clock_low(0)
            yield s.su_sto, 0, 1
            yield s.buf, 1, 1
            sda = 1
        else:
            if isinstance(op, int):
                bits = f"{op:08b}1"
            elif op.startswith("bits:"):
                bits = op[5:]
            else:
                bits = "11111111" + ("0" if op == "ACK" else "1")
            for bit in map(int, bits):
                yield from clock_low(bit)
                yield s.high, bit, 1
                sda = bit


def _waveform(ops: Sequence[int | str], shape: _Shape, *, address: int = 0x50,
              read_data: Sequence[int] = ()) -> list[Sample]:
    target = I2CTarget(address, read_data)
    out: list[Sample] = []
    for cycles, sda, scl in _controller(ops, shape):
        for _ in range(cycles):
            bus = sda & (not target.pull_low)
            out.append((len(out), bus, scl))
            target.step(bus, scl)
    return out


def _toggle_sda(samples: list[Sample], clock: int) -> list[Sample]:
    """Invert SDA for 10 cycles in the middle of one SCL-high phase."""
    rises = [i for i in range(1, len(samples)) if samples[i][2] and not samples[i - 1][2]]
    begin = rises[clock] + 20
    return [(t, sda ^ (begin <= i < begin + 10), scl)
            for i, (t, sda, scl) in enumerate(samples)]


_WRITE = ("S", 0xA0, 0x6B, "P")
_WRITE_TEXT = "S A0/ACK 6B/ACK P"
_READ = ("S", 0xA1, "ACK", "NACK", "P")
_READ_TEXT = "S A1/ACK 96/ACK 3C/NACK P"
_RESTART = ("S", 0xA0, 0x10, "Sr", 0xA1, "NACK", "P")
_RESTART_TEXT = "S A0/ACK 10/ACK Sr A1/ACK 96/NACK P"


def self_test() -> None:
    def rejected(samples: Sequence[Sample], expected: str, error: type[I2CError],
                 *needles: str, mode: str = "fast") -> str:
        try:
            validate(samples, expected, fclk_hz=_FCLK_HZ, mode=mode)
        except I2CError as exc:
            assert type(exc) is error, f"wanted {error.__name__}, got {exc!r}"
            for needle in needles:
                assert needle in str(exc), f"wanted '{needle}' in '{exc}'"
            return str(exc)
        raise AssertionError(f"I2C decoder accepted a bad waveform ({error.__name__} {needles})")

    for mode, shape in _FASTEST.items():

        # Correct transfers, each at the limits of the mode.
        for ops, data, text in ((_WRITE, (), _WRITE_TEXT),
                                (_READ, (0x96, 0x3C), _READ_TEXT),
                                (_RESTART, (0x96,), _RESTART_TEXT),
                                (_WRITE + _WRITE, (), f"{_WRITE_TEXT} {_WRITE_TEXT}"),
                                (("S", 0xA2, "P"), (), "S A2/NACK P")):
            validate(_waveform(ops, shape, read_data=data), text, fclk_hz=_FCLK_HZ, mode=mode)

        # One cycle below each limit: rejected, and for that limit only. One transfer
        # with a repeated START and one after it contain every parameter.
        ops = _RESTART + _WRITE
        text = f"{_RESTART_TEXT} {_WRITE_TEXT}"
        slow = _Shape(*(2 * cycles for cycles in astuple(shape)))
        limits = {"low": "tLOW", "hd_sta": "tHD;STA", "su_sta": "tSU;STA",
                  "su_dat": "tSU;DAT", "su_sto": "tSU;STO", "buf": "tBUF"}
        cases = [(replace(slow, **{field: getattr(shape, field) - 1}), name)
                 for field, name in limits.items()]
        high = _MIN_HIGH[mode]
        validate(_waveform(ops, replace(slow, high=high), read_data=(0x96,)), text,
                 fclk_hz=_FCLK_HZ, mode=mode)
        cases.append((replace(slow, high=high - 1), "tHIGH"))
        cases.append((replace(shape, high=shape.high - 1), "SCL exceeds"))
        for bad, name in cases:
            message = rejected(_waveform(ops, bad, read_data=(0x96,)), text,
                               I2CTimingError, name, mode=mode)
            assert ";" not in message.replace(name, ""), f"only {name} is wrong: {message}"

    fast = _FASTEST["fast"]
    rejected(_waveform(_WRITE, fast), _WRITE_TEXT, I2CTimingError, "SCL exceeds", mode="standard")

    # Gross timing faults whose SCL rate is still legal.
    for bad, name in ((replace(fast, low=149, high=1), "tHIGH 16 ns"),
                      (replace(fast, low=26, high=124), "tLOW 433 ns"),
                      (replace(fast, hd_sta=1), "tHD;STA 16 ns")):
        assert "SCL exceeds" not in rejected(
            _waveform(_WRITE, bad), _WRITE_TEXT, I2CTimingError, name)

    # Broken framing.
    for ops in (("S", "bits:10100", "P"), ("S", "bits:10100010", "P"),
                ("S", 0xA0, "bits:01101", "P"), ("S", 0xA2, "bits:01101011", "P"),
                ("S", 0xA0, "bits:0110", "Sr", 0xA1, "NACK", "P"),
                ("S", "P"), ("S", "Sr", 0xA0, "P")):
        rejected(_waveform(ops, fast), _WRITE_TEXT, I2CFramingError, "byte boundary")
    good = _waveform(_WRITE, fast)
    rejected(_waveform(("S", 0xA0, 0x6B), fast), _WRITE_TEXT, I2CFramingError, "no STOP")
    rejected(good[:len(good) // 3], _WRITE_TEXT, I2CFramingError, "no STOP")
    rejected(_waveform((0xA0, 0x6B, "P"), fast), _WRITE_TEXT, I2CFramingError, "without a START")
    rejected([], _WRITE_TEXT, I2CFramingError, "empty")
    rejected(_waveform((), fast), _WRITE_TEXT, I2CFramingError, "no START")
    rejected(good[fast.buf + 1:], _WRITE_TEXT, I2CFramingError, "idle bus")
    rejected(good[:9] + good[8:], _WRITE_TEXT, I2CFramingError, "increasing time")
    rejected(good[:9] + [(9, 2, 1)] + good[10:], _WRITE_TEXT, I2CFramingError, "binary")
    edge = next(i for i in range(1, len(good)) if good[i][2] and not good[i - 1][2])
    rejected(good[:edge] + [(t, 0, scl) for t, _, scl in good[edge:edge + 5]] + good[edge + 5:],
             _WRITE_TEXT, I2CFramingError, "together with the SCL rise")

    # SDA moves while SCL is high, in each of the 18 clocks.
    for clock in range(18):
        rejected(_toggle_sda(good, clock), _WRITE_TEXT, I2CFramingError,
                 "SDA changed while SCL was high")

    # Well-formed transfers that are not the expected one.
    for ops, text, needle in (
            (("S", 0xA0, 0x6A, "P"), _WRITE_TEXT, "6A/ACK"),
            (("S", 0xA0, "P"), _WRITE_TEXT, "'S A0/ACK P'"),
            (("S", 0xA2, 0x6B, "P"), "S A2/ACK 6B/ACK P", "A2/NACK 6B/NACK"),
            (("S", 0xA1, "ACK", "ACK", "P"), _READ_TEXT, "3C/ACK P"),
            (("S", 0xA0, 0x10, "P", "S", 0xA1, "NACK", "P"), _RESTART_TEXT, "10/ACK P S A1")):
        rejected(_waveform(ops, fast, read_data=(0x96, 0x3C)), text, I2CContentError, needle)
