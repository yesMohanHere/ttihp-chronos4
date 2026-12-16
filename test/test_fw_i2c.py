"""Pin-level checks of firmware/i2c_controller.asm against an ACKing I2C target.

Defect F4 has three parts, each with its own test: the SCL rate, reads and repeated
START. The controls next to them use the same harness and passed before the fix too.

How the host asks for a transfer is test *setup*, in ``command`` below; the layout is
documented in the firmware header.
"""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.i2c import (
    I2CContentError, I2CFramingError, I2CTarget, I2CTimingError,
    check_content, decode, self_test, validate,
)

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb, GADDR_FIFO_STAT

FCLK_HZ = 60_000_000
TARGET = 0x50
WRITE, READ = TARGET << 1, TARGET << 1 | 1
READ_BYTE = 0x96
STANDARD_PHASE_INC = 546  # firmware header: time unit of 120 cycles, about 99 kHz

# 2 ms. The longest session here has 54 clocks, which take 0.6 ms at 100 kHz.
LIMIT_CYCLES = 120_000
# A transfer is over when a STOP was seen and the pins then rest for 50 us.
QUIET_CYCLES = 3_000


def command(address: int, data: int, *, more: int = 0, repeated_start: bool = False) -> int:
    """One TX FIFO word: {address and R/W, data, more, 7'b0, repeated_start}.

    ``repeated_start`` asks the firmware to continue with the next command after a
    repeated START instead of a STOP. ``data`` has no meaning for a read. ``more`` is
    the number of further data bytes; a write takes each from its own word, bits 31:24.
    """
    return address << 24 | data << 16 | more << 8 | int(repeated_start)


async def _run(dut, words, *, phase_inc=None, read_data=(READ_BYTE,), stretch=0):
    """Run one firmware session; return (pin samples, words the host received).

    ``phase_inc`` selects the SCL rate (None: the firmware's default). The target holds
    SCL low for ``stretch`` cycles after every falling edge.
    """
    cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
    dut.ena.value = 1
    dut.ui_in.value = 4
    dut.uio_in.value = 3
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    host = ChronosHostCocotb(dut, half_period_cycles=5)
    await host.init_idle()
    await host.write_imem(0, 0, assemble((ROOT / "firmware/i2c_controller.asm").read_text()))
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(
        in_base=0, out_base=0, side_base=0, side_width=2, side_is_oe=1))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 3)
    await host.write_csr(0, CSR_MAP["OE_MASK"], 3)

    if phase_inc is not None:
        await host.write_csr(0, CSR_MAP["PHASE_INC"], phase_inc)

    target = I2CTarget(TARGET, read_data)
    samples = []
    stretch_left = 0
    last_change = 0
    done = False

    async def bus():
        """Wired-AND of the chip, the target and the pull-ups, once per clock."""
        nonlocal last_change, stretch_left
        while not done:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            oe, out = int(dut.uio_oe.value) & 3, int(dut.uio_out.value) & 3
            if oe & out:
                raise I2CFramingError("I2C firmware drives a pin high instead of releasing it")
            sda, scl = int(not (oe & 1 or target.pull_low)), int(not (oe & 2 or stretch_left))
            stretch_left = max(stretch_left - 1, 0)
            if samples and samples[-1][2] and not scl:
                stretch_left = stretch
            if samples and (sda, scl) != samples[-1][1:]:
                last_change = len(samples)
            samples.append((len(samples), sda, scl))
            target.step(sda, scl)
            dut.uio_in.value = scl << 1 | sda

    bus_task = cocotb.start_soon(bus())
    await host.set_run(1)
    await host.push_tx_fifo(0, words)
    begin = len(samples)
    while len(samples) < begin + LIMIT_CYCLES:
        if target.stops and len(samples) > last_change + QUIET_CYCLES:
            break
        await ClockCycles(dut.clk, 100)
    done = True
    await bus_task

    received = []
    # FIFO_STAT bit 2: the RX FIFO of core 0 is empty.
    while not (await host.read_bus(GADDR_FIFO_STAT))[0] & 4:
        received += await host.pop_rx_fifo(0)
    return samples, received


def _assert_valid(samples, expected, *defects):
    """Run the self-tested ``validate``; only the errors in ``defects`` become failures.

    The limits are those of Fast-mode. Standard-mode is slower in every one of them, so
    firmware running at 100 kHz passes too.
    """
    try:
        validate(samples, expected, fclk_hz=FCLK_HZ, mode="fast")
    except defects as exc:
        raise AssertionError(str(exc)) from None


def _assert_rate(samples, nominal_hz):
    """SCL runs at 90 % of the nominal rate or more; ``validate`` checks the maximum."""
    trace = decode(samples)
    periods = sorted(cycles for name, cycles in trace.intervals if name == "period")
    typical_hz = FCLK_HZ / periods[len(periods) // 2]
    assert typical_hz >= 0.9 * nominal_hz, (
        f"I2C SCL runs at {typical_hz:.0f} Hz, far below the nominal {nominal_hz} Hz")


def _assert_received(received, value):
    """The host got the byte, in any byte lane of any word."""
    lanes = [word >> shift & 0xFF for word in received for shift in (0, 8, 16, 24)]
    assert value in lanes, (
        f"I2C read byte 0x{value:02X} never reached the host: "
        f"RX FIFO held {[f'0x{word:08X}' for word in received]}")


@cocotb.test()
async def test_i2c_decoder_self_test(dut):
    self_test()


@cocotb.test()
async def test_i2c_write_control(dut):
    """Control for the rate test: the same write, without the timing check."""
    samples, _ = await _run(dut, [command(WRITE, 0x6B)])
    check_content(decode(samples), "S A0/ACK 6B/ACK P")


@cocotb.test()
async def test_i2c_read_control(dut):
    """Control for both tests below: a write and a read, each with its own STOP.

    Sending 0xFF releases SDA for the whole byte, so even write-only firmware lets the
    target put its data on the bus. This proves the target and decoder on real pins.
    """
    samples, _ = await _run(dut, [command(WRITE, 0x10), command(READ, 0xFF)])
    check_content(decode(samples), "S A0/ACK 10/ACK P S A1/ACK 96/NACK P")


@cocotb.test()
async def test_F4_i2c_exceeds_fast_mode_rate(dut):
    samples, _ = await _run(dut, [command(WRITE, 0x6B)])
    _assert_valid(samples, "S A0/ACK 6B/ACK P", I2CTimingError)


@cocotb.test()
async def test_F4_i2c_read(dut):
    """The controller must release SDA, NACK the last byte and hand it to the host."""
    samples, received = await _run(dut, [command(READ, 0x00)])
    _assert_valid(samples, "S A1/ACK 96/NACK P", I2CContentError, I2CTimingError)
    _assert_received(received, READ_BYTE)


@cocotb.test()
async def test_F4_i2c_repeated_start(dut):
    """Write a register number, then read it back without a STOP in between."""
    samples, received = await _run(
        dut, [command(WRITE, 0x10, repeated_start=True), command(READ, 0xFF)])
    _assert_valid(samples, "S A0/ACK 10/ACK Sr A1/ACK 96/NACK P",
                  I2CContentError, I2CTimingError)
    _assert_received(received, READ_BYTE)


@cocotb.test()
async def test_i2c_standard_mode_100_khz(dut):
    """Every Standard-mode limit, including bus free time and repeated START setup."""
    samples, received = await _run(
        dut, [command(WRITE, 0x10, repeated_start=True), command(READ, 0),
              command(WRITE, 0x6B)], phase_inc=STANDARD_PHASE_INC)
    validate(samples, "S A0/ACK 10/ACK Sr A1/ACK 96/NACK P S A0/ACK 6B/ACK P",
             fclk_hz=FCLK_HZ, mode="standard")
    _assert_rate(samples, 100_000)
    assert received == [0, READ_BYTE << 8, 0], f"RX FIFO held {[hex(w) for w in received]}"


@cocotb.test()
async def test_i2c_multi_byte_read(dut):
    """ACK after every byte but the last; every byte reaches the host in order."""
    data = [0x96, 0x3C, 0xA5]
    samples, received = await _run(dut, [command(READ, 0, more=2)], read_data=data)
    _assert_valid(samples, "S A1/ACK 96/ACK 3C/ACK A5/NACK P")
    _assert_rate(samples, 400_000)
    assert received == [byte << 8 for byte in data], (
        f"target sent {[hex(b) for b in data]}, RX FIFO held {[hex(w) for w in received]}")


@cocotb.test()
async def test_i2c_multi_byte_write(dut):
    samples, received = await _run(
        dut, [command(WRITE, 0x10, more=2), 0x5C << 24, 0xE3 << 24])
    _assert_valid(samples, "S A0/ACK 10/ACK 5C/ACK E3/ACK P")
    assert received == [0], f"RX FIFO held {[hex(w) for w in received]}"


@cocotb.test()
async def test_i2c_address_nack(dut):
    """No target answers: STOP, report it, and drop the data word of that write only."""
    samples, received = await _run(
        dut, [command(0xA2, 0x11, more=1), 0x22 << 24, command(0xA3, 0), command(WRITE, 0x6B)])
    _assert_valid(samples, "S A2/NACK P S A3/NACK P S A0/ACK 6B/ACK P")
    assert received == [2, 2, 0], f"RX FIFO held {[hex(w) for w in received]}"


@cocotb.test()
async def test_i2c_clock_stretching(dut):
    """The target holds SCL low for 5 us in every clock, far longer than the controller."""
    samples, received = await _run(
        dut, [command(WRITE, 0x10, repeated_start=True), command(READ, 0)], stretch=300)
    _assert_valid(samples, "S A0/ACK 10/ACK Sr A1/ACK 96/NACK P")
    lows = [cycles for name, cycles in decode(samples).intervals if name == "tLOW"]
    assert min(lows) >= 300, f"the target did not stretch every clock: {min(lows)} cycles"
    assert received == [0, READ_BYTE << 8], f"RX FIFO held {[hex(w) for w in received]}"
