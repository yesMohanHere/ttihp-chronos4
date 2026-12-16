"""Pin-level checks of firmware/i2c_controller.asm against an ACKing I2C target.

Defect F4 has three parts, each with its own expected-fail test: the SCL rate, reads
and repeated START. The controls next to them use the same harness and pass today.

How the host asks for a transfer is test *setup*, in ``command`` below. The firmware
that fixes F4 may need a different command layout, and may change ``command`` to match.
The assertions must stay as they are.

Only AssertionError counts as an expected failure. Anything that is not the listed
defect (no STOP, a cut-off byte, a hang) raises I2CFramingError and turns the test red.
"""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.i2c import (
    I2CContentError, I2CFramingError, I2CTarget, I2CTimingError,
    check_content, check_timing, decode, self_test,
)

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb, GADDR_FIFO_STAT

FCLK_HZ = 60_000_000
TARGET = 0x50
WRITE, READ = TARGET << 1, TARGET << 1 | 1
READ_BYTE = 0x96

# 2 ms. The longest transfer here has 36 clocks, which take 0.4 ms at 100 kHz.
LIMIT_CYCLES = 120_000
# A transfer is over when a STOP was seen and the pins then rest for 50 us.
QUIET_CYCLES = 3_000


def command(address: int, data: int, *, repeated_start: bool = False) -> int:
    """One TX FIFO word: {address and R/W, data, 15'b0, repeated_start}.

    The first two fields are what the firmware documents today. ``repeated_start``
    asks it to continue with the next word after a repeated START instead of a STOP;
    today's firmware ignores that bit. ``data`` has no meaning for a read.
    """
    return address << 24 | data << 16 | int(repeated_start)


async def _run(dut, words):
    """Run one firmware session; return (pin samples, words the host received)."""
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

    target = I2CTarget(TARGET, [READ_BYTE])
    samples = []
    last_change = 0
    done = False

    async def bus():
        """Wired-AND of the chip, the target and the pull-ups, once per clock."""
        nonlocal last_change
        while not done:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            oe, out = int(dut.uio_oe.value) & 3, int(dut.uio_out.value) & 3
            if oe & out:
                raise I2CFramingError("I2C firmware drives a pin high instead of releasing it")
            sda, scl = int(not (oe & 1 or target.pull_low)), int(not oe & 2)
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


def _assert_content(trace, expected):
    try:
        check_content(trace, expected)
    except I2CContentError as exc:
        raise AssertionError(str(exc)) from None


def _assert_timing(trace):
    """Fast-mode limits. Standard-mode is slower in every one, so 100 kHz passes too."""
    try:
        check_timing(trace, fclk_hz=FCLK_HZ, mode="fast")
    except I2CTimingError as exc:
        raise AssertionError(str(exc)) from None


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


@cocotb.test(expect_fail=True)
async def test_F4_i2c_exceeds_fast_mode_rate(dut):
    samples, _ = await _run(dut, [command(WRITE, 0x6B)])
    trace = decode(samples)
    check_content(trace, "S A0/ACK 6B/ACK P")
    _assert_timing(trace)


@cocotb.test(expect_fail=True)
async def test_F4_i2c_read(dut):
    """The controller must release SDA, NACK the last byte and hand it to the host."""
    samples, received = await _run(dut, [command(READ, 0x00)])
    trace = decode(samples)
    _assert_content(trace, "S A1/ACK 96/NACK P")
    _assert_received(received, READ_BYTE)
    _assert_timing(trace)


@cocotb.test(expect_fail=True)
async def test_F4_i2c_repeated_start(dut):
    """Write a register number, then read it back without a STOP in between."""
    samples, received = await _run(
        dut, [command(WRITE, 0x10, repeated_start=True), command(READ, 0xFF)])
    trace = decode(samples)
    _assert_content(trace, "S A0/ACK 10/ACK Sr A1/ACK 96/NACK P")
    _assert_received(received, READ_BYTE)
    _assert_timing(trace)
