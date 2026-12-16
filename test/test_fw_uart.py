"""Independent, pin-level checks for UART firmware output."""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.uart import decode, self_test, validate

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import GADDR_FIFO_STAT, ChronosHostCocotb

FCLK_HZ = 60_000_000
CLK_PS = 16_666


def _baud_csrs(baud):
    """Return (ticks per bit, PHASE_INC). Low rates need several NCO ticks per bit,
    because the 16-bit PHASE_INC is too coarse for one; 0 selects one tick per bit."""
    ticks = 35 if baud == 9_600 else 0
    return ticks, round((ticks or 1) * baud * 65536 / FCLK_HZ)


async def _reset(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PS, unit="ps").start())
    dut.ena.value = 1
    dut.ui_in.value = 4
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    host = ChronosHostCocotb(dut, half_period_cycles=5)
    await host.init_idle()
    return host


async def _transmit(dut, host, baud, data=(0x55,)):
    fw = assemble((ROOT / "firmware/uart_tx.asm").read_text())
    await host.write_imem(0, 0, fw)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << 8)
    ticks, phase_inc = _baud_csrs(baud)
    await host.write_csr(0, CSR_MAP["PHASE_INC"], phase_inc)
    if ticks:  # High rates run with the CSR untouched, as existing users set it up
        await host.write_csr(0, CSR_MAP["WAIT_TMO"], ticks)
    await host.set_run(1)
    await ClockCycles(dut.clk, 10)
    samples = [(0, (int(dut.uo_out.value) >> 1) & 1)]
    stop_capture = False

    async def capture():
        cycle = 0
        last = samples[0][1]
        while not stop_capture:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            level = (int(dut.uo_out.value) >> 1) & 1
            if level != last:
                samples.append((cycle, level))
                last = level
            cycle += 1
        samples.append((cycle, last))  # End of observation

    capture_task = cocotb.start_soon(capture())
    await host.push_tx_fifo(0, list(data))
    cycles = 85_000 if baud == 9_600 else 15_000
    cycles += round((len(data) - 1) * 10.1 * FCLK_HZ / baud)
    await ClockCycles(dut.clk, cycles)
    stop_capture = True
    await capture_task
    return samples


@cocotb.test()
async def test_uart_decoder_self_test(dut):
    self_test()


@cocotb.test()
async def test_uart_115200_control(dut):
    host = await _reset(dut)
    samples = await _transmit(dut, host, 115_200)
    frames = decode(samples, fclk_hz=FCLK_HZ, expected_baud=115_200)
    assert frames and frames[0].value == 0x55, f"UART control byte mismatch: {frames}"
    error = abs(frames[0].baud_hz - 115_200) / 115_200
    assert error <= 0.02, f"UART control baud error too high: {error:.2%}"


@cocotb.test()
async def test_F6_uart_9600_baud_accuracy(dut):
    host = await _reset(dut)
    samples = await _transmit(dut, host, 9_600)
    frames = decode(samples, fclk_hz=FCLK_HZ, expected_baud=9_600)
    assert frames and frames[0].value == 0x55, f"UART data mismatch: {frames}"
    error = abs(frames[0].baud_hz - 9_600) / 9_600
    assert error <= 0.02, (
        f"UART baud error {error:.2%}: measured {frames[0].baud_hz:.1f}, expected 9600"
    )


@cocotb.test()
async def test_F6_uart_tx_9600_back_to_back(dut):
    host = await _reset(dut)
    data = (0x00, 0xFF, 0x80, 0xA3)
    samples = await _transmit(dut, host, 9_600, data)
    validate(samples, fclk_hz=FCLK_HZ, expected_baud=9_600, expected=data)


async def _uart_tx_high_rate(dut, baud):
    host = await _reset(dut)
    data = (0x00, 0xFF, 0x55, 0xA3)
    samples = await _transmit(dut, host, baud, data)
    # A bit is only 30 to 40 cycles long here. Allow one cycle for the NCO, which can
    # only tick on a clock edge, and one for the firmware.
    validate(samples, fclk_hz=FCLK_HZ, expected_baud=baud, expected=data,
             edge_slack_cycles=2)


@cocotb.test()
async def test_uart_tx_1500000_control(dut):
    await _uart_tx_high_rate(dut, 1_500_000)


@cocotb.test()
async def test_uart_tx_2000000_control(dut):
    await _uart_tx_high_rate(dut, 2_000_000)


async def _receive(dut, baud, offset, data=(0x00, 0xFF, 0x55, 0x80, 0xA3, 0x01)):
    """Send `data` back to back at baud * (1 + offset) and return what uart_rx reports."""
    host = await _reset(dut)
    dut.uio_in.value = 1  # Idle line
    fw = assemble((ROOT / "firmware/uart_rx.asm").read_text())
    await host.write_imem(0, 0, fw)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(in_base=0, auto_snap=1))
    ticks, phase_inc = _baud_csrs(baud)
    await host.write_csr(0, CSR_MAP["PHASE_INC"], phase_inc)
    if ticks:
        await host.write_csr(0, CSR_MAP["WAIT_TMO"], ticks)
    await host.set_run(1)
    await ClockCycles(dut.clk, 20)
    bit_ps = FCLK_HZ * CLK_PS / (baud * (1 + offset))

    async def send():
        elapsed = 0
        bit = 0
        for byte in data:
            for level in [0] + [(byte >> n) & 1 for n in range(8)] + [1]:
                dut.uio_in.value = level
                bit += 1
                await Timer(round(bit * bit_ps) - elapsed, unit="ps")
                elapsed = round(bit * bit_ps)

    sender = cocotb.start_soon(send())
    received = []
    # Read well past the last frame, so that a byte too many is seen as well.
    for _ in range(len(data) + 2):
        await Timer(round(10 * bit_ps), unit="ps")
        while not ((await host.read_bus(GADDR_FIFO_STAT))[0] >> 2) & 1:  # Core 0 RX empty
            received += await host.pop_rx_fifo(0)
    await sender
    return tuple(received), data


# An 8N1 receiver that samples mid-bit samples the stop bit 9.5 bit periods after the start
# edge, so it works until sender and receiver differ by 0.5 / 9.5 = 5.3%. The transmitter
# checks here allow 2% at each end of a link, so a receiver must accept 4% in total.
RX_OFFSET = 0.04


@cocotb.test()
async def test_uart_rx_115200_control(dut):
    for offset in (-RX_OFFSET, 0, RX_OFFSET):
        received, sent = await _receive(dut, 115_200, offset)
        assert received == sent, f"UART RX at {offset:+.0%}: got {received}, sent {sent}"


@cocotb.test()
async def test_F6_uart_rx_9600_nominal(dut):
    received, sent = await _receive(dut, 9_600, 0)
    assert received == sent, f"UART RX: got {received}, sent {sent}"


@cocotb.test()
async def test_F6_uart_rx_9600_slow_sender(dut):
    received, sent = await _receive(dut, 9_600, -RX_OFFSET)
    assert received == sent, f"UART RX from a 4% slow sender: got {received}, sent {sent}"


@cocotb.test()
async def test_F6_uart_rx_9600_fast_sender(dut):
    received, sent = await _receive(dut, 9_600, RX_OFFSET)
    assert received == sent, f"UART RX from a 4% fast sender: got {received}, sent {sent}"
