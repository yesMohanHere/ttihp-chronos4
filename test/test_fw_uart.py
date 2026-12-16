"""Independent, pin-level checks for UART firmware output."""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.uart import decode, self_test

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb

FCLK_HZ = 60_000_000


async def _reset(dut):
    cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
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


async def _transmit(dut, host, baud):
    fw = assemble((ROOT / "firmware/uart_tx.asm").read_text())
    await host.write_imem(0, 0, fw)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << 8)
    await host.write_csr(0, CSR_MAP["PHASE_INC"], round(baud * 65536 / FCLK_HZ))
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

    capture_task = cocotb.start_soon(capture())
    await host.push_tx_fifo(0, [0x55])
    cycles = 85_000 if baud == 9_600 else 15_000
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


@cocotb.test(expect_fail=True)
async def test_F6_uart_9600_baud_accuracy(dut):
    host = await _reset(dut)
    samples = await _transmit(dut, host, 9_600)
    frames = decode(samples, fclk_hz=FCLK_HZ, expected_baud=9_600)
    assert frames and frames[0].value == 0x55, f"UART data mismatch: {frames}"
    error = abs(frames[0].baud_hz - 9_600) / 9_600
    assert error <= 0.02, (
        f"UART baud error {error:.2%}: measured {frames[0].baud_hz:.1f}, expected 9600"
    )
