"""Independent, pin-level checks for firmware I2C output."""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.i2c import decode, self_test

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb


async def _reset(dut):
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
    return host


@cocotb.test()
async def test_i2c_decoder_self_test(dut):
    self_test()


@cocotb.test()
async def test_i2c_write_control(dut):
    host = await _reset(dut)
    fw = assemble((ROOT / "firmware/i2c_controller.asm").read_text())
    await host.write_imem(0, 0, fw)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(
        in_base=0, out_base=0, side_base=0, side_width=2, side_is_oe=1))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 3)
    await host.write_csr(0, CSR_MAP["OE_MASK"], 3)
    dut.uio_in.value = 3
    await host.set_run(1)
    await ClockCycles(dut.clk, 10)
    samples = []
    stop_capture = False

    async def capture():
        cycle = 0
        while not stop_capture:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            oe = int(dut.uio_oe.value)
            samples.append((cycle, 1 - (oe & 1), 1 - ((oe >> 1) & 1)))
            cycle += 1

    capture_task = cocotb.start_soon(capture())
    await host.push_tx_fifo(0, [(0xA0 << 24) | (0x6B << 16)])
    await ClockCycles(dut.clk, 1000)
    stop_capture = True
    await capture_task
    trace = decode(samples)
    assert trace.starts == 1 and trace.stops == 1, f"I2C write framing mismatch: {trace}"
    assert trace.bytes[:2] == (0xA0, 0x6B), f"I2C write data mismatch: {trace.bytes}"


@cocotb.test(expect_fail=True)
async def test_F4_i2c_exceeds_fast_mode_rate(dut):
    host = await _reset(dut)
    fw = assemble((ROOT / "firmware/i2c_controller.asm").read_text())
    await host.write_imem(0, 0, fw)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(
        in_base=0, out_base=0, side_base=0, side_width=2, side_is_oe=1))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 3)
    await host.write_csr(0, CSR_MAP["OE_MASK"], 3)
    dut.uio_in.value = 3
    await host.set_run(1)
    await ClockCycles(dut.clk, 10)
    samples = []
    stop_capture = False

    async def capture():
        cycle = 0
        while not stop_capture:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            oe = int(dut.uio_oe.value)
            samples.append((cycle, 1 - (oe & 1), 1 - ((oe >> 1) & 1)))
            cycle += 1

    capture_task = cocotb.start_soon(capture())
    await host.push_tx_fifo(0, [(0xA0 << 24) | (0x6B << 16)])
    await ClockCycles(dut.clk, 1000)
    stop_capture = True
    await capture_task
    trace = decode(samples)
    periods = [b - a for a, b in zip(trace.rising_edges, trace.rising_edges[1:])]
    fastest_hz = max(60_000_000 // period for period in periods)
    assert fastest_hz <= 400_000, f"I2C SCL exceeds Fast-mode 400000 Hz: measured up to {fastest_hz} Hz"
