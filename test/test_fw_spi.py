"""Independent, pin-level checks for SPI firmware output."""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.spi import self_test, validate, decode

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb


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


async def _run_transfer(dut, host, payload):
    fw = assemble((ROOT / "firmware/spi_master.asm").read_text())
    await host.write_imem(0, 0, fw)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(
        in_base=0, out_base=8, side_base=9, side_width=2))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], (1 << 8) | (1 << 9) | (1 << 10))
    await host.set_run(1)
    await ClockCycles(dut.clk, 10)
    samples = []
    stop_capture = False

    async def capture():
        cycle = 0
        while not stop_capture:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            pins = int(dut.uo_out.value)
            samples.append((cycle, (pins >> 3) & 1, (pins >> 2) & 1,
                            (pins >> 1) & 1, int(dut.uio_in.value) & 1))
            cycle += 1

    capture_task = cocotb.start_soon(capture())
    await host.push_tx_fifo(0, [byte << 24 for byte in payload])
    await ClockCycles(dut.clk, 1000)
    stop_capture = True
    await capture_task
    return samples


@cocotb.test()
async def test_spi_decoder_self_test(dut):
    self_test()


@cocotb.test()
async def test_spi_single_byte_control(dut):
    host = await _reset(dut)
    samples = await _run_transfer(dut, host, (0xA5,))
    frames = validate(samples, mode=0, tx=(0xA5,), one_frame=True)
    assert frames[0].tx == (0xA5,), f"SPI control byte mismatch: {frames[0].tx}"


@cocotb.test(expect_fail=True)
async def test_F5_spi_keeps_cs_asserted_across_bytes(dut):
    host = await _reset(dut)
    samples = await _run_transfer(dut, host, (0xA5, 0x3C))
    frames = decode(samples, mode=0)
    got = tuple(byte for frame in frames for byte in frame.tx)
    assert got == (0xA5, 0x3C), f"SPI bytes mismatch: got {got}"
    assert len(frames) == 1, (
        f"SPI chip select deasserted between adjacent bytes: observed {len(frames)} CS frames for 2 bytes"
    )
