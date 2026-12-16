"""JTAG pin-level check with a target that updates TDO on falling TCK edges."""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.jtag import decode, self_test

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb, GADDR_SYNC_EN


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


@cocotb.test()
async def test_jtag_decoder_self_test(dut):
    self_test()


@cocotb.test()
async def test_jtag_target_updates_tdo_on_falling_edge(dut):
    host = await _reset(dut)
    fw = assemble((ROOT / "firmware/jtag_master.asm").read_text())
    await host.write_imem(1, 0, fw)
    await host.write_csr(1, CSR_MAP["PIN_CFG"], pack_pin_cfg(
        in_base=2, out_base=10, side_base=12, side_width=1))
    await host.write_csr(1, CSR_MAP["OUT_MASK"], (1 << 10) | (1 << 11) | (1 << 12))
    await host.write_bus(GADDR_SYNC_EN, [0xFFFB])

    tdo_word = 0x96
    bit_index = 0
    dut.uio_in.value = ((tdo_word >> bit_index) & 1) << 2
    await host.set_run(2)
    samples = []
    prev_tck = 0
    stop_capture = False

    async def tap_model():
        nonlocal bit_index, prev_tck
        cycle = 0
        while not stop_capture:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            pins = int(dut.uo_out.value)
            tdi, tms, tck = (pins >> 3) & 1, (pins >> 4) & 1, (pins >> 5) & 1
            tdo = (int(dut.uio_in.value) >> 2) & 1
            samples.append((cycle, tck, tdi, tms, tdo))
            if prev_tck and not tck:
                bit_index += 1
                if bit_index < 8:
                    dut.uio_in.value = ((tdo_word >> bit_index) & 1) << 2
            prev_tck = tck
            cycle += 1

    task = cocotb.start_soon(tap_model())
    await host.push_tx_fifo(1, [8, 0xA5, 0x3C])
    await ClockCycles(dut.clk, 500)
    stop_capture = True
    await task

    capture = decode(samples)
    assert capture.tdi == tuple((0xA5 >> bit) & 1 for bit in range(8)), (
        f"JTAG TDI mismatch: {capture.tdi}"
    )
    assert capture.tms == tuple((0x3C >> bit) & 1 for bit in range(8)), (
        f"JTAG TMS mismatch: {capture.tms}"
    )
    assert capture.tdo == tuple((tdo_word >> bit) & 1 for bit in range(8)), (
        f"JTAG rising-edge TDO mismatch: {capture.tdo}"
    )
    rx_word = (await host.pop_rx_fifo(1, 1))[0] >> 24
    assert rx_word == tdo_word, f"JTAG firmware captured 0x{rx_word:02X}, expected 0x{tdo_word:02X}"
