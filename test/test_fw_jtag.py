"""JTAG pin-level check with a target that updates TDO on falling TCK edges.

The target is a shift register. TAP controller states are not modelled or checked.
"""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.jtag import JTAGShiftTarget, self_test, validate

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb, GADDR_FIFO_STAT, GADDR_SYNC_EN

# LSB first. No value reads the same in both bit orders.
BITS, TDI, TMS, TDO = 8, 0xB1, 0x6C, 0x5C

# Generous: 8 bits fit even at 100 kHz. Reaching the limit is not an error in itself;
# the assertions then judge whatever is on the pins.
CAPTURE_LIMIT_CYCLES = 10_000
QUIET_CYCLES = 200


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
    await host.write_bus(GADDR_SYNC_EN, [0xFFFB])  # TDO bypasses its synchronizer
    await host.push_tx_fifo(1, [BITS, TDI, TMS])

    target = JTAGShiftTarget(TDO, BITS)
    samples = []

    async def target_and_capture():
        quiet = 0
        for cycle in range(CAPTURE_LIMIT_CYCLES):
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            pins = int(dut.uo_out.value)
            tdi, tms, tck = (pins >> 3) & 1, (pins >> 4) & 1, (pins >> 5) & 1
            tdo = target.step(tck)
            dut.uio_in.value = tdo << 2
            samples.append((cycle, tck, tdi, tms, tdo))
            quiet = quiet + 1 if target.rising_edges >= BITS and not tck else 0
            if quiet == QUIET_CYCLES:
                return

    capture = cocotb.start_soon(target_and_capture())
    await host.set_run(2)
    await capture

    validate(samples, bits=BITS, tdi=TDI, tms=TMS, tdo=TDO)
    status = (await host.read_bus(GADDR_FIFO_STAT))[0] >> 8
    words = 4 if status & 8 else status & 3
    assert words == 1, f"JTAG RX FIFO holds {words} words, expected 1"
    received = (await host.pop_rx_fifo(1, 1))[0] >> (32 - BITS)
    assert received == TDO, f"JTAG firmware captured 0x{received:02X}, target sent 0x{TDO:02X}"
