# SPDX-License-Identifier: Apache-2.0
"""Directed test for RTL defect R6: the trace engine blocks the shared bus while capturing.

Same conventions as test_rtl_defects.py: the defect test states the required behaviour under
`expect_fail=True` until the trace engine is fixed, the controls pass today, and a setup problem
raises HarnessError, which `expect_fail` does not hide. Pins and host SPI only.

Run with:  make -C test COCOTB_TEST_MODULES=test_rtl_trace
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import ClockCycles

from test import reset_dut
from test_rtl_defects import PinMonitor, load, require, run_lengths
from chronos_asm import CSR_MAP, pack_pin_cfg
from chronos_host import GADDR_TRACE

PERIOD = 4   # cycles between toggles: OUT_TOGGLE, one more instruction, 2-cycle taken JMP

BUS_LOOP = """
    movi r3, 0
l:  out_toggle 0
    stw r0, r3, 1
    jmp l
"""
NO_BUS_LOOP = """
    movi r3, 0
l:  out_toggle 0
    nop
    jmp l
"""


async def toggle_intervals(dut, core0_src: str, trace: bool):
    """Let core 0 toggle uo_out[1] and have core 1 trigger a full capture.

    Returns the toggle intervals in clock cycles, (before the trigger, from the trigger on).
    Core 1 uses no bus, and the host only sends STATUS and RUN frames while the pin is recorded,
    which do not use the shared bus either.
    """
    host = await reset_dut(dut)
    await load(host, 0, core0_src)
    await load(host, 1, "trig_trace 1\n halt")
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << 8)
    if trace:
        await host.write_bus(GADDR_TRACE, [1])   # arm, base address 0: the whole 512 words

    await host.set_run(1)
    await ClockCycles(dut.clk, 20)
    mon = PinMonitor(dut).start()
    await ClockCycles(dut.clk, 100)
    split = len(mon.samples)
    await host.set_run(3)

    done = 0
    for _ in range(12):                          # at most about 12,000 cycles
        await ClockCycles(dut.clk, 500)
        status = await host.get_status()
        done = (status >> 18) & 1
        if done or not trace:
            break
    mon.stop()
    require((status >> 5) & 1, "core 1 did not execute TRIG_TRACE")
    require(done == int(trace), f"trace_done={done}, expected {int(trace)}")

    bits = mon.bit(1)
    before = [n for _, n in run_lengths(bits[:split])[1:-1]]
    after = [n for _, n in run_lengths(bits[split:])[1:-1]]
    require(before and after, "the pin did not toggle")
    return before, after


@cocotb.test(expect_fail=True)
async def test_R6_trace_does_not_stall_a_core(dut):
    """A core that uses the shared bus keeps its timing while a trace is captured."""
    before, after = await toggle_intervals(dut, BUS_LOOP, trace=True)
    require(set(before) == {PERIOD}, f"toggle intervals before the trigger: {sorted(set(before))}")
    assert set(after) == {PERIOD}, (
        f"R6 trace blocks the shared bus while capturing: {PERIOD}-cycle toggle stretched to "
        f"{max(after)} cycles (intervals seen: {sorted(set(after))})")


@cocotb.test()
async def test_R6_control_bus_loop_without_trace(dut):
    """The same core program keeps its 4-cycle toggle when the trace engine is not armed."""
    before, after = await toggle_intervals(dut, BUS_LOOP, trace=False)
    assert set(before) | set(after) == {PERIOD}, (
        f"control: toggle intervals {sorted(set(before) | set(after))}, expected [{PERIOD}]")


@cocotb.test()
async def test_R6_control_trace_without_bus_use(dut):
    """During a full capture, a core that does not use the bus keeps its 4-cycle toggle."""
    before, after = await toggle_intervals(dut, NO_BUS_LOOP, trace=True)
    assert set(before) | set(after) == {PERIOD}, (
        f"control: toggle intervals {sorted(set(before) | set(after))}, expected [{PERIOD}]")
