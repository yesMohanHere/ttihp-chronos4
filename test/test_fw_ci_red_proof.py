"""Temporary CI proof: this module fails on purpose and is removed by the next commit."""

import cocotb
from cocotb.triggers import Timer


@cocotb.test()
async def test_deliberate_failure(dut):
    await Timer(1, unit="us")
    assert False, "deliberate failure to prove that CI turns red"
