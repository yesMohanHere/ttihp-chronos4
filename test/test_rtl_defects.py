# SPDX-License-Identifier: Apache-2.0
"""Directed tests for the confirmed RTL defects R1-R5, R7, R8, S1 and S2 (R6 is in test_rtl_trace.py).

Every defect has
  * one asserting test, `test_R<n>_...`, that states the REQUIRED behaviour and is marked
    `expect_fail=True` while the defect exists. The change that fixes the defect removes the
    marker and nothing else;
  * a control, `test_R<n>_control_...`, that drives the same harness without the trigger and
    passes on the defective RTL. It shows that the harness itself works.

Only an AssertionError counts as an expected failure in cocotb. Anything that must hold for a
test to mean something (the program assembled as intended, the FIFOs were really filled, ...)
therefore raises HarnessError, which is reported as an error even under `expect_fail`.

Stimulus and observation use only the chip pins and the host SPI port, so the module also runs
on the gate-level netlist. Expected values are written out by hand, not taken from golden_sim.

Run with:  make -C test COCOTB_TEST_MODULES=test_rtl_defects
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

# Importing `test` also puts tools/ on sys.path.
from test import reset_dut
from chronos_asm import CSR_MAP, OP_SHMEM, OP_SYS, assemble, pack_pin_cfg
from chronos_host import (
    GADDR_EVENTS, GADDR_FIFO_STAT, GADDR_RX_FIFO0, GADDR_SYNC_EN, GADDR_TX_FIFO0,
)

SENTINEL = 0xDEAD0000   # Written to result cells first: shared SRAM survives a reset.


class HarnessError(RuntimeError):
    """The test setup did not work, so the result says nothing about the defect."""


def require(cond, msg: str) -> None:
    if not cond:
        raise HarnessError(msg)


# ============================================================================
# Helpers
# ============================================================================
class PinMonitor:
    """Records uo_out once per clock, on the falling edge (settled in RTL and gate level)."""

    def __init__(self, dut):
        self.dut = dut
        self.samples = []
        self._task = None

    async def _run(self):
        while True:
            await FallingEdge(self.dut.clk)
            self.samples.append(int(self.dut.uo_out.value))

    def start(self) -> "PinMonitor":
        self._task = cocotb.start_soon(self._run())
        return self

    def stop(self) -> None:
        self._task.cancel()

    def bit(self, n: int):
        return [(s >> n) & 1 for s in self.samples]


def run_lengths(bits):
    """[0,0,1,1,1] -> [[0,2],[1,3]]. The first and last runs are cut off by the recording."""
    runs = []
    for b in bits:
        if runs and runs[-1][0] == b:
            runs[-1][1] += 1
        else:
            runs.append([b, 1])
    return runs


async def load(host, core: int, prog) -> None:
    """Stop and reset `core`, then load `prog` (source text or words), padded with NOPs."""
    words = assemble(prog) if isinstance(prog, str) else list(prog)
    await host.set_run(0, reset_mask=1 << core)
    await host.write_imem(core, 0, words + [0] * 4)


async def halted(host, core: int) -> int:
    return ((await host.get_status()) >> (4 + core)) & 1


async def fifo_stat(host, core: int) -> dict:
    """The level field has 2 bits, so a full FIFO reads level 0 with full=1."""
    b = ((await host.read_bus(GADDR_FIFO_STAT, 1))[0] >> (8 * core)) & 0xFF
    return {
        "tx_full": (b >> 7) & 1, "tx_empty": (b >> 6) & 1, "tx_level": (b >> 4) & 3,
        "rx_full": (b >> 3) & 1, "rx_empty": (b >> 2) & 1, "rx_level": b & 3,
    }


# ============================================================================
# R1, R2, R3: hardware loops
# ============================================================================
RESULT = 0x1F0
TAIL = f"""
done:
    mov32 r3, {RESULT}
    stw r0, r3, 0
    halt
"""


async def run_loop_cases(dut, cases) -> list:
    """Run each (name, source, expected R0) on core 0; return a description of every mismatch.

    The program leaves its count in R0 and then reaches `done:` (appended here).
    """
    host = await reset_dut(dut)
    wrong = []
    for name, src, expected in cases:
        await load(host, 0, src + TAIL)
        await host.write_bus(RESULT, [SENTINEL])
        await host.set_run(1)
        await ClockCycles(dut.clk, 400)
        is_halted = await halted(host, 0)
        got = (await host.read_bus(RESULT, 1))[0]
        dut._log.info(f"{name}: R0={got} expected={expected} halted={is_halted}")
        if not is_halted:
            wrong.append(f"{name}: core did not halt, expected R0={expected}")
        elif got != expected:
            wrong.append(f"{name}: RTL R0={got}, expected {expected}")
    return wrong


@cocotb.test()
async def test_R1_branch_to_loop_end_keeps_looping(dut):
    """A branch whose target is the loop-end instruction must not leave the loop."""
    wrong = await run_loop_cases(dut, [
        ("conditional skip to loop end, count 5", """
            movi r0, 0
            movi r1, 0
            loop_imm 5, e
            cmpi r1, 0
            jz e
            nop
        e:  addi r0, 1
        """, 5),
        ("jmp to loop end, count 3", """
            movi r0, 0
            loop_imm 3, e
            addi r0, 1
            jmp e
            addi r0, 100
        e:  addi r0, 16
        """, 3 * 17),
        ("skip to a loop end that has a delay, count 5", """
            movi r0, 0
            movi r1, 0
            loop_imm 5, e
            cmpi r1, 0
            jz e
            nop
        e:  addi r0, 1 [3]
        """, 5),
        ("jmp to the end of an infinite loop, left by a branch on pass 6", """
            movi r0, 0
            loop_inf e
            addi r0, 1
            cmpi r0, 6
            jz done
            jmp e
            nop
        e:  nop
            jmp done
        """, 6),
    ])
    assert not wrong, "R1 branch to the loop-end instruction exits the loop: " + "; ".join(wrong)


@cocotb.test()
async def test_R1_control_loops_without_branch_to_end(dut):
    """Loops whose end is reached in sequence, including ends that stall, run `count` times."""
    wrong = await run_loop_cases(dut, [
        ("plain loop, count 5", """
            movi r0, 0
            loop_imm 5, e
            nop
        e:  addi r0, 1
        """, 5),
        ("branch to loop end not taken, count 5", """
            movi r0, 0
            movi r1, 0
            loop_imm 5, e
            cmpi r1, 1
            jz e
            nop
        e:  addi r0, 1
        """, 5),
        ("skip that lands before the loop end, count 5", """
            movi r0, 0
            movi r1, 0
            loop_imm 5, e
            cmpi r1, 0
            jz s
            addi r0, 100
        s:  nop
        e:  addi r0, 1
        """, 5),
        ("loop end stalls on DELAY, count 5", """
            movi r0, 0
            loop_imm 5, e
            nop
        e:  addi r0, 1 [7]
        """, 5),
        ("loop end stalls on a shared bus read, count 5", f"""
            movi r0, 0
            mov32 r3, {RESULT}
            loop_imm 5, e
            addi r0, 1
        e:  ldw r1, r3, 0
        """, 5),
        ("loop end stalls on the NCO tick, count 5", """
            csrwi PHASE_INC, 0
            movi r1, 0
            movhi r1, 0x20
            csrw PHASE_INC, r1
            movi r0, 0
            loop_imm 5, e
            addi r0, 1
        e:  wait_tick
        """, 5),
    ])
    assert not wrong, "control: " + "; ".join(wrong)


@cocotb.test()
async def test_R2_taken_branch_keeps_loop_count(dut):
    """A taken branch just before, or at, the loop end must not use up a loop count."""
    wrong = await run_loop_cases(dut, [
        ("inner DJNZ just before loop end, count 5", """
            movi r0, 0
            loop_imm 5, e
            movi r1, 2
        a:  addi r0, 1
            djnz r1, a
        e:  addi r0, 16
        """, 5 * 18),
        # The end instruction completes without branching at R0 = 1, 3, 4, 5, 6.
        ("loop end is itself a branch, taken once, count 5", """
            movi r0, 0
            loop_imm 5, e
        a:  addi r0, 1
            cmpi r0, 2
        e:  jz a
        """, 6),
        # Leaves at R0 = 2 and re-enters; the loop must still be armed with its full count.
        ("branch out of the loop just before its end, then back in, count 4", """
            movi r0, 0
            loop_imm 4, e
        a:  addi r0, 1
            cmpi r0, 2
            jz x
        e:  nop
            jmp done
        x:  jmp a
        """, 5),
        # RET lands on the loop end, so this one needs the R1 fix as well.
        ("CALL just before loop end, count 3", """
            movi r0, 0
            loop_imm 3, e
            addi r0, 1
            call f
        e:  addi r0, 16
            jmp done
        f:  addi r0, 2
            ret
        """, 3 * 19),
    ])
    assert not wrong, "R2 taken branch just before the loop end uses up a count: " + "; ".join(wrong)


@cocotb.test()
async def test_R2_control_branch_away_from_loop_end(dut):
    """The same loops with the taken branch moved off the loop end, or not taken."""
    wrong = await run_loop_cases(dut, [
        ("inner DJNZ, one instruction before loop end, count 5", """
            movi r0, 0
            loop_imm 5, e
            movi r1, 2
        a:  addi r0, 1
            djnz r1, a
            nop
        e:  addi r0, 16
        """, 5 * 18),
        ("loop end is a branch that is never taken, count 5", """
            movi r0, 0
            loop_imm 5, e
        a:  addi r0, 1
            cmpi r0, 200
        e:  jz a
        """, 5),
        ("branch out and back in, away from loop end, count 4", """
            movi r0, 0
            loop_imm 4, e
        a:  addi r0, 1
            cmpi r0, 2
            jz x
            nop
        e:  nop
            jmp done
        x:  jmp a
        """, 5),
        ("CALL away from loop end, count 3", """
            movi r0, 0
            loop_imm 3, e
            addi r0, 1
            call f
            nop
        e:  addi r0, 16
            jmp done
        f:  addi r0, 2
            ret
        """, 3 * 19),
    ])
    assert not wrong, "control: " + "; ".join(wrong)


@cocotb.test()
async def test_R3_delay_on_loop_keeps_count(dut):
    """DELAY on LOOP must not change how often a 1-instruction body runs."""
    wrong = await run_loop_cases(dut, [
        ("LOOP_8 [3], 1-instruction body", """
            movi r0, 0
            loop_8 e [3]
        e:  addi r0, 1
        """, 8),
        ("LOOP_IMM 2 [1], 1-instruction body", """
            movi r0, 0
            loop_imm 2, e [1]
        e:  addi r0, 1
        """, 2),
        ("LOOP_REG 20 [31], 1-instruction body with a delay", """
            movi r0, 0
            movi r1, 20
            loop_reg r1, e [31]
        e:  addi r0, 1 [2]
        """, 20),
    ])
    assert not wrong, "R3 DELAY on LOOP breaks a 1-instruction loop: " + "; ".join(wrong)


@cocotb.test()
async def test_R3_control_loop_without_delay(dut):
    """1-instruction loops without DELAY on LOOP, longer bodies with it, and counts 0 and 1."""
    wrong = await run_loop_cases(dut, [
        ("LOOP_8, 1-instruction body", """
            movi r0, 0
            loop_8 e
        e:  addi r0, 1
        """, 8),
        ("LOOP_IMM 2, 1-instruction body", """
            movi r0, 0
            loop_imm 2, e
        e:  addi r0, 1
        """, 2),
        ("LOOP_REG 20, 1-instruction body with a delay", """
            movi r0, 0
            movi r1, 20
            loop_reg r1, e
        e:  addi r0, 1 [2]
        """, 20),
        ("LOOP_8, 1-instruction body that uses the shared bus", """
            movi r0, 0
            loop_8 e
        e:  stw_post r1, r0
        """, 8),
        ("LOOP_8 [3], 2-instruction body", """
            movi r0, 0
            loop_8 e [3]
            addi r0, 1
        e:  addi r0, 1
        """, 16),
        ("count 1 with delay", """
            movi r0, 0
            loop_imm 1, e [3]
        e:  addi r0, 1
        """, 1),
        ("count 0 runs the body once", """
            movi r0, 0
            movi r1, 0
            loop_reg r1, e
            addi r0, 1
        e:  addi r0, 16
        """, 17),
    ])
    assert not wrong, "control: " + "; ".join(wrong)


# ============================================================================
# S2: a counted LOOP after LOOP_INF
# ============================================================================
def counted_loop(body: int, count: int = 5) -> str:
    """A counted loop of `body` instructions that adds body * count to R0."""
    return f"loop_imm {count}, e\n" + "addi r0, 1\n" * (body - 1) + "e: addi r0, 1\n"


# Pass 3 of the infinite loop leaves it through a branch, so it is still armed at `out`.
LEAVE_LOOP_INF = """
    movi r0, 0
    loop_inf i
    addi r0, 1
    cmpi r0, 3
    jz out
i:  nop
out: movi r0, 0
"""


async def run_after_stopped_loop_inf(dut, bodies) -> list:
    """Stop core 0 inside an infinite loop and load a counted loop, without a core reset."""
    host = await reset_dut(dut)
    wrong = []
    for body in bodies:
        name = f"stop in LOOP_INF, reload, body {body}"
        await load(host, 0, "loop_inf i\n nop\ni: nop\n halt")
        await host.set_run(1)
        await ClockCycles(dut.clk, 40)
        require(not await halted(host, 0), f"{name}: the infinite loop ended")
        await host.set_run(0)
        await host.write_imem(0, 0, assemble("movi r0, 0\n" + counted_loop(body) + TAIL) + [0] * 4)
        await host.write_csr(0, CSR_MAP["PC_CUR"], 0)
        await host.write_bus(RESULT, [SENTINEL])
        await host.set_run(1)
        await ClockCycles(dut.clk, 200)
        is_halted = await halted(host, 0)
        got = (await host.read_bus(RESULT, 1))[0]
        dut._log.info(f"{name}: R0={got} expected={5 * body} halted={is_halted}")
        if not is_halted:
            wrong.append(f"{name}: core did not halt, expected R0={5 * body}")
        elif got != 5 * body:
            wrong.append(f"{name}: RTL R0={got}, expected {5 * body}")
    return wrong


@cocotb.test()
async def test_S2_counted_loop_replaces_infinite_loop(dut):
    """A new LOOP replaces the old one, so a counted loop after LOOP_INF ends."""
    wrong = await run_loop_cases(dut, [
        (f"LOOP_INF, {how}, counted loop with body {body}",
         LEAVE_LOOP_INF + cancel + counted_loop(body), 5 * body)
        for how, cancel in (("left by a branch", ""), ("LOOP_CANCEL", "loop_cancel\n"))
        for body in (1, 2)
    ])
    wrong += await run_after_stopped_loop_inf(dut, (1, 2))
    assert not wrong, "S2 counted loop after LOOP_INF never ends: " + "; ".join(wrong)


@cocotb.test()
async def test_S2_control_longer_body_after_infinite_loop(dut):
    """The same sequences with a 3-instruction body, and with a core reset in between."""
    wrong = await run_loop_cases(dut, [
        ("infinite loop, then a core reset", LEAVE_LOOP_INF, 0),
        ("counted loop with body 1 after the reset", "movi r0, 0\n" + counted_loop(1), 5),
        ("LOOP_INF, left by a branch, counted loop with body 3",
         LEAVE_LOOP_INF + counted_loop(3), 15),
        ("LOOP_INF, LOOP_CANCEL, counted loop with body 3",
         LEAVE_LOOP_INF + "loop_cancel\n" + counted_loop(3), 15),
    ])
    wrong += await run_after_stopped_loop_inf(dut, (3,))
    assert not wrong, "control: " + "; ".join(wrong)


@cocotb.test()
async def test_loop_replaced_at_the_end_of_another_loop(dut):
    """A LOOP on the end of an armed loop replaces it, and never counts as its own loop end."""
    wrong = await run_loop_cases(dut, [
        ("LOOP on the end of another loop", """
            movi r0, 0
            loop_imm 4, a
            addi r0, 1
        a:  loop_imm 3, b
        b:  addi r0, 16
        """, 1 + 3 * 16),
        ("LOOP [2] on the end of another loop", """
            movi r0, 0
            loop_imm 4, a
            addi r0, 1
        a:  loop_imm 3, b [2]
            addi r0, 16
        b:  nop
        """, 1 + 3 * 16),
        ("LOOP_CANCEL on the end of an infinite loop", """
            movi r0, 0
            loop_inf a
            addi r0, 1
        a:  loop_cancel
            addi r0, 16
        """, 17),
        ("LOOP that names itself as the loop end", """
            movi r0, 0
        a:  loop_imm 3, a
            addi r0, 1
        """, 1),
    ])
    assert not wrong, "LOOP on a loop end: " + "; ".join(wrong)


@cocotb.test()
async def test_loop_control_zero_overhead_timing(dut):
    """Correct loops cost no extra cycles. A loop fix may not change this: firmware relies on it."""
    host = await reset_dut(dut)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << 8)
    cases = [
        ("1-instruction body", "loop_8 e\ne: out_toggle 0", [1] * 7),
        ("2-instruction body", "loop_8 e\n out_toggle 0\ne: nop", [2] * 7),
        ("loop end with [3]", "loop_8 e\n out_toggle 0\ne: nop [3]", [5] * 7),
        ("LOOP [3], 2-instruction body", "loop_8 e [3]\n out_toggle 0\ne: nop", [2] * 7),
    ]
    wrong = []
    for name, src, expected in cases:
        await load(host, 0, src + "\n halt")
        # The core reset in load() clears the pin setup.
        await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
        await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << 8)
        mon = PinMonitor(dut).start()
        await host.set_run(1)
        await ClockCycles(dut.clk, 100)
        mon.stop()
        got = [n for _, n in run_lengths(mon.bit(1))[1:-1]]
        if got != expected:
            wrong.append(f"{name}: cycles between toggles {got}, expected {expected}")
    assert not wrong, "control: " + "; ".join(wrong)


# ============================================================================
# R4: host reads of the RX FIFOs
# ============================================================================
async def fill_rx_fifos(dut):
    """Core 0 pushes 0x11, 0x12 and core 1 pushes 0x21, 0x22 into their RX FIFOs."""
    host = await reset_dut(dut)
    for core in range(2):
        base = 0x10 * (core + 1)
        await load(host, core, f"""
            movi r0, {base + 1}
            push r0
            movi r0, {base + 2}
            push r0
            halt
        """)
    await host.set_run(3)
    await ClockCycles(dut.clk, 60)
    levels = [(await fifo_stat(host, c))["rx_level"] for c in range(2)]
    require(levels == [2, 2], f"RX FIFOs not filled as intended: levels {levels}")
    return host


@cocotb.test()
async def test_R4_rx_fifo_read_pops_one_word_of_one_fifo(dut):
    """Reading core 0's RX FIFO removes exactly one word per SPI frame, and none from core 1."""
    wrong = []

    # One pop. The second core 0 word must survive too, so holding the prefetch address still is
    # not a fix.
    host = await fill_rx_fifos(dut)
    first = (await host.pop_rx_fifo(0, 1))[0]
    lvl = [(await fifo_stat(host, c))["rx_level"] for c in range(2)]
    words1 = await host.pop_rx_fifo(1, 2)
    second = (await host.pop_rx_fifo(0, 1))[0]
    if lvl != [1, 2] or words1 != [0x21, 0x22] or [first, second] != [0x11, 0x12]:
        wrong.append(
            f"after one core 0 read: core 0 level 2 -> {lvl[0]} (expected 1), "
            f"core 1 level 2 -> {lvl[1]} (expected 2); "
            f"core 0 words {[hex(w) for w in (first, second)]} (expected ['0x11', '0x12']), "
            f"core 1 words {[hex(w) for w in words1]} (expected ['0x21', '0x22'])")

    # A frame that clocks out more than one word still pops only one.
    host = await fill_rx_fifos(dut)
    first = (await host.read_bus(GADDR_RX_FIFO0, 2))[0]
    lvl = [(await fifo_stat(host, c))["rx_level"] for c in range(2)]
    if first != 0x11 or lvl != [1, 2]:
        wrong.append(f"after one 2-word frame: first word {first:#x} (expected 0x11), "
                     f"levels {lvl} (expected [1, 2])")

    assert not wrong, "R4 host read of core 0's RX FIFO discards a core 1 word: " + "; ".join(wrong)


@cocotb.test()
async def test_R4_control_core1_first_and_sram_burst(dut):
    """The same FIFOs read core 1 first lose nothing, and shared SRAM bursts work."""
    host = await fill_rx_fifos(dut)
    pattern = [0x01234567, 0x89ABCDEF, 0x0F1E2D3C, 0x4B5A6978]
    await host.write_bus(0x1FC, pattern)
    burst = await host.read_bus(0x1FC, 4)
    assert burst == pattern, f"control: SRAM burst {[hex(w) for w in burst]}"
    levels = [(await fifo_stat(host, c))["rx_level"] for c in range(2)]
    assert levels == [2, 2], f"control: SRAM burst changed the RX FIFO levels to {levels}"

    words1 = await host.pop_rx_fifo(1, 2)
    levels = [(await fifo_stat(host, c))["rx_level"] for c in range(2)]
    words0 = await host.pop_rx_fifo(0, 2)
    assert words1 == [0x21, 0x22], f"control: core 1 words {[hex(w) for w in words1]}"
    assert levels == [2, 0], f"control: levels after emptying core 1: {levels}"
    assert words0 == [0x11, 0x12], f"control: core 0 words {[hex(w) for w in words0]}"


# ============================================================================
# R5: cross-core mailbox (a core writes the other core's TX FIFO)
# ============================================================================
MBOX_DEPTH = 4
MBOX_BUF = 0x100       # received words
MBOX_SCRATCH = 0x040   # receiver's bus traffic while the sender is stalled
MBOX_MARK = 0x050      # written by the program that runs after the host reset
EV_DRAIN = 4           # global event: the host lets the receiver start reading


def mailbox_sender(receiver: int, n: int, gap: int = 0) -> str:
    """Write 1..n to the receiver's mailbox, then halt."""
    return (f"movi r0, 1\n mov32 r3, {GADDR_TX_FIFO0 + receiver}\n"
            + f"stw r0, r3, 0\n addi r0, 1 [{gap}]\n" * n
            + "halt")


def mailbox_receiver(n: int) -> str:
    """Use shared SRAM several times, wait for the host, then read n words from the mailbox.

    More than one access matters: round-robin hands the receiver its first grant for free even if
    the stalled sender then blocks the arbiter.
    """
    return f"""
        movi r3, {MBOX_SCRATCH}
        movi r1, 0xA5
        stw r1, r3, 0
        ldw r2, r3, 0
        addi r2, 1
        stw r2, r3, 1
        ldw r1, r3, 1
        addi r1, 1
        stw r1, r3, 2
        wait_ev_hi {EV_DRAIN}
        mov32 r3, {MBOX_BUF}
        loop_imm {n}, e
        pull r0
    e:  stw_post r0, r3
        halt
    """


async def mailbox_transfer(dut, host, sender: int, n: int) -> list:
    """Send n words while the receiver is not reading, then drain, then test host reset.

    Returns a description of everything that differs from: a full mailbox stalls the sender, the
    receiver can use the bus and drain meanwhile, no word is lost, and host reset frees a stalled
    sender.
    """
    receiver = 1 - sender
    must_stall = n > MBOX_DEPTH
    tag = f"core {sender} -> core {receiver}"
    wrong = []

    await host.write_bus(GADDR_EVENTS, [0])
    await host.write_bus(MBOX_BUF, [SENTINEL] * n)
    await host.write_bus(MBOX_SCRATCH, [SENTINEL] * 3)
    await load(host, receiver, mailbox_receiver(n))
    await load(host, sender, mailbox_sender(receiver, n))

    # 1. Receiver not running: the mailbox fills up.
    await host.set_run(1 << sender)
    await ClockCycles(dut.clk, 100)
    full = (await fifo_stat(host, receiver))["tx_full"]
    require(full, f"{tag}: mailbox not full after {n} writes")
    sender_halted = await halted(host, sender)

    # 2. Receiver uses shared SRAM but does not read yet. Keep the sender's run bit set: clearing
    #    it would drop the stalled instruction.
    await host.set_run(3)
    await ClockCycles(dut.clk, 100)
    scratch = await host.read_bus(MBOX_SCRATCH, 3)
    if scratch != [0xA5, 0xA6, 0xA7]:
        wrong.append(f"{tag}: receiver could not use shared SRAM while the mailbox was full: "
                     f"{[hex(w) for w in scratch]}")
    if (await halted(host, sender)) != sender_halted:
        wrong.append(f"{tag}: sender changed state before the receiver read anything")

    # 3. Drain.
    await host.write_bus(GADDR_EVENTS, [1 << EV_DRAIN])
    await ClockCycles(dut.clk, 200)
    received = [w for w in await host.read_bus(MBOX_BUF, n) if w != SENTINEL]
    if must_stall and sender_halted:
        wrong.append(f"{tag}: {n} sent, {len(received)} received {received}, sender not stalled "
                     f"(halted=1 while the mailbox was full)")
    elif not must_stall and not sender_halted:
        wrong.append(f"{tag}: sender stalled after only {n} writes")
    elif received != list(range(1, n + 1)):
        wrong.append(f"{tag}: {n} sent, {len(received)} received {received}")
    if not await halted(host, sender):
        wrong.append(f"{tag}: sender did not finish after the mailbox was drained")

    # 4. Fill the mailbox again, then reset only the sender and run something else on it.
    await load(host, receiver, mailbox_receiver(n))
    await load(host, sender, mailbox_sender(receiver, n))
    await host.set_run(1 << sender)
    await ClockCycles(dut.clk, 100)
    if (await halted(host, sender)) != sender_halted:
        wrong.append(f"{tag}: the second transfer stalled differently from the first")
    await host.write_bus(MBOX_MARK, [SENTINEL])
    await load(host, sender, f"movi r3, {MBOX_MARK}\n movi r0, 0x5A\n stw r0, r3, 0\n halt")
    await host.set_run(1 << sender)
    await ClockCycles(dut.clk, 60)
    mark = (await host.read_bus(MBOX_MARK, 1))[0]
    if mark != 0x5A or not await halted(host, sender):
        wrong.append(f"{tag}: host reset did not recover the sender, marker {mark:#x}")
    return wrong


@cocotb.test()
async def test_R5_write_to_full_mailbox_stalls_sender(dut):
    """Writing to a full mailbox stalls the sender until there is room. No word is lost."""
    host = await reset_dut(dut)
    wrong = []
    for sender in (1, 0):
        wrong += await mailbox_transfer(dut, host, sender, n=8)
    assert not wrong, "R5 mailbox write to a full FIFO is silently dropped: " + "; ".join(wrong)


@cocotb.test()
async def test_R5_control_mailbox_not_overfilled(dut):
    """Exactly filling the mailbox does not stall; 8 words arrive if the receiver keeps up."""
    host = await reset_dut(dut)
    wrong = []
    for sender in (1, 0):
        wrong += await mailbox_transfer(dut, host, sender, n=MBOX_DEPTH)

        receiver = 1 - sender
        await host.write_bus(MBOX_BUF, [SENTINEL] * 8)
        await host.write_bus(GADDR_EVENTS, [1 << EV_DRAIN])
        await load(host, receiver, mailbox_receiver(8))
        await load(host, sender, mailbox_sender(receiver, 8, gap=15))
        await host.set_run(3)
        await ClockCycles(dut.clk, 300)
        received = await host.read_bus(MBOX_BUF, 8)
        done = [await halted(host, c) for c in (sender, receiver)]
        if received != list(range(1, 9)) or done != [1, 1]:
            wrong.append(f"core {sender} -> core {receiver}, paced: received {received}, "
                         f"halted [sender, receiver] = {done}")
    assert not wrong, "control: " + "; ".join(wrong)


# ============================================================================
# R7: reserved SHMEM sub-operations 0x6..0xF
# ============================================================================
R7_TARGET = 0x060      # addressed by the operation under test; must not change
R7_RESULT = 0x100
R7_DELAY = 5


def reserved_op_program(op: int, sub: int, flags: int):
    """Surround three copies of {op, sub} with state that any side effect would disturb.

    The LDB lines only mark where the instruction goes: op and sub are patched, while registers,
    immediate, side-set, AUX and DELAY stay. They address shared SRAM, core 0's own mailbox
    (0x200) and core 0's RX FIFO (0x204). `flags`=1 enters them with Z=C=1, 0 with Z=C=0.
    """
    words = assemble(f"""
        movi r0, 0x77
        push r0
        movi r1, {R7_TARGET}
        mov32 r2, {GADDR_TX_FIFO0}
        mov32 r3, {R7_RESULT}
        mov32 r0, {0xFFFFFFFF if flags else 1}
        addi r0, 1                          // Z and C; R0 = 0 or 2
        movhi r0, 0x5A                      // MOVHI leaves the flags alone
        out_pin 0, 1
        ldb r0, r1, 0 side(1) aux(ev) [{R7_DELAY}]
        out_pin 0, 0
        ldb r0, r2, 0
        ldb r0, r2, {GADDR_RX_FIFO0 - GADDR_TX_FIFO0}
        stw r0, r3, 0                       // STW leaves the flags alone
        stw r1, r3, 1
        stw r2, r3, 2
        stw r3, r3, 3
        bit_clr r0, 1
        jnz nz
        bit_set r0, 4
    nz: jnc nc
        bit_set r0, 5
    nc: stw r0, r3, 4
        halt
    """)
    marks = [i for i, w in enumerate(words) if (w >> 24) == ((OP_SHMEM << 4) | 0x4)]
    require(len(marks) == 3, f"expected 3 instructions to patch, found {len(marks)}")
    for i in marks:
        words[i] = (words[i] & 0x00FFFFFF) | (op << 28) | (sub << 24)
    r0 = 0x5A00 if flags else 0x5A02
    expected = [r0, R7_TARGET, GADDR_TX_FIFO0, R7_RESULT, 0x5A30 if flags else 0x5A00]
    return words, expected


async def check_no_op(dut, host, op: int, sub: int, flags: int) -> list:
    """Run the program above; return everything that is not 'no-op that honours DELAY,
    side-set and AUX'."""
    words, expected = reserved_op_program(op, sub, flags)
    target = [0x13579BDF, 0x2468ACE0]
    await load(host, 0, words)
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8, side_base=9, side_width=1))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 3 << 8)
    await host.write_bus(GADDR_EVENTS, [0])
    await host.write_bus(R7_TARGET, target)
    await host.write_bus(R7_RESULT, [SENTINEL] * 5)

    mon = PinMonitor(dut).start()
    await host.set_run(1)
    await ClockCycles(dut.clk, 150)
    mon.stop()

    # A hang must end in an assertion, not in a timeout, hence the fixed wait above.
    if not await halted(host, 0):
        return ["core never halts"]

    wrong = []
    result = await host.read_bus(R7_RESULT, 5)
    if result[:4] != expected[:4]:
        wrong.append(f"R0-R3 {[hex(w) for w in result[:4]]}, "
                     f"expected {[hex(w) for w in expected[:4]]}")
    if result[4] != expected[4]:
        wrong.append(f"flags (bit 4 = Z, bit 5 = C) {result[4]:#x}, expected {expected[4]:#x}")
    if (await host.read_bus(R7_TARGET, 2)) != target:
        wrong.append("shared SRAM was written")
    stat = await fifo_stat(host, 0)
    if not stat["tx_empty"]:
        wrong.append("a word was pushed into the mailbox")
    if stat["rx_level"] != 1:
        wrong.append(f"RX FIFO level {stat['rx_level']}, expected 1")
    elif (await host.pop_rx_fifo(0, 1)) != [0x77]:
        wrong.append("RX FIFO content changed")
    events = (await host.read_bus(GADDR_EVENTS, 1))[0]
    if events != 1:
        wrong.append(f"AUX event ignored or repeated: events {events:#x}, expected 0x1")
    high = [n for level, n in run_lengths(mon.bit(1)) if level]
    if high != [1 + 1 + R7_DELAY]:
        wrong.append(f"marker pin high for {high} cycles, expected [{2 + R7_DELAY}]")
    # Pin 0 rises one cycle before the side-set of the instruction under test.
    rise = [bits.index(1) if 1 in bits else None for bits in (mon.bit(1), mon.bit(2))]
    if None in rise or rise[1] - rise[0] != 1:
        wrong.append(f"side-set pin rises at {rise[1]}, marker pin at {rise[0]}, expected +1")
    return wrong


@cocotb.test()
async def test_R7_reserved_shmem_is_a_no_op(dut):
    """SHMEM sub-ops 0x6-0xF retire as a no-op and honour DELAY, side-set and AUX."""
    host = await reset_dut(dut)
    wrong = {}
    for sub in range(0x6, 0x10):
        diffs = await check_no_op(dut, host, OP_SHMEM, sub, flags=sub & 1)
        if diffs:
            wrong[sub] = ", ".join(diffs)
    assert not wrong, "R7 reserved SHMEM sub-ops hang or misbehave: " + "; ".join(
        f"sub {sub:#x}: {text}" for sub, text in wrong.items())


@cocotb.test()
async def test_R7_control_nop_in_same_program(dut):
    """The same program with NOP in place of the reserved operation."""
    host = await reset_dut(dut)
    for flags in (0, 1):
        diffs = await check_no_op(dut, host, OP_SYS, 0x0, flags)
        assert not diffs, f"control, Z=C={flags}: " + ", ".join(diffs)


# ============================================================================
# R8: the synchronizer bypass
# ============================================================================
async def pin_response(dut, sync_en: int) -> int:
    """Clock edges from a change on uio_in[0] until core 0 answers on uo_out[1]."""
    host = await reset_dut(dut)
    await load(host, 0, "wait_high 0\n out_pin 0, 1\n halt")
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(in_base=0, out_base=8))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << 8)
    await host.write_bus(GADDR_SYNC_EN, [sync_en])
    await host.set_run(1)
    await ClockCycles(dut.clk, 20)
    await FallingEdge(dut.clk)
    dut.uio_in.value = 1
    for edges in range(1, 20):
        await FallingEdge(dut.clk)
        if (int(dut.uo_out.value) >> 1) & 1:
            return edges
    raise HarnessError(f"no answer to the pin change with sync_en={sync_en:#x}")


@cocotb.test()
async def test_R8_bypass_selects_one_flop(dut):
    """Clearing a sync_en bit saves one of the two synchronizer flops, not both."""
    # One edge for WAIT_HIGH and one for OUT_PIN, after the flops in front of the core.
    got = {n: await pin_response(dut, en) for n, en in ((2, 0xFFFF), (1, 0xFFFE))}
    assert got == {2: 4, 1: 3}, f"R8 clock edges from pin to pin, by number of flops: {got}"


# ============================================================================
# S1: CSR reads
# ============================================================================
# Values that fit the register. CRC_INIT and CRC_XOR are stored as 1 bit and read back as 32.
CSR_PATTERNS = {
    "PIN_CFG": (0x15555555, 0x0AAAAAAA), "OUT_MASK": (0x5555, 0x2AAA), "OE_MASK": (0x55, 0xAA),
    "PHASE_INC": (0x1234, 0xEDCB), "WAIT_TMO": (0x555, 0xAAA),
    "CRC_POLY": (0x01234567, 0x89ABCDEF), "CRC_INIT": (0, 0xFFFFFFFF), "CRC_XOR": (0, 0xFFFFFFFF),
    "CRC_CFG": (0x555, 0xAAA), "CRC_VAL": (0x76543210, 0xFEDCBA98), "SHIFTER_CNT": (0x555, 0xAAA),
    "PC_CUR": (0x04, 0xA5),
}


@cocotb.test()
async def test_S1_csr_read_returns_the_current_value(dut):
    """Reading a CSR right after writing the same CSR returns the new value, for host and core."""
    host = await reset_dut(dut)
    wrong = []
    for name, values in CSR_PATTERNS.items():
        for value in values:
            await host.write_csr(0, CSR_MAP[name], value)
            got = await host.read_csr(0, CSR_MAP[name])
            if got != value:
                wrong.append(f"host {name}: wrote {value:#x}, read {got:#x}")

    # CSRW and CSRR of one register follow each other, so the CSR index does not change.
    for name in ("PHASE_INC", "CRC_POLY", "SHIFTER_CNT"):
        for value in CSR_PATTERNS[name]:
            await load(host, 0, f"mov32 r0, {value}\n csrw {name}, r0\n csrr r1, {name}\n"
                                f"mov32 r3, {RESULT}\n stw r1, r3, 0\n halt")
            await host.write_bus(RESULT, [SENTINEL])
            await host.set_run(1)
            await ClockCycles(dut.clk, 40)
            require(await halted(host, 0), f"core did not halt after CSRR {name}")
            got = (await host.read_bus(RESULT, 1))[0]
            if got != value:
                wrong.append(f"core {name}: wrote {value:#x}, read {got:#x}")
    assert not wrong, "S1 CSR read returns a stale value: " + "; ".join(wrong)


@cocotb.test()
async def test_S1_control_other_csr_read_in_between(dut):
    """The same host accesses with a read of another CSR in between."""
    host = await reset_dut(dut)
    names = list(CSR_PATTERNS)
    for i, (name, values) in enumerate(CSR_PATTERNS.items()):
        for value in values:
            await host.write_csr(0, CSR_MAP[name], value)
            await host.read_csr(0, CSR_MAP[names[i - 1]])
            got = await host.read_csr(0, CSR_MAP[name])
            assert got == value, f"control, host {name}: wrote {value:#x}, read {got:#x}"


# ============================================================================
# 24-bit NCO
# ============================================================================
def tick_distances(phase_inc: int, start: int, n: int) -> list:
    """Cycles between the NCO start and tick 1, tick 1 and 2, ...

    In cycle c the phase is start + c * inc + floor((c - 1) * frac / 256), in units of 1/65536 of
    a tick period: carries out of the fraction count one cycle later.
    """
    inc, frac = phase_inc & 0xFFFF, phase_inc >> 16
    ticks, c = [0], 0
    while len(ticks) <= n:
        c += 1
        if start + c * inc + (c - 1) * frac // 256 >= len(ticks) << 16:
            ticks.append(c)
    return [b - a for a, b in zip(ticks, ticks[1:])]


async def nco_mismatches(dut, cases) -> list:
    """Toggle uo_out[1] on every tick and compare the distances with tick_distances()."""
    host = await reset_dut(dut)
    wrong = []
    for phase_inc, init, start in cases:
        await load(host, 0, f"out_toggle 0\n {init}\nl: wait_tick\n out_toggle 0\n jmp l")
        await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
        await host.write_csr(0, CSR_MAP["OUT_MASK"], 1 << 8)
        await host.write_csr(0, CSR_MAP["PHASE_INC"], phase_inc)
        await host.read_csr(0, CSR_MAP["CRC_POLY"])     # keeps S1 out of this test
        if (readback := await host.read_csr(0, CSR_MAP["PHASE_INC"])) != phase_inc:
            wrong.append(f"PHASE_INC {phase_inc:#x} reads back as {readback:#x}")
        mon = PinMonitor(dut).start()
        await host.set_run(1)
        await ClockCycles(dut.clk, 3000)
        mon.stop()
        got = [n for _, n in run_lengths(mon.bit(1))[1:-1]]
        require(len(got) > 20, f"PHASE_INC {phase_inc:#x}: only {len(got)} ticks")
        expected = tick_distances(phase_inc, start, len(got))
        expected[0] += 2    # the first toggle comes 1 cycle before `init`, later ones 1 after the tick
        if got != expected:
            i = next(i for i, (a, b) in enumerate(zip(got, expected)) if a != b)
            wrong.append(f"PHASE_INC {phase_inc:#x}, {init}: distance {i} is {got[i]}, "
                         f"expected {expected[i]}")
    return wrong


@cocotb.test()
async def test_nco_fraction_bits_add_finer_steps(dut):
    """PHASE_INC[23:16] is a fraction below the 16-bit increment."""
    wrong = await nco_mismatches(dut, [
        # Within 3000 cycles each of these drifts at least one cycle away from the 16-bit value.
        (0xFF0200, "phase_rst 0", 0),
        (0x8002AB, "phase_rst 0x40", 0x40 << 8),
        (0xC00333, "phase_snap", 0x80 << 8),
    ])
    assert not wrong, "NCO fraction: " + "; ".join(wrong)


@cocotb.test()
async def test_nco_control_16_bit_values_unchanged(dut):
    """PHASE_INC values below 0x10000 give the ticks of the 16-bit NCO (this passes on 1a05849)."""
    wrong = await nco_mismatches(dut, [
        (0x1000, "phase_rst 0", 0),
        (0x0666, "phase_rst 0x40", 0x40 << 8),
        (0x0889, "phase_snap", 0x80 << 8),
    ])
    assert not wrong, "control: " + "; ".join(wrong)
