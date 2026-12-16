# SPDX-License-Identifier: Apache-2.0
"""Check the assembler's cycle model against the RTL. Needs a simulator, so it is
a cocotb module that pytest does not collect. Run it from the repo root:

  make -C test COCOTB_TEST_MODULES=unit.rtl_cycles SIM_BUILD=sim_build/cycles \\
       COCOTB_RESULTS_FILE=sim_build/cycles/results.xml

Every instruction that core 0 fires is recorded with its cycle. The trace has to
be one that chronos_asm.steps() allows, with exactly the predicted number of
cycles between instructions. (More only where the model says "can stall".)

  RTL_FUZZ_COUNT  number of random programs (default 300)
  RTL_FUZZ_SEED   first seed (default 0)
  LOOPS_FIXED=1   also run programs that fallback mode rejects. Chip 1a05849 fails
                  this; a core that implements the specified loops has to pass.
"""

from __future__ import annotations
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "tools"))
sys.path.insert(0, str(HERE))

from chronos_asm import (
    CSR_MAP, OP_SHMEM, State, latency, build, decode, pack_crc_cfg, pack_pin_cfg,
    stall_reason, steps,
)
from chronos_host import ChronosHostCocotb
from fallback_cases import BAD_ON_FALLBACK, GOOD_ON_FALLBACK

LOOPS_FIXED = os.getenv("LOOPS_FIXED") == "1"


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
    dut.ena.value = 1
    dut.ui_in.value = 0x04
    dut.uio_in.value = 0
    await reset(dut)


async def reset(dut):
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 3)


async def run(dut, words, cycles):
    """Run words on core 0 from PC 0. Returns [(cycle, pc)] of every fire and the
    value of uo_out in every cycle."""
    imem = dut.user_project.imem0.i_SRAM_1P_behavioral_bm_bist.memory
    for addr, w in enumerate(words):
        imem[addr].value = w
    for addr in range(8):                   # so that loads do not return X
        dut.user_project.shram.i_SRAM_1P_behavioral_bm_bist.memory[addr].value = addr
    dut.user_project.u_shared_bus.run_en.value = 1
    core = dut.user_project.u_core0
    fires, pins = [], []
    for cycle in range(cycles):
        await RisingEdge(dut.clk)           # reads values from before this edge
        if int(core.ex_fire.value):
            fires.append((cycle, int(core.ex_pc.value)))
        pins.append(int(dut.uo_out.value))
        if int(core.halted_reg.value):
            break
    return fires, pins


def mismatch(words, fires):
    """None if the model allows this trace, otherwise a description of the first deviation."""
    states = {State(0)}
    if not fires or fires[0][1] != 0:
        return f"did not start at PC 0: {fires[:3]}"
    for (t0, pc0), (t1, pc1) in zip(fires, fires[1:]):
        nxt, allowed = set(), []
        for st in states:
            for s in steps(words, st):
                if s.state is None:
                    if "CALL" in s.note:
                        return None         # call stack misuse: the model ends here
                    continue
                insn = decode(words[s.state.pc])
                want = None if s.cycles is None else s.cycles + latency(insn)
                allowed.append((s.state.pc, want))
                # Core 0 is alone on the bus, so SHMEM must not take longer either.
                may_stall = stall_reason(insn)[0] and insn.op != OP_SHMEM
                gap = t1 - t0
                if s.state.pc == pc1 and (want is None or gap == want or (may_stall and gap > want)):
                    nxt.add(s.state)
        if not nxt:
            return (f"cycle {t0}: PC {pc0} -> PC {pc1} after {t1 - t0} cycles, "
                    f"model allows (pc, cycles) {sorted(set(allowed), key=str)}")
        states = nxt
    return None


def intervals(prog, boundaries, fires):
    """Measured cycles from each contract's fire to the next boundary: {pc: {cycles}}."""
    marks = [(t, pc) for t, pc in fires if pc in boundaries]
    out = {c.pc: set() for c in prog.contracts}
    for (t0, pc), (t1, _) in zip(marks, marks[1:]):
        if pc in out:
            out[pc].add(t1 - t0)
    return out


SAMPLES = {
    # (source, {contract index: cycles}); the cycles are what the RTL must show
    "delays": (".bit 9\nnop [3]\nnop\njmp x\nnop\nx: nop [1]\n.endbit\nhalt", [9]),
    "calls": (".bit 10\ncall f\n.endbit\nhalt\nf: nop [1]\ncall g\nret\ng: ret", [10]),
    "loops": (".bit 6\nloop_imm 5, a\na: nop\n.bit 21\nloop_imm 4, b\nnop [2]\nb: nop [1]\n"
              ".endbit\nhalt", [6, 21]),
    "loop_0_and_1": ("movi r2, 0\n.bit 2\nloop_r2 a\na: nop\n.bit 2\nloop_imm 1, b\nb: nop\n"
                     ".endbit\nhalt", [2, 2]),
    "loop_14_bits": ("movi r1, 3\nmovhi r1, 0x40\n.bit 4\nloop_reg r1, a\na: nop\n.endbit\nhalt", [4]),
    "djnz": (".bit 10\nmovi r1, 5\nw: djnz r1, w\n.endbit\nhalt", [10]),
    "add_delay": ("movi r1, 0x58\nmovhi r1, 2\n.bit 604\nadd_delay r1 [3]\n.endbit\nhalt", [604]),
    "add_delay_12_bits": ("movi r1, 5\nmovhi r1, 0x10\n.bit 6\nadd_delay r1\n.endbit\nhalt", [6]),
    "bus": ("movi r3, 4\n.bit 2 if_ready\nstw r1, r3, 0 [1]\n.bit 4 if_ready\nnop\nldw r2, r3, 0\n"
            "nop\n.bit 2 if_ready\nnop\n.endbit\nldb r1, r3, 1\nhalt", [2, 4, 2]),
    # Both sides of a conditional branch with DELAY [2]: 3 cycles not taken, 2 taken
    "branch_delay": ("movi r3, 6\nl: .bit 6\nbit_test r3, 0\njz z [2]\njmp d\nz: nop [2]\n"
                     "d: .endbit\ndjnz r3, l\nhalt", [6]),
}


@cocotb.test()
async def test_samples(dut):
    await start(dut)
    for name, (src, want) in SAMPLES.items():
        prog = build(src, fallback=True)
        assert not prog.fallback_problems, (name, prog.fallback_problems)
        await reset(dut)
        fires, _ = await run(dut, prog.words, 800)
        assert prog.text[fires[-1][1]][1] == "halt", (name, fires[-3:])
        assert mismatch(prog.words, fires) is None, (name, mismatch(prog.words, fires))
        got = intervals(prog, boundaries_of(src, prog), fires)
        dut._log.info(f"{name}: measured {[sorted(v) for v in got.values()]}")
        for c, n in zip(prog.contracts, want, strict=True):
            assert got[c.pc] == {n}, (name, c.pc, got[c.pc], n)
            assert c.verdict in ("PROVEN", "CONDITIONAL"), (name, str(c))


def boundaries_of(src, prog):
    """PCs of .bit and .endbit; the latter are recovered by turning them into .bit."""
    return {c.pc for c in build(src.replace(".endbit", ".bit 1")).contracts}


@cocotb.test()
async def test_original_ethernet_preamble(dut):
    """F2: the interval that the contract rejects is 12 cycles long on the wire as well."""
    await start(dut)
    host = ChronosHostCocotb(dut, half_period_cycles=5)
    await host.init_idle()
    src = (HERE / "eth10b_tx_1a05849.asm").read_text()
    prog = build(src, fallback=True)
    await host.write_csr(0, CSR_MAP["CRC_CFG"], pack_crc_cfg(lsb_first=1, width=32))
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(out_base=8))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], 3 << 8)
    await host.push_tx_fifo(0, [2, 0xDEADBEEF, 0x12345678])
    fires, pins = await run(dut, prog.words, 1300)
    assert mismatch(prog.words, fires) is None, mismatch(prog.words, fires)
    got = intervals(prog, boundaries_of(src, prog), fires)
    dut._log.info(f"measured {got}")
    first, *others = prog.contracts
    assert first.verdict == "VIOLATED" and "12 cycles to the next boundary" in first.problems[0]
    assert got[first.pc] == {6, 12}
    for c in others:
        assert c.verdict in ("PROVEN", "CONDITIONAL") and got[c.pc] == {6}, (str(c), got[c.pc])
    # Legal edge distances on TX+ are 3 and 6. The 16 is the idle pulse after the frame.
    txp = [(p >> 1) & 1 for p in pins]
    edges = [t for t in range(1, len(txp)) if txp[t] != txp[t - 1]]
    gaps = [b - a for a, b in zip(edges, edges[1:])]
    dut._log.info(f"TX+ edge gaps: {gaps[:70]}")
    assert [g for g in gaps if g not in (3, 6)] == [12, 16]


@cocotb.test()
async def test_fallback_examples(dut):
    """The examples of the unit test: accepted ones run as the model says on any core."""
    await start(dut)
    failed = []
    cases = dict(GOOD_ON_FALLBACK)
    if LOOPS_FIXED:
        cases.update({name: src for name, (_, src) in BAD_ON_FALLBACK.items()})
    for name, src in cases.items():
        await reset(dut)
        words = build(src).words
        fires, _ = await run(dut, words, 250)
        why = mismatch(words, fires)
        dut._log.info(f"example {name}: {why or 'as predicted'}")
        if why:
            failed.append(name)
    assert not failed, failed


def random_program(rng):
    """Any instruction mix: loops, branches and calls may end and land anywhere."""
    n = rng.randint(6, 24)

    def target():
        return rng.randrange(n)

    def delay():
        return f" [{rng.randint(1, 4)}]" if rng.random() < 0.3 else ""

    lines = []
    for pc in range(n):
        r = rng.randrange(3)                # r3 stays 0: it is the SHMEM base address
        kind = rng.choices(
            ["alu", "movi", "loop", "cancel", "br", "djnz", "jmp", "call", "ret", "mem",
             "add_delay", "wait"], [6, 4, 5, 0.5, 4, 3, 1, 1, 1, 2, 1, 0.5])[0]
        if kind == "alu":
            lines.append(rng.choice([f"addi r{r}, 3", f"xori r{r}, 1", f"shri r{r}, 1",
                                     f"bit_test r{r}, 0", f"cmpi r{r}, 2", f"mov r{r}, r0"]) + delay())
        elif kind == "movi":
            lines.append(f"movi r{r}, {rng.randint(0, 4)}" + delay())
        elif kind == "loop":
            end = min(n - 1, pc + rng.randint(1, 5)) if rng.random() < 0.9 else target()
            lines.append(rng.choice([f"loop_imm {rng.randint(1, 5)}, {end}", f"loop_reg r{r}, {end}",
                                     f"loop_inf {end}"]) + delay())
        elif kind == "cancel":
            lines.append("loop_cancel" + delay())
        elif kind == "br":
            lines.append(f"{rng.choice(['jz', 'jnz', 'jc', 'jnc'])} {target()}" + delay())
        elif kind == "djnz":
            lines.append(f"djnz r{r}, {target()}" + delay())
        elif kind in ("jmp", "call"):
            lines.append(f"{kind} {target()}")
        elif kind == "ret":
            lines.append("ret")
        elif kind == "mem":
            lines.append(rng.choice([f"stw r{r}, r3, {r}", f"ldw r{r}, r3, {r}",
                                     f"ldb r{r}, r3, 1"]) + delay())
        elif kind == "add_delay":
            lines.append("add_delay r3" + delay())
        elif kind == "wait":
            lines.append("wait_low 0" + delay())
    lines.append("halt")
    return "\n".join(lines)


@cocotb.test()
async def test_random_programs(dut):
    """Programs that fallback mode accepts run exactly as the model says."""
    await start(dut)
    first, count = int(os.getenv("RTL_FUZZ_SEED", "0")), int(os.getenv("RTL_FUZZ_COUNT", "300"))
    accepted = rejected = fired = 0
    bad = {True: [], False: []}             # accepted? -> failures
    seed = first
    while accepted < count:
        src = random_program(random.Random(seed))
        seed += 1
        try:
            prog = build(src, fallback=True)
        except SyntaxError:                 # CALL at a loop end
            continue
        ok = not prog.fallback_problems
        accepted += ok
        rejected += not ok
        if not ok and not LOOPS_FIXED:
            continue
        await reset(dut)
        fires, _ = await run(dut, prog.words, 250)
        fired += len(fires)
        why = mismatch(prog.words, fires)
        if why:
            bad[ok].append(seed - 1)
            if len(bad[ok]) <= 3:
                dut._log.error(f"seed {seed - 1} (fallback mode {'accepts' if ok else 'rejects'} it): "
                               f"{why}\n{src}")
    dut._log.info(f"{accepted} accepted programs, {len(bad[True])} deviate; {rejected} rejected"
                  + (f", {len(bad[False])} deviate" if LOOPS_FIXED else ", not run")
                  + f"; {fired} instructions fired")
    assert not bad[True] and not bad[False], f"seeds {bad[True][:20]} {bad[False][:20]}"
