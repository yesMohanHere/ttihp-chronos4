# SPDX-License-Identifier: Apache-2.0
"""Assembler unit tests: timing contracts, branch DELAY rules, fallback mode.

Plain pytest, no simulator:  python -m pytest test/unit
The check of the cycle model against the RTL is separate: see rtl_cycles.py.
"""

from __future__ import annotations
import hashlib
import json
import re
import subprocess
import sys
import warnings
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(HERE))

import baseline_asm_1a05849 as baseline
from chronos_asm import AsmWarning, ContractError, FallbackError, assemble, build
from fallback_cases import BAD_ON_FALLBACK, GOOD_ON_FALLBACK

FIRMWARE = sorted((REPO / "firmware").rglob("*.asm"))
F2_FIXTURE = HERE / "eth10b_tx_1a05849.asm"


def word_hash(words):
    return hashlib.sha256(json.dumps(words).encode()).hexdigest()


def without_contracts(src):
    return re.sub(r"(?im)^\s*\.(bit|endbit)\b.*$", "", src)


def verdicts(src, **kw):
    return [c.verdict for c in build(src, **kw).contracts]


def only_contract(src):
    (c,) = [c for c in build(src).contracts]
    return c


# ---------------------------------------------------------------------------
# Unchanged words
# ---------------------------------------------------------------------------

def test_baseline_assembler_is_the_original():
    """The frozen copy is byte-identical to tools/chronos_asm.py at 1a05849 (git blob ID)."""
    data = (HERE / "baseline_asm_1a05849.py").read_bytes()
    blob = hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()
    assert blob == "49b5a4826bf7a69204e472b749b3991a3d150b96"


def test_firmware_was_found():
    assert len(FIRMWARE) >= 11


@pytest.mark.filterwarnings("ignore::chronos_asm.AsmWarning")
@pytest.mark.parametrize("path", FIRMWARE, ids=lambda p: p.stem)
def test_firmware_words_are_identical(path):
    src = path.read_text()
    assert word_hash(assemble(src)) == word_hash(baseline.assemble(without_contracts(src)))


def test_contracts_add_no_words():
    """The fixture is the original Ethernet firmware plus directives."""
    words = build(F2_FIXTURE.read_text()).words
    assert word_hash(words) == "a2c148f90d1f460543d266991d4b602c7ccf5593522dcd9f1903efe25a11ea5f"
    assert words == baseline.assemble(without_contracts(F2_FIXTURE.read_text()))


# ---------------------------------------------------------------------------
# F2: the original 10BASE-T preamble
# ---------------------------------------------------------------------------

def test_f2_original_preamble_is_flagged():
    with pytest.raises(ContractError) as err:
        assemble(F2_FIXTURE.read_text())
    msg = str(err.value)
    assert "12 cycles to the next boundary, expected 6" in msg
    # The printed path runs from the last bit of the first loop to the next bit
    assert re.findall(r"cycle +(\d+)  PC +(\d+)", msg) == [
        ("0", "10"), ("3", "11"), ("6", "12"), ("7", "13"), ("8", "14"),
        ("9", "15"), ("10", "16"), ("11", "17"), ("12", "18")]


def test_f2_is_the_only_violation():
    found = [c.verdict for c in build(F2_FIXTURE.read_text()).contracts]
    assert found == ["VIOLATED", "PROVEN", "CONDITIONAL", "CONDITIONAL", "PROVEN", "PROVEN"]


# Control: constants loaded before the preamble, so nothing is left to do between bits.
PREAMBLE_WITHOUT_GAP = """
    mov32 r0, 0x55555555
    mov32 r1, 0xD5555555
    movi r3, 31
    loop_reg r3, pre_end
    .bit 6
    shout_lsb_diff r0, 0, inv [2]
pre_end:
    out_last_diff 0 [2]
    .bit 6
    shout_lsb_diff r0, 0, inv [2]
    out_last_diff 0 [1]
    loop_32 sfd_end
    .bit 6
    shout_lsb_diff r1, 0, inv [2]
sfd_end:
    out_last_diff 0 [2]
    .endbit
    out_diff_set 0
    halt
"""


def test_preamble_without_gap_is_proven():
    assert verdicts(PREAMBLE_WITHOUT_GAP, fallback=True) == ["PROVEN"] * 3
    assemble(PREAMBLE_WITHOUT_GAP, fallback=True)


# ---------------------------------------------------------------------------
# Cycle model: one program per rule, each with the exact count and one off by one
# ---------------------------------------------------------------------------

RULES = {
    "plain": (1, ".bit N\n nop\n .endbit\n halt"),
    "delay": (32, ".bit N\n nop [31]\n .endbit\n halt"),
    "jump": (2, ".bit N\n jmp x\n nop\nx: .endbit\n halt"),
    "call_ret": (5, ".bit N\n call f\n .endbit\n halt\nf: nop\n ret"),
    "nested_call": (8, ".bit N\n call f\n .endbit\n halt\nf: call g\n ret\ng: ret"),
    "loop_1inst": (8, ".bit N\n loop_imm 7, e\ne: nop\n .endbit\n halt"),
    "loop_3inst": (1 + 4 * 6, ".bit N\n loop_imm 4, e\n nop [1]\n nop [2]\ne: nop\n .endbit\n halt"),
    "loop_count_0": (2, "movi r2, 0\n .bit N\n loop_r2 e\ne: nop\n .endbit\n halt"),
    "loop_count_1": (2, ".bit N\n loop_imm 1, e\ne: nop\n .endbit\n halt"),
    "loop_count_14_bits": (4, "movi r1, 3\n movhi r1, 0x40\n .bit N\n loop_reg r1, e\ne: nop\n .endbit\n halt"),
    "loop_replaced": (1 + 1 + 2 * 2 + 1, ".bit N\n loop_32 e\n loop_imm 2, i\n nop\ni: nop\ne: nop\n .endbit\n halt"),
    "loop_cancelled": (4, ".bit N\n loop_32 e\n loop_cancel\n nop\ne: nop\n .endbit\n halt"),
    "djnz_constant": (1 + 2 * 4 + 1, ".bit N\n movi r1, 5\nw: djnz r1, w\n .endbit\n halt"),
    "add_delay": (1 + 600 + 3, "movi r1, 0x58\n movhi r1, 2\n .bit N\n add_delay r1 [3]\n .endbit\n halt"),
    "add_delay_12_bits": (6, "movi r1, 5\n movhi r1, 0x10\n .bit N\n add_delay r1\n .endbit\n halt"),
}


@pytest.mark.parametrize("name", RULES)
def test_cycle_rule(name):
    cycles, src = RULES[name]
    assert only_contract(src.replace("N", str(cycles), 1)).verdict == "PROVEN"
    for wrong in (cycles - 1, cycles + 1):
        if wrong:
            c = only_contract(src.replace("N", str(wrong), 1))
            assert c.verdict == "VIOLATED"
            assert f"{cycles} cycles to the next boundary, expected {wrong}" in c.problems[0]


# ---------------------------------------------------------------------------
# Every control path
# ---------------------------------------------------------------------------

def test_both_sides_of_a_branch_are_checked():
    src = """
    pull r0
    .bit 6
    bit_test r0, 0
    jz zero
    nop [{one}]
    jmp done
zero:
    nop [{zero}]
done:
    .endbit
    halt
"""
    assert only_contract(src.format(one=1, zero=2)).verdict == "PROVEN"
    c = only_contract(src.format(one=1, zero=1))
    assert len(c.problems) == 1
    assert "5 cycles to the next boundary, expected 6" in c.problems[0]
    assert "jz zero   <branch taken>" in c.problems[0]
    c = only_contract(src.format(one=2, zero=2))
    assert "7 cycles to the next boundary, expected 6" in c.problems[0]
    assert "jz zero   <branch not taken>" in c.problems[0]


def test_loop_wrap_and_exit_are_both_checked():
    """The wrap is right, the exit is one cycle late."""
    src = "pull r2\nloop_r2 e\n.bit 4\nnop [2]\ne: nop\nnop\n.endbit\nhalt"
    c = only_contract(src)
    assert c.verdict == "VIOLATED" and len(c.problems) == 1
    assert "5 cycles to the next boundary, expected 4" in c.problems[0]
    assert "<loop wraps>" not in c.problems[0]


def test_taken_branch_at_loop_end_leaves_the_count_alone():
    """Two wraps are left whether or not the branch at the loop end was taken before."""
    src = """
    movi r1, 2
    .bit 13
    loop_imm 3, e
a:  nop
e:  djnz r1, a
    .endbit
    halt
"""
    # loop 1; nop+taken 3; nop+fall 2; wrap: r1 goes 0 -> 0xFFFFFFFF, branches for ever
    c = only_contract(src)
    assert c.verdict == "VIOLATED" and "no boundary within" in c.problems[0]
    src = """
    movi r1, 2
    .bit 14
    loop_imm 3, e
    movi r1, 2
a:  nop
e:  djnz r1, a
    .endbit
    halt
"""
    # loop 1; three passes of movi 1, nop+taken 3, nop+fall 2
    assert "19 cycles to the next boundary, expected 14" in only_contract(src).problems[0]
    assert only_contract(src.replace("14", "19")).verdict == "PROVEN"


def test_branch_out_leaves_the_loop_armed():
    """Coming back to the loop end after a branch out still wraps."""
    src = "loop_inf e\n.endbit\nnop\njz out\ne: nop\nhalt\nout: .bit {}\nnop\njmp e"
    assert only_contract(src.format(4)).verdict == "PROVEN"
    c = only_contract(src.format(5))
    assert "4 cycles to the next boundary" in c.problems[0] and "<loop wraps>" in c.problems[0]


def test_path_without_boundary():
    assert "halts before the next boundary" in only_contract(".bit 5\nnop\nhalt").problems[0]
    assert "no boundary within" in only_contract("x: .bit 5\nnop\ny: jmp y").problems[0]
    # One good path does not hide another that never gets to a boundary
    c = only_contract(".bit 3\nnop\njz y\nnop\n.endbit\nhalt\ny: jmp y")
    assert c.verdict == "VIOLATED" and "no boundary within" in c.problems[0]
    assert "runs past the last instruction" in only_contract(".bit 5\nnop\nnop").problems[0]


def test_unreachable_contract_is_not_proven():
    c = only_contract("halt\n.bit 1\nnop\n.endbit\nnop")
    assert c.verdict == "UNPROVEN" and "cannot be reached" in c.problems[0]


@pytest.mark.parametrize("src, why", [
    (".bit 1\nnop\n.endbit\nnop\ncall f\nhalt\nf: call f\nret", "nests CALL more than 2 deep"),
    (".bit 1\nnop\n.endbit\nnop\nret", "returns without a CALL"),
])
def test_broken_call_stack_proves_nothing(src, why):
    c = only_contract(src)
    assert c.verdict == "UNPROVEN" and why in c.problems[0]


# ---------------------------------------------------------------------------
# External events
# ---------------------------------------------------------------------------

LEVEL_STALLS = ["pull r1", "push r1", "shout_lsb_auto r1, 0", "shin_lsb_auto r1, 0",
                "stw r1, r2, 0", "stb r1, r2, 0", "stw_post r1, r2",
                "wait_high 0", "wait_low 0", "wait_high_tmo 0", "wait_ev_hi 1", "wait_ev_lo 1"]
EVENT_WAITS = ["wait_rise 0", "wait_fall 0", "wait_any 0", "wait_any_tmo 0", "wait_tick"]


@pytest.mark.parametrize("insn", LEVEL_STALLS)
def test_stall_is_never_proven(insn):
    src = f".bit 3 {{}}\nnop\n{insn} [1]\n.endbit\nhalt"
    c = only_contract(src.format(""))
    assert c.verdict == "UNPROVEN" and "external event: PC=1" in c.problems[0]
    c = only_contract(src.format("if_ready"))
    assert c.verdict == "CONDITIONAL" and len(c.assumes) == 1 and insn in c.assumes[0]
    assert "PROVEN" not in str(c)


@pytest.mark.parametrize("insn", ["ldw r1, r2, 0", "ldw_post r1, r2", "ldb r1, r2, 0"])
def test_bus_read_fires_one_cycle_later(insn):
    c = only_contract(f".bit 3 if_ready\nnop\n{insn}\n.endbit\nhalt")
    assert c.verdict == "CONDITIONAL"


@pytest.mark.parametrize("insn", EVENT_WAITS)
@pytest.mark.parametrize("assume", ["", " if_ready"])
def test_waiting_for_an_event_cannot_be_assumed_away(insn, assume):
    c = only_contract(f".bit 2{assume}\nnop\n{insn}\n.endbit\nhalt")
    assert c.verdict == "UNPROVEN"
    assert "if_ready" not in c.problems[0]


@pytest.mark.parametrize("insn", LEVEL_STALLS + EVENT_WAITS)
def test_interval_starts_when_the_wait_is_over(insn):
    assert only_contract(f".bit 4\n{insn} [3]\n.endbit\nnop\nhalt").verdict == "PROVEN"


@pytest.mark.parametrize("insn", ["pull r1", "wait_any 0"])
def test_stall_of_the_closing_instruction_counts(insn):
    assert only_contract(f".bit 1\nnop\n.endbit\n{insn}\nhalt").verdict == "UNPROVEN"


def test_unknown_add_delay_is_not_proven():
    c = only_contract("pull r1\n.bit 5\nadd_delay r1\n.endbit\nhalt")
    assert c.verdict == "UNPROVEN" and "not a known constant" in c.problems[0]


def test_register_that_differs_between_paths_is_unknown():
    src = "movi r1, 4\njz x\nmovi r1, 5\nx: .bit 5\nadd_delay r1\n.endbit\nhalt"
    assert only_contract(src).verdict == "UNPROVEN"


def test_late_path_is_a_violation_even_if_it_then_stalls():
    c = only_contract(".bit 2\nnop [5]\npull r0\n.endbit\nhalt")
    assert c.verdict == "VIOLATED" and "at least 6 cycles, expected 2" in c.problems[0]


# ---------------------------------------------------------------------------
# Directive syntax
# ---------------------------------------------------------------------------

def test_directive_accepts_constants_and_labels():
    assert only_contract(".equ T, 6\nx: .bit T\ny: nop [5]\n.endbit\nhalt").verdict == "PROVEN"


@pytest.mark.parametrize("src", [
    ".bit\nnop", ".bit 0\nnop", ".bit -1\nnop", ".bit six\nnop", ".bit 6 maybe\nnop",
    ".bit 6 if_ready x\nnop", ".endbit 3\nnop", ".bit 6\n.bit 6\nnop", ".bit 6\n.endbit\nnop",
    ".bit 6", ".bit 6\n.org 9\nnop",
])
def test_bad_directives(src):
    with pytest.raises(SyntaxError, match="Line 1|Line 2"):
        assemble(src)


# ---------------------------------------------------------------------------
# DELAY on branches, CALL at the loop end
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("src", ["x: jmp x [1]", "call f [7]\nf: ret", "call f\nhalt\nf: ret [31]"])
def test_delay_on_unconditional_branch_is_rejected(src):
    with pytest.raises(SyntaxError, match="DELAY has no effect on an unconditional branch"):
        assemble(src)
    with pytest.warns(AsmWarning, match="unconditional"):
        assert assemble(src, permissive=True) == baseline.assemble(src)


def test_delay_on_conditional_branch_warns_and_counts_when_not_taken():
    src = "pull r1\n.bit 5\njz x [4]\n.endbit\nhalt\nx: nop [2]\n.endbit\nhalt"
    with pytest.warns(AsmWarning, match=r"taken: 2 cycles, not taken: 5") as rec:
        assemble(src)
    assert len(rec) == 1


def test_branch_without_delay_does_not_warn():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assemble("x: jz x\njmp y [0]\ny: halt")


def test_call_at_loop_end_is_rejected():
    src = "loop_8 e\nnop\ne: call f\nhalt\nf: ret"
    with pytest.raises(SyntaxError, match="CALL is the last instruction of the loop at PC=0"):
        assemble(src)
    with pytest.warns(AsmWarning, match="CALL is the last"):
        assemble(src, permissive=True)
    assemble("loop_8 e\ncall f\ne: nop\nhalt\nf: ret")


# ---------------------------------------------------------------------------
# Fallback mode
# ---------------------------------------------------------------------------

@pytest.mark.filterwarnings("ignore::chronos_asm.AsmWarning")
@pytest.mark.parametrize("name", BAD_ON_FALLBACK)
def test_fallback_rejects(name):
    rule, src = BAD_ON_FALLBACK[name]
    assemble(src)                       # fine on the fixed core
    with pytest.raises(FallbackError, match=rf"PC=\d+.*-> {rule}: "):
        assemble(src, fallback=True)


@pytest.mark.filterwarnings("ignore::chronos_asm.AsmWarning")
@pytest.mark.parametrize("name", GOOD_ON_FALLBACK)
def test_fallback_accepts(name):
    src = GOOD_ON_FALLBACK[name]
    assert assemble(src, fallback=True) == baseline.assemble(src)


@pytest.mark.filterwarnings("ignore::chronos_asm.AsmWarning")
def test_fallback_accepts_the_original_ethernet_firmware():
    """It ran on that chip. Other firmware may stop doing so, which is not decided here."""
    assert build(F2_FIXTURE.read_text(), fallback=True).fallback_problems == []


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------

def run_cli(tmp_path, src, *args):
    f = tmp_path / "p.asm"
    f.write_text(src)
    return subprocess.run([sys.executable, str(REPO / "tools" / "chronos_asm.py"), str(f), *args],
                          capture_output=True, text=True)


def test_cli_listing_and_hex(tmp_path):
    src = ".bit 2\nnop [1]\n.endbit\nhalt"
    res = run_cli(tmp_path, src)
    assert res.returncode == 0
    assert res.stdout == "  0: 0x00000001\n  1: 0x01000000\n"
    assert "PROVEN" in res.stderr
    out = tmp_path / "p.hex"
    assert run_cli(tmp_path, src, "-o", str(out)).returncode == 0
    assert out.read_text() == "00000001\n01000000\n"


def test_cli_reports_failure_without_output(tmp_path):
    out = tmp_path / "p.hex"
    res = run_cli(tmp_path, ".bit 3\nnop [1]\n.endbit\nhalt", "-o", str(out))
    assert res.returncode == 1 and "2 cycles to the next boundary, expected 3" in res.stderr
    assert not out.exists() and "Traceback" not in res.stderr
    src = "loop_8 e [3]\ne: nop\nhalt"
    assert run_cli(tmp_path, src).returncode == 0
    assert run_cli(tmp_path, src, "--fallback").returncode == 1
