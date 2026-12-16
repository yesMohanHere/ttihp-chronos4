#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""CHRONOS-4 32-bit VLIW Assembler & Disassembler.

Instruction format (32-bit):
  [31:28] OP     (4b)
  [27:24] SUB    (4b)
  [23:22] RD     (2b)
  [21:20] RS     (2b)
  [19:12] IMM8   (8b)
  [11]    SE     (1b)  parallel side-set enable
  [10:7]  SIDEV  (4b)  parallel side-set value
  [6:5]   AUX    (2b)  0=none, 1=tx(crc+stuff), 2=rx(crc+stuff), 3=ev
  [4:0]   DELAY  (5b)  0..31 extra wait cycles

Syntax examples:
  movi r0, 0xA5
  loop_8 bit_end
  shout_lsb r0, 0 side(1) aux(tx) [4]
  bit_end:
  shin_edge r1, 0, auto aux(rx) [2]

Cycle model
-----------
Time is counted between the cycles in which instructions *fire*. An instruction
fires once, after any stall, and that is when its pin changes take effect.
  - An instruction that falls through:  1 + DELAY cycles to the next one.
  - ADD_DELAY Rs:                       1 + (Rs + DELAY) mod 4096.
  - A taken branch:                     2 cycles; its DELAY is ignored.
  - LDW / LDW_POST / LDB:               fires 1 cycle later than the others
                                        (read latency), then 1 + DELAY.
  - Hardware loop wrap:                 0 extra cycles.
Because a taken branch ignores DELAY, a DELAY on JMP, CALL or RET is an error.
On a conditional branch it counts on the not-taken path only, and the assembler
warns. CALL as the last instruction of a hardware loop is an error as well: it
would return past the loop.

Timing contracts
----------------
  .bit N            The next instruction starts an interval of exactly N cycles.
  .bit N if_ready   The same, assuming that nothing in the interval stalls.
  .endbit           The next instruction ends an interval and starts none.

`.bit` and `.endbit` both mark a *boundary*. From every `.bit N`, each control
path has to fire its next boundary exactly N cycles later. The directives add no
instruction words. Example, 6 cycles per bit:

      loop_8 bit_end
      .bit 6
      shout_lsb r0, 0 [2]
  bit_end:
      nop [2]
      .endbit
      out_pin 0, 1

The assembler explores every path that execution from PC 0 can reach: both sides
of each branch, wrap and exit of each hardware loop, calls up to 2 deep. Only a
branch or loop whose outcome follows from constants in the program (MOVI, ADDI,
DJNZ, LOOP_IMM, ...) is narrowed down. Each contract gets one verdict:
  PROVEN       Every path takes exactly N cycles, whatever happens outside.
  CONDITIONAL  Only with `if_ready`: every path takes exactly N cycles provided
               the listed instructions do not stall. The assembler cannot check
               that, so it never calls such a contract proven.
  VIOLATED     Some path has a different length, or reaches no boundary.
  UNPROVEN     The length of some path cannot be known here.
The last two make assemble() raise ContractError, with the offending path.

Waits that depend on the outside world have no static length:
  - PULL, PUSH, SHOUT_*_AUTO, SHIN_*_AUTO (FIFO), SHMEM (bus grant), WAIT_LOW,
    WAIT_HIGH, WAIT_EV_* (level): UNPROVEN inside an interval, unless `if_ready`
    states the assumption that they are ready at once.
  - WAIT_RISE, WAIT_FALL, WAIT_ANY, WAIT_TICK: always UNPROVEN, since waiting is
    their purpose. NCO-paced code (UART) therefore has no cycle contract.
    `_TMO` changes nothing here: the limit is a CSR that the host can write.
  - The stall of the instruction that *opens* an interval does not count, because
    the interval starts when it fires. So `.bit N` on a WAIT measures from the
    awaited event. The stall of the instruction that closes it does count.

A contract says nothing about data, about which pin changes, or about code that
execution from PC 0 does not reach (a contract there is an error). It assumes
that the host keeps the core running and does not move its PC, and that loops
behave as specified: the count changes only when the loop-end instruction
completes without a taken branch. The first chip (1a05849) deviates from that in
some loop shapes. Use fallback mode for it.

Fallback mode
-------------
assemble(src, fallback=True) or --fallback rejects code that 1a05849 would run
differently. That chip decides a wrap when it *fetches* the loop-end address E,
which happens as the instruction before E-1 completes:
  R1  A taken branch to E, with the loop armed, leaves the loop.
  R2  A taken branch at E-1 or E uses up a count without completing the loop end.
      Reported if E can run again in that loop; LOOP_INF has no count to lose.
      LOOP or LOOP_CANCEL at E-1 or E of a loop that is still armed comes too
      late for the same reason: the old loop wraps once more.
  R3  A DELAY on LOOP runs a one-instruction body only once.
  STALE_INF  After LOOP_INF, a later counted LOOP with a body of one or two
      instructions and no DELAY never ends, because it does not clear the
      "infinite" flag. LOOP_CANCEL does not clear it either; a counted LOOP with
      a DELAY or a longer body does. Fallback mode assumes that the core was
      reset before the program started, which clears it too.
"""

from __future__ import annotations
import argparse
import heapq
import re
import sys
import warnings
from dataclasses import dataclass, field
from typing import Dict, List, NamedTuple, Optional, Set, Tuple

# Major opcodes
OP_SYS   = 0x0
OP_MOV   = 0x1
OP_ALU   = 0x2
OP_ALUI  = 0x3
OP_OUT   = 0x4
OP_SHOUT = 0x5
OP_SHIN  = 0x6
OP_IN    = 0x7
OP_WAIT  = 0x8
OP_BR    = 0x9
OP_LOOP  = 0xA
OP_FIFO  = 0xB
OP_SHMEM = 0xC
OP_CSR   = 0xD
OP_BIT   = 0xE
OP_EXT   = 0xF

REG_MAP = {
    "R0": 0, "OSR": 0, "A": 0,
    "R1": 1, "ISR": 1, "B": 1,
    "R2": 2, "X":   2,
    "R3": 3, "Y":   3,
}

CSR_MAP = {
    "PIN_CFG":     0x0,
    "OUT_MASK":    0x1,
    "OE_MASK":     0x2,
    "PHASE_INC":   0x3,
    "WAIT_TMO":    0x4,
    "CRC_POLY":    0x5,
    "CRC_INIT":    0x6,
    "CRC_XOR":     0x7,
    "CRC_CFG":     0x8,
    "CRC_VAL":     0x9,
    "SHIFTER_CNT": 0xA,
    "PC_CUR":      0xB,
}

AUX_MAP = {
    "NONE": 0, "0": 0,
    "TX":   1, "CRC_TX": 1, "1": 1,
    "RX":   2, "CRC_RX": 2, "2": 2,
    "EV":   3, "EVENT":  3, "3": 3,
}

# Global shared bus symbolic constants
CONST_DEFAULTS = {
    "GADDR_TX_FIFO0":  0x200,
    "GADDR_TX_FIFO1":  0x201,
    "GADDR_TX_FIFO2":  0x202,
    "GADDR_TX_FIFO3":  0x203,
    "GADDR_RX_FIFO0":  0x204,
    "GADDR_RX_FIFO1":  0x205,
    "GADDR_RX_FIFO2":  0x206,
    "GADDR_RX_FIFO3":  0x207,
    "GADDR_FIFO_STAT": 0x208,
    "GADDR_EVENTS":    0x209,
    "GADDR_CTRL":      0x20A,
    "GADDR_SYNC_EN":   0x20B,
    "GADDR_TRACE":     0x20C,
    "GADDR_CYCLE_CNT": 0x20D,
}


def encode(op: int, sub: int = 0, rd: int = 0, rs: int = 0, imm8: int = 0,
           se: int = 0, sidev: int = 0, aux: int = 0, delay: int = 0) -> int:
    assert 0 <= op <= 0xF
    assert 0 <= sub <= 0xF
    assert 0 <= rd <= 3
    assert 0 <= rs <= 3
    assert 0 <= imm8 <= 0xFF, f"imm8 out of range: {imm8}"
    assert 0 <= se <= 1
    assert 0 <= sidev <= 0xF
    assert 0 <= aux <= 3
    assert 0 <= delay <= 31, f"delay out of range: {delay}"
    return (
        ((op & 0xF) << 28) |
        ((sub & 0xF) << 24) |
        ((rd & 0x3) << 22) |
        ((rs & 0x3) << 20) |
        ((imm8 & 0xFF) << 12) |
        ((se & 0x1) << 11) |
        ((sidev & 0xF) << 7) |
        ((aux & 0x3) << 5) |
        (delay & 0x1F)
    )


def _strip_comment(line: str) -> str:
    for mark in (";", "//", "#"):
        idx = line.find(mark)
        if idx != -1:
            line = line[:idx]
    return line.strip()


def _parse_val(tok: str, symbols: Dict[str, int]) -> int:
    tok = tok.strip()
    if tok.upper() in symbols:
        return symbols[tok.upper()]
    if tok in symbols:
        return symbols[tok]
    if tok.upper() in CSR_MAP:
        return CSR_MAP[tok.upper()]
    return int(tok, 0)


def _parse_reg(tok: str) -> int:
    key = tok.strip().upper()
    if key not in REG_MAP:
        raise ValueError(f"Unknown register '{tok}'")
    return REG_MAP[key]


def _extract_vliw_suffixes(text: str, symbols: Dict[str, int]) -> Tuple[str, int, int, int, int]:
    """Extract optional side(...), aux(...), and [delay] suffixes."""
    se, sidev, aux, delay = 0, 0, 0, 0

    m_delay = re.search(r"\[([^\]]+)\]\s*$", text)
    if m_delay:
        delay = _parse_val(m_delay.group(1), symbols)
        text = text[:m_delay.start()].strip()

    # side(...) and aux(...) can appear in either order
    while True:
        m_side = re.search(r"\bside\s*\(([^)]+)\)", text, flags=re.IGNORECASE)
        if m_side:
            se = 1
            sidev = _parse_val(m_side.group(1), symbols)
            text = (text[:m_side.start()] + " " + text[m_side.end():]).strip()
            continue
        m_aux = re.search(r"\baux\s*\(([^)]+)\)", text, flags=re.IGNORECASE)
        if m_aux:
            ak = m_aux.group(1).strip().upper()
            if ak not in AUX_MAP:
                raise ValueError(f"Unknown aux mode '{ak}'")
            aux = AUX_MAP[ak]
            text = (text[:m_aux.start()] + " " + text[m_aux.end():]).strip()
            continue
        break

    return text, se, sidev, aux, delay


class AsmWarning(UserWarning):
    """The program assembles, but probably does not do what it seems to say."""


class ContractError(SyntaxError):
    """A timing contract is violated or cannot be proven."""


class FallbackError(SyntaxError):
    """The program would run differently on the first chip (1a05849)."""


@dataclass
class Contract:
    """One `.bit` directive and, after analysis, its verdict."""
    pc: int
    lineno: int
    cycles: int
    if_ready: bool
    verdict: str = ""           # PROVEN, CONDITIONAL, VIOLATED or UNPROVEN
    assumes: List[str] = field(default_factory=list)   # what must not stall
    problems: List[str] = field(default_factory=list)  # one per offending path end

    def __str__(self) -> str:
        head = f"Line {self.lineno} (PC={self.pc}): .bit {self.cycles} {self.verdict}"
        if self.verdict == "CONDITIONAL":
            return head + "; holds only if these do not stall:" + "".join(
                f"\n    {a}" for a in self.assumes)
        return head + "".join(f"\n  {p}" for p in self.problems)


@dataclass
class Program:
    """Assembled words plus everything the checks found. See build()."""
    words: List[int]
    text: Dict[int, Tuple[int, str]]          # pc -> (line number, statement)
    warnings: List[str] = field(default_factory=list)
    contracts: List[Contract] = field(default_factory=list)
    fallback_problems: List[str] = field(default_factory=list)

    def where(self, pc: int) -> str:
        lineno, stmt = self.text.get(pc, (0, "nop (gap left by .org)"))
        return f"Line {lineno} (PC={pc}): '{stmt}'"

    def check(self) -> None:
        """Raise if a contract failed or fallback mode found a problem."""
        if self.fallback_problems:
            raise FallbackError("\n".join(self.fallback_problems))
        failed = [str(c) for c in self.contracts if c.problems]
        if failed:
            raise ContractError("\n".join(failed))


def assemble(source: str, extra_consts: Dict[str, int] | None = None, *,
             fallback: bool = False, permissive: bool = False) -> List[int]:
    """Assemble CHRONOS-4 assembly source into a list of 32-bit instruction words.

    Raises SyntaxError for bad code, ContractError for a failed timing contract
    and, with fallback=True, FallbackError for code that chip 1a05849 runs
    differently. Other remarks are issued as AsmWarning.

    permissive=True is for tests that exercise the hardware's own behaviour: a
    DELAY on JMP/CALL/RET and a CALL at a loop end only warn.
    """
    prog = build(source, extra_consts, fallback=fallback, permissive=permissive)
    for msg in prog.warnings:
        warnings.warn(msg, AsmWarning, stacklevel=2)
    prog.check()
    return prog.words


def build(source: str, extra_consts: Dict[str, int] | None = None, *,
          fallback: bool = False, permissive: bool = False) -> Program:
    """Like assemble(), but return contract and fallback findings instead of raising."""
    symbols: Dict[str, int] = dict(CONST_DEFAULTS)
    if extra_consts:
        for k, v in extra_consts.items():
            symbols[k.upper()] = v

    # Pass 1: collect constants, labels, and raw instruction lines with PCs
    items: List[Tuple[int, int, str]] = []  # (pc, lineno, stmt)
    contracts: Dict[int, Contract] = {}     # .bit, by the PC it applies to
    boundaries: Set[int] = set()            # PCs marked by .bit or .endbit
    pending = 0                             # line of a directive awaiting its instruction
    pc = 0

    for lineno, raw in enumerate(source.splitlines(), start=1):
        line = _strip_comment(raw)
        if not line:
            continue

        # Handle directives: .equ / .const / .org
        low = line.lower()
        if low.startswith(".equ ") or low.startswith(".const "):
            parts = line.split(None, 2)
            name = parts[1].rstrip(",")
            val = _parse_val(parts[2], symbols)
            symbols[name.upper()] = val
            continue
        if low.startswith(".org "):
            if pending:
                raise SyntaxError(f"Line {pending}: .org between a timing directive "
                                  f"and its instruction")
            pc = _parse_val(line.split(None, 1)[1], symbols)
            continue

        # Handle labels (possibly inline with an instruction)
        while ":" in line:
            lbl, rest = line.split(":", 1)
            lbl = lbl.strip()
            if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", lbl):
                break
            symbols[lbl.upper()] = pc
            line = rest.strip()
        if not line:
            continue

        # Timing contracts apply to the next instruction and emit nothing
        if line.split()[0].lower() in (".bit", ".endbit"):
            if pending:
                raise SyntaxError(f"Line {lineno}: '{line}' -> the directive on line "
                                  f"{pending} already applies to the next instruction")
            if line.split()[0].lower() == ".bit":
                contracts[pc] = _parse_bit(line, pc, lineno, symbols)
            elif len(line.split()) > 1:
                raise SyntaxError(f"Line {lineno}: '{line}' -> .endbit takes no argument")
            boundaries.add(pc)
            pending = lineno
            continue
        pending = 0

        # Pseudo-instruction expansion: MOV32 RD, val32 -> 1..4 instructions
        toks = line.split(None, 1)
        mnem = toks[0].upper()
        if mnem == "MOV32":
            args = [a.strip() for a in toks[1].split(",")]
            rd_s = args[0]
            val = _parse_val(args[1], symbols) & 0xFFFFFFFF
            items.append((pc, lineno, f"MOVI {rd_s}, {val & 0xFF}"))
            pc += 1
            if (val >> 8) & 0xFF:
                items.append((pc, lineno, f"MOVHI {rd_s}, {(val >> 8) & 0xFF}"))
                pc += 1
            if (val >> 16) & 0xFF:
                items.append((pc, lineno, f"MOVU2 {rd_s}, {(val >> 16) & 0xFF}"))
                pc += 1
            if (val >> 24) & 0xFF:
                items.append((pc, lineno, f"MOVU3 {rd_s}, {(val >> 24) & 0xFF}"))
                pc += 1
            continue

        items.append((pc, lineno, line))
        pc += 1

    if pending:
        raise SyntaxError(f"Line {pending}: timing directive without a following instruction")

    # Allocate output image
    max_pc = max((it[0] for it in items), default=-1)
    words = [encode(OP_SYS, 0)] * (max_pc + 1)

    # Pass 2: assemble each instruction
    for cur_pc, lineno, stmt in items:
        try:
            core_stmt, se, sidev, aux, delay = _extract_vliw_suffixes(stmt, symbols)
            parts = core_stmt.split(None, 1)
            mnem = parts[0].upper()
            arg_str = parts[1].strip() if len(parts) > 1 else ""
            args = [a.strip() for a in arg_str.split(",") if a.strip()] if arg_str else []

            w = _assemble_one(mnem, args, symbols, se, sidev, aux, delay)
            words[cur_pc] = w
        except Exception as exc:
            raise SyntaxError(f"Line {lineno} (PC={cur_pc}): '{stmt}' -> {exc}") from exc

    prog = Program(words, {it[0]: (it[1], it[2]) for it in items},
                   contracts=[contracts[k] for k in sorted(contracts)])
    _check_branch_delays(prog, permissive)
    _check_call_at_loop_end(prog, permissive)
    if contracts or fallback:
        _analyse(prog, boundaries, fallback)
    return prog


def _parse_bit(line: str, pc: int, lineno: int, symbols: Dict[str, int]) -> Contract:
    args = line.split()[1:]
    try:
        if_ready = len(args) == 2 and args[1].lower() == "if_ready"
        if len(args) != 1 and not if_ready:
            raise ValueError("expected '.bit N' or '.bit N if_ready'")
        cycles = _parse_val(args[0], symbols)
        if not 1 <= cycles <= 65535:
            raise ValueError("N must be 1..65535")
    except ValueError as exc:
        raise SyntaxError(f"Line {lineno}: '{line}' -> {exc}") from exc
    return Contract(pc, lineno, cycles, if_ready)


def _assemble_one(mnem: str, args: List[str], sym: Dict[str, int],
                  se: int, sidev: int, aux: int, delay: int) -> int:
    def V(s: str) -> int:
        return _parse_val(s, sym)

    def R(s: str) -> int:
        return _parse_reg(s)

    def E(op, sub=0, rd=0, rs=0, imm8=0):
        return encode(op, sub, rd, rs, imm8, se, sidev, aux, delay)

    # OP_SYS
    if mnem == "NOP":         return E(OP_SYS, 0x0)
    if mnem == "HALT":        return E(OP_SYS, 0x1)
    if mnem == "EV_SET":      return E(OP_SYS, 0x2, imm8=V(args[0]))
    if mnem == "EV_CLR":      return E(OP_SYS, 0x3, imm8=V(args[0]))
    if mnem == "TRIG_TRACE":  return E(OP_SYS, 0x4, imm8=V(args[0]) if args else 0)
    if mnem == "CRC_RST":     return E(OP_SYS, 0x5)
    if mnem == "STUFF_RST":   return E(OP_SYS, 0x6)
    if mnem == "PHASE_RST":   return E(OP_SYS, 0x7, imm8=V(args[0]) if args else 0)
    if mnem == "PHASE_SNAP":  return E(OP_SYS, 0x8)

    # OP_MOV
    if mnem == "MOVI":        return E(OP_MOV, 0x0, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "MOVHI":       return E(OP_MOV, 0x1, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "MOVU2":       return E(OP_MOV, 0x2, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "MOVU3":       return E(OP_MOV, 0x3, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "MOV":         return E(OP_MOV, 0x4, rd=R(args[0]), rs=R(args[1]))
    if mnem == "MOV_CRC":     return E(OP_MOV, 0x5, rd=R(args[0]))
    if mnem == "MOV_BITREV":  return E(OP_MOV, 0x6, rd=R(args[0]), rs=R(args[1]))
    if mnem == "MOV_STATUS":  return E(OP_MOV, 0x7, rd=R(args[0]))

    # OP_ALU (reg-reg)
    alu_rr = {
        "ADD": 0x0, "SUB": 0x1, "AND": 0x2, "OR": 0x3, "XOR": 0x4,
        "SHL": 0x5, "SHR": 0x6, "NOT": 0x7, "CMP": 0x8, "EQ_MASK": 0x9,
    }
    if mnem in alu_rr:
        return E(OP_ALU, alu_rr[mnem], rd=R(args[0]), rs=R(args[1]))

    # OP_ALUI (reg-imm8)
    alu_ri = {
        "ADDI": 0x0, "SUBI": 0x1, "ANDI": 0x2, "ORI": 0x3,
        "XORI": 0x4, "SHLI": 0x5, "SHRI": 0x6, "CMPI": 0x7,
    }
    if mnem in alu_ri:
        return E(OP_ALUI, alu_ri[mnem], rd=R(args[0]), imm8=V(args[1]))

    # OP_OUT
    if mnem == "OUT_PIN":
        # OUT_PIN pin_off, val(0/1)
        pin = V(args[0]) & 0xF
        val = (V(args[1]) & 0x1) << 4
        return E(OP_OUT, 0x0, imm8=pin | val)
    if mnem == "OUT_OE":
        pin = V(args[0]) & 0xF
        val = (V(args[1]) & 0x1) << 4
        return E(OP_OUT, 0x1, imm8=pin | val)
    if mnem == "OUT_REG":     return E(OP_OUT, 0x2, rs=R(args[0]), imm8=V(args[1]))
    if mnem == "OUT_OE_REG":  return E(OP_OUT, 0x3, rs=R(args[0]), imm8=V(args[1]))
    if mnem == "OUT_LAST_DIFF": return E(OP_OUT, 0x4, imm8=V(args[0]) if args else 0)
    if mnem == "OUT_TOGGLE":  return E(OP_OUT, 0x5, imm8=V(args[0]))
    if mnem == "OUT_DIFF_TOG": return E(OP_OUT, 0x6)
    if mnem == "OUT_DIFF_SET": return E(OP_OUT, 0x7, imm8=V(args[0]))

    # OP_SHOUT: shout[_lsb|_msb][_diff|_od|_nrzi][_auto] RD, pin_off_or_inv
    if mnem.startswith("SHOUT"):
        toks = mnem.split("_")[1:]
        msb = 1 if "MSB" in toks else 0
        auto = 1 if "AUTO" in toks else 0
        if "DIFF" in toks:   mode = 1
        elif "OD" in toks:   mode = 2
        elif "NRZI" in toks: mode = 3
        else:                mode = 0
        sub = (auto << 3) | (mode << 1) | msb
        rd = R(args[0])
        imm8 = V(args[1]) if len(args) > 1 else 0
        if len(args) > 2 and args[2].upper() == "INV":
            imm8 |= 0x10
        return E(OP_SHOUT, sub, rd=rd, imm8=imm8)

    # OP_SHIN: shin[_lsb|_msb][_edge|_nrzi|_xor][_auto] RD, pin_off
    if mnem.startswith("SHIN"):
        toks = mnem.split("_")[1:]
        msb = 1 if "MSB" in toks else 0
        auto = 1 if "AUTO" in toks else 0
        if "EDGE" in toks:   mode = 1
        elif "NRZI" in toks: mode = 2
        elif "XOR" in toks:  mode = 3
        else:                mode = 0
        sub = (auto << 3) | (mode << 1) | msb
        rd = R(args[0])
        imm8 = V(args[1]) if len(args) > 1 else 0
        if len(args) > 2 and args[2].upper() == "INV":
            imm8 |= 0x10
        return E(OP_SHIN, sub, rd=rd, imm8=imm8)

    # OP_IN
    if mnem == "IN_PIN":      return E(OP_IN, 0x0, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "IN_BUS":      return E(OP_IN, 0x1, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "IN_RAW":      return E(OP_IN, 0x2, rd=R(args[0]))
    if mnem == "IN_EDGES":    return E(OP_IN, 0x3, rd=R(args[0]))

    # OP_WAIT (append _TMO for timeout-enabled wait!)
    wait_map = {
        "WAIT_LOW": 0, "WAIT_HIGH": 1, "WAIT_RISE": 2, "WAIT_FALL": 3,
        "WAIT_ANY": 4, "WAIT_TICK": 5, "WAIT_EV_HI": 6, "WAIT_EV_LO": 7,
    }
    tmo_bit = 0
    w_mnem = mnem
    if w_mnem.endswith("_TMO"):
        tmo_bit = 8
        w_mnem = w_mnem[:-4]
    if w_mnem in wait_map:
        imm8 = V(args[0]) if args else 0
        return E(OP_WAIT, tmo_bit | wait_map[w_mnem], imm8=imm8)

    # OP_BR
    br_simple = {
        "JMP": 0x0, "JZ": 0x1, "JNZ": 0x2, "JC": 0x3, "JNC": 0x4,
        "JSTUFF": 0x7, "JTMO": 0x8, "JTX_EMPTY": 0x9, "JRX_FULL": 0xA,
        "JRX_NEMPTY": 0xB, "CALL": 0xE,
    }
    if mnem in br_simple:     return E(OP_BR, br_simple[mnem], imm8=V(args[0]))
    if mnem == "RET":         return E(OP_BR, 0xF)
    if mnem == "JPIN1":       return E(OP_BR, 0x5, rs=V(args[0]) & 3, imm8=V(args[1]))
    if mnem == "JPIN0":       return E(OP_BR, 0x6, rs=V(args[0]) & 3, imm8=V(args[1]))
    if mnem == "DJNZ":        return E(OP_BR, 0xC, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "JEV":         return E(OP_BR, 0xD, rs=V(args[0]) & 3, imm8=V(args[1]))

    # OP_LOOP
    if mnem == "LOOP_R2":     return E(OP_LOOP, 0x0, imm8=V(args[0]))
    if mnem == "LOOP_REG":    return E(OP_LOOP, 0x1, rs=R(args[0]), imm8=V(args[1]))
    if mnem == "LOOP_IMM":
        cnt = V(args[0])
        assert 1 <= cnt <= 16, "LOOP_IMM count must be 1..16"
        c4 = cnt - 1
        return E(OP_LOOP, 0x2, rd=(c4 >> 2) & 3, rs=c4 & 3, imm8=V(args[1]))
    if mnem == "LOOP_32":     return E(OP_LOOP, 0x3, imm8=V(args[0]))
    if mnem == "LOOP_8":      return E(OP_LOOP, 0x4, imm8=V(args[0]))
    if mnem == "LOOP_INF":    return E(OP_LOOP, 0x5, imm8=V(args[0]))
    if mnem == "LOOP_CANCEL": return E(OP_LOOP, 0xF)

    # OP_FIFO
    if mnem == "PULL":        return E(OP_FIFO, 0x0, rd=R(args[0]))
    if mnem == "PULL_BLK":    return E(OP_FIFO, 0x0, rd=R(args[0]))
    if mnem == "PULL_NBLK":   return E(OP_FIFO, 0x1, rd=R(args[0]))
    if mnem == "PUSH":        return E(OP_FIFO, 0x2, rs=R(args[0]))
    if mnem == "PUSH_BLK":    return E(OP_FIFO, 0x2, rs=R(args[0]))
    if mnem == "PUSH_NBLK":   return E(OP_FIFO, 0x3, rs=R(args[0]))
    if mnem == "FIFO_FLUSH":  return E(OP_FIFO, 0x4)

    # OP_SHMEM: LDW RD, RS, [imm8]  /  LDW_POST RD, RS
    if mnem == "LDW":         return E(OP_SHMEM, 0x0, rd=R(args[0]), rs=R(args[1]), imm8=V(args[2]) if len(args) > 2 else 0)
    if mnem == "STW":         return E(OP_SHMEM, 0x1, rd=R(args[0]), rs=R(args[1]), imm8=V(args[2]) if len(args) > 2 else 0)
    if mnem == "LDW_POST":    return E(OP_SHMEM, 0x2, rd=R(args[0]), rs=R(args[1]))
    if mnem == "STW_POST":    return E(OP_SHMEM, 0x3, rd=R(args[0]), rs=R(args[1]))
    if mnem == "LDB":         return E(OP_SHMEM, 0x4, rd=R(args[0]), rs=R(args[1]), imm8=V(args[2]) if len(args) > 2 else 0)
    if mnem == "STB":         return E(OP_SHMEM, 0x5, rd=R(args[0]), rs=R(args[1]), imm8=V(args[2]) if len(args) > 2 else 0)

    # OP_CSR
    if mnem == "CSRW":        return E(OP_CSR, 0x0, rs=R(args[1]), imm8=V(args[0]))
    if mnem == "CSRR":        return E(OP_CSR, 0x1, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "CSRWI":
        cidx = V(args[0]) & 0xF
        return E(OP_CSR, 0x2, rd=(cidx >> 2) & 3, rs=cidx & 3, imm8=V(args[1]))

    # OP_BIT
    if mnem == "CRC_FEED":    return E(OP_BIT, 0x0, rs=R(args[0]))
    if mnem == "BIT_TEST":    return E(OP_BIT, 0x1, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "BIT_SET":     return E(OP_BIT, 0x2, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "BIT_CLR":     return E(OP_BIT, 0x3, rd=R(args[0]), imm8=V(args[1]))
    if mnem == "STUFF_FEED":  return E(OP_BIT, 0x4, rs=R(args[0]))
    if mnem == "ADD_DELAY":   return E(OP_BIT, 0x5, rs=R(args[0]))

    # OP_EXT
    if mnem == "EBREAK":      return E(OP_EXT, 0x0)

    raise ValueError(f"Unknown mnemonic '{mnem}'")


def pack_pin_cfg(in_base=0, out_base=0, side_base=0, side_width=0,
                 side_is_oe=0, side_diff=0, auto_snap=0, nrzi_inv=0,
                 osr_thresh=0, isr_thresh=0) -> int:
    return (
        (in_base & 0xF) |
        ((out_base & 0xF) << 4) |
        ((side_base & 0xF) << 8) |
        ((side_width & 0x7) << 12) |
        ((side_is_oe & 0x1) << 15) |
        ((side_diff & 0x1) << 16) |
        ((auto_snap & 0x1) << 17) |
        ((nrzi_inv & 0x1) << 18) |
        ((osr_thresh & 0x1F) << 19) |
        ((isr_thresh & 0x1F) << 24)
    )


def pack_crc_cfg(lsb_first=1, width=32, stuff_lim=0, stuff_mode=0) -> int:
    assert 1 <= width <= 32
    return (
        (lsb_first & 1) |
        (((width - 1) & 0x1F) << 1) |
        ((stuff_lim & 0xF) << 6) |
        ((stuff_mode & 1) << 10)
    )


# ============================================================================
# Static timing analysis (see "Cycle model" and "Timing contracts" above)
# ============================================================================

BR_DJNZ, BR_CALL, BR_RET = 0xC, 0xE, 0xF
BR_ALWAYS = (0x0, BR_CALL, BR_RET)          # JMP, CALL, RET
LOOP_INF, LOOP_CANCEL = 0x5, 0xF
SHMEM_READS = (0x0, 0x2, 0x4)
CALL_DEPTH = 2

Regs = Tuple[Optional[int], ...]            # a value known at assembly time, or None
UNKNOWN_REGS: Regs = (None,) * 4
INFINITE = -1


class Insn(NamedTuple):
    op: int
    sub: int
    rd: int
    rs: int
    imm8: int
    delay: int


def decode(w: int) -> Insn:
    return Insn((w >> 28) & 0xF, (w >> 24) & 0xF, (w >> 22) & 3, (w >> 20) & 3,
                (w >> 12) & 0xFF, w & 0x1F)


class Loop(NamedTuple):
    """An armed hardware loop. `left` is the number of wraps still to come:
    >= 1, INFINITE, or None if unknown (but at least 1)."""
    start: int
    end: int
    left: Optional[int]


class State(NamedTuple):
    """Where a core can be when the instruction at `pc` is about to fire."""
    pc: int
    loop: Optional[Loop] = None
    stack: Tuple[int, ...] = ()
    regs: Regs = UNKNOWN_REGS


class Step(NamedTuple):
    """One way to leave an instruction. `state` is None if there is no successor."""
    state: Optional[State]
    cycles: Optional[int]       # fire to entry of the successor; None if unknown
    note: str = ""
    taken: bool = False


def stall_reason(i: Insn) -> Tuple[str, bool]:
    """(why the instruction can stall, whether `if_ready` may assume it does not)."""
    if i.op == OP_WAIT:
        kind = i.sub & 7
        if kind in (2, 3, 4):
            return "waits for a pin edge", False
        if kind == 5:
            return "waits for an NCO tick", False
        return ("waits for an event level" if kind >= 6 else "waits for a pin level"), True
    if i.op == OP_FIFO and i.sub == 0x0:
        return "stalls while the TX FIFO is empty", True
    if i.op == OP_FIFO and i.sub == 0x2:
        return "stalls while the RX FIFO is full", True
    if i.op == OP_SHOUT and i.sub & 8:
        return "auto-pull stalls while the TX FIFO is empty", True
    if i.op == OP_SHIN and i.sub & 8:
        return "auto-push stalls while the RX FIFO is full", True
    if i.op == OP_SHMEM:
        if i.sub > 0x5:
            return "is a reserved SHMEM operation", False
        return "stalls until the shared bus is granted", True
    return "", False


def latency(i: Insn) -> int:
    """Cycles between entering EX and firing when nothing outside interferes."""
    return int(i.op == OP_SHMEM and i.sub in SHMEM_READS)


def _regs_after(i: Insn, regs: Regs) -> Regs:
    """Register values after a non-branch instruction, as far as they are constant."""
    a, b = regs[i.rd], regs[i.rs]
    new: Optional[int] = None
    dest = i.rd
    if i.op == OP_MOV:
        if i.sub == 0x0:
            new = i.imm8
        elif i.sub in (1, 2, 3) and a is not None:
            new = (a & ~(0xFF << (8 * i.sub))) | (i.imm8 << (8 * i.sub))
        elif i.sub == 0x4:
            new = b
    elif i.op in (OP_ALU, OP_ALUI):
        if i.sub >= 0x8 or (i.op == OP_ALUI and i.sub == 0x7):
            return regs                     # compare only
        if i.op == OP_ALUI:
            b = i.imm8
        if a is not None and b is not None:
            new = (a + b, a - b, a & b, a | b, a ^ b, a << (b & 31), a >> (b & 31), ~b)[i.sub]
            new &= 0xFFFFFFFF
    elif i.op == OP_SHMEM:                  # loads write rd, post-increment writes rs
        regs = regs[:i.rs] + (None,) + regs[i.rs + 1:]
    elif (i.op in (OP_SHOUT, OP_SHIN, OP_IN) or (i.op == OP_FIFO and i.sub <= 0x1)
          or (i.op == OP_CSR and i.sub == 0x1) or (i.op == OP_BIT and i.sub in (0x2, 0x3))):
        pass                                # writes rd with a value not tracked here
    else:
        return regs
    return regs[:dest] + (new,) + regs[dest + 1:]


def _loop_count(i: Insn, regs: Regs) -> Optional[int]:
    """Number of times a LOOP runs its body (0 counts as 1), or None if unknown."""
    if i.sub == LOOP_INF:
        return INFINITE
    if i.sub in (0x0, 0x1):
        val = regs[2] if i.sub == 0x0 else regs[i.rs]
        return None if val is None else max(1, val & 0x3FFF)
    return {0x2: ((i.rd << 2) | i.rs) + 1, 0x3: 32, 0x4: 8}.get(i.sub, 1)


def steps(words: List[int], st: State) -> List[Step]:
    """Every way execution can continue after the instruction at st.pc fires."""
    i = decode(words[st.pc])
    pc, loop, stack, regs = st
    nxt = (pc + 1) & 0xFF

    if (i.op == OP_SYS and i.sub == 0x1) or i.op == OP_EXT:
        return [Step(None, None, "halts")]

    cycles: Optional[int] = 1 + i.delay
    if i.op == OP_BIT and i.sub == 0x5:     # ADD_DELAY
        val = regs[i.rs]
        cycles = None if val is None else 1 + ((val + i.delay) & 0xFFF)

    out: List[Step] = []
    if i.op == OP_BR:
        may_take, may_fall = True, i.sub not in BR_ALWAYS
        taken_regs = regs
        if i.sub == BR_DJNZ:
            val = regs[i.rd]
            left = None if val is None else (val - 1) & 0xFFFFFFFF
            may_take, may_fall = left != 0, not left
            taken_regs = regs[:i.rd] + (left,) + regs[i.rd + 1:]
            regs = regs[:i.rd] + (0,) + regs[i.rd + 1:]
        if may_take:
            if i.sub == BR_RET and not stack:
                out.append(Step(None, 2, "returns without a CALL"))
            elif i.sub == BR_CALL and len(stack) == CALL_DEPTH:
                out.append(Step(None, 2, f"nests CALL more than {CALL_DEPTH} deep"))
            else:
                target = stack[-1] if i.sub == BR_RET else i.imm8
                new_stack = (stack[:-1] if i.sub == BR_RET else
                             stack + (nxt,) if i.sub == BR_CALL else stack)
                out.append(Step(State(target, loop, new_stack, taken_regs), 2,
                                "branch taken", True))
        if not may_fall:
            return out
    else:
        regs = _regs_after(i, regs)

    # Not a taken branch from here on.
    if i.op == OP_LOOP:                     # replaces the armed loop, never its own end
        count = 1 if i.sub == LOOP_CANCEL else _loop_count(i, regs)
        if count is None or count == 1:
            out.append(Step(State(nxt, None, stack, regs), cycles))
        if count is None or count != 1:
            left = count if count in (None, INFINITE) else count - 1
            out.append(Step(State(nxt, Loop(nxt, i.imm8, left), stack, regs), cycles))
    elif loop and pc == loop.end:
        left = loop.left
        if left in (None, INFINITE) or left > 1:
            again = loop._replace(left=left if left in (None, INFINITE) else left - 1)
            out.append(Step(State(loop.start, again, stack, regs), cycles, "loop wraps"))
        if left in (None, 1):               # last wrap: the loop disarms
            out.append(Step(State(loop.start, None, stack, regs), cycles, "loop wraps"))
    else:
        out.append(Step(State(nxt, loop, stack, regs), cycles,
                        "branch not taken" if i.op == OP_BR else ""))

    return [s if s.state is None or s.state.pc < len(words)
            else Step(None, s.cycles, "runs past the last instruction") for s in out]


class Reach:
    """All states reachable from PC 0, with loop counts abstracted to "unknown"
    and register values that differ between paths merged to "unknown"."""

    def __init__(self, words: List[int]):
        self.regs: Dict[State, Regs] = {}
        self.edges: Dict[State, List[Step]] = {}
        self.dead_ends: Dict[Tuple[int, str], None] = {}    # ordered set of (pc, note)
        if not words:
            return
        work = [State(0)]
        self.regs[State(0)] = UNKNOWN_REGS
        while work:
            key = work.pop()
            self.edges[key] = []
            for step in steps(words, key._replace(regs=self.regs[key])):
                if step.state is None:
                    if step.note != "halts":
                        self.dead_ends[(key.pc, step.note)] = None
                    continue
                st = step.state
                if st.loop and st.loop.left != INFINITE:
                    st = st._replace(loop=st.loop._replace(left=None))
                dst = st._replace(regs=UNKNOWN_REGS)
                self.edges[key].append(step._replace(state=dst))
                old = self.regs.get(dst)
                new = st.regs if old is None else tuple(
                    x if x == y else None for x, y in zip(old, st.regs))
                if new != old:
                    self.regs[dst] = new
                    work.append(dst)

    def at(self, pc: int) -> List[State]:
        return [k._replace(regs=r) for k, r in self.regs.items() if k.pc == pc]


def _check_branch_delays(prog: Program, permissive: bool) -> None:
    for pc, w in enumerate(prog.words):
        i = decode(w)
        if i.op != OP_BR or not i.delay:
            continue
        if i.sub not in BR_ALWAYS:
            prog.warnings.append(
                f"{prog.where(pc)} -> DELAY is ignored when the branch is taken "
                f"(taken: 2 cycles, not taken: {1 + i.delay})")
            continue
        msg = (f"{prog.where(pc)} -> DELAY has no effect on an unconditional branch, "
               f"which always takes 2 cycles; use a NOP with DELAY instead")
        if not permissive:
            raise SyntaxError(msg)
        prog.warnings.append(msg)


def _check_call_at_loop_end(prog: Program, permissive: bool) -> None:
    for pc, w in enumerate(prog.words):
        i = decode(w)
        if i.op != OP_LOOP or i.sub == LOOP_CANCEL or i.imm8 >= len(prog.words):
            continue
        end = decode(prog.words[i.imm8])
        if end.op == OP_BR and end.sub == BR_CALL:
            msg = (f"{prog.where(i.imm8)} -> CALL is the last instruction of the loop at "
                   f"PC={pc} and would return past it; put a NOP after the CALL "
                   f"and end the loop there")
            if not permissive:
                raise SyntaxError(msg)
            prog.warnings.append(msg)


def _analyse(prog: Program, boundaries: Set[int], fallback: bool) -> None:
    reach = Reach(prog.words)
    broken = []
    for pc, note in reach.dead_ends:
        msg = f"{prog.where(pc)} -> {note}"
        if "CALL" in note:                  # what runs next is unknown, so nothing is covered
            broken.append(f"{msg}; the code that follows cannot be analysed")
        else:
            prog.warnings.append(f"{msg} on some path; what the IMEM holds there is not checked")
    seen = {k.pc for k in reach.regs}
    unseen = sorted(set(prog.text) - seen)
    if unseen and not broken:
        prog.warnings.append(f"{prog.where(unseen[0])} -> cannot be reached from PC 0 and is not "
                             f"checked ({len(unseen)} such instruction(s))")
    for c in prog.contracts:
        _check_contract(prog, reach, boundaries, c)
        if broken:
            c.problems.extend(broken)
            if c.verdict != "VIOLATED":
                c.verdict = "UNPROVEN"
    if fallback:
        prog.fallback_problems = broken + _fallback_problems(prog, reach)


MAX_NODES = 300_000     # per contract; beyond this the analysis gives up as UNPROVEN


def _check_contract(prog: Program, reach: Reach, boundaries: Set[int], c: Contract) -> None:
    """Follow every path from the `.bit` to its next boundary, shortest first."""
    words = prog.words
    horizon = 2 * c.cycles + 256            # how far to look for the boundary of a late path
    nodes: List[Tuple[State, int, int, str]] = []   # state, fire cycle, parent, note
    heap: List[Tuple[int, int]] = []
    visited: Set[Tuple[State, int]] = set()
    found: Dict[Tuple[str, int], str] = {}  # one problem per kind and place: the shortest
    assumes: Dict[int, None] = {}
    violated = False
    overdue = -1                            # first instruction to fire after N, no boundary yet

    def push(st: State, at: int, parent: int, note: str) -> None:
        # Past N the path is wrong already, so only its earliest arrival matters.
        key = (st, min(at, c.cycles + 1))
        if key not in visited:
            visited.add(key)
            nodes.append((st, at, parent, note))
            heapq.heappush(heap, (at, len(nodes) - 1))

    def problem(kind: str, node: int, text: str, wrong: bool) -> None:
        nonlocal violated
        violated |= wrong
        pc = nodes[node][0].pc
        if (kind, pc) not in found:
            found[(kind, pc)] = text + _format_path(prog, nodes, node)

    for st in reach.at(c.pc):
        push(st, 0, -1, "")
    if not nodes:
        problem_text = "the contract cannot be reached from PC 0, so nothing was checked"
        c.problems, c.verdict = [problem_text], "UNPROVEN"
        return

    while heap:
        at, n = heapq.heappop(heap)
        st, _, parent, _ = nodes[n]
        insn = decode(words[st.pc])
        if len(nodes) > MAX_NODES:
            problem("limit", n, "too many paths to check", False)
            break
        if parent >= 0:
            why, assumable = stall_reason(insn)
            if why and not (assumable and c.if_ready):
                if at > c.cycles:
                    problem("late", n, f"at least {at} cycles, expected {c.cycles}", True)
                else:
                    hint = "; '.bit N if_ready' would assume that it does not" if assumable else ""
                    problem("stall", n, f"length depends on an external event: "
                            f"PC={st.pc} {why}{hint}", False)
                continue
            if why:
                assumes[st.pc] = None
            if st.pc in boundaries:
                if at != c.cycles:
                    problem("length", n, f"{at} cycles to the next boundary, "
                            f"expected {c.cycles}", True)
                continue
        if at > c.cycles and overdue < 0:
            overdue = n
        if at > horizon:
            break
        for step in steps(words, st):
            if step.state is None:
                problem("end", n, f"PC={st.pc} {step.note} before the next boundary", True)
            elif step.cycles is None:
                problem("delay", n, f"ADD_DELAY at PC={st.pc} uses a register value that is "
                        f"not a known constant", False)
            else:
                fire = at + step.cycles + latency(decode(words[step.state.pc]))
                push(step.state, fire, n, step.note)

    # Every overdue path is wrong. Normally the boundary it reaches late is reported;
    # if there is none (it loops, or goes past the horizon), report the path itself.
    if overdue >= 0 and not violated:
        problem("none", overdue, f"no boundary within {nodes[overdue][1]} cycles, "
                f"expected one at {c.cycles}", True)
    c.problems = list(found.values())
    c.assumes = [f"{prog.where(pc)} {stall_reason(decode(words[pc]))[0]}" for pc in sorted(assumes)]
    c.verdict = ("VIOLATED" if violated else "UNPROVEN" if found else
                 "CONDITIONAL" if assumes else "PROVEN")


def _format_path(prog: Program, nodes: List[Tuple[State, int, int, str]], node: int) -> str:
    rows: List[str] = []
    leaving = ""                            # how the next instruction was reached
    while node >= 0:
        st, at, node, note = nodes[node]
        lineno, stmt = prog.text.get(st.pc, (0, "nop (gap left by .org)"))
        rows.append(f"    cycle {at:4d}  PC {st.pc:3d}  line {lineno:3d}  {stmt}"
                    + (f"   <{leaving}>" if leaving else ""))
        leaving = note
    rows.reverse()
    if len(rows) > 40:
        rows[20:-15] = [f"    ... {len(rows) - 35} more instructions ..."]
    return "".join("\n" + r for r in rows)


def _fallback_problems(prog: Program, reach: Reach) -> List[str]:
    """Reachable loop shapes that chip 1a05849 runs differently (see "Fallback mode")."""
    found: Dict[Tuple[str, int], str] = {}

    def end_runs_again(st: State) -> bool:
        """Can the loop armed in `st` reach its end before another LOOP replaces it?"""
        todo, seen = [st], {st}
        while todo:
            cur = todo.pop()
            if cur.pc == cur.loop.end:
                return True
            if decode(prog.words[cur.pc]).op == OP_LOOP:
                continue
            for step in reach.edges[cur]:
                if step.state.loop and step.state not in seen:
                    seen.add(step.state)
                    todo.append(step.state)
        return False

    for st, out in reach.edges.items():
        i = decode(prog.words[st.pc])
        if i.op == OP_LOOP and i.sub != LOOP_CANCEL and i.delay and i.imm8 == st.pc + 1:
            if _loop_count(i, reach.regs[st]) != 1:
                found[("R3", st.pc)] = ("DELAY on a LOOP with a one-instruction body runs the body "
                                        "only once; put the DELAY on a NOP before the LOOP")
        if not st.loop:
            continue
        end = st.loop.end
        near_end = st.pc in (end, (end - 1) & 0xFF)
        if i.op == OP_LOOP and near_end:
            found[("R2", st.pc)] = (f"LOOP or LOOP_CANCEL at or just before PC={end}, the end of a "
                                    f"loop that is still armed, comes too late to stop its wrap")
        for step in out:
            if not step.taken:
                continue
            if step.state.pc == end:
                found[("R1", st.pc)] = (f"a taken branch to PC={end}, the end of the armed loop, "
                                        f"leaves the loop; branch to a NOP before it instead")
            elif near_end and st.loop.left != INFINITE and end_runs_again(step.state):
                found[("R2", st.pc)] = (f"a taken branch at or just before PC={end}, the end of the "
                                        f"armed loop, uses up a loop count; keep at least one "
                                        f"instruction between the branch and the loop end")
    # States in which the "infinite" flag of an earlier LOOP_INF may still be set
    todo = [st for st in reach.edges if decode(prog.words[st.pc])[:2] == (OP_LOOP, LOOP_INF)]
    seen = set(todo)
    while todo:
        st = todo.pop()
        i = decode(prog.words[st.pc])
        if i.op == OP_LOOP and i.sub not in (LOOP_INF, LOOP_CANCEL):
            body = (i.imm8 - st.pc) & 0xFF
            if i.delay or body not in (1, 2):
                continue                    # clears the flag
            count = _loop_count(i, reach.regs[st])
            if count is None or count > (3 if body == 1 else 2):
                found[("STALE_INF", st.pc)] = (
                    "a counted LOOP with a body of one or two instructions never ends if LOOP_INF "
                    "ran before it; lengthen the body"
                    + (" or put a DELAY on the LOOP" if body == 2 else ""))
        for step in reach.edges[st]:
            if step.state not in seen:
                seen.add(step.state)
                todo.append(step.state)
    return [f"{prog.where(pc)} -> {rule}: {text}" for (rule, pc), text in sorted(
        found.items(), key=lambda kv: (kv[0][1], kv[0][0]))]


def main(argv: List[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="CHRONOS-4 assembler")
    ap.add_argument("file")
    ap.add_argument("-o", metavar="out.hex", help="write the words to a file instead of stdout")
    ap.add_argument("--fallback", action="store_true",
                    help="reject loop patterns that the first chip (1a05849) runs differently")
    args = ap.parse_args(argv)
    with open(args.file) as f:
        src = f.read()
    try:
        prog = build(src, fallback=args.fallback)
        for msg in prog.warnings:
            print(f"warning: {msg}", file=sys.stderr)
        for c in prog.contracts:
            if not c.problems:
                print(c, file=sys.stderr)
        prog.check()
    except SyntaxError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    if args.o:
        with open(args.o, "w") as f:
            for w in prog.words:
                f.write(f"{w:08X}\n")
        print(f"Assembled {len(prog.words)} instructions -> {args.o}")
    else:
        for i, w in enumerate(prog.words):
            print(f"{i:3d}: 0x{w:08X}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
