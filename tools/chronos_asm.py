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
"""

from __future__ import annotations
import re
import sys
from typing import Dict, List, Tuple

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


def assemble(source: str, extra_consts: Dict[str, int] | None = None) -> List[int]:
    """Assemble CHRONOS-4 assembly source into a list of 32-bit instruction words."""
    symbols: Dict[str, int] = dict(CONST_DEFAULTS)
    if extra_consts:
        for k, v in extra_consts.items():
            symbols[k.upper()] = v

    # Pass 1: collect constants, labels, and raw instruction lines with PCs
    items: List[Tuple[int, int, str]] = []  # (pc, lineno, stmt)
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

    return words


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


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: chronos_asm.py <file.asm> [-o out.hex]")
        sys.exit(1)
    src = open(sys.argv[1]).read()
    words = assemble(src)
    if len(sys.argv) >= 4 and sys.argv[2] == "-o":
        with open(sys.argv[3], "w") as f:
            for w in words:
                f.write(f"{w:08X}\n")
        print(f"Assembled {len(words)} instructions -> {sys.argv[3]}")
    else:
        for i, w in enumerate(words):
            print(f"{i:3d}: 0x{w:08X}")
