#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Independent Golden Reference ISA Simulator & Constrained-Random Program Generator
for CHRONOS-4 differential verification against RTL.
"""

from __future__ import annotations
import random
from typing import Dict, List, Tuple

from chronos_asm import (
    OP_SYS, OP_MOV, OP_ALU, OP_ALUI, OP_BR, OP_LOOP, OP_FIFO, OP_SHMEM, OP_BIT,
    assemble,
)


def bitrev32(x: int) -> int:
    out = 0
    for i in range(32):
        if (x >> i) & 1:
            out |= 1 << (31 - i)
    return out


class GoldenCore:
    """Pure-Python golden architectural model for differential RTL verification."""

    def __init__(self, imem: List[int], shram: List[int] | None = None):
        self.imem = list(imem) + [0] * max(0, 256 - len(imem))
        self.shram = list(shram) if shram is not None else [0] * 512
        self.regs = [0, 0, 0, 0]
        self.pc = 0
        self.flag_z = 0
        self.flag_c = 0
        self.halted = False
        self.tx_fifo: List[int] = []
        self.rx_fifo: List[int] = []
        self.call_stack: List[int] = []
        self.loop_en = False
        self.loop_start = 0
        self.loop_end = 0
        self.loop_cnt = 0

        # Default CRC-32 IEEE 802.3
        self.crc_poly = 0xEDB88320
        self.crc_init = 0xFFFFFFFF
        self.crc_xor  = 0xFFFFFFFF
        self.crc_reg  = 0
        self.crc_lsb  = 1
        self.crc_w    = 32

    def _crc_mask(self) -> int:
        return (1 << self.crc_w) - 1

    def _crc_step(self, bit: int) -> None:
        m = self._crc_mask()
        if self.crc_lsb:
            fb = (self.crc_reg & 1) ^ (bit & 1)
            self.crc_reg = ((self.crc_reg >> 1) ^ (self.crc_poly if fb else 0)) & m
        else:
            fb = ((self.crc_reg >> (self.crc_w - 1)) & 1) ^ (bit & 1)
            self.crc_reg = (((self.crc_reg << 1) & m) ^ (self.crc_poly if fb else 0)) & m

    def step(self) -> bool:
        if self.halted:
            return False
        w = self.imem[self.pc & 0xFF]
        op   = (w >> 28) & 0xF
        sub  = (w >> 24) & 0xF
        rd   = (w >> 22) & 0x3
        rs   = (w >> 20) & 0x3
        imm8 = (w >> 12) & 0xFF

        cur_pc = self.pc
        next_pc = (cur_pc + 1) & 0xFF
        branched = False

        if op == OP_SYS:
            if sub == 0x1:  # HALT
                self.halted = True
            elif sub == 0x5:  # CRC_RST
                self.crc_reg = self.crc_init & self._crc_mask()

        elif op == OP_MOV:
            if sub == 0x0:
                self.regs[rd] = imm8
                self.flag_z = int(imm8 == 0)
            elif sub == 0x1:
                self.regs[rd] = (self.regs[rd] & 0xFFFF00FF) | (imm8 << 8)
            elif sub == 0x2:
                self.regs[rd] = (self.regs[rd] & 0xFF00FFFF) | (imm8 << 16)
            elif sub == 0x3:
                self.regs[rd] = (self.regs[rd] & 0x00FFFFFF) | (imm8 << 24)
            elif sub == 0x4:
                self.regs[rd] = self.regs[rs]
                self.flag_z = int(self.regs[rs] == 0)
            elif sub == 0x5:
                v = (self.crc_reg ^ self.crc_xor) & self._crc_mask()
                self.regs[rd] = v
                self.flag_z = int(v == 0)
            elif sub == 0x6:
                v = bitrev32(self.regs[rs])
                self.regs[rd] = v
                self.flag_z = int(v == 0)

        elif op in (OP_ALU, OP_ALUI):
            a = self.regs[rd]
            b = imm8 if op == OP_ALUI else self.regs[rs]
            eff = 0x8 if (op == OP_ALUI and sub == 0x7) else sub
            writes = True
            if eff == 0x0:  # ADD
                res = a + b
                self.flag_c = (res >> 32) & 1
                res &= 0xFFFFFFFF
            elif eff == 0x1:  # SUB
                res = (a - b) & 0x1FFFFFFFF
                self.flag_c = (res >> 32) & 1
                res &= 0xFFFFFFFF
            elif eff == 0x2: res = a & b
            elif eff == 0x3: res = a | b
            elif eff == 0x4: res = a ^ b
            elif eff == 0x5: res = (a << (b & 31)) & 0xFFFFFFFF
            elif eff == 0x6: res = (a >> (b & 31)) & 0xFFFFFFFF
            elif eff == 0x7: res = (~b) & 0xFFFFFFFF
            elif eff == 0x8:  # CMP
                res = (a - b) & 0x1FFFFFFFF
                self.flag_c = (res >> 32) & 1
                res &= 0xFFFFFFFF
                writes = False
            elif eff == 0x9:  # EQ_MASK
                res = a & b
                writes = False
            else:
                res = a
                writes = False
            if writes:
                self.regs[rd] = res
            self.flag_z = int(res == 0)

        elif op == OP_BR:
            cond = False
            if sub == 0x0: cond = True
            elif sub == 0x1: cond = bool(self.flag_z)
            elif sub == 0x2: cond = not bool(self.flag_z)
            elif sub == 0x3: cond = bool(self.flag_c)
            elif sub == 0x4: cond = not bool(self.flag_c)
            elif sub == 0xC:  # DJNZ
                v = (self.regs[rd] - 1) & 0xFFFFFFFF
                self.regs[rd] = v
                self.flag_z = int(v == 0)
                cond = (v != 0)
            elif sub == 0xE:  # CALL
                self.call_stack.append((cur_pc + 1) & 0xFF)
                cond = True
            elif sub == 0xF:  # RET
                next_pc = self.call_stack.pop()
                branched = True
            if cond and sub != 0xF:
                next_pc = imm8
                branched = True

        elif op == OP_LOOP:
            if sub == 0xF:
                self.loop_en = False
            else:
                if sub == 0x0: cnt = self.regs[2] & 0xFFFF
                elif sub == 0x1: cnt = self.regs[rs] & 0xFFFF
                elif sub == 0x2: cnt = ((rd << 2) | rs) + 1
                elif sub == 0x3: cnt = 32
                elif sub == 0x4: cnt = 8
                else: cnt = 1
                if cnt > 1:
                    self.loop_en = True
                    self.loop_start = (cur_pc + 1) & 0xFF
                    self.loop_end = imm8
                    self.loop_cnt = cnt - 1
                else:
                    self.loop_en = False

        elif op == OP_FIFO:
            if sub == 0x0 and self.tx_fifo:
                self.regs[rd] = self.tx_fifo.pop(0)
                self.flag_z = int(self.regs[rd] == 0)
            elif sub == 0x2:
                self.rx_fifo.append(self.regs[rs])

        elif op == OP_SHMEM:
            if sub == 0x0:  # LDW
                addr = (self.regs[rs] + imm8) & 0x1FF
                self.regs[rd] = self.shram[addr]
                self.flag_z = int(self.regs[rd] == 0)
            elif sub == 0x1:  # STW
                addr = (self.regs[rs] + imm8) & 0x1FF
                self.shram[addr] = self.regs[rd]
            elif sub == 0x2:  # LDW_POST
                addr = self.regs[rs] & 0x1FF
                self.regs[rd] = self.shram[addr]
                self.regs[rs] = (self.regs[rs] + 1) & 0xFFFFFFFF
                self.flag_z = int(self.regs[rd] == 0)
            elif sub == 0x3:  # STW_POST
                addr = self.regs[rs] & 0x1FF
                self.shram[addr] = self.regs[rd]
                self.regs[rs] = (self.regs[rs] + 1) & 0xFFFFFFFF
            elif sub == 0x4:  # LDB
                baddr = (self.regs[rs] + imm8) & 0x7FF
                wval = self.shram[baddr >> 2]
                bval = (wval >> (8 * (baddr & 3))) & 0xFF
                self.regs[rd] = bval
                self.flag_z = int(bval == 0)
            elif sub == 0x5:  # STB
                baddr = (self.regs[rs] + imm8) & 0x7FF
                shift = 8 * (baddr & 3)
                wval = self.shram[baddr >> 2]
                self.shram[baddr >> 2] = (wval & ~(0xFF << shift)) | ((self.regs[rd] & 0xFF) << shift)

        elif op == OP_BIT:
            if sub == 0x0: self._crc_step(self.regs[rs] & 1)
            elif sub == 0x1: self.flag_z = int(((self.regs[rd] >> (imm8 & 31)) & 1) == 0)
            elif sub == 0x2: self.regs[rd] |= (1 << (imm8 & 31))
            elif sub == 0x3: self.regs[rd] &= ~(1 << (imm8 & 31))

        # Apply hardware loop wrap if not branched
        if not branched and self.loop_en and cur_pc == self.loop_end:
            if self.loop_cnt > 0:
                next_pc = self.loop_start
                self.loop_cnt -= 1
                if self.loop_cnt == 0:
                    self.loop_en = False

        self.pc = next_pc
        return not self.halted

    def run(self, max_steps: int = 2000) -> List[int]:
        for _ in range(max_steps):
            if not self.step():
                break
        return self.rx_fifo


def generate_random_program(seed: int, n_ops: int = 40) -> Tuple[List[int], List[int]]:
    """Generate a constrained-random CHRONOS-4 program exercising ALU, CRC, loops,
    branches, bitops, and Shared SRAM, and return (imem_words, expected_rx_fifo)."""
    rng = random.Random(seed)
    lines = ["crc_rst"]
    for r in range(4):
        v = rng.getrandbits(32)
        lines.append(f"mov32 r{r}, 0x{v:08X}")

    alu_rr = ["add", "sub", "and", "or", "xor", "shl", "shr", "not", "cmp", "eq_mask"]
    alu_ri = ["addi", "subi", "andi", "ori", "xori", "shli", "shri", "cmpi"]

    for i in range(n_ops):
        kind = rng.choice(["alu_rr", "alu_ri", "mov", "bit", "crc", "shmem", "loop1", "loop2", "cond"])
        rd = f"r{rng.randint(0, 3)}"
        rs = f"r{rng.randint(0, 3)}"
        if kind == "alu_rr":
            lines.append(f"{rng.choice(alu_rr)} {rd}, {rs}")
        elif kind == "alu_ri":
            lines.append(f"{rng.choice(alu_ri)} {rd}, {rng.randint(0, 255)}")
        elif kind == "mov":
            op = rng.choice(["mov", "mov_bitrev", "movi"])
            if op == "movi":
                lines.append(f"movi {rd}, {rng.randint(0, 255)}")
            else:
                lines.append(f"{op} {rd}, {rs}")
        elif kind == "bit":
            op = rng.choice(["bit_test", "bit_set", "bit_clr"])
            lines.append(f"{op} {rd}, {rng.randint(0, 31)}")
        elif kind == "crc":
            lines.append(f"crc_feed {rs}")
        elif kind == "shmem":
            addr = rng.randint(0, 31)
            lines.append(f"movi r3, {addr}")
            lines.append(f"stw {rd}, r3, 0")
            lines.append(f"ldw {rs}, r3, 0")
        elif kind == "loop1":
            cnt = rng.randint(1, 6)
            lbl = f"L1_{i}"
            lines.append(f"loop_imm {cnt}, {lbl}")
            lines.append(f"{lbl}: addi r0, {rng.randint(1, 17)}")
        elif kind == "loop2":
            cnt = rng.randint(2, 5)
            lbl = f"L2_{i}"
            lines.append(f"loop_imm {cnt}, {lbl}")
            lines.append(f"addi r0, {rng.randint(1, 9)}")
            lines.append(f"{lbl}: xori r1, {rng.randint(1, 255)}")
        elif kind == "cond":
            lbl = f"SKIP_{i}"
            br = rng.choice(["jz", "jnz", "jc", "jnc"])
            lines.append(f"{br} {lbl}")
            lines.append(f"addi r0, {rng.randint(1, 31)}")
            lines.append(f"{lbl}: nop")

    # Store final architectural fingerprint (R0, R1, R2, CRC_FINAL) to Shared SRAM [0x1F0..0x1F3]
    lines.extend([
        "mov32 r3, 0x1F0",
        "stw r0, r3, 0",
        "stw r1, r3, 1",
        "stw r2, r3, 2",
        "mov_crc r0",
        "stw r0, r3, 3",
        "halt",
    ])
    words = assemble("\n".join(lines))
    golden = GoldenCore(words)
    golden.run(max_steps=5000)
    assert golden.halted
    return words, golden.shram[0x1F0:0x1F4]


if __name__ == "__main__":
    w, exp = generate_random_program(42)
    print(f"Generated {len(w)} random instructions; golden fingerprint = {[hex(x) for x in exp]}")
