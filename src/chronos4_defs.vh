// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Architecture Definitions & ISA Constants

`ifndef CHRONOS4_DEFS_VH
`define CHRONOS4_DEFS_VH

// ============================================================================
// Major Opcodes: instr[31:28]
// ============================================================================
`define OP_SYS     4'h0
`define OP_MOV     4'h1
`define OP_ALU     4'h2
`define OP_ALUI    4'h3
`define OP_OUT     4'h4
`define OP_SHOUT   4'h5
`define OP_SHIN    4'h6
`define OP_IN      4'h7
`define OP_WAIT    4'h8
`define OP_BR      4'h9
`define OP_LOOP    4'hA
`define OP_FIFO    4'hB
`define OP_SHMEM   4'hC
`define OP_CSR     4'hD
`define OP_BIT     4'hE
`define OP_EXT     4'hF

// ============================================================================
// Sub-opcodes: instr[27:24]
// ============================================================================

// OP_SYS (0x0)
`define SYS_NOP        4'h0
`define SYS_HALT       4'h1
`define SYS_EV_SET     4'h2
`define SYS_EV_CLR     4'h3
`define SYS_TRIG_TRACE 4'h4
`define SYS_CRC_RST    4'h5
`define SYS_STUFF_RST  4'h6
`define SYS_PHASE_RST  4'h7
`define SYS_PHASE_SNAP 4'h8

// OP_MOV (0x1)
`define MOV_IMM0       4'h0  // RD <= {24'b0, imm8}
`define MOV_IMM1       4'h1  // RD[15:8]  <= imm8
`define MOV_IMM2       4'h2  // RD[23:16] <= imm8
`define MOV_IMM3       4'h3  // RD[31:24] <= imm8
`define MOV_REG        4'h4  // RD <= RS
`define MOV_CRC        4'h5  // RD <= crc_final
`define MOV_BITREV     4'h6  // RD <= bitrev32(RS)
`define MOV_STATUS     4'h7  // RD <= core_status

// OP_ALU (0x2) & OP_ALUI (0x3)
`define ALU_ADD        4'h0
`define ALU_SUB        4'h1
`define ALU_AND        4'h2
`define ALU_OR         4'h3
`define ALU_XOR        4'h4
`define ALU_SHL        4'h5
`define ALU_SHR        4'h6
`define ALU_NOT        4'h7  // (ALU only)
`define ALU_CMP        4'h8  // (ALU) / 4'h7 for ALUI CMPI
`define ALU_EQ_MASK    4'h9
`define ALUI_CMP       4'h7

// OP_OUT (0x4)
`define OUT_PIN        4'h0  // VOUT[OUT_BASE + imm8[3:0]] <= imm8[4]
`define OUT_OE         4'h1  // VOE[OUT_BASE  + imm8[3:0]] <= imm8[4]
`define OUT_REG        4'h2  // Drive imm8[3:0] bits of RS to VOUT[OUT_BASE..]
`define OUT_OE_REG     4'h3  // Drive imm8[3:0] bits of RS to VOE[OUT_BASE..]
`define OUT_LAST_DIFF  4'h4  // Drive {last_tx_bit^imm8[0], ~(last_tx_bit^imm8[0])} to OUT_BASE..+1
`define OUT_TOGGLE     4'h5  // Toggle VOUT[OUT_BASE + imm8[3:0]]
`define OUT_DIFF_TOG   4'h6  // Toggle VOUT[OUT_BASE] and VOUT[OUT_BASE+1] = ~VOUT[OUT_BASE]
`define OUT_DIFF_SET   4'h7  // Drive imm8[1:0] onto VOUT[OUT_BASE+1:OUT_BASE]

// OP_IN (0x7)
`define IN_PIN         4'h0  // RD <= {31'b0, VIN[IN_BASE + imm8[3:0]]}
`define IN_BUS         4'h1  // RD <= (VIN >> IN_BASE) & ((1<<imm8[3:0])-1)
`define IN_RAW         4'h2  // RD <= {16'b0, VIN}
`define IN_EDGES       4'h3  // RD <= {VIN_FALL, VIN_RISE}

// OP_WAIT (0x8) - SUB[3] = timeout enable
`define WAIT_LOW       3'h0
`define WAIT_HIGH      3'h1
`define WAIT_RISE      3'h2
`define WAIT_FALL      3'h3
`define WAIT_ANY       3'h4
`define WAIT_TICK      3'h5
`define WAIT_EV_HI     3'h6
`define WAIT_EV_LO     3'h7

// OP_BR (0x9)
`define BR_JMP         4'h0
`define BR_JZ          4'h1
`define BR_JNZ         4'h2
`define BR_JC          4'h3
`define BR_JNC         4'h4
`define BR_JPIN1       4'h5  // VIN[IN_BASE + RS] == 1
`define BR_JPIN0       4'h6  // VIN[IN_BASE + RS] == 0
`define BR_JSTUFF      4'h7  // stuff_hit == 1
`define BR_JTMO        4'h8  // tmo_flag == 1
`define BR_JTX_EMPTY   4'h9
`define BR_JRX_FULL    4'hA
`define BR_JRX_NEMPTY  4'hB
`define BR_DJNZ        4'hC  // RD <= RD - 1; branch if (RD - 1) != 0
`define BR_JEV         4'hD  // global_ev[RS] == 1
`define BR_CALL        4'hE
`define BR_RET         4'hF

// OP_LOOP (0xA)
`define LOOP_R2        4'h0  // count = R2[15:0]
`define LOOP_RS        4'h1  // count = RS[15:0]
`define LOOP_IMM4      4'h2  // count = {RD, RS} + 1 (1..16)
`define LOOP_32        4'h3  // count = 32
`define LOOP_8         4'h4  // count = 8
`define LOOP_INF       4'h5  // infinite wrap
`define LOOP_CANCEL    4'hF

// OP_FIFO (0xB)
`define FIFO_PULL_BLK  4'h0
`define FIFO_PULL_NBLK 4'h1
`define FIFO_PUSH_BLK  4'h2
`define FIFO_PUSH_NBLK 4'h3
`define FIFO_FLUSH     4'h4

// OP_SHMEM (0xC)
`define SHM_LDW        4'h0
`define SHM_STW        4'h1
`define SHM_LDW_POST   4'h2
`define SHM_STW_POST   4'h3
`define SHM_LDB        4'h4
`define SHM_STB        4'h5
// 4'h6..4'hF: reserved, no operation

// OP_CSR (0xD)
`define CSR_WRITE      4'h0
`define CSR_READ       4'h1
`define CSR_WRITEI     4'h2  // CSR[{RD,RS}] <= {24'b0, imm8}

// OP_BIT (0xE)
`define BIT_CRC_FEED   4'h0
`define BIT_TEST       4'h1
`define BIT_SET        4'h2
`define BIT_CLR        4'h3
`define BIT_STUFF_FEED 4'h4
`define BIT_ADD_DELAY  4'h5

// ============================================================================
// Per-Core CSR Addresses
// ============================================================================
`define CSR_PIN_CFG     4'h0
`define CSR_OUT_MASK    4'h1
`define CSR_OE_MASK     4'h2
`define CSR_PHASE_INC   4'h3  // [15:0] increment / 65536, [23:16] extra fraction / 256 of that
`define CSR_WAIT_TMO    4'h4
`define CSR_CRC_POLY    4'h5
`define CSR_CRC_INIT    4'h6
`define CSR_CRC_XOR     4'h7
`define CSR_CRC_CFG     4'h8
`define CSR_CRC_VAL     4'h9
`define CSR_SHIFTER_CNT 4'hA
`define CSR_PC_CUR      4'hB

// ============================================================================
// Global Shared Bus Word Addresses (10-bit word address)
// ============================================================================
// 0x000..0x1FF : 512 x 32-bit Shared SRAM (2 KB)
`define GADDR_TX_FIFO0  10'h200
`define GADDR_TX_FIFO1  10'h201
`define GADDR_TX_FIFO2  10'h202
`define GADDR_TX_FIFO3  10'h203
`define GADDR_RX_FIFO0  10'h204
`define GADDR_RX_FIFO1  10'h205
`define GADDR_RX_FIFO2  10'h206
`define GADDR_RX_FIFO3  10'h207
`define GADDR_FIFO_STAT 10'h208
`define GADDR_EVENTS    10'h209
`define GADDR_CTRL      10'h20A
`define GADDR_SYNC_EN   10'h20B
`define GADDR_TRACE     10'h20C
`define GADDR_CYCLE_CNT 10'h20D

// ============================================================================
// Host SPI Command Bytes
// ============================================================================
`define HCMD_IMEM_WR    8'h01
`define HCMD_IMEM_RD    8'h02
`define HCMD_BUS_WR     8'h03
`define HCMD_BUS_RD     8'h04
`define HCMD_CSR_WR     8'h05
`define HCMD_CSR_RD     8'h06
`define HCMD_STATUS     8'h07
`define HCMD_RUN_CTRL   8'h08

`endif
