// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: SPI Master (modes 0-3, MSB first, full duplex, any number of bytes per frame)
// Uses:
//   OUT_BASE  + 0 = MOSI
//   IN_BASE   + 0 = MISO (clear its SYNC_EN bit for the largest sampling margin)
//   SIDE_BASE + 0 = SCK, SIDE_BASE + 1 = CS_N (side_width = 2)
//
// TX FIFO, one word per byte:
//   [31:24] = byte to send
//   [2:1]   = SPI mode {CPOL, CPHA}, read from the first word of a frame only
//   [0]     = 1: keep CS_N low, another byte follows. 0: last byte, release CS_N
//   A plain byte << 24 is therefore a one-byte frame in mode 0. If the next word is late, the
//   core waits with CS_N low and SCK idle, so a frame can be longer than the FIFO.
// RX FIFO, one word per byte: received byte in bits [7:0], upper bits 0.
//   The host must read it: the core waits with SCK idle while it is full.
// The CRC engine, if configured, is fed every MOSI bit and then the MISO bit of the same clock.
//
// Timing, with H = SCK half period in clk cycles (SCK = clk / 2H, 10 MHz at 60 MHz for H = 3):
//   - MOSI changes on the launching SCK edge, H cycles before the sampling edge.
//   - MISO is read by the instruction that fires 2H-1 cycles after the launching edge, late in
//     the bit, so a slow target and the input flops have most of the bit to settle.
//   - H = 2 is the fastest setting. To change the rate, edit both constants together.

.equ H_1, 2                 // H - 1
.equ H_2, 1                 // H - 2

start:
    nop side(2)             // CS_N=1, SCK=0
frame:
    pull r0                 // First word of a frame; SCK keeps the level of the last mode
    bit_test r0, 2
    jnz cpol1
    bit_test r0, 1
    jnz mode1

mode0:                      // CPOL=0, CPHA=0: launch on SCK=0, sample on SCK=1
    nop side(2) [H_1]       // SCK idle, CS_N=1
    nop side(0) [H_1]       // CS_N=0
mode0_byte:
    movi r1, 0
    loop_8 mode0_bit
    shout_msb r0, 0 side(0) aux(tx) [H_1]
    nop side(1) [H_2]
mode0_bit:
    shin_msb r1, 0 side(1) aux(rx)
    bit_test r0, 8 side(0)   // SCK idle; the "another byte follows" flag is now in bit 8
    push r1
    jz release0
    pull r0
    jmp mode0_byte

mode1:                      // CPOL=0, CPHA=1: launch on SCK=1, sample on SCK=0
    nop side(2) [H_1]       // SCK idle, CS_N=1
    nop side(0) [H_1]       // CS_N=0
mode1_byte:
    movi r1, 0
    loop_8 mode1_bit
    shout_msb r0, 0 side(1) aux(tx) [H_1]
    nop side(0) [H_2]
mode1_bit:
    shin_msb r1, 0 side(0) aux(rx)
    bit_test r0, 8 side(0)   // SCK idle; the "another byte follows" flag is now in bit 8
    push r1
    jz release0
    pull r0
    jmp mode1_byte

cpol1:
    bit_test r0, 1
    jnz mode3

mode2:                      // CPOL=1, CPHA=0: launch on SCK=1, sample on SCK=0
    nop side(3) [H_1]       // SCK idle, CS_N=1
    nop side(1) [H_1]       // CS_N=0
mode2_byte:
    movi r1, 0
    loop_8 mode2_bit
    shout_msb r0, 0 side(1) aux(tx) [H_1]
    nop side(0) [H_2]
mode2_bit:
    shin_msb r1, 0 side(0) aux(rx)
    bit_test r0, 8 side(1)   // SCK idle; the "another byte follows" flag is now in bit 8
    push r1
    jz release1
    pull r0
    jmp mode2_byte

mode3:                      // CPOL=1, CPHA=1: launch on SCK=0, sample on SCK=1
    nop side(3) [H_1]       // SCK idle, CS_N=1
    nop side(1) [H_1]       // CS_N=0
mode3_byte:
    movi r1, 0
    loop_8 mode3_bit
    shout_msb r0, 0 side(0) aux(tx) [H_1]
    nop side(1) [H_2]
mode3_bit:
    shin_msb r1, 0 side(1) aux(rx)
    bit_test r0, 8 side(1)   // SCK idle; the "another byte follows" flag is now in bit 8
    push r1
    jz release1
    pull r0
    jmp mode3_byte

release0:
    jmp frame side(2)       // CS_N=1, SCK=0
release1:
    jmp frame side(3)       // CS_N=1, SCK=1
