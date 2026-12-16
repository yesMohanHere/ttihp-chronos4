// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: I2C Controller (100/400 kHz, reads, writes, repeated START, clock stretching)
// Pin mapping (bidirectional pins uio[0..1], uio_out stays 0 -> open-drain via OE!):
//   OUT_BASE  + 0 = SDA_OE (1=pull low, 0=release high via pull-up)
//   OUT_BASE  + 1 = SCL_OE (1=pull low, 0=release high via pull-up)
//   IN_BASE   + 0 = SDA_IN, IN_BASE + 1 = SCL_IN (keep their SYNC_EN bits set)
//   SIDE_BASE = OUT_BASE, side_width = 2, side_is_oe = 1
//     side(0) = SDA=Z(1), SCL=Z(1)
//     side(1) = SDA=0,    SCL=Z(1)
//     side(2) = SDA=Z(1), SCL=0
//     side(3) = SDA=0,    SCL=0
//
// TX FIFO, one command word per message:
//   [31:24] = {7-bit address, R/W}
//   [23:16] = first data byte of a write (ignored for a read)
//   [15:8]  = N, number of further bytes: the message carries N + 1 data bytes
//   [0]     = 1: end with a repeated START, the next command follows. 0: end with a STOP
//   A write with N > 0 is followed by N words, each with one data byte in [31:24].
//   While a word is missing, the core waits with SCL low (or with the bus free between transfers).
// RX FIFO:
//   write: one word at the end. Bit 1 = address NACK, bit 0 = data NACK. The message ends at the
//          first NACK; the rest of its data words are discarded.
//   read:  one word per byte, {byte, 8'h00} in [15:0]. The core sends ACK after each byte and
//          NACK after the last one. If the address gets a NACK: the single word 2 instead.
//   The host must read it: the core waits with SCL low while it is full.
//
// Rate: CSR PHASE_INC sets a time unit U = 65536 / PHASE_INC clk cycles. SCL is low for 3 U and
// high for 2 U plus a few cycles; one SCL period takes 5 U + 6 cycles. At 60 MHz:
//   PHASE_INC = 2259 -> U = 29.0,  about 397 kHz (Fast-mode). Used if the host leaves it at 0.
//   PHASE_INC = 546  -> U = 120.0, about 99 kHz (Standard-mode)
// The high time counts from when SCL reads high, so a slow rise or a target that stretches the
// clock lengthens the period and never shortens the high time.
// Only one controller may be on the bus: there is no arbitration and no bus-busy check.

start:
    nop side(0)             // Release the bus
    csrr r0, PHASE_INC
    cmpi r0, 0
    jnz bus_free
    movi r0, 0xD3           // 2259 = 0x08D3
    movhi r0, 0x08
    csrw PHASE_INC, r0

bus_free:                   // SDA=Z, SCL=Z: 4 U before the next START, so that a slow SDA rise
    phase_rst               // still leaves the minimum bus free time
    wait_tick
    wait_tick
    wait_tick
    wait_tick
    pull r2                 // Next command

start_condition:            // SDA and SCL are high here
    nop side(1)             // SDA=0: START
    phase_rst
    wait_tick
    wait_tick
    nop side(3)             // SCL=0

    mov r3, r2
    shri r3, 8
    andi r3, 0xFF           // R3 = number of further bytes
    mov r0, r2
    bit_set r0, 23          // 9th bit = 1: release SDA for the ACK
    call clock9
    bit_test r2, 24         // R/W
    jnz read
    bit_test r1, 0
    jnz write_addr_nack
    mov r0, r2
    shli r0, 8

write_byte:                 // Data byte in R0[31:24]
    bit_set r0, 23
    call clock9
    bit_test r1, 0
    jnz write_data_nack
    subi r3, 1
    jc write_ok             // Borrow: that was the last byte
    pull r0
    jmp write_byte
write_ok:
    movi r1, 0
    jmp report

write_addr_nack:
    movi r1, 2
    jmp discard
write_data_nack:
    movi r1, 1
discard:                    // Drop the data words that belong to this message
    subi r3, 1
    jc report
    pull r0
    jmp discard

read:
    bit_test r1, 0
    jnz read_addr_nack
read_byte:
    movi r0, 0
    not r0, r0              // Release SDA for 8 data bits and the NACK...
    cmpi r3, 0
    jz read_clock
    bit_clr r0, 23          // ...but ACK if more bytes follow
read_clock:
    call clock9
    shri r1, 1              // Drop the ACK bit
    shli r1, 8
    push r1
    subi r3, 1
    jnc read_byte
    jmp finish
read_addr_nack:
    movi r1, 2

report:
    push r1
finish:                     // SCL=0, at least a few cycles old
    bit_test r2, 0
    jnz repeated_start

    wait_tick
    nop side(3)             // SDA=0
    wait_tick
    wait_tick
    nop side(1)             // Release SCL
    wait_high 1
    phase_rst
    wait_tick
    wait_tick
    nop side(0)             // Release SDA: STOP
    jmp bus_free

repeated_start:
    pull r2                 // Next command; the bus stays ours while we wait
    wait_tick
    nop side(2)             // Release SDA
    wait_tick
    wait_tick
    nop side(0)             // Release SCL
    wait_high 1
    phase_rst
    wait_tick
    wait_tick
    wait_tick
    jmp start_condition

// Subroutine: 9 clocks. Sends R0[31:23] on SDA (1 = release) and returns the 9 bits seen on the
// bus in R1[8:0]. Enter with SCL just gone low; returns in the same state.
clock9:
    movi r1, 0
    loop_imm 9, clock9_end
    wait_tick               // SDA holds for up to 1 U after SCL falls
    shout_msb_od r0, 0
    wait_tick
    wait_tick
    out_oe 1, 0             // Release SCL
    wait_high 1             // Clock stretching: wait until SCL is really high
    phase_rst
    wait_tick
    wait_tick
    shin_msb r1, 0          // Sample at the end of the high phase
clock9_end:
    out_oe 1, 1             // SCL=0
    ret
