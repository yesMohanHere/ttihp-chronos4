// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: Low-Speed USB (1.5 Mbps @ 60 MHz = 40 cycles/bit) Transmitter
//
// Sends SYNC, PID, data bytes, CRC-16 and SE0 EOP with NRZI coding and 6-ones bit stuffing.
// Every bit and every stuff bit lasts exactly 40 cycles, on every path.
//
// TX FIFO protocol:
//   Word 0: number of bytes N that follow (PID + data bytes, >= 1)
//   Words 1..N: one byte each, PID first
//
// Pins: D+ = OUT_BASE, D- = OUT_BASE + 1. The drivers are enabled from 5 cycles before SYNC to
// one bit time of J after SE0, and off in between. For that the pins must have an output enable
// (uio[0..7]) and OE_MASK must include them.
//
// Timing: send_bits shifts out R3 bits of R0. T is the cycle in which a bit is driven, so the
// next bit must be driven at T+40. send_bits returns to its caller at T+14 of the last bit, and
// the caller must call it again at T+38. R0, R3 = send_bits, R2 = bytes left, R1 = scratch.

start:
    out_diff_set 2                  // Idle J (D+=0, D-=1), drivers off
main_loop:
    pull r2                         // N
    stuff_rst
    movi r1, 3
    out_oe_reg r1, 2                // Drive J
    movi r0, 0x80                   // SYNC, LSB first: KJKJKJKK. Its final 1 counts for stuffing
    movi r3, 8
    call send_bits

    pull r0                         // T+14: PID
    movi r3, 8 [22]                 // T+15
    call send_bits                  // T+38
    crc_rst [1]                     // T+14: the CRC covers the data bytes only

next_byte:
    subi r2, 1                      // T+16
    jz send_crc                     // T+17
    pull r0                         // T+18
    movi r3, 8 [18]                 // T+19
    call send_bits                  // T+38
    jmp next_byte                   // T+14

send_crc:
    mov_crc r0                      // T+19
    movi r3, 16 [17]                // T+20
    call send_bits                  // T+38

    // End of packet: SE0 for 2 bit times, J for 1 bit time, then release the bus
    nop [25]                        // T+14
    out_diff_set 0 [31]             // T+40
    nop [31]
    nop [15]                        // 80 cycles of SE0
    out_diff_set 2 [31]             // E = end of SE0
    movi r1, 0 [7]                  // E+32
    out_oe_reg r1, 2                // E+40
    nop [31]                        // With the setup of the next packet: its first K is at E+83
    jmp main_loop                   // or later, at least 2 bit times after SE0

bit_pad:
    nop [26]                        // T+13
send_bits:
    shout_lsb_nrzi r0, 0 aux(tx) [9] // T
    jstuff stuff_bit                // T+10
bit_done:
    djnz r3, bit_pad                // T+11
    ret                             // T+12
stuff_bit:
    nop [27]                        // T+12
    out_diff_tog [8]                // T+40 = T of the stuff bit: a 0 toggles the line
    jmp bit_done                    // T+9
