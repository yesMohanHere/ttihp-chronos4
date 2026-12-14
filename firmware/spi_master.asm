// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: SPI Master (Mode 0, MSB-first, 8-bit transfers, Parallel Side-Set SCK/CS)
// Uses:
//   OUT_BASE  + 0 = MOSI
//   IN_BASE   + 0 = MISO
//   SIDE_BASE + 0 = SCK, SIDE_BASE + 1 = CS_N (side_width = 2)
//   TX FIFO       = byte in bits [31:24] (MSB-aligned)
//   RX FIFO       = received byte in bits [7:0]
//   Optional live CRC computed on TX/RX simultaneously via aux(tx)/aux(rx)!

start:
    nop side(2)             // Idle: CS_N=1, SCK=0
main_loop:
    pull r0 side(2)         // Wait for byte to transfer
    movi r1, 0 side(0) [1]  // Assert CS_N=0, SCK=0, hold 2 cycles setup
    loop_8 bit_end          // Zero-overhead 8-bit full-duplex transfer!
    shout_msb r0, 0 side(0) aux(tx) [2]  // Drive MOSI while SCK=0 (3 cycles)
bit_end:
    shin_msb  r1, 0 side(1) aux(rx) [2]  // Sample MISO on SCK=1 (3 cycles -> 10 MHz SPI @ 60 MHz!)
    push r1 side(0) [1]     // Drop SCK=0, push RX byte to RX FIFO
    jmp main_loop side(2)   // Deassert CS_N=1
