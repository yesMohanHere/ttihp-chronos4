// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: JTAG TAP Master (TCK, TMS, TDI, TDO)
// Pin mapping:
//   OUT_BASE  + 0 = TDI, OUT_BASE + 1 = TMS
//   IN_BASE   + 0 = TDO
//   SIDE_BASE + 0 = TCK (side_width = 1)
// TX FIFO protocol:
//   Word 0: bit count N (1..32)
//   Word 1: TDI data (LSB-first)
//   Word 2: TMS sequence (LSB-first)
// RX FIFO: captured TDO bits (LSB-first shifted into R1)

start:
    nop side(0)               // TCK idle LOW
main_loop:
    pull r2                   // R2 = bit count N
    pull r0                   // R0 = TDI bits
    pull r3                   // R3 = TMS bits
    movi r1, 0                // R1 = TDO capture
    loop_r2 jtag_end
    // Drive TMS (bit 0 of R3 -> pin 1) and TDI (shift LSB of R0 -> pin 0) with TCK=0
    bit_test r3, 0 side(0)
    jz tms_lo
    out_pin 1, 1
    jmp tms_done
tms_lo:
    out_pin 1, 0
tms_done:
    shri r3, 1
    shout_lsb r0, 0 side(0) [2] // Drive TDI with TCK=0
jtag_end:
    shin_lsb  r1, 0 side(1) [2] // Rising TCK=1: TAP samples TDI/TMS, we sample TDO!
    push r1 side(0)
    jmp main_loop
