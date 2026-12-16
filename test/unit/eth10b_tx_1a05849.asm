// TEST FIXTURE: firmware/eth10b_tx.asm as of 1a05849, plus .bit/.endbit lines.
// Kept as it was, including defect F2: do not fix it together with the firmware.
// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: 10BASE-T Ethernet (10.000 Mbps @ 60 MHz = 6 cycles/bit) Transmitter
//
// IEEE 802.3 10BASE-T Manchester Encoding:
//   - 1 bit = 6 cycles = 100 ns (EXACT 10.000 Mbps at 60 MHz!)
//   - Half-bit 1 (3 cycles): drive {~bit, bit}   (rising mid-bit = 1, falling mid-bit = 0)
//   - Half-bit 2 (3 cycles): drive { bit, ~bit}
//   - Zero-overhead hardware loop + Hardware Auto-Pull (shout_lsb_diff_auto)
//   - Live hardware IEEE 802.3 CRC-32 computed in parallel via aux(tx)
//   - ZERO gap cycles between Preamble, SFD, all N payload words, and CRC-32 FCS!
//
// TX FIFO protocol:
//   Word 0: payload 32-bit word count N (>= 1)
//   Words 1..N: 32-bit payload words (LSB-first)

start:
    out_diff_set 0                  // Idle TP_IDL (0,0)
main_loop:
    pull r2                         // R2 = payload word count N (>= 1)
    crc_rst                         // Reset IEEE 802.3 CRC-32 = 0xFFFFFFFF
    shli r2, 5                      // R2 = N * 32
    subi r2, 1                      // R2 = N * 32 - 1 (last payload bit handled outside auto-pull!)
    mov32 r0, 0x55555555            // Preamble first 32 bits

    // 1. Preamble (32 bits = 0x55555555) -> exact 6 cycles/bit
    loop_32 pre1_end
    .bit 6
    shout_lsb_diff r0, 0, inv [2]   // Half-bit 1: ~bit (3 cycles)
pre1_end:
    out_last_diff 0 [2]             // Half-bit 2:  bit (3 cycles)

    // 2. Preamble + SFD (32 bits = 0xD5555555)
    // Last bit of SFD hides `pull r0` and `loop_r2` inside its 3-cycle half-bit 2?
    // Even cleaner: run 31 bits in loop, then bit 31 hides `pull r0` + `loop_r2`!
    mov32 r0, 0xD5555555
    movi r3, 31
    loop_reg r3, sfd_end
    .bit 6
    shout_lsb_diff r0, 0, inv [2]   // 3 cycles
sfd_end:
    out_last_diff 0 [2]             // 3 cycles
    // SFD bit 31 (final '1' bit of 0xD5):
    .bit 6 if_ready
    shout_lsb_diff r0, 0, inv [2]   // Half-bit 1 (3 cycles)
    out_last_diff 0                 // Half-bit 2 cycle 0: drive final '1'
    pull r0                         // Half-bit 2 cycle 1: load first payload word!
    loop_r2 pay_end                 // Half-bit 2 cycle 2: arm (N*32 - 1)-bit payload loop!

    // 3. Payload bits 0 .. (N*32 - 2): gapless auto-pull + live IEEE 802.3 CRC-32!
    .bit 6 if_ready
    shout_lsb_diff_auto r0, 0, inv aux(tx) [2] // 3 cycles
pay_end:
    out_last_diff 0 [2]             // 3 cycles

    // Final payload bit (bit N*32 - 1, no auto-pull!) + seamless transition to FCS!
    .bit 6
    shout_lsb_diff r0, 0, inv aux(tx) [2] // Half-bit 1 (3 cycles, completes CRC-32!)
    out_last_diff 0                 // Half-bit 2 cycle 0: drive final payload bit
    mov_crc r0                      // Half-bit 2 cycle 1: grab finalized CRC-32!
    loop_32 fcs_end                 // Half-bit 2 cycle 2: arm 32-bit FCS loop!

    // 4. IEEE 802.3 CRC-32 FCS (32 bits, LSB-first) -> exact 6.000 cycles/bit!
    .bit 6
    shout_lsb_diff r0, 0, inv [2]   // 3 cycles
fcs_end:
    out_last_diff 0 [2]             // 3 cycles

    // 5. TP_IDL: End-of-Packet idle pulse (hold high >= 250 ns -> 16 cycles, then 0,0)
    .endbit
    out_diff_set 1 [15]
    out_diff_set 0 [15]
    jmp main_loop
