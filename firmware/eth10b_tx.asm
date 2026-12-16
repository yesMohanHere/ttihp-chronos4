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
//   - At least 9.6 us (576 cycles) of idle line after every frame, so queued frames can be
//     pushed back to back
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
    movi r3, 31

    // 1. Preamble and first 6 SFD bits: 62 alternating bits = 31 times "10", one loop, 12 cycles each.
    //    A 1 is low then high, a 0 is high then low, so "10" is 3 low, 6 high, 3 low.
    loop_reg r3, pre_end
    out_diff_set 2 [2]              // 1, half-bit 1: low
    out_diff_set 1 [5]              // 1, half-bit 2 and 0, half-bit 1: high
pre_end:
    out_diff_set 2 [2]              // 0, half-bit 2: low

    // 2. Last two SFD bits, "11". The second hides `pull r0` and `loop_r2` in its half-bit 2.
    out_diff_set 2 [2]
    out_diff_set 1 [2]
    out_diff_set 2 [2]
    out_diff_set 1                  // Half-bit 2 cycle 0: drive final '1'
    pull r0                         // Half-bit 2 cycle 1: load first payload word!
    loop_r2 pay_end                 // Half-bit 2 cycle 2: arm (N*32 - 1)-bit payload loop!

    // 3. Payload bits 0 .. (N*32 - 2): gapless auto-pull + live IEEE 802.3 CRC-32!
    shout_lsb_diff_auto r0, 0, inv aux(tx) [2] // 3 cycles
pay_end:
    out_last_diff 0 [2]             // 3 cycles

    // Final payload bit (bit N*32 - 1, no auto-pull!) + seamless transition to FCS!
    shout_lsb_diff r0, 0, inv aux(tx) [2] // Half-bit 1 (3 cycles, completes CRC-32!)
    out_last_diff 0                 // Half-bit 2 cycle 0: drive final payload bit
    mov_crc r0                      // Half-bit 2 cycle 1: grab finalized CRC-32!
    loop_32 fcs_end                 // Half-bit 2 cycle 2: arm 32-bit FCS loop!

    // 4. IEEE 802.3 CRC-32 FCS (32 bits, LSB-first) -> exact 6.000 cycles/bit!
    shout_lsb_diff r0, 0, inv [2]   // 3 cycles
fcs_end:
    out_last_diff 0 [2]             // 3 cycles

    // 5. TP_IDL: End-of-Packet idle pulse (hold high >= 250 ns -> 16 cycles, then 0,0)
    out_diff_set 1 [15]
    out_diff_set 0

    // 6. Interframe gap: 576 cycles here plus 10 cycles of loop setup, jump and frame setup
    loop_32 gap_end
gap_end:
    nop [17]                        // 32 * 18 cycles
    jmp main_loop
