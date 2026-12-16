// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: 10BASE-T Ethernet (10.000 Mbps @ 60 MHz = 6 cycles/bit) Receiver
//
// Self-Clocked Manchester Recovery & Live CRC-32:
//   - Measured edge jitter tolerance at 0 and +-100 ppm bit rate offset (40 frames per point):
//     +-5 ns: no frame lost. +-10 ns: 26 to 32 of 40 received. +-15 ns: 0 to 9 of 40 received.
//   - Mid-bit transition every 6 cycles (rising = 1, falling = 0)
//   - Optional bit-boundary transition at t = +3 cycles (cleanly ignored!)
//   - SFD match -> CRC-32 accumulation -> auto-push 32-bit words to RX FIFO -> EOP timeout!
//   - Valid IEEE 802.3 frame produces exact CRC-32 magic residue 0xDEBB20E3 (with CRC_XOR=0)!

main_loop:
    crc_rst                         // Pre-reset IEEE 802.3 CRC-32 = 0xFFFFFFFF
    movi r1, 0
    mov32 r2, 0xD5555555            // Sliding match: 3x 0x55 preamble + 0xD5 SFD
sfd_hunt:
    wait_any 0                      // t=0: Lock onto mid-bit edge
    shin_lsb_edge r1, 0             // t=1: Shift EDGE_DIR into R1[31]
    cmp r1, r2                      // t=2: Match 0xD5555555?
    jnz sfd_hunt                    // t=3,4 (taken) -> armed at t=5 (1 cycle early!)

    // SFD matched! (jnz not taken = t=3)
    csrwi SHIFTER_CNT, 0            // t=4: Reset isr_cnt = 0 for clean 32-bit auto-push!
    // Bit 0 of payload (armed at t=5, edge arrives at t=6!)
    wait_any_tmo 0                  // t=5..6: Catch payload bit 0 mid-bit edge
    shin_lsb_edge_auto r1, 0 aux(rx) [2] // t=7,8,9: Shift bit 0 + step CRC-32
    loop_inf rx_end                 // t=10: Arm loop; next wait at t=11, 5 cycles after the edge as in
                                    // rx_bit, so a boundary edge that comes late (t=10) is skipped too

rx_bit:
    wait_any_tmo 0                  // t=0: Catch mid-bit edge (or EOP timeout!)
    jtmo frame_end                  // t=1: Exit on EOP timeout (1 cycle not taken!)
rx_end:
    shin_lsb_edge_auto r1, 0 aux(rx) [2] // t=2,3,4: Shift bit, step CRC-32, auto-push every 32b!

frame_end:
    loop_cancel                     // Stop infinite hardware loop
    mov_crc r0                      // Read CRC-32 residue (0xDEBB20E3 = VALID FRAME!)
    push r0                         // Push residue to RX FIFO as trailer
    ev_set 0x02                     // Signal Core 2 / Host that Ethernet frame arrived
    jmp main_loop
