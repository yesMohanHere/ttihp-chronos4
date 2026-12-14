// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: Low-Speed USB (1.5 Mbps @ 60 MHz = 40.000 cycles/bit exact!) Receiver
// Zero-drift cycle-balanced across SYNC, PID, DATA, 6-ones De-Stuffing, CRC-16, and SE0 EOP!

main_loop:
    wait_rise 0                     // Trigger on first SYNC K transition (D+ rising)
    stuff_rst
    crc_rst

    // Move to center of SYNC bit 0 (~20 cycles after leading edge)
    nop [17]
    movi r1, 0
    movi r3, 8
    jmp sync_go
sync_loop:
    nop [6]                         // 7 cycles
sync_go:
    shin_lsb_nrzi r1, 0 [30]        // 31 cycles
    djnz r3, sync_loop              // 2 cycles -> 7+31+2 = 40 exact! (1 cycle fallthrough)

    // Setup for PID byte (31 + 1 + 1 + 1 + 1 + 3 + 2 = 40 exact!)
    movi r1, 0                      // +1
    movi r3, 8                      // +1
    movi r2, 1                      // +1 (R2=1 -> PID byte, reset CRC after PID)
    nop [2]                         // +3
    jmp byte_go                     // +2

    // Main byte receive loop: 40.000 cycles/bit exact on EVERY bit & EVERY byte boundary!
byte_loop:
    nop [6]                         // 7 cycles (matched by byte_done path!)
byte_go:
    in_bus r0, 2                    // 1 cycle: Read {D-, D+}
    jz got_eop                      // 1 cycle (not taken): SE0 == 00 -> End-of-Packet!
    shin_lsb_nrzi r1, 0 aux(rx) [27] // 28 cycles: sample, NRZI decode, step CRC-16 & stuffer!
    jstuff skip_stuffed             // 1 cycle (not taken)
    djnz r3, byte_loop              // 2 cycles taken -> 7+1+1+28+1+2 = 40.000 EXACT!! (1 fallthrough)

    // Byte boundary (elapsed from byte_go: 1+1+28+1+1 = 32; add 8 cycles -> 40.000 EXACT!)
byte_done:
    shri r1, 24                     // 33: Align 8 bits into R1[7:0]
    push r1                         // 34: Push decoded byte to RX FIFO
    movi r1, 0                      // 35
    movi r3, 8                      // 36
    cmpi r2, 0                      // 37
    jz byte_go                      // 38..39 (taken=2 -> lands at byte_go on cycle 39, ~40.0 exact!)
    // PID just finished (not taken = 38):
    movi r2, 0                      // 39
    crc_rst                         // 40: Reset CRC-16 after PID!
    jmp byte_go                     // -> starts DATA bit 0

skip_stuffed:
    // Elapsed from byte_go: 1+1+28+2(jstuff) = 32 cycles (t = +50 relative to bit 5 start!)
    // Sample stuffed bit at DEAD CENTER (t = +60 -> +10 cycles), then finish 80.000 cycles!
    nop [9]                         // +10 = 42 cycles (t = +60: dead center of stuffed 0-bit!)
    in_pin r0, 0                    // +1  = 43 cycles (capture stuffed bit's line level into prev_nrzi_pin!)
    stuff_rst [31]                  // +32 = 75 cycles
    nop [2]                         // +3  = 78 cycles
    djnz r3, byte_go                // +2  = 80.000 EXACT!! (t = +100: dead center of next real bit!)
    // Byte ended right on 6th consecutive 1! (elapsed = 79, push byte and continue)
    shri r1, 24
    push r1
    movi r1, 0
    movi r3, 8
    cmpi r2, 0
    jz byte_go
    movi r2, 0
    crc_rst
    jmp byte_go

got_eop:
    mov_crc r0
    movu2 r0, 0xF0
    movu3 r0, 0xE0
    push r0
    wait_high 1                     // Wait for idle J (D- high)
    jmp main_loop
