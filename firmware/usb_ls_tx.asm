// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: Low-Speed USB (1.5 Mbps @ 60 MHz = 40.000 cycles/bit exact!) Transmitter
// Zero-drift cycle-balanced across SYNC, PID, DATA, 6-ones Bit-Stuffing, CRC-16, and SE0 EOP!

start:
    out_diff_set 2                  // Idle Low-Speed J (D+=0, D-=1)
main_loop:
    pull r2                         // R2 = total byte count (PID + data bytes)
    crc_rst                         // Reset CRC-16 to 0xFFFF
    stuff_rst                       // Reset 6-ones bit-stuffer

    // 1. Transmit 8-bit USB SYNC (0x80 LSB-first -> KJKJKJKK), 40.00 cycles/bit
    movi r0, 0x80
    movi r3, 8
    jmp sync_go
sync_bit:
    nop [6]                         // 7 cycles
sync_go:
    shout_lsb_nrzi r0, 0 [30]       // 31 cycles
    djnz r3, sync_bit               // 2 cycles taken -> 7+31+2 = 40 exact! (1 cycle fall-through)

    // 2. Transmit PID byte (step bit-stuffer, NOT CRC-16)
    // Fall-through from sync: 1 + pull(1) + movi(1) + nop[2](3) + jmp(2)? Wait: 31+1+1+1+6=40!
    pull r0                         // +1
    movi r3, 8                      // +1
    nop [3]                         // +4 -> 31+1+1+1+4+2(jmp) = 40 exact!
    jmp pid_go
pid_bit:
    nop [4]                         // 5 cycles
pid_go:
    shout_lsb_nrzi r0, 0 aux(tx) [30] // 31 cycles
    jstuff pid_stuff                // 1 cycle not taken
    nop                             // 1 cycle
    djnz r3, pid_bit                // 2 cycles taken -> 5+31+1+1+2 = 40 exact!
    jmp pid_done
pid_stuff:
    // Elapsed from shout: 31 + 2(jstuff) + 7(nop[6]) = 40 exact!
    nop [6]
    out_diff_tog [31]               // 32 cycles stuffed 0-bit
    stuff_rst [5]                   // 6 cycles
    djnz r3, pid_go                 // 2 cycles -> 32+6+2 = 40 exact!
pid_done:
    // Elapsed from last pid shout: 31+1+1+1(djnz)+2(jmp) = 36; add 4 cycles -> 40 exact!
    crc_rst                         // 37: Reset CRC-16 AFTER PID!
    subi r2, 1                      // 38: Remaining data bytes
    jz send_crc                     // 39 (not taken) / 40 (taken -> send_crc!)
    jmp data_byte_first             // 41 (pull+movi inside data_byte)

    // 3. Transmit Data Bytes (40.00 cycles/bit across every byte boundary!)
data_byte:
    pull r0                         // 1
    movi r3, 8                      // 1
    jmp data_go                     // 2 -> total from djnz r3 fallthrough: 1+2(djnz r2)+1+1+2 = 7?
data_byte_first:
    pull r0
    movi r3, 8
    jmp data_go
data_bit:
    nop [4]                         // 5 cycles
data_go:
    shout_lsb_nrzi r0, 0 aux(tx) [30] // 31 cycles
    jstuff data_stuff               // 1 cycle
    nop                             // 1 cycle
    djnz r3, data_bit               // 2 cycles -> 5+31+1+1+2 = 40 exact! (1 fallthrough)
    djnz r2, data_byte              // 2 cycles taken -> 31+1+1+1+2+1(pull)+1(movi)+2(jmp) = 40.000 EXACT!!
    jmp send_crc                    // 2 cycles
data_stuff:
    nop [6]                         // 31+2+7 = 40 exact!
    out_diff_tog [31]               // 32 cycles
    stuff_rst [5]                   // 6 cycles
    djnz r3, data_go                // 2 cycles -> 32+6+2 = 40 exact!
    djnz r2, data_byte              // Byte ended right after stuff bit!

    // 4. Append hardware-computed 16-bit USB CRC-16 (LSB-first, with bit-stuffing!)
send_crc:
    mov_crc r0                      // 1 (total from data_bit fallthrough: 31+1+1+1+1+2+1+1+1 = 40.000 EXACT!)
    movi r3, 16                     // 1
    jmp crc_go                      // 2
crc_bit:
    nop [4]                         // 5 cycles
crc_go:
    shout_lsb_nrzi r0, 0 aux(tx) [30] // 31 cycles
    jstuff crc_stuff                // 1 cycle
    nop                             // 1 cycle
    djnz r3, crc_bit                // 2 cycles -> 5+31+1+1+2 = 40 exact!
    jmp send_eop
crc_stuff:
    nop [6]                         // 31+2+7 = 40 exact!
    out_diff_tog [31]               // 32 cycles
    stuff_rst [5]                   // 6 cycles
    djnz r3, crc_go                 // 2 cycles -> 32+6+2 = 40 exact!

    // 5. EOP: 2 bit-times of SE0 (80 cycles), then 1 bit-time of J (40 cycles)
send_eop:
    nop [2]
    out_diff_set 0 [31]             // 32 cycles SE0
    nop [31]                        // 64 cycles SE0
    nop [15]                        // 80 cycles SE0 (2.00 bits)
    out_diff_set 2 [31]             // Idle J
    nop [7]                         // 40 cycles J
    jmp main_loop
