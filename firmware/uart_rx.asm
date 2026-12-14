// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: UART Receiver (8N1, Edge-Synced Auto-Snap NCO)
// Uses:
//   IN_BASE + 0 = UART RX pin
//   PIN_CFG.AUTO_SNAP = 1 (snaps PHASE_ACC to 0x8000 = half-bit on falling edge!)
//   PHASE_INC   = round(baud * 65536 / f_clk)
//   RX FIFO     = received bytes in bits [7:0] (shifted LSB-first into R1[31:24], >> 24)

main_loop:
    wait_fall 0             // Wait for START bit falling edge (auto-snaps NCO to 0.5 bit!)
    wait_tick               // Wait 0.5 bit to center of START bit
    wait_tick               // Wait 1.0 bit to center of data bit 0
    movi r1, 0              // Clear RX shift register
    loop_8 bit_end          // Zero-overhead 8-bit sample loop
    shin_lsb r1, 0          // Sample bit into R1[31], shifting right
bit_end:
    wait_tick               // Advance 1.0 bit period to center of next bit
    shri r1, 24             // Align 8 received bits into R1[7:0]
    push r1                 // Push received byte to RX FIFO
    jmp main_loop
