// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: UART Receiver (8N1, Edge-Synced Auto-Snap NCO, optional tick prescaler)
// Uses:
//   IN_BASE + 0 = UART RX pin
//   PIN_CFG.AUTO_SNAP = 1 (snaps PHASE_ACC to 0x8000 = half a tick on falling edge!)
//   WAIT_TMO    = N, NCO ticks per bit (0 or 1 = one tick per bit). Read once, at start.
//   PHASE_INC   = round(N * baud * 65536 / f_clk)
//   RX FIFO     = received bytes in bits [7:0] (shifted LSB-first into R1[31:24], >> 24)
//
// N >= 2 is for low baud rates, where PHASE_INC alone rounds too coarsely (see uart_tx.asm):
//   9600 baud at 60 MHz: N = 35, PHASE_INC = 367.
// Use an odd N: ticks come 0.5, 1.5, 2.5, ... tick periods after the start edge, so only an
// odd N puts one exactly mid-bit. An even N samples half a tick (1/2N of a bit) early.
// With N >= 2 the tick period must be at least 5 clock cycles (PHASE_INC <= 13107).

start:
    csrr r2, WAIT_TMO       // R2 = N (the UART uses no timed wait, so this CSR is free)
    cmpi r2, 2
    jnc prescaled           // N >= 2: count ticks

// --- One NCO tick per bit ---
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

// --- N NCO ticks per bit ---
prescaled:
    mov r0, r2
    shli r0, 1
    add r0, r2
    addi r0, 1
    shri r0, 1              // R0 = (3N + 1) / 2 = ticks from start edge to center of bit 0
rx_frame:
    wait_fall 0             // START bit falling edge (auto-snaps NCO to half a tick)
    loop_reg r0, rx_first
rx_first:
    wait_tick               // 1.5 bit periods, to center of data bit 0
    movi r3, 8              // R3 = data bits left
rx_bit:
    shin_lsb r1, 0          // Sample bit into R1[31], shifting right
    loop_reg r2, rx_tick
rx_tick:
    wait_tick               // N ticks = 1 bit period, to center of next bit
    djnz r3, rx_bit
    shri r1, 24             // Now mid STOP bit. Align 8 received bits into R1[7:0]
    push r1                 // Push received byte to RX FIFO
    jmp rx_frame
