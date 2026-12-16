// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: UART Transmitter (8N1, NCO baud rate with optional tick prescaler)
// Uses:
//   OUT_BASE + 0 = UART TX pin (idle HIGH)
//   WAIT_TMO     = N, NCO ticks per bit (0 or 1 = one tick per bit). Read once, at start.
//   PHASE_INC    = round(N * baud * 65536 / f_clk)
//   TX FIFO      = bytes to transmit in bits [7:0]
//
// PHASE_INC is a 16-bit integer, so with one tick per bit a low baud rate rounds badly:
// 9600 baud at 60 MHz needs 10.49 and gets 10, which is 4.6% slow. Counting N ticks per
// bit makes PHASE_INC larger by N and the rounding error smaller by N:
//   9600 baud at 60 MHz: N = 35, PHASE_INC = 367 (error below 0.001%).
// With N >= 2 the tick period must be at least 5 clock cycles (PHASE_INC <= 13107).

start:
    out_pin 0, 1            // Idle line HIGH
    csrr r2, WAIT_TMO       // R2 = N (the UART uses no timed wait, so this CSR is free)
    cmpi r2, 2
    jnc prescaled           // N >= 2: count ticks

// --- One NCO tick per bit ---
main_loop:
    pull r0                 // Blocking pull next byte from TX FIFO
    phase_rst 0             // Align fractional NCO phase to start of frame
    out_pin 0, 0            // Drive START bit (0)
    wait_tick               // Hold for 1 bit period
    loop_8 bit_end          // Zero-overhead 8-bit loop
    shout_lsb r0, 0         // Shift LSB out to TX pin
bit_end:
    wait_tick               // Hold each data bit for 1 exact NCO bit period
    out_pin 0, 1            // Drive STOP bit (1)
    wait_tick               // Hold STOP bit for 1 bit period
    jmp main_loop

// --- N NCO ticks per bit ---
prescaled:
    pull r0
    shli r0, 1              // Frame, sent LSB first: START (0), 8 data bits, STOP (1)
    bit_set r0, 9
    movi r3, 10             // R3 = bits left in the frame
    phase_rst 0 [2]         // START leaves 3 cycles after phase 0, like every later bit
tx_bit:                     // leaves 3 cycles after its tick (wait_tick, djnz, refetch)
    shout_lsb r0, 0
    loop_reg r2, tx_tick
tx_tick:
    wait_tick               // N ticks = 1 bit period
    djnz r3, tx_bit
    jmp prescaled
