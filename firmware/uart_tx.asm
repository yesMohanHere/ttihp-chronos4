// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: UART Transmitter (8N1, Fractional NCO Baud Rate)
// Uses:
//   OUT_BASE + 0 = UART TX pin (idle HIGH)
//   PHASE_INC    = round(baud * 65536 / f_clk)
//   TX FIFO      = bytes to transmit in bits [7:0]

start:
    out_pin 0, 1            // Idle line HIGH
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
