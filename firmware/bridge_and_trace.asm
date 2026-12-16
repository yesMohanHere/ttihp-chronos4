// SPDX-License-Identifier: Apache-2.0
// CHRONOS Firmware: Dual-Core Autonomous UART Bridge, Shared SRAM Logger & Trace Trigger
// Runs on Core 1 alongside uart_tx.asm on Core 0!
//
// Receives UART frames on VIN[IN_BASE] (with fractional NCO + AUTO_SNAP), logs every
// byte into the 2 KB Shared SRAM (0x000..), fires the 512-sample Hardware Logic Analyzer
// (TRIG_TRACE 0xA5) when magic byte 0xA5 arrives, and autonomously forwards each byte
// straight into Core 0's TX FIFO mailbox (GADDR_TX_FIFO0 = 0x200).

start:
    movi r2, 0                  // R2 = Shared SRAM log pointer (0x000)

main_loop:
    wait_fall 0                 // Start bit falling edge (auto-snaps NCO to 0.5 bit)
    wait_tick
    wait_tick                   // Center of bit 0
    movi r1, 0
    loop_8 bit_end
    shin_lsb r1, 0              // Sample bit into R1[31] (LSB-first right shift)
bit_end:
    wait_tick                   // Advance 1.0 bit
    shri r1, 24                 // R1 = decoded UART byte in [7:0]

    // Log received byte into 2 KB Shared SRAM at [R2++]
    stw_post r1, r2

    // Trigger 512-sample Hardware Logic Analyzer on magic byte 0xA5
    cmpi r1, 0xA5
    jnz fwd_tx0
    trig_trace 0xA5

fwd_tx0:
    // Forward byte directly into Core 0's TX FIFO mailbox (0x200) -> autonomous bridge.
    // The mailbox holds 4 words. If it is full, this STW stalls until Core 0 has taken a word, so
    // no forwarded byte is lost. Core 1 does not watch the RX pin while it stalls, so Core 0 must
    // keep sending at the RX baud rate or faster.
    mov32 r3, GADDR_TX_FIFO0
    stw r1, r3, 0
    jmp main_loop
