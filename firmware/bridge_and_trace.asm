// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: Multi-Core Autonomous Protocol Bridge & Packet Mover (Core 2)
// Demonstrates Cross-Core FIFO Mailboxes + 2 KB Shared SRAM + Hardware Trace Trigger!
//
// Reads words from Core 1's RX FIFO (GADDR_RX_FIFO1 = 0x205), stores them into
// Shared SRAM (0x000..), triggers Hardware Trace on magic header 0xA5, and
// forwards each byte straight into Core 0's TX FIFO (GADDR_TX_FIFO0 = 0x200)!

start:
    movi r2, 0                // R2 = Shared SRAM write pointer (0x000)
    mov32 r3, GADDR_FIFO_STAT // R3 = 0x208 (FIFO status register)
poll_rx:
    ldw r0, r3, 0             // Read FIFO status word
    // Core 1 status is in bits [15:8]; bit[10] = RX_EMPTY!
    bit_test r0, 10
    jnz poll_rx               // Wait while Core 1 RX FIFO is empty

    // Pop received word from Core 1 RX FIFO (0x205)
    mov32 r1, GADDR_RX_FIFO1
    ldw r0, r1, 0

    // Save word into 2 KB Shared SRAM at [R2++]
    stw_post r0, r2

    // If word == 0xA5, fire Hardware Logic Analyzer Trace Trigger with tag 0xA5!
    cmpi r0, 0xA5
    jnz fwd_word
    trig_trace 0xA5

fwd_word:
    // Forward word directly into Core 0 TX FIFO (0x200) -> autonomous bridge!
    mov32 r1, GADDR_TX_FIFO0
    stw r0, r1, 0
    jmp poll_rx
