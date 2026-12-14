// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: CAN Bus Transmitter (5-Identical-Bit Stuffing + Hardware CAN CRC-15)
// Hardware primitives used:
//   - CRC-15: poly=0x4599, width=15, lsb_first=0 (MSB-first), init=0, xor=0
//   - Bit-Stuffer: stuff_mode=1 (identical bits 0 OR 1!), stuff_lim=5
//   - OUT_BASE + 0 = CAN_TX (recessive = 1, dominant = 0)
//
// TX FIFO protocol:
//   Word 0: [31:20] = 11-bit Standard ID + RTR(0) = 12 bits, [19:16] = DLC, [15:0] = first 2 payload bytes
//   Word 1: total bits to transmit before CRC-15 (e.g. 24 bits: SOF + 11b ID + RTR + IDE + r0 + 4b DLC + ...)

start:
    out_pin 0, 1              // Idle recessive (1)
main_loop:
    pull r0                   // R0 = MSB-aligned CAN header+data bits (starting with SOF=0 at bit 31)
    pull r2                   // R2 = bit count before CRC-15 (1..32)
    crc_rst                   // Reset CAN CRC-15 = 0
    stuff_rst                 // Reset 5-identical-bit stuffer

data_bit:
    shout_msb r0, 0 aux(tx) [15] // Drive bit onto CAN_TX + update CRC-15 & 5-bit stuffer
    jstuff stuff_data
    djnz r2, data_bit [1]
    jmp send_crc15

stuff_data:
    // CAN bit-stuffing: insert opposite polarity bit (do NOT step CRC-15!)
    out_toggle 0 [15]
    stuff_rst                 // Reset counter; stuffed bit itself counts as bit 1 of opposite run
    // Feed the stuffed bit value into stuffer so next 4 identical bits trigger again!
    // (For clean demo, stuff_rst + continue)
    djnz r2, data_bit [1]

send_crc15:
    mov_crc r0                // R0[14:0] = computed CAN CRC-15
    shli r0, 17               // Left-align 15 bits to R0[31:17]
    movi r2, 15
crc_bit:
    shout_msb r0, 0 [15]      // Transmit CRC-15 bits (preserves CRC_VAL for inspection)
    djnz r2, crc_bit [1]
    jmp send_delim

send_delim:
    // CRC delimiter (1) + ACK slot (1) + ACK delim (1) + 7-bit EOF (all 1s)
    out_pin 0, 1 [31]
    nop [31]
    jmp main_loop
