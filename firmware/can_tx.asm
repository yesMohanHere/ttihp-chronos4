// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: classical CAN 2.0A (11-bit identifier) frame transmitter, 0 to 8 data bytes
//
// Pins
//   OUT_BASE + 0 = CAN_TX (recessive = 1, dominant = 0)
//   CAN_TX may be a uo_out pin or a uio pin. A uo_out pin is 0 (dominant) from reset until the
//   first instruction runs. A uio pin with its OE_MASK bit set is high-impedance during that
//   time, so a pull-up on the transceiver's TXD input keeps the bus recessive from reset on.
//
// CSRs set by the host before it starts the core
//   CRC_POLY = 0x4599, CRC_INIT = 0, CRC_XOR = 0
//   CRC_CFG: lsb_first = 0, width = 15, stuff_lim = 5, stuff_mode = 1 (identical bits)
//
// TX FIFO, 2 to 4 words per frame
//   Word 0    first 32 bits of SOF..data field, unstuffed, MSB first, left-aligned:
//             SOF(0), 11 ID, RTR, IDE(0), r0(0), 4 DLC, data...
//   Word 1    number of bits in SOF..data field: 19 + 8 per data byte (19 to 83)
//   Word 2    bits 32 to 63, only if word 1 > 32
//   Word 3    bits 64 to 82, only if word 1 > 64
//   The frame starts only when all of its words have arrived, so the host may be slow.
//   A frame may fill the whole 4-word FIFO: the host must not push to a full one.
//   The firmware adds the CRC, the stuff bits and everything after the CRC. CRC_VAL keeps the
//   CRC of the last frame until the next one starts.
//
// Bit time = 2 * HOLD + 14 clocks, the same for every bit:
//   HOLD           23         53          113         233
//   clocks/bit     60         120         240         480
//   at 60 MHz      1 Mbit/s   500 kbit/s  250 kbit/s  125 kbit/s
//   It depends only on instruction counts: no input, NCO or hardware loop is used.
//   A taken branch takes 2 clocks, every other instruction 1 + DELAY.
//
// Transmit only: it does not arbitrate, check the ACK slot, or send error frames.
//
// Registers: R0 = shift register, R1 = bits left in R0, R2 = bits left in the field, R3 = scratch

.equ HOLD, 53

start:
    out_pin 0, 1                  // Recessive first...
    out_oe 0, 1                   // ...and only then enable the driver (no effect on uo_out)
    movi r1, 11                   // A node must see 11 recessive bits before it may transmit

// ---- Recessive bus for R1 bit times ------------------------------------------------------
idle_bit:
    movi r3, HOLD
    add_delay r3
    add_delay r3
    nop [8]
    djnz r1, idle_bit

// ---- Fetch a frame -----------------------------------------------------------------------
    pull r0                       // Bits 0..31
    pull r2                       // Bit count
    mov r1, r2
    subi r1, 1
    shri r1, 5                    // R1 = words still needed: 0, 1 or 2
wait_words:
    mov_status r3
    shri r3, 20
    andi r3, 11                   // {full, empty, level[1:0]} without empty: 0..3, or 8 if full
    cmp r3, r1
    jc wait_words                 // Never start a frame that could run dry

    crc_rst
    stuff_rst
    movi r1, 32

// ---- SOF..data field ---------------------------------------------------------------------
// Clock numbers count from the SHOUT. The next bit, stuffed or not, starts at 2*HOLD + 14.
data_bit:
    shout_msb r0, 0 aux(tx)       // 0: bit to pin, CRC and stuffer
    movi r3, HOLD
    add_delay r3
    add_delay r3
    jstuff data_stuff             // 2*HOLD + 4
    nop
data_next:                        // 8 clocks before the next bit
    djnz r2, data_more
    mov_crc r0
    shli r0, 17
    mov_bitrev r0, r0             // CRC bit 14 (sent first) is now R0[0]
    movi r2, 15
    nop [1]                       // Fall through into the CRC sequence
crc_bit:                          // 1 clock before the bit
    stuff_feed r0                 // Stuffer only: the CRC must not change any more
    shout_lsb r0, 0               // 0: bit to pin
    movi r3, HOLD
    add_delay r3
    add_delay r3
    jstuff crc_stuff              // 2*HOLD + 4. Also taken after the last CRC bit
    nop
crc_next:                         // 8 clocks before the next bit
    nop [4]
    djnz r2, crc_bit

// ---- CRC delimiter, ACK slot, ACK delimiter, 7 end-of-frame and 3 intermission bits -------
    nop [1]
    out_pin 0, 1
    movi r1, 13
    jmp idle_bit

// ---- Paths taken out of line -------------------------------------------------------------
data_more:                        // 6 clocks before the next bit
    djnz r1, data_same_word
    pull r0                       // Already in the FIFO, so this never waits
    movi r1, 32
    nop
    jmp data_bit
data_same_word:                   // 4 clocks before the next bit
    nop [1]
    jmp data_bit

// A stuff bit is the complement of the bit before it, which is bit 4 of the status word (only
// SHOUT changes it). OUT_REG and STUFF_FEED use R3[0] alone. The stuffer restarted its count at
// the hit; feeding it the stuff bit makes that bit the first one of the next run.
data_stuff:                       // 8 clocks before the stuff bit
    mov_status r3
    shri r3, 4
    xori r3, 1
    stuff_feed r3
    nop [3]
    out_reg r3, 1                 // 0: stuff bit to pin
    movi r3, HOLD
    add_delay r3
    add_delay r3
    jmp data_next                 // 2*HOLD + 4
crc_stuff:                        // The same for the CRC sequence
    mov_status r3
    shri r3, 4
    xori r3, 1
    stuff_feed r3
    nop [3]
    out_reg r3, 1
    movi r3, HOLD
    add_delay r3
    add_delay r3
    jmp crc_next
