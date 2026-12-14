// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Firmware: I2C Controller (True Open-Drain via VOE, Clock Stretching, 1-Byte Write)
// Pin mapping (bidirectional pins uio[0..1], uio_out stays 0 -> open-drain via OE!):
//   OUT_BASE  + 0 = SDA_OE (1=pull low, 0=release high via pull-up)
//   OUT_BASE  + 1 = SCL_OE (1=pull low, 0=release high via pull-up)
//   IN_BASE   + 0 = SDA_IN, IN_BASE + 1 = SCL_IN
//   SIDE_BASE = OUT_BASE, side_width = 2, side_is_oe = 1
//     side(0) = SDA=Z(1), SCL=Z(1)
//     side(1) = SDA=0,    SCL=Z(1)
//     side(2) = SDA=Z(1), SCL=0
//     side(3) = SDA=0,    SCL=0
//   TX FIFO word: [31:24] = {7-bit addr, R/W}, [23:16] = data byte
//   RX FIFO word: bit[1] = addr NACK, bit[0] = data NACK

start:
    nop side(0) [7]         // Bus idle: SDA=Z, SCL=Z
main_loop:
    pull r0 side(0)         // Pull {addr_rw[31:24], data[23:16]}
    movi r3, 0              // NACK accumulator

    // START condition: pull SDA low while SCL is high, then pull SCL low
    nop side(1) [7]         // SDA=0, SCL=Z
    nop side(3) [7]         // SDA=0, SCL=0

    // Send 8-bit Address + R/W (MSB-first, open-drain!)
    call send_byte_ack
    mov r3, r1              // Save addr ACK bit

    // Send 8-bit Data byte (MSB-first, open-drain!)
    call send_byte_ack
    shli r3, 1
    or r3, r1               // R3 = {addr_nack, data_nack}

    // STOP condition: ensure SDA=0 while SCL=0, release SCL, wait stretch, release SDA
    nop side(3) [7]         // SDA=0, SCL=0
    nop side(1) [7]         // SDA=0, SCL=Z
    wait_high 1             // Respect target clock stretching on SCL!
    nop side(0) [7]         // SDA=Z, SCL=Z (STOP!)

    push r3                 // Report ACK/NACK status to Host
    jmp main_loop

// Subroutine: shift 8 bits MSB-first from R0 via open-drain SDA, then sample ACK into R1
send_byte_ack:
    loop_8 bit_end
    shout_msb_od r0, 0 [7]  // Drive SDA open-drain (~bit -> OE) while SCL=0
    out_oe 1, 0 [3]         // Release SCL (high)
    wait_high 1 [7]         // Clock stretching support! Wait until SCL is actually high
bit_end:
    out_oe 1, 1 [7]         // Pull SCL low
    // 9th clock: ACK bit from target
    out_oe 0, 0 [3]         // Release SDA so target can pull low for ACK
    out_oe 1, 0 [3]         // Release SCL
    wait_high 1 [5]         // Support clock stretching on ACK bit too!
    in_pin r1, 0            // Sample SDA (0=ACK, 1=NACK)
    out_oe 1, 1 [7]         // Pull SCL low
    ret
