## How it works

**CHRONOS** (`tt_um_chronos4`) is a reprogrammable protocol emulator. Nothing about UART, SPI, USB or any other protocol is fixed in silicon. Two independent 32-bit VLIW cores run firmware that drives and samples the pins with single-cycle control.

- **Two cores, each with its own 256-instruction SRAM.** Every instruction can do a main operation, drive up to 4 "side-set" pins, step the CRC and bit-stuffer, and then wait 0 to 31 cycles.
- **Hardware loops** that return to the start with no extra cycle, and a 2-deep call stack.
- **Programmable CRC/LFSR and bit-stuffing monitor** in each core: any CRC width from 1 to 32 bits, and stuffing on runs of ones (USB, HDLC) or of identical bits (CAN).
- **Fractional 24-bit NCO and edge waits with timeout** for baud rates and clock recovery.
- **2 KB shared SRAM and FIFO mailboxes** between the cores and the host.
- **Pin crossbar:** either core can own any of the 20 protocol pins (5 inputs, 7 outputs, 8 bidirectional).
- **Triggered logic analyzer** that records `ui_in`, `uio_in`, `uo_out` and the event flags to the shared SRAM, up to 512 samples. It does not record `uio_out` or `uio_oe`. While it records continuously, cores that use the shared SRAM have to wait.

**Clock.** Static timing analysis of the last published layout (commit `1a05849`) gives 35.4 MHz at the slow corner, 56.8 MHz at the typical corner and 87.2 MHz at the fast corner for paths between registers. Paths from the input pins are slower. The supplied protocol tests are simulated at 60 MHz, which is above the typical-corner result. At another clock, the NCO step and the delays in the firmware must be adjusted.

## How to test

1. **Connect the host SPI** (mode 0, MSB first): `ui[0]` clock, `ui[1]` data in, `ui[2]` chip select (active low), `uo[0]` data out. Keep each half-period of the SPI clock at 3 or more chip clock cycles.
2. **Assemble a program:** `python3 tools/chronos_asm.py firmware/uart_tx.asm`.
3. **Load and start it:** write the instructions with command `0x01`, set the core's pin configuration with `0x05`, and start the cores with `0x08`. Use `0x03` and `0x04` to write and read the FIFOs and the shared SRAM. The frames are described in `docs/ARCHITECTURE.md`.

### Supplied firmware

| Protocol | Files | Status |
|---|---|---|
| UART | `uart_tx.asm`, `uart_rx.asm` | Tested from 9600 baud to 2 Mbaud |
| SPI master | `spi_master.asm` | Modes 0 to 3, full duplex, frames of any length, 10 MHz |
| I2C controller | `i2c_controller.asm` | 100 and 400 kHz, reads, writes, repeated START, clock stretching |
| USB low speed | `usb_ls_tx.asm`, `usb_ls_rx.asm` | Data packets. The receiver needs a sender within about 0.25% of its own clock. |
| 10BASE-T | `eth10b_tx.asm`, `eth10b_rx.asm` | Frames at 10 Mbps. The receiver tolerates ±5 ns of jitter. |
| CAN | `can_tx.asm` | Transmit only, 0 to 8 data bytes, 500 kbit/s at 60 MHz by default |
| JTAG | `jtag_master.asm` | Shifts up to 32 bits of TMS, TDI and TDO |
| Bridge and trace | `bridge_and_trace.asm` | UART to SRAM log to second core, with a triggered trace |

The host interface of each program (FIFO words and CSR values) is described at the top of its source file. Rates are for a 60 MHz clock and scale with it.

All known limitations are in section 9 of `docs/ARCHITECTURE.md`.

## External hardware

None is needed to load programs and run loopback tests. To connect to real devices:

- **I2C:** pull-up resistors to 3.3 V on SDA and SCL (for example 4.7 kΩ).
- **USB low speed:** a USB breakout with series resistors, and a 1.5 kΩ pull-up on `D-` on the device side. Put both data lines on `uio` pins, include them in `OE_MASK`, and the transmitter releases the bus between packets.
- **10BASE-T:** an isolation transformer and suitable line interface.
- **CAN:** a 3.3 V CAN transceiver. Connect its TXD input to a `uio` pin with a pull-up. The `uo` pins are 0 from reset until the firmware starts, which would hold the bus dominant.
