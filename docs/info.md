## How it works

**CHRONOS** (`tt_um_chronos4`) is a reprogrammable protocol emulator. Nothing about UART, SPI, USB or any other protocol is fixed in silicon. Two independent 32-bit VLIW cores run firmware that drives and samples the pins with single-cycle control.

- **Two cores, each with its own 256-instruction SRAM.** Every instruction can do a main operation, drive up to 4 "side-set" pins, step the CRC and bit-stuffer, and then wait 0 to 31 cycles.
- **Hardware loops** that return to the start with no extra cycle, and a 2-deep call stack.
- **Programmable CRC/LFSR and bit-stuffing monitor** in each core: any CRC width from 1 to 32 bits, and stuffing on runs of ones (USB, HDLC) or of identical bits (CAN).
- **Fractional 16-bit NCO and edge waits with timeout** for baud rates and clock recovery.
- **2 KB shared SRAM and FIFO mailboxes** between the cores and the host.
- **Pin crossbar:** either core can own any of the 20 protocol pins (5 inputs, 7 outputs, 8 bidirectional).
- **Triggered logic analyzer** that records `ui_in`, `uio_in`, `uo_out` and the event flags to the shared SRAM, up to 512 samples. It does not record `uio_out` or `uio_oe`. While it records continuously, cores that use the shared SRAM have to wait.

**Clock.** Static timing analysis of the current layout gives 35.4 MHz at the slow corner, 56.8 MHz at the typical corner and 87.2 MHz at the fast corner. The supplied protocol tests are simulated at 60 MHz, which is above the typical-corner result. At another clock, the NCO step and the delays in the firmware must be adjusted.

## How to test

1. **Connect the host SPI** (mode 0, MSB first): `ui[0]` clock, `ui[1]` data in, `ui[2]` chip select (active low), `uo[0]` data out. Keep each half-period of the SPI clock at 3 or more chip clock cycles.
2. **Assemble a program:** `python3 tools/chronos_asm.py firmware/uart_tx.asm`.
3. **Load and start it:** write the instructions with command `0x01`, set the core's pin configuration with `0x05`, and start the cores with `0x08`. Use `0x03` and `0x04` to write and read the FIFOs and the shared SRAM. The frames are described in `docs/ARCHITECTURE.md`.

### Supplied firmware

| Protocol | Files | Status |
|---|---|---|
| UART | `uart_tx.asm`, `uart_rx.asm` | Tested at 1.5 Mbaud. 9600 baud is 4.6% off at 60 MHz. |
| SPI master | `spi_master.asm` | Mode 0, one byte per chip select, 10 MHz |
| I2C controller | `i2c_controller.asm` | Address and one data byte, write only, about 2 MHz, with clock stretching |
| USB low speed | `usb_ls_tx.asm`, `usb_ls_rx.asm` | TX to RX loopback works. Some transmitted bits are up to 5 cycles long. |
| 10BASE-T | `eth10b_tx.asm`, `eth10b_rx.asm` | TX to RX loopback works. One preamble interval is too long. |
| CAN | `can_tx.asm` | Demonstrates bit-stuffing and CRC-15. The frame does not conform to the standard. |
| JTAG | `jtag_master.asm` | Shifts up to 32 bits of TMS, TDI and TDO |
| Bridge and trace | `bridge_and_trace.asm` | UART to SRAM log to second core, with a triggered trace |

All known limitations are in section 9 of `docs/ARCHITECTURE.md`.

## External hardware

None is needed to load programs and run loopback tests. To connect to real devices:

- **I2C:** pull-up resistors to 3.3 V on SDA and SCL (for example 4.7 kΩ).
- **USB low speed:** a USB breakout with series resistors, and a 1.5 kΩ pull-up on `D-` on the device side. The supplied transmitter does not drive the output enable.
- **10BASE-T:** an isolation transformer and suitable line interface.
- **CAN:** a 3.3 V CAN transceiver.
