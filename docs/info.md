## How it works

**CHRONOS** (`tt_um_chronos4`) is an open-source, dual-core, cycle-exact 32-bit VLIW protocol emulator ASIC designed for the Jane Street Protocol Emulator ASIC Competition on IHP 130nm SG13CMOS5L (`8x4` Tiny Tapeout tiles, `1.225 mm²`, `35.4 MHz` worst-case slow corner / `56.8 MHz` typical / `87.2 MHz` fast, `5.47 mW`).

Instead of hardcoding fixed UART/SPI/I2C blocks, CHRONOS combines **two independent 2-stage (`IF`→`EX`) 32-bit VLIW protocol engines**, **4 KB of hard IHP SRAM (3 macros)**, and general-purpose physical-layer hardware primitives so any serial or packet protocol can be implemented in firmware post-fabrication:

- **2 × `RM_IHPSG13_1P_256x32_c2_bm_bist` Dedicated Instruction SRAMs (2 KB total):** 256 × 32-bit VLIW instructions per core with zero fetch contention.
- **1 × `RM_IHPSG13_1P_512x32_c2_bm_bist` Shared Packet / Descriptor / Trace SRAM (2 KB):** Byte-masked (`A_BM`) shared buffer large enough for a full 1,518-byte Ethernet frame, USB descriptors, inter-core packet queues, or a 512-sample × 32-bit hardware logic-analyzer trace.
- **32-Bit VLIW Parallel Execution:** Every instruction simultaneously performs a main operation (ALU, shift, pin I/O, wait, branch, FIFO, or shared-bus access), a 4-bit parallel **Side-Set** (driving `VOUT`, open-drain `VOE`, or differential `D+/D-`/`SE0`), an **AUX** trigger (stepping the per-core programmable CRC/LFSR + bit-stuffer or pulsing a cross-core event), and a 5-bit exact cycle **DELAY** (`0..31` cycles).
- **Zero-Overhead Hardware Loops & 2-Deep Call Stack:** `LOOP` redirects `IF` with 0 branch bubbles (even for 1- and 2-instruction loops), enabling gapless **10.000 Mbps 10BASE-T Ethernet** (6 cycles/bit at 60 MHz) and **10–30 MHz SPI**.
- **Programmable CRC/LFSR & Bit-Stuffing Monitor (Per Core):** Supports any CRC width 1–32, arbitrary polynomial/init/XOR, LSB-first reflected (IEEE 802.3 CRC-32, USB CRC-5/16) or MSB-first (CAN CRC-15, CRC-16-CCITT), plus configurable run-length bit-stuffing (`stuff_mode=0` ones-only for USB/HDLC, `stuff_mode=1` identical-bits for CAN).
- **Fractional 16-Bit NCO + Edge-Triggered Wait with Timeout:** `WAIT_EDGE` latches edge direction (`EDGE_DIR` for self-clocked Manchester RX), optionally snaps NCO phase to half-bit (`AUTO_SNAP` for UART/USB clock recovery), and supports hardware timeout (`JTMO`) for End-of-Packet / bus idle detection.
- **Programmable Pin Crossbar & Hardware Logic Analyzer:** Either core can own or share any of the 20 protocol pins (`5 IN + 7 OUT + 8 BIDIR`). Either core can trigger a 512-sample × 32-bit pin/event trace into Shared SRAM for live bus debugging and fault injection.

## How to test

1. **Program & Control over Host SPI (Mode 0, 4 dedicated pins):**
   - `ui_in[0]` = `HOST_SCLK`, `ui_in[1]` = `HOST_MOSI`, `ui_in[2]` = `HOST_CS_N`, `uo_out[0]` = `HOST_MISO`.
   - Use the RP2350 demo board microcontroller (or `tools/chronos_host.py`) to load assembled firmware (`tools/chronos_asm.py firmware/*.asm`) into either halted core's IMEM (`cmd 0x01`), configure per-core CSRs (`cmd 0x05`), push/pop 4-deep TX/RX FIFOs or read/write Shared SRAM (`cmd 0x03`/`0x04`), and atomically start/stop both cores synchronously (`cmd 0x08`).
2. **Verified Protocol Firmware Included in `firmware/`:**
   - **UART** (`uart_tx.asm`, `uart_rx.asm`) — full-duplex fractional NCO + edge auto-snap.
   - **SPI Master** (`spi_master.asm`) — Modes 0–3, 10+ MHz with parallel side-set and live CRC.
   - **I2C Controller** (`i2c_controller.asm`) — true open-drain via `uio_oe`, clock stretching, ACK/NACK.
   - **Low-Speed USB 1.5 Mbps** (`usb_ls_tx.asm`, `usb_ls_rx.asm`) — NRZI differential, 6-ones bit-stuffing/de-stuffing, USB CRC-16, SE0 EOP.
   - **10BASE-T Ethernet 10 Mbps** (`eth10b_tx.asm`, `eth10b_rx.asm`) — exact 6-cycle/bit Manchester TX & self-clocked RX, gapless auto-pull/auto-push, IEEE 802.3 CRC-32.
   - **CAN Bus & JTAG** (`can_tx.asm`, `jtag_master.asm`) — CAN 5-identical-bit stuffing + CRC-15; JTAG TAP shift.
   - **Dual-Core Bridge + Logic Analyzer** (`bridge_and_trace.asm`) — autonomous cross-core UART bridge with Shared SRAM packet logging and magic-byte triggered 512-sample hardware trace capture.

## External hardware

- **Standard protocols (UART, SPI, JTAG):** Direct 3.3V digital connection to the Tiny Tapeout demo board Pmod headers.
- **I2C:** External pull-up resistors (e.g., 4.7 kΩ to 3.3V) on `uio[0]` (SDA) and `uio[1]` (SCL).
- **Low-Speed USB (1.5 Mbps):** 1.5 kΩ pull-up on `D-` and 22 Ω series resistors on a USB breakout Pmod.
- **10BASE-T Ethernet (10 Mbps):** Magnetic isolation transformer (e.g., Pulse H1102NL) + optional external 60 MHz ±50 ppm crystal oscillator driving `clk` for strict ±100 ppm IEEE 802.3 compliance.
- **CAN Bus:** Standard 3.3V CAN transceiver Pmod (e.g., SN65HVD230).
