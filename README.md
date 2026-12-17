# CHRONOS: Dual-Core Cycle-Exact VLIW Protocol Emulator ASIC

**CHRONOS** (`tt_um_chronos4`) is an open-source, reprogrammable protocol emulator for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/). It targets **IHP 130nm SG13CMOS5L** on `8x4` Tiny Tapeout tiles (`1.225 mm²`).

No protocol is fixed in silicon. Two independent 32-bit VLIW cores run firmware that controls the pins cycle by cycle.

**[View the layout in 3D](https://yesmohanhere.github.io/ttihp-chronos4/)** · [Architecture and ISA](docs/ARCHITECTURE.md) · [Verification and results](docs/VERIFICATION.md) · [Tiny Tapeout datasheet](docs/info.md)

## What is on the chip

- **Two cores**, each with its own 256-instruction SRAM. One instruction can do a main operation, drive up to 4 side-set pins, step the CRC and bit-stuffer, and then wait 0 to 31 cycles.
- **Hardware loops** with no extra cycle on the jump back, and a 2-deep call stack.
- **Protocol helpers in each core:** a programmable CRC/LFSR (1 to 32 bits), a bit-stuffing monitor, a fractional 24-bit NCO, edge waits with timeout, and 4-word TX and RX FIFOs.
- **Shared 2 KB SRAM and mailboxes** between the cores and the host.
- **Pin crossbar** for 20 protocol pins, with open-drain and differential output modes.
- **Triggered logic-analyzer trace**, up to 512 samples.

## Status

| Check | Result |
|---|---|
| Maximum clock between registers after layout | 35.4 MHz slow corner, **56.8 MHz typical**, 87.2 MHz fast |
| Setup and hold at the 32 ns target | No violations at any of the three corners |
| DRC, LVS, Tiny Tapeout precheck | Clean |
| Electrical warnings that remain | 292 max-slew, 31 max-capacitance, 16 max-fanout |
| Main tests, RTL and gate-level simulation | 10 of 10 pass on each |
| Defect and pin-level firmware tests, RTL simulation | All pass, except one test that marks a known trace defect |
| Formal proofs | 4 of 4 pass: FIFO, pin crossbar, shared bus, CRC/stuffer. The cores are not formally verified. |

**The layout and gate-level results are for commit `1a05849`.** The RTL has changed since then and has not been laid out yet. The protocol tests run at 60 MHz in simulation, which that layout does not reach at the typical corner. Known defects in the RTL and firmware are listed in [Known Limitations](docs/ARCHITECTURE.md#9-known-limitations).

## Firmware

Programs are in [`firmware/`](firmware/) and are assembled with [`tools/chronos_asm.py`](tools/chronos_asm.py). The assembler can also prove the cycle count of a timed section, see [timing contracts](docs/ARCHITECTURE.md#timing-contracts).

| Protocol | Files | Instructions | What works today |
|---|---|---|---|
| UART | [`uart_tx`](firmware/uart_tx.asm), [`uart_rx`](firmware/uart_rx.asm) | 24 / 29 | 9600 baud to 2 Mbaud |
| SPI master | [`spi_master`](firmware/spi_master.asm) | 58 | Modes 0 to 3, full duplex, frames of any length, 10 MHz (up to 15 MHz) |
| I2C controller | [`i2c_controller`](firmware/i2c_controller.asm) | 102 | 100 and 400 kHz, multi-byte reads and writes, repeated START, clock stretching |
| USB low speed | [`usb_ls_tx`](firmware/usb_ls_tx.asm), [`usb_ls_rx`](firmware/usb_ls_rx.asm) | 38 / 50 | Data packets at 1.5 Mbps. The receiver needs a sender within about 0.25% of its own clock. |
| 10BASE-T | [`eth10b_tx`](firmware/eth10b_tx.asm), [`eth10b_rx`](firmware/eth10b_rx.asm) | 29 / 22 | Frames at 10 Mbps. The receiver tolerates ±5 ns of jitter. |
| CAN transmit | [`can_tx`](firmware/can_tx.asm) | 73 | Standard-identifier frames with 0 to 8 data bytes, 125 kbit/s to 1 Mbit/s |
| JTAG | [`jtag_master`](firmware/jtag_master.asm) | 16 | Shifts up to 32 bits |
| Bridge and trace | [`bridge_and_trace`](firmware/bridge_and_trace.asm) | 17 | UART to SRAM log to second core, with a triggered trace |

## Quick start

You need Verilator, Icarus Verilog, SymbiYosys with `bitwuzla`, and the Python packages in `test/requirements.txt`.

```bash
# Assemble a program
python3 tools/chronos_asm.py firmware/eth10b_tx.asm

# Run the default simulation tests
make -C test

# Run the pin-level tests of one protocol (can, eth, i2c, jtag, spi, uart, usb)
make -C test COCOTB_TEST_MODULES=test_fw_can

# Run the assembler tests
python3 -m pytest test/unit

# Run the formal proofs (from a local disk, not a network share)
cd formal
sby -f fifo_sync.sby && sby -f pin_crossbar.sby && sby -f shared_bus_trace.sby && sby -f crc_stuffer.sby
cd ..

# Lint
verilator --lint-only -Wall -Isrc src/sram_bb.v src/fifo_sync.v src/crc_stuffer.v src/pin_crossbar.v src/chronos4_core.v src/shared_bus_trace.v src/host_spi.v src/project.v --top-module tt_um_chronos4
```

## License

Apache-2.0 (see [LICENSE](LICENSE)). The IHP SRAM models and the power-stripe scripts are used under Apache-2.0 from IHP-Open-PDK and Tiny Tapeout projects.
