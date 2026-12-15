# CHRONOS: Dual-Core Cycle-Exact VLIW Protocol Emulator ASIC

[![Tiny Tapeout](https://img.shields.io/badge/Tiny%20Tapeout-IHP%20130nm%20CMOS5L%20(8x4)-blue)](https://tinytapeout.com/)
[![GDS Signoff](https://img.shields.io/badge/Silicon%20Signoff-0%20DRC%20%7C%200%20LVS%20%7C%20Precheck%20PASS%20%7C%20GL%2010%2F10-brightgreen)](https://yesmohanhere.github.io/ttihp-chronos4/)
[![Protocols](https://img.shields.io/badge/Protocols-UART%20%7C%20SPI%20%7C%20I2C%20%7C%20USB--LS%20%7C%2010BASE--T%20%7C%20CAN%20%7C%20JTAG-brightgreen)](#verified-protocols--firmware)
[![Verification](https://img.shields.io/badge/Verified-10%2F10%20RTL%20%26%20GL%20%7C%204%2F4%20Formal%20SBY%20%7C%200%20Lint-success)](docs/VERIFICATION.md)

**CHRONOS** (`tt_um_chronos4`) is an open-source, fully reprogrammable **dual-core 32-bit VLIW protocol emulator ASIC** designed for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) on **IHP 130nm SG13CMOS5L** (`8x4` Tiny Tapeout tiles, `1.225 mm²`, signed off at `35.4 MHz` slow-corner `1.08V/125°C` / **`56.8 MHz` typical `1.20V/25°C`** / **`87.2 MHz` fast**).

> **Interactive 3D GDS Viewer:** [https://yesmohanhere.github.io/ttihp-chronos4/](https://yesmohanhere.github.io/ttihp-chronos4/) — **0 KLayout DRC**, **0 Netgen LVS**, **0/0/0 routing overflow**, **0 setup/hold violations across all 3 PVT corners**, **`5.47 mW`**, and **10/10 Gate-Level Simulation PASS**.

Zero protocols are hardcoded in silicon. Instead, CHRONOS packs **2 independent cycle-exact VLIW cores**, **4 KB of hard IHP SRAM (3 macros)**, **per-core programmable CRC/LFSR + bit-stuffing engines**, **fractional NCO DPLLs**, a **programmable pin crossbar**, **cross-core FIFO mailboxes**, and a **512-sample hardware-triggered logic analyzer** onto a single `8x4` die.

---

## Highlights

- **2 Independent 32-Bit VLIW Cores (`IF`→`EX`):** Every instruction executes a main op + 4-bit parallel **Side-Set** (pins, open-drain `OE`, or differential `D+/D-`/`SE0`) + parallel **AUX** (live CRC/bit-stuffer step or event pulse) + 5-bit **DELAY** (`0..31` cycles) in a single cycle.
- **Zero-Overhead Hardware Loops & Call Stack:** `LOOP` wraps `IF` with **0 cycle penalty** (1-inst, 2-inst, N-inst, and infinite loops), achieving **gapless 10.000 Mbps 10BASE-T Ethernet** (exact 6.000 cycles/bit at 60 MHz).
- **4 KB Hard IHP SRAM (3 PDN-Aligned Macros):**
  - `2 × RM_IHPSG13_1P_256x32_c2_bm_bist` — dedicated 256×32-bit instruction SRAM per core (zero fetch contention).
  - `1 × RM_IHPSG13_1P_512x32_c2_bm_bist` — 2 KB byte-masked shared SRAM for full 1,518-byte Ethernet frames, USB descriptors, inter-core queues, and 512-sample logic-analyzer waveforms.
- **General-Purpose PHY Primitives (Per Core):**
  - Programmable 1–32 bit **CRC/LFSR** (IEEE 802.3 CRC-32, USB CRC-5/16, CAN CRC-15, CRC-16-CCITT, PRBS).
  - Configurable **Bit-Stuffing Monitor** (`ones-only` for USB/HDLC, `identical-bits` for CAN).
  - **Edge-Synced Wait with Timeout (`WAIT_ANY_TMO`)** & **Fractional 16-bit NCO with `AUTO_SNAP`**.
  - **4×32-bit TX & RX FIFOs** per core with single-cycle auto-pull / auto-push streaming.
- **3-Metal CMOS5L Tape-Out Proven Footprint:** `0.179 mm²` (3 hard SRAMs in a monotonic bottom-left staircase) + `0.260 mm²` standard cells (`24.9%` of open logic sea, `35.8%` total die), achieving **`0 / 0 / 0` global routing overflow** (`Metal2` `42.2%`, `Metal3` `54.1%`, `Metal4` `8.8%`), **`0` KLayout DRC**, **`0` Netgen LVS**, and **`10/10` Gate-Level Sim PASS**.

---

## Verified Protocols & Firmware

All firmware lives in [`firmware/`](firmware/) and assembles with [`tools/chronos_asm.py`](tools/chronos_asm.py):

| Protocol | Firmware | Size | Key Hardware Primitives Used |
|---|---|---|---|
| **UART TX & RX (Full-Duplex)** | [`uart_tx.asm`](firmware/uart_tx.asm), [`uart_rx.asm`](firmware/uart_rx.asm) | 11 / 10 inst | Fractional 16-bit NCO, `WAIT_FALL` + `AUTO_SNAP` |
| **SPI Master (Modes 0–3, 10+ MHz)** | [`spi_master.asm`](firmware/spi_master.asm) | 8 inst | `LOOP_8`, parallel `side(SCK, CS_N)`, live `aux(tx/rx)` CRC |
| **I2C Controller (Open-Drain)** | [`i2c_controller.asm`](firmware/i2c_controller.asm) | 27 inst | `SIDE_IS_OE=1` open-drain `VOE`, `WAIT_HIGH` clock stretching, `CALL`/`RET` |
| **Low-Speed USB (1.5 Mbps)** | [`usb_ls_tx.asm`](firmware/usb_ls_tx.asm), [`usb_ls_rx.asm`](firmware/usb_ls_rx.asm) | 52 / 38 inst | Differential NRZI (`SHOUT_LSB_NRZI`), 6-ones bit-stuffing (`JSTUFF`), USB CRC-16, SE0 EOP |
| **10BASE-T Ethernet (10.000 Mbps)** | [`eth10b_tx.asm`](firmware/eth10b_tx.asm), [`eth10b_rx.asm`](firmware/eth10b_rx.asm) | 29 / 20 inst | 6.000 cycles/bit Manchester, `AUTO-PULL`/`AUTO-PUSH`, `WAIT_ANY_TMO`, IEEE 802.3 CRC-32 |
| **CAN Bus TX** | [`can_tx.asm`](firmware/can_tx.asm) | 25 inst | 5-identical-bit stuffing (`stuff_mode=1`), MSB-first CAN CRC-15 |
| **JTAG TAP Master** | [`jtag_master.asm`](firmware/jtag_master.asm) | 16 inst | Parallel `side(TCK)`, simultaneous TMS/TDI/TDO shifting |
| **Dual-Core Bridge + Logic Analyzer** | [`bridge_and_trace.asm`](firmware/bridge_and_trace.asm) | 16 inst | Cross-core TX FIFO mailbox, 2 KB Shared SRAM logging, `TRIG_TRACE` 512-sample capture |

---

## Documentation

- [**Architecture, ISA, Floorplan & Host SPI Spec**](docs/ARCHITECTURE.md)
- [**Verification Methodology, Formal Proofs & Area Analysis**](docs/VERIFICATION.md)
- [**Tiny Tapeout Datasheet**](docs/info.md)

---

## Quick Start (Assemble, Simulate, Formally Verify)

```bash
# 1. Assemble any firmware program
python3 tools/chronos_asm.py firmware/eth10b_tx.asm

# 2. Run all 10 cocotb tests (UART, SPI, I2C, USB-LS, 10BASE-T, CAN, JTAG, Bridge+Trace, Differential Fuzz)
make -C test

# 3. Run all 4 SymbiYosys formal verification proofs (k-induction + cover)
cd formal
sby -f fifo_sync.sby && sby -f pin_crossbar.sby && sby -f shared_bus_trace.sby && sby -f crc_stuffer.sby

# 4. Strict static lint
verilator --lint-only -Wall -Isrc src/sram_bb.v src/fifo_sync.v src/crc_stuffer.v src/pin_crossbar.v src/chronos4_core.v src/shared_bus_trace.v src/host_spi.v src/project.v --top-module tt_um_chronos4
```

## License

Apache-2.0 (see [LICENSE](LICENSE)). IHP SRAM behavioral models and PDN stripe plugins are used under Apache-2.0 from IHP-Open-PDK and Tiny Tapeout.
