# CHRONOS: Dual-Core Cycle-Exact VLIW Protocol Emulator ASIC

**Target process:** IHP 130nm SG13CMOS5L via Tiny Tapeout (`8x4` tiles, `1724.16 µm × 710.64 µm` = `1.225 mm²`)  
**Post-layout clock limits between registers (commit `1a05849`, STA, `CLOCK_PERIOD = 32 ns`):** `35.4 MHz` at `slow_1p08V_125C`, `56.8 MHz` at `typ_1p20V_25C`, `87.2 MHz` at `fast_1p32V_m40C`  
**Top module:** `tt_um_chronos4`

This document describes the chip as it is in this repository. Behaviour that differs from what a programmer would expect is listed in [section 9](#9-known-limitations).

> **Clock note.** Protocol timing in this document and in the tests is quoted at `60 MHz`. The last published layout (commit `1a05849`) does not reach 60 MHz at the typical corner, and the RTL described here has not been laid out yet, so those rates are simulation results, not sign-off results. `info.yaml` declares `30 MHz`.

---

## 1. Overview

CHRONOS is a reprogrammable protocol emulator. No protocol is fixed in silicon: two independent 32-bit VLIW cores run firmware that drives and samples pins with single-cycle control. Each core has its own 1 KB instruction SRAM, and both share a 2 KB data SRAM.

1. **Hardware loop, per-instruction delay and parallel side-set.** One instruction can do its main operation, drive up to 4 side-set pins, step the CRC and bit-stuffer, and then wait 0 to 31 cycles.
2. **Programmable CRC/LFSR and bit-stuffing monitor** (per core). Any CRC width from 1 to 32 bits, and a run-length detector for "ones only" (USB, HDLC) or "identical bits" (CAN).
3. **Edge waits with timeout, and a 24-bit fractional NCO** that can snap its phase to a received edge.
4. **4 KB of hard SRAM in 3 macros:** two `RM_IHPSG13_1P_256x32_c2_bm_bist` for instructions and one `RM_IHPSG13_1P_512x32_c2_bm_bist` shared by packets, descriptors and trace.
5. **Triggered logic-analyzer trace** into the shared SRAM, up to 512 samples (see section 7 for its limits).

```mermaid
flowchart TB
    subgraph Host["Host SPI Loader & Live Debug (4 pins: SCLK, MOSI, CS_N, MISO)"]
        HSPI["Host SPI Slave & Bus Master"]
    end

    subgraph Crossbar["Programmable Pin Crossbar & Synchronizers (20 Protocol Pins)"]
        PININ["16-bit Input Bus + Edge Detectors"]
        PINOUT["15-bit Output + 8-bit OE OR Crossbar"]
    end

    subgraph Cores["2x 32-bit VLIW Protocol Cores"]
        C0["Core 0 + IMEM 256×32<br/>CRC/Stuff + NCO + 4×32b TX/RX FIFO"]
        C1["Core 1 + IMEM 256×32<br/>CRC/Stuff + NCO + 4×32b TX/RX FIFO"]
    end

    subgraph Shared["Shared Fabric & 2 KB Hard SRAM"]
        ARB["Shared Bus Arbiter & Cross-Core FIFO Mailboxes"]
        SHRAM["Shared SRAM 512×32 (2 KB)<br/>Packets / Descriptors / Trace"]
        TRACE["Hardware Trace Engine (up to 512 samples)"]
        EVBUS["8-bit Global Event Register"]
    end

    HSPI <--> ARB
    HSPI --> Cores
    PININ --> Cores
    PININ --> TRACE
    Cores --> PINOUT
    Cores <--> ARB
    Cores <--> EVBUS
    TRACE --> ARB
    ARB <--> SHRAM
```

---

## 2. Physical Floorplan (`8x4` IHP SG13CMOS5L)

The die is `1724.16 µm × 710.64 µm`. All 43 signal pins are on the top edge. Vertical Metal4 power stripes use a `44.96 µm` pitch (4 × the `11.24 µm` power-column pitch of the SRAMs). The three SRAMs sit in a row on the bottom edge, tallest first, with `10.48 µm` gaps that the macro halos keep free of standard cells.

| Instance | Macro | Size (µm) | Location `(x, y)` (µm) | Orientation | Role |
|---|---|---|---|---|---|
| `shram` | `RM_IHPSG13_1P_512x32_c2_bm_bist` | `416.64 × 191.34` | `(3.36, 3.78)` | `FS` (pins up) | Shared packet/trace SRAM (2 KB) |
| `imem0` | `RM_IHPSG13_1P_256x32_c2_bm_bist` | `416.64 × 118.78` | `(430.48, 3.78)` | `FS` (pins up) | Core 0 instructions (1 KB) |
| `imem1` | `RM_IHPSG13_1P_256x32_c2_bm_bist` | `416.64 × 118.78` | `(857.60, 3.78)` | `FS` (pins up) | Core 1 instructions (1 KB) |

The SRAMs take `0.179 mm²` (14.6% of the die). Area, routing and power results are in [VERIFICATION.md](VERIFICATION.md#4-physical-results).

### Two power-grid details that look alarming but are not

- **Power-grid "violations" in the flow metrics.** The metric `design__power_grid_violation__count` reads `12,617`, and the log shows `PSM-0069` at that point. This check belongs to `OpenROAD.GeneratePDN`, which runs *before* `Project.ExtendPowerStripes` (`odb_stripes.py`) connects the tile's Metal4 stripes to the SRAM power columns. The later `OpenROAD.IRDropReport` step reports `PSM-0040: All shapes on net ... are connected` for both `VPWR` and `VGND`, and LVS is clean.
- **The trimmed SRAM LEF.** `trim_sram_lef.py` removes only *obstruction* rectangles on Metal4, at the points where a power column passes between its `VDD!` and `VDDARRAY!` segments. The LEF obstruction stands in for a gap; the macro GDS has no Metal4 there. The script never edits power pins, the GDS or the macro itself.

---

## 3. Pinout and Pin Crossbar

### 3.1 Physical Pin Assignment (24 digital pins)

| Tiny Tapeout Pin | Direction | Function |
|---|---|---|
| `ui_in[0]` | Input | `HOST_SCLK` — Host SPI Clock (Mode 0, sampled/synced on `clk`) |
| `ui_in[1]` | Input | `HOST_MOSI` — Host SPI Data In |
| `ui_in[2]` | Input | `HOST_CS_N` — Host SPI Chip Select (active low) |
| `ui_in[7:3]` | Input | `PROTO_IN[4:0]` — 5 dedicated protocol inputs |
| `uo_out[0]` | Output | `HOST_MISO` — Host SPI Data Out |
| `uo_out[7:1]` | Output | `PROTO_OUT[6:0]` — 7 dedicated protocol outputs |
| `uio[7:0]` | Bidir | `PROTO_IO[7:0]` — 8 full bidirectional protocol pins (`uio_in`, `uio_out`, `uio_oe`) |

### 3.2 Unified Virtual Pin Space (16 Input Pins, 15 Output Pins, 8 OE Pins)

- **Input Bus `VIN[15:0]`:**
  - `VIN[7:0]`   = `uio_in[7:0]` (8 bidirectional inputs)
  - `VIN[12:8]`  = `ui_in[7:3]` (5 dedicated protocol inputs)
  - `VIN[15:13]` = `ui_in[2:0]` (host pins readable for debug/loopback)
  - Per-pin 2-FF synchronizer enable (`SYNC_EN[15:0]`, default `16'hFFFF`). A core sees a pin change after 2 clock edges with the bit set, and after 1 edge with it cleared. With the bit cleared there is no protection against metastability, so use that only for signals that are synchronous to `clk`.
  - Edge detectors generate `VIN_RISE[15:0]` and `VIN_FALL[15:0]` every clock cycle.
- **Output Bus `VOUT[14:0]`:**
  - `VOUT[7:0]`  = `uio_out[7:0]`
  - `VOUT[14:8]` = `uo_out[7:1]`
- **Output-Enable Bus `VOE[7:0]`:**
  - `VOE[7:0]`   = `uio_oe[7:0]` (active high: `1` = drive `uio_out`, `0` = high-Z input; ideal for I2C open-drain and USB D+/D- turnaround).

### 3.3 Per-Core Pin Ownership & Crossbar

Each core `c` has:
- `OUT_MASK[14:0]`: which `VOUT` pins core `c` is allowed to drive (default `0`).
- `OE_MASK[7:0]`: which `VOE` pins core `c` is allowed to control (default `0`).
- `OUT_BASE[3:0]`: base pin index (`0..14`) for `OUT` / `SHOUT` instructions.
- `IN_BASE[3:0]`: base pin index (`0..15`) for `IN` / `SHIN` / `WAIT` instructions.
- `SIDE_BASE[3:0]`: base pin index (`0..14`) for the 4-bit parallel VLIW `SIDE` field.
- Side-set mode (fields of `PIN_CFG`, section 6):
  - `side_width` (`0..4` bits driven starting at `SIDE_BASE`)
  - `side_is_oe` (`0` = side-set drives `VOUT`, `1` = side-set drives `VOE`, for open-drain protocols such as I2C)
  - `side_diff` (when `1`, `SIDE_V[0]` drives `SIDE_BASE` and `~SIDE_V[0]` drives `SIDE_BASE+1`, unless `SIDE_V[1]==1` which forces `SE0` = both `0`)

Output combination across cores:
- For each `VOUT[p]`, the output is the OR of `(core_out[c][p] & core_out_mask[c][p])` across `c = 0..1`. With disjoint masks each core owns its pins. With overlapping masks the two outputs are ORed. `VOE[p]` works the same way.

---

## 4. Pipeline and Timing Model

Each core has two stages, `IF` and `EX`. The instruction SRAM is read in `IF`, its output is registered, and `EX` decodes and executes the instruction.

1. **Sequential execution:** 1 cycle per instruction, plus `DELAY` extra cycles (1 to 32 cycles in total).
2. **Taken branches** cost 2 cycles: one to execute and one to refill. Branches that are not taken cost 1 cycle.
3. **A taken branch ignores its `DELAY` field.** `DELAY` applies only when the branch is not taken. `JMP`, `CALL` and `RET` are always taken, so a delay on them has no effect.
4. **Hardware loop:** one level, with an 8-bit start and end address and a 14-bit count. Returning from the loop end to the loop start costs no extra cycle. A count of 0 or 1 runs the body once. The count changes each time the instruction at the loop end completes without a taken branch, however long it stalls. A taken branch at the loop end goes to its target and leaves the count alone. A branch out of the loop leaves the loop armed. A new `LOOP` replaces the old one completely. `CALL` must not be the last instruction of a loop, because it returns past the loop.
5. **Stalls:** `WAIT_*`, blocking FIFO operations and shared-bus accesses hold `EX` until they complete; `DELAY` starts after that. An uncontended `STW` takes 1 cycle and an uncontended `LDW` takes 2.

---

## 5. Instruction Set

```
 31  28 27  24 23 22 21 20 19      12  11  10    7 6   5 4     0
+------+------+-----+-----+----------+----+-------+-----+-------+
|  OP  | SUB  | RD  | RS  |   IMM8   | SE | SIDEV | AUX | DELAY |
+------+------+-----+-----+----------+----+-------+-----+-------+
   4b     4b     2b    2b      8b      1b    4b     2b     5b
```

### Fields available on every instruction
- **`DELAY[4:0]`**: extra cycles after the instruction completes. Ignored on a taken branch.
- **`SE` + `SIDEV[3:0]`**: if `SE = 1`, drive `SIDEV` onto the side-set pins when the instruction executes, before any delay cycles.
- **`AUX[1:0]`**: parallel action in the same cycle:
  - `00`: none
  - `01`: step the CRC and bit-stuffer with the transmitted bit (the bit being shifted out by `SHOUT`, otherwise the last one)
  - `10`: step the CRC and bit-stuffer with the received bit (the bit being shifted in by `SHIN`, otherwise the last one)
  - `11`: set global event bit `EV[core_id]`. The bit **stays set** until `EV_CLR` or a bus write clears it.

### Registers
Four 32-bit registers, `R0` to `R3`, encoded as `00` to `11`. By convention, firmware uses `R0` for transmit data and `R1` for receive data. `LOOP_R2` and an empty `PULL_NBLK` use `R2` implicitly.

### Opcodes

| `OP` | Group | `SUB` and operation | Flags and notes |
|---|---|---|---|
| `0x0` | **SYS** | `0` `NOP`<br>`1` `HALT`<br>`2` `EV_SET imm8`, `3` `EV_CLR imm8`<br>`4` `TRIG_TRACE imm8`<br>`5` `CRC_RST`, `6` `STUFF_RST`<br>`7` `PHASE_RST imm8`, `8` `PHASE_SNAP` | `HALT` stops the core until the host clears its `run_en` bit.<br>`TRIG_TRACE` starts a capture with tag `imm8`, but only if the trace engine is armed.<br>`PHASE_RST` sets the upper 16 bits of the NCO to `{imm8, 8'h00}`, `PHASE_SNAP` sets them to `16'h8000`. Both clear the fraction below. |
| `0x1` | **MOV** | `0` `MOVI RD, imm8` (zero-extended)<br>`1`, `2`, `3` write `imm8` to `RD[15:8]`, `RD[23:16]`, `RD[31:24]`<br>`4` `MOV RD, RS`<br>`5` `MOV_CRC RD`<br>`6` `MOV_BITREV RD, RS`<br>`7` `MOV_STATUS RD` | `0` and `4` to `7` set `Z`. The byte writes leave the other bytes and the flags alone. |
| `0x2` | **ALU** | `0` `ADD`, `1` `SUB`, `2` `AND`, `3` `OR`, `4` `XOR`, `5` `SHL`, `6` `SHR` (logical), `7` `NOT` (`RD <= ~RS`), `8` `CMP`, `9` `EQ_MASK` | All set `Z`. `ADD`, `SUB` and `CMP` set `C` (carry or borrow). `CMP` and `EQ_MASK` do not write `RD`. Shifts use `RS[4:0]`. |
| `0x3` | **ALUI** | `0` to `6` as above with zero-extended `imm8`, `7` `CMPI` | Same flag rules. |
| `0x4` | **OUT** | `0` `OUT_PIN`: `VOUT[OUT_BASE + imm8[3:0]] <= imm8[4]`<br>`1` `OUT_OE`: the same for `VOE`<br>`2` `OUT_REG RS, n`, `3` `OUT_OE_REG RS, n`: drive the low `n` bits of `RS`, up to 8, from `OUT_BASE`<br>`4` `OUT_LAST_DIFF imm8[0]`: drive the last transmitted bit, optionally inverted, as a differential pair<br>`5` `OUT_TOGGLE`<br>`6` `OUT_DIFF_TOGGLE`<br>`7` `OUT_DIFF_SET imm8[1:0]` | A differential pair uses `OUT_BASE` and `OUT_BASE + 1`. |
| `0x5` | **SHOUT** | `SUB[0]`: `0` LSB first, `1` MSB first<br>`SUB[2:1]`: `00` single pin, `01` differential (`imm8[4]` inverts), `10` open drain (`VOE <= ~bit`), `11` NRZI differential (toggle on 0)<br>`SUB[3]`: auto-pull | Shifts one bit out of `RD` and sets `Z` if the bit is 0. Auto-pull reloads `RD` from the TX FIFO in the same cycle when the bit count reaches `OSR_THRESH`, and stalls if the FIFO is empty. |
| `0x6` | **SHIN** | `SUB[0]`: `0` shift right (LSB first), `1` shift left (MSB first)<br>`SUB[2:1]`: `00` pin, `01` `EDGE_DIR` (direction of the last awaited edge), `10` NRZI-decoded pin, `11` pin XOR `imm8[4]`<br>`SUB[3]`: auto-push | Shifts one bit into `RD` and sets `Z` if the bit is 0. Auto-push sends the word to the RX FIFO and clears `RD` when the bit count reaches `ISR_THRESH`, and stalls if the FIFO is full. |
| `0x7` | **IN** | `0` `IN_PIN RD, n`<br>`1` `IN_BUS RD, n`: `n` bits from `IN_BASE` (`0` = all 16)<br>`2` `IN_RAW RD`<br>`3` `IN_EDGES RD`: `{VIN_FALL, VIN_RISE}` | All set `Z`. |
| `0x8` | **WAIT** | `0` `LOW`, `1` `HIGH`, `2` `RISE`, `3` `FALL`, `4` `ANY`, `5` `TICK` (NCO), `6` `EV_HI`, `7` `EV_LO`<br>`SUB[3] = 1`: same, with timeout | A timeout sets `TMO` and continues. With `WAIT_TMO = 0` the timeout is disabled. Edge waits record `EDGE_DIR`, and snap the NCO if `AUTO_SNAP` is set. |
| `0x9` | **BRANCH** | `0` `JMP`, `1` `JZ`, `2` `JNZ`, `3` `JC`, `4` `JNC`<br>`5` `JPIN1 RS`, `6` `JPIN0 RS`: the 2-bit `RS` *field* is the pin offset from `IN_BASE`<br>`7` `JSTUFF`, `8` `JTMO`, `9` `JTX_EMPTY`, `A` `JRX_FULL`, `B` `JRX_NEMPTY`<br>`C` `DJNZ RD`: decrement, jump if the result is not 0<br>`D` `JEV RS`: the `RS` field selects `EV[0..3]`<br>`E` `CALL`, `F` `RET` | `DJNZ` sets `Z`. The call stack is 2 deep. |
| `0xA` | **LOOP** | `0` `LOOP_R2`, `1` `LOOP_REG RS`: 14-bit count from the register<br>`2` `LOOP_IMM`: count = `{RD, RS} + 1` (1 to 16)<br>`3` `LOOP_32`, `4` `LOOP_8`, `5` `LOOP_INF`<br>`F` `LOOP_CANCEL` | The body runs from the next instruction to address `imm8`. |
| `0xB` | **FIFO** | `0` `PULL_BLK RD`, `1` `PULL_NBLK RD`<br>`2` `PUSH_BLK RS`, `3` `PUSH_NBLK RS`<br>`4` `FIFO_FLUSH` | `PULL_BLK` sets `Z` if the word is 0. An empty `PULL_NBLK` copies `R2` and sets `Z`. `PUSH_NBLK` sets `C` if the FIFO was full. |
| `0xC` | **SHMEM** | `0` `LDW RD, [RS + imm8]`, `1` `STW`<br>`2` `LDW_POST RD, [RS++]`, `3` `STW_POST`<br>`4` `LDB RD, [RS + imm8]`, `5` `STB` | `LDW` and `STW` use word addresses. `LDB` and `STB` use **byte** addresses: `RS + imm8`, with bits `[1:0]` selecting the byte. Loads set `Z`. `6` to `F` are reserved and do nothing. |
| `0xD` | **CSR** | `0` `CSRW imm8, RS`<br>`1` `CSRR RD, imm8`<br>`2` `CSRWI`: CSR number in `{RD, RS}`, 8-bit value in `imm8` | |
| `0xE` | **BIT** | `0` `CRC_FEED RS` (bit 0)<br>`1` `BIT_TEST RD, n`, `2` `BIT_SET`, `3` `BIT_CLR`<br>`4` `STUFF_FEED RS` (bit 0)<br>`5` `ADD_DELAY RS`: wait `RS[11:0] + DELAY` cycles | `BIT_TEST` sets `Z` if the bit is 0. |
| `0xF` | **EBREAK** | Any | Halts the core, like `HALT`. There is no host interrupt. |

### Timing contracts

A program can state how long a section must take, and the assembler checks every path through it:

```
    loop_8 bit_end
    .bit 6              // the next instruction starts an interval of exactly 6 cycles
    shout_lsb r0, 0 [2]
bit_end:
    nop [2]
    .endbit             // the next instruction ends the last interval
    out_pin 0, 1
```

Assembly stops with the offending path if any path has a different length, or if a length cannot be known. `.bit N if_ready` states the assumption that FIFO and bus accesses do not stall, and is reported as conditional, not as proven. Waits for edges and NCO ticks have no fixed length, so code paced by them, such as the UART, cannot carry a contract. The rules are at the top of `tools/chronos_asm.py`.

---

## 6. Core CSRs (`CSRW`/`CSRR` and host SPI)

| CSR | Name | Width | Description |
|---|---|---|---|
| `0x0` | `PIN_CFG` | 29b | `[3:0]` `IN_BASE`, `[7:4]` `OUT_BASE`, `[11:8]` `SIDE_BASE`, `[14:12]` `SIDE_WIDTH`, `[15]` `SIDE_IS_OE`, `[16]` `SIDE_DIFF`, `[17]` `AUTO_SNAP`, `[18]` `NRZI_INV`, `[23:19]` `OSR_THRESH` (0 = 32), `[28:24]` `ISR_THRESH` (0 = 32) |
| `0x1` | `OUT_MASK` | 15b | Output pins this core may drive |
| `0x2` | `OE_MASK` | 8b | Output enables this core may drive |
| `0x3` | `PHASE_INC` | 24b | NCO step: `f_tick = f_clk × (PHASE_INC[15:0] + PHASE_INC[23:16] / 256) / 65536`. With `[23:16] = 0` it is a plain 16-bit step. |
| `0x4` | `WAIT_TMO` | 12b | Timeout in cycles for `WAIT_*` with timeout (0 = disabled). The UART firmware uses it as the number of NCO ticks per bit. |
| `0x5` | `CRC_POLY` | 32b | CRC polynomial, normal or reflected to match `CRC_CFG[0]` |
| `0x6` | `CRC_INIT` | 1b | Any non-zero value selects all ones, 0 selects all zeros |
| `0x7` | `CRC_XOR` | 1b | Any non-zero value inverts the final CRC |
| `0x8` | `CRC_CFG` | 12b | `[0]` LSB first, `[5:1]` CRC width - 1, `[9:6]` stuffing limit (0 = off), `[10]` stuffing mode (`0` ones only, `1` identical bits) |
| `0x9` | `CRC_VAL` | 32b | Live CRC register |
| `0xA` | `SHIFTER_CNT` | 12b | `[5:0]` bits shifted out, `[11:6]` bits shifted in |
| `0xB` | `PC_CUR` | 8b | Fetch address. The host can write it while `run_en = 0`. Firmware cannot write it. |

---

## 7. Shared Bus Address Map (`LDW`/`STW` and host SPI)

| Word address | Target | Description |
|---|---|---|
| `0x000..0x1FF` | Shared SRAM | 512 × 32 bits |
| `0x200..0x201` | Core 0 and 1 TX FIFO | A write pushes one word. This is also the cross-core mailbox. A core that writes to a full mailbox stalls until there is room. A host write to a full mailbox is dropped, so the host must check the level first. |
| `0x204..0x205` | Core 0 and 1 RX FIFO | A read pops one word |
| `0x208` | FIFO status | `{16'b0, core1[7:0], core0[7:0]}`, each byte `{tx_full, tx_empty, tx_level[1:0], rx_full, rx_empty, rx_level[1:0]}` |
| `0x209` | Global events | 8-bit register `EV[7:0]` |
| `0x20A` | Control | Write: `[3:0]` `run_en`, `[7:4]` core reset pulse. Read: `[3:0]` `run_en`, `[7:4]` halted. Only bits for cores 0 and 1 have an effect. |
| `0x20B` | `SYNC_EN` | Input synchronizer enable per pin (see section 3) |
| `0x20C` | `TRACE_CTRL` | `[0]` arm, `[1]` active, `[2]` done, `[3]` sample only on input edges, `[12:4]` write pointer, `[21:13]` base address, `[31:24]` tag |
| `0x20D` | `CYCLE_CNT` | Free-running 32-bit cycle counter |

Bus priority is trace, then host, then the two cores in round-robin order.

**Trace format.** Each 32-bit sample is `{event[7:0], uo_out[7:0], uio_in[7:0], ui_in[7:0]}`. In the cycle of a trigger, the event byte holds the trigger tag instead. `uio_out` and `uio_oe` are not recorded, and samples carry no timestamp. A capture runs from the base address to the end of the SRAM, so it holds `512 - base` samples: 512 with base `0`, or 256 with base `0x100`.

---

## 8. Host SPI Protocol

SPI mode 0, MSB first, active-low `HOST_CS_N`. `HOST_SCLK` is sampled by `clk`, and the host driver needs each half-period to last at least 3 `clk` cycles (at most 10 MHz with a 60 MHz `clk`).

| Command | Frame | Description |
|---|---|---|
| `0x01` | `[0x01][core][addr][word]...` | Write instruction memory, address auto-increments |
| `0x02` | `[0x02][core][addr][dummy][word]...` | Read instruction memory |
| `0x03` | `[0x03][addr_hi][addr_lo][word]...` | Write shared bus. The address increments for the SRAM and stays fixed at `0x200` and above. |
| `0x04` | `[0x04][addr_hi][addr_lo][dummy][word]...` | Read shared bus. The address increments for the SRAM. At `0x200` and above, each frame reads exactly one word, and further bytes repeat it. |
| `0x05` | `[0x05][core][csr][word]` | Write a core CSR |
| `0x06` | `[0x06][core][csr][dummy][word]` | Read a core CSR |
| `0x07` | `[0x07][dummy][word]` | Status: `{cycle[7:0], trace[7:0], ev[7:0], halted[3:0], run_en[3:0]}` |
| `0x08` | `[0x08][mask]` | `[3:0]` `run_en`, `[7:4]` core reset pulse. Starts or stops both cores in the same cycle. |

Access instruction memory only while the core is stopped. Loading all 256 instructions takes 8,216 SPI clocks, about 0.82 ms at 10 MHz.

---

## 9. Known Limitations

These were found by simulation, or read directly from the RTL or firmware.

**Core and mailbox**
- A stalled mailbox write waits for ever if nobody makes room: two cores that each write to the other's full mailbox, a core that writes to its own full mailbox, or a receiver that has halted or never reads. These are firmware errors. The host can recover with a core reset. Other cores and the host can still use the bus meanwhile.
- `CALL` as the last instruction of a loop returns past the loop. The assembler rejects it.

**Trace**
- In continuous mode the trace engine owns the shared bus for the whole capture. Any core that accesses the bus stalls until it ends, so tracing can change the timing of what it records.

**Supplied firmware**

| Firmware | Limitation |
|---|---|
| UART | Above about 1 Mbaud the transmitted start bit is 1 or 2 clocks too long (5% of a bit at 1.5 Mbaud) |
| SPI | Master only |
| I2C | Single controller only: no arbitration and no bus-busy check. Every message needs at least one data byte. |
| USB low speed | Data packets only, no token or handshake packets. The receiver does not resynchronize within a packet: it received 79 of 80 packets with 8 data bytes at ±0.25% clock offset, 29 of 80 at ±0.5%, and almost none at the ±1.5% that the standard allows. |
| 10BASE-T RX | With ±5 ns of edge jitter no frame is lost. With ±15 ns it received 9 of 40 frames, and none at ±100 ppm clock offset. |
| CAN TX | Transmit only: no arbitration, acknowledge check or error frames. On a `uo` pin, TXD is dominant from reset until the firmware starts, so use a `uio` pin with a pull-up. |
| JTAG | Shifts bits only. It has no knowledge of the TAP states. |

**Differences on the earlier version `1a05849`**

The published layout is of commit `1a05849`. Its RTL differs from this document in these points. `chronos_asm.py --fallback` rejects programs that depend on the first five.
- A branch *to* the loop-end instruction leaves the loop early.
- A taken branch just before the loop end uses up one loop iteration.
- A one-instruction loop runs only once if the `LOOP` instruction itself has a delay.
- After a `LOOP_INF`, a later counted loop with a body of 1 or 2 instructions and no delay never ends. Only a core reset clears this, so reset a core before you load new firmware.
- A `LOOP` or `LOOP_CANCEL` at the end of an armed loop, or just before it, comes too late: the old loop still jumps back.
- Reserved `SHMEM` sub-operations hang the core.
- A core's write to a full mailbox is dropped.
- A host read of core 0's RX FIFO (`0x204`) can also discard a word from core 1's RX FIFO (`0x205`).
- With its `SYNC_EN` bit cleared, a pin reaches the core without any flip-flop.
- The NCO has 16 bits. `PHASE_INC[23:16]` does not exist.
