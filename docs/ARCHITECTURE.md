# CHRONOS: Dual-Core Cycle-Exact VLIW Protocol Emulator ASIC

**Target Process:** IHP 130nm SG13CMOS5L via Tiny Tapeout (`8x4` tiles, `1724.16 µm × 710.64 µm` = `1.225 mm²`)  
**Post-P&R Sign-Off Clocks:** `35.4 MHz` worst-case `slow_1p08V_125C` (`CLOCK_PERIOD = 32 ns`, `0` violations) / `56.8 MHz` typical `1.20V/25°C` / `87.2 MHz` fast `1.32V/-40°C`  
**Top Module:** `tt_um_chronos4`

---

## 1. Architectural Philosophy

**CHRONOS** is an open-source, fully reprogrammable, general-purpose protocol emulator ASIC designed to make full use of an `8x4` Tiny Tapeout allocation on 3-metal SG13CMOS5L without hardcoding any single protocol.

Rather than dedicating fixed silicon to UART, SPI, or I2C, CHRONOS provides **two independent, cycle-exact 32-bit VLIW protocol engines**, each backed by its own **dedicated 1 KB IHP hard SRAM** (zero fetch contention) and linked through a **2 KB shared packet/trace IHP SRAM**, a **programmable pin crossbar**, **cross-core FIFO mailboxes**, and **general-purpose physical-layer primitives**:

1. **Zero-Overhead Hardware Loops + 5-Bit Per-Instruction Delay + Parallel Side-Set**: Hit exact bit timings down to single clock cycles (`16.67 ns` at `60 MHz`) with zero branch overhead.
2. **Parallel Programmable CRC/LFSR & Bit-Stuffing Monitor**: Every shift instruction can simultaneously step a per-core configurable 32-bit CRC/LFSR polynomial and track consecutive bit run-lengths (enabling USB CRC-5/16 + 6-ones bit-stuffing, IEEE 802.3 Ethernet CRC-32, CAN CRC-15 + 5-bit stuffing, SD CRC-7, and PRBS fuzzing in pure firmware).
3. **Edge-Triggered Wait with Timeout & Fractional NCO Phase-Resync**: General-purpose clock recovery (`WAIT_EDGE` captures edge direction `EDGE_DIR` and supports configurable timeout for End-of-Packet / bus idle / break detection; `WAIT_TICK` uses a 16-bit fractional phase accumulator with optional edge phase-snap).
4. **4 KB Total Hard IHP SRAM (3 Macros)**:
   - `2 × RM_IHPSG13_1P_256x32_c2_bm_bist` (256 × 32-bit instructions per core, 2 KB total)
   - `1 × RM_IHPSG13_1P_512x32_c2_bm_bist` (512 × 32-bit shared Packet / Descriptor / Logic-Analyzer Trace SRAM, 2 KB)
5. **Hardware Triggered Logic Analyzer & Live Fault Injection**: Either core can trigger a 512-sample × 32-bit cycle-accurate capture of all I/O pins and core events into the 2 KB Shared SRAM, or cooperate across cores to bridge protocols and inject cycle-exact faults.

```mermaid
flowchart TB
    subgraph Host["Host SPI Loader & Live Debug (4 pins: SCLK, MOSI, CS_N, MISO)"]
        HSPI["Host SPI Slave & Bus Master"]
    end

    subgraph Crossbar["Programmable Pin Crossbar & Synchronizers (20 Protocol Pins)"]
        PININ["16-bit Input Bus + Edge Detectors"]
        PINOUT["15-bit Output + 8-bit OE Priority/OR Crossbar"]
    end

    subgraph Cores["2× Cycle-Exact 32-bit VLIW Protocol Cores"]
        C0["Core 0 + IMEM 256×32<br/>CRC/Stuff + NCO + 4×32b TX/RX FIFO"]
        C1["Core 1 + IMEM 256×32<br/>CRC/Stuff + NCO + 4×32b TX/RX FIFO"]
    end

    subgraph Shared["Shared Fabric & 2 KB Hard SRAM"]
        ARB["Shared Bus Arbiter & Cross-Core FIFO Mailboxes"]
        SHRAM["Shared SRAM 512×32 (2 KB)<br/>Packets / Descriptors / Trace"]
        TRACE["Hardware Trace Engine (512 × 32-bit)"]
        EVBUS["8-bit Global Event / Sync Bus"]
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

Die dimensions from `tt_block_8x4_pgvdd.def`: **`1724.16 µm × 710.64 µm`** (`1.225 mm²`).  
All 43 signal pins sit on the top-left edge (`y = 710.14 µm`, `x ≈ 20..200 µm`).  
PDN vertical Metal4 stripes use `FP_PDN_VPITCH = 44.96 µm` (`4 × 11.24 µm` IHP SRAM power-column pitch). All three SRAMs are placed in a **monotonic orthogonally-convex staircase flush against the bottom-left edge** (`x = 3.36 + k × 11.24`), separated by tight `10.48 µm` gaps (`< 2 × 6.0 µm` `FP_MACRO_HORIZONTAL_HALO`) so `CutRows` leaves zero standard cells trapped between macros and **zero horizontal or vertical routing paths between any two cells ever intersect an SRAM macro**:

| Instance | Macro Type | Size (µm) | Location `(x, y)` (µm) | Orientation | Role |
|---|---|---|---|---|---|
| `shram` | `RM_IHPSG13_1P_512x32_c2_bm_bist` | `416.64 × 191.34` | `(3.36, 3.78)` | `FS` (pins up) | Shared Packet/Trace SRAM (2 KB) |
| `imem0` | `RM_IHPSG13_1P_256x32_c2_bm_bist` | `416.64 × 118.78` | `(430.48, 3.78)` | `FS` (pins up) | Core 0 Instruction SRAM (1 KB) |
| `imem1` | `RM_IHPSG13_1P_256x32_c2_bm_bist` | `416.64 × 118.78` | `(857.60, 3.78)` | `FS` (pins up) | Core 1 Instruction SRAM (1 KB) |

- **Total SRAM area:** `0.179 mm²` (**14.6%** of die).
- **Available standard-cell & routing sea:** `1.046 mm²` (**85.4%** of die), forming one unbroken L-shaped open sea (`1,718 × 512 µm` above all 3 macros plus a `447 × 195 µm` right wing), achieving **`0 / 0 / 0` global routing overflow** (`Metal2` `42.2%`, `Metal3` `54.1%`, `Metal4` `8.8%`) and **`0` KLayout DRC violations**.
- **PDN & IR-Drop Sign-Off:** `Project.ExtendPowerStripes` (`odb_stripes.py`) bridges the tile's Metal4 stripes onto every SRAM's `VDD!`, `VDDARRAY!`, and `VSS!` columns, while `SramClassic` (`trim_sram_lef.py`) trims the LEF-only `Metal4` obstruction band between `VDD!` and `VDDARRAY!` for clean OpenROAD IR-drop checking (`5.47 mW`, `1.20 V` worst-case, `0` `PSM-0043`/`PSM-0069` errors) and **0 Netgen LVS errors**.

---

## 3. Pinout & Programmable Pin Crossbar

### 3.1 Physical Pin Assignment (24 Digital Pins)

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
  - Per-pin 2-FF synchronizer enable (`SYNC_EN[15:0]`, default `16'hFFFF`, bypassable per pin for low-latency synchronous protocols like SPI target).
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
- `SIDE_CFG[5:0]`:
  - `[2:0]` = `side_width` (`0..4` bits driven starting at `SIDE_BASE`)
  - `[3]` = `side_is_oe` (`0` = side-set drives `VOUT`, `1` = side-set drives `VOE` for open-drain protocols like I2C!)
  - `[4]` = `side_diff` (when `1`, `SIDE_V[0]` drives `SIDE_BASE` and `~SIDE_V[0]` drives `SIDE_BASE+1`, unless `SIDE_V[1]==1` which forces `SE0` = both `0`! Useful for differential USB / 10BASE-T!)

Output combination across cores:
- For each `VOUT[p]`, the output is the OR of `(core_out[c][p] & core_out_mask[c][p])` across `c = 0..1` (when masks are disjoint, each core owns its pins cleanly; when overlapping, a second core can inject glitches/OR-triggers!). Same for `VOE[p]`.

---

## 4. Pipeline & Cycle-Exact Execution Model

To close timing cleanly across the worst-case `slow_1p08V_125C` corner at **50 MHz** (`20 ns` period, where `RM_IHPSG13_1P_256x32` has `~5.3 ns` clock-to-Q) while running **60+ MHz** on typical room-temperature silicon, each core uses a clean **2-stage pipeline (`IF` → `EX`)**:

- **Stage 1 (`IF`):** `pc_reg` directly drives `imem.A_ADDR` (0 ns combinational logic before SRAM). On clock edge `T`, SRAM reads `IMEM[pc_reg]` and outputs `A_DOUT`, which latches into `ir_reg` at edge `T+1`.
- **Stage 2 (`EX`):** Decodes and executes `ir_reg` in a single cycle: updates registers, shifts, CRC, bit-stuffer, outputs, FIFOs, and computes branch/stall decisions.

### Deterministic Pipeline Rules (100% Cycle-Exact)
1. **Sequential Execution:** **1 cycle per instruction** + `DELAY[4:0]` extra cycles (`1..32` cycles total). While `delay_cnt > 0`, `IF` holds `pc_reg` and `ir_reg` without extra bubbles.
2. **Zero-Overhead Hardware Loop (`LOOP`):** Each core has a 1-level hardware loop (`loop_start[7:0]`, `loop_end[7:0]`, `loop_cnt[15:0]`, `loop_en`). Evaluated directly in **`IF`**: when `pc_reg == loop_end` and `loop_cnt != 0`, `pc_next = loop_start` and `loop_cnt <= loop_cnt - 1`. **0 cycle branch penalty!**
3. **Taken Branches (`JMP`, `Jcc`):** Taken branches flush the 1 prefetched instruction in `IF`, taking **2 cycles** (1 cycle execute + 1 cycle refill). **Not-taken conditional branches take 1 cycle!**
4. **Blocking Stalls (`WAIT_*`, blocking `PULL`/`PUSH`, `LDW`/`STW` bus contention):** Stall `EX` and hold `IF` until the condition is satisfied; when satisfied, the instruction completes on that exact cycle (and then executes any `DELAY[4:0]` cycles).

---

## 5. Complete 32-Bit VLIW Instruction Set Architecture (ISA)

Every instruction is 32 bits wide:

```
 31  28 27  24 23 22 21 20 19      12  11  10    7 6   5 4     0
+------+------+-----+-----+----------+----+-------+-----+-------+
|  OP  | SUB  | RD  | RS  |   IMM8   | SE | SIDEV | AUX | DELAY |
+------+------+-----+-----+----------+----+-------+-----+-------+
   4b     4b     2b    2b      8b      1b    4b     2b     5b
```

### Universal Parallel Fields (Active on EVERY Instruction!)
- **`DELAY[4:0]`** (`0..31`): Extra wait cycles after the instruction completes execution (1..32 cycles total).
- **`SE` (`[11]`) + `SIDEV[3:0]` (`[10:7]`)**: If `SE == 1`, drives `SIDEV` onto the core's configured side-set pins (`SIDE_BASE`, width `side_width`) on the **first cycle** the instruction executes (before any `DELAY` cycles begin).
- **`AUX[1:0]` (`[6:5]`)**: Parallel auxiliary datapath trigger executed on the same cycle:
  - `2'b00`: None
  - `2'b01`: **CRC + Bit-Stuffer Step (TX bit)** — feeds `last_tx_bit` into the core's CRC engine and run-length bit-stuffer!
  - `2'b10`: **CRC + Bit-Stuffer Step (RX bit)** — feeds `last_rx_bit` into the core's CRC engine and run-length bit-stuffer!
  - `2'b11`: **Pulse Global Event** — pulses global event line `EV[core_id]` (or clears/sets via CSR) for 1 cycle for tight cross-core synchronization!

### Register Encoding (`RD`, `RS`)
- `2'b00` = `R0` (Default TX Shift Register `OSR` / Acc)
- `2'b01` = `R1` (Default RX Shift Register `ISR` / Data)
- `2'b10` = `R2` (`X` Scratch / Counter / Address)
- `2'b11` = `R3` (`Y` Scratch / Counter / Data)

### Major Opcode Table (`OP[31:28]`)

| `OP` | Mnemonic Group | `SUB[27:24]` | Semantics |
|---|---|---|---|
| `0x0` | **NOP / SYS** | `0x0`: `NOP`<br>`0x1`: `HALT`<br>`0x2`: `EV_SET imm8`<br>`0x3`: `EV_CLR imm8`<br>`0x4`: `TRIG_TRACE imm8`<br>`0x5`: `CRC_RST`<br>`0x6`: `STUFF_RST`<br>`0x7`: `PHASE_RST imm8`<br>`0x8`: `PHASE_SNAP` | `NOP` (still applies `SIDE`, `AUX`, `DELAY`!).<br>`HALT` stops core (`run_en <= 0`).<br>`EV_SET`/`EV_CLR` sets/clears bits in 8-bit global event register.<br>`TRIG_TRACE` arms/triggers the 2 KB Logic Analyzer Trace Engine with tag `imm8`.<br>`CRC_RST` reloads `CRC_REG <= CRC_INIT`.<br>`STUFF_RST` clears `RUN_CNT <= 0, STUFF_HIT <= 0`.<br>`PHASE_RST` resets NCO `PHASE_ACC <= {imm8, 8'h00}`.<br>`PHASE_SNAP` snaps NCO `PHASE_ACC <= 16'h8000` (half-bit alignment). |
| `0x1` | **MOVI / LUI** | `0x0`: `MOVI RD, imm8` (zero-ext)<br>`0x1`: `MOVHI RD, imm8` (`RD[15:8] <= imm8`)<br>`0x2`: `MOVU2 RD, imm8` (`RD[23:16] <= imm8`)<br>`0x3`: `MOVU3 RD, imm8` (`RD[31:24] <= imm8`)<br>`0x4`: `MOV RD, RS`<br>`0x5`: `MOV_CRC RD` (`RD <= CRC_REG ^ CRC_XOR`)<br>`0x6`: `MOV_BITREV RD, RS` (bit-reverse 32b)<br>`0x7`: `MOV_STATUS RD` (core flags/FIFO levels) | Load any 32-bit constant in 1–4 cycles, read finalized CRC, bit-reverse, or read core status register. |
| `0x2` | **ALU (Reg-Reg)** | `0x0`: `ADD RD, RS`<br>`0x1`: `SUB RD, RS`<br>`0x2`: `AND RD, RS`<br>`0x3`: `OR RD, RS`<br>`0x4`: `XOR RD, RS`<br>`0x5`: `SHL RD, RS` (by `RS[4:0]`)<br>`0x6`: `SHR RD, RS` (logical right)<br>`0x7`: `NOT RD, RS`<br>`0x8`: `CMP RD, RS` (sets `Z, C` flags only)<br>`0x9`: `EQ_MASK RD, RS` (sets `Z` if `(RD & RS) == 0`) | 32-bit ALU operations updating `Z` (zero) and `C` (carry/borrow) flags. |
| `0x3` | **ALUI (Reg-Imm8)** | `0x0`: `ADDI RD, imm8`<br>`0x1`: `SUBI RD, imm8`<br>`0x2`: `ANDI RD, imm8`<br>`0x3`: `ORI RD, imm8`<br>`0x4`: `XORI RD, imm8`<br>`0x5`: `SHLI RD, imm8[4:0]`<br>`0x6`: `SHRI RD, imm8[4:0]`<br>`0x7`: `CMPI RD, imm8` | 32-bit ALU with zero-extended 8-bit immediate. Updates `Z, C` flags. |
| `0x4` | **OUT / PIN DRV** | `0x0`: `OUT_PIN imm8` (`VOUT[OUT_BASE + imm8[3:0]] <= imm8[4]`)<br>`0x1`: `OUT_OE imm8` (`VOE[OUT_BASE + imm8[3:0]] <= imm8[4]`)<br>`0x2`: `OUT_REG RS, imm8[3:0]` (drive `imm8[3:0]` bits of `RS` to `VOUT[OUT_BASE..]`)<br>`0x3`: `OUT_OE_REG RS, imm8[3:0]` (drive `VOE`)<br>`0x4`: `OUT_LAST_DIFF imm8[0]` (drive `{last_tx_bit, ~last_tx_bit}` XOR `imm8[0]` to `OUT_BASE..+1` — **1-cycle 2nd half-bit for Manchester!**)<br>`0x5`: `OUT_TOGGLE imm8[3:0]` (toggle `VOUT[OUT_BASE + imm8[3:0]]` — **1-cycle NRZI!**)<br>`0x6`: `OUT_DIFF_TOGGLE` (toggle differential pair `OUT_BASE..+1` — **1-cycle USB NRZI!**)<br>`0x7`: `OUT_DIFF_SET imm8[1:0]` (directly drive 2-bit value `imm8[1:0]` onto `OUT_BASE..+1`, e.g., J/K/SE0!) | Direct single-cycle pin, OE, toggle, and differential output control. |
| `0x5` | **SHOUT (Shift Out)** | `SUB[0]`: `0`=LSB-first, `1`=MSB-first<br>`SUB[2:1]`: Output mode:<br>&nbsp;&nbsp;`00`: Single pin `VOUT[OUT_BASE + imm8[3:0]] <= bit`<br>&nbsp;&nbsp;`01`: Diff pair `{bit, ~bit}` (if `imm8[4]` invert) on `OUT_BASE..+1`<br>&nbsp;&nbsp;`10`: Open-drain `VOE[OUT_BASE + imm8[3:0]] <= ~bit`<br>&nbsp;&nbsp;`11`: NRZI diff (toggle `OUT_BASE..+1` if `bit == 0`!)<br>`SUB[3]`: `1` = Auto-pull `RD` from TX FIFO when `osr_cnt` hits threshold (`OSR_THRESH`)! | Shifts 1 bit out of `RD`, updates `last_tx_bit` & `Z` (`bit==0`), drives pin(s) according to mode, increments `osr_cnt`, and optionally auto-pulls next word from TX FIFO on the **exact same cycle**! Combined with `AUX=01`, steps CRC & Bit-Stuffer simultaneously! |
| `0x6` | **SHIN (Shift In)** | `SUB[0]`: `0`=LSB-first (shift right into MSB or left into LSB per `SUB[0]`: `0`=shift right `RD <= {bit, RD[31:1]}`, `1`=shift left `RD <= {RD[30:0], bit}`)<br>`SUB[2:1]`: Sample source:<br>&nbsp;&nbsp;`00`: Pin `VIN[IN_BASE + imm8[3:0]]`<br>&nbsp;&nbsp;`01`: `EDGE_DIR` (1=last waited edge was rising, 0=falling — **Manchester RX!**)<br>&nbsp;&nbsp;`10`: NRZI decoded bit (`~(pin ^ prev_pin)` — **USB NRZI RX!**)<br>&nbsp;&nbsp;`11`: `STUFF_HIT` / `VIN` XOR `imm8[4]`<br>`SUB[3]`: `1` = Auto-push `RD` to RX FIFO when `isr_cnt` hits threshold (`ISR_THRESH`)! | Shifts 1 bit into `RD`, updates `last_rx_bit` & `Z` (`bit==0`), increments `isr_cnt`, and optionally auto-pushes full word to RX FIFO on the **exact same cycle**! Combined with `AUX=10`, steps CRC & Bit-Stuffer simultaneously! |
| `0x7` | **IN (Parallel Pin Read)** | `0x0`: `IN_PIN RD, imm8[3:0]` (`RD <= {31'b0, VIN[IN_BASE + imm8[3:0]]}`, sets `Z`)<br>`0x1`: `IN_BUS RD, imm8[3:0]` (`RD <= (VIN >> IN_BASE) & mask(imm8[3:0])`)<br>`0x2`: `IN_RAW RD` (`RD <= {16'b0, VIN[15:0]}`)<br>`0x3`: `IN_EDGES RD` (`RD <= {VIN_FALL[15:0], VIN_RISE[15:0]}`) | Sample 1 bit, masked bus, full 16-bit input bus, or live rising/falling edge vector. |
| `0x8` | **WAIT (Pin / Edge / Tick / Event)** | `0x0`: `WAIT_LOW imm8[3:0]` (pin == 0)<br>`0x1`: `WAIT_HIGH imm8[3:0]` (pin == 1)<br>`0x2`: `WAIT_RISE imm8[3:0]` (rising edge)<br>`0x3`: `WAIT_FALL imm8[3:0]` (falling edge)<br>`0x4`: `WAIT_ANY imm8[3:0]` (either edge; latches `EDGE_DIR`)<br>`0x5`: `WAIT_TICK` (wait for NCO fractional tick wrap)<br>`0x6`: `WAIT_EV_HI imm8[2:0]` (wait for global `EV[imm8[2:0]] == 1`)<br>`0x7`: `WAIT_EV_LO imm8[2:0]` (wait for global `EV[imm8[2:0]] == 0`)<br>`SUB[3] == 1` (`0x8..0xF`): **Same waits WITH TIMEOUT** (`WAIT_TMO_CNT` from CSR; if timeout hits, sets `TMO` flag and continues instead of stalling forever!) | Cycle-exact blocking waits. `WAIT_RISE`/`FALL`/`ANY` optionally snap NCO phase (`PHASE_ACC <= 16'h8000`) when `CSR.auto_snap == 1`! Timeout mode enables clean EOP / idle / break / NAK recovery! |
| `0x9` | **BRANCH (Jump / Conditional)** | `0x0`: `JMP imm8`<br>`0x1`: `JZ imm8` (`Z==1`)<br>`0x2`: `JNZ imm8` (`Z==0`)<br>`0x3`: `JC imm8` (`C==1`)<br>`0x4`: `JNC imm8` (`C==0`)<br>`0x5`: `JPIN_HI RD_as_pin_offset?, imm8` -> wait: use `RS` as 2-bit pin offset `IN_BASE + RS` (`0..3`)!<br>&nbsp;&nbsp;`0x5`: `JPIN1 RS, imm8` (`VIN[IN_BASE+RS]==1`)<br>&nbsp;&nbsp;`0x6`: `JPIN0 RS, imm8` (`VIN[IN_BASE+RS]==0`)<br>`0x7`: `JSTUFF imm8` (`STUFF_HIT==1`)<br>`0x8`: `JTMO imm8` (`TMO==1`)<br>`0x9`: `JTX_EMPTY imm8` (TX FIFO empty)<br>`0xA`: `JRX_FULL imm8` (RX FIFO full)<br>`0xB`: `JRX_NEMPTY imm8` (RX FIFO not empty)<br>`0xC`: `DJNZ RD, imm8` (`RD <= RD - 1`; jump if `RD != 0` before dec / after dec: jump if `(RD-1) != 0`)<br>`0xD`: `JEV RS, imm8` (`EV[RS]==1`)<br>`0xE`: `CALL imm8` (pushes `pc_ex + 1` to 2-deep hardware call stack!)<br>`0xF`: `RET` (pops PC from hardware call stack!) | Full conditional branching + 2-deep hardware call/return stack for modular protocol subroutines! Taken = 2 cycles, Not-taken = 1 cycle. |
| `0xA` | **LOOP (Zero-Overhead Hardware Loop)** | `0x0`: `LOOP_IMM imm8` (repeats from `pc_ex+1` to `imm8`, count = `R2[15:0]`)<br>`0x1`: `LOOP_REG RS, imm8` (repeats `pc_ex+1 .. imm8`, count = `RS[15:0]`)<br>`0x2`: `LOOP_CONST RD_unused, imm8` -> `LOOP_C count_in_SUB_RD_RS`: actually `0x2`: `LOOP_END imm8` sets `loop_end <= imm8`, `loop_start <= pc_ex+1`, `loop_cnt <= {RD, RS}` (4-bit count `1..16`, or `0x3`: `LOOP_32 imm8` count = 32, `0x4`: `LOOP_8 imm8` count = 8, `0x5`: `LOOP_INF imm8` infinite zero-overhead wrap!)<br>`0xF`: `LOOP_CANCEL` (disables active loop) | **Zero-overhead hardware loop!** Redirects `IF` PC seamlessly when `pc == loop_end`, enabling **0-cycle wrap** for 10BASE-T TX/RX and high-speed SPI! |
| `0xB` | **FIFO (Pull / Push)** | `0x0`: `PULL_BLK RD` (blocking pop TX FIFO -> `RD`, resets `osr_cnt <= 0`)<br>`0x1`: `PULL_NBLK RD` (non-blocking: if empty, `RD <= R2` and sets `Z=1`, else pop and `Z=0`)<br>`0x2`: `PUSH_BLK RS` (blocking push `RS` -> RX FIFO, resets `isr_cnt <= 0`)<br>`0x3`: `PUSH_NBLK RS` (non-blocking: if full, sets `C=1`, else push and `C=0`)<br>`0x4`: `FIFO_FLUSH` (clears core's TX/RX FIFOs & shift counters) | Fast 32-bit streaming between Core, Host SPI, and sibling cores. |
| `0xC` | **SHMEM (Shared SRAM & Cross-Core Bus)** | `0x0`: `LDW RD, [RS + imm8]` (32-bit word load from Shared Bus)<br>`0x1`: `STW RD, [RS + imm8]` (32-bit word store `RD` to `[RS + imm8]`)<br>`0x2`: `LDW_POST RD, [RS++]` (load word at `RS`, then `RS <= RS + 1`)<br>`0x3`: `STW_POST RD, [RS++]` (store `RD` at `RS`, then `RS <= RS + 1`)<br>`0x4`: `LDB RD, [RS + imm8]` (byte load, byte offset in `RS[1:0]`, word addr `RS[10:2]`)<br>`0x5`: `STB RD, [RS + imm8]` (byte store using IHP SRAM `A_BM` byte mask!) | Direct access to the **2 KB Shared SRAM (`0x000..0x1FF`)** AND **Cross-Core FIFO Mailboxes (`0x200..0x20F`)**! Post-increment makes packet streaming 1 instruction per word! |
| `0xD` | **CSR (Core Configuration & Status)** | `0x0`: `CSRW imm8, RS` (write `RS` to Core CSR `imm8`)<br>`0x1`: `CSRR RD, imm8` (read Core CSR `imm8` into `RD`)<br>`0x2`: `CSRWI imm8` (write `RS`? No: `CSRWI` uses `{RD, RS}` as 4-bit CSR addr and `imm8` as 8-bit immediate!) | Program pin base/masks, CRC poly/init/xor/cfg, bit-stuff length/mode, NCO phase_inc, wait timeout, and auto-push/pull thresholds dynamically from firmware! |
| `0xE` | **BITOPS (Bitfield & CRC/Stuff Helpers)** | `0x0`: `CRC_FEED_BIT RS` (feed `RS[0]` into CRC)<br>`0x1`: `CRC_FEED_BYTE RS` (feed `RS[7:0]`? Keep single-cycle: `CRC_FEED_BIT` + `CRC_STEP` is 1 cycle; `BIT_TEST RD, imm8[4:0]` tests bit `imm8[4:0]` of `RD` -> `Z`)<br>`0x2`: `BIT_SET RD, imm8[4:0]`<br>`0x3`: `BIT_CLR RD, imm8[4:0]`<br>`0x4`: `STUFF_FEED RS` (feed `RS[0]` into bit-stuffer)<br>`0x5`: `ADD_DELAY RS` (dynamically stall for `RS[15:0]` cycles — runtime variable timing!) | Runtime-variable cycle delays (`ADD_DELAY`) + single-cycle bit manipulation + manual CRC/stuffer feeding. |
| `0xF` | **RESERVED / EXT** | Reserved for future extensions / debug breakpoints (`EBREAK` halts core and flags Host IRQ). | Clean ISA extensibility. |

---

## 6. Per-Core CSR Map (Accessed via `CSRW`/`CSRR` and Host SPI)

| CSR Addr | Name | Width | Description |
|---|---|---|---|
| `0x00` | `PIN_CFG` | 24b | `[3:0]` `IN_BASE`, `[7:4]` `OUT_BASE`, `[11:8]` `SIDE_BASE`, `[14:12]` `SIDE_WIDTH (0..4)`, `[15]` `SIDE_IS_OE`, `[16]` `SIDE_DIFF`, `[17]` `AUTO_SNAP`, `[18]` `NRZI_INV`, `[23:19]` `OSR_THRESH (0=32)`, `[28:24]` `ISR_THRESH (0=32)` |
| `0x01` | `OUT_MASK` | 15b | Output pin ownership mask on `VOUT[14:0]` |
| `0x02` | `OE_MASK` | 8b | OE pin ownership mask on `VOE[7:0]` |
| `0x03` | `PHASE_INC` | 16b | Fractional NCO increment per clock cycle (`f_tick = f_clk × PHASE_INC / 65536`) |
| `0x04` | `WAIT_TMO` | 16b | Timeout cycle count for `WAIT_*` with timeout (`0` = disabled) |
| `0x05` | `CRC_POLY` | 32b | Programmable CRC polynomial (normal or reflected depending on `CRC_CFG[0]`) |
| `0x06` | `CRC_INIT` | 1b (all-0 / all-1) | Initial value mode loaded by `CRC_RST`: `0` = all zeros (`0x00000000`), `1` = all ones (`0xFFFFFFFF`, masked to width — e.g., IEEE CRC-32, USB CRC-16/5) |
| `0x07` | `CRC_XOR` | 1b (all-0 / all-1) | Final XOR mode applied by `MOV_CRC`: `0` = no invert, `1` = bitwise invert (`0xFFFFFFFF`, masked to width) |
| `0x08` | `CRC_CFG` | 12b | `[0]` `lsb_first` (reflected), `[5:1]` `crc_width_m1` (`4`=CRC5, `7`=CRC8, `14`=CRC15, `15`=CRC16, `31`=CRC32), `[9:6]` `stuff_lim` (e.g., `6` for USB, `5` for CAN/HDLC), `[10]` `stuff_mode` (`0`=ones only like USB/HDLC, `1`=either 0 or 1 like CAN) |
| `0x09` | `CRC_VAL` | 32b | Live CRC accumulator (readable/writable) |
| `0x0A` | `SHIFTER_CNT` | 12b | `[5:0]` `osr_cnt`, `[11:6]` `isr_cnt` |
| `0x0B` | `PC_CUR` | 8b | Current PC (readable/writable by host when halted; allows setting custom entry point!) |

---

## 7. Global Shared Bus Address Map (`LDW`/`STW` & Host SPI)

| Address Range (Word) | Target | Description |
|---|---|---|
| `0x000 .. 0x1FF` | **2 KB Shared SRAM** | `512 × 32-bit` `RM_IHPSG13_1P_512x32_c2_bm_bist` (packets, descriptors, LUTs, logic-analyzer trace) |
| `0x200 .. 0x201` | **Core 0..1 TX FIFO** | Write pushes a 32-bit word into Core `c`'s 4-deep TX FIFO (cross-core or host streaming) |
| `0x204 .. 0x205` | **Core 0..1 RX FIFO** | Read pops a 32-bit word from Core `c`'s 4-deep RX FIFO |
| `0x208` | **FIFO Status** | `{16'b0, c1_stat[7:0], c0_stat[7:0]}` (TX/RX empty/full/level) |
| `0x209` | **Global Events** | Read/Write 8-bit global event register `EV[7:0]` |
| `0x20A` | **Global Control** | `[1:0]` `run_en` (start/stop both cores synchronously on the exact same cycle!), `[5:4]` `core_rst` |
| `0x20B` | `SYNC_EN` | `[15:0]` per-pin 2-FF input synchronizer enable |
| `0x20C` | `TRACE_CTRL` | `[0]` arm, `[1]` active, `[2]` done, `[3]` edge_only_mode, `[12:4]` write_ptr (0..511), `[21:13]` base_addr, `[31:24]` trig_tag |
| `0x20D` | `CYCLE_CNT` | Free-running 32-bit global cycle counter (for exact latency measurement & timestamping!) |

---

## 8. Host SPI Control & Loading Protocol (RP2350-Friendly)

Standard SPI Mode 0 (`CPOL=0, CPHA=0`, MSB-first), active-low `HOST_CS_N`. Every SPI frame starts with an **8-bit Command Header**:

| Command Byte | Direction | Frame Format | Description |
|---|---|---|---|
| `0x01` | Write | `[0x01][core_id:8][addr:8][w3..w0:32]...` | **Burst Write Core IMEM** (auto-increments `addr` for fast firmware loading!) |
| `0x02` | Read | `[0x02][core_id:8][addr:8][dummy:8][r3..r0:32]...` | **Burst Read Core IMEM** (verify firmware when core halted) |
| `0x03` | Write | `[0x03][addr_hi:8][addr_lo:8][w3..w0:32]...` | **Burst Write Shared Bus** (2 KB Shared SRAM, FIFOs, Global Ctrl, Trace) |
| `0x04` | Read | `[0x04][addr_hi:8][addr_lo:8][dummy:8][r3..r0:32]...` | **Burst Read Shared Bus** (read packets, RX FIFOs, captured Logic Analyzer trace) |
| `0x05` | Write | `[0x05][core_id:8][csr_addr:8][w3..w0:32]` | **Write Core CSR** |
| `0x06` | Read | `[0x06][core_id:8][csr_addr:8][dummy:8][r3..r0:32]` | **Read Core CSR** |
| `0x07` | Read | `[0x07][dummy:8][status3..0:32]` | **Quick Global Status** (`{cycle_lo[7:0], trace_status[7:0], ev[7:0], halted[3:0], run_en[3:0]}`) |
| `0x08` | Write | `[0x08][run_mask:8]` | **Atomic Core Run/Halt** (`run_en <= run_mask[3:0]`, optional reset pulse via `run_mask[7:4]`) |

With `HOST_SCLK` at 10–15 MHz (synchronized to 60 MHz `clk`), loading a full 256-instruction core program takes **~0.55 ms**.

---

## 9. Verification & Sign-Off Strategy

1. **Cycle-Accurate Golden Reference Model (`tools/sim.py`)**: Independent Python ISA simulator executing the exact assembled binary — used as the oracle for constrained-random differential fuzzing against RTL!
2. **Formal Verification (`formal/` with SymbiYosys + Z3/Bitwuzla)**:
   - Prove FIFO safety (no overflow/underflow, count invariants, data preservation).
   - Prove Shared SRAM arbiter fairness & mutual exclusion (no dropped grants, no simultaneous write corruption).
   - Prove Pin Crossbar isolation (unmasked core NEVER drives another core's pins; reset puts all `uio_oe = 0` to prevent bus contention!).
   - Prove Core pipeline & zero-overhead loop PC safety (no X-propagation, deterministic stall/flush invariants).
3. **End-to-End Protocol Cocotb Testbenches (`test/`)**:
   - **UART** (full-duplex concurrent TX+RX at 115200 & 1 Mbps, framing error / break recovery)
   - **SPI** (Master & Target, Modes 0, 1, 2, 3, multi-byte transfers up to 15 MHz)
   - **I2C** (Controller ↔ Target open-drain transaction with clock stretching, ACK/NACK, repeated START)
   - **Low-Speed USB (1.5 Mbps)** (SYNC + PID + DATA + NRZI + 6-ones Bit-Stuffing + CRC-5 & CRC-16 + SE0 EOP, loopback TX↔RX!)
   - **10BASE-T Ethernet (10 Mbps)** (Preamble + SFD + full Ethernet frame Manchester TX + self-clocked Manchester RX + IEEE 802.3 CRC-32 verification + 2 KB Shared SRAM buffering!)
   - **Bonus Protocols & Superpowers**: JTAG TAP shift, CAN frame with 5-bit stuffing + CRC-15, **4-Core Concurrent Multi-Protocol Stress Test**, **Autonomous SPI-to-UART Protocol Bridge**, and **512-Sample Hardware Logic Analyzer Trace Capture**!
4. **Synthesis, Area & Timing Early Check (Yosys + Tiny Tapeout LibreLane)**:
   - Run Yosys synthesis locally after every major RTL change to keep cell count comfortably inside ~12K–16K cells.
   - Push to GitHub to run the official **Tiny Tapeout `ttihp27a` LibreLane GDS + KLayout DRC + LVS + Precheck + Gate-Level Simulation** early and iterate until 0 violations at 60 MHz!
