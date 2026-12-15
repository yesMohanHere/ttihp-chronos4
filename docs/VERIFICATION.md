# CHRONOS Verification & Design Methodology

This document details the multi-layered verification, synthesis, and physical sign-off methodology used to build and verify **CHRONOS** (`tt_um_chronos4`) for the Jane Street Protocol Emulator ASIC Competition.

---

## 1. Verification Architecture (Defense in Depth)

Because ASIC bugs cannot be patched in silicon after tapeout, CHRONOS was verified across **five independent layers**:

| Layer | Tooling | Scope & Invariants Checked | Status |
|---|---|---|---|
| **1. Strict Static Lint** | Verilator 5.055 (`--lint-only -Wall`) | Zero width mismatches, zero latches, zero blocking-in-sequential (`BLKSEQ`), zero unused/undriven nets across all 8 RTL modules | **PASS (0 warnings)** |
| **2. Formal Verification (k-Induction + Cover)** | SymbiYosys (SBY) + `bitwuzla` SMT | Mathematical proofs over all reachable states for `fifo_sync`, `pin_crossbar`, `shared_bus_trace`, and `crc_stuffer` | **PASS (4/4 proven)** |
| **3. Constrained-Random Differential Fuzzing** | `tools/golden_sim.py` vs RTL (`cocotb`) | Independent Python golden ISA reference model vs CHRONOS RTL across randomized ALU, branch, 1/2-inst hardware loop, bitop, CRC-32, and Shared SRAM programs on both cores | **PASS (6/6 bit-exact)** |
| **4. End-to-End Protocol Simulation** | `cocotb` 2.1 + Icarus Verilog 14 + official IHP SRAM behavioral models | Full TX↔RX protocol verification at 60 MHz for UART, SPI, I2C (with clock stretching), Low-Speed USB (1.5 Mbps), 10BASE-T Ethernet (10 Mbps), CAN, JTAG, Dual-Core Bridge, and Logic Analyzer Trace | **PASS (10/10 tests)** |
| **5. Synthesis, Physical P&R & Gate-Level Sim** | Yosys + IHP 130nm `.lib`, Tiny Tapeout LibreLane (`ttihp27a`), KLayout DRC, Netgen LVS, Precheck, GL cocotb | `0.260 mm²` stdcells (`24.9%` of logic sea), `0/0/0` GRT overflow, `0` KLayout DRC, `0` LVS, `0` setup/hold across all 3 PVT corners (`35.4`/`56.8`/`87.2 MHz`), `5.47 mW`, **10/10 GL tests PASS** | **PASS (GDS + Precheck + GL 10/10)** |

---

## 2. Formal Verification Results (`formal/`)

All formal proofs run in ~1 second using SymbiYosys + `bitwuzla` via full **k-induction (`mode prove`)**:

1. **`formal/fifo_sync.sby`** (`prove` + `cover`):
   - Proves `cnt <= DEPTH`, `empty == (cnt == 0)`, `full == (cnt == DEPTH)`, and `(wr_ptr - rd_ptr) == cnt[1:0]` for all reachable states.
   - Uses an `(* anyconst *)` two-port data-integrity scoreboard (`f_const_addr`, `f_const_data`) with inductive invariant `mem[f_const_addr] == f_const_data` to mathematically prove that **any arbitrary 32-bit word pushed into the FIFO is read out bit-exact with no corruption or silent drops**, even under simultaneous push+pop when full.
   - `cover` witnesses reachability of full, simultaneous push+pop-while-full, and end-to-end tracked-word delivery.
2. **`formal/pin_crossbar.sby`** (`prove`):
   - Proves rising and falling edge pulses are mutually exclusive on every virtual pin (`(vin_rise & vin_fall) == 0`).
   - Proves **strict pin isolation**: if no core owns pin `p`, `vout[p] == 0` and `voe[p] == 0` regardless of arbitrary core outputs; if only Core 0 owns pin `p`, other cores can never perturb `vout[p]`.
3. **`formal/shared_bus_trace.sby`** (`prove`):
   - Proves **one-hot mutual exclusion** across all bus masters (Trace Engine, Host SPI, Cores): `(f_grants & (f_grants - 1)) == 0`.
   - Proves **no spurious grants** (every grant implies an active request) and **work conservation** (if any master requests, some master is granted).
   - Proves the 512×32 Shared SRAM never asserts `WEN` and `REN` simultaneously.
4. **`formal/crc_stuffer.sby`** (`prove`):
   - Proves `crc_final` is always strictly masked to the configured CRC width (`1..32` bits).
   - Proves reset, `stuff_rst`, `stuff_lim == 0` disable, and `stuff_hit` run-counter reset invariants.

---

## 3. Protocol Simulation Results (`test/test.py`)

All 10 cocotb tests run directly through the physical 4-pin **Host SPI loader** (`ui_in[2:0]`/`uo_out[0]`) and official **IHP `RM_IHPSG13_1P_*` SRAM behavioral models** at **60 MHz** (`16.666 ns` clock):

| Test | Protocols / Features Exercised | Key Verified Outputs |
|---|---|---|
| `test_01_host_spi_and_sram` | Host SPI Mode-0 burst R/W, both 256×32 IMEM SRAMs, 512×32 Shared SRAM, CSRs, Cycle Counter | `uio_oe == 0` post-reset; bit-exact R/W across all 4 KB SRAM |
| `test_02_isa_loops_and_shmem` | 1-inst & 2-inst zero-overhead `LOOP`, 2-level nested `CALL`/`RET`, `STB`/`LDW` byte masking, `MOV_BITREV` | `123`, `0x1122EE44`, `0x80000001` |
| `test_03_uart_full_duplex` | Core 0 UART TX ↔ Core 1 UART RX (1.5 Mbps NCO + `AUTO_SNAP`) | `['0x4a', '0x53', '0xa5', '0x55']` |
| `test_04_spi_master_and_crc` | Core 0 SPI Mode-0 Master (10 MHz @ 60 MHz) + parallel `aux(tx)`/`aux(rx)` CRC-16-CCITT | MOSI `['0xa5','0x3c','0xf0']`, MISO `['0x5a','0xc3','0x0f']` |
| `test_05_i2c_open_drain_clock_stretch` | True open-drain `VOE` side-set + 15-cycle target SCL clock stretching + ACK/NACK | `START`, `[0xA0, 0x6B]`, `ACK=0, NACK=1`, `STOP` |
| `test_06_usb_low_speed_1p5mbps` | Core 0 USB LS TX ↔ Core 1 USB LS RX (1.5 Mbps, 40.00 cycles/bit) with `0xFF` & `0x843F` forcing **6-ones bit-stuffing** on both DATA and CRC-16 + SE0 EOP | `PID=0xC3`, `DATA=[0xFF, 0x5A]`, `CRC16=0x843F`, exact USB residue `0x4FFE`, EOP detected |
| `test_07_ethernet_10baset_10mbps` | Core 0 10BASE-T TX ↔ Core 1 10BASE-T RX (**10.000 Mbps**, exact 6.000 cycles/bit Manchester, gapless auto-pull/auto-push, self-clocked RX + EOP timeout) | Payload `[0xDEADBEEF, 0xCAFEBABE, 0x4A414E45]`, IEEE 802.3 CRC-32 `FCS=0xAEAB96DE` (matches `zlib.crc32`), exact magic residue `0xDEBB20E3` |
| `test_08_can_and_jtag` | Core 0 CAN TX (5-identical-bit stuffing + hardware CAN CRC-15) + Core 1 JTAG TAP Master concurrently | `CAN_CRC15=0x2E9C`, JTAG `TDI=0xA5`, `TMS=0x3C`, `TDO=0x5A` |
| `test_09_multicore_bridge_and_logic_analyzer` | Dual-core concurrent bridge (`bridge_and_trace.asm` on Core 1 + `uart_tx.asm` on Core 0): UART RX → Shared SRAM logging → Cross-Core TX FIFO bridge + **512-sample Hardware Logic Analyzer Trace** triggered on magic byte `0xA5` | Shared SRAM log `[0x42, 0xA5]`, `trace_done=1`, `trace_tag=0xA5`, live waveform samples captured at `0x100..0x1FF` |
| `test_10_differential_isa_fuzz` | Constrained-random differential verification (`tools/golden_sim.py` vs RTL across both cores) | 6/6 randomized programs matched `GoldenCore` bit-for-bit |

---

## 4. Synthesis, Silicon Area & Physical Design Convergence

Mapped with Yosys 0.71 directly against the IHP 130nm `sg13g2_stdcell_typ_1p20V_25C.lib` (same cell geometry as SG13CMOS5L):

| Resource | Measured Area / Count | Share of `8x4` Die (`1.225 mm²`) |
|---|---|---|
| `2 × RM_IHPSG13_1P_256x32_c2_bm_bist` (IMEM0..1) | `0.099 mm²` (2 KB) | 8.1% |
| `1 × RM_IHPSG13_1P_512x32_c2_bm_bist` (Shared SRAM) | `0.080 mm²` (2 KB) | 6.5% |
| `2 × chronos4_core` (unified writeback, 4×4-deep FIFOs, 2 CRC/Stuffers) | `0.216 mm²` | 17.6% |
| `host_spi` + `shared_bus_trace` + `pin_crossbar` | `0.042 mm²` | 3.4% |
| **Total Standard Cells** (`1,952` FFs) | **`0.260 mm²`** | **21.2% of die (`24.9%` of open logic sea)** |
| **Total Silicon Footprint (3 SRAMs + Logic)** | **`0.439 mm²`** | **35.8% total utilization** |

### Final Post-P&R Silicon Sign-Off Metrics (Tiny Tapeout `ttihp27a`, IHP SG13CMOS5L)

| Sign-Off Check | Final Measured Result |
|---|---|
| **Global Routing (`GRT-0096`)** | `Metal2` `42.23%`, `Metal3` `54.09%`, `Metal4` `8.76%` — **`0 / 0 / 0` overflow** (`36.7%` total) |
| **Detailed Routing (`OpenROAD.DRT`)** | **`0` DRC violations**, `1.782 m` wirelength, `195,143` vias, `0` antennas, `0` disconnected pins |
| **Multi-Corner STA (`CLOCK_PERIOD = 32 ns`)** | `nom_slow_1p08V_125C`: **`35.40 MHz`** (`0` viol) · `nom_typ_1p20V_25C`: **`56.85 MHz`** (`0` viol) · `nom_fast_1p32V_m40C`: **`87.24 MHz`** (`0` viol) |
| **Hold Timing (All 3 Corners)** | **`0` hold violations** (`fast`, `typ`, `slow`) |
| **IR Drop & Power (`OpenROAD.IRDropReport`)** | **`5.47 mW`**, `1.20 V` supply / `1.20 V` worst-case (`~0 mV` drop), `0` `PSM-0043`/`PSM-0069` errors |
| **LVS (`Netgen.LVS`)** | **CLEAN (`0` LVS errors)** |
| **Tiny Tapeout Precheck (Full KLayout SG13CMOS5L DRC)** | **PASS (`0` DRC violations across `5,689,878` polygons, `1,225,257.06 µm²`)** |
| **Gate-Level Simulation (`gl_test`)** | **10/10 PASS (`FAIL=0, SKIP=0`, `226.7 s`)** on post-P&R `gate_level_netlist.v` + IHP SRAM models |
| **Interactive 3D GDS Viewer** | [https://yesmohanhere.github.io/ttihp-chronos4/](https://yesmohanhere.github.io/ttihp-chronos4/) |

Physical design iterations through Tiny Tapeout's LibreLane flow on **IHP SG13CMOS5L** directly shaped the final silicon architecture:
1. **Datapath Refactoring:** Early Yosys profiling caught dynamic pin-indexed loops synthesizing 66 chained barrel shifters/core (unified into masked shifts) and 4× duplicated register-file writeback muxes/adders (unified into a single writeback port and shared 32-bit adder).
2. **Eliminating ABC Pre-Placement Buffer Bloat:** LibreLane synthesis logs revealed default/`AREA 3` ABC `100k` wireload buffering inserting 36,163 redundant buffers (`+0.35 mm²`); switching to `SYNTH_STRATEGY: "AREA 2"` with `SYNTH_ABC_BUFFERING: false` and `SYNTH_SIZING: false` cut standard-cell area by ~43%, letting OpenROAD's placement-aware Resizer handle real buffering.
3. **Solving 3-Metal (`Metal3` Horizontal) Routing & Non-Convex Macro Channels:** SG13CMOS5L provides only 3 signal routing layers (`Metal2`–`Metal4`, with `Metal3` as the sole horizontal layer). Iterative P&R experiments showed:
   - 4 cores + 5 SRAMs (`146%` Metal3) and 3 cores + 4 SRAMs (`101%` Metal3) exceeded 3-metal capacity.
   - Right-sizing to **2 full cores + 3 hard SRAMs (4 KB)** with 4-deep FIFOs brought global Metal3 demand to ~`68%`, but any non-convex macro layout (a top macro creating a tunnel mouth, or the taller `191 µm` `512×32` `shram` sitting between standard-cell regions) caused `FastRoute` overflow to cut horizontally across `shram` on `Metal4` into internal power columns.
   - Placing all 3 SRAMs in a **monotonic orthogonally-convex bottom-left staircase** (`shram` at `3.36`, `imem0` at `430.48`, `imem1` at `857.60`, `10.48 µm` gaps `< 2 × 6.0 µm` halo) with `GRT_ADJUSTMENT: 0.20`, `GRT_MACRO_EXTENSION: 1`, `Metal2`–`Metal4` macro `ROUTING_OBSTRUCTIONS`, and `SramClassic` LEF gap trimming (`trim_sram_lef.py`) dropped global routing overflow to **`0 / 0 / 0`** and converged cleanly to **0 DRC, 0 LVS, 0 timing violations, Precheck PASS, and 10/10 Gate-Level Sim PASS**.

---

## 5. Use of AI Tools (Transparency Disclosure)

Per the competition FAQ, AI-assisted coding and verification workflows were used interactively during architecture exploration, RTL authoring, assembler/firmware development, and verification testbench generation. Every architectural invariant, timing budget, and bug fix was independently verified using deterministic open-source EDA tools:
- **Verilator** for strict static linting,
- **Yosys + IHP 130nm Liberty** for real silicon area measurement and hotspot refactoring,
- **SymbiYosys + Bitwuzla** for unbounded k-induction formal proofs (which caught an initial reset-step assertion gap and enforced exact inductive invariants),
- **Constrained-random differential fuzzing** against an independent Python ISA model, and
- **Cycle-accurate cocotb protocol simulations** against official IHP SRAM behavioral models (which caught a real Host SPI synchronizer setup margin issue, a trace-buffer wraparound bug, and a 22-cycle USB bit-stuffing sample-point offset).
