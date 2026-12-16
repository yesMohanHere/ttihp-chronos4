# CHRONOS Verification and Physical Results

This document states what has been checked on `tt_um_chronos4`, how, and what has not. Known defects are listed in [ARCHITECTURE.md, section 9](ARCHITECTURE.md#9-known-limitations).

Physical numbers come from the `gds` GitHub Actions run `49480640421` on commit `1a05849`. The run page keeps the full log and the metrics file.

---

## 1. Summary

| Check | Tool | What it covers | Result |
|---|---|---|---|
| Lint | Verilator 5.055, `--lint-only -Wall` | All 8 RTL files. Four lint waivers are in the source (`project.v`, `sram_bb.v`). | 0 warnings |
| Formal | SymbiYosys with `bitwuzla` | `fifo_sync`, `pin_crossbar`, `shared_bus_trace`, `crc_stuffer`. **The cores and the host SPI are not formally verified.** | 4 of 4 proofs pass |
| Random programs | `tools/golden_sim.py` against RTL | 6 fixed seeds, one core at a time | 6 of 6 match |
| Protocol simulation | cocotb 2.1, Icarus Verilog, IHP SRAM models | 10 tests at 60 MHz | 10 of 10 pass |
| Gate-level simulation | Same tests on the post-layout netlist | Functional only: no back-annotated delays. The random test runs 2 programs instead of 6. | 10 of 10 pass |
| Layout | LibreLane, KLayout, Netgen, Tiny Tapeout precheck | DRC, LVS, routing, static timing | See section 4 |

A passing test shows that the tested path works. Several of these tests connect CHRONOS firmware to CHRONOS firmware, so a timing error that both ends tolerate is not caught. The firmware limitations in section 9 of the architecture document were found by looking at the pins directly.

---

## 2. Formal Proofs (`formal/`)

All four use k-induction (`mode prove`), so they hold for every reachable state of the module, not just up to a fixed depth.

1. **`fifo_sync`** (`prove` and `cover`): the count never exceeds the depth; `empty`, `full` and the pointers agree with the count; and any word *accepted* by the FIFO is read out unchanged. A push to a full FIFO without a simultaneous pop is dropped by design. The proof does not say that callers avoid this.
2. **`pin_crossbar`**: a pin never reports a rising and a falling edge at once; a pin that no core owns is driven to 0 with its output enable off; a pin that only core 0 owns follows core 0 alone.
3. **`shared_bus_trace`**: at most one master is granted at a time; every grant has a request; some master is granted whenever any master requests; the shared SRAM is never read and written at once. It does not prove fairness: the trace engine can hold the bus for a whole capture.
4. **`crc_stuffer`**: the CRC output stays within the configured width, and the resets and the disabled state of the bit-stuffer behave as specified. It does not prove the CRC arithmetic, which the protocol tests check against reference values.

> Run SymbiYosys from a local disk. On some network file systems it stops with `database is locked`.

---

## 3. Simulation Tests (`test/test.py`)

Every test loads its program through the host SPI pins, as a real host would, and uses the IHP behavioural SRAM models. The clock is 60 MHz.

| Test | What it exercises | What it checks |
|---|---|---|
| `test_01_host_spi_and_sram` | Host SPI, instruction and shared SRAM, CSRs, cycle counter | Output enables are 0 after reset; data reads back |
| `test_02_isa_loops_and_shmem` | 1- and 2-instruction loops, two-level `CALL`/`RET`, byte writes, bit reverse | Results in SRAM and FIFO |
| `test_03_uart_full_duplex` | UART TX on core 0 looped to UART RX on core 1 at 1.5 Mbaud | 4 bytes arrive |
| `test_04_spi_master_and_crc` | SPI master, **mode 0**, 10 MHz, 3 single-byte transfers | MOSI, MISO and CRC-16 |
| `test_05_i2c_open_drain_clock_stretch` | I2C write of an address and one data byte, with 15 cycles of clock stretching | START, STOP, both bytes, ACK and NACK |
| `test_06_usb_low_speed_1p5mbps` | USB low-speed TX looped to RX, with bit-stuffing | PID, 2 data bytes, CRC-16, end of packet |
| `test_07_ethernet_10baset_10mbps` | 10BASE-T TX looped to RX | 3 payload words, CRC-32 |
| `test_08_can_and_jtag` | CAN transmit on core 0 and JTAG on core 1 | CAN CRC-15 value, JTAG TDI, TMS and TDO. It does not check a complete CAN frame. |
| `test_09_multicore_bridge_and_logic_analyzer` | UART received by core 1, logged to SRAM and forwarded to core 0, with a trace triggered by byte `0xA5` | Logged bytes, trace done, tag, and at least one non-zero word among the first 8 samples. The trace base is `0x100`, so it captures **256 samples**. |
| `test_10_differential_isa_fuzz` | 6 random programs of about 35 operations | Final results match the Python model. Programs contain no branches inside loops, and cycle counts are not compared. |

Not covered by these tests: SPI modes 1 to 3, SPI or I2C target operation, I2C reads and repeated START, UART at low baud rates, clock offset or jitter on the receivers, and a full 512-sample trace.

---

## 4. Physical Results

### Timing (static timing analysis, `CLOCK_PERIOD = 32 ns`)

| Corner | Maximum clock | Worst setup slack | Worst hold slack |
|---|---|---|---|
| `nom_slow_1p08V_125C` | 35.40 MHz | 1.29 ns | 0.71 ns |
| `nom_typ_1p20V_25C` | 56.85 MHz | 10.48 ns | 0.35 ns |
| `nom_fast_1p32V_m40C` | 87.24 MHz | 15.87 ns | 0.14 ns |

There are no setup or hold violations at 32 ns (31.25 MHz). **60 MHz is not met at the typical or slow corner.**

The same report contains electrical design-rule warnings that remain in the layout: **292 max-slew, 31 max-capacitance and 16 max-fanout violations** (worst corner). These are reliability and margin warnings, separate from DRC.

### Area, routing and power

| Item | Result |
|---|---|
| Standard cells after synthesis | 0.265 mm² |
| Standard cells after layout (without fill) | 0.340 mm², 25,955 cells, of which 1,942 are flip-flops and 5,318 are timing-repair buffers |
| SRAM macros | 0.179 mm² |
| Core utilization | 42.9% including macros, 33.0% for standard cells alone |
| Global routing use | Metal2 42.23%, Metal3 54.09%, Metal4 8.76%, no overflow |
| Detailed routing | 0 DRC errors, 1.782 m of wire, 195,143 vias, 0 antenna violations |
| Estimated power | 5.46 mW (tool estimate, not a measurement) |
| Estimated supply drop | 0.12 mV on `VPWR`, 0.13 mV on `VGND`, typical corner |

### Sign-off checks

| Check | Result |
|---|---|
| LVS (Netgen) | 0 errors |
| Tiny Tapeout precheck, including KLayout DRC | Pass |
| Gate-level simulation | 10 of 10 pass |
| Power-grid connectivity | All shapes on `VPWR` and `VGND` connected at the IR-drop step. An earlier step reports 12,617 violations; see [why that is expected](ARCHITECTURE.md#two-power-grid-details-that-look-alarming-but-are-not). |

The layout can be viewed at [yesmohanhere.github.io/ttihp-chronos4](https://yesmohanhere.github.io/ttihp-chronos4/).

### Choices that made the layout work

- **Two cores and three SRAMs.** The process has three signal routing layers, and only Metal3 runs horizontally.
- **SRAMs in one row on the bottom edge,** so that no routing between standard cells has to cross a macro.
- **Buffering left to placement.** `SYNTH_ABC_BUFFERING` and `SYNTH_SIZING` are off, so that buffers are added after placement, when wire lengths are known.

---

## 5. Use of AI Tools

AI assistants were used for architecture exploration, RTL, firmware, the assembler, tests and documentation. Their output was checked with the tools listed in section 1. Those checks have limits, which this document states, and later reviews did find defects that the original tests had missed.
