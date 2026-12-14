// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Top-Level Module (Tiny Tapeout 8x4 IHP SG13CMOS5L)
//
// Instantiates:
//   - 4 x Cycle-Exact 32-bit VLIW Protocol Cores (chronos4_core)
//   - 4 x RM_IHPSG13_1P_256x32_c2_bm_bist dedicated Instruction SRAMs (imem0..3)
//   - 1 x RM_IHPSG13_1P_512x32_c2_bm_bist Shared Packet/Trace SRAM (shram)
//   - 1 x Mode-0 Host SPI Control & Program Loader (host_spi)
//   - 1 x Programmable Pin Crossbar & Synchronizers (pin_crossbar)
//   - 1 x Shared Bus Arbiter, Cross-Core Mailboxes & Hardware Trace Engine

`default_nettype none

`include "chronos4_defs.vh"

/* verilator lint_off DECLFILENAME */
module tt_um_chronos4 (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock (60 MHz target)
    input  wire       rst_n     // reset_n - low to reset
);

    wire _unused = &{ena, 1'b0};

    // ========================================================================
    // Interconnect Wires
    // ========================================================================
    wire [3:0]  run_en;
    wire [3:0]  core_soft_rst;
    wire [3:0]  halted_vec;
    wire [15:0] sync_en;
    wire [7:0]  global_ev;
    wire [31:0] global_status;

    // Virtual Pin Crossbar wires
    wire [15:0] vin, vin_rise, vin_fall;
    wire [14:0] vout;
    wire [7:0]  voe;

    wire [14:0] c0_out, c1_out, c2_out, c3_out;
    wire [14:0] c0_out_mask, c1_out_mask, c2_out_mask, c3_out_mask;
    wire [7:0]  c0_oe, c1_oe, c2_oe, c3_oe;
    wire [7:0]  c0_oe_mask, c1_oe_mask, c2_oe_mask, c3_oe_mask;

    // Host SPI <-> System wires
    wire        spi_miso;
    wire        h_imem_wr, h_imem_rd;
    wire [1:0]  h_imem_core;
    wire [7:0]  h_imem_addr;
    wire [31:0] h_imem_wdata;
    wire [31:0] h_imem_rdata;

    wire        h_csr_wr;
    wire [1:0]  h_csr_core;
    wire [3:0]  h_csr_addr;
    wire [31:0] h_csr_wdata;
    wire [31:0] h_csr_rdata;

    wire        h_bus_req, h_bus_we, h_bus_gnt, h_bus_rvalid;
    wire [9:0]  h_bus_addr;
    wire [31:0] h_bus_wdata, h_bus_rdata;
    wire [3:0]  h_bus_wmask;

    wire        h_run_wr;
    wire [7:0]  h_run_val;

    // Core <-> IMEM SRAM wires
    wire        c0_imem_ren, c1_imem_ren, c2_imem_ren, c3_imem_ren;
    wire [7:0]  c0_imem_addr, c1_imem_addr, c2_imem_addr, c3_imem_addr;
    wire [31:0] imem0_dout, imem1_dout, imem2_dout, imem3_dout;

    // Core <-> Shared Bus wires
    wire [3:0]   c_bus_req, c_bus_we, c_bus_gnt, c_bus_rvalid;
    wire [9:0]   c0_baddr, c1_baddr, c2_baddr, c3_baddr;
    wire [31:0]  c0_bwdata, c1_bwdata, c2_bwdata, c3_bwdata;
    wire [3:0]   c0_bwmask, c1_bwmask, c2_bwmask, c3_bwmask;
    wire [31:0]  c_bus_rdata;

    // Core CSR readbacks
    wire [31:0] c0_csr_rd, c1_csr_rd, c2_csr_rd, c3_csr_rd;

    // Core FIFO Mailbox wires
    wire [3:0]  core_tx_push, core_rx_pop;
    wire [31:0] core_tx_wdata;
    wire [31:0] c0_rx_rd, c1_rx_rd, c2_rx_rd, c3_rx_rd;
    wire [7:0]  c0_fstat, c1_fstat, c2_fstat, c3_fstat;

    // Core Event & Trace Trigger wires
    wire [7:0] c0_ev_set, c1_ev_set, c2_ev_set, c3_ev_set;
    wire [7:0] c0_ev_clr, c1_ev_clr, c2_ev_clr, c3_ev_clr;
    wire       c0_ttrig, c1_ttrig, c2_ttrig, c3_ttrig;
    wire [7:0] c0_ttag, c1_ttag, c2_ttag, c3_ttag;

    // Shared 512x32 SRAM wires
    wire        shram_men, shram_wen, shram_ren;
    wire [8:0]  shram_addr;
    wire [31:0] shram_din, shram_bm, shram_dout;

    // ========================================================================
    // Physical Pin Mapping
    // ========================================================================
    assign uo_out  = {vout[14:8], spi_miso};
    assign uio_out = vout[7:0];
    assign uio_oe  = voe;

    // ========================================================================
    // Host SPI Controller
    // ========================================================================
    assign h_imem_rdata = (h_imem_core == 2'd0) ? imem0_dout :
                          (h_imem_core == 2'd1) ? imem1_dout :
                          (h_imem_core == 2'd2) ? imem2_dout : imem3_dout;

    assign h_csr_rdata  = (h_csr_core  == 2'd0) ? c0_csr_rd :
                          (h_csr_core  == 2'd1) ? c1_csr_rd :
                          (h_csr_core  == 2'd2) ? c2_csr_rd : c3_csr_rd;

    host_spi u_host_spi (
        .clk           (clk),
        .rst_n         (rst_n),
        .spi_sclk      (ui_in[0]),
        .spi_mosi      (ui_in[1]),
        .spi_cs_n      (ui_in[2]),
        .spi_miso      (spi_miso),
        .imem_wr_pulse (h_imem_wr),
        .imem_rd_pulse (h_imem_rd),
        .imem_core_sel (h_imem_core),
        .imem_addr     (h_imem_addr),
        .imem_wdata    (h_imem_wdata),
        .imem_rdata    (h_imem_rdata),
        .csr_wr_pulse  (h_csr_wr),
        .csr_core_sel  (h_csr_core),
        .csr_addr      (h_csr_addr),
        .csr_wdata     (h_csr_wdata),
        .csr_rdata     (h_csr_rdata),
        .bus_req       (h_bus_req),
        .bus_we        (h_bus_we),
        .bus_addr      (h_bus_addr),
        .bus_wdata     (h_bus_wdata),
        .bus_wmask     (h_bus_wmask),
        .bus_gnt       (h_bus_gnt),
        .bus_rvalid    (h_bus_rvalid),
        .bus_rdata     (h_bus_rdata),
        .global_status (global_status),
        .run_wr_pulse  (h_run_wr),
        .run_wr_val    (h_run_val)
    );

    // ========================================================================
    // Programmable Pin Crossbar & Synchronizers
    // ========================================================================
    pin_crossbar u_crossbar (
        .clk         (clk),
        .rst_n       (rst_n),
        .ui_in       (ui_in),
        .uio_in      (uio_in),
        .sync_en     (sync_en),
        .c0_out      (c0_out),
        .c0_out_mask (c0_out_mask),
        .c0_oe       (c0_oe),
        .c0_oe_mask  (c0_oe_mask),
        .c1_out      (c1_out),
        .c1_out_mask (c1_out_mask),
        .c1_oe       (c1_oe),
        .c1_oe_mask  (c1_oe_mask),
        .c2_out      (c2_out),
        .c2_out_mask (c2_out_mask),
        .c2_oe       (c2_oe),
        .c2_oe_mask  (c2_oe_mask),
        .c3_out      (c3_out),
        .c3_out_mask (c3_out_mask),
        .c3_oe       (c3_oe),
        .c3_oe_mask  (c3_oe_mask),
        .vin         (vin),
        .vin_rise    (vin_rise),
        .vin_fall    (vin_fall),
        .vout        (vout),
        .voe         (voe)
    );

    // ========================================================================
    // Shared Bus Arbiter, Cross-Core Mailboxes & Hardware Trace Engine
    // ========================================================================
    wire       any_trace_trig = c0_ttrig || c1_ttrig || c2_ttrig || c3_ttrig;
    wire [7:0] sel_trace_tag  = c0_ttrig ? c0_ttag :
                                c1_ttrig ? c1_ttag :
                                c2_ttrig ? c2_ttag : c3_ttag;

    shared_bus_trace u_shared_bus (
        .clk                (clk),
        .rst_n              (rst_n),
        .host_req           (h_bus_req),
        .host_we            (h_bus_we),
        .host_addr          (h_bus_addr),
        .host_wdata         (h_bus_wdata),
        .host_wmask         (h_bus_wmask),
        .host_gnt           (h_bus_gnt),
        .host_rvalid        (h_bus_rvalid),
        .host_rdata         (h_bus_rdata),
        .host_run_wr        (h_run_wr),
        .host_run_val       (h_run_val),
        .c_req              (c_bus_req),
        .c_we               (c_bus_we),
        .c_addr_flat        ({c3_baddr, c2_baddr, c1_baddr, c0_baddr}),
        .c_wdata_flat       ({c3_bwdata, c2_bwdata, c1_bwdata, c0_bwdata}),
        .c_wmask_flat       ({c3_bwmask, c2_bwmask, c1_bwmask, c0_bwmask}),
        .c_gnt              (c_bus_gnt),
        .c_rvalid           (c_bus_rvalid),
        .c_rdata            (c_bus_rdata),
        .core_tx_push       (core_tx_push),
        .core_tx_wdata      (core_tx_wdata),
        .core_rx_pop        (core_rx_pop),
        .core0_rx_rdata     (c0_rx_rd),
        .core1_rx_rdata     (c1_rx_rd),
        .core2_rx_rdata     (c2_rx_rd),
        .core3_rx_rdata     (c3_rx_rd),
        .fifo_status_all    ({c3_fstat, c2_fstat, c1_fstat, c0_fstat}),
        .run_en             (run_en),
        .core_soft_rst      (core_soft_rst),
        .sync_en            (sync_en),
        .global_ev          (global_ev),
        .ev_set_or          (c0_ev_set | c1_ev_set | c2_ev_set | c3_ev_set),
        .ev_clr_or          (c0_ev_clr | c1_ev_clr | c2_ev_clr | c3_ev_clr),
        .halted_vec         (halted_vec),
        .trace_ui           (ui_in),
        .trace_uio_in       (uio_in),
        .trace_uo           (uo_out),
        .trace_trig_in      (any_trace_trig),
        .trace_trig_tag_in  (sel_trace_tag),
        .trace_any_edge     (|(vin_rise[12:0] | vin_fall[12:0])),
        .global_status_word (global_status),
        .shram_men          (shram_men),
        .shram_wen          (shram_wen),
        .shram_ren          (shram_ren),
        .shram_addr         (shram_addr),
        .shram_din          (shram_din),
        .shram_bm           (shram_bm),
        .shram_dout         (shram_dout)
    );

    // ========================================================================
    // 4 x Cycle-Exact VLIW Protocol Cores
    // ========================================================================
    chronos4_core #(.CORE_ID(2'd0)) u_core0 (
        .clk              (clk),
        .rst_n            (rst_n),
        .run_en           (run_en[0]),
        .core_soft_rst    (core_soft_rst[0]),
        .halted_self      (halted_vec[0]),
        .imem_ren         (c0_imem_ren),
        .imem_addr        (c0_imem_addr),
        .imem_rdata       (imem0_dout),
        .hcsr_wr          (h_csr_wr && (h_csr_core == 2'd0)),
        .hcsr_addr        (h_csr_addr),
        .hcsr_wdata       (h_csr_wdata),
        .hcsr_rdata       (c0_csr_rd),
        .ext_tx_push      (core_tx_push[0]),
        .ext_tx_wdata     (core_tx_wdata),
        .ext_rx_pop       (core_rx_pop[0]),
        .ext_rx_rdata     (c0_rx_rd),
        .fifo_status      (c0_fstat),
        .vin              (vin),
        .vin_rise         (vin_rise),
        .vin_fall         (vin_fall),
        .core_out         (c0_out),
        .core_out_mask    (c0_out_mask),
        .core_oe          (c0_oe),
        .core_oe_mask     (c0_oe_mask),
        .global_ev_in     (global_ev),
        .ev_set_pulse     (c0_ev_set),
        .ev_clr_pulse     (c0_ev_clr),
        .trace_trig_pulse (c0_ttrig),
        .trace_trig_tag   (c0_ttag),
        .bus_req          (c_bus_req[0]),
        .bus_we           (c_bus_we[0]),
        .bus_addr         (c0_baddr),
        .bus_wdata        (c0_bwdata),
        .bus_wmask        (c0_bwmask),
        .bus_gnt          (c_bus_gnt[0]),
        .bus_rvalid       (c_bus_rvalid[0]),
        .bus_rdata        (c_bus_rdata)
    );

    chronos4_core #(.CORE_ID(2'd1)) u_core1 (
        .clk              (clk),
        .rst_n            (rst_n),
        .run_en           (run_en[1]),
        .core_soft_rst    (core_soft_rst[1]),
        .halted_self      (halted_vec[1]),
        .imem_ren         (c1_imem_ren),
        .imem_addr        (c1_imem_addr),
        .imem_rdata       (imem1_dout),
        .hcsr_wr          (h_csr_wr && (h_csr_core == 2'd1)),
        .hcsr_addr        (h_csr_addr),
        .hcsr_wdata       (h_csr_wdata),
        .hcsr_rdata       (c1_csr_rd),
        .ext_tx_push      (core_tx_push[1]),
        .ext_tx_wdata     (core_tx_wdata),
        .ext_rx_pop       (core_rx_pop[1]),
        .ext_rx_rdata     (c1_rx_rd),
        .fifo_status      (c1_fstat),
        .vin              (vin),
        .vin_rise         (vin_rise),
        .vin_fall         (vin_fall),
        .core_out         (c1_out),
        .core_out_mask    (c1_out_mask),
        .core_oe          (c1_oe),
        .core_oe_mask     (c1_oe_mask),
        .global_ev_in     (global_ev),
        .ev_set_pulse     (c1_ev_set),
        .ev_clr_pulse     (c1_ev_clr),
        .trace_trig_pulse (c1_ttrig),
        .trace_trig_tag   (c1_ttag),
        .bus_req          (c_bus_req[1]),
        .bus_we           (c_bus_we[1]),
        .bus_addr         (c1_baddr),
        .bus_wdata        (c1_bwdata),
        .bus_wmask        (c1_bwmask),
        .bus_gnt          (c_bus_gnt[1]),
        .bus_rvalid       (c_bus_rvalid[1]),
        .bus_rdata        (c_bus_rdata)
    );

    chronos4_core #(.CORE_ID(2'd2)) u_core2 (
        .clk              (clk),
        .rst_n            (rst_n),
        .run_en           (run_en[2]),
        .core_soft_rst    (core_soft_rst[2]),
        .halted_self      (halted_vec[2]),
        .imem_ren         (c2_imem_ren),
        .imem_addr        (c2_imem_addr),
        .imem_rdata       (imem2_dout),
        .hcsr_wr          (h_csr_wr && (h_csr_core == 2'd2)),
        .hcsr_addr        (h_csr_addr),
        .hcsr_wdata       (h_csr_wdata),
        .hcsr_rdata       (c2_csr_rd),
        .ext_tx_push      (core_tx_push[2]),
        .ext_tx_wdata     (core_tx_wdata),
        .ext_rx_pop       (core_rx_pop[2]),
        .ext_rx_rdata     (c2_rx_rd),
        .fifo_status      (c2_fstat),
        .vin              (vin),
        .vin_rise         (vin_rise),
        .vin_fall         (vin_fall),
        .core_out         (c2_out),
        .core_out_mask    (c2_out_mask),
        .core_oe          (c2_oe),
        .core_oe_mask     (c2_oe_mask),
        .global_ev_in     (global_ev),
        .ev_set_pulse     (c2_ev_set),
        .ev_clr_pulse     (c2_ev_clr),
        .trace_trig_pulse (c2_ttrig),
        .trace_trig_tag   (c2_ttag),
        .bus_req          (c_bus_req[2]),
        .bus_we           (c_bus_we[2]),
        .bus_addr         (c2_baddr),
        .bus_wdata        (c2_bwdata),
        .bus_wmask        (c2_bwmask),
        .bus_gnt          (c_bus_gnt[2]),
        .bus_rvalid       (c_bus_rvalid[2]),
        .bus_rdata        (c_bus_rdata)
    );

    chronos4_core #(.CORE_ID(2'd3)) u_core3 (
        .clk              (clk),
        .rst_n            (rst_n),
        .run_en           (run_en[3]),
        .core_soft_rst    (core_soft_rst[3]),
        .halted_self      (halted_vec[3]),
        .imem_ren         (c3_imem_ren),
        .imem_addr        (c3_imem_addr),
        .imem_rdata       (imem3_dout),
        .hcsr_wr          (h_csr_wr && (h_csr_core == 2'd3)),
        .hcsr_addr        (h_csr_addr),
        .hcsr_wdata       (h_csr_wdata),
        .hcsr_rdata       (c3_csr_rd),
        .ext_tx_push      (core_tx_push[3]),
        .ext_tx_wdata     (core_tx_wdata),
        .ext_rx_pop       (core_rx_pop[3]),
        .ext_rx_rdata     (c3_rx_rd),
        .fifo_status      (c3_fstat),
        .vin              (vin),
        .vin_rise         (vin_rise),
        .vin_fall         (vin_fall),
        .core_out         (c3_out),
        .core_out_mask    (c3_out_mask),
        .core_oe          (c3_oe),
        .core_oe_mask     (c3_oe_mask),
        .global_ev_in     (global_ev),
        .ev_set_pulse     (c3_ev_set),
        .ev_clr_pulse     (c3_ev_clr),
        .trace_trig_pulse (c3_ttrig),
        .trace_trig_tag   (c3_ttag),
        .bus_req          (c_bus_req[3]),
        .bus_we           (c_bus_we[3]),
        .bus_addr         (c3_baddr),
        .bus_wdata        (c3_bwdata),
        .bus_wmask        (c3_bwmask),
        .bus_gnt          (c_bus_gnt[3]),
        .bus_rvalid       (c_bus_rvalid[3]),
        .bus_rdata        (c_bus_rdata)
    );

    // ========================================================================
    // 5 x Hard IHP SG13CMOS5L SRAM Macros (Flat instance names for config.json)
    // ========================================================================
    wire h_sel0 = !run_en[0] && (h_imem_core == 2'd0);
    wire h_sel1 = !run_en[1] && (h_imem_core == 2'd1);
    wire h_sel2 = !run_en[2] && (h_imem_core == 2'd2);
    wire h_sel3 = !run_en[3] && (h_imem_core == 2'd3);

    RM_IHPSG13_1P_256x32_c2_bm_bist imem0 (
        .A_CLK       (clk),
        .A_MEN       (run_en[0] ? c0_imem_ren : (h_sel0 && (h_imem_wr || h_imem_rd))),
        .A_WEN       (run_en[0] ? 1'b0        : (h_sel0 && h_imem_wr)),
        .A_REN       (run_en[0] ? c0_imem_ren : (h_sel0 && h_imem_rd)),
        .A_ADDR      (run_en[0] ? c0_imem_addr : h_imem_addr),
        .A_DIN       (h_imem_wdata),
        .A_DLY       (1'b1),
        .A_DOUT      (imem0_dout),
        .A_BM        (32'hFFFF_FFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'd0),
        .A_BIST_DIN  (32'd0),
        .A_BIST_BM   (32'd0)
    );

    RM_IHPSG13_1P_256x32_c2_bm_bist imem1 (
        .A_CLK       (clk),
        .A_MEN       (run_en[1] ? c1_imem_ren : (h_sel1 && (h_imem_wr || h_imem_rd))),
        .A_WEN       (run_en[1] ? 1'b0        : (h_sel1 && h_imem_wr)),
        .A_REN       (run_en[1] ? c1_imem_ren : (h_sel1 && h_imem_rd)),
        .A_ADDR      (run_en[1] ? c1_imem_addr : h_imem_addr),
        .A_DIN       (h_imem_wdata),
        .A_DLY       (1'b1),
        .A_DOUT      (imem1_dout),
        .A_BM        (32'hFFFF_FFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'd0),
        .A_BIST_DIN  (32'd0),
        .A_BIST_BM   (32'd0)
    );

    RM_IHPSG13_1P_256x32_c2_bm_bist imem2 (
        .A_CLK       (clk),
        .A_MEN       (run_en[2] ? c2_imem_ren : (h_sel2 && (h_imem_wr || h_imem_rd))),
        .A_WEN       (run_en[2] ? 1'b0        : (h_sel2 && h_imem_wr)),
        .A_REN       (run_en[2] ? c2_imem_ren : (h_sel2 && h_imem_rd)),
        .A_ADDR      (run_en[2] ? c2_imem_addr : h_imem_addr),
        .A_DIN       (h_imem_wdata),
        .A_DLY       (1'b1),
        .A_DOUT      (imem2_dout),
        .A_BM        (32'hFFFF_FFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'd0),
        .A_BIST_DIN  (32'd0),
        .A_BIST_BM   (32'd0)
    );

    RM_IHPSG13_1P_256x32_c2_bm_bist imem3 (
        .A_CLK       (clk),
        .A_MEN       (run_en[3] ? c3_imem_ren : (h_sel3 && (h_imem_wr || h_imem_rd))),
        .A_WEN       (run_en[3] ? 1'b0        : (h_sel3 && h_imem_wr)),
        .A_REN       (run_en[3] ? c3_imem_ren : (h_sel3 && h_imem_rd)),
        .A_ADDR      (run_en[3] ? c3_imem_addr : h_imem_addr),
        .A_DIN       (h_imem_wdata),
        .A_DLY       (1'b1),
        .A_DOUT      (imem3_dout),
        .A_BM        (32'hFFFF_FFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'd0),
        .A_BIST_DIN  (32'd0),
        .A_BIST_BM   (32'd0)
    );

    RM_IHPSG13_1P_512x32_c2_bm_bist shram (
        .A_CLK       (clk),
        .A_MEN       (shram_men),
        .A_WEN       (shram_wen),
        .A_REN       (shram_ren),
        .A_ADDR      (shram_addr),
        .A_DIN       (shram_din),
        .A_DLY       (1'b1),
        .A_DOUT      (shram_dout),
        .A_BM        (shram_bm),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (9'd0),
        .A_BIST_DIN  (32'd0),
        .A_BIST_BM   (32'd0)
    );

endmodule
