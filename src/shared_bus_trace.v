// SPDX-License-Identifier: Apache-2.0
// Shared 2 KB SRAM Arbiter, Cross-Core FIFO Mailboxes, Global Control/Events,
// and 512-Sample x 32-bit Hardware Triggered Logic Analyzer Trace Engine.
//
// Arbitration priority:
//   0 (Highest): Hardware Trace Capture Engine (1-cycle write to Shared SRAM)
//   1          : Host SPI Bus Master
//   2..5       : Cores 0..3 (Rotating Round-Robin for starvation-free fairness!)
//
// Mailboxes (a core writes GADDR_TX_FIFOn, the TX FIFO of core n):
//   - A core that writes to a full mailbox stalls until there is room. No word is lost. The
//     stalled write is not a bus request, so the receiver can still use the bus and drain the
//     mailbox. A host reset of the stalled core recovers it.
//   - These cases stall forever and are firmware errors: two cores that each write to the other's
//     full mailbox, a core that writes to its own full mailbox, and a receiver that is halted or
//     never reads.
//   - The host is never stalled: a host write to a full mailbox is dropped. The host has to check
//     the level in GADDR_FIFO_STAT first.

`default_nettype none

`include "chronos4_defs.vh"

module shared_bus_trace (
    input  wire        clk,
    input  wire        rst_n,

    // Host SPI Shared Bus Master Port
    input  wire        host_req,
    input  wire        host_we,
    input  wire [9:0]  host_addr,
    input  wire [31:0] host_wdata,
    input  wire [3:0]  host_wmask,
    output wire        host_gnt,
    output reg         host_rvalid,
    output wire [31:0] host_rdata,

    // Host Atomic Run/Reset Control (from HCMD_RUN_CTRL)
    input  wire        host_run_wr,
    input  wire [7:0]  host_run_val,

    // Core 0..3 Shared Bus Master Ports
    input  wire [3:0]  c_req,
    input  wire [3:0]  c_we,
    input  wire [39:0] c_addr_flat,
    input  wire [127:0] c_wdata_flat,
    input  wire [15:0] c_wmask_flat,
    output wire [3:0]  c_gnt,
    output reg  [3:0]  c_rvalid,
    output wire [31:0] c_rdata,

    // External FIFO Mailboxes to/from Cores 0..3
    output wire [3:0]  core_tx_push,
    output wire [31:0] core_tx_wdata,
    output wire [3:0]  core_rx_pop,
    input  wire [31:0] core0_rx_rdata,
    input  wire [31:0] core1_rx_rdata,
    input  wire [31:0] core2_rx_rdata,
    input  wire [31:0] core3_rx_rdata,
    input  wire [31:0] fifo_status_all,

    // Global Control, Events, Synchronizers
    output reg  [3:0]  run_en,
    output reg  [3:0]  core_soft_rst,
    output reg  [15:0] sync_en,
    output reg  [7:0]  global_ev,
    input  wire [7:0]  ev_set_or,
    input  wire [7:0]  ev_clr_or,
    input  wire [3:0]  halted_vec,

    // Trace Capture Inputs (Pins + Core Triggers)
    input  wire [7:0]  trace_ui,
    input  wire [7:0]  trace_uio_in,
    input  wire [7:0]  trace_uo,
    input  wire        trace_trig_in,
    input  wire [7:0]  trace_trig_tag_in,
    input  wire        trace_any_edge,

    // Status word for Host Quick Status (HCMD_STATUS)
    output wire [31:0] global_status_word,

    // Interface to Shared 512x32 IHP SRAM Macro (instantiated in top level)
    output wire        shram_men,
    output wire        shram_wen,
    output wire        shram_ren,
    output wire [8:0]  shram_addr,
    output wire [31:0] shram_din,
    output wire [31:0] shram_bm,
    input  wire [31:0] shram_dout
);

    // GADDR_TX_FIFO0..3 without the two bits that select the core
    localparam [7:0] MBOX_PAGE = 8'h80;

    // ========================================================================
    // Global Cycle Counter & Hardware Trace Engine State
    // ========================================================================
    reg [31:0] cycle_cnt;

    reg        trace_arm;
    reg        trace_active;
    reg        trace_done;
    reg        trace_edge_only;
    reg [8:0]  trace_wr_ptr;
    reg [8:0]  trace_base_addr;
    reg [7:0]  trace_tag;

    wire trace_capture_now = trace_active && (!trace_edge_only || trace_any_edge);
    wire [31:0] trace_sample_word = {
        (trace_trig_in ? trace_trig_tag_in : global_ev),
        trace_uo,
        trace_uio_in,
        trace_ui
    };

    // ========================================================================
    // Bus Arbiter: Trace > Host > Round-Robin Cores 0..3
    // ========================================================================
    reg [1:0] rr_ptr;

    // A write to a full mailbox does not take part in arbitration (see the header). This uses the
    // registered full flags only. Looking at a pop in the same cycle would close a combinational
    // loop: grant -> ex_fire -> pop -> grant.
    wire [3:0] mbox_full = {fifo_status_all[31], fifo_status_all[23],
                            fifo_status_all[15], fifo_status_all[7]};
    wire [3:0] c_elig;
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_elig
            wire [9:0] addr    = c_addr_flat[10*g +: 10];
            wire       to_mbox = c_we[g] && (addr[9:2] == MBOX_PAGE);
            assign c_elig[g]   = c_req[g] && !(to_mbox && mbox_full[addr[1:0]]);
        end
    endgenerate

    wire [3:0] c_req_rot = (rr_ptr == 2'd0) ? c_elig :
                           (rr_ptr == 2'd1) ? {c_elig[0], c_elig[3:1]} :
                           (rr_ptr == 2'd2) ? {c_elig[1:0], c_elig[3:2]} :
                                              {c_elig[2:0], c_elig[3]};
    wire _unused_rot = c_req_rot[3];

    reg [1:0] rr_pick_off;
    reg       any_core_req;
    always @(*) begin
        any_core_req = |c_elig;
        if (c_req_rot[0])      rr_pick_off = 2'd0;
        else if (c_req_rot[1]) rr_pick_off = 2'd1;
        else if (c_req_rot[2]) rr_pick_off = 2'd2;
        else                   rr_pick_off = 2'd3;
    end

    wire [1:0] win_core = rr_ptr + rr_pick_off;

    wire trace_gnt = trace_capture_now;
    assign host_gnt = !trace_gnt && host_req;
    wire core_bus_gnt = !trace_gnt && !host_req && any_core_req;

    assign c_gnt[0] = core_bus_gnt && (win_core == 2'd0);
    assign c_gnt[1] = core_bus_gnt && (win_core == 2'd1);
    assign c_gnt[2] = core_bus_gnt && (win_core == 2'd2);
    assign c_gnt[3] = core_bus_gnt && (win_core == 2'd3);

    // Unpack winning core's request
    wire [9:0]  c_addr_sel  = (win_core == 2'd0) ? c_addr_flat[9:0]   :
                              (win_core == 2'd1) ? c_addr_flat[19:10] :
                              (win_core == 2'd2) ? c_addr_flat[29:20] :
                                                   c_addr_flat[39:30];
    wire [31:0] c_wdata_sel = (win_core == 2'd0) ? c_wdata_flat[31:0]   :
                              (win_core == 2'd1) ? c_wdata_flat[63:32]  :
                              (win_core == 2'd2) ? c_wdata_flat[95:64]  :
                                                   c_wdata_flat[127:96];
    wire [3:0]  c_wmask_sel = (win_core == 2'd0) ? c_wmask_flat[3:0]   :
                              (win_core == 2'd1) ? c_wmask_flat[7:4]   :
                              (win_core == 2'd2) ? c_wmask_flat[11:8]  :
                                                   c_wmask_flat[15:12];
    wire        c_we_sel    = c_we[win_core];

    // Selected bus transaction
    wire        sel_valid = trace_gnt || host_gnt || core_bus_gnt;
    wire        sel_we    = trace_gnt ? 1'b1 : (host_gnt ? host_we : c_we_sel);
    wire [9:0]  sel_addr  = trace_gnt ? {1'b0, (trace_base_addr + trace_wr_ptr)} :
                                        (host_gnt ? host_addr : c_addr_sel);
    wire [31:0] sel_wdata = trace_gnt ? trace_sample_word :
                                        (host_gnt ? host_wdata : c_wdata_sel);
    wire [3:0]  sel_wmask = trace_gnt ? 4'b1111 :
                                        (host_gnt ? host_wmask : c_wmask_sel);

    wire sel_is_sram = sel_valid && !sel_addr[9];
    wire sel_is_mmio = sel_valid &&  sel_addr[9];

    // Drive 512x32 Shared SRAM
    assign shram_men  = sel_is_sram;
    assign shram_wen  = sel_is_sram && sel_we;
    assign shram_ren  = sel_is_sram && !sel_we;
    assign shram_addr = sel_addr[8:0];
    assign shram_din  = sel_wdata;
    assign shram_bm   = {
        {8{sel_wmask[3]}}, {8{sel_wmask[2]}}, {8{sel_wmask[1]}}, {8{sel_wmask[0]}}
    };

    // Cross-core FIFO mailbox strobes (single cycle on MMIO access)
    assign core_tx_wdata = sel_wdata;
    assign core_tx_push[0] = sel_is_mmio && sel_we && (sel_addr == `GADDR_TX_FIFO0);
    assign core_tx_push[1] = sel_is_mmio && sel_we && (sel_addr == `GADDR_TX_FIFO1);
    assign core_tx_push[2] = sel_is_mmio && sel_we && (sel_addr == `GADDR_TX_FIFO2);
    assign core_tx_push[3] = sel_is_mmio && sel_we && (sel_addr == `GADDR_TX_FIFO3);

    assign core_rx_pop[0]  = sel_is_mmio && !sel_we && (sel_addr == `GADDR_RX_FIFO0);
    assign core_rx_pop[1]  = sel_is_mmio && !sel_we && (sel_addr == `GADDR_RX_FIFO1);
    assign core_rx_pop[2]  = sel_is_mmio && !sel_we && (sel_addr == `GADDR_RX_FIFO2);
    assign core_rx_pop[3]  = sel_is_mmio && !sel_we && (sel_addr == `GADDR_RX_FIFO3);

    // MMIO Read Mux (registered on grant so ALL reads return uniformly on T+1!)
    reg [31:0] mmio_rdata_comb;
    wire [31:0] trace_ctrl_word = {
        trace_tag, 2'b00, trace_base_addr, trace_wr_ptr,
        trace_edge_only, trace_done, trace_active, trace_arm
    };

    always @(*) begin
        case (sel_addr)
            `GADDR_RX_FIFO0:  mmio_rdata_comb = core0_rx_rdata;
            `GADDR_RX_FIFO1:  mmio_rdata_comb = core1_rx_rdata;
            `GADDR_RX_FIFO2:  mmio_rdata_comb = core2_rx_rdata;
            `GADDR_RX_FIFO3:  mmio_rdata_comb = core3_rx_rdata;
            `GADDR_FIFO_STAT: mmio_rdata_comb = fifo_status_all;
            `GADDR_EVENTS:    mmio_rdata_comb = {24'd0, global_ev};
            `GADDR_CTRL:      mmio_rdata_comb = {24'd0, halted_vec, run_en};
            `GADDR_SYNC_EN:   mmio_rdata_comb = {16'd0, sync_en};
            `GADDR_TRACE:     mmio_rdata_comb = trace_ctrl_word;
            `GADDR_CYCLE_CNT: mmio_rdata_comb = cycle_cnt;
            default:          mmio_rdata_comb = 32'h0;
        endcase
    end

    reg        last_rd_was_sram;
    reg [31:0] mmio_rdata_q;

    wire [31:0] bus_rdata_mux = last_rd_was_sram ? shram_dout : mmio_rdata_q;
    assign host_rdata = bus_rdata_mux;
    assign c_rdata    = bus_rdata_mux;

    assign global_status_word = {
        cycle_cnt[7:0],
        {5'd0, trace_done, trace_active, trace_arm},
        global_ev,
        halted_vec,
        run_en
    };

    // ========================================================================
    // Sequential State Update
    // ========================================================================
    always @(posedge clk) begin
        if (!rst_n) begin
            cycle_cnt        <= 32'd0;
            rr_ptr           <= 2'd0;
            host_rvalid      <= 1'b0;
            c_rvalid         <= 4'b0000;
            last_rd_was_sram <= 1'b0;
            mmio_rdata_q     <= 32'd0;
            run_en           <= 4'b0000;
            core_soft_rst    <= 4'b0000;
            sync_en          <= 16'hFFFF;
            global_ev        <= 8'h00;

            trace_arm        <= 1'b0;
            trace_active     <= 1'b0;
            trace_done       <= 1'b0;
            trace_edge_only  <= 1'b0;
            trace_wr_ptr     <= 9'd0;
            trace_base_addr  <= 9'd0;
            trace_tag        <= 8'd0;
        end else begin
            cycle_cnt     <= cycle_cnt + 32'd1;
            core_soft_rst <= 4'b0000; // 1-cycle pulse

            // Advance round-robin pointer when a core wins
            if (core_bus_gnt) begin
                rr_ptr <= win_core + 2'd1;
            end

            // Read response pipeline (uniform 1-cycle latency for SRAM & MMIO)
            host_rvalid      <= host_gnt && !host_we;
            c_rvalid         <= core_bus_gnt && !c_we_sel ? c_gnt : 4'b0000;
            last_rd_was_sram <= sel_is_sram && !sel_we;
            if (sel_is_mmio && !sel_we) begin
                mmio_rdata_q <= mmio_rdata_comb;
            end

            // Global Events update (core pulses + MMIO write)
            global_ev <= (global_ev | ev_set_or) & ~ev_clr_or;

            // Trace Engine Trigger & Capture State Machine
            if (trace_trig_in && (trace_arm || !trace_active)) begin
                // A core executing TRIG_TRACE immediately starts capturing
                // (or captures if armed)
                if (trace_arm) begin
                    trace_arm    <= 1'b0;
                    trace_active <= 1'b1;
                    trace_done   <= 1'b0;
                    trace_wr_ptr <= 9'd0;
                    trace_tag    <= trace_trig_tag_in;
                end
            end else if (trace_capture_now) begin
                if ((trace_base_addr + trace_wr_ptr) == 9'd511) begin
                    trace_active <= 1'b0;
                    trace_done   <= 1'b1;
                end else begin
                    trace_wr_ptr <= trace_wr_ptr + 9'd1;
                end
            end

            // MMIO Writes
            if (sel_is_mmio && sel_we) begin
                case (sel_addr)
                    `GADDR_EVENTS:  global_ev <= sel_wdata[7:0];
                    `GADDR_CTRL: begin
                        run_en        <= sel_wdata[3:0];
                        core_soft_rst <= sel_wdata[7:4];
                    end
                    `GADDR_SYNC_EN: sync_en <= sel_wdata[15:0];
                    `GADDR_TRACE: begin
                        trace_arm       <= sel_wdata[0];
                        trace_active    <= sel_wdata[1];
                        trace_done      <= sel_wdata[2];
                        trace_edge_only <= sel_wdata[3];
                        trace_wr_ptr    <= sel_wdata[12:4];
                        trace_base_addr <= sel_wdata[21:13];
                        trace_tag       <= sel_wdata[31:24];
                    end
                    default: ;
                endcase
            end

            // Host Atomic Run/Reset Command (HCMD_RUN_CTRL)
            if (host_run_wr) begin
                run_en        <= host_run_val[3:0];
                core_soft_rst <= host_run_val[7:4];
            end
        end
    end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);

    // 1. Mutual Exclusion: At most ONE master (Trace, Host, or one Core) is granted per cycle!
    wire [5:0] f_grants = {trace_gnt, host_gnt, c_gnt};
    always @(*) begin
        assert((f_grants & (f_grants - 6'd1)) == 6'd0); // One-hot or zero!
    end

    // 2. Grant implies Request: No spurious grants!
    always @(*) begin
        if (host_gnt) assert(host_req);
        if (c_gnt[0]) assert(c_req[0]);
        if (c_gnt[1]) assert(c_req[1]);
        if (c_gnt[2]) assert(c_req[2]);
        if (c_gnt[3]) assert(c_req[3]);
    end

    // 3. Work-conserving: If any master has an eligible request, SOME master must be granted!
    //    Only a core that writes to a full mailbox is not eligible. This is written out from the
    //    addresses, independently of c_elig.
    reg [3:0] f_elig;
    integer f_i;
    always @(*) begin
        for (f_i = 0; f_i < 4; f_i = f_i + 1) begin
            f_elig[f_i] = c_req[f_i];
            if (c_we[f_i]) begin
                case (c_addr_flat[10*f_i +: 10])
                    `GADDR_TX_FIFO0: if (fifo_status_all[7])  f_elig[f_i] = 1'b0;
                    `GADDR_TX_FIFO1: if (fifo_status_all[15]) f_elig[f_i] = 1'b0;
                    `GADDR_TX_FIFO2: if (fifo_status_all[23]) f_elig[f_i] = 1'b0;
                    `GADDR_TX_FIFO3: if (fifo_status_all[31]) f_elig[f_i] = 1'b0;
                    default: ;
                endcase
            end
        end
        if (trace_capture_now || host_req || (|f_elig)) begin
            assert(|f_grants);
        end
    end

    // 4. SRAM never asserts WEN and REN simultaneously
    always @(*) begin
        assert(!(shram_wen && shram_ren));
    end

    // 5. A core never pushes into a full mailbox (the host may; its word is dropped)
    always @(*) begin
        if (|c_gnt) begin
            if (core_tx_push[0]) assert(!fifo_status_all[7]);
            if (core_tx_push[1]) assert(!fifo_status_all[15]);
            if (core_tx_push[2]) assert(!fifo_status_all[23]);
            if (core_tx_push[3]) assert(!fifo_status_all[31]);
        end
    end
`endif

endmodule
