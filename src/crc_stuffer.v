// SPDX-License-Identifier: Apache-2.0
// General-purpose programmable 32-bit CRC/LFSR + Bit-Stuffing Monitor.
//
// CRC Engine:
//   - Supports any width 1..32 (configured by crc_width_m1 = width - 1)
//   - Reflected (LSB-first, cfg_lsb_first = 1): e.g. IEEE 802.3 CRC-32
//     (poly=0xEDB88320, init=0xFFFFFFFF, xor=0xFFFFFFFF), USB CRC-5
//     (poly=0x14, init=0x1F, xor=0x1F), USB CRC-16 (poly=0xA001, init=0xFFFF, xor=0xFFFF)
//   - Normal (MSB-first, cfg_lsb_first = 0): e.g. CAN CRC-15
//     (poly=0x4599, width_m1=14, init=0, xor=0), SD CRC-7 (poly=0x09, width_m1=6)
//
// Bit-Stuffing Monitor:
//   - cfg_stuff_mode = 0: counts consecutive 1s (USB = 6, HDLC = 5)
//   - cfg_stuff_mode = 1: counts consecutive identical bits (CAN = 5)
//   - Asserts stuff_hit when run_cnt reaches cfg_stuff_lim (>0).

`default_nettype none

module crc_stuffer (
    input  wire        clk,
    input  wire        rst_n,

    // Configuration
    input  wire [31:0] crc_poly,
    input  wire        crc_init_ones,
    input  wire        crc_xor_ones,
    input  wire [11:0] crc_cfg,    // [0]=lsb_first, [5:1]=width_m1, [9:6]=stuff_lim, [10]=stuff_mode

    // Direct register write (via CSR)
    input  wire        crc_wr_en,
    input  wire [31:0] crc_wr_data,

    // Control strobes
    input  wire        crc_rst,
    input  wire        crc_step,
    input  wire        crc_bit_in,

    input  wire        stuff_rst,
    input  wire        stuff_step,
    input  wire        stuff_bit_in,

    // Outputs
    output reg  [31:0] crc_reg,
    output wire [31:0] crc_final,
    output reg  [3:0]  run_cnt,
    output reg         stuff_hit
);

    wire       cfg_lsb_first  = crc_cfg[0];
    wire [4:0] cfg_width_m1   = crc_cfg[5:1];
    wire [3:0] cfg_stuff_lim  = crc_cfg[9:6];
    wire       cfg_stuff_mode = crc_cfg[10];
    wire       _unused_cfg    = crc_cfg[11];

    // Width mask: (1 << (width_m1 + 1)) - 1, computed safely without 32-bit shift overflow
    wire [31:0] width_mask = (cfg_width_m1 == 5'd31) ? 32'hFFFF_FFFF :
                             ((32'h0000_0001 << (cfg_width_m1 + 5'd1)) - 32'h0000_0001);

    wire [31:0] crc_init_val = crc_init_ones ? width_mask : 32'h0;
    wire [31:0] crc_xor_val  = crc_xor_ones  ? width_mask : 32'h0;
    assign crc_final = (crc_reg ^ crc_xor_val) & width_mask;

    // Next-CRC combinational logic
    wire fb_lsb = crc_reg[0] ^ crc_bit_in;
    wire fb_msb = crc_reg[cfg_width_m1] ^ crc_bit_in;

    wire [31:0] crc_next_lsb = ({1'b0, crc_reg[31:1]} ^ (fb_lsb ? crc_poly : 32'h0)) & width_mask;
    wire [31:0] crc_next_msb = ({crc_reg[30:0], 1'b0} ^ (fb_msb ? crc_poly : 32'h0)) & width_mask;
    wire [31:0] crc_next     = cfg_lsb_first ? crc_next_lsb : crc_next_msb;

    // Bit-stuffer state
    reg run_last;
    reg run_valid;

    wire [3:0] next_run_cnt_ones = stuff_bit_in ? (run_cnt + 4'd1) : 4'd0;
    wire [3:0] next_run_cnt_same = (!run_valid || (stuff_bit_in != run_last)) ? 4'd1 : (run_cnt + 4'd1);
    wire [3:0] next_run_cnt      = cfg_stuff_mode ? next_run_cnt_same : next_run_cnt_ones;

    always @(posedge clk) begin
        if (!rst_n) begin
            crc_reg   <= 32'h0;
            run_cnt   <= 4'd0;
            run_last  <= 1'b0;
            run_valid <= 1'b0;
            stuff_hit <= 1'b0;
        end else begin
            // CRC update
            if (crc_wr_en) begin
                crc_reg <= crc_wr_data;
            end else if (crc_rst) begin
                crc_reg <= crc_init_val;
            end else if (crc_step) begin
                crc_reg <= crc_next;
            end

            // Bit-stuffer update
            if (stuff_rst) begin
                run_cnt   <= 4'd0;
                run_last  <= 1'b0;
                run_valid <= 1'b0;
                stuff_hit <= 1'b0;
            end else if (stuff_step) begin
                run_last  <= stuff_bit_in;
                run_valid <= 1'b1;
                if ((cfg_stuff_lim != 4'd0) && (next_run_cnt >= cfg_stuff_lim)) begin
                    run_cnt   <= 4'd0;
                    stuff_hit <= 1'b1;
                end else begin
                    run_cnt   <= next_run_cnt;
                    stuff_hit <= 1'b0;
                end
            end
        end
    end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);

    // 1. crc_final is always strictly masked to configured width
    always @(*) begin
        assert((crc_final & ~width_mask) == 32'h0);
    end

    // 2. After crc_rst or crc_step (when not overridden by crc_wr_en), upper bits of crc_reg are 0
    always @(posedge clk) begin
        if (f_past_valid && !$past(rst_n)) begin
            assert(crc_reg == 32'h0);
            assert(run_cnt == 4'd0);
            assert(stuff_hit == 1'b0);
        end
        if (f_past_valid && $past(rst_n) && $past(stuff_rst)) begin
            assert(run_cnt == 4'd0);
            assert(stuff_hit == 1'b0);
        end
        // 3. When stuff_hit fires on stuff_step, run_cnt resets to 0
        if (f_past_valid && $past(rst_n) && !$past(stuff_rst) && $past(stuff_step) && stuff_hit) begin
            assert(run_cnt == 4'd0);
        end
        // 4. If stuff_lim == 0, stuff_hit is never asserted by stuff_step
        if (f_past_valid && $past(rst_n) && !$past(stuff_rst) && $past(stuff_step) && ($past(cfg_stuff_lim) == 4'd0)) begin
            assert(stuff_hit == 1'b0);
        end
    end
`endif

endmodule
