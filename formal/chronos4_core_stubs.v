// SPDX-License-Identifier: Apache-2.0
// Formal stand-ins for the leaf blocks of chronos4_core.
//
// The loop, branch and delay rules must hold whatever the FIFOs and the CRC /
// bit-stuffer contain, so their outputs are unconstrained here. This allows
// every behaviour of the real blocks (and more), so a property that holds with
// these stand-ins also holds with the real blocks. fifo_sync and crc_stuffer
// have their own proofs. Use only with chronos4_core_props.sv.
`default_nettype none

module fifo_sync #(
    parameter WIDTH = 32,
    parameter DEPTH_LOG2 = 2
) (
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  flush,
    input  wire                  push,
    input  wire [WIDTH-1:0]      din,
    input  wire                  pop,
    output wire [WIDTH-1:0]      dout,
    output wire                  empty,
    output wire                  full,
    output wire [DEPTH_LOG2:0]   level
);
    (* anyseq *) wire [WIDTH-1:0]      any_dout;
    (* anyseq *) wire [DEPTH_LOG2:0]   any_level;

    assign dout  = any_dout;
    assign level = any_level;
    // Only the relation between the flags is kept: never full and empty at once.
    assign empty = (any_level == 0);
    assign full  = any_level[DEPTH_LOG2];
endmodule

module crc_stuffer (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] crc_poly,
    input  wire        crc_init_ones,
    input  wire        crc_xor_ones,
    input  wire [11:0] crc_cfg,
    input  wire        crc_wr_en,
    input  wire [31:0] crc_wr_data,
    input  wire        crc_rst,
    input  wire        crc_step,
    input  wire        crc_bit_in,
    input  wire        stuff_rst,
    input  wire        stuff_step,
    input  wire        stuff_bit_in,
    output wire [31:0] crc_reg,
    output wire [31:0] crc_final,
    output wire [3:0]  run_cnt,
    output wire        stuff_hit
);
    (* anyseq *) wire [31:0] any_reg;
    (* anyseq *) wire [31:0] any_final;
    (* anyseq *) wire [3:0]  any_run;
    (* anyseq *) wire        any_hit;
    assign crc_reg   = any_reg;
    assign crc_final = any_final;
    assign run_cnt   = any_run;
    assign stuff_hit = any_hit;
endmodule

`default_nettype wire
