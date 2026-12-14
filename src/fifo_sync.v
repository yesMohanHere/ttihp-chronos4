// SPDX-License-Identifier: Apache-2.0
// Parameterized synchronous circular FIFO (default 4 x 32-bit).
// Supports simultaneous push+pop when neither full nor empty (and when full
// if pop happens simultaneously, count stays DEPTH).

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

    localparam DEPTH = (1 << DEPTH_LOG2);

    reg [WIDTH-1:0]      mem [0:DEPTH-1];
    reg [DEPTH_LOG2-1:0] wr_ptr;
    reg [DEPTH_LOG2-1:0] rd_ptr;
    reg [DEPTH_LOG2:0]   cnt;

    assign empty = (cnt == 0);
    assign full  = (cnt == DEPTH);
    assign level = cnt;
    assign dout  = mem[rd_ptr];

    wire do_pop  = pop  && !empty;
    wire do_push = push && (!full || do_pop);

    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr <= {DEPTH_LOG2{1'b0}};
            rd_ptr <= {DEPTH_LOG2{1'b0}};
            cnt    <= {(DEPTH_LOG2+1){1'b0}};
            for (i = 0; i < DEPTH; i = i + 1) begin
                mem[i] <= {WIDTH{1'b0}};
            end
        end else if (flush) begin
            wr_ptr <= {DEPTH_LOG2{1'b0}};
            rd_ptr <= {DEPTH_LOG2{1'b0}};
            cnt    <= {(DEPTH_LOG2+1){1'b0}};
        end else begin
            if (do_push) begin
                mem[wr_ptr] <= din;
                wr_ptr      <= wr_ptr + {{(DEPTH_LOG2-1){1'b0}}, 1'b1};
            end
            if (do_pop) begin
                rd_ptr      <= rd_ptr + {{(DEPTH_LOG2-1){1'b0}}, 1'b1};
            end
            case ({do_push, do_pop})
                2'b10:   cnt <= cnt + {{DEPTH_LOG2{1'b0}}, 1'b1};
                2'b01:   cnt <= cnt - {{DEPTH_LOG2{1'b0}}, 1'b1};
                default: cnt <= cnt;
            endcase
        end
    end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);

    // Core safety invariants (checked after initial reset edge)
    always @(posedge clk) begin
        if (f_past_valid) begin
            assert(cnt <= DEPTH);
            assert(empty == (cnt == 0));
            assert(full == (cnt == DEPTH));
            assert((wr_ptr - rd_ptr) == cnt[DEPTH_LOG2-1:0]);
        end
    end

    // Track an arbitrary word through the FIFO (2-port scoreboard proof)
    (* anyconst *) reg [WIDTH-1:0]      f_const_data;
    (* anyconst *) reg [DEPTH_LOG2-1:0] f_const_addr;
    reg f_tracked;
    wire [DEPTH_LOG2-1:0] f_dist = f_const_addr - rd_ptr;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            f_tracked <= 1'b0;
        end else begin
            if (do_push && (wr_ptr == f_const_addr)) begin
                f_tracked <= (din == f_const_data);
            end else if (do_pop && (rd_ptr == f_const_addr)) begin
                f_tracked <= 1'b0;
            end
        end
    end
    always @(posedge clk) begin
        if (f_past_valid && f_tracked) begin
            assert(mem[f_const_addr] == f_const_data);
            assert({1'b0, f_dist} < cnt);
            if (rd_ptr == f_const_addr) begin
                assert(dout == f_const_data);
            end
        end
    end

    // Cover full, empty, simultaneous push+pop
    always @(posedge clk) begin
        if (rst_n) begin
            cover(full);
            cover(full && push && pop);
            cover(f_tracked && do_pop && (rd_ptr == f_const_addr));
        end
    end
`endif

endmodule
