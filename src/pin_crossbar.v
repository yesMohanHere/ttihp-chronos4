// SPDX-License-Identifier: Apache-2.0
// Programmable Pin Crossbar, Per-Pin 2-FF Synchronizers, and Edge Detectors.
//
// Input latency: a pin is seen by the cores 2 clock edges after it changed, or 1 edge with its
// sync_en bit cleared. The cores never see a raw pin, which keeps the pad delay out of their
// timing paths. With the bypass there is no metastability protection, so use it only for inputs
// that are synchronous to clk, such as the data line of a bus clocked by this chip.
//
// Virtual Input Bus VIN[15:0]:
//   VIN[7:0]   = uio_in[7:0]
//   VIN[12:8]  = ui_in[7:3]
//   VIN[15:13] = ui_in[2:0]
//
// Virtual Output Bus VOUT[14:0]:
//   VOUT[7:0]  = uio_out[7:0]
//   VOUT[14:8] = uo_out[7:1]
//
// Virtual Output Enable Bus VOE[7:0]:
//   VOE[7:0]   = uio_oe[7:0]  (guaranteed 0 on reset)

`default_nettype none

module pin_crossbar (
    input  wire        clk,
    input  wire        rst_n,

    // Raw chip input pins
    input  wire [7:0]  ui_in,
    input  wire [7:0]  uio_in,

    // Per-pin synchronizer select (default all 1s): 1 = 2 flops, 0 = 1 flop
    input  wire [15:0] sync_en,

    // Core 0..3 output & OE proposals + ownership masks
    input  wire [14:0] c0_out,
    input  wire [14:0] c0_out_mask,
    input  wire [7:0]  c0_oe,
    input  wire [7:0]  c0_oe_mask,

    input  wire [14:0] c1_out,
    input  wire [14:0] c1_out_mask,
    input  wire [7:0]  c1_oe,
    input  wire [7:0]  c1_oe_mask,

    input  wire [14:0] c2_out,
    input  wire [14:0] c2_out_mask,
    input  wire [7:0]  c2_oe,
    input  wire [7:0]  c2_oe_mask,

    input  wire [14:0] c3_out,
    input  wire [14:0] c3_out_mask,
    input  wire [7:0]  c3_oe,
    input  wire [7:0]  c3_oe_mask,

    // Synchronized/selected virtual inputs and edge pulses
    output wire [15:0] vin,
    output wire [15:0] vin_rise,
    output wire [15:0] vin_fall,

    // Combined virtual outputs to chip pads
    output wire [14:0] vout,
    output wire [7:0]  voe
);

    wire [15:0] raw_in = {ui_in[2:0], ui_in[7:3], uio_in[7:0]};

    reg [15:0] sync_ff1;
    reg [15:0] sync_ff2;
    reg [15:0] vin_prev;

    // Selected input: second synchronizer flop, or the first one for lower latency
    assign vin = (sync_en & sync_ff2) | (~sync_en & sync_ff1);

    always @(posedge clk) begin
        if (!rst_n) begin
            sync_ff1 <= 16'h0000;
            sync_ff2 <= 16'h0000;
            vin_prev <= 16'h0000;
        end else begin
            sync_ff1 <= raw_in;
            sync_ff2 <= sync_ff1;
            vin_prev <= vin;
        end
    end

    assign vin_rise =  vin & ~vin_prev;
    assign vin_fall = ~vin &  vin_prev;

    // OR-masked output crossbar (safe: unmasked cores contribute 0)
    assign vout = (c0_out & c0_out_mask) |
                  (c1_out & c1_out_mask) |
                  (c2_out & c2_out_mask) |
                  (c3_out & c3_out_mask);

    assign voe  = (c0_oe  & c0_oe_mask)  |
                  (c1_oe  & c1_oe_mask)  |
                  (c2_oe  & c2_oe_mask)  |
                  (c3_oe  & c3_oe_mask);

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);

    // Formal isolation proofs:
    // 1. Rising and falling edge pulses are mutually exclusive on every pin.
    always @(*) begin
        assert((vin_rise & vin_fall) == 16'h0000);
    end

    // 2. If no core has mask bit p set, vout[p] and voe[p] MUST be 0 regardless of core proposals.
    integer p;
    always @(*) begin
        for (p = 0; p < 15; p = p + 1) begin
            if (!c0_out_mask[p] && !c1_out_mask[p] && !c2_out_mask[p] && !c3_out_mask[p]) begin
                assert(vout[p] == 1'b0);
            end
        end
        for (p = 0; p < 8; p = p + 1) begin
            if (!c0_oe_mask[p] && !c1_oe_mask[p] && !c2_oe_mask[p] && !c3_oe_mask[p]) begin
                assert(voe[p] == 1'b0);
            end
        end
    end

    // 3. If only core 0 owns pin p, core 1..3 proposals can never alter vout[p].
    always @(*) begin
        for (p = 0; p < 15; p = p + 1) begin
            if (c0_out_mask[p] && !c1_out_mask[p] && !c2_out_mask[p] && !c3_out_mask[p]) begin
                assert(vout[p] == c0_out[p]);
            end
        end
    end
`endif

endmodule
