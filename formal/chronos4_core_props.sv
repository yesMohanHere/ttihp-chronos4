// SPDX-License-Identifier: Apache-2.0
// Loop, branch and delay properties of chronos4_core.
//
// How it works. A small reference model ("s_*" registers) executes the ISA
// rules for control flow. Each time the core executes an instruction, the model
// computes which PC must execute next and how many cycles later. Nothing in the
// model looks at the core's loop registers or fetch address, so the main
// properties do not depend on how the core implements loops.
//
// Loop rules used by the model:
//   - The count changes only when the loop-end instruction executes and does not
//     take a branch. If iterations remain, control returns to the loop start.
//   - A taken branch, also one at the loop end, goes to its target and leaves
//     the count alone. A branch out of a loop leaves the loop armed.
//   - DELAY never changes an iteration count.
//   - A count of 0 or 1 runs the body once. Counts are 14 bits.
//   - A new LOOP replaces the old one. LOOP and LOOP_CANCEL are never treated as
//     the loop end.
//   - Loops are zero-overhead: the next instruction starts DELAY+1 cycles after
//     a non-branch or not-taken branch, 2 cycles after a taken branch.
//
// The internal signals this file depends on are the (* hierconn *) wires below
// (and, for the helper invariants only, those in chronos4_core_inv.svh). They
// connect by name when `flatten` runs. A name that does not exist leaves an
// undriven wire, which would make properties fail for the wrong reason, so the
// .sby files run `check -assert` after `flatten` to turn that into an error.
//
// Defines, set per task in the .sby files:
//   P_FLOW P_BASIC P_COUNT P_COVER  select properties
//   NO_<x>        exclude the trigger of situation <x> (see "Situations" below)
//   PROGRAM_ROM   fixed 16-word program instead of arbitrary fetched words
//   SIMPLE_RUN    one reset, then run; no stop and no host CSR writes
//   INV_PIPE INV_LOOP  helper invariants for induction
`default_nettype none
`include "chronos4_defs.vh"

module chronos4_core_props (
    input wire clk
);
    // ------------------------------------------------------------------------
    // Environment: every input is free unless an assumption below limits it
    // ------------------------------------------------------------------------
    (* anyseq *) wire        rst_n;
    (* anyseq *) wire        run_en;
    (* anyseq *) wire        core_soft_rst;
    (* anyseq *) wire        hcsr_wr;
    (* anyseq *) wire [3:0]  hcsr_addr;
    (* anyseq *) wire [31:0] hcsr_wdata;
    (* anyseq *) wire        ext_tx_push, ext_rx_pop;
    (* anyseq *) wire [31:0] ext_tx_wdata;
    (* anyseq *) wire [15:0] vin, vin_rise, vin_fall;
    (* anyseq *) wire [7:0]  global_ev_in;
    (* anyseq *) wire        bus_gnt, bus_rvalid;
    (* anyseq *) wire [31:0] bus_rdata;

    wire        halted_self, imem_ren;
    wire [7:0]  imem_addr, fifo_status, ev_set_pulse;
    wire [31:0] hcsr_rdata;
    reg  [31:0] imem_rdata;

    chronos4_core u_core (
        .clk(clk), .rst_n(rst_n), .run_en(run_en), .core_soft_rst(core_soft_rst),
        .halted_self(halted_self),
        .imem_ren(imem_ren), .imem_addr(imem_addr), .imem_rdata(imem_rdata),
        .hcsr_wr(hcsr_wr), .hcsr_addr(hcsr_addr), .hcsr_wdata(hcsr_wdata),
        .hcsr_rdata(hcsr_rdata),
        .ext_tx_push(ext_tx_push), .ext_tx_wdata(ext_tx_wdata),
        .ext_rx_pop(ext_rx_pop), .ext_rx_rdata(), .fifo_status(fifo_status),
        .vin(vin), .vin_rise(vin_rise), .vin_fall(vin_fall),
        .core_out(), .core_out_mask(), .core_oe(), .core_oe_mask(),
        .global_ev_in(global_ev_in), .ev_set_pulse(ev_set_pulse), .ev_clr_pulse(),
        .trace_trig_pulse(), .trace_trig_tag(),
        .bus_req(), .bus_we(), .bus_addr(), .bus_wdata(), .bus_wmask(),
        .bus_gnt(bus_gnt), .bus_rvalid(bus_rvalid), .bus_rdata(bus_rdata)
    );

    // ------------------------------------------------------------------------
    // Probes: the complete list of internal signals these properties depend on
    // ------------------------------------------------------------------------
    (* hierconn *) wire        \u_core.ex_fire ;    // an instruction executes this cycle
    (* hierconn *) wire        \u_core.ir_valid ;   // EX holds an instruction
    (* hierconn *) wire [7:0]  \u_core.ex_pc ;      // its address
    (* hierconn *) wire [31:0] \u_core.ir_reg ;     // its encoding
    (* hierconn *) wire [31:0] \u_core.regs[0] ;    // R0..R3: loop counts, DJNZ, ADD_DELAY
    (* hierconn *) wire [31:0] \u_core.regs[1] ;
    (* hierconn *) wire [31:0] \u_core.regs[2] ;
    (* hierconn *) wire [31:0] \u_core.regs[3] ;
    (* hierconn *) wire        \u_core.flag_z ;     // branch conditions
    (* hierconn *) wire        \u_core.flag_c ;
    (* hierconn *) wire        \u_core.flag_tmo ;
    (* hierconn *) wire        \u_core.stuff_hit ;
    (* hierconn *) wire [28:0] \u_core.csr_pin_cfg ; // only IN_BASE, for JPIN0/JPIN1

    wire        fire = \u_core.ex_fire ;
    wire        irv  = \u_core.ir_valid ;
    wire [7:0]  pc   = \u_core.ex_pc ;
    wire [31:0] ir   = \u_core.ir_reg ;
`ifdef P_COUNT
    (* hierconn *) wire [13:0] \u_core.loop_cnt ;   // only for the count-register property
    wire [13:0] cnt_q = \u_core.loop_cnt ;
`endif

    wire rst = !rst_n || core_soft_rst;
    reg  past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume(!rst_n);

    // ------------------------------------------------------------------------
    // Instruction memory: synchronous read, output held while not read.
    // While the core is stopped the host may use the same port.
    // ------------------------------------------------------------------------
`ifdef PROGRAM_ROM
    // A fixed symbolic program in words 0..15, HALT elsewhere. Used where a
    // counterexample should read as a program that can be replayed.
    (* anyconst *) reg [511:0] rom;
    wire [31:0] mem_q = (imem_addr[7:4] == 4'd0) ? rom[{imem_addr[3:0], 5'd0} +: 32]
                                                 : 32'h0100_0000;
`else
    // Every fetch returns an arbitrary word, except that one arbitrary address
    // always returns the same arbitrary word. This covers every program (and
    // self-modifying ones) at all 256 addresses without storing 8 Kbit.
    (* anyconst *) reg [7:0]  tag_addr;
    (* anyconst *) reg [31:0] tag_word;
    (* anyseq *)   wire [31:0] any_word;
    wire [31:0] mem_q = (imem_addr == tag_addr) ? tag_word : any_word;
`endif
    (* anyseq *) wire [31:0] host_word;
    always @(posedge clk) begin
        if (!run_en)       imem_rdata <= host_word;
        else if (imem_ren) imem_rdata <= mem_q;
    end

    // ------------------------------------------------------------------------
    // Decode of the executing instruction, written from the ISA description
    // ------------------------------------------------------------------------
    wire [3:0]  op   = ir[31:28];
    wire [3:0]  sub  = ir[27:24];
    wire [1:0]  rs   = ir[21:20];
    wire [7:0]  imm8 = ir[19:12];
    wire [4:0]  dly  = ir[4:0];
    reg  [31:0] v_rd, v_rs;
    always @(*) begin
        case (ir[23:22])
            2'd0: v_rd = \u_core.regs[0] ;
            2'd1: v_rd = \u_core.regs[1] ;
            2'd2: v_rd = \u_core.regs[2] ;
            2'd3: v_rd = \u_core.regs[3] ;
        endcase
        case (rs)
            2'd0: v_rs = \u_core.regs[0] ;
            2'd1: v_rs = \u_core.regs[1] ;
            2'd2: v_rs = \u_core.regs[2] ;
            2'd3: v_rs = \u_core.regs[3] ;
        endcase
    end

    wire is_br     = (op == `OP_BR);
    wire is_call   = is_br && (sub == `BR_CALL);
    wire is_ret    = is_br && (sub == `BR_RET);
    wire is_cancel = (op == `OP_LOOP) && (sub == `LOOP_CANCEL);
    wire is_loop   = (op == `OP_LOOP) && (sub != `LOOP_CANCEL);
    wire is_inf    = is_loop && (sub == `LOOP_INF);
    wire is_halt   = ((op == `OP_SYS) && (sub == `SYS_HALT)) || (op == `OP_EXT);
    wire is_adddly = (op == `OP_BIT) && (sub == `BIT_ADD_DELAY);
    wire may_stall = (op == `OP_WAIT) || (op == `OP_FIFO) || (op == `OP_SHMEM) ||
                     (op == `OP_SHOUT) || (op == `OP_SHIN);
    wire [11:0] delay = is_adddly ? (v_rs[11:0] + {7'd0, dly}) : {7'd0, dly};

    reg cond;
    wire [3:0] br_pin = \u_core.csr_pin_cfg [3:0] + {2'b00, rs};
    always @(*) begin
        case (sub)
            `BR_JMP:        cond = 1'b1;
            `BR_JZ:         cond =  \u_core.flag_z ;
            `BR_JNZ:        cond = !\u_core.flag_z ;
            `BR_JC:         cond =  \u_core.flag_c ;
            `BR_JNC:        cond = !\u_core.flag_c ;
            `BR_JPIN1:      cond =  vin[br_pin];
            `BR_JPIN0:      cond = !vin[br_pin];
            `BR_JSTUFF:     cond =  \u_core.stuff_hit ;
            `BR_JTMO:       cond =  \u_core.flag_tmo ;
            `BR_JTX_EMPTY:  cond =  fifo_status[6];
            `BR_JRX_FULL:   cond =  fifo_status[3];
            `BR_JRX_NEMPTY: cond = !fifo_status[2];
            `BR_DJNZ:       cond = (v_rd != 32'd1);
            `BR_JEV:        cond =  global_ev_in[{1'b0, rs}];
            `BR_CALL:       cond = 1'b1;
            `BR_RET:        cond = 1'b1;
        endcase
    end
    wire taken = is_br && cond;

    reg [13:0] n;   // requested iteration count
    always @(*) begin
        case (sub)
            `LOOP_R2:   n = \u_core.regs[2] [13:0];
            `LOOP_RS:   n = v_rs[13:0];
            `LOOP_IMM4: n = {10'd0, ir[23:20]} + 14'd1;
            `LOOP_32:   n = 14'd32;
            `LOOP_8:    n = 14'd8;
            default:    n = 14'd1; // reserved sub-ops: body runs once, as RTL and golden model
        endcase
    end

    // ------------------------------------------------------------------------
    // Reference model
    // ------------------------------------------------------------------------
    reg        s_known;              // s_pc is defined
    reg [7:0]  s_pc;                 // address that must execute next
    reg        s_halt;               // a HALT executed; nothing may execute
    reg        s_en, s_inf;          // loop armed (iterations remain) / infinite
    reg [7:0]  s_start, s_end;
    reg [13:0] s_rem;                // iterations left, including the current one
    reg [7:0]  s_stk0, s_stk1;       // s_stk0 = top of stack
    reg [1:0]  s_depth;
    reg [12:0] s_gap;                // cycles until the next instruction must be in EX

    reg        s_started;            // run_en was high in the previous cycle

    wire       due     = (s_gap == 13'd0);
    wire       at_end  = s_en && (pc == s_end);              // executing the armed loop end
    wire       wraps   = at_end && !taken && !is_loop && !is_cancel;
    wire [7:0] pc1     = pc + 8'd1;
    wire [7:0] target  = is_ret ? s_stk0 : imm8;

    always @(posedge clk) s_started <= !rst && run_en;
    always @(posedge clk) begin
        if (rst) begin
            s_known <= 1'b1; s_pc <= 8'd0; s_halt <= 1'b0;
            s_en <= 1'b0; s_inf <= 1'b0; s_start <= 0; s_end <= 0; s_rem <= 0;
            s_stk0 <= 0; s_stk1 <= 0; s_depth <= 0; s_gap <= 13'd2;
        end else if (!run_en) begin
            // Stopping the core disarms the loop and empties the call stack.
            // The restart address is defined only once the host has written it.
            s_halt <= 1'b0; s_en <= 1'b0; s_depth <= 0; s_gap <= 13'd2;
            if (hcsr_wr && (hcsr_addr == `CSR_PC_CUR)) begin
                s_known <= 1'b1;
                s_pc    <= hcsr_wdata[7:0];
            end else if (s_started) begin
                s_known <= 1'b0;
            end
        end else if (fire) begin
            s_known <= 1'b1;
            s_halt  <= is_halt;
            s_gap   <= taken ? 13'd1 : {1'b0, delay};
            s_pc    <= taken ? target : wraps ? s_start : pc1;
            if (wraps && !s_inf) begin
                s_rem <= s_rem - 14'd1;
                s_en  <= (s_rem != 14'd2);
            end
            if (is_cancel) s_en <= 1'b0;
            if (is_loop) begin
                s_en    <= is_inf || (n > 14'd1);
                s_inf   <= is_inf;
                s_start <= pc1;
                s_end   <= imm8;
                s_rem   <= n;
            end
            if (is_call) begin
                s_stk0 <= pc1; s_stk1 <= s_stk0; s_depth <= s_depth + 2'd1;
            end else if (is_ret) begin
                s_stk0 <= s_stk1; s_depth <= s_depth - 2'd1;
            end
        end else if (!due) begin
            s_gap <= s_gap - 13'd1;
        end
    end

    // Hardware limit, not a loop rule: the call stack holds two addresses.
    always @(*) if (fire) begin
        assume(!(is_call && (s_depth == 2'd2)));
        assume(!(is_ret  && (s_depth == 2'd0)));
    end

    // ------------------------------------------------------------------------
    // Situations that trigger a known defect, in ISA terms
    // ------------------------------------------------------------------------
    // Address that would follow if this instruction took no branch
    wire [7:0] seq_next = at_end ? s_start : pc1;
    // Executing the loop end, or the instruction right before it
    wire near_end = s_en && ((pc == s_end) || (seq_next == s_end));

    reg h_inf;       // a LOOP_INF executed since the last reset
    always @(posedge clk) h_inf <= !rst && (h_inf || (fire && is_inf));

    // R1: a taken branch lands on the armed loop end
    wire trig_r1   = fire && taken && s_en && (target == s_end);
    // R2: a taken branch right before the loop end
    wire trig_r2   = fire && taken && near_end && (pc != s_end);
    // BREND: a taken branch at the loop end itself
    wire trig_brend = fire && taken && s_en && (pc == s_end);
    // R3: LOOP with a DELAY and a one-instruction body
    wire trig_r3   = fire && is_loop && (dly != 0) && (imm8 == pc1) && (is_inf || (n > 1));
    // S2: counted LOOP with a one- or two-instruction body, some time after LOOP_INF
    wire trig_s2   = fire && is_loop && !is_inf && (n > 1) && h_inf && (dly == 0) &&
                     ((imm8 == pc1) || (imm8 == pc + 8'd2));
    // REPL: a new LOOP at the end of a still armed loop, or right before it
    wire trig_repl = fire && is_loop && near_end;
    // CANCEL: LOOP_CANCEL at the end of a still armed loop, or right before it
    wire trig_cancel = fire && is_cancel && near_end;

    always @(*) begin
`ifdef NO_R1
        assume(!trig_r1);
`endif
`ifdef NO_R2
        assume(!trig_r2);
`endif
`ifdef NO_BREND
        assume(!trig_brend);
`endif
`ifdef NO_CANCEL
        assume(!trig_cancel);
`endif
`ifdef NO_R3
        assume(!trig_r3);
`endif
`ifdef NO_S2
        assume(!trig_s2);
`endif
`ifdef NO_REPL
        assume(!trig_repl);
`endif
`ifdef SIMPLE_RUN
        // Reset once, then run without host activity: short, replayable traces.
        if (past_valid) assume(rst_n && run_en);
        assume(!core_soft_rst && !hcsr_wr);
`endif
    end

    // ------------------------------------------------------------------------
    // Properties
    // ------------------------------------------------------------------------
    wire active = past_valid && !rst && run_en;

    always @(posedge clk) if (active) begin
`ifdef P_FLOW
        // Branch, loop and call sequencing: the right instruction executes next.
        if (fire && s_known) a_flow: assert(pc == s_pc);
`endif
`ifdef P_BASIC
        // Nothing executes after HALT until the host stops the core.
        if (s_halt) a_halt: assert(!fire);
        // Never early: DELAY is honoured in full, a taken branch costs 2 cycles.
        if (!due) a_not_early: assert(!fire);
        // Never late: loops and delays add no cycles.
        if (due && !s_halt) begin
            a_not_late: assert(irv);
            if (!may_stall) a_no_stall: assert(fire);
        end
        // The executed word is the one stored at its address.
`ifdef PROGRAM_ROM
        if (fire) a_word: assert(ir == ((pc[7:4] == 4'd0) ? rom[{pc[3:0], 5'd0} +: 32]
                                                          : 32'h0100_0000));
`else
        if (fire && (pc == tag_addr)) a_word: assert(ir == tag_word);
`endif
        // Probe check against a port: EV_SET pulses exactly when it executes.
        if (op == `OP_SYS && sub == `SYS_EV_SET && ir[6:5] != 2'b11)
            a_probe: assert(ev_set_pulse == (fire ? imm8 : 8'd0));
`endif
    end

`ifdef P_COUNT
    // Count register: from one executed instruction to the next, loop_cnt changes
    // once, by -1, if the first one was a loop end that returned to the start, and
    // not at all otherwise. How loop_cnt encodes the iterations left is not checked.
    // Not checked: after LOOP / LOOP_CANCEL, while the loop is infinite, and at the
    // loop end in the last iteration (the register may go to zero or stay).
    reg        c_on, c_wrap;
    reg [13:0] c_base;
    reg [1:0]  c_chg;
    reg        c_last;       // loop in its last iteration, not yet finished
    always @(posedge clk) begin
        if (rst || !run_en) begin
            c_on <= 1'b0; c_wrap <= 1'b0; c_base <= 0; c_chg <= 0; c_last <= 1'b0;
        end else if (fire) begin
            c_on   <= !is_loop && !is_cancel && !(s_en && s_inf) &&
                      !(c_last && (pc == s_end) && !taken);
            c_wrap <= wraps;
            c_base <= cnt_q;
            if (is_loop)                                  c_last <= !is_inf && (n <= 14'd1);
            else if (is_cancel)                           c_last <= 1'b0;
            else if (wraps && !s_inf && (s_rem == 14'd2)) c_last <= 1'b1;
            else if ((pc == s_end) && !taken)             c_last <= 1'b0;
        end
    end
    always @(posedge clk) if (active && fire && c_on) begin
        if (c_wrap) a_cnt_once: assert(cnt_q == c_base - 14'd1);
        else        a_cnt_hold: assert(cnt_q == c_base);
    end
    // In between, the register holds either the old or the new value.
    always @(posedge clk) if (active && c_on)
        a_cnt_step: assert((cnt_q == c_base) || (c_wrap && (cnt_q == c_base - 14'd1)));
`endif

`include "chronos4_core_inv.svh"

    // ------------------------------------------------------------------------
    // Covers
    // ------------------------------------------------------------------------
`ifdef P_COVER
    // Per loop: end-instruction executions without a taken branch, and what
    // happened at the loop end. "done" = the last iteration just finished.
    reg        k_live, k_stalled, k_long;
    reg [13:0] k_n, k_iter;
    reg [2:0]  k_body;       // 1, 2, 3 = three or more, 0 = other
    reg        k_wait, k_fifo, k_busr, k_busw, k_dly, k_add;
    reg        k_ldly, k_branch, k_brout, k_brend, k_call, k_after_inf, k_repl, k_atend;
    reg [3:0]  k_hold;       // cycles the instruction in EX has been stalled
    wire       k_end  = fire && k_live && (pc == s_end) && !taken && !is_loop && !is_cancel;
    wire       k_done = k_end && !s_en;
    wire       k_stall = (k_hold >= 4'd2);
    always @(posedge clk) begin
        if (rst || !run_en) begin
            k_live <= 0; k_hold <= 0;
            k_n <= 0; k_iter <= 0; k_body <= 0;
            {k_wait, k_fifo, k_busr, k_busw, k_dly, k_add} <= 0;
            {k_ldly, k_branch, k_brout, k_brend, k_call, k_after_inf, k_repl, k_atend} <= 0;
        end else begin
            if (fire) k_hold <= 0;
            else if (due && irv && k_hold != 4'hF) k_hold <= k_hold + 4'd1;
            if (fire && is_loop) begin
                k_live <= !is_inf; k_n <= n; k_iter <= 0;
                k_body <= (imm8 == pc1) ? 3'd1 : (imm8 == pc + 8'd2) ? 3'd2 :
                          (imm8 == pc + 8'd3) ? 3'd3 : 3'd0;
                {k_wait, k_fifo, k_busr, k_busw, k_dly, k_add} <= 0;
                k_ldly <= (dly != 0);
                {k_branch, k_brout, k_brend, k_call} <= 0;
                k_after_inf <= h_inf;
                k_repl  <= s_en;
                k_atend <= trig_repl;
            end else if (fire) begin
                if (k_end) begin
                    k_iter <= k_iter + 14'd1;
                    if (op == `OP_WAIT  && k_stall) k_wait <= 1;
                    if (op == `OP_FIFO  && k_stall) k_fifo <= 1;
                    if (op == `OP_SHMEM && k_stall && !sub[0]) k_busr <= 1;
                    if (op == `OP_SHMEM && k_stall &&  sub[0]) k_busw <= 1;
                    if (dly != 0) k_dly <= 1;
                    if (is_adddly && (v_rs[11:0] != 0)) k_add <= 1;
                end
                if (taken) begin
                    k_branch <= 1;
                    if (target > s_end) k_brout <= 1;
                    if (pc == s_end) k_brend <= 1;
                    if (is_call) k_call <= 1;
                end
                if (k_done || is_cancel) k_live <= 0;
            end
        end
    end
    reg        k_restarted;  // stopped after a LOOP_INF and running again
    reg        k_r1, k_r2;   // R1 / R2 trigger seen in the current loop
    reg        p_r1, p_r2, p_brend, p_r3, p_s2, p_repl, p_cancel;  // trigger seen since the start
    always @(posedge clk) begin
        k_restarted <= !rst && h_inf && (k_restarted || !run_en);
        if (rst || !run_en) begin
            {p_r1, p_r2, p_brend, p_r3, p_s2, p_repl, p_cancel, k_r1, k_r2} <= 0;
        end else begin
            if (trig_r1)   p_r1   <= 1;
            if (trig_r2)   p_r2   <= 1;
            if (trig_brend)  p_brend  <= 1;
            if (trig_cancel) p_cancel <= 1;
            if (trig_r3)   p_r3   <= 1;
            if (trig_s2)   p_s2   <= 1;
            if (trig_repl) p_repl <= 1;
            k_r1 <= !(fire && is_loop) && (k_r1 || trig_r1);
            k_r2 <= !(fire && is_loop) && (k_r2 || trig_r2);
        end
    end
    wire k_ok = active && k_done && s_known && (pc == s_pc) && (k_iter + 14'd1 == ((k_n == 0) ? 14'd1 : k_n));

    always @(posedge clk) begin
`ifdef COVER_LOOPS
        // Complete loops: every iteration ran and the loop is about to fall through
        c_body1:     cover(k_ok && (k_body == 1) && (k_n == 3));
        c_body2:     cover(k_ok && (k_body == 2) && (k_n == 3));
        c_body3:     cover(k_ok && (k_body == 3) && (k_n == 3));
        c_count0:    cover(k_ok && (k_n == 0));
        c_count1:    cover(k_ok && (k_n == 1));
        c_count2:    cover(k_ok && (k_n == 2) && (k_body == 1));
        // The loop end stalled at least 2 cycles, in a loop of 2 iterations
        c_wait:      cover(k_ok && (k_n == 2) && k_wait);
        c_fifo:      cover(k_ok && (k_n == 2) && k_fifo);
        c_bus_read:  cover(k_ok && (k_n == 2) && k_busr);
        c_bus_write: cover(k_ok && (k_n == 2) && k_busw);
        c_delay:     cover(k_ok && (k_n == 2) && k_dly);
        c_add_delay: cover(k_ok && (k_n == 2) && k_add);
        // DELAY on LOOP
        c_loop_dly:  cover(k_ok && (k_n == 2) && k_ldly && (k_body == 2));
        // Branches while the loop is armed, after which it still completes
        c_branch:    cover(k_ok && (k_n == 2) && k_branch);
        c_br_out:    cover(k_ok && (k_n == 2) && k_brout);
        c_call:      cover(k_ok && (k_n == 2) && k_call);
        // A new LOOP replaces an armed one; counted LOOP after LOOP_INF
        c_replace:   cover(k_ok && (k_n == 2) && k_repl);
        c_after_inf: cover(k_ok && (k_n == 2) && k_after_inf);
        // An infinite loop wraps
        c_inf:       cover(active && fire && wraps && s_inf);
`endif
`ifdef COVER_TRIGGERS
        // A LOOP that names itself as the loop end executes a second time
        c_self_end:  cover(active && fire && is_loop && s_en && (pc == s_end) && (s_end + 8'd1 == s_start));
        // The core is stopped after a LOOP_INF and executes again
        c_restart:   cover(active && fire && k_restarted);
        // Each defect trigger is reachable and the core keeps executing after it
        c_trig_r1:   cover(active && fire && p_r1);
        c_trig_r2:   cover(active && fire && p_r2);
        c_trig_brend:  cover(active && fire && p_brend);
        c_trig_cancel: cover(active && fire && p_cancel);
        c_trig_r3:   cover(active && fire && p_r3);
        c_trig_s2:   cover(active && fire && p_s2);
        c_trig_repl: cover(active && fire && p_repl);
`endif
`ifdef COVER_AFTER
        // A loop can complete with the right count although the trigger occurred
        c_after_r1:    cover(k_ok && (k_n == 3) && k_r1);
        c_after_r2:    cover(k_ok && (k_n == 3) && k_r2);
        c_br_at_end: cover(k_ok && (k_n == 3) && k_brend);
        c_after_r3:    cover(k_ok && (k_n == 3) && k_ldly && (k_body == 1));
        c_after_s2:    cover(k_ok && (k_n == 3) && k_after_inf && (k_body == 1) && !k_ldly);
        c_after_repl:  cover(k_ok && (k_n == 3) && k_atend);
`endif
    end
`endif
endmodule

`default_nettype wire
