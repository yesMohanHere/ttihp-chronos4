// SPDX-License-Identifier: Apache-2.0
// Helper invariants for full induction proofs. Included by chronos4_core_props.sv.
//
// They describe how the pipeline registers relate to the reference model. They are
// asserted, never assumed, so a wrong helper makes the proof fail; it cannot hide a
// defect. They are the only part tied to one implementation: if the RTL changes its
// pipeline or loop registers, update this file, not the properties.
//
//   INV_PIPE  delay counter and valid flags (used by "basic")
//   INV_LOOP  fetch addresses, loop registers and call stack of 1a05849, which
//             decides the wrap when the loop-end address is fetched (used by chronos4_core_1a05849.sby)

`ifdef INV_PIPE
    (* hierconn *) wire [11:0] \u_core.delay_cnt ;
    (* hierconn *) wire        \u_core.sram_valid ;
    (* hierconn *) wire [7:0]  \u_core.sram_pc ;
    (* hierconn *) wire        \u_core.bus_wait_rvalid ;
    wire [11:0] i_dly  = \u_core.delay_cnt ;
    wire        i_sv   = \u_core.sram_valid ;
    wire [7:0]  i_spc  = \u_core.sram_pc ;
    wire        i_pend = irv && (i_dly == 12'd0);   // EX holds an instruction that has not executed

    always @(posedge clk) if (past_valid) begin
        i_halt:   assert(halted_self == s_halt);
        i_valid:  assert(!irv || i_sv);
        i_delay:  assert((i_dly == 12'd0) || irv);
        i_start:  assert(!i_sv || s_started);
        i_busrd:  assert(!\u_core.bus_wait_rvalid || (i_pend && (op == `OP_SHMEM)));
        if (!s_halt) begin
            i_gap: assert(s_gap == (irv ? {1'b0, i_dly} : i_sv ? 13'd1 : 13'd2));
        end
`ifndef PROGRAM_ROM
        if (i_sv && (i_spc == tag_addr)) i_word_if: assert(imem_rdata == tag_word);
        if (irv  && (pc    == tag_addr)) i_word_ex: assert(ir == tag_word);
`endif
    end
`endif

`ifdef INV_LOOP
    (* hierconn *) wire [7:0]  \u_core.fetch_pc ;
    (* hierconn *) wire        \u_core.loop_en ;
    (* hierconn *) wire        \u_core.loop_inf ;
    (* hierconn *) wire [7:0]  \u_core.loop_start ;
    (* hierconn *) wire [7:0]  \u_core.loop_end ;
    (* hierconn *) wire [13:0] \u_core.loop_cnt ;
    (* hierconn *) wire [7:0]  \u_core.call_stack[0] ;
    (* hierconn *) wire [7:0]  \u_core.call_stack[1] ;
    (* hierconn *) wire        \u_core.call_sp ;
    wire [7:0] i_fpc = \u_core.fetch_pc ;

    // The next instruction to execute (p) is in EX, in the SRAM output or not yet
    // fetched. 1a05849 has already counted the loop ends among the prefetched
    // instructions, so step the model's loop state over them.
    wire [7:0]  p    = i_pend ? pc : i_sv ? i_spc : i_fpc;
    wire        w1   = s_en && (p == s_end);
    wire        en1  = s_en && !(w1 && !s_inf && (s_rem == 14'd2));
    wire [13:0] rem1 = (w1 && !s_inf) ? s_rem - 14'd1 : s_rem;
    wire [7:0]  nx1  = w1 ? s_start : p + 8'd1;
    wire        w2   = en1 && (nx1 == s_end);
    wire        en2  = en1 && !(w2 && !s_inf && (rem1 == 14'd2));
    wire [13:0] rem2 = (w2 && !s_inf) ? rem1 - 14'd1 : rem1;
    wire [7:0]  nx2  = w2 ? s_start : nx1 + 8'd1;
    wire        f_en  = i_pend ? en2  : en1;
    wire [13:0] f_rem = i_pend ? rem2 : rem1;

    always @(posedge clk) if (past_valid) begin
        if (s_known)                 i_next:  assert(p == s_pc);
        if (i_pend)                  i_sram:  assert(i_spc == nx1);
        if (i_sv)                    i_fetch: assert(i_fpc == (i_pend ? nx2 : nx1));
        if (!i_sv)                   i_idle:  assert(!s_en && !\u_core.loop_en && (s_depth == 0));
        if (i_sv && !irv)            i_flush: assert(!w1);
        if (s_en && !s_inf)          i_rem:   assert(s_rem >= 14'd2);
        if (s_en && s_inf)           i_hinf:  assert(h_inf);
        if (\u_core.loop_inf )       i_linf:  assert(h_inf);
        if (i_sv)                    i_en:    assert(\u_core.loop_en == f_en);
        if (i_sv && f_en) begin
            i_regs: assert((\u_core.loop_inf == s_inf) && (\u_core.loop_start == s_start) &&
                           (\u_core.loop_end == s_end));
            if (!s_inf) i_cnt: assert(\u_core.loop_cnt == f_rem - 14'd1);
        end
        i_depth: assert(s_depth <= 2'd2);
        if (s_depth >= 2'd1) i_stk0: assert(s_stk0 == (\u_core.call_sp ? \u_core.call_stack[0]
                                                                       : \u_core.call_stack[1] ));
        if (s_depth == 2'd2) i_stk1: assert(s_stk1 == (\u_core.call_sp ? \u_core.call_stack[1]
                                                                       : \u_core.call_stack[0] ));
    end
`endif
