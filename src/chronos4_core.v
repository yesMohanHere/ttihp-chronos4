// SPDX-License-Identifier: Apache-2.0
// CHRONOS-4 Cycle-Exact 32-bit VLIW Protocol Core.
//
// 2-Stage Pipeline (IF -> EX) backed by dedicated 256x32 synchronous SRAM:
//   - 1 cycle per sequential instruction (+ 0..31 universal DELAY cycles)
//   - 0-cycle zero-overhead hardware loop (1-inst, 2-inst, N-inst, infinite)
//   - 4-deep hardware call/return stack
//   - Parallel VLIW Side-Set (up to 4 pins, VOUT or VOE or Differential/SE0)
//   - Parallel AUX trigger (CRC-32/16/15/8/5 + Bit-Stuffer + Event pulse)
//   - Fractional 24-bit NCO phase timer with optional edge phase-snap
//   - Edge-triggered WAIT with configurable timeout (for EOP / idle / break)
//   - 4x32 TX FIFO & 4x32 RX FIFO with optional Auto-Pull / Auto-Push

`default_nettype none

`include "chronos4_defs.vh"

module chronos4_core #(
    parameter [1:0] CORE_ID = 2'd0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Execution control from Global Control / Host
    input  wire        run_en,
    input  wire        core_soft_rst,
    output wire        halted_self,

    // Dedicated 256x32 Instruction SRAM port (active when run_en == 1)
    output wire        imem_ren,
    output wire [7:0]  imem_addr,
    input  wire [31:0] imem_rdata,

    // Host CSR access port (can read/write CSRs even while running or halted)
    input  wire        hcsr_wr,
    input  wire [3:0]  hcsr_addr,
    input  wire [31:0] hcsr_wdata,
    output reg  [31:0] hcsr_rdata,

    // External FIFO ports (accessed via Shared Bus Mailboxes / Host SPI)
    input  wire        ext_tx_push,
    input  wire [31:0] ext_tx_wdata,
    input  wire        ext_rx_pop,
    output wire [31:0] ext_rx_rdata,
    output wire [7:0]  fifo_status,   // {tx_full, tx_empty, tx_lvl[1:0], rx_full, rx_empty, rx_lvl[1:0]}

    // Virtual Pin Inputs & Edge Pulses
    input  wire [15:0] vin,
    input  wire [15:0] vin_rise,
    input  wire [15:0] vin_fall,

    // Core Pin Outputs & Ownership Masks to Crossbar
    output reg  [14:0] core_out,
    output reg  [14:0] core_out_mask,
    output reg  [7:0]  core_oe,
    output reg  [7:0]  core_oe_mask,

    // Global Event & Trace Trigger Interface
    input  wire [7:0]  global_ev_in,
    output wire [7:0]  ev_set_pulse,
    output wire [7:0]  ev_clr_pulse,
    output wire        trace_trig_pulse,
    output wire [7:0]  trace_trig_tag,

    // Shared Bus Master Port (2 KB Shared SRAM + Cross-Core Mailboxes)
    output wire        bus_req,
    output wire        bus_we,
    output wire [9:0]  bus_addr,
    output wire [31:0] bus_wdata,
    output wire [3:0]  bus_wmask,
    input  wire        bus_gnt,
    input  wire        bus_rvalid,
    input  wire [31:0] bus_rdata
);

    wire active_rst = !rst_n || core_soft_rst;

    // ========================================================================
    // Core Architectural Registers & CSRs
    // ========================================================================
    reg [31:0] regs [0:3];
    reg        flag_z;
    reg        flag_c;
    reg        flag_tmo;
    reg        flag_edge_dir;
    reg        last_tx_bit;
    reg        last_rx_bit;
    reg        prev_nrzi_pin;
    reg [5:0]  osr_cnt;
    reg [5:0]  isr_cnt;
    reg        halted_reg;

    assign halted_self = halted_reg;

    // CSRs
    reg [28:0] csr_pin_cfg;
    reg [23:0] csr_phase_inc;   // {extra fraction [23:16], increment [15:0]}, see below
    reg [11:0] csr_wait_tmo;
    reg [31:0] csr_crc_poly;
    reg        csr_crc_init_ones;
    reg        csr_crc_xor_ones;
    reg [11:0] csr_crc_cfg;

    wire [3:0] cfg_in_base    = csr_pin_cfg[3:0];
    wire [3:0] cfg_out_base   = csr_pin_cfg[7:4];
    wire [3:0] cfg_side_base  = csr_pin_cfg[11:8];
    wire [2:0] cfg_side_width = csr_pin_cfg[14:12];
    wire       cfg_side_is_oe = csr_pin_cfg[15];
    wire       cfg_side_diff  = csr_pin_cfg[16];
    wire       cfg_auto_snap  = csr_pin_cfg[17];
    wire       cfg_nrzi_inv   = csr_pin_cfg[18];
    wire [4:0] cfg_osr_thresh = csr_pin_cfg[23:19];
    wire [4:0] cfg_isr_thresh = csr_pin_cfg[28:24];

    wire [5:0] osr_limit = (cfg_osr_thresh == 5'd0) ? 6'd32 : {1'b0, cfg_osr_thresh};
    wire [5:0] isr_limit = (cfg_isr_thresh == 5'd0) ? 6'd32 : {1'b0, cfg_isr_thresh};

    // Hardware Zero-Overhead Loop State
    reg        loop_en;         // armed: at least one wrap back to loop_start is left
    reg        loop_inf;
    reg [7:0]  loop_start;
    reg [7:0]  loop_end;
    reg [13:0] loop_cnt;        // wraps left = passes left - 1 (unused when loop_inf)

    // 2-Deep Hardware Call Stack
    reg [7:0]  call_stack [0:1];
    reg        call_sp;

    // Pipeline & Delay State
    reg [7:0]  fetch_pc;
    reg [7:0]  sram_pc;
    reg [7:0]  ex_pc;
    reg        sram_valid;
    reg        ir_valid;
    reg        ex_wraps;        // EX holds the loop-end instruction; IF already went to loop_start
    reg [31:0] ir_reg;
    reg [11:0] delay_cnt;
    reg [11:0] wait_cnt;
    reg        bus_wait_rvalid;
    reg [1:0]  bus_rd_reg;
    reg        bus_rd_is_byte;
    reg [1:0]  bus_rd_byte_off;

    // Fractional NCO Phase Accumulator (24 bits: phase_acc and, below it, phase_frac)
    // f_tick = f_clk * (PHASE_INC[15:0] + PHASE_INC[23:16] / 256) / 65536
    // PHASE_INC[15:0] has the weight it had with the 16-bit accumulator, so a value below 0x10000
    // gives exactly the same ticks. PHASE_INC[23:16] adds finer steps below it. Example for
    // 9600 baud at 60 MHz: 10.486 = 10 + 124/256, so PHASE_INC = 0x7C000A.
    // The carry out of phase_frac is registered and counts one cycle later. This keeps the 8
    // extra bits out of the path from phase_tick to ex_fire and does not change the mean rate.
    reg [15:0] phase_acc;
    reg [7:0]  phase_frac;
    reg        phase_frac_c;
    wire [16:0] phase_sum = {1'b0, phase_acc} + {1'b0, csr_phase_inc[15:0]} + {16'd0, phase_frac_c};
    wire        phase_tick = phase_sum[16];

    // ========================================================================
    // FIFOs (4x32 TX, 4x32 RX)
    // ========================================================================
    wire [31:0] tx_fifo_dout;
    wire        tx_fifo_empty, tx_fifo_full;
    wire [2:0]  tx_fifo_level;

    wire [31:0] rx_fifo_dout;
    wire        rx_fifo_empty, rx_fifo_full;
    wire [2:0]  rx_fifo_level;

    wire core_fifo_flush;
    wire core_tx_pop;
    wire core_rx_push;
    wire [31:0] core_rx_din;

    fifo_sync #(.WIDTH(32), .DEPTH_LOG2(2)) u_tx_fifo (
        .clk   (clk),
        .rst_n (!active_rst),
        .flush (core_fifo_flush),
        .push  (ext_tx_push),
        .din   (ext_tx_wdata),
        .pop   (core_tx_pop),
        .dout  (tx_fifo_dout),
        .empty (tx_fifo_empty),
        .full  (tx_fifo_full),
        .level (tx_fifo_level)
    );

    fifo_sync #(.WIDTH(32), .DEPTH_LOG2(2)) u_rx_fifo (
        .clk   (clk),
        .rst_n (!active_rst),
        .flush (core_fifo_flush),
        .push  (core_rx_push),
        .din   (core_rx_din),
        .pop   (ext_rx_pop),
        .dout  (rx_fifo_dout),
        .empty (rx_fifo_empty),
        .full  (rx_fifo_full),
        .level (rx_fifo_level)
    );

    assign ext_rx_rdata = rx_fifo_dout;
    assign fifo_status  = {
        tx_fifo_full, tx_fifo_empty, tx_fifo_level[1:0],
        rx_fifo_full, rx_fifo_empty, rx_fifo_level[1:0]
    };
    wire _unused_fifo_hi = &{tx_fifo_level[2], rx_fifo_level[2], 1'b0};

    // ========================================================================
    // Programmable CRC / Bit-Stuffer Engine
    // ========================================================================
    wire [31:0] crc_reg;
    wire [31:0] crc_final;
    wire [3:0]  stuff_run_cnt;
    wire        stuff_hit;

    wire        crc_wr_en_comb;
    wire [31:0] crc_wr_data_comb;
    wire        crc_rst_comb;
    wire        crc_step_comb;
    wire        crc_bit_comb;
    wire        stuff_rst_comb;
    wire        stuff_step_comb;
    wire        stuff_bit_comb;

    crc_stuffer u_crc_stuffer (
        .clk           (clk),
        .rst_n         (!active_rst),
        .crc_poly      (csr_crc_poly),
        .crc_init_ones (csr_crc_init_ones),
        .crc_xor_ones  (csr_crc_xor_ones),
        .crc_cfg       (csr_crc_cfg),
        .crc_wr_en    (crc_wr_en_comb),
        .crc_wr_data  (crc_wr_data_comb),
        .crc_rst      (crc_rst_comb),
        .crc_step     (crc_step_comb),
        .crc_bit_in   (crc_bit_comb),
        .stuff_rst    (stuff_rst_comb),
        .stuff_step   (stuff_step_comb),
        .stuff_bit_in (stuff_bit_comb),
        .crc_reg      (crc_reg),
        .crc_final    (crc_final),
        .run_cnt      (stuff_run_cnt),
        .stuff_hit    (stuff_hit)
    );

    // ========================================================================
    // Instruction Decode (EX Stage)
    // ========================================================================
    wire [3:0]  op       = ir_reg[31:28];
    wire [3:0]  sub      = ir_reg[27:24];
    wire [1:0]  rd       = ir_reg[23:22];
    wire [1:0]  rs       = ir_reg[21:20];
    wire [7:0]  imm8     = ir_reg[19:12];
    wire        side_en  = ir_reg[11];
    wire [3:0]  side_v   = ir_reg[10:7];
    wire [1:0]  aux_op   = ir_reg[6:5];
    wire [4:0]  inst_dly = ir_reg[4:0];

    wire [31:0] val_rd = regs[rd];
    wire [31:0] val_rs = regs[rs];

    wire running = run_en && !halted_reg;

    // Input pin indexing helpers (wrap cleanly mod 16)
    wire [3:0]  in_pin_idx    = cfg_in_base + imm8[3:0];
    wire        sel_vin       = vin[in_pin_idx];
    wire        sel_vin_rise  = vin_rise[in_pin_idx];
    wire        sel_vin_fall  = vin_fall[in_pin_idx];
    wire        sel_vin_any   = sel_vin_rise || sel_vin_fall;

    wire [3:0]  br_pin_idx    = cfg_in_base + {2'b00, rs};
    wire        br_vin        = vin[br_pin_idx];

    // Output pin indexing helper
    wire [3:0]  out_pin_idx   = cfg_out_base + imm8[3:0];

    // ========================================================================
    // WAIT Condition Evaluation
    // ========================================================================
    wire is_wait    = ir_valid && (op == `OP_WAIT);
    wire wait_tmo_en = sub[3] && (csr_wait_tmo != 12'd0);
    wire wait_tmo_hit = wait_tmo_en && (wait_cnt >= (csr_wait_tmo - 12'd1));

    reg wait_cond_met;
    always @(*) begin
        case (sub[2:0])
            `WAIT_LOW:   wait_cond_met = !sel_vin;
            `WAIT_HIGH:  wait_cond_met =  sel_vin;
            `WAIT_RISE:  wait_cond_met =  sel_vin_rise;
            `WAIT_FALL:  wait_cond_met =  sel_vin_fall;
            `WAIT_ANY:   wait_cond_met =  sel_vin_any;
            `WAIT_TICK:  wait_cond_met =  phase_tick;
            `WAIT_EV_HI: wait_cond_met =  global_ev_in[imm8[2:0]];
            `WAIT_EV_LO: wait_cond_met = !global_ev_in[imm8[2:0]];
        endcase
    end

    wire wait_stall = is_wait && !wait_cond_met && !wait_tmo_hit;

    // ========================================================================
    // Blocking FIFO & Shared Bus Stall Evaluation
    // ========================================================================
    wire is_fifo_pull_blk = ir_valid && (op == `OP_FIFO) && (sub == `FIFO_PULL_BLK);
    wire is_fifo_push_blk = ir_valid && (op == `OP_FIFO) && (sub == `FIFO_PUSH_BLK);
    wire is_shout         = ir_valid && (op == `OP_SHOUT);
    wire is_shin          = ir_valid && (op == `OP_SHIN);

    wire shout_autopull_need = is_shout && sub[3] && ((osr_cnt + 6'd1) >= osr_limit);
    wire shin_autopush_need  = is_shin  && sub[3] && ((isr_cnt + 6'd1) >= isr_limit);

    // Non-stalling auto-pull if empty? Actually block on auto-pull if TX FIFO empty
    // and block on auto-push if RX FIFO full so no data is ever silently dropped!
    wire fifo_stall = (is_fifo_pull_blk && tx_fifo_empty) ||
                      (is_fifo_push_blk && rx_fifo_full)  ||
                      (shout_autopull_need && tx_fifo_empty) ||
                      (shin_autopush_need  && rx_fifo_full);

    // Shared Bus Instruction Decode
    wire is_shmem   = ir_valid && (op == `OP_SHMEM);
    wire shmem_is_wr = (sub == `SHM_STW) || (sub == `SHM_STW_POST) || (sub == `SHM_STB);
    wire shmem_is_rd = (sub == `SHM_LDW) || (sub == `SHM_LDW_POST) || (sub == `SHM_LDB);
    wire shmem_is_byte = (sub == `SHM_LDB) || (sub == `SHM_STB);
    wire shmem_is_post = (sub == `SHM_LDW_POST) || (sub == `SHM_STW_POST);

    wire [11:0] byte_eff_addr = val_rs[11:0] + {4'b0000, imm8};
    wire [9:0]  word_eff_addr = shmem_is_post ? val_rs[9:0] :
                                (shmem_is_byte ? byte_eff_addr[11:2] : (val_rs[9:0] + {2'b00, imm8}));
    wire [1:0]  byte_lane     = byte_eff_addr[1:0];

    // Issue bus request only when EX is ready (not in delay, not already waiting for rvalid)
    assign bus_req  = running && is_shmem && (delay_cnt == 12'd0) && !bus_wait_rvalid && (shmem_is_wr || shmem_is_rd);
    assign bus_we   = shmem_is_wr;
    assign bus_addr = word_eff_addr;
    assign bus_wdata = shmem_is_byte ? {4{val_rd[7:0]}} : val_rd;
    assign bus_wmask = shmem_is_byte ? (4'b0001 << byte_lane) : 4'b1111;

    wire bus_stall = bus_wait_rvalid ? !bus_rvalid :
                     (is_shmem && (shmem_is_rd || (shmem_is_wr && !bus_gnt)));
    // Note: For reads, when bus_gnt arrives on cycle T, we enter bus_wait_rvalid=1
    // (still holding IF), and on cycle T+1 when bus_rvalid arrives, bus_stall=0
    // so EX finishes and captures bus_rdata!
    // A write to a full mailbox gets no grant until there is room, so the core stalls here.
    // Reserved sub-ops (neither read nor write) never stall: they retire as a no-op. DELAY,
    // side-set and AUX still take effect.

    wire ex_can_start = running && ir_valid && (delay_cnt == 12'd0) && !bus_wait_rvalid;
    wire ex_stall     = wait_stall || fifo_stall || bus_stall;
    // ex_fire fires ONCE per instruction:
    // - For non-shmem-read instructions: when ex_can_start && !ex_stall
    // - For shmem-read instructions: when bus_wait_rvalid && bus_rvalid (completion cycle)
    wire shmem_rd_complete = running && bus_wait_rvalid && bus_rvalid;
    wire shmem_rd_issue    = ex_can_start && is_shmem && shmem_is_rd && bus_gnt;
    wire ex_fire           = (ex_can_start && !ex_stall && !(is_shmem && shmem_is_rd)) || shmem_rd_complete;

    // Effective extra delay loaded on ex_fire
    wire is_add_delay = (op == `OP_BIT) && (sub == `BIT_ADD_DELAY);
    wire [11:0] fire_delay = is_add_delay ? (val_rs[11:0] + {7'd0, inst_dly}) : {7'd0, inst_dly};

    // Instruction finishes EX and advances IF on this clock edge:
    wire ir_done = running && (
        (!ir_valid) ||
        (delay_cnt == 12'd1) ||
        (ex_fire && (fire_delay == 12'd0))
    );

    // Unified ALU (shared single 32-bit add/sub across ALU, ALUI, DJNZ, and SHMEM post-inc!)
    wire        is_djnz      = (op == `OP_BR) && (sub == `BR_DJNZ);
    wire        is_post_inc  = is_shmem && shmem_is_post;
    wire [31:0] alu_a        = is_post_inc ? val_rs : val_rd;
    wire [31:0] alu_b        = (is_djnz || is_post_inc) ? 32'd1 :
                               ((op == `OP_ALUI) ? {24'd0, imm8} : val_rs);
    wire [3:0]  alu_op_eff   = ((op == `OP_ALUI) && (sub == `ALUI_CMP)) ? `ALU_CMP : sub;
    wire        alu_is_sub   = is_djnz || (!is_post_inc && ((alu_op_eff == `ALU_SUB) || (alu_op_eff == `ALU_CMP)));
    wire        alu_is_shl   = (alu_op_eff == `ALU_SHL);
    wire [32:0] alu_addsub   = alu_is_sub ? ({1'b0, alu_a} - {1'b0, alu_b})
                                          : ({1'b0, alu_a} + {1'b0, alu_b});

    // ========================================================================
    // Branch & Hardware Loop Resolution
    // ========================================================================
    reg branch_cond;
    always @(*) begin
        case (sub)
            `BR_JMP:        branch_cond = 1'b1;
            `BR_JZ:         branch_cond = flag_z;
            `BR_JNZ:        branch_cond = !flag_z;
            `BR_JC:         branch_cond = flag_c;
            `BR_JNC:        branch_cond = !flag_c;
            `BR_JPIN1:      branch_cond = br_vin;
            `BR_JPIN0:      branch_cond = !br_vin;
            `BR_JSTUFF:     branch_cond = stuff_hit;
            `BR_JTMO:       branch_cond = flag_tmo;
            `BR_JTX_EMPTY:  branch_cond = tx_fifo_empty;
            `BR_JRX_FULL:   branch_cond = rx_fifo_full;
            `BR_JRX_NEMPTY: branch_cond = !rx_fifo_empty;
            `BR_DJNZ:       branch_cond = (alu_addsub[31:0] != 32'd0);
            `BR_JEV:        branch_cond = global_ev_in[{1'b0, rs}];
            `BR_CALL:       branch_cond = 1'b1;
            `BR_RET:        branch_cond = 1'b1;
        endcase
    end

    wire is_br        = (op == `OP_BR);
    wire branch_taken = ex_fire && is_br && branch_cond;
    wire [7:0] branch_target = (sub == `BR_RET) ? call_stack[call_sp - 1'b1] : imm8;

    // ------------------------------------------------------------------------
    // Hardware loops
    //
    // The count belongs to the EXECUTION of the loop-end instruction, not to its fetch:
    //   - When the loop-end instruction moves from the SRAM output into EX, the next fetch goes to
    //     loop_start if a wrap is left. This is what makes the loop zero-overhead. `ex_wraps`
    //     remembers that decision for as long as the instruction stays in EX.
    //   - The count changes when that instruction completes (ex_fire, once per instruction however
    //     long it stalls) without taking a branch. A taken branch flushes the speculative fetch
    //     and leaves the count alone, also when it leaves the loop or lands on the loop end.
    //   - LOOP and LOOP_CANCEL replace the loop state and always continue in sequence, so neither
    //     ever acts as a loop end.
    // ------------------------------------------------------------------------
    wire is_loop_op      = (op == `OP_LOOP);
    wire loop_cmd_inf    = (sub == `LOOP_INF);
    wire [7:0] ex_next_pc = ex_pc + 8'd1;

    reg [13:0] loop_cmd_cnt_raw;
    always @(*) begin
        case (sub)
            `LOOP_R2:   loop_cmd_cnt_raw = regs[2][13:0];
            `LOOP_RS:   loop_cmd_cnt_raw = val_rs[13:0];
            `LOOP_IMM4: loop_cmd_cnt_raw = {10'd0, rd, rs} + 14'd1;
            `LOOP_32:   loop_cmd_cnt_raw = 14'd32;
            `LOOP_8:    loop_cmd_cnt_raw = 14'd8;
            default:    loop_cmd_cnt_raw = 14'd0; // LOOP_INF, LOOP_CANCEL and reserved
        endcase
    end

    // Loop state as the instruction in EX leaves it, assuming that it completes now and takes no
    // branch. In a 1-instruction loop the next copy enters EX on this same cycle, so the fetch
    // below needs the new value. ex_unfired is used instead of ex_fire to keep the late stall
    // signals out of the fetch address: if EX is stalled, there is no fetch and no update.
    wire        ex_unfired    = ir_valid && (delay_cnt == 12'd0);
    wire        ex_sets_loop  = ex_unfired && is_loop_op;
    wire        ex_uses_wrap  = ex_unfired && ex_wraps;

    wire        nxt_loop_en    = ex_sets_loop ? (loop_cmd_inf || (loop_cmd_cnt_raw > 14'd1)) :
                                 ex_uses_wrap ? (loop_inf || (loop_cnt != 14'd1)) :
                                                loop_en;
    wire [7:0]  nxt_loop_start = ex_sets_loop ? ex_next_pc : loop_start;
    wire [7:0]  nxt_loop_end   = ex_sets_loop ? imm8       : loop_end;

    // The instruction at the SRAM output is the loop end and has to wrap. Its opcode is checked
    // because a LOOP sitting on the end of an older loop replaces that loop instead.
    wire        loop_wrap_now  = sram_valid && nxt_loop_en && (sram_pc == nxt_loop_end) &&
                                 (imem_rdata[31:28] != `OP_LOOP);

    wire [7:0] cur_imem_addr = branch_taken  ? branch_target  :
                               loop_wrap_now ? nxt_loop_start :
                                               fetch_pc;

    assign imem_ren  = running && (ir_done || branch_taken);
    assign imem_addr = cur_imem_addr;

    // Shared 32-bit bit-reverse + single barrel shifter (SHL via bitrev(bitrev(a) >> n))
    wire [31:0] bitrev_in  = (op == `OP_MOV) ? val_rs : val_rd;
    reg  [31:0] bitrev_out;
    integer b;
    always @(*) begin
        for (b = 0; b < 32; b = b + 1) begin
            bitrev_out[b] = bitrev_in[31 - b];
        end
    end
    wire [31:0] shr_in       = alu_is_shl ? bitrev_out : val_rd;
    wire [31:0] shr_res      = shr_in >> alu_b[4:0];
    reg  [31:0] shl_res;
    always @(*) begin
        for (b = 0; b < 32; b = b + 1) begin
            shl_res[b] = shr_res[31 - b];
        end
    end
    wire [31:0] alu_shl_res  = shl_res;
    wire [31:0] alu_shr_res  = shr_res;
    wire [31:0] bitrev_rs    = bitrev_out;

    reg  [31:0] alu_res;
    reg         alu_carry;
    reg         alu_writes_rd;

    always @(*) begin
        alu_res       = val_rd;
        alu_carry     = flag_c;
        alu_writes_rd = 1'b1;
        case (alu_op_eff)
            `ALU_ADD: begin
                alu_carry = alu_addsub[32];
                alu_res   = alu_addsub[31:0];
            end
            `ALU_SUB: begin
                alu_carry = alu_addsub[32];
                alu_res   = alu_addsub[31:0];
            end
            `ALU_AND:     alu_res = val_rd & alu_b;
            `ALU_OR:      alu_res = val_rd | alu_b;
            `ALU_XOR:     alu_res = val_rd ^ alu_b;
            `ALU_SHL:     alu_res = alu_shl_res;
            `ALU_SHR:     alu_res = alu_shr_res;
            `ALU_NOT:     alu_res = ~alu_b;
            `ALU_CMP: begin
                alu_carry     = alu_addsub[32];
                alu_res       = alu_addsub[31:0];
                alu_writes_rd = 1'b0;
            end
            `ALU_EQ_MASK: begin
                alu_res       = val_rd & alu_b;
                alu_writes_rd = 1'b0;
            end
            default: alu_writes_rd = 1'b0;
        endcase
    end

    // Shift-Out bit & shifted register
    wire shout_msb   = sub[0];
    wire shout_bit   = shout_msb ? val_rd[31] : val_rd[0];
    wire [31:0] shout_next_reg = shout_msb ? {val_rd[30:0], 1'b0} : {1'b0, val_rd[31:1]};

    // Shift-In bit & shifted register
    wire shin_msb    = sub[0];
    wire nrzi_decoded = (~(sel_vin ^ prev_nrzi_pin)) ^ cfg_nrzi_inv;
    reg  shin_bit;
    always @(*) begin
        case (sub[2:1])
            2'b00: shin_bit = sel_vin;
            2'b01: shin_bit = flag_edge_dir;
            2'b10: shin_bit = nrzi_decoded;
            2'b11: shin_bit = sel_vin ^ imm8[4];
        endcase
    end
    wire [31:0] shin_next_reg = shin_msb ? {val_rd[30:0], shin_bit} : {shin_bit, val_rd[31:1]};

    // Core FIFO strobes
    assign core_fifo_flush = ex_fire && (op == `OP_FIFO) && (sub == `FIFO_FLUSH);
    assign core_tx_pop     = ex_fire && (
        ((op == `OP_FIFO) && ((sub == `FIFO_PULL_BLK) || ((sub == `FIFO_PULL_NBLK) && !tx_fifo_empty))) ||
        shout_autopull_need
    );
    assign core_rx_push    = ex_fire && (
        ((op == `OP_FIFO) && ((sub == `FIFO_PUSH_BLK) || ((sub == `FIFO_PUSH_NBLK) && !rx_fifo_full))) ||
        shin_autopush_need
    );
    assign core_rx_din     = shin_autopush_need ? shin_next_reg : val_rs;

    // Parallel AUX & Explicit CRC/Stuffer Control
    wire aux_tx = ex_fire && (aux_op == 2'b01);
    wire aux_rx = ex_fire && (aux_op == 2'b10);
    wire aux_ev = ex_fire && (aux_op == 2'b11);

    wire tx_bit_eff = (op == `OP_SHOUT) ? shout_bit : last_tx_bit;
    wire rx_bit_eff = (op == `OP_SHIN)  ? shin_bit  : last_rx_bit;

    assign crc_rst_comb     = ex_fire && (op == `OP_SYS) && (sub == `SYS_CRC_RST);
    assign stuff_rst_comb   = ex_fire && (op == `OP_SYS) && (sub == `SYS_STUFF_RST);
    assign crc_step_comb    = aux_tx || aux_rx || (ex_fire && (op == `OP_BIT) && (sub == `BIT_CRC_FEED));
    assign crc_bit_comb     = (ex_fire && (op == `OP_BIT) && (sub == `BIT_CRC_FEED)) ? val_rs[0] :
                              (aux_tx ? tx_bit_eff : rx_bit_eff);
    assign stuff_step_comb  = aux_tx || aux_rx || (ex_fire && (op == `OP_BIT) && (sub == `BIT_STUFF_FEED));
    assign stuff_bit_comb   = (ex_fire && (op == `OP_BIT) && (sub == `BIT_STUFF_FEED)) ? val_rs[0] :
                              (aux_tx ? tx_bit_eff : rx_bit_eff);

    wire csr_inst_wr        = ex_fire && (op == `OP_CSR) && ((sub == `CSR_WRITE) || (sub == `CSR_WRITEI));
    wire [3:0] csr_inst_idx = (sub == `CSR_WRITEI) ? {rd, rs} : imm8[3:0];
    wire [31:0] csr_inst_val = (sub == `CSR_WRITEI) ? {24'd0, imm8} : val_rs;

    assign crc_wr_en_comb   = (hcsr_wr && (hcsr_addr == `CSR_CRC_VAL)) ||
                              (csr_inst_wr && (csr_inst_idx == `CSR_CRC_VAL));
    assign crc_wr_data_comb = (hcsr_wr && (hcsr_addr == `CSR_CRC_VAL)) ? hcsr_wdata : csr_inst_val;

    // Global Event & Trace Trigger Pulses
    assign ev_set_pulse     = (ex_fire && (op == `OP_SYS) && (sub == `SYS_EV_SET)) ? imm8 :
                              (aux_ev ? (8'h01 << CORE_ID) : 8'h00);
    assign ev_clr_pulse     = (ex_fire && (op == `OP_SYS) && (sub == `SYS_EV_CLR)) ? imm8 : 8'h00;
    assign trace_trig_pulse = ex_fire && (op == `OP_SYS) && (sub == `SYS_TRIG_TRACE);
    assign trace_trig_tag   = imm8;

    // Core Status Word (for MOV_STATUS)
    wire [31:0] core_status_word = {
        8'd0,
        fifo_status,
        4'd0, stuff_run_cnt,
        halted_reg, loop_en, last_rx_bit, last_tx_bit,
        flag_edge_dir, flag_tmo, stuff_hit, flag_z
    };

    // ========================================================================
    // CSR Read Mux (Shared between Host SPI and Core CSRR)
    // ========================================================================
    // Every readable register is a function argument (through csr_view). A function that reads
    // module registers directly is not re-evaluated in simulation when only the register changes.
    wire [32*12-1:0] csr_view;
    assign csr_view[32*`CSR_PIN_CFG     +: 32] = {3'b0, csr_pin_cfg};
    assign csr_view[32*`CSR_OUT_MASK    +: 32] = {17'b0, core_out_mask};
    assign csr_view[32*`CSR_OE_MASK     +: 32] = {24'b0, core_oe_mask};
    assign csr_view[32*`CSR_PHASE_INC   +: 32] = {8'b0, csr_phase_inc};
    assign csr_view[32*`CSR_WAIT_TMO    +: 32] = {20'b0, csr_wait_tmo};
    assign csr_view[32*`CSR_CRC_POLY    +: 32] = csr_crc_poly;
    assign csr_view[32*`CSR_CRC_INIT    +: 32] = {32{csr_crc_init_ones}};
    assign csr_view[32*`CSR_CRC_XOR     +: 32] = {32{csr_crc_xor_ones}};
    assign csr_view[32*`CSR_CRC_CFG     +: 32] = {20'b0, csr_crc_cfg};
    assign csr_view[32*`CSR_CRC_VAL     +: 32] = crc_reg;
    assign csr_view[32*`CSR_SHIFTER_CNT +: 32] = {20'b0, isr_cnt, osr_cnt};
    assign csr_view[32*`CSR_PC_CUR      +: 32] = {24'b0, fetch_pc};

    function [31:0] read_csr;
        input [3:0]         idx;
        input [32*12-1:0]   view;
        begin
            case (idx)
                `CSR_PIN_CFG:     read_csr = view[32*`CSR_PIN_CFG     +: 32];
                `CSR_OUT_MASK:    read_csr = view[32*`CSR_OUT_MASK    +: 32];
                `CSR_OE_MASK:     read_csr = view[32*`CSR_OE_MASK     +: 32];
                `CSR_PHASE_INC:   read_csr = view[32*`CSR_PHASE_INC   +: 32];
                `CSR_WAIT_TMO:    read_csr = view[32*`CSR_WAIT_TMO    +: 32];
                `CSR_CRC_POLY:    read_csr = view[32*`CSR_CRC_POLY    +: 32];
                `CSR_CRC_INIT:    read_csr = view[32*`CSR_CRC_INIT    +: 32];
                `CSR_CRC_XOR:     read_csr = view[32*`CSR_CRC_XOR     +: 32];
                `CSR_CRC_CFG:     read_csr = view[32*`CSR_CRC_CFG     +: 32];
                `CSR_CRC_VAL:     read_csr = view[32*`CSR_CRC_VAL     +: 32];
                `CSR_SHIFTER_CNT: read_csr = view[32*`CSR_SHIFTER_CNT +: 32];
                `CSR_PC_CUR:      read_csr = view[32*`CSR_PC_CUR      +: 32];
                default:          read_csr = 32'h0;
            endcase
        end
    endfunction

    always @(*) begin
        hcsr_rdata = read_csr(hcsr_addr, csr_view);
    end

    // Helper for IN_BUS mask
    wire [15:0] shifted_vin = vin >> cfg_in_base;
    wire [15:0] in_bus_mask = (imm8[3:0] == 4'd0) ? 16'hFFFF : ((16'h0001 << imm8[3:0]) - 16'h0001);

    // Combinational next_out / next_oe & loaded byte computation (compact masked shifts!)
    wire [7:0] bus_rd_byte = (bus_rd_byte_off == 2'd0) ? bus_rdata[7:0]   :
                             (bus_rd_byte_off == 2'd1) ? bus_rdata[15:8]  :
                             (bus_rd_byte_off == 2'd2) ? bus_rdata[23:16] :
                                                         bus_rdata[31:24];

    // Unified pre-shift masks (ONE barrel shift for cfg_out_base instead of 8!)
    wire [14:0] out_pin_1hot = (out_pin_idx < 4'd15) ? (15'd1 << out_pin_idx) : 15'd0;
    wire [7:0]  oe_pin_1hot  = (out_pin_idx < 4'd8)  ? (8'd1  << out_pin_idx[2:0]) : 8'd0;
    wire [7:0]  out_wmask8   = (imm8[3:0] >= 4'd8)   ? 8'hFF : ((8'd1 << imm8[2:0]) - 8'd1);
    wire        out_base_bit = (cfg_out_base < 4'd15) ? core_out[cfg_out_base] : 1'b0;

    // Select 8-bit unshifted value & mask for cfg_out_base-aligned ops, then shift ONCE!
    reg        use_base_shift_out;
    reg        use_base_shift_oe;
    reg  [7:0] base_val8;
    reg  [7:0] base_mask8;

    always @(*) begin
        use_base_shift_out = 1'b0;
        use_base_shift_oe  = 1'b0;
        base_val8          = 8'd0;
        base_mask8         = 8'd0;
        if (op == `OP_OUT) begin
            case (sub)
                `OUT_REG: begin
                    use_base_shift_out = 1'b1;
                    base_val8          = val_rs[7:0] & out_wmask8;
                    base_mask8         = out_wmask8;
                end
                `OUT_OE_REG: begin
                    use_base_shift_oe  = 1'b1;
                    base_val8          = val_rs[7:0] & out_wmask8;
                    base_mask8         = out_wmask8;
                end
                `OUT_LAST_DIFF: begin
                    use_base_shift_out = (cfg_out_base < 4'd14);
                    base_val8          = {6'd0, ~(last_tx_bit ^ imm8[0]), (last_tx_bit ^ imm8[0])};
                    base_mask8         = 8'h03;
                end
                `OUT_DIFF_TOG: begin
                    use_base_shift_out = (cfg_out_base < 4'd14);
                    base_val8          = {6'd0, out_base_bit, ~out_base_bit};
                    base_mask8         = 8'h03;
                end
                `OUT_DIFF_SET: begin
                    use_base_shift_out = (cfg_out_base < 4'd14);
                    base_val8          = {6'd0, imm8[1:0]};
                    base_mask8         = 8'h03;
                end
                default: ;
            endcase
        end else if (op == `OP_SHOUT) begin
            case (sub[2:1])
                2'b01: begin
                    use_base_shift_out = (cfg_out_base < 4'd14);
                    base_val8          = {6'd0, ~(shout_bit ^ imm8[4]), (shout_bit ^ imm8[4])};
                    base_mask8         = 8'h03;
                end
                2'b11: begin
                    use_base_shift_out = (shout_bit == 1'b0) && (cfg_out_base < 4'd14);
                    base_val8          = {6'd0, out_base_bit, ~out_base_bit};
                    base_mask8         = 8'h03;
                end
                default: ;
            endcase
        end
    end

    wire [14:0] base_val_sh  = ({7'd0, base_val8})  << cfg_out_base;
    wire [14:0] base_mask_sh = ({7'd0, base_mask8}) << cfg_out_base;

    reg [14:0] main_out_mask;
    reg [14:0] main_out_val;
    reg [7:0]  main_oe_mask;
    reg [7:0]  main_oe_val;

    always @(*) begin
        main_out_mask = use_base_shift_out ? base_mask_sh : 15'd0;
        main_out_val  = use_base_shift_out ? base_val_sh  : 15'd0;
        main_oe_mask  = use_base_shift_oe  ? base_mask_sh[7:0] : 8'd0;
        main_oe_val   = use_base_shift_oe  ? base_val_sh[7:0]  : 8'd0;

        if (op == `OP_OUT) begin
            case (sub)
                `OUT_PIN: begin
                    main_out_mask = out_pin_1hot;
                    main_out_val  = imm8[4] ? out_pin_1hot : 15'd0;
                end
                `OUT_OE: begin
                    main_oe_mask  = oe_pin_1hot;
                    main_oe_val   = imm8[4] ? oe_pin_1hot : 8'd0;
                end
                `OUT_TOGGLE: begin
                    main_out_mask = out_pin_1hot;
                    main_out_val  = (~core_out) & out_pin_1hot;
                end
                default: ;
            endcase
        end else if (op == `OP_SHOUT) begin
            if (sub[2:1] == 2'b00) begin
                main_out_mask = out_pin_1hot;
                main_out_val  = shout_bit ? out_pin_1hot : 15'd0;
            end else if (sub[2:1] == 2'b10) begin
                main_oe_mask  = oe_pin_1hot;
                main_oe_val   = (~shout_bit) ? oe_pin_1hot : 8'd0;
            end
        end
    end

    // Parallel Side-Set: ONE shift for mask and ONE shift for val!
    wire [3:0] side_wmask4 = (cfg_side_width >= 3'd4) ? 4'hF : ((4'd1 << cfg_side_width[1:0]) - 4'd1);
    wire [3:0] side_m4     = cfg_side_diff ? ((cfg_side_base < 4'd14) ? 4'h3 : 4'h0) : side_wmask4;
    wire [3:0] side_v4     = cfg_side_diff ? (side_v[1] ? 4'h0 : {2'b00, ~side_v[0], side_v[0]}) : (side_v & side_wmask4);
    wire [14:0] side_raw_m = {11'd0, side_m4} << cfg_side_base;
    wire [14:0] side_raw_v = {11'd0, side_v4} << cfg_side_base;

    wire [14:0] side_out_mask = (side_en && (cfg_side_diff || !cfg_side_is_oe)) ? side_raw_m : 15'd0;
    wire [14:0] side_out_val  = (side_en && (cfg_side_diff || !cfg_side_is_oe)) ? side_raw_v : 15'd0;
    wire [7:0]  side_oe_mask  = (side_en && !cfg_side_diff && cfg_side_is_oe)  ? side_raw_m[7:0] : 8'd0;
    wire [7:0]  side_oe_val   = (side_en && !cfg_side_diff && cfg_side_is_oe)  ? side_raw_v[7:0] : 8'd0;

    wire [14:0] after_main_out = (core_out & ~main_out_mask) | (main_out_val & main_out_mask);
    wire [7:0]  after_main_oe  = (core_oe  & ~main_oe_mask)  | (main_oe_val  & main_oe_mask);
    wire [14:0] next_out_comb  = (after_main_out & ~side_out_mask) | (side_out_val & side_out_mask);
    wire [7:0]  next_oe_comb   = (after_main_oe  & ~side_oe_mask)  | (side_oe_val  & side_oe_mask);

    // ========================================================================
    // Unified Single-Port Register File Writeback (eliminates 4x mux duplication)
    // ========================================================================
    wire [31:0] bit_1hot = 32'h0000_0001 << imm8[4:0];
    wire [31:0] csr_core_rdata = read_csr(imm8[3:0], csr_view);

    reg        wb_en;
    reg  [1:0] wb_idx;
    reg [31:0] wb_data;

    always @(*) begin
        wb_en   = 1'b0;
        wb_idx  = rd;
        wb_data = 32'h0;

        if (shmem_rd_issue && shmem_is_post) begin
            wb_en   = 1'b1;
            wb_idx  = rs;
            wb_data = alu_addsub[31:0];
        end else if (shmem_rd_complete) begin
            wb_en   = 1'b1;
            wb_idx  = bus_rd_reg;
            wb_data = bus_rd_is_byte ? {24'd0, bus_rd_byte} : bus_rdata;
        end else if (ex_fire) begin
            case (op)
                `OP_MOV: begin
                    wb_en = 1'b1;
                    case (sub)
                        `MOV_IMM0:   wb_data = {24'd0, imm8};
                        `MOV_IMM1:   wb_data = {val_rd[31:16], imm8, val_rd[7:0]};
                        `MOV_IMM2:   wb_data = {val_rd[31:24], imm8, val_rd[15:0]};
                        `MOV_IMM3:   wb_data = {imm8, val_rd[23:0]};
                        `MOV_REG:    wb_data = val_rs;
                        `MOV_CRC:    wb_data = crc_final;
                        `MOV_BITREV: wb_data = bitrev_rs;
                        `MOV_STATUS: wb_data = core_status_word;
                        default:     wb_en   = 1'b0;
                    endcase
                end
                `OP_ALU, `OP_ALUI: begin
                    wb_en   = alu_writes_rd;
                    wb_data = alu_res;
                end
                `OP_SHOUT: begin
                    wb_en   = 1'b1;
                    wb_data = shout_autopull_need ? tx_fifo_dout : shout_next_reg;
                end
                `OP_SHIN: begin
                    wb_en   = 1'b1;
                    wb_data = shin_autopush_need ? 32'd0 : shin_next_reg;
                end
                `OP_IN: begin
                    wb_en = 1'b1;
                    case (sub)
                        `IN_PIN:   wb_data = {31'd0, sel_vin};
                        `IN_BUS:   wb_data = {16'd0, (shifted_vin & in_bus_mask)};
                        `IN_RAW:   wb_data = {16'd0, vin};
                        `IN_EDGES: wb_data = {vin_fall, vin_rise};
                        default:   wb_en   = 1'b0;
                    endcase
                end
                `OP_BR: begin
                    if (sub == `BR_DJNZ) begin
                        wb_en   = 1'b1;
                        wb_data = alu_addsub[31:0];
                    end
                end
                `OP_FIFO: begin
                    if (sub == `FIFO_PULL_BLK) begin
                        wb_en   = 1'b1;
                        wb_data = tx_fifo_dout;
                    end else if (sub == `FIFO_PULL_NBLK) begin
                        wb_en   = 1'b1;
                        wb_data = (!tx_fifo_empty) ? tx_fifo_dout : regs[2];
                    end
                end
                `OP_SHMEM: begin
                    if (shmem_is_wr && shmem_is_post) begin
                        wb_en   = 1'b1;
                        wb_idx  = rs;
                        wb_data = alu_addsub[31:0];
                    end
                end
                `OP_CSR: begin
                    if (sub == `CSR_READ) begin
                        wb_en   = 1'b1;
                        wb_data = csr_core_rdata;
                    end
                end
                `OP_BIT: begin
                    if (sub == `BIT_SET) begin
                        wb_en   = 1'b1;
                        wb_data = val_rd | bit_1hot;
                    end else if (sub == `BIT_CLR) begin
                        wb_en   = 1'b1;
                        wb_data = val_rd & ~bit_1hot;
                    end
                end
                default: ;
            endcase
        end
    end

    // ========================================================================
    // Main Sequential State Update
    // ========================================================================
    always @(posedge clk) begin
        if (active_rst) begin
            regs[0]         <= 32'h0;
            regs[1]         <= 32'h0;
            regs[2]         <= 32'h0;
            regs[3]         <= 32'h0;
            flag_z          <= 1'b0;
            flag_c          <= 1'b0;
            flag_tmo        <= 1'b0;
            flag_edge_dir   <= 1'b0;
            last_tx_bit     <= 1'b0;
            last_rx_bit     <= 1'b0;
            prev_nrzi_pin   <= 1'b0;
            osr_cnt         <= 6'd0;
            isr_cnt         <= 6'd0;
            halted_reg      <= 1'b0;

            csr_pin_cfg     <= 29'h0;
            core_out_mask   <= 15'h0;
            core_oe_mask    <= 8'h0;
            core_out        <= 15'h0;
            core_oe         <= 8'h0;
            csr_phase_inc     <= 24'h0;
            csr_wait_tmo      <= 12'h0;
            csr_crc_poly      <= 32'hEDB8_8320;
            csr_crc_init_ones <= 1'b1;
            csr_crc_xor_ones  <= 1'b1;
            csr_crc_cfg       <= 12'h03F; // lsb_first=1, width=32

            loop_en           <= 1'b0;
            loop_inf          <= 1'b0;
            loop_start        <= 8'd0;
            loop_end          <= 8'd0;
            loop_cnt          <= 14'd0;

            call_stack[0]     <= 8'd0;
            call_stack[1]     <= 8'd0;
            call_sp           <= 1'b0;

            fetch_pc          <= 8'd0;
            sram_pc           <= 8'd0;
            ex_pc             <= 8'd0;
            sram_valid        <= 1'b0;
            ir_valid          <= 1'b0;
            ex_wraps          <= 1'b0;
            ir_reg            <= 32'h0;
            delay_cnt         <= 12'd0;
            wait_cnt          <= 12'd0;
            bus_wait_rvalid <= 1'b0;
            bus_rd_reg      <= 2'd0;
            bus_rd_is_byte  <= 1'b0;
            bus_rd_byte_off <= 2'd0;
            phase_acc       <= 16'h0;
            phase_frac      <= 8'h0;
            phase_frac_c    <= 1'b0;
        end else begin
            // Clear self-halt whenever host turns run_en off
            if (!run_en) begin
                halted_reg      <= 1'b0;
                sram_valid      <= 1'b0;
                ir_valid        <= 1'b0;
                delay_cnt       <= 12'd0;
                wait_cnt        <= 12'd0;
                bus_wait_rvalid <= 1'b0;
                loop_en         <= 1'b0;
                call_sp         <= 1'b0;
            end

            // Fractional NCO ticks continuously while running
            if (running) begin
                phase_acc <= phase_sum[15:0];
                {phase_frac_c, phase_frac} <= {1'b0, phase_frac} + {1'b0, csr_phase_inc[23:16]};
            end

            // Delay countdown
            if (running && (delay_cnt != 12'd0)) begin
                delay_cnt <= delay_cnt - 12'd1;
            end

            // WAIT timeout counter
            if (running && wait_stall) begin
                wait_cnt <= wait_cnt + 12'd1;
            end else if (ex_fire) begin
                wait_cnt <= 12'd0;
            end

            // Unified single-port register file writeback
            if (wb_en) begin
                regs[wb_idx] <= wb_data;
            end

            // Shared bus read issue / completion tracking
            if (shmem_rd_issue) begin
                bus_wait_rvalid <= 1'b1;
                bus_rd_reg      <= rd;
                bus_rd_is_byte  <= shmem_is_byte;
                bus_rd_byte_off <= byte_lane;
            end else if (shmem_rd_complete) begin
                bus_wait_rvalid <= 1'b0;
                flag_z          <= bus_rd_is_byte ? (bus_rd_byte == 8'd0) : (bus_rdata == 32'd0);
            end

            // ----------------------------------------------------------------
            // Pipeline IF -> EX Advance & Hardware Loop Update
            // ----------------------------------------------------------------
            if (running) begin
                if (branch_taken) begin
                    // Taken branch flushes prefetched instruction in SRAM output
                    ir_valid   <= 1'b0;
                    sram_valid <= 1'b1;
                    sram_pc    <= cur_imem_addr;
                    fetch_pc   <= cur_imem_addr + 8'd1;
                    delay_cnt  <= 12'd0;
                    if (sub == `BR_CALL) begin
                        call_stack[call_sp] <= ex_next_pc;
                        call_sp             <= call_sp + 1'b1;
                    end else if (sub == `BR_RET) begin
                        call_sp <= call_sp - 1'b1;
                    end
                end else if (ir_done) begin
                    ir_reg     <= imem_rdata;
                    ir_valid   <= sram_valid;
                    ex_pc      <= sram_pc;
                    ex_wraps   <= loop_wrap_now;

                    sram_valid <= 1'b1;
                    sram_pc    <= cur_imem_addr;
                    fetch_pc   <= cur_imem_addr + 8'd1;
                end

                if (ex_fire && !branch_taken) begin
                    loop_en <= nxt_loop_en;
                    if (is_loop_op) begin
                        loop_inf   <= loop_cmd_inf;
                        loop_start <= nxt_loop_start;
                        loop_end   <= nxt_loop_end;
                        loop_cnt   <= loop_cmd_cnt_raw - 14'd1;
                    end else if (ex_wraps && !loop_inf) begin
                        loop_cnt <= loop_cnt - 14'd1;
                    end
                end
            end

            // ----------------------------------------------------------------
            // EX Stage Execution (fires once per instruction)
            // ----------------------------------------------------------------
            if (ex_fire) begin
                // Load delay counter if non-zero (and not taking a branch)
                if (!branch_taken && (fire_delay != 12'd0)) begin
                    delay_cnt <= fire_delay;
                end

                core_out <= next_out_comb;
                core_oe  <= next_oe_comb;

                case (op)
                    `OP_SYS: begin
                        case (sub)
                            `SYS_HALT:       halted_reg <= 1'b1;
                            `SYS_PHASE_RST:  {phase_acc, phase_frac_c, phase_frac} <= {imm8, 8'h00, 9'h0};
                            `SYS_PHASE_SNAP: {phase_acc, phase_frac_c, phase_frac} <= {16'h8000, 9'h0};
                            default: ;
                        endcase
                    end

                    `OP_MOV: begin
                        case (sub)
                            `MOV_IMM0:   flag_z <= (imm8 == 8'd0);
                            `MOV_REG:    flag_z <= (val_rs == 32'd0);
                            `MOV_CRC:    flag_z <= (crc_final == 32'd0);
                            `MOV_BITREV: flag_z <= (bitrev_rs == 32'd0);
                            `MOV_STATUS: flag_z <= (core_status_word == 32'd0);
                            default: ;
                        endcase
                    end

                    `OP_ALU, `OP_ALUI: begin
                        flag_z <= (alu_res == 32'd0);
                        flag_c <= alu_carry;
                    end

                    `OP_OUT: begin
                        // Output updates applied via next_out_comb / next_oe_comb
                    end

                    `OP_SHOUT: begin
                        last_tx_bit <= shout_bit;
                        flag_z      <= ~shout_bit;
                        if (shout_autopull_need) begin
                            osr_cnt <= 6'd0;
                        end else begin
                            osr_cnt <= osr_cnt + 6'd1;
                        end
                    end

                    `OP_SHIN: begin
                        last_rx_bit   <= shin_bit;
                        flag_z        <= ~shin_bit;
                        prev_nrzi_pin <= sel_vin;
                        if (shin_autopush_need) begin
                            isr_cnt <= 6'd0;
                        end else begin
                            isr_cnt <= isr_cnt + 6'd1;
                        end
                    end

                    `OP_IN: begin
                        case (sub)
                            `IN_PIN: begin
                                flag_z        <= ~sel_vin;
                                prev_nrzi_pin <= sel_vin;
                            end
                            `IN_BUS:   flag_z <= ((shifted_vin & in_bus_mask) == 16'd0);
                            `IN_RAW:   flag_z <= (vin == 16'd0);
                            `IN_EDGES: flag_z <= ({vin_fall, vin_rise} == 32'd0);
                            default: ;
                        endcase
                    end

                    `OP_WAIT: begin
                        flag_tmo <= !wait_cond_met && wait_tmo_hit;
                        if (wait_cond_met) begin
                            if ((sub[2:0] == `WAIT_RISE) || (sub[2:0] == `WAIT_FALL) || (sub[2:0] == `WAIT_ANY)) begin
                                flag_edge_dir <= sel_vin_rise ? 1'b1 : 1'b0;
                                prev_nrzi_pin <= sel_vin;
                                if (cfg_auto_snap) begin
                                    {phase_acc, phase_frac_c, phase_frac} <= {16'h8000, 9'h0};
                                end
                            end
                        end
                    end

                    `OP_BR: begin
                        if (sub == `BR_DJNZ) begin
                            flag_z <= (alu_addsub[31:0] == 32'd0);
                        end
                    end

                    `OP_FIFO: begin
                        case (sub)
                            `FIFO_PULL_BLK: begin
                                osr_cnt <= 6'd0;
                                flag_z  <= (tx_fifo_dout == 32'd0);
                            end
                            `FIFO_PULL_NBLK: begin
                                if (!tx_fifo_empty) begin
                                    osr_cnt <= 6'd0;
                                    flag_z  <= 1'b0;
                                end else begin
                                    flag_z  <= 1'b1;
                                end
                            end
                            `FIFO_PUSH_BLK: begin
                                isr_cnt <= 6'd0;
                                flag_c  <= 1'b0;
                            end
                            `FIFO_PUSH_NBLK: begin
                                if (!rx_fifo_full) begin
                                    isr_cnt <= 6'd0;
                                    flag_c  <= 1'b0;
                                end else begin
                                    flag_c  <= 1'b1;
                                end
                            end
                            `FIFO_FLUSH: begin
                                osr_cnt <= 6'd0;
                                isr_cnt <= 6'd0;
                            end
                            default: ;
                        endcase
                    end

                    `OP_SHMEM: begin
                        // Post-increment handled via unified wb_data
                    end

                    `OP_CSR: begin
                        if (csr_inst_wr) begin
                            case (csr_inst_idx)
                                `CSR_PIN_CFG:   csr_pin_cfg   <= csr_inst_val[28:0];
                                `CSR_OUT_MASK:  core_out_mask <= csr_inst_val[14:0];
                                `CSR_OE_MASK:   core_oe_mask  <= csr_inst_val[7:0];
                                `CSR_PHASE_INC: csr_phase_inc <= csr_inst_val[23:0];
                                `CSR_WAIT_TMO:  csr_wait_tmo      <= csr_inst_val[11:0];
                                `CSR_CRC_POLY:  csr_crc_poly      <= csr_inst_val;
                                `CSR_CRC_INIT:  csr_crc_init_ones <= |csr_inst_val;
                                `CSR_CRC_XOR:   csr_crc_xor_ones  <= |csr_inst_val;
                                `CSR_CRC_CFG:   csr_crc_cfg   <= csr_inst_val[11:0];
                                `CSR_SHIFTER_CNT: begin
                                    osr_cnt <= csr_inst_val[5:0];
                                    isr_cnt <= csr_inst_val[11:6];
                                end
                                default: ;
                            endcase
                        end
                    end

                    `OP_BIT: begin
                        if (sub == `BIT_TEST) begin
                            flag_z <= ~val_rd[imm8[4:0]];
                        end
                    end

                    `OP_EXT: begin
                        // EBREAK halts core
                        halted_reg <= 1'b1;
                    end

                    default: ;
                endcase
            end

            // ----------------------------------------------------------------
            // Host CSR Writes (Highest Priority, Works When Halted or Running)
            // ----------------------------------------------------------------
            if (hcsr_wr) begin
                case (hcsr_addr)
                    `CSR_PIN_CFG:   csr_pin_cfg   <= hcsr_wdata[28:0];
                    `CSR_OUT_MASK:  core_out_mask <= hcsr_wdata[14:0];
                    `CSR_OE_MASK:   core_oe_mask  <= hcsr_wdata[7:0];
                    `CSR_PHASE_INC: csr_phase_inc <= hcsr_wdata[23:0];
                    `CSR_WAIT_TMO:  csr_wait_tmo      <= hcsr_wdata[11:0];
                    `CSR_CRC_POLY:  csr_crc_poly      <= hcsr_wdata;
                    `CSR_CRC_INIT:  csr_crc_init_ones <= |hcsr_wdata;
                    `CSR_CRC_XOR:   csr_crc_xor_ones  <= |hcsr_wdata;
                    `CSR_CRC_CFG:   csr_crc_cfg   <= hcsr_wdata[11:0];
                    `CSR_SHIFTER_CNT: begin
                        osr_cnt <= hcsr_wdata[5:0];
                        isr_cnt <= hcsr_wdata[11:6];
                    end
                    `CSR_PC_CUR: begin
                        if (!run_en) begin
                            fetch_pc <= hcsr_wdata[7:0];
                        end
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
