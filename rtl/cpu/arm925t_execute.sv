// SPDX-License-Identifier: GPL-3.0-or-later
// S/A component. Inputs are the registered S-entry from D2. The output is
// A's combinational record; the consumer captures it in the A/M register.
// i_ready is REGISTERED downstream capacity, never a cache ACK/hit/err2.
// D2 interlocks early operands; a registered S wait preserves their
// separation through backend holds. Late A operands select registered M/W.
// The names below label parts of this stage; comments here and in the
// project's log (docs/PROGRESS-LOG.md) use them.
// FREE_SELECT: S's forward grant and A's late bypass select data as if W's
// load hit and M's load word existed. A source whose producer is a load
// without an accepted hit waits (s_wait/a_wait, unchanged), so the word it
// selected is never consumed: S holds it as pending, A as a.pending, until
// the producer's hit, a newer producer or the return replaces it. The hit
// and the trust then reach only the waits, not the 32-bit selects.
// FAST_Z: the ALU's carry-free zero (arm925t_alu).
// W_ROTATE: W's load word, the forward network's last-arriving input, has
// a rotator of its own in S with the record's shift controls; the main
// rotator's input excludes that lane, and the grant selects the finished
// value. The operand multiplexer is no longer between the cache and the
// shifter.
// WRITES_PRE: S's planned writes are decode's registered destination mask
// (i_writes, issued.writes) without the lanes a load or an SPSR write
// fills later, by the kind alone, instead of being decoded again from the
// instruction (a block's base bit select among them).
// TAG_PRE: whether each source is the PC or the PSR comes registered from
// decode (i_tag_class) instead of from compares of i_tag.
// HELD_FREE: S's held operands load on every valid S clock (they are read
// only while holding, which acceptance clears), and the prepared shift
// amount/offset on every valid clock until prepared, so neither wide
// enable waits for readiness; a return repairs a held operand under its
// saved pending bit (what the wait is when no live producer matches).
// MUL_FAST_Z: a flag-setting multiply's Z from the final adder's two inputs
// without the carry ((x ^ y) == (x | y) << 1 is x + y == 0, as arm925t_alu's
// FAST_Z), instead of a zero test of the 64-bit sum.
// o_a_can_finish_nohit: A's finish as if W's short hit were absent (A's
// late operands from W's load still wait), for the core's early locks.
// LATE_HOLD_STATIC: A's held late matches take i_next_write_hold (the next
// producers' writes with A's own record not entering M), the only case in
// which they are used, so A's finish is not among their inputs.
// BTB_FREE: the predictor's training fields (o_btb_pc, _thumb, _taken, _hit,
// _target, _state, _kind) load on every clock with a record in A, from that
// record, and only o_btb_update waits for A's finish. The clock a record
// finishes they load what they always did, and the predictor reads them
// under o_btb_update alone, so the late finish is out of their enables.
module arm925t_execute  (
    input logic i_clk,i_reset,i_flush,i_admit,i_load_wait,
    input logic i_flags_refresh,
    output logic o_serial_continue,
    input logic [3:0] i_pending,
    input logic [1:0] i_load_owner,i_next_load_owner,
    input logic i_load_hit,
    // i_load_trust: the cache accepts W's short hit now (not a departing
    // line, not the fill-end clock). i_self_dep: the S record writes a
    // register it reads; only such a writer needs the accepted hit.
    input logic i_load_trust,i_self_dep,
    input logic [63:0] i_return_select, // Registered background port C.
    input logic        i_use_ret_c_tag,
    input logic        i_return_c_valid,
    input logic [5:0]  i_return_c_tag,
    input logic i_return_next_valid,i_return_ready,
    input logic [5:0] i_return_next_tag,
    input logic [3:0] i_return_s_match,
    input logic [1:0][31:0] i_return_data,
    input logic [31:0] i_cpsr,
    input logic [6:0] i_pid,
    input logic i_valid,
    output logic o_ready,
    output logic o_ready_payload,   // o_ready without the flush and A's redirect (decode's payload enables)
    input logic [31:0] i_pc,i_instruction,i_pc_base,i_next_pc,
    input logic i_thumb,i_fault,i_force_align,i_reg_shift,i_first,i_last,
    input logic [18:0] i_shift_pre,   // SHIFT_PRE: {type, amount, rotate amount, register};
                                      // [18:16] operand 1 immediate / PC / PSR (OP1_PRE)
    input logic [31:0] i_op1_const,
    input logic [3:0] i_kind,i_condition,
    input logic [1:0] i_writes,   // WRITES_PRE: decode's issued.writes
    input logic [3:0][1:0] i_tag_class,   // TAG_PRE: {i_tag==17, i_tag==15} per source
    input logic [3:0][5:0] i_tag,
    input logic [3:0] i_used,i_early,
    input logic [3:0][1:0][1:0] i_forward_match,
    input logic [3:0][4:0] i_forward_grant,
    input logic [3:0][1:0] i_rot1_sel,
    input logic [1:0][1:0][5:0] i_next_tag, i_advance_tag,
    input logic i_next_advance,
    input logic i_done_forward,
    input logic [1:0] i_next_advance_pair,
    input logic [1:0][5:0] i_advance_a_tag,i_advance_skid_tag,
    input logic i_advance_skid,
    input logic [1:0][1:0] i_next_write,
    input logic [1:0][1:0] i_next_write_hold,   // LATE_HOLD_STATIC: i_next_write if A stays
    input logic [1:0][1:0][1:0] i_next_write_pair,
    input logic [1:0][1:0][1:0] i_next_write_hold_pair,
    input logic [1:0][1:0] i_next_load_owner_pair,
    input logic [3:0][31:0] i_value,
    input logic [1:0][5:0] i_dest,
    input logic signed [7:0] i_offset,i_writeback_offset,
    input logic [31:0] i_branch_target,i_pred_target,
    input logic i_direct,i_predicted,i_match_taken,i_match_fallthrough,i_pred_hit,
    input logic [1:0] i_pred_state,
    input logic [2:0] i_ras_pointer,
    input logic [3:0] i_ras_count,
    input logic [1:0][1:0][31:0] i_mw_value,
    input logic [31:0] i_w_load_data,i_w_alu_data,i_w1_alu_agu,i_w_result0,i_m0_alu_agu,i_m1_alu_agu,
    input logic [31:0] i_w_rot_data,i_w_alu_late_data,i_w1_rot_data,i_m0_rot_data,i_m1_rot_data,
    input logic [1:0][1:0][5:0] i_mw_tag,
    input logic [1:0][1:0] i_mw_valid,
    input logic i_ready,
    output logic o_valid,
    output logic [31:0] o_pc,o_instruction,o_cpsr,o_cpsr_next,
    output logic [3:0] o_kind,
    output logic o_thumb,o_fault,o_first,o_last,o_condition_pass,
    output logic [1:0][5:0] o_dest,
    output logic [1:0][31:0] o_result,
    (* dont_retime *) output logic [1:0] o_write,
    output logic o_write_flags,o_pc_write,o_memory,o_store,
    output logic [31:0] o_address,o_lookup_address,o_lookup_fcse_address,o_store_data,
    output logic [3:0] o_flags,
    // maxfan: A's redirect reaches A's record, S and fetch across the core
    // (7.9 ns of routing on o_redirect -> a, seed 3 of 3f97f0b).
    (* maxfan = 32 *) output logic o_redirect,
    output logic o_redirect_thumb,
    output logic [31:0] o_redirect_target,o_redirect_link,
    output logic [2:0] o_redirect_pointer,
    output logic [3:0] o_redirect_count,
    output logic [1:0] o_redirect_action,
    // Registered pending A slot, for the eventual D2 load/multiply scoreboard.
    output logic o_btb_update,o_btb_taken,o_btb_hit,
    output logic [31:0] o_btb_target,o_btb_pc,
    output logic o_btb_thumb,
    output logic [2:0] o_record_pointer,
    output logic [3:0] o_record_count,
    output logic o_record_pred_hit,o_record_thumb,
    output logic [1:0] o_record_pred_state,
    output logic [1:0] o_btb_state,o_btb_kind,
    output logic o_a_valid,o_a_can_finish,
    output logic o_a_can_finish_nohit,   // A finishes without W's short hit (EARLY_NOHIT)
    output logic [1:0] o_s_write,
    output logic [1:0][5:0] o_a_dest,
    output logic [1:0] o_a_write,
    (* preserve, dont_retime *) output logic [1:0] o_a_pass_w0,
    (* preserve, dont_retime *) output logic       o_a_pass_lw,
    output logic o_shift_wait,o_multiply_wait,
    output logic o_a_load,
    output logic o_a_load_spec,
    output logic [31:0] o_psr_source,o_saved_psr,o_original_base,o_next_pc,o_prediction_target,
    output logic [5:0] o_spsr_tag,
    output logic o_predicted
);
    localparam logic [3:0] DP=0,MRS=1,MSR=2,BR=3,BX=4,MEM=5,BLOCK=6,
        CP=7,UND=8,SWI=9,PREFIX=10,SUFFIX=11,SWP=12,MUL=13,MULL=14;
    typedef struct packed {
        logic [31:0] pc,ins,next_pc,target,pred_target;
        logic [27:0] cpsr_low;
        logic [3:0] kind,condition;
        logic thumb,fault,first,last,direct,predicted,match_taken,match_fallthrough,pred_hit;
        logic [1:0] pred_state;
        logic [2:0] ras_pointer;
        logic [3:0] ras_count;
        logic [1:0][5:0] dest;
        logic [5:0] spsr_tag;
        logic [1:0] writes;
        logic [3:0] op;
        logic set_flags,shift_carry,carry_preserve,rrx,cpsr_read;
        logic [3:0][1:0][1:0] late;
        logic [3:0][5:0] tag;
        logic [3:0] late_used,pending;
        logic self_dep;
        logic signed [7:0] wb_offset;
        logic agu_sub,agu_pre;
        logic f_dp_arith,f_dp_logic,f_mul32,f_mul64,f_msr;
    } a_t;
    (* dont_retime *) a_t a;
    (* preserve, dont_retime *) logic [31:0] a_left_ff, a_left_agu_ff, a_right_ff, a_store_ff, a_special_ff;
    (* preserve, dont_retime *) logic signed [32:0] a_mul_right_ff, a_mul_special_ff;
    (* dont_retime *) logic [3:0][5:0] a_take;
    (* preserve, dont_retime *) logic [3:0][3:0][5:0] a_take_b;
    (* preserve, dont_retime *) logic [3:0][1:0][5:0] a_take_alu;
    (* preserve, dont_retime *) logic [3:0][1:0][5:0] a_take_mac;
    (* preserve, dont_retime *) logic [31:0] a_agu_addend_ff;
    (* preserve, dont_retime *) logic        a_agu_cin_ff;
    (* dont_retime *) logic a_valid,prepared,holding,multiply_accumulate,multiply_product_ready;
    (* preserve, dont_retime *) logic [2:0]  use_held_shift_ff;
    (* preserve, dont_retime *) logic        a_mul_busy_ff;
    (* preserve, dont_retime *) logic [2:0] holding_rep;
    (* dont_retime *) logic [3:0] flags;
    (* preserve, dont_retime *) logic [3:0] flags_cond_ff;
    (* preserve, dont_retime *) logic       flags_c_agu_ff;
    (* preserve, dont_retime *) logic       a_alu_arith_ff;
    (* preserve, dont_retime *) logic [3:0] a_alu_tt_ff;
    (* preserve, dont_retime *) logic [3:0] a_cond_tt_zc, a_cond_tt_nv, a_ocond_tt_zc;
    (* preserve, dont_retime *) logic       a_cond_inv, a_ocond_inv;
    (* preserve, dont_retime *) logic       a_is_mull_ff, a_is_mem_ff, a_is_blk_ff, a_use_non_alu0_ff;
    (* preserve, dont_retime *) logic [1:0] a_res0_sel_ff;
    (* preserve, dont_retime *) logic [31:0] a_static_res0_ff;
    /* verilator lint_off UNUSEDSIGNAL */
    wire cond_unused = |{a.condition, a.agu_sub, i_return_select};
    /* verilator lint_on UNUSEDSIGNAL */
    // I/F follows executed same-mode MSRs, independently of retirement.
    // Real bank/mode changes remain fenced until the W recovery.
    (* dont_retime *) logic [1:0] interrupt_mask;
    logic [1:0] next_interrupt_mask;
    logic msr_same_mode;
    assign msr_same_mode=!condition_pass||a.cpsr_low[4:0]==5'h10||right_a[4:0]==a.cpsr_low[4:0];
    assign next_interrupt_mask=finish&&a.kind==MSR&&!a.ins[22]&&a.ins[16]&&
        condition_pass&&!a.fault&&a.cpsr_low[4:0]!=5'h10&&msr_same_mode?right_a[7:6]:interrupt_mask;
    (* dont_retime *) logic [3:0][31:0] held;
    (* dont_retime *) logic [7:0] held_amount;
    (* dont_retime *) logic [4:0] held_rot;      // SHIFT_PRE: held_amount's rotate amount
    (* dont_retime *) logic [31:0] block_base;
    // DSP_PRODUCT: the partial products have no reset (they are read only
    // after product_phase writes them), so Quartus keeps them in the DSP
    // blocks' output registers, which take only an asynchronous clear.
    // No dont_retime here: it protects the registers from exactly that move.
    (* dont_retime *) logic [63:0] product_saved;
    logic [3:0][31:0] forwarded,operand;
    (* dont_retime *) logic [3:0] s_pending;
    logic [3:0] s_wait,a_wait;
    (* dont_retime *) logic [3:0] return_a_match;
    (* keep, maxfan = 12 *) logic [3:0][1:0] s_return_match;
    logic [3:0][1:0] a_return_match;
    // A writer of a register it reads passes D2 behind an older pending
    // load of that register only because it waits for that load's data.
    // It must not take a short-hit word the cache has not accepted: that
    // load can still miss, and its background return would then overwrite
    // this younger writer. Other readers may take the word (the departing
    // line's current data); the return rewrites the same value.
    wire s_load_hit=i_load_hit&&(!i_self_dep||i_load_trust);
    (* keep, maxfan = 8 *) wire s_load_hit_pend=i_load_hit&&(!i_self_dep||i_load_trust);
    wire a_load_hit=i_load_hit&&(!a.self_dep||i_load_trust);
    (* keep, maxfan = 12 *) wire a_load_hit_v=i_load_hit&&(!a.self_dep||i_load_trust);
    // The return data and these bounded matches take the same edge. A's
    // owner is the accepted S record or its existing held record. Producer
    // age/pending checks remain at consumption, just as for background C.
    always_ff @(posedge i_clk) begin
        if(i_reset||i_flush||o_redirect)return_a_match<=0;
        else for(int src=0;src<4;src++)
            return_a_match[src]<=i_return_next_valid&&i_return_next_tag==
                (accept?i_tag[src]:a.tag[src]);
    end
    always_comb for(int src=0;src<4;src++) begin
        s_return_match[src]={i_use_ret_c_tag ? (i_return_c_valid && i_return_c_tag == i_tag[src]) : i_return_select[{26'd0,i_tag[src]}],
                             i_return_ready&&i_return_s_match[src]};
        a_return_match[src]={i_use_ret_c_tag ? (i_return_c_valid && i_return_c_tag == a.tag[src]) : i_return_select[{26'd0,a.tag[src]}],
                             i_return_ready&&return_a_match[src]};
    end

    // Matches are already registered at D2/S and S/A. A short hit is itself
    // a registered permission-qualified response. No ACK drives admission.
    wire [3:0] s_pend_raw=holding?s_pending:i_pending;
    always_comb begin
        s_wait=s_pend_raw;a_wait=a.pending;
        // Resolve readiness in exactly the data network's age order. A
        // newer ready ALU writer cancels an older load's pending token;
        // a newer unresolved load shadows an older hit/return.
        for(int src=0;src<4;src++)for(int prod=1;prod>=0;prod--)begin
            if(|i_forward_match[src][prod])
                s_wait[src]=i_forward_match[src][prod][0]&&
                    i_load_owner[prod]&&(prod==0||!s_load_hit);
            if(|a.late[src][prod])
                a_wait[src]=a.late[src][prod][0]&&
                    i_load_owner[prod]&&(prod==0||!a_load_hit);
        end
    end
    // S and A waits with W's short hit taken as absent vs present so both
    // o_hit_ok_short and o_live_trust meet finish/o_ready at a single final LUT.
    (* keep *) logic [3:0] s_wait_nohit, s_wait_if_hit;
    logic [3:0] a_wait_nohit, a_wait_if_hit;
    always_comb begin
        s_wait_nohit=holding?s_pending:i_pending;
        s_wait_if_hit=holding?s_pending:i_pending;
        a_wait_nohit=a.pending;
        a_wait_if_hit=a.pending;
        for(int src=0;src<4;src++)begin
            if(|i_forward_match[src][1])begin
                s_wait_nohit[src]=i_forward_match[src][1][0]&&i_load_owner[1];
                s_wait_if_hit[src]=1'b0;
            end
            if(|i_forward_match[src][0])begin
                s_wait_nohit[src]=i_forward_match[src][0][0]&&i_load_owner[0];
                s_wait_if_hit[src]=i_forward_match[src][0][0]&&i_load_owner[0];
            end
            if(|a.late[src][1])begin
                a_wait_nohit[src]=a.late[src][1][0]&&i_load_owner[1];
                a_wait_if_hit[src]=1'b0;
            end
            if(|a.late[src][0])begin
                a_wait_nohit[src]=a.late[src][0][0]&&i_load_owner[0];
                a_wait_if_hit[src]=a.late[src][0][0]&&i_load_owner[0];
            end
        end
    end
    logic [31:0] shifted;
    logic [7:0] shift_amount;
    logic [1:0] shift_type;
    logic [4:0] shift_rot;
    logic shift_register,shift_carry,carry_preserve,rrx;
    logic [31:0] left_a,right_a,store_a,special_a,alu_result;
    logic [3:0] alu_flags,next_flags;
    logic condition_pass,finish,accept,space,product_phase,mac_phase,will_write_flags;
    logic [1:0] planned_writes;
    logic [63:0] product,mac_result,mult_result;
    logic [31:0] actual_target;
    logic actual_thumb,wrong_prediction;
    wire unused=&{1'b0,i_cpsr[27:0],i_used[2],i_mw_tag,i_mw_valid,CP,UND,SWI,actual_target[0],shift_amount,shift_rot,
                  a_take[3:2],a_take[1][5],shifted,i_next_advance,i_next_write,i_next_write_hold,i_next_load_owner};
    logic [3:0] tag_pc,tag_psr;
    always_comb for(int s=0;s<4;s++)begin
        tag_pc[s]=i_tag_class[s][0];
        tag_psr[s]=i_tag_class[s][1];
    end
    // Fold PC/PSR special values into fwd_own_val ahead of u_forward (when tag_pc[s]
    // or tag_psr[s] is set, i_forward_grant[s] == 5'b10000 identically), removing 2
    // post-u_forward mux LUTs from tr_cache_word -> a.left / held / held_rot.
    (* keep *) logic [3:0][31:0] fwd_own_val;
    always_comb for(int s=0;s<4;s++) begin
        fwd_own_val[s][15:0]  = holding_rep[0] ? held[s][15:0]  : i_value[s][15:0];
        fwd_own_val[s][31:16] = holding_rep[1] ? held[s][31:16] : i_value[s][31:16];
        if (tag_pc[s]) begin
            if (s == 1) fwd_own_val[s] = i_op1_const;
            else begin
                fwd_own_val[s] = i_pc_base;
                if ((i_reg_shift && s == 0) || (s == 3 && !i_thumb)) fwd_own_val[s] = i_pc_base + 32'd4;
                if (s == 0 && i_force_align) fwd_own_val[s] = {i_pc_base[31:2], 2'b0};
            end
        end
        if (tag_psr[s]) fwd_own_val[s] = {flags, i_cpsr[27:8], interrupt_mask, i_cpsr[5:0]};
    end
    arm925t_forward u_forward(.i_value(fwd_own_val),.i_grant(i_forward_grant),
        .i_producer_value(i_mw_value),.o_value(forwarded));
    always_comb begin
        operand=forwarded;
        // SHIFT_PRE: the shifter's controls come from decode's registers; a
        // prepared register shift takes the amount held on its prepare clock.
        shift_type=i_shift_pre[15:14];shift_register=i_shift_pre[0];
        shift_amount=use_held_shift_ff[0]?held_amount:i_shift_pre[13:6];
        shift_rot=use_held_shift_ff[0]?held_rot:i_shift_pre[5:1];
    end
    // W_ROTATE + OWN_ROTATE: route W's load word / S's immediate / PC / PSR (all pure
    // registers -> 1 single 5-input LUT) to u_rotate_w, held/RF value (zero shift_pre
    // decode) to u_rotate_own, and M/W-ALU to u_rotate in parallel.
    logic [31:0] shift_input_nw,own_shift_in,w_shift_in;
    wire [4:0] grant1=i_forward_grant[1];
    // OP1_PRE: decode's registered class bits instead of S's compares.
    wire op1_imm=i_shift_pre[18];
    wire op1_pc=i_shift_pre[17];
    wire op1_psr=i_shift_pre[16];
    wire op1_special=op1_imm||op1_psr||op1_pc;
    wire use_rot_w=op1_special||(i_load_owner[1]&&grant1[3]);
    wire use_rot_own=!op1_special&&grant1[4];
    (* keep, maxfan = 12 *) wire [1:0] w_src_sel =
        (op1_imm || (!op1_psr && op1_pc)) ? 2'd1 :
        (op1_psr ? 2'd2 : 2'd0);
    wire [31:0] op1_psr_val = {flags,i_cpsr[27:8],interrupt_mask,i_cpsr[5:0]};
    wire unused_grant1 = &{1'b1, grant1[2:0]};
    always_comb begin
        own_shift_in = holding_rep[2] ? held[1] : i_value[1];
        w_shift_in   = (w_src_sel == 2'd1) ? i_op1_const :
                       (w_src_sel == 2'd2) ? op1_psr_val : i_w_load_data;
        for (int q=0; q<4; q++) begin
            shift_input_nw[q*8 +: 8] =
                (i_rot1_sel[q] == 2'd0) ? i_m1_rot_data[q*8 +: 8] :
                (i_rot1_sel[q] == 2'd1) ? i_m0_rot_data[q*8 +: 8] :
                (i_rot1_sel[q] == 2'd2) ? i_w1_rot_data[q*8 +: 8] :
                                          i_w_rot_data[q*8 +: 8];
        end
    end
    (* keep *) logic [7:0] shift_amt_m,shift_amt_o,shift_amt_w;
    (* keep *) logic [4:0] shift_rot_m,shift_rot_o,shift_rot_w;
    always_comb begin
        shift_amt_m = use_held_shift_ff[0] ? held_amount : i_shift_pre[13:6];
        shift_amt_o = use_held_shift_ff[1] ? held_amount : i_shift_pre[13:6];
        shift_amt_w = use_held_shift_ff[2] ? held_amount : i_shift_pre[13:6];
        shift_rot_m = use_held_shift_ff[0] ? held_rot    : i_shift_pre[5:1];
        shift_rot_o = use_held_shift_ff[1] ? held_rot    : i_shift_pre[5:1];
        shift_rot_w = use_held_shift_ff[2] ? held_rot    : i_shift_pre[5:1];
    end
    logic [31:0] shifted_main,shifted_w,shifted_own;
    logic [31:0] shifted_main_agu,shifted_w_agu,shifted_own_agu;
    logic carry_main,preserve_main,rrx_main,carry_w,preserve_w,rrx_w,carry_own,preserve_own,rrx_own;
    arm925t_rotate_xor u_rotate(.i_value(shift_input_nw),.i_amount(shift_amt_m),.i_type(shift_type),.i_rot(shift_rot_m),
        .i_register(shift_register),.i_carry(1'b0),.i_xor(s_agu_sub),.o_value(shifted_main),.o_value_xor(shifted_main_agu),
        .o_carry(carry_main),.o_preserve(preserve_main),.o_rrx(rrx_main));
    arm925t_rotate_xor u_rotate_own(.i_value(own_shift_in),.i_amount(shift_amt_o),.i_type(shift_type),.i_rot(shift_rot_o),
        .i_register(shift_register),.i_carry(1'b0),.i_xor(s_agu_sub),.o_value(shifted_own),.o_value_xor(shifted_own_agu),
        .o_carry(carry_own),.o_preserve(preserve_own),.o_rrx(rrx_own));
    arm925t_rotate_xor u_rotate_w(.i_value(w_shift_in),.i_amount(shift_amt_w),.i_type(shift_type),.i_rot(shift_rot_w),
        .i_register(shift_register),.i_carry(1'b0),.i_xor(s_agu_sub),.o_value(shifted_w),.o_value_xor(shifted_w_agu),
        .o_carry(carry_w),.o_preserve(preserve_w),.o_rrx(rrx_w));
    assign shifted=use_rot_w?shifted_w:(use_rot_own?shifted_own:shifted_main);
    assign shift_carry=use_rot_w?carry_w:(use_rot_own?carry_own:carry_main);
    assign carry_preserve=use_rot_w?preserve_w:(use_rot_own?preserve_own:preserve_main);
    assign rrx=use_rot_w?rrx_w:(use_rot_own?rrx_own:rrx_main);
    // Late data bypass: tag comparisons were captured at S/A, and are
    // refreshed each held edge. Only registered M/W words enter A.
    // FREE_SELECT: the selects no longer depend on the hit, so they are
    // registered one-hot beside a.late (a.take, refreshed on the same edges):
    // the bypass is a two-level AND-OR of the record's operand, the four M/W
    // words and, for a later block transfer's base, block_base.
    function automatic logic [5:0] take_of(input logic [1:0][1:0] late,input logic block);
        take_of=0;
        if(block)take_of[5]=1;
        else if(late[0][1])take_of[3]=1;   // M lane 1, the newest
        else if(late[0][0])take_of[2]=1;   // M lane 0
        else if(late[1][1])take_of[1]=1;   // W lane 1
        else if(late[1][0])take_of[0]=1;   // W lane 0
        else take_of[4]=1;                 // the record's own operand
    endfunction
    logic [3:0][31:0] late_own,late_value;
    logic [1:0][31:0] alu_late_val;
    always_comb begin
        late_own={a_store_ff,a_special_ff,a_right_ff,a_left_ff};
        for(int src=0;src<4;src++)
            for(int q=0;q<4;q++)begin
                late_value[src][q*8 +: 8]=
                    ({8{a_take_b[q][src][4]}}&late_own[src][q*8 +: 8])|
                    ({8{a_take_b[q][src][0]}}&i_mw_value[1][0][q*8 +: 8])|
                    ({8{a_take_b[q][src][1]}}&i_mw_value[1][1][q*8 +: 8])|
                    ({8{a_take_b[q][src][2]}}&i_mw_value[0][0][q*8 +: 8])|
                    ({8{a_take_b[q][src][3]}}&i_mw_value[0][1][q*8 +: 8])|
                    ({8{a_take_b[q][src][5]}}&block_base[q*8 +: 8]);
            end
        for(int src=0;src<2;src++)
            for(int q=0;q<4;q++)begin
                alu_late_val[src][q*8 +: 8]=
                    ({8{a_take_alu[q][src][4]}}&late_own[src][q*8 +: 8])|
                    ({8{a_take_alu[q][src][0]}}&i_w_alu_late_data[q*8 +: 8])|
                    ({8{a_take_alu[q][src][1]}}&i_w1_rot_data[q*8 +: 8])|
                    ({8{a_take_alu[q][src][2]}}&i_m0_rot_data[q*8 +: 8])|
                    ({8{a_take_alu[q][src][3]}}&i_m1_rot_data[q*8 +: 8])|
                    ({8{a_take_alu[q][src][5]}}&block_base[q*8 +: 8]);
            end
    end
    // AGU_PAR + BLOCK_WB_PAR: parallel base + pre-registered offset sums with per-candidate
    // FCSE and parallel BLOCK writeback sums so neither traverses late_value or post-mux adders.
    // Keep m_alu_agu_lo_ff / w_alu_agu_lo_ff exclusively on agu_sum_k (fanout = 1) so
    // block_wb_k does not pull those low-16 AGU shadow FFs away from Add14/Add8.
    (* preserve, dont_retime *) logic [31:0] block_base_agu_ff;
    logic [6:0][31:0] agu_cand_mem, agu_cand_wb;
    logic [6:0]       agu_take;
    logic [6:0][31:0] agu_sum_k, block_wb_k;
    logic [6:0][6:0]  agu_fcse_hi_k;
    logic [6:0]       fcse_hi;
    logic [31:0]      block_wb_res;
    wire [31:0] agu_par_addend = {(a.agu_pre && a.rrx) ? (flags_c_agu_ff ^ a.agu_sub) : a_agu_addend_ff[31], a_agu_addend_ff[30:0]};
    wire        agu_par_cin    = a_agu_cin_ff;
    wire [31:0] block_wb_sext  = {{24{a.wb_offset[7]}}, a.wb_offset};
    assign agu_cand_mem = {block_base_agu_ff, i_m1_alu_agu, i_m0_alu_agu, i_w1_alu_agu, i_w_alu_data, i_w_load_data, a_left_agu_ff};
    assign agu_cand_wb  = {block_base, i_mw_value[0][1], i_mw_value[0][0], i_mw_value[1][1], i_w_result0,  i_w_load_data, a_left_ff};
    assign agu_take = {a_take[0][5], a_take[0][3], a_take[0][2], a_take[0][1],
                       a_take[0][0] && !i_load_owner[1], a_take[0][0] && i_load_owner[1], a_take[0][4]};
    for (genvar k = 0; k < 7; k++) begin : g_agu_par
        assign agu_sum_k[k]     = agu_cand_mem[k] + agu_par_addend + {31'd0, agu_par_cin};
        assign agu_fcse_hi_k[k] = (agu_sum_k[k][31:25] == 7'd0) ? i_pid : agu_sum_k[k][31:25];
        assign block_wb_k[k]    = agu_cand_wb[k] + block_wb_sext;
    end
    (* keep *) logic [6:0] fcse_hi_a, fcse_hi_b;
    always_comb begin
        o_lookup_address = 32'd0;
        fcse_hi_a        = 7'd0;
        fcse_hi_b        = 7'd0;
        block_wb_res     = 32'd0;
        for (int k = 0; k < 7; k++) if (agu_take[k]) begin
            o_lookup_address |= agu_sum_k[k];
            if (k < 4) fcse_hi_a |= agu_fcse_hi_k[k];
            else       fcse_hi_b |= agu_fcse_hi_k[k];
            block_wb_res     |= block_wb_k[k];
        end
        fcse_hi               = fcse_hi_a | fcse_hi_b;
        o_lookup_fcse_address = {fcse_hi, o_lookup_address[24:0]};
    end
`ifndef SYNTHESIS
    always_ff @(posedge i_clk) if (!i_reset) begin
        assert (flags_c_agu_ff == flags[1]) else $fatal(1, "arm925t_execute: flags_c_agu_ff mismatch");
        if (!i_flush && i_valid && !use_rot_w && !use_rot_own && i_rot1_sel[0] == 2'd3)
            assert (!i_load_owner[1]) else $fatal(1, "arm925t_execute: u_rotate selected W load");
    end
    always_ff @(posedge i_clk) if (!i_reset && !i_flush && a_valid && !(|a_wait) &&
        (a.kind == MEM || a.kind == BLOCK || a.kind == SWP)) begin
        assert (!a.agu_pre || a_take[1][4]) else $fatal(1, "A memory offset is a late operand");
        assert (o_lookup_address == o_address) else $fatal(1, "A parallel lookup address");
        assert (o_lookup_fcse_address == {o_address[31:25] == 7'd0 ? i_pid : o_address[31:25], o_address[24:0]}) else $fatal(1, "A parallel FCSE lookup address");
    end
`endif
    logic [31:0] alu_left_a, alu_right_a;
    always_comb begin
        left_a=late_value[0];right_a=late_value[1];special_a=late_value[2];store_a=late_value[3];
        alu_left_a=alu_late_val[0];alu_right_a=alu_late_val[1];
        if(a.rrx)begin right_a[31]=flags[1];alu_right_a[31]=flags[1];end
    end
    logic alu_arith_zero, alu_logic_zero;
    arm925t_alu #(.USE_PRE(1'b1)) u_alu(.i_a(alu_left_a),.i_b(alu_right_a),.i_op(a.op),
        .i_arith_pre(a_alu_arith_ff),.i_logic_tt(a_alu_tt_ff),.i_flags(flags),
        .i_shift_carry(a.carry_preserve?flags[1]:a.shift_carry),.o_result(alu_result),
        .o_flags(alu_flags),.o_arith_zero(alu_arith_zero),.o_logic_zero(alu_logic_zero));
    // S/A captures multiplier operands. A private first clock registers four
    // half-products from those registers; forwarding never precedes a DSP.
    // Two carry-save layers and one final sum finish on the next clock.
    // The full product takes the same edge as the four original partial
    // products. Let Quartus map the complete multiply, including its sum,
    // instead of forcing the combining adders after four DSP output flops.
    // (Two sign bits above the 64 the instructions use.)
    /* verilator lint_off UNUSEDSIGNAL */
    (* multstyle="dsp" *) logic signed [65:0] full_product;
    /* verilator lint_on UNUSEDSIGNAL */
    always_ff @(posedge i_clk) if(product_phase)
        full_product <= a_mul_right_ff * a_mul_special_ff;
    logic [31:0] mac_left, mac_store;
    always_comb begin
        for(int q=0;q<4;q++)begin
            mac_left[q*8 +: 8] =
                ({8{a_take_mac[q][0][4]}}&a_left_ff[q*8 +: 8])|
                ({8{a_take_mac[q][0][0]}}&i_mw_value[1][0][q*8 +: 8])|
                ({8{a_take_mac[q][0][1]}}&i_mw_value[1][1][q*8 +: 8])|
                ({8{a_take_mac[q][0][2]}}&i_mw_value[0][0][q*8 +: 8])|
                ({8{a_take_mac[q][0][3]}}&i_mw_value[0][1][q*8 +: 8])|
                ({8{a_take_mac[q][0][5]}}&block_base[q*8 +: 8]);
            mac_store[q*8 +: 8] =
                ({8{a_take_mac[q][1][4]}}&a_store_ff[q*8 +: 8])|
                ({8{a_take_mac[q][1][0]}}&i_mw_value[1][0][q*8 +: 8])|
                ({8{a_take_mac[q][1][1]}}&i_mw_value[1][1][q*8 +: 8])|
                ({8{a_take_mac[q][1][2]}}&i_mw_value[0][0][q*8 +: 8])|
                ({8{a_take_mac[q][1][3]}}&i_mw_value[0][1][q*8 +: 8])|
                ({8{a_take_mac[q][1][5]}}&block_base[q*8 +: 8]);
        end
    end
    assign product=full_product[63:0];
    wire [63:0] mac_addend = a_is_mull_ff ? {mac_left,mac_store} : {32'd0,mac_store};
    assign mac_result=product_saved+mac_addend;
    assign mult_result=a.ins[21]?mac_result:product;
    // MUL_FAST_Z: carry-free 2-bit-per-6-LUT zero check ((x ^ y) == ((x | y) << 1))
    // eliminates the 64-bit Add23 ripple-carry chain from tr_cache_word -> other_z.
    (* keep *) logic [31:0] mac_zf_pair;
    always_comb for (int p = 0; p < 32; p++) begin
        logic prev_or;
        prev_or = (p == 0) ? 1'b0 : (product_saved[2*p-1] | mac_addend[2*p-1]);
        mac_zf_pair[p] = ((product_saved[2*p]   ^ mac_addend[2*p])   == prev_or) &&
                         ((product_saved[2*p+1] ^ mac_addend[2*p+1]) == (product_saved[2*p] | mac_addend[2*p]));
    end
    (* keep *) wire [2:0] mac_zf_lo = {&mac_zf_pair[15:12], &mac_zf_pair[11:6],  &mac_zf_pair[5:0]};
    (* keep *) wire [2:0] mac_zf_hi = {&mac_zf_pair[31:28], &mac_zf_pair[27:22], &mac_zf_pair[21:16]};
    (* keep *) wire mac_lo_all = &mac_zf_lo;
    (* keep *) wire mac_hi_all = &mac_zf_hi;
    (* keep *) logic [11:0] prod_zg;
    always_comb begin
        for (int g = 0; g < 5; g++) prod_zg[g]     = (product[6*g +: 6]      == 6'd0);
        prod_zg[5]                                 = (product[31:30]         == 2'd0);
        for (int g = 0; g < 5; g++) prod_zg[6 + g] = (product[32 + 6*g +: 6] == 6'd0);
        prod_zg[11]                                = (product[63:62]         == 2'd0);
    end
    (* keep *) wire prod_z_lo = &prod_zg[5:0];
    (* keep *) wire prod_z_hi = &prod_zg[11:6];
    wire mul_z32=a.ins[21]?mac_lo_all:prod_z_lo;
    wire mul_z64=a.ins[21]?(mac_lo_all&&mac_hi_all):(prod_z_lo&&prod_z_hi);
    assign product_phase=a_valid&&(a.kind==MUL||a.kind==MULL)&&!multiply_product_ready;
    assign mac_phase=a_valid&&(a.kind==MUL||a.kind==MULL)&&multiply_product_ready&&a.ins[21]&&!multiply_accumulate;
    assign space=!a_valid||finish;
    assign o_shift_wait=i_valid&&i_reg_shift&&!prepared;
    assign o_multiply_wait=a_mul_busy_ff;
    // Pre-registered a_mul_busy_ff replaces (!product_phase && !mac_phase) on raw_valid_*,
    // and dropping keep on rpay_* avoids forcing an extra LUT hop before o_ready_payload.
    wire raw_valid_hit   = a_valid&&!(|a_wait_if_hit)&&!a_mul_busy_ff;
    wire raw_valid_nohit = a_valid&&!(|a_wait_nohit)&&!a_mul_busy_ff;
    (* keep *) wire valid_if_hit  = raw_valid_hit&&!i_flush&&!o_redirect;
    (* keep *) wire valid_nohit   = raw_valid_nohit&&!i_flush&&!o_redirect;
    (* keep *) wire finish_if_hit = valid_if_hit&&i_ready;
    (* keep *) wire finish_nohit  = valid_nohit&&i_ready;
    (* keep *) wire space_if_hit  = !a_valid||finish_if_hit;
    (* keep *) wire space_nohit   = !a_valid||finish_nohit;
    wire space_pay_hit   = !a_valid||(raw_valid_hit&&i_ready);
    wire space_pay_nohit = !a_valid||(raw_valid_nohit&&i_ready);
    wire s_base_ok_nohit = i_admit&&!i_load_wait&&!(|(s_wait_nohit&i_early))&&!o_shift_wait;
    wire s_base_ok_hit   = i_admit&&!i_load_wait&&!(|(s_wait_if_hit&i_early))&&!o_shift_wait;
    wire rpay_00 = s_base_ok_nohit&&space_pay_nohit;
    wire rpay_01 = s_base_ok_nohit&&space_pay_hit;
    wire rpay_10 = s_base_ok_hit  &&space_pay_nohit;
    wire rpay_11 = s_base_ok_hit  &&space_pay_hit;
    assign o_ready_payload=s_load_hit?(a_load_hit?rpay_11:rpay_10):(a_load_hit?rpay_01:rpay_00);
    assign o_ready=o_ready_payload&&!i_flush&&!o_redirect;
    assign accept=i_valid&&o_ready;
    assign o_valid=a_load_hit_v?valid_if_hit:valid_nohit;
    (* keep, maxfan = 16 *) wire finish_rep = (i_load_hit && (!a.self_dep || i_load_trust)) ? finish_if_hit : finish_nohit;
    (* keep *) wire finish_out = (i_load_hit && (!a.self_dep || i_load_trust)) ? finish_if_hit : finish_nohit;
    assign finish=finish_rep;
    assign o_a_valid=a_valid;
    assign o_a_can_finish=finish_out;
    assign o_a_can_finish_nohit=finish_nohit;
    wire [1:0] writes_lanes={i_kind==MULL||i_kind==MEM||i_kind==BLOCK,
        i_kind==DP||i_kind==MRS||i_kind==MUL||i_kind==MULL||i_kind==BR||i_kind==PREFIX||i_kind==SUFFIX};
    assign planned_writes=i_writes&writes_lanes;
    assign o_s_write=planned_writes&{2{i_valid}};
    assign o_a_dest=a.dest;
    assign o_a_write=a.writes;
    logic a_is_load_ff;
    assign o_a_load=a_valid&&a_is_load_ff;
    assign o_flags=flags;
    (* keep *) wire cond_pass_zc  = a_cond_tt_zc[{flags_cond_ff[2], flags_cond_ff[1]}];
    (* keep *) wire cond_pass_nv  = a_cond_tt_nv[{flags_cond_ff[3], flags_cond_ff[0]}];
    (* keep *) wire ocond_pass_zc = a_ocond_tt_zc[{flags_cond_ff[2], flags_cond_ff[1]}];
    wire ocond_pass_fast = (ocond_pass_zc && cond_pass_nv) ^ a_ocond_inv;
    (* keep *) wire take_arith_z = ocond_pass_fast && a.f_dp_arith;
    (* keep *) wire take_logic_z = ocond_pass_fast && a.f_dp_logic;
    (* keep *) wire take_mac32_z = ocond_pass_fast && a.f_mul32 && a.ins[21];
    (* keep *) wire take_mac64_z = ocond_pass_fast && a.f_mul64 && a.ins[21];
    (* keep *) wire non_mac_z    = ocond_pass_fast ?
        (a.f_mul32 ? prod_z_lo : a.f_mul64 ? (prod_z_lo && prod_z_hi) : a.f_msr ? right_a[30] : flags[2]) : flags[2];
    (* keep *) wire z_msr_or_keep = (ocond_pass_fast && a.f_msr) ? right_a[30] : flags[2];
    (* keep *) wire mul_comb_z    = a.ins[21] ? (mac_lo_all && (!a.f_mul64 || mac_hi_all)) : (prod_z_lo && (!a.f_mul64 || prod_z_hi));
    (* keep *) wire z_mul_or_base = (ocond_pass_fast && (a.f_mul32 || a.f_mul64)) ? mul_comb_z : z_msr_or_keep;
    (* keep *) wire next_flags_z  = take_arith_z ? alu_arith_zero : (take_logic_z ? alu_logic_zero : z_mul_or_base);
    // Compare all 6 registered BX target candidates against registered a.pred_target
    // in explicit 2-level 6-LUT XNOR groups before late a_take[1] + i_load_owner[1].
    logic [5:0] bx_pred_eq;
    wire [5:0][31:0] bx_cands = {a_right_ff, i_m1_rot_data, i_m0_rot_data, i_w1_rot_data, i_w_rot_data, i_w_load_data};
    for (genvar k = 0; k < 6; k++) begin : g_bx_eq
        wire [31:0] bxc = {bx_cands[k][31:2], bx_cands[k][1] & bx_cands[k][0], bx_cands[k][0]};
        (* keep *) logic [10:0] bx_g;
        always_comb begin
            for (int g = 0; g < 10; g++)
                bx_g[g] = (a.pred_target[3*g +: 3] == bxc[3*g +: 3]);
            bx_g[10] = (a.pred_target[31:30] == bxc[31:30]);
        end
        (* keep *) wire bx_eq_lo = &bx_g[5:0];
        (* keep *) wire bx_eq_hi = &bx_g[10:6];
        assign bx_pred_eq[k] = bx_eq_lo && bx_eq_hi;
    end
    (* keep *) wire bx_m_lo = (a_take[1][0] ? (i_load_owner[1] ? bx_pred_eq[0] : bx_pred_eq[1]) : 1'b0) ||
                              (a_take[1][1] && bx_pred_eq[2]);
    (* keep *) wire bx_m_hi = (a_take[1][2] && bx_pred_eq[3]) ||
                              (a_take[1][3] && bx_pred_eq[4]) ||
                              (a_take[1][4] && bx_pred_eq[5]);
    wire bx_target_match = bx_m_lo || bx_m_hi;
    always_comb begin
        condition_pass = (cond_pass_zc && cond_pass_nv) ^ a_cond_inv;
        next_flags=flags;will_write_flags=0;
        if(condition_pass&&!a.fault)case(a.kind)
            DP:if(a.set_flags&&(!a.writes[0]||a.dest[0]!=15))begin next_flags=alu_flags;will_write_flags=1;end
            MUL:if(a.set_flags)begin next_flags={mult_result[31],mul_z32,flags[1:0]};will_write_flags=1;end
            MULL:if(a.set_flags)begin next_flags={mult_result[63],mul_z64,flags[1:0]};will_write_flags=1;end
            MSR:if(!a.ins[22]&&a.ins[19])begin next_flags=right_a[31:28];will_write_flags=1;end
            default:;
        endcase
        // Single 5-input LUT final Z mux on next_flags[2] for both ALU and MUL/MAC.
        next_flags[2] = next_flags_z;
        actual_target=a.next_pc;actual_thumb=a.thumb;
        if(a.kind==BR&&condition_pass)actual_target=a.target;
        wrong_prediction=a.last&&a.predicted&&!a.match_fallthrough;
        if(a.kind==BR)wrong_prediction=a.direct?1'b0:
            (a.predicted?(condition_pass?!a.match_taken:!a.match_fallthrough):condition_pass);
        if(a.kind==SUFFIX)wrong_prediction=0;
        if(a.kind==BX&&condition_pass)begin
            actual_thumb=right_a[0];
            actual_target={right_a[31:2],right_a[1]&right_a[0],1'b0};
            wrong_prediction=!a.predicted||!bx_target_match;
        end
        // ALU/load PC writes are validated by M/W; never put an ALU adder
        // through target equality and into the front-end clear network.
        if(condition_pass&&a.dest[0]==15&&
           (a.writes[0]||((a.kind==MEM||a.kind==BLOCK)&&a.ins[20])))
            wrong_prediction=0;
        if(a.fault)wrong_prediction=0;
    end
    (* keep *) wire [31:0] non_blk_res1 = a_is_mull_ff ? mult_result[63:32] :
                                          (a_is_mem_ff ? alu_result : 32'd0);
    wire [31:0] mrs_res0 = a.cpsr_read ? {flags, special_a[27:0]} : special_a;
    (* keep *) wire [31:0] non_alu_res0 = (a_res0_sel_ff == 2'd0) ? mrs_res0 :
                                          (a_res0_sel_ff == 2'd1) ? a_static_res0_ff :
                                                                    mult_result[31:0];
    always_comb begin
                o_pc=a.pc;o_instruction=a.ins;o_kind=a.kind;
                o_thumb=a.thumb;o_fault=a.fault;o_first=a.first;o_last=a.last;
                o_condition_pass=ocond_pass_fast;o_dest=a.dest;
                o_psr_source=right_a;o_saved_psr=a.kind==DP?store_a:special_a;
                o_original_base=left_a;o_spsr_tag=a.spsr_tag;
                o_next_pc=a.next_pc;o_predicted=a.predicted;o_prediction_target=a.pred_target;
                o_cpsr={flags,a.cpsr_low};o_cpsr_next={next_flags,a.cpsr_low};
                o_write_flags=will_write_flags;
                o_write=a.writes&{2{condition_pass&&!a.fault}};
                o_result[0]=a_use_non_alu0_ff ? non_alu_res0 : alu_result;
                o_result[1]=a_is_blk_ff ? block_wb_res : non_blk_res1;
                o_address=alu_result;o_store_data=store_a;
                o_memory=(a.kind==MEM||a.kind==BLOCK||a.kind==SWP)&&condition_pass&&!a.fault;
                o_store=(a.kind==SWP||((a.kind==MEM||a.kind==BLOCK)&&!a.ins[20]))&&condition_pass&&!a.fault;
                o_pc_write=((a.writes[0]&&a.dest[0]==15)||(a.kind==SUFFIX&&!a.direct))&&condition_pass&&!a.fault;
                for(int lane=0;lane<2;lane++)if(a.dest[lane]==15)o_write[lane]=0;
                case(a.kind)
                    MEM:o_address=a.ins[24]?alu_result:left_a;
                    SWP:begin o_address=left_a;o_store_data=right_a;end
                    default:;
                endcase
                o_record_pointer=a.ras_pointer;o_record_count=a.ras_count;
                o_record_pred_hit=a.pred_hit;o_record_pred_state=a.pred_state;
                o_record_thumb=a.kind==BX?right_a[0]:a.thumb;
    end
    // Avoid runtime indexing into multi-dimensional packed arrays (sv2v flattens
    // arr[adv][src][prod][lane] into a 32-bit dynamic variable slice -> 4-LUT Mux18).
    (* keep *) logic [3:0][1:0][1:0] s_cand0, s_cand1, a_cand0, a_cand1;
    (* keep *) logic [3:0][1:0] s_new_m_a, s_new_m_skid, a_new_m_a, a_new_m_skid;
    always_comb for(int src=0;src<4;src++)for(int lane=0;lane<2;lane++)begin
        s_new_m_a[src][lane]    = i_tag[src]==i_advance_a_tag[lane];
        s_new_m_skid[src][lane] = i_tag[src]==i_advance_skid_tag[lane];
        a_new_m_a[src][lane]    = a.tag[src]==i_advance_a_tag[lane];
        a_new_m_skid[src][lane] = a.tag[src]==i_advance_skid_tag[lane];
    end
    (* keep *) logic [3:0][1:0][1:0] late_hold_df0, late_hold_df1, late_accept_df0, late_accept_df1;
    (* keep, maxfan = 4 *) logic [3:0][5:0] take_hold_df0, take_hold_df1, take_accept_df0, take_accept_df1;
    (* keep *) logic [3:0] a_pend_nohit_df0, a_pend_nohit_df1, a_pend_hit_df0, a_pend_hit_df1;
    always_comb for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)begin
        s_cand0[src][prod][lane] = i_tag[src]==i_next_tag[prod][lane];
        s_cand1[src][prod][lane] = prod==1 ? i_forward_match[src][0][lane] :
            (i_advance_skid ? s_new_m_skid[src][lane] : s_new_m_a[src][lane]);
        a_cand0[src][prod][lane] = a.tag[src]==i_next_tag[prod][lane];
        a_cand1[src][prod][lane] = prod==1 ? (a.tag[src]==i_advance_tag[prod][lane]) :
            (i_advance_skid ? a_new_m_skid[src][lane] : a_new_m_a[src][lane]);
    end
    always_comb begin
        logic adv0, adv1, sm0, sm1, am0, am1;
        adv0 = i_next_advance_pair[0];
        adv1 = i_next_advance_pair[1];
        for(int src=0;src<4;src++)begin
            a_pend_nohit_df0[src]=i_used[src]&&!i_early[src]&&s_wait_nohit[src];
            a_pend_hit_df0[src]  =i_used[src]&&!i_early[src]&&s_wait_if_hit[src];
            a_pend_nohit_df1[src]=i_used[src]&&!i_early[src]&&s_wait_nohit[src];
            a_pend_hit_df1[src]  =i_used[src]&&!i_early[src]&&s_wait_if_hit[src];
            for(int prod=0;prod<2;prod++)begin
                if(i_used[src]&&!i_early[src]&&i_next_load_owner_pair[0][prod]&&(adv0 ? s_cand1[src][prod][0] : s_cand0[src][prod][0]))begin
                    a_pend_nohit_df0[src]=1'b1;
                    a_pend_hit_df0[src]  =1'b1;
                end
                if(i_used[src]&&!i_early[src]&&i_next_load_owner_pair[1][prod]&&(adv1 ? s_cand1[src][prod][0] : s_cand0[src][prod][0]))begin
                    a_pend_nohit_df1[src]=1'b1;
                    a_pend_hit_df1[src]  =1'b1;
                end
                for(int lane=0;lane<2;lane++)begin
                    am0 = adv0 ? a_cand1[src][prod][lane] : a_cand0[src][prod][lane];
                    am1 = adv1 ? a_cand1[src][prod][lane] : a_cand0[src][prod][lane];
                    sm0 = adv0 ? s_cand1[src][prod][lane] : s_cand0[src][prod][lane];
                    sm1 = adv1 ? s_cand1[src][prod][lane] : s_cand0[src][prod][lane];
                    late_hold_df0[src][prod][lane]   = a.late_used[src]&&i_next_write_hold_pair[0][prod][lane]&&am0;
                    late_hold_df1[src][prod][lane]   = a.late_used[src]&&i_next_write_hold_pair[1][prod][lane]&&am1;
                    late_accept_df0[src][prod][lane] = i_used[src]&&!i_early[src]&&!tag_pc[src]&&!tag_psr[src]&&i_next_write_pair[0][prod][lane]&&sm0;
                    late_accept_df1[src][prod][lane] = i_used[src]&&!i_early[src]&&!tag_pc[src]&&!tag_psr[src]&&i_next_write_pair[1][prod][lane]&&sm1;
                end
            end
            take_hold_df0[src]   = take_of(late_hold_df0[src],   src==0&&a.kind==BLOCK&&!a.first);
            take_hold_df1[src]   = take_of(late_hold_df1[src],   src==0&&a.kind==BLOCK&&!a.first);
            take_accept_df0[src] = take_of(late_accept_df0[src], src==0&&i_kind==BLOCK&&!i_first);
            take_accept_df1[src] = take_of(late_accept_df1[src], src==0&&i_kind==BLOCK&&!i_first);
        end
    end
    (* keep, maxfan = 16 *) wire df_take = i_done_forward;
    wire [3:0][1:0][1:0] late_hold   = df_take ? late_hold_df1   : late_hold_df0;
    wire [3:0][1:0][1:0] late_accept = df_take ? late_accept_df1 : late_accept_df0;
    (* keep *) wire [3:0] a_pend_nohit_df = df_take ? a_pend_nohit_df1 : a_pend_nohit_df0;
    (* keep *) wire [3:0] a_pend_hit_df   = df_take ? a_pend_hit_df1   : a_pend_hit_df0;
    wire [3:0] a_pend_accept              = s_load_hit_pend ? a_pend_hit_df : a_pend_nohit_df;
    function automatic logic is_arith_op(input logic [3:0] op);
        return !(op == 4'h0 || op == 4'h8 || op == 4'h1 || op == 4'h9 ||
                 op == 4'hc || op == 4'hd || op == 4'he || op == 4'hf);
    endfunction
    // Ternary expressions (no case ROM inference) keep Yosys SAT formal proof
    // free of $mem_v2 cells while synthesizing to identical 4-input LUTs.
    function automatic logic [3:0] logic_tt_of(input logic [3:0] op);
        return (op == 4'h0 || op == 4'h8) ? 4'b1000 :
               (op == 4'h1 || op == 4'h9) ? 4'b0110 :
               (op == 4'hc)               ? 4'b1110 :
               (op == 4'he)               ? 4'b0100 :
               (op == 4'hf)               ? 4'b0101 : 4'b1010;
    endfunction
    function automatic logic [3:0] cond_zc_of(input logic [3:0] c);
        return (c == 4'd0)                ? 4'b1100 :
               (c == 4'd1 || c == 4'd12 || c == 4'd13) ? 4'b0011 :
               (c == 4'd2)                ? 4'b1010 :
               (c == 4'd3)                ? 4'b0101 :
               (c == 4'd8)                ? 4'b0010 :
               (c == 4'd9)                ? 4'b1101 :
               (c == 4'd15)               ? 4'b0000 : 4'b1111;
    endfunction
    function automatic logic [3:0] cond_nv_of(input logic [3:0] c);
        return (c == 4'd4)                ? 4'b1100 :
               (c == 4'd5)                ? 4'b0011 :
               (c == 4'd6)                ? 4'b1010 :
               (c == 4'd7)                ? 4'b0101 :
               (c == 4'd10 || c == 4'd12 || c == 4'd13) ? 4'b1001 :
               (c == 4'd11)               ? 4'b0110 :
               (c == 4'd15)               ? 4'b0000 : 4'b1111;
    endfunction
    wire [3:0] s_eff_op = (i_kind == MEM) ? (i_instruction[23] ? 4'd4 : 4'd2) :
                          ((i_kind == BLOCK || i_kind == SUFFIX) ? 4'd4 : i_instruction[24:21]);
    wire s_set_flags = i_instruction[20] || (i_kind == DP && i_instruction[24:23] == 2'b10);
    wire s_dp_flags  = i_kind == DP && s_set_flags && (!planned_writes[0] || i_dest[0] != 15);
    wire s_agu_sub = i_kind == MEM && !i_instruction[23];
    wire s_agu_pre = (i_kind == MEM && i_instruction[24]) || i_kind == BLOCK;
    wire s_pass_lw_nxt = (((i_kind == MEM || i_kind == BLOCK || i_kind == SWP) && (i_kind == SWP || i_instruction[20])) ||
                          (i_kind == CP && i_instruction[20])) && !i_fault && i_dest[0] != 15;
    logic [1:0] s_pass_w0_nxt;
    always_comb begin
        logic [1:0] wc;
        wc = planned_writes & {i_dest[1] != 15, i_dest[0] != 15} & {2{!i_fault}};
        if (i_kind == MEM && s_pass_lw_nxt && i_dest[0] == i_dest[1]) wc[1] = 1'b0;
        s_pass_w0_nxt = wc | {1'b0, s_pass_lw_nxt};
    end
    // Separate static instruction-decoded right-alt from late port-C/return repair
    // so s_ret1_override drives only the final 2:1 mux right before a.right / a_agu_addend_ff.
    logic [31:0] s_static_alt;
    logic        s_static_use_alt;
    always_comb begin
        s_static_use_alt = 1'b0;
        s_static_alt     = 32'd0;
        if (i_kind == MEM) begin
            if (i_instruction[27:26] == 1 && !i_instruction[25]) begin s_static_use_alt = 1'b1; s_static_alt = {20'd0, i_instruction[11:0]}; end
            if (i_instruction[27:26] == 0 && i_instruction[22])  begin s_static_use_alt = 1'b1; s_static_alt = {24'd0, i_instruction[11:8], i_instruction[3:0]}; end
        end
        if (i_kind == BLOCK) begin s_static_use_alt = 1'b1; s_static_alt = {{24{i_offset[7]}}, i_offset}; end
        if (i_kind == BX || i_kind == SWP) begin s_static_use_alt = 1'b1; s_static_alt = operand[1]; end
        if (i_kind == SUFFIX) begin s_static_use_alt = 1'b1; s_static_alt = {20'd0, i_instruction[10:0], 1'b0}; end
    end
    // When !(|i_forward_match[src]), s_wait[src] === s_pend_raw[src] identically,
    // keeping o_hit_ok_short / o_live_trust completely out of s_ret1_override and operand repair.
    (* keep, maxfan = 16 *) logic [1:0] s_ret1_ovr_rep;
    always_comb for (int g = 0; g < 2; g++)
        s_ret1_ovr_rep[g] = i_used[1] && !i_early[1] && s_pend_raw[1] && !(|i_forward_match[1]) && (|s_return_match[1]);
    (* keep *) wire [31:0] right_nonrot = s_ret1_ovr_rep[0] ?
        (s_return_match[1][1] ? i_return_data[1] : i_return_data[0]) : s_static_alt;
    (* keep *) wire [31:0] agu_nonrot = !s_agu_pre ? 32'd0 :
        ((s_ret1_ovr_rep[1] ? (s_return_match[1][1] ? i_return_data[1] : i_return_data[0]) : s_static_alt) ^ {32{s_agu_sub}});
    (* keep, maxfan = 16 *) wire use_right_nonrot = s_ret1_ovr_rep[0] || s_static_use_alt;
    (* keep, maxfan = 16 *) wire use_agu_nonrot   = !s_agu_pre || s_ret1_ovr_rep[1] || s_static_use_alt;
    // Capacity-only load select (!a_valid || finish === space) computed directly
    // from (i_load_hit, a.self_dep, i_load_trust, space_if_hit, space_nohit) in 1 LUT
    // per group instead of traversing fanout-116 finish.
    (* keep, maxfan = 12 *) wire a_load_s_l    = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 12 *) wire a_load_s_lagu = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 12 *) wire a_load_s_r    = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 12 *) wire a_load_s_sp   = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 12 *) wire a_load_s_st   = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 12 *) wire a_load_s_mul  = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 12 *) wire a_load_s_agu  = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 12 *) wire a_load_s_take = (i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit;
    (* keep, maxfan = 16 *) logic [1:0] s_ret0_sel, s_ret0_agu_sel, s_ret2_sel, s_ret3_sel;
    wire [31:0] s_ret0_word = s_return_match[0][1] ? i_return_data[1] : i_return_data[0];
    wire [31:0] s_ret2_word = s_return_match[2][1] ? i_return_data[1] : i_return_data[0];
    wire [31:0] s_ret3_word = s_return_match[3][1] ? i_return_data[1] : i_return_data[0];
    (* keep *) logic [31:0] a_left_hold, a_right_hold, a_special_hold, a_store_hold;
    always_comb begin
        for (int g = 0; g < 2; g++) begin
            s_ret0_sel[g]     = i_used[0] && !i_early[0] && s_pend_raw[0] && !(|i_forward_match[0]) && (|s_return_match[0]);
            s_ret0_agu_sel[g] = i_used[0] && !i_early[0] && s_pend_raw[0] && !(|i_forward_match[0]) && (|s_return_match[0]);
            s_ret2_sel[g]     = i_used[2] && !i_early[2] && s_pend_raw[2] && !(|i_forward_match[2]) && (|s_return_match[2]);
            s_ret3_sel[g]     = i_used[3] && !i_early[3] && s_pend_raw[3] && !(|i_forward_match[3]) && (|s_return_match[3]);
        end
        a_left_hold    = (a_wait[0]&&!(|a.late[0])&&(|a_return_match[0])) ?
                         (a_return_match[0][1] ? i_return_data[1] : i_return_data[0]) : left_a;
        a_right_hold   = (a_wait[1]&&!(|a.late[1])&&(|a_return_match[1])) ?
                         (a_return_match[1][1] ? i_return_data[1] : i_return_data[0]) : right_a;
        a_special_hold = (a_wait[2]&&!(|a.late[2])&&(|a_return_match[2])) ?
                         (a_return_match[2][1] ? i_return_data[1] : i_return_data[0]) : special_a;
        a_store_hold   = (a_wait[3]&&!(|a.late[3])&&(|a_return_match[3])) ?
                         (a_return_match[3][1] ? i_return_data[1] : i_return_data[0]) : store_a;
    end
    // Both shifted_main(_agu) and shifted_w(_agu) enter a single 5-input half-ALM LUT
    // packed 2-per-ALM directly on |d (with ^ s_agu_sub absorbed inside u_rotate_xor).
    (* keep *) wire [31:0] right_early    = !a_load_s_r ? a_right_hold : (use_right_nonrot ? right_nonrot : shifted_own);
    (* keep, maxfan = 12 *) wire right_sel_main = a_load_s_r && !use_right_nonrot && !use_rot_w && !use_rot_own;
    (* keep, maxfan = 12 *) wire right_sel_w    = a_load_s_r && !use_right_nonrot &&  use_rot_w;
    (* keep *) logic [31:0] a_left_d, a_left_agu_d, a_special_d, a_store_d;
    (* keep *) logic [32:0] a_mul_special_d;
    (* keep *) wire        mul_r_sign_en  = a_load_s_mul ? (i_kind == MULL && i_instruction[22]) : (a.kind == MULL && a.ins[22]);
    (* keep *) wire        mul_sp_sign_en = a_load_s_mul ? (i_kind == MULL && i_instruction[22]) : (a.kind == MULL && a.ins[22]);
    always_comb begin
        for (int g = 0; g < 2; g++) begin
            a_left_d[g*16 +: 16]        = a_load_s_l    ? (s_ret0_sel[g]     ? s_ret0_word[g*16 +: 16] : operand[0][g*16 +: 16]) : a_left_hold[g*16 +: 16];
            a_left_agu_d[g*16 +: 16]    = a_load_s_lagu ? (s_ret0_agu_sel[g] ? s_ret0_word[g*16 +: 16] : operand[0][g*16 +: 16]) : a_left_hold[g*16 +: 16];
            a_special_d[g*16 +: 16]     = a_load_s_sp   ? (s_ret2_sel[g]     ? s_ret2_word[g*16 +: 16] : operand[2][g*16 +: 16]) : a_special_hold[g*16 +: 16];
            a_store_d[g*16 +: 16]       = a_load_s_st   ? (s_ret3_sel[g]     ? s_ret3_word[g*16 +: 16] : operand[3][g*16 +: 16]) : a_store_hold[g*16 +: 16];
            a_mul_special_d[g*16 +: 16] = a_load_s_mul  ? (s_ret2_sel[g]     ? s_ret2_word[g*16 +: 16] : operand[2][g*16 +: 16]) : a_special_hold[g*16 +: 16];
        end
        a_mul_special_d[32] = mul_sp_sign_en && (a_load_s_mul ? (s_ret2_sel[1] ? s_ret2_word[31] : operand[2][31]) : a_special_hold[31]);
    end
    (* keep *) wire [31:0] a_right_d      = right_sel_main ? shifted_main : (right_sel_w ? shifted_w : right_early);
    (* keep *) wire [32:0] a_mul_right_d  = {mul_r_sign_en && (right_sel_main ? shifted_main[31] : (right_sel_w ? shifted_w[31] : right_early[31])),
                                             right_sel_main ? shifted_main : (right_sel_w ? shifted_w : right_early)};
    (* keep *) wire [31:0] agu_early       = !a_load_s_agu ? a_agu_addend_ff : (use_agu_nonrot ? agu_nonrot : shifted_own_agu);
    (* keep, maxfan = 12 *) wire agu_sel_main = a_load_s_agu && !use_agu_nonrot && !use_rot_w && !use_rot_own;
    (* keep, maxfan = 12 *) wire agu_sel_w    = a_load_s_agu && !use_agu_nonrot &&  use_rot_w;
    (* keep *) wire [31:0] a_agu_addend_d  = agu_sel_main ? shifted_main_agu : (agu_sel_w ? shifted_w_agu : agu_early);
    // Fold (a_load_s_take, df_take, accept_df0/1, hold_df0/1) = 6 inputs into a single
    // 6-LUT per destination flop with zero shared intermediate LUTs.
    (* keep *) wire [3:0][5:0] a_take_d = a_load_s_take ? (df_take ? take_accept_df1 : take_accept_df0) :
                                                          (df_take ? take_hold_df1   : take_hold_df0);
    (* keep *) logic [3:0][3:0][5:0] a_take_b_d;
    (* keep *) logic [3:0][1:0][5:0] a_take_alu_d;
    (* keep *) logic [3:0][1:0][5:0] a_take_mac_d;
    always_comb for (int q = 0; q < 4; q++) begin
        a_take_b_d[q]   = a_load_s_take ? (df_take ? take_accept_df1 : take_accept_df0) :
                                          (df_take ? take_hold_df1   : take_hold_df0);
        a_take_alu_d[q] = a_load_s_take ? (df_take ? {take_accept_df1[1], take_accept_df1[0]} : {take_accept_df0[1], take_accept_df0[0]}) :
                                          (df_take ? {take_hold_df1[1],   take_hold_df1[0]}   : {take_hold_df0[1],   take_hold_df0[0]});
        a_take_mac_d[q] = a_load_s_take ? (df_take ? {take_accept_df1[3], take_accept_df1[0]} : {take_accept_df0[3], take_accept_df0[0]}) :
                                          (df_take ? {take_hold_df1[3],   take_hold_df1[0]}   : {take_hold_df0[3],   take_hold_df0[0]});
    end
    // Shannon-expand flags[2] / flags_cond_ff[2] wrt (mac_lo_all/mac_hi_all, alu_*_zero)
    // with separate D-wires so both flags[2] and flags_cond_ff[2] pack on |d (zero asdata).
    (* keep *) wire flags_take_cpsr = i_reset || i_flush || (i_flags_refresh && !finish);
    (* keep *) wire flags_take_fin  = !i_reset && !i_flush && finish;
    (* keep *) wire take_arith_z_ff = !i_reset && !i_flush && finish && take_arith_z;
    (* keep *) wire take_logic_z_ff = !i_reset && !i_flush && finish && !take_arith_z && take_logic_z;
    (* keep *) wire take_mac_z_ff   = !i_reset && !i_flush && finish && !take_arith_z && !take_logic_z && (take_mac32_z || take_mac64_z);
    (* keep *) wire mac_need_hi     = !take_mac32_z;
    (* keep *) wire flags_z_base    = flags_take_cpsr ? i_cpsr[30] : (finish ? non_mac_z : flags[2]);
    (* keep *) wire flags_z_alu_mux = take_arith_z_ff ? alu_arith_zero : (take_logic_z_ff ? alu_logic_zero : flags_z_base);
    (* keep *) wire [3:0] flags_d_main = {
        flags_take_cpsr ? i_cpsr[31] : (flags_take_fin ? next_flags[3] : flags[3]),
        take_mac_z_ff   ? (mac_lo_all && (!mac_need_hi || mac_hi_all)) : flags_z_alu_mux,
        flags_take_cpsr ? i_cpsr[29] : (flags_take_fin ? next_flags[1] : flags[1]),
        flags_take_cpsr ? i_cpsr[28] : (flags_take_fin ? next_flags[0] : flags[0])
    };
    (* keep *) wire flags_c_agu_d = flags_take_cpsr ? i_cpsr[29] : (flags_take_fin ? next_flags[1] : flags_c_agu_ff);
    (* keep *) wire [3:0] flags_d_cond = {
        flags_take_cpsr ? i_cpsr[31] : (flags_take_fin ? next_flags[3] : flags_cond_ff[3]),
        take_mac_z_ff   ? (mac_lo_all && (!mac_need_hi || mac_hi_all)) : flags_z_alu_mux,
        flags_take_cpsr ? i_cpsr[29] : (flags_take_fin ? next_flags[1] : flags_cond_ff[1]),
        flags_take_cpsr ? i_cpsr[28] : (flags_take_fin ? next_flags[0] : flags_cond_ff[0])
    };
    wire bx_kill_wp = condition_pass && a.dest[0] == 15 &&
                      (a.writes[0] || ((a.kind == MEM || a.kind == BLOCK) && a.ins[20]));
    (* keep *) wire bx_redir_en  = !i_reset && !i_flush && finish && a.kind == BX && condition_pass && !a.fault && !bx_kill_wp;
    (* keep *) wire non_bx_redir = !i_reset && !i_flush && finish && !(a.kind == BX && condition_pass) && wrong_prediction;
    wire o_redirect_d = bx_redir_en ? (!a.predicted || !(bx_m_lo || bx_m_hi)) : non_bx_redir;
    // PAYLOAD_FREE: a flush resets the control and valid state only (the
    // block below); the payload (A's record, the held operands, the
    // multiplier partials, the redirect/BTB fields) loads as it would
    // without the flush, and every reader of it is gated by a valid bit.
    always_ff @(posedge i_clk)begin
        flags<=flags_d_main;flags_cond_ff<=flags_d_cond;flags_c_agu_ff<=flags_c_agu_d;
        o_redirect<=o_redirect_d;
        if(i_reset)begin
            a_valid<=0;holding<=0;holding_rep<=0;prepared<=0;use_held_shift_ff<=3'b000;s_pending<=0;multiply_accumulate<=0;multiply_product_ready<=0;a_mul_busy_ff<=0;
            o_btb_pc<=0;o_btb_thumb<=0;
            o_btb_update<=0;o_btb_taken<=0;o_btb_hit<=0;o_btb_target<=0;o_btb_state<=0;o_btb_kind<=0;
            interrupt_mask<=i_cpsr[7:6];o_serial_continue<=0;a<=a_t'(0);a_agu_cin_ff<=0;
            a_alu_arith_ff<=1'b0;a_alu_tt_ff<=4'b1000;a_cond_tt_zc<=4'b1100;a_cond_tt_nv<=4'b1111;a_cond_inv<=1'b0;a_ocond_tt_zc<=4'b1100;a_ocond_inv<=1'b0;
            a_is_mull_ff<=1'b0;a_is_mem_ff<=1'b0;a_is_blk_ff<=1'b0;a_use_non_alu0_ff<=1'b0;a_res0_sel_ff<=2'd2;
            o_a_pass_w0<=2'b00;o_a_pass_lw<=1'b0;a_is_load_ff<=1'b0;o_a_load_spec<=1'b0;
            held<=0;held_amount<=0;held_rot<=0;block_base<=0;block_base_agu_ff<=0;
            product_saved<=0;
            o_redirect_thumb<=0;o_redirect_target<=0;
            o_redirect_link<=0;o_redirect_pointer<=0;o_redirect_count<=0;o_redirect_action<=0;
        end else begin
            o_btb_update<=0;o_serial_continue<=0;
            interrupt_mask<=next_interrupt_mask;
            if(i_valid)begin
                held<=operand;
                // A retired return is older than every live M/W match. It
                // may repair only an operand whose live producer has left.
                for(int src=0;src<4;src++)for(int port=0;port<2;port++)
                    if(((holding?s_pending[src]:i_pending[src]))&&
                        !(|i_forward_match[src])&&s_return_match[src][port])
                        held[src]<=i_return_data[port];
            end
            if(i_valid&&!accept)begin
                holding<=1;holding_rep<=3'b111;s_pending<=s_wait;
                for(int src=0;src<4;src++)for(int port=0;port<2;port++)
                    if(s_pend_raw[src]&&!(|i_forward_match[src])&&s_return_match[src][port])s_pending[src]<=0;
            end
            if(i_valid&&i_admit&&space&&!i_load_wait&&!(|(s_wait&i_early))&&i_reg_shift&&!prepared)begin
                prepared<=1;use_held_shift_ff<=3'b111;
            end
            if(i_valid&&!prepared)begin
                if(i_reg_shift)begin held_amount<=operand[2][7:0];held_rot<=shift_type==0?5'(-operand[2][4:0]):operand[2][4:0];end
            end
            if(a_valid)begin
                a.pending<=a_wait;
                for(int src=0;src<4;src++)for(int port=0;port<2;port++)
                    if(a_wait[src]&&!(|a.late[src])&&a_return_match[src][port])
                        a.pending[src]<=0;
                for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)
                    a.late[src][prod][lane]<=late_hold[src][prod][lane];
            end
            // BTB_FREE: what a finishing branch trains the predictor with.
            if(a_valid)begin
                o_btb_pc<=a.pc;o_btb_thumb<=a.thumb;
                o_btb_taken<=condition_pass;o_btb_hit<=a.pred_hit;o_btb_state<=a.pred_state;
                o_btb_target<=a.kind==BX?{right_a[31:2],right_a[1]&right_a[0],right_a[0]}:{a.target[31:1],a.thumb};
                o_btb_kind<=a.kind==SUFFIX||(a.kind==BR&&a.ins[24])?2'd1:
                    a.kind==BX&&a.ins[3:0]==14?2'd2:2'd0;
            end
            if(product_phase)begin
                multiply_product_ready<=1;
                a_mul_busy_ff<=a.ins[21];
            end
            if(mac_phase)begin product_saved<=product;multiply_accumulate<=1;a_mul_busy_ff<=0;end
            if(finish)begin
                a_valid<=0;o_a_pass_w0<=2'b00;o_a_pass_lw<=1'b0;a_mul_busy_ff<=0;
                o_serial_continue<=a.kind==MSR&&!a.ins[22]&&a.ins[16]&&msr_same_mode&&!a.fault;
                if(a.kind==BLOCK&&a.first)begin block_base<=left_a;block_base_agu_ff<=left_a;end
                o_btb_update<=(a.kind==BR||a.kind==BX||(a.kind==SUFFIX&&a.direct))&&!a.fault;
                o_redirect_target<={actual_target[31:1],1'b0};o_redirect_thumb<=actual_thumb;
                o_redirect_link<={a.next_pc[31:1],a.thumb};
                o_redirect_pointer<=a.ras_pointer;o_redirect_count<=a.ras_count;
                o_redirect_action<=condition_pass&&a.kind==BR&&a.ins[24]?2'd1:
                    condition_pass&&a.kind==BX&&a.ins[3:0]==14?2'd2:2'd0;
            end
            if(accept)begin
                a_valid<=1;holding<=0;holding_rep<=0;prepared<=0;use_held_shift_ff<=3'b000;s_pending<=0;multiply_accumulate<=0;multiply_product_ready<=0;
                a_mul_busy_ff<=(i_kind==MUL||i_kind==MULL);
                a.pc<=i_pc;a.ins<=i_instruction;a.next_pc<=i_next_pc;a.target<=i_branch_target;
                a.pred_target<=i_pred_target;a.cpsr_low<={i_cpsr[27:8],interrupt_mask,i_cpsr[5:0]};a.kind<=i_kind;a.condition<=i_condition;
                a.thumb<=i_thumb;a.fault<=i_fault;a.first<=i_first;a.last<=i_last;
                a.direct<=i_direct;a.predicted<=i_predicted;a.match_taken<=i_match_taken;
                a.match_fallthrough<=i_match_fallthrough;a.pred_hit<=i_pred_hit;a.pred_state<=i_pred_state;a.ras_pointer<=i_ras_pointer;a.ras_count<=i_ras_count;
                a.spsr_tag<=i_tag[2];a.self_dep<=i_self_dep;a.dest<=i_dest;a.writes<=planned_writes;
                o_a_pass_w0<=s_pass_w0_nxt;o_a_pass_lw<=s_pass_lw_nxt;
                a_is_load_ff<=!i_fault&&((i_kind==MEM||i_kind==BLOCK)?i_instruction[20]:i_kind==SWP||(i_kind==CP&&i_instruction[20]&&i_dest[0]!=15));
                o_a_load_spec<=(i_kind==MEM||(i_kind==BLOCK&&i_last))&&i_dest[0]!=15;
                a_is_mull_ff<=(i_kind==MULL);
                a_is_mem_ff<=(i_kind==MEM);
                a_is_blk_ff<=(i_kind==BLOCK);
                a_use_non_alu0_ff<=(i_kind==MRS||i_kind==BR||i_kind==SUFFIX||i_kind==PREFIX||i_kind==MUL||i_kind==MULL);
                a_res0_sel_ff<=(i_kind==MRS)?2'd0:((i_kind==BR||i_kind==SUFFIX||i_kind==PREFIX)?2'd1:2'd2);
                a_static_res0_ff<=(i_kind==PREFIX)?i_branch_target:{i_next_pc[31:1],i_thumb};
                a.cpsr_read<=tag_psr[2];
                a.op<=i_instruction[24:21];a.set_flags<=s_set_flags;
                a_alu_arith_ff<=is_arith_op(s_eff_op);
                a_alu_tt_ff<=logic_tt_of(s_eff_op);
                a_cond_tt_zc<=cond_zc_of(i_condition);
                a_cond_tt_nv<=cond_nv_of(i_condition);
                a_cond_inv<=(i_condition==4'd13);
                a_ocond_tt_zc<=i_fault?4'b0000:cond_zc_of(i_condition);
                a_ocond_inv<=!i_fault&&(i_condition==4'd13);
                a.agu_sub<=s_agu_sub;
                a.agu_pre<=s_agu_pre;
                a_agu_cin_ff<=s_agu_pre&&s_agu_sub;
                a.f_dp_arith<=s_dp_flags&&is_arith_op(i_instruction[24:21]);
                a.f_dp_logic<=s_dp_flags&&!is_arith_op(i_instruction[24:21]);
                a.f_mul32<=i_kind==MUL&&i_instruction[20];
                a.f_mul64<=i_kind==MULL&&i_instruction[20];
                a.f_msr<=i_kind==MSR&&!i_instruction[22]&&i_instruction[19];
                a.shift_carry<=shift_carry;a.carry_preserve<=carry_preserve;a.rrx<=rrx;a.wb_offset<=i_writeback_offset;
                a.tag<=i_tag;
                for(int src=0;src<4;src++)begin
                    a.pending[src]<=a_pend_accept[src];
                    a.late_used[src]<=i_used[src]&&!i_early[src]&&!tag_pc[src]&&!tag_psr[src];
                    for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)
                        a.late[src][prod][lane]<=late_accept[src][prod][lane];
                end
                if(i_kind==MEM)begin
                    a.op<=i_instruction[23]?4'd4:4'd2;a.rrx<=rrx;
                    if(i_instruction[27:26]==1&&!i_instruction[25])a.rrx<=0;
                    if(i_instruction[27:26]==0&&i_instruction[22])a.rrx<=0;
                end
                if(i_kind==BLOCK)begin
                    a.op<=4;a.rrx<=0;
                end
                if(i_kind==BX||i_kind==SWP)a.rrx<=0;
                if(i_kind==SUFFIX)begin a.op<=4;a.rrx<=0;end
                for(int src=0;src<4;src++)begin
                    for(int port=0;port<2;port++)
                        if(i_used[src]&&!i_early[src]&&s_pend_raw[src]&&!(|i_forward_match[src])&&s_return_match[src][port])
                            a.pending[src]<=0;
                end
            end
            if(o_redirect)begin a_valid<=0;o_a_pass_w0<=2'b00;o_a_pass_lw<=1'b0;holding<=0;holding_rep<=0;prepared<=0;use_held_shift_ff<=3'b000;end
            if(i_flush)begin
                a_valid<=0;o_a_pass_w0<=2'b00;o_a_pass_lw<=1'b0;holding<=0;holding_rep<=0;prepared<=0;use_held_shift_ff<=3'b000;s_pending<=0;multiply_accumulate<=0;multiply_product_ready<=0;
                o_btb_update<=0;o_serial_continue<=0;
                interrupt_mask<=i_cpsr[7:6];
                if (cond_unused) ;
            end
        end
        a_left_ff        <= a_left_d;
        a_left_agu_ff    <= a_left_agu_d;
        a_right_ff       <= a_right_d;
        a_special_ff     <= a_special_d;
        a_store_ff       <= a_store_d;
        a_mul_right_ff   <= a_mul_right_d;
        a_mul_special_ff <= a_mul_special_d;
        a_agu_addend_ff  <= a_agu_addend_d;
        a_take           <= a_take_d;
        a_take_b         <= a_take_b_d;
        a_take_alu       <= a_take_alu_d;
        a_take_mac       <= a_take_mac_d;
    end
endmodule
