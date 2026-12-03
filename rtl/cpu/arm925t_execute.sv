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
    input logic i_load_wait_hit,i_load_wait_nohit,
    input logic i_flags_refresh,
    output logic o_serial_continue,
    input logic [3:0] i_pending,
    input logic [1:0] i_load_owner,i_next_load_owner,
    input logic i_next_w_load_writer,
    input logic i_load_hit,
    // i_load_trust: the cache accepts W's short hit now (not a departing
    // line, not the fill-end clock). i_self_dep: the S record writes a
    // register it reads; only such a writer needs the accepted hit.
    input logic i_load_trust,i_self_dep,
    input logic [63:0] i_return_select, // Registered background port C.
    input logic i_return_next_valid,i_return_ready,
    input logic [5:0] i_return_next_tag,
    input logic [3:0] i_return_s_match,
    input logic [1:0][31:0] i_return_data,
    input logic [31:0] i_cpsr,
    input logic i_valid,
    output logic o_ready,
    output logic o_ready_payload,   // o_ready without the flush and A's redirect (decode's payload enables)
    input logic [31:0] i_pc,i_instruction,i_pc_base,i_next_pc,
    input logic i_thumb,i_fault,i_force_align,i_reg_shift,i_first,i_last,
    input logic [18:0] i_shift_pre,   // SHIFT_PRE: {type, amount, rotate amount, register};
                                      // [18:16] operand 1 immediate / PC / PSR (OP1_PRE)
    input logic [3:0] i_kind,i_condition,
    input logic [1:0] i_writes,   // WRITES_PRE: decode's issued.writes
    input logic [3:0][1:0] i_tag_class,   // TAG_PRE: {i_tag==17, i_tag==15} per source
    input logic [3:0][5:0] i_tag,
    input logic [3:0] i_used,i_early,
    input logic [3:0][1:0][1:0] i_forward_match,
    input logic [3:0][4:0] i_forward_grant,
    input logic [1:0][1:0][5:0] i_next_tag, i_advance_tag,
    input logic i_next_advance,
    input logic [1:0][5:0] i_advance_a_tag,i_advance_skid_tag,
    input logic i_advance_skid,
    input logic [1:0][1:0] i_next_write,
    input logic [1:0][1:0] i_next_write_hold,   // LATE_HOLD_STATIC: i_next_write if A stays
    input logic [3:0][31:0] i_value,
    input logic [1:0][5:0] i_dest,
    input logic signed [7:0] i_offset,i_writeback_offset,
    input logic [31:0] i_branch_target,i_pred_target,
    input logic i_direct,i_predicted,i_match_taken,i_match_fallthrough,i_pred_hit,
    input logic [1:0] i_pred_state,
    input logic [2:0] i_ras_pointer,
    input logic [3:0] i_ras_count,
    input logic [1:0][1:0][31:0] i_mw_value,
    input logic [31:0] i_w_load_data,i_w_alu_data,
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
    output logic [31:0] o_address,o_store_data,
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
    output logic o_shift_wait,o_multiply_wait,
    output logic o_a_load,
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
        logic [31:0] left,right,store_data,special;
        logic [3:0] op;
        logic set_flags,shift_carry,carry_preserve,rrx,cpsr_read;
        logic [3:0][1:0][1:0] late;
        logic [3:0][5:0] tag;
        logic [3:0] late_used,pending;
        logic self_dep;
        logic signed [7:0] wb_offset;
        logic [3:0][5:0] take;             // FREE_SELECT: one-hot late selects (take_of)
    } a_t;
    (* dont_retime *) a_t a;
    (* dont_retime *) logic a_valid,prepared,holding,multiply_product_ready;
    (* dont_retime *) logic [3:0] flags;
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
    logic [3:0][31:0] forwarded,operand;
    (* dont_retime *) logic [3:0] s_pending;
    logic [3:0] s_wait,a_wait;
    (* dont_retime *) logic [3:0] return_a_match;
    logic [3:0][1:0] s_return_match,a_return_match;
    // A writer of a register it reads passes D2 behind an older pending
    // load of that register only because it waits for that load's data.
    // It must not take a short-hit word the cache has not accepted: that
    // load can still miss, and its background return would then overwrite
    // this younger writer. Other readers may take the word (the departing
    // line's current data); the return rewrites the same value.
    wire s_load_hit=i_load_hit&&(!i_self_dep||i_load_trust);
    wire a_load_hit=i_load_hit&&(!a.self_dep||i_load_trust);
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
        s_return_match[src]={i_return_select[{26'd0,i_tag[src]}],i_return_ready&&i_return_s_match[src]};
        a_return_match[src]={i_return_select[{26'd0,a.tag[src]}],i_return_ready&&return_a_match[src]};
    end

    // M is younger than W. Resolve the live producer first, then admit
    // against the two possible outcomes of W's short response.
    function automatic logic [7:0] wait_sources(
        input logic [3:0] pending,
        input logic [3:0][1:0][1:0] match_bits,
        input logic [1:0] load_owner
    );
        logic [3:0] always_wait, wait_for_w;
        always_wait=pending;
        wait_for_w=0;
        for (int src=0;src<4;src++) begin
            if (|match_bits[src][0])
                always_wait[src]=match_bits[src][0][0]&&load_owner[0];
            else if (|match_bits[src][1]) begin
                always_wait[src]=0;
                wait_for_w[src]=match_bits[src][1][0]&&load_owner[1];
            end
        end
        return {always_wait,wait_for_w};
    endfunction
    wire [3:0] s_wait_always,s_wait_for_w,a_wait_always,a_wait_for_w;
    assign {s_wait_always,s_wait_for_w}=wait_sources(holding?s_pending:i_pending,i_forward_match,i_load_owner);
    assign {a_wait_always,a_wait_for_w}=wait_sources(a.pending,a.late,i_load_owner);
    assign s_wait=s_wait_always|(s_wait_for_w&{4{!s_load_hit}});
    assign a_wait=a_wait_always|(a_wait_for_w&{4{!a_load_hit}});
    wire [3:0] a_wait_nohit=a_wait_always|a_wait_for_w;
    logic [31:0] shifted;
    logic [7:0] shift_amount;
    logic [1:0] shift_type;
    logic [4:0] shift_rot;
    logic shift_register,shift_carry,carry_preserve,rrx;
    logic [31:0] left_a,right_a,store_a,special_a,alu_result;
    logic [3:0] alu_flags,next_flags;
    logic condition_pass,finish,accept,product_phase,will_write_flags;
    logic [1:0] planned_writes;
    logic [63:0] product,mac_result,mult_result;
    logic [31:0] actual_target;
    logic actual_thumb,wrong_prediction;
    wire unused=&{1'b0,i_cpsr[27:0],i_used[2],i_mw_tag,i_mw_valid,CP,UND,SWI,actual_target[0]};
    arm925t_forward u_forward(.i_value(holding?held:i_value),.i_grant(i_forward_grant),
        .i_producer_value(i_mw_value),.o_value(forwarded));
    logic [3:0] tag_pc,tag_psr;
    // W's auxiliary lane can be the result of base writeback or a multiply.
    // Prepare that count through the held path and keep it off the fast shifter.
    wire [4:0] rs_grant=i_forward_grant[2];
    wire late_w_aux_rs=rs_grant[2]&&!(|i_forward_match[2][0]);
    wire [7:0] fast_rs=(i_mw_value[0][1][7:0]&{8{rs_grant[0]}})|
        (i_mw_value[0][0][7:0]&{8{rs_grant[1]}})|
        (i_mw_value[1][0][7:0]&{8{rs_grant[3]}})|
        ((holding?held[2][7:0]:i_value[2][7:0])&{8{rs_grant[4]}});
    wire direct_reg_eligible=i_reg_shift&&i_kind==DP&&!i_thumb&&!prepared&&
        i_early[2]&&!tag_pc[2]&&!tag_psr[2]&&!late_w_aux_rs;
    wire direct_reg_shift=direct_reg_eligible&&!s_wait[2];
    always_comb for(int s=0;s<4;s++)begin
        tag_pc[s]=i_tag_class[s][0];
        tag_psr[s]=i_tag_class[s][1];
    end
    always_comb begin
        operand=forwarded;
        for(int s=0;s<4;s++)begin
            if(tag_pc[s])begin
                operand[s]=i_pc_base;
                if((i_reg_shift&&s<2)||(s==3&&!i_thumb))operand[s]=i_pc_base+32'd4;
                if(s==0&&i_force_align)operand[s]={i_pc_base[31:2],2'b0};
            end
            if(tag_psr[s])operand[s]={flags,i_cpsr[27:8],interrupt_mask,i_cpsr[5:0]};
        end
        // SHIFT_PRE: the shifter's controls come from decode's registers; a
        // prepared register shift takes the amount held on its prepare clock.
        shift_type=i_shift_pre[15:14];shift_register=i_shift_pre[0];
        shift_amount=prepared&&i_reg_shift?held_amount:i_shift_pre[13:6];
        shift_rot=prepared&&i_reg_shift?held_rot:i_shift_pre[5:1];
        if(direct_reg_shift)begin
            shift_amount=fast_rs;
            shift_rot=shift_type==0?5'(-fast_rs[4:0]):fast_rs[4:0];
        end
    end
    // W_ROTATE: route the load word directly to its rotator, before the
    // W load/ALU selection. W's ALU result joins the ordinary operand
    // mux; the registered load-owner bit selects the finished rotation.
    logic [31:0] operand1_nw,shift_input_nw;
    wire [4:0] grant1=i_forward_grant[1];
    // OP1_PRE: decode's registered class bits instead of S's compares.
    wire op1_imm=i_shift_pre[18];
    wire op1_pc=i_shift_pre[17];
    wire op1_psr=i_shift_pre[16];
    wire w_take=i_load_owner[1]&&grant1[3]&&!op1_pc&&!op1_psr&&!op1_imm;
    always_comb begin
        operand1_nw=(i_mw_value[0][1]&{32{grant1[0]}})|(i_mw_value[0][0]&{32{grant1[1]}})|
            (i_mw_value[1][1]&{32{grant1[2]}})|(i_w_alu_data&{32{grant1[3]&&!i_load_owner[1]}})|
            ((holding?held[1]:i_value[1])&{32{grant1[4]}});
        if(op1_pc)operand1_nw=i_reg_shift?i_pc_base+32'd4:i_pc_base;
        if(op1_psr)operand1_nw={flags,i_cpsr[27:8],interrupt_mask,i_cpsr[5:0]};
        shift_input_nw=operand1_nw;
        if(op1_imm)shift_input_nw={24'd0,i_instruction[7:0]};
    end
    logic [31:0] shifted_main,shifted_w;
    logic carry_main,preserve_main,rrx_main,carry_w,preserve_w,rrx_w;
    arm925t_rotate u_rotate(.i_value(shift_input_nw),.i_amount(shift_amount),.i_type(shift_type),.i_rot(shift_rot),
        .i_register(shift_register),.i_carry(1'b0),.o_value(shifted_main),
        .o_carry(carry_main),.o_preserve(preserve_main),.o_rrx(rrx_main));
    arm925t_rotate u_rotate_w(.i_value(i_w_load_data),.i_amount(shift_amount),.i_type(shift_type),.i_rot(shift_rot),
        .i_register(shift_register),.i_carry(1'b0),.o_value(shifted_w),
        .o_carry(carry_w),.o_preserve(preserve_w),.o_rrx(rrx_w));
    assign shifted=w_take?shifted_w:shifted_main;
    assign shift_carry=w_take?carry_w:carry_main;
    assign carry_preserve=w_take?preserve_w:preserve_main;
    assign rrx=w_take?rrx_w:rrx_main;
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
    // Select W's word at the A operand edge, alongside the other grants.
    // The cache address no longer waits for W's data/ALU mux ahead of A.
    (* dont_retime *) logic [1:0] a_w_base_select;
    wire [31:0] w_base = (i_w_load_data & {32{a_w_base_select[1]}}) |
                         (i_w_alu_data  & {32{a_w_base_select[0]}});
    always_comb begin
        late_own={a.store_data,a.special,a.right,a.left};
        for(int src=0;src<4;src++)
            late_value[src]=({32{a.take[src][4]}}&late_own[src])|
                (src==0 ? w_base : ({32{a.take[src][0]}}&i_mw_value[1][0]))|
                ({32{a.take[src][1]}}&i_mw_value[1][1])|({32{a.take[src][2]}}&i_mw_value[0][0])|
                ({32{a.take[src][3]}}&i_mw_value[0][1])|({32{a.take[src][5]}}&block_base);
    end
    always_comb begin
        left_a=late_value[0];right_a=late_value[1];special_a=late_value[2];store_a=late_value[3];
        if(a.rrx)right_a[31]=flags[1];
    end
    arm925t_alu u_alu(.i_a(left_a),.i_b(right_a),.i_op(a.op),.i_flags(flags),
        .i_shift_carry(a.carry_preserve?flags[1]:a.shift_carry),.o_result(alu_result),.o_flags(alu_flags));
    // Ready, unconditional SMULL can use the S/A edge. Its operands are
    // unshifted, so keep the writeback selection and bypass the barrel shifter.
    // Other multiplies still start from A's registered operands.
    wire s_needs_w=|(s_wait_for_w&i_early);
    wire a_valid_common=a_valid&&!product_phase&&!i_flush&&!o_redirect;
    wire a_ready_hit=!(|a_wait_always)&&(!(|a_wait_for_w)||!a.self_dep||i_load_trust);
    wire a_ready_nohit=!(|a_wait_nohit);
    wire a_finish_hit=a_valid_common&&a_ready_hit&&i_ready;
    wire a_finish_nohit=a_valid_common&&a_ready_nohit&&i_ready;
    wire s_admit_common=i_admit&&!i_load_wait&&!(|(s_wait_always&i_early));
    (* keep *) wire ready_if_hit=s_admit_common&&(!a_valid||a_finish_hit)&&
        (!s_needs_w||!i_self_dep||i_load_trust)&&!i_load_wait_hit;
    (* keep *) wire ready_if_nohit=s_admit_common&&(!a_valid||a_finish_nohit)&&
        !s_needs_w&&!i_load_wait_nohit;
    wire ready_before_shift=i_load_hit?ready_if_hit:ready_if_nohit;
    // An eligible direct shift already checks Rs in the early-operand mask.
    wire s_shift_ready=!(i_valid&&i_reg_shift&&!prepared&&!direct_reg_eligible);
    wire early_smull_candidate=i_valid&&!i_reg_shift&&i_kind==MULL&&
        i_instruction[22]&&!i_instruction[21]&&i_condition==4'he&&
        !i_fault&&!i_thumb&&i_early[1]&&i_early[2];
    wire launch_smull=early_smull_candidate&&ready_before_shift&&
        !i_flush&&!o_redirect&&!s_wait[1]&&!s_wait[2];
    // A's private product phase has priority. Select the speculative S
    // operands before the live cache response. Admission still qualifies
    // the DSP write, so a stall cannot overwrite an in-flight A product.
    (* keep *) wire select_smull_inputs=early_smull_candidate&&!product_phase;
    wire signed_product=a.kind==MULL&&a.ins[22];
    wire [31:0] smull_multiplicand=w_take?i_w_load_data:shift_input_nw;
    wire signed [32:0] product_left=select_smull_inputs?{smull_multiplicand[31],smull_multiplicand}:
        {signed_product&&a.right[31],a.right};
    // Resolve the early Rs grant and the product phase before the data mux.
    // M's forwarded word reaches the DSP without crossing the S/A mux.
    wire smull_rs_pc = select_smull_inputs && tag_pc[2] && !tag_psr[2];
    wire smull_rs_psr = select_smull_inputs && tag_psr[2];
    (* keep *) wire [4:0] smull_rs_grant = rs_grant & {5{select_smull_inputs && !tag_pc[2] && !tag_psr[2]}};
    wire [31:0] smull_rs = (i_mw_value[0][1] & {32{smull_rs_grant[0]}}) |
                           (i_mw_value[0][0] & {32{smull_rs_grant[1]}}) |
                           (i_mw_value[1][1] & {32{smull_rs_grant[2]}}) |
                           (i_mw_value[1][0] & {32{smull_rs_grant[3]}}) |
                           ((holding ? held[2] : i_value[2]) & {32{smull_rs_grant[4]}}) |
                           (i_pc_base & {32{smull_rs_pc}}) |
                           ({flags,i_cpsr[27:8],interrupt_mask,i_cpsr[5:0]} & {32{smull_rs_psr}});
    wire signed [32:0] product_right = {smull_rs[31],smull_rs} |
        ({signed_product && a.special[31],a.special} & {33{!select_smull_inputs}});
    // Quartus maps the complete product into the DSPs and their output flops.
    /* verilator lint_off UNUSEDSIGNAL */
    (* multstyle="dsp" *) logic signed [65:0] full_product;
    /* verilator lint_on UNUSEDSIGNAL */
    always_ff @(posedge i_clk) if(product_phase||launch_smull)
        full_product <= product_left * product_right;
    assign product=full_product[63:0];
    // The DSP result holds while A waits for an addend or for M to accept it.
    assign mac_result=product+(a.kind==MULL?{left_a,store_a}:{32'd0,store_a});
    assign mult_result=a.ins[21]?mac_result:product;
    // MUL_FAST_Z: x + y == 0 without the carry chain.
    function automatic logic zero_sum32(input logic [31:0] x,y);
        zero_sum32=(x^y)=={x[30:0]|y[30:0],1'b0};
    endfunction
    function automatic logic zero_sum64(input logic [63:0] x,y);
        zero_sum64=(x^y)=={x[62:0]|y[62:0],1'b0};
    endfunction
    wire mul_z32=a.ins[21]?zero_sum32(product[31:0],store_a):product[31:0]==0;
    wire mul_z64=a.ins[21]?zero_sum64(product,{left_a,store_a}):product==0;
    assign product_phase=a_valid&&(a.kind==MUL||a.kind==MULL)&&!multiply_product_ready;
    assign o_shift_wait=i_valid&&i_reg_shift&&!prepared&&!direct_reg_shift;
    assign o_multiply_wait=product_phase;
    assign o_ready_payload=ready_before_shift&&s_shift_ready;
    assign o_ready=o_ready_payload&&!i_flush&&!o_redirect;
    assign accept=i_valid&&o_ready;
    assign o_valid=a_valid_common&&(i_load_hit?a_ready_hit:a_ready_nohit);
    assign finish=o_valid&&i_ready;
    assign o_a_valid=a_valid;
    assign o_a_can_finish=finish;
    assign o_a_can_finish_nohit=a_finish_nohit;
    wire [1:0] writes_lanes={i_kind==MULL||i_kind==MEM||i_kind==BLOCK,
        i_kind==DP||i_kind==MRS||i_kind==MUL||i_kind==MULL||i_kind==BR||i_kind==PREFIX||i_kind==SUFFIX};
    assign planned_writes=i_writes&writes_lanes;
    assign o_s_write=planned_writes&{2{i_valid}};
    assign o_a_dest=a.dest;
    assign o_a_write=a.writes;
    assign o_a_load=a_valid&&!a.fault&&((a.kind==MEM||a.kind==BLOCK)?a.ins[20]:a.kind==SWP||(a.kind==CP&&a.ins[20]&&a.dest[0]!=15));
    assign o_flags=flags;
    always_comb begin
        case(a.condition)
            0:condition_pass=flags[2];1:condition_pass=!flags[2];
            2:condition_pass=flags[1];3:condition_pass=!flags[1];
            4:condition_pass=flags[3];5:condition_pass=!flags[3];
            6:condition_pass=flags[0];7:condition_pass=!flags[0];
            8:condition_pass=flags[1]&&!flags[2];9:condition_pass=!flags[1]||flags[2];
            10:condition_pass=flags[3]==flags[0];11:condition_pass=flags[3]!=flags[0];
            12:condition_pass=!flags[2]&&(flags[3]==flags[0]);
            13:condition_pass=flags[2]||(flags[3]!=flags[0]);
            14:condition_pass=1;default:condition_pass=0;
        endcase
        next_flags=flags;will_write_flags=0;
        if(condition_pass&&!a.fault)case(a.kind)
            DP:if(a.set_flags&&(!a.writes[0]||a.dest[0]!=15))begin next_flags=alu_flags;will_write_flags=1;end
            MUL:if(a.set_flags)begin next_flags={mult_result[31],mul_z32,flags[1:0]};will_write_flags=1;end
            MULL:if(a.set_flags)begin next_flags={mult_result[63],mul_z64,flags[1:0]};will_write_flags=1;end
            MSR:if(!a.ins[22]&&a.ins[19])begin next_flags=right_a[31:28];will_write_flags=1;end
            default:;
        endcase
        actual_target=a.next_pc;actual_thumb=a.thumb;
        if(a.kind==BR&&condition_pass)actual_target=a.target;
        wrong_prediction=a.last&&a.predicted&&!a.match_fallthrough;
        if(a.kind==BR)wrong_prediction=a.direct?1'b0:
            (a.predicted?(condition_pass?!a.match_taken:!a.match_fallthrough):condition_pass);
        if(a.kind==SUFFIX)wrong_prediction=0;
        if(a.kind==BX&&condition_pass)begin
            actual_thumb=right_a[0];
            actual_target={right_a[31:2],right_a[1]&right_a[0],1'b0};
            wrong_prediction=!a.predicted||a.pred_target!={right_a[31:2],right_a[1]&right_a[0],right_a[0]};
        end
        // ALU/load PC writes are validated by M/W; never put an ALU adder
        // through target equality and into the front-end clear network.
        if(condition_pass&&a.dest[0]==15&&
           (a.writes[0]||((a.kind==MEM||a.kind==BLOCK)&&a.ins[20])))
            wrong_prediction=0;
        if(a.fault)wrong_prediction=0;
    end
    always_comb begin
                o_pc=a.pc;o_instruction=a.ins;o_kind=a.kind;
                o_thumb=a.thumb;o_fault=a.fault;o_first=a.first;o_last=a.last;
                o_condition_pass=condition_pass&&!a.fault;o_dest=a.dest;
                o_psr_source=right_a;o_saved_psr=a.kind==DP?store_a:special_a;
                o_original_base=left_a;o_spsr_tag=a.spsr_tag;
                o_next_pc=a.next_pc;o_predicted=a.predicted;o_prediction_target=a.pred_target;
                o_cpsr={flags,a.cpsr_low};o_cpsr_next={next_flags,a.cpsr_low};
                o_write_flags=will_write_flags;
                o_write=a.writes&{2{condition_pass&&!a.fault}};
                o_result[0]=alu_result;o_result[1]=0;
                o_address=alu_result;o_store_data=store_a;
                o_memory=(a.kind==MEM||a.kind==BLOCK||a.kind==SWP)&&condition_pass&&!a.fault;
                o_store=(a.kind==SWP||((a.kind==MEM||a.kind==BLOCK)&&!a.ins[20]))&&condition_pass&&!a.fault;
                o_pc_write=((a.writes[0]&&a.dest[0]==15)||(a.kind==SUFFIX&&!a.direct))&&condition_pass&&!a.fault;
                for(int lane=0;lane<2;lane++)if(a.dest[lane]==15)o_write[lane]=0;
                case(a.kind)
                    MRS:o_result[0]=a.cpsr_read?{flags,special_a[27:0]}:special_a;
                    BR,SUFFIX:o_result[0]={a.next_pc[31:1],a.thumb};
                    PREFIX:o_result[0]=a.target;
                    MUL:o_result[0]=mult_result[31:0];
                    MULL:begin o_result[0]=mult_result[31:0];o_result[1]=mult_result[63:32];end
                    MEM:begin o_address=a.ins[24]?alu_result:left_a;o_result[1]=alu_result;end
                    BLOCK:o_result[1]=left_a+{{24{a.wb_offset[7]}},a.wb_offset};
                    SWP:begin o_address=left_a;o_store_data=right_a;end
                    default:;
                endcase
                o_record_pointer=a.ras_pointer;o_record_count=a.ras_count;
                o_record_pred_hit=a.pred_hit;o_record_pred_state=a.pred_state;
                o_record_thumb=a.kind==BX?right_a[0]:a.thumb;
    end
    (* keep *) logic [1:0][3:0][1:0][1:0] s_candidate_match, a_candidate_match;
    // Compare both possible next-M owners before selecting a reload.
    // Memory state chooses one match bit, rather than a six-bit tag
    // feeding another equality comparator on the acceptance path.
    (* keep *) logic [1:0][3:0][1:0] s_new_m_match,a_new_m_match;
    always_comb for(int src=0;src<4;src++)for(int lane=0;lane<2;lane++)begin
        s_new_m_match[0][src][lane]=i_tag[src]==i_advance_a_tag[lane];
        s_new_m_match[1][src][lane]=i_tag[src]==i_advance_skid_tag[lane];
        a_new_m_match[0][src][lane]=a.tag[src]==i_advance_a_tag[lane];
        a_new_m_match[1][src][lane]=a.tag[src]==i_advance_skid_tag[lane];
    end
    // a.late's next value on a held edge and on acceptance.
    logic [3:0][1:0][1:0] late_hold,late_accept;
    wire [5:0] held_base_grant = take_of(late_hold[0], a.kind==BLOCK && !a.first);
    wire [5:0] accepted_base_grant = take_of(late_accept[0], i_kind==BLOCK && !i_first);
    always_comb for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)begin
        late_hold[src][prod][lane]=a.late_used[src]&&(i_next_write_hold[prod][lane])&&
            a_candidate_match[i_next_advance][src][prod][lane];
        late_accept[src][prod][lane]=i_used[src]&&!i_early[src]&&!tag_pc[src]&&!tag_psr[src]&&
            i_next_write[prod][lane]&&s_candidate_match[i_next_advance][src][prod][lane];
    end
    always_comb for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)begin
        s_candidate_match[0][src][prod][lane]=i_tag[src]==i_next_tag[prod][lane];
        // Current M becomes W on advance. Its match is already registered
        // at D2/S, and is refreshed there throughout a hold.
        s_candidate_match[1][src][prod][lane]=prod==1?i_forward_match[src][0][lane]:
            s_new_m_match[i_advance_skid][src][lane];
        a_candidate_match[0][src][prod][lane]=a.tag[src]==i_next_tag[prod][lane];
        a_candidate_match[1][src][prod][lane]=prod==1?a.tag[src]==i_advance_tag[prod][lane]:
            a_new_m_match[i_advance_skid][src][lane];
    end
    // PAYLOAD_FREE: a flush resets the control and valid state only (the
    // block below); the payload (A's record, the held operands, the
    // multiplier partials, the redirect/BTB fields) loads as it would
    // without the flush, and every reader of it is gated by a valid bit.
    always_ff @(posedge i_clk)begin
        if(i_reset)begin
            a_valid<=0;holding<=0;prepared<=0;s_pending<=0;multiply_product_ready<=0;a_w_base_select<=0;
            o_redirect<=0;o_btb_pc<=0;o_btb_thumb<=0;
            o_btb_update<=0;o_btb_taken<=0;o_btb_hit<=0;o_btb_target<=0;o_btb_state<=0;o_btb_kind<=0;
            flags<=i_cpsr[31:28];interrupt_mask<=i_cpsr[7:6];o_serial_continue<=0;a<=a_t'(0);held<=0;held_amount<=0;held_rot<=0;block_base<=0;
            o_redirect_thumb<=0;o_redirect_target<=0;
            o_redirect_link<=0;o_redirect_pointer<=0;o_redirect_count<=0;o_redirect_action<=0;
        end else begin
            o_redirect<=0;o_btb_update<=0;o_serial_continue<=0;
            interrupt_mask<=next_interrupt_mask;
            if(i_flags_refresh)flags<=i_cpsr[31:28];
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
                holding<=1;s_pending<=s_wait;
                for(int src=0;src<4;src++)for(int port=0;port<2;port++)
                    if(s_wait[src]&&!(|i_forward_match[src])&&s_return_match[src][port])s_pending[src]<=0;
            end
            if(i_valid&&ready_before_shift&&i_reg_shift&&!prepared)
                prepared<=1;
            if(i_valid&&!prepared)begin
                if(i_reg_shift)begin held_amount<=operand[2][7:0];held_rot<=shift_type==0?5'(-operand[2][4:0]):operand[2][4:0];end
            end
            if(a_valid)begin
                a_w_base_select <= held_base_grant[0] ? {i_next_w_load_writer, !i_next_w_load_writer} : 2'b00;
                a.left<=left_a;a.right<=right_a;a.store_data<=store_a;a.special<=special_a;
                a.pending<=a_wait;
                for(int src=0;src<4;src++)for(int port=0;port<2;port++)
                    if(a_wait[src]&&!(|a.late[src])&&a_return_match[src][port])begin
                        case(src)
                            0:a.left<=i_return_data[port];1:a.right<=i_return_data[port];
                            2:a.special<=i_return_data[port];3:a.store_data<=i_return_data[port];
                        endcase
                        a.pending[src]<=0;
                    end
                for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)
                    a.late[src][prod][lane]<=late_hold[src][prod][lane];
                a.take[0]<=held_base_grant;
                for(int src=1;src<4;src++)a.take[src]<=take_of(late_hold[src],1'b0);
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
            end
            if(finish)begin
                a_valid<=0;flags<=next_flags;
                o_serial_continue<=a.kind==MSR&&!a.ins[22]&&a.ins[16]&&msr_same_mode&&!a.fault;
                if(a.kind==BLOCK&&a.first)block_base<=left_a;
                o_btb_update<=(a.kind==BR||a.kind==BX||(a.kind==SUFFIX&&a.direct))&&!a.fault;
                o_redirect<=wrong_prediction;
                o_redirect_target<={actual_target[31:1],1'b0};o_redirect_thumb<=actual_thumb;
                o_redirect_link<={a.next_pc[31:1],a.thumb};
                o_redirect_pointer<=a.ras_pointer;o_redirect_count<=a.ras_count;
                o_redirect_action<=condition_pass&&a.kind==BR&&a.ins[24]?2'd1:
                    condition_pass&&a.kind==BX&&a.ins[3:0]==14?2'd2:2'd0;
            end
            if(accept)begin
                a_w_base_select <= accepted_base_grant[0] ? {i_next_w_load_writer, !i_next_w_load_writer} : 2'b00;
                a_valid<=1;holding<=0;prepared<=0;s_pending<=0;multiply_product_ready<=launch_smull;
                a.pc<=i_pc;a.ins<=i_instruction;a.next_pc<=i_next_pc;a.target<=i_branch_target;
                a.pred_target<=i_pred_target;a.cpsr_low<={i_cpsr[27:8],interrupt_mask,i_cpsr[5:0]};a.kind<=i_kind;a.condition<=i_condition;
                a.thumb<=i_thumb;a.fault<=i_fault;a.first<=i_first;a.last<=i_last;
                a.direct<=i_direct;a.predicted<=i_predicted;a.match_taken<=i_match_taken;
                a.match_fallthrough<=i_match_fallthrough;a.pred_hit<=i_pred_hit;a.pred_state<=i_pred_state;a.ras_pointer<=i_ras_pointer;a.ras_count<=i_ras_count;
                a.spsr_tag<=i_tag[2];a.self_dep<=i_self_dep;a.dest<=i_dest;a.writes<=planned_writes;a.left<=operand[0];a.right<=shifted;
                a.store_data<=operand[3];a.special<=operand[2];a.cpsr_read<=tag_psr[2];
                a.op<=i_instruction[24:21];a.set_flags<=i_instruction[20]||(i_kind==DP&&i_instruction[24:23]==2'b10);
                a.shift_carry<=shift_carry;a.carry_preserve<=carry_preserve;a.rrx<=rrx;a.wb_offset<=i_writeback_offset;
                a.tag<=i_tag;
                for(int src=0;src<4;src++)begin
                    a.pending[src]<=i_used[src]&&!i_early[src]&&s_wait[src];
                    for(int prod=0;prod<2;prod++)
                        if(i_used[src]&&!i_early[src]&&i_next_load_owner[prod]&&s_candidate_match[i_next_advance][src][prod][0])
                            a.pending[src]<=1;
                    a.late_used[src]<=i_used[src]&&!i_early[src]&&!tag_pc[src]&&!tag_psr[src];
                    for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)
                        a.late[src][prod][lane]<=late_accept[src][prod][lane];
                    a.take[src]<=src==0 ? accepted_base_grant : take_of(late_accept[src],1'b0);
                end
                if(i_kind==MEM)begin
                    a.op<=i_instruction[23]?4'd4:4'd2;a.rrx<=rrx;
                    if(i_instruction[27:26]==1&&!i_instruction[25])begin a.right<={20'd0,i_instruction[11:0]};a.rrx<=0;end
                    if(i_instruction[27:26]==0&&i_instruction[22])begin a.right<={24'd0,i_instruction[11:8],i_instruction[3:0]};a.rrx<=0;end
                end
                if(i_kind==BLOCK)begin
                    a.op<=4;a.left<=operand[0];a.right<={{24{i_offset[7]}},i_offset};a.rrx<=0;
                end
                if(i_kind==BX||i_kind==SWP)begin a.right<=operand[1];a.rrx<=0;end
                if(i_kind==SUFFIX)begin a.op<=4;a.right<={20'd0,i_instruction[10:0],1'b0};a.rrx<=0;end
                // Completion wins over class-specific raw operand captures
                // (BX/SWP Rm and the first block base) on this same edge.
                for(int src=0;src<4;src++)begin
                    for(int port=0;port<2;port++)
                        if(i_used[src]&&!i_early[src]&&s_wait[src]&&!(|i_forward_match[src])&&s_return_match[src][port])begin
                            case(src)
                                0:a.left<=i_return_data[port];1:a.right<=i_return_data[port];
                                2:a.special<=i_return_data[port];3:a.store_data<=i_return_data[port];
                            endcase
                            a.pending[src]<=0;
                        end
                end
            end
            if(o_redirect)begin a_valid<=0;holding<=0;prepared<=0;end
            if(i_flush)begin
                a_valid<=0;holding<=0;prepared<=0;s_pending<=0;multiply_product_ready<=0;
                o_redirect<=0;o_btb_update<=0;o_serial_continue<=0;
                flags<=i_cpsr[31:28];interrupt_mask<=i_cpsr[7:6];
            end
        end
    end
endmodule
