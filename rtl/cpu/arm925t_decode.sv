// SPDX-License-Identifier: GPL-3.0-or-later
// The pipeline's D1/D2 stages, including the registers at the S entrance. ARMv4T class and
// physical register mapping follow arm925t_functions.svh
// (ZAP copyright 2016-2024 Revanth Kamaraj). No execution or forwarding here.
// The names below label parts of these stages; comments here and in the
// project's log (docs/PROGRESS-LOG.md) use them.
// THUMB_HALF: the fetch queue already moved a Thumb pc[1] halfword down
// (arm925t_fetch); every other use of i_word is ARM-only.
// SHIFT_PRE: S's shifter controls (type, immediate amount, the rotate amount
// negated for LSL, the register flag) are worked out here from D2's record
// and registered beside issued, so S's rotator starts at flops.
// PAYLOAD_FREE: the D1 queue's and D2's wide payload enables leave out
// the kill (W's flush, D2's own redirect). A free queue slot is written
// whenever one exists, and D2's record loads whenever it would load
// without the kill; the valid bits, the counts and the redirect state
// still see the kill, so a killed load is never valid, and D2's record
// is kept whenever it stays valid.
// REDIRECT_PAYLOAD (from codex/arm9v2-c4): D2's direct-branch redirect
// payload loads on every edge, selected by whether D2's record redirects;
// only its valid bit waits for S's acceptance (step/pop).
// WT_TAGS: the same-edge write-through compares D2's tags with W's binary
// write tags (registers) and ANDs W's late write enable at the end,
// instead of selecting the one-hot write masks' bits after completion.
// PREFIX_FREE: prefix_target loads while D2 holds a BL prefix, not on S's
// acceptance (step): it is read only once D2 no longer holds it.
// PAYLOAD_NORESET: D2's record and the S-entry payload (issued, values and
// the registers loaded with them) are not cleared by reset; reset loads
// them on their usual enables instead, so each enable is the load
// condition alone rather than load-or-reset. Their valid bits still reset,
// and nothing reads a payload while its valid bit is clear.
// D2_BANKS: D2's packet (the fields a block step never changes) is held in
// two banks: the bank D2 does not own captures the admitted packet on every
// edge and D2's load flips a one-bit owner, so the hazard-dependent load
// drives one flop instead of the packet's enables. The record's other
// fields (tags, masks, block counters) stay single.
module arm925t_decode  (
    input logic i_clk, i_reset, i_flush,
    input logic i_serial_continue,
    input logic i_valid,
    output logic o_ready,
    input logic [31:0] i_pc, i_word,
    input logic i_thumb, i_fault,
    input logic [4:0] i_mode,
    input logic i_predicted, i_pred_hit,
    input logic [31:0] i_pred_target,
    input logic [1:0] i_pred_state, i_pred_kind,
    input logic [2:0] i_ras_pointer,
    input logic [3:0] i_ras_count,
    // These are registered W/scoreboard producers, not live cache responses.
    input logic i_wen,
    input logic [39:0] i_wr_addr_c, i_locked,
    // At most four pending destination lanes (S and A). Compare directly;
    // do not decode a destination mask and index it back by each source.
    input logic [3:0][5:0] i_early_tag,
    input logic [3:0] i_early_valid,
    input logic [31:0] i_wr_data_a, i_wr_data_b, i_wr_data_c,
    input logic [5:0] i_wr_tag_a, i_wr_tag_b,   // WT_TAGS: W's write tags (16: none)
    input logic i_wr_pair,                     // WT_TAGS: port B writes
    input logic [3:0][31:0] i_rf_value,
    output logic [3:0][5:0] o_rf_tag,
    input logic [5:0][5:0] i_load_tag,
    input logic [5:0] i_load_valid,i_load_speculate,
    input logic i_w_load_hit,
    output logic [3:0] o_pending,
    input logic i_return_next_valid,
    input logic [5:0] i_return_next_tag,
    output logic [3:0] o_return_match,
    // Producer 0's tag; producer 1's matches come from the forwarding-tag
    // candidates.
    input logic [5:0] i_next_load_tag,
    input logic [1:0] i_next_load_valid,
    output logic o_load_wait,
    // Tags/eligibility of the producers that will exist after this edge.
    input logic [1:0][1:0][5:0] i_forward_tag, i_advance_tag,
    input logic i_forward_advance,
    input logic [1:0][1:0] i_forward_write,
    input logic [1:0] i_forward_load,
    (* dont_retime *) output logic [3:0][4:0] o_forward_grant,
    (* dont_retime *) output logic [3:0][1:0][1:0] o_forward_match,
    output logic [3:0] o_early,
    // The S-entry instruction writes a register it also reads (ldr r2,[r2],
    // add r2,r2,#4). D2's WAW check lets it pass an older pending load of
    // that register; such a writer must not take an unaccepted W short hit.
    output logic o_self_dep,
    output logic o_waw,   // WAW_PASS: the S record passed an unresolved load of its destination
    // COND_TRIM: execute's flags register, and whether the record in A can
    // still write it.
    input logic [3:0] i_flags,
    input logic i_a_may_flag,
    // ACCOUNT (arm925t_execute): the S record reads the register the
    // instruction ahead of it loaded: 1 a word, 2 a byte or a halfword.
    output logic [1:0] o_use_load,
    output logic o_link_call,   // LINK_CALL: the instruction ahead was "mov lr, pc"
    output logic o_late_shift,  // LATE_SHIFT: a plain shift, done in A
    input logic i_ready,
    input logic i_ready_payload,   // i_ready without the terms that also flush decode
    output logic o_valid,
    output logic [31:0] o_pc, o_instruction, o_pc_base, o_next_pc,
    output logic [15:0] o_raw,
    output logic [4:0] o_mode,
    output logic o_thumb, o_fault, o_force_align, o_reg_shift,
    output logic [3:0][1:0] o_tag_class,   // {tag is the PSR, tag is the PC} per source, beside issued
    output logic [18:0] o_shift_pre,   // SHIFT_PRE: {type, amount, rotate amount, register};
                                       // [18:16] operand 1 immediate / PC / PSR (OP1_PRE)
    output logic [3:0] o_kind, o_condition,
    output logic [3:0][5:0] o_tag,
    output logic [3:0] o_used,
    output logic [3:0][31:0] o_value,
    output logic [1:0][5:0] o_dest,
    output logic [1:0] o_writes,
    output logic o_first, o_last,
    output logic [4:0] o_reg_count,
    output logic signed [7:0] o_offset, o_writeback_offset,
    output logic [3:0] o_transfer_reg,
    output logic [31:0] o_branch_target,
    output logic o_direct, o_match_taken, o_match_fallthrough,
    output logic o_predicted, o_pred_hit,
    output logic [31:0] o_pred_target,
    output logic [1:0] o_pred_state, o_pred_kind,
    output logic [2:0] o_ras_pointer,
    output logic [3:0] o_ras_count,
    output logic o_hazard,
    // All redirect fields are registers at the D2/S edge. Older i_flush wins.
    output logic [2:0] o_held,   // FILL_GATE (arm925t_core): instructions in decode's queue, D2 and its output
    output logic o_redirect, o_redirect_thumb,
    output logic [31:0] o_redirect_target, o_redirect_link,
    output logic [2:0] o_redirect_pointer,
    output logic [3:0] o_redirect_count,
    output logic [1:0] o_redirect_action
);
    localparam logic [3:0] K_DP=0, K_MRS=1, K_MSR=2, K_BRANCH=3,
        K_BX=4, K_MEM=5, K_BLOCK=6, K_CP=7, K_UND=8, K_SWI=9,
        K_BL_PREFIX=10, K_BL_SUFFIX=11, K_SWP=12, K_MUL=13, K_MULL=14;
    typedef struct packed {
        logic [31:0] pc, ins, pc_base, next_pc, pred_target;
        logic [15:0] raw, list, rest;
        logic [4:0] mode, nregs;
        logic [3:0] first;
        logic thumb, fault, und, align_pc, half_branch, paired;
        logic predicted, pred_hit;
        logic [1:0] pred_state, pred_kind;
        logic [2:0] ras_pointer;
        logic [3:0] ras_count;
    } packet_t;
    typedef struct packed {
        packet_t p;
        logic [3:0] kind, condition;
        logic [3:0][5:0] tag;
        logic [3:0] used,early;
        logic [1:0][5:0] dest;
        logic [1:0] writes;
        logic [31:0] target;
        logic direct, reg_shift, first, last, redirected;
        logic [4:0] left;
        logic [15:0] remaining;
        logic [3:0] transfer_reg;
        logic signed [7:0] offset, wb_offset;
    } decoded_t;
    typedef struct packed {
        logic valid, thumb;
        logic [31:0] target, link;
        logic [2:0] pointer;
        logic [3:0] count;
        logic [1:0] action;
    } redirect_t;
    (* dont_retime *) redirect_t redirect_ff;
    (* dont_retime *) logic redirect_in_d2;
    (* dont_retime, ramstyle = "logic" *) packet_t d1[0:1];
    (* dont_retime *) logic tail;
    (* dont_retime *) logic [1:0] head_select;
    (* dont_retime *) logic [1:0] count;
    (* dont_retime *) logic d2_valid, out_valid;
    (* dont_retime *) decoded_t d2_q, issued;
    decoded_t d2;   // D2's record: d2_q, with its packet from the owned bank (D2_BANKS)
    (* dont_retime *) packet_t d2_bank [0:1];
    (* dont_retime, maxfan = 32 *) logic d2_owner;
    always_comb begin
        d2=d2_q;
        d2.p=d2_bank[d2_owner];
    end
    always_ff @(posedge i_clk) d2_bank[!d2_owner]<=admitted.p;
    (* dont_retime *) logic [3:0][31:0] values;
    (* dont_retime *) logic [3:0][2:0] write_through_match;
    (* dont_retime *) logic [2:0][31:0] write_through_data;
    (* dont_retime *) logic matches_taken, matches_fallthrough;
    (* dont_retime *) logic previous_prefix, prefix_valid;
    (* dont_retime *) logic [31:0] previous_next_pc, prefix_target;
    packet_t incoming, front;
    decoded_t decoded, fast_branch, admitted;
    logic [34:0] expanded;
    logic thumb_und, thumb_align;
    logic [15:0] reg_list, next_remaining;
    logic [3:0] next_register;
    logic [31:0] suffix_base;
    logic [4:0] transfer_mode;
    logic [3:0][31:0] raw_values;
    logic push, pop, accept, shortcut, fast_select, new_d2, late_redirect, step, kill_younger, taken_match, fallthrough_match;
    logic [3:0] early_used, early_hazard;
    logic load_hazard;
    (* dont_retime *) logic fenced;
    logic unused;
    assign unused = &{1'b0, expanded[33:32], issued.left, issued.remaining, issued.redirected, i_rf_value, fast_arm_twos[31], fast_thumb_twos[31]};

    // Three small truth tables and a carry-save reduction avoid four serial
    // carry-propagating population-count additions after the queue mux.
    function automatic [2:0] count6(input logic [5:0] v);
        case (v)
            6'd0:count6=3'd0;
            6'd1:count6=3'd1;
            6'd2:count6=3'd1;
            6'd3:count6=3'd2;
            6'd4:count6=3'd1;
            6'd5:count6=3'd2;
            6'd6:count6=3'd2;
            6'd7:count6=3'd3;
            6'd8:count6=3'd1;
            6'd9:count6=3'd2;
            6'd10:count6=3'd2;
            6'd11:count6=3'd3;
            6'd12:count6=3'd2;
            6'd13:count6=3'd3;
            6'd14:count6=3'd3;
            6'd15:count6=3'd4;
            6'd16:count6=3'd1;
            6'd17:count6=3'd2;
            6'd18:count6=3'd2;
            6'd19:count6=3'd3;
            6'd20:count6=3'd2;
            6'd21:count6=3'd3;
            6'd22:count6=3'd3;
            6'd23:count6=3'd4;
            6'd24:count6=3'd2;
            6'd25:count6=3'd3;
            6'd26:count6=3'd3;
            6'd27:count6=3'd4;
            6'd28:count6=3'd3;
            6'd29:count6=3'd4;
            6'd30:count6=3'd4;
            6'd31:count6=3'd5;
            6'd32:count6=3'd1;
            6'd33:count6=3'd2;
            6'd34:count6=3'd2;
            6'd35:count6=3'd3;
            6'd36:count6=3'd2;
            6'd37:count6=3'd3;
            6'd38:count6=3'd3;
            6'd39:count6=3'd4;
            6'd40:count6=3'd2;
            6'd41:count6=3'd3;
            6'd42:count6=3'd3;
            6'd43:count6=3'd4;
            6'd44:count6=3'd3;
            6'd45:count6=3'd4;
            6'd46:count6=3'd4;
            6'd47:count6=3'd5;
            6'd48:count6=3'd2;
            6'd49:count6=3'd3;
            6'd50:count6=3'd3;
            6'd51:count6=3'd4;
            6'd52:count6=3'd3;
            6'd53:count6=3'd4;
            6'd54:count6=3'd4;
            6'd55:count6=3'd5;
            6'd56:count6=3'd3;
            6'd57:count6=3'd4;
            6'd58:count6=3'd4;
            6'd59:count6=3'd5;
            6'd60:count6=3'd4;
            6'd61:count6=3'd5;
            6'd62:count6=3'd5;
            6'd63:count6=3'd6;
        endcase
    endfunction
    function automatic [4:0] popcount16(input logic [15:0] v);
        logic [2:0] a,b,c,ones,twos;
        a=count6(v[5:0]);b=count6(v[11:6]);c=count6({2'b0,v[15:12]});
        ones=a^b^c;twos=(a&b)|(a&c)|(b&c);
        return {2'b0,ones}+{1'b0,twos,1'b0};
    endfunction
    function automatic [15:0] clear_first(input logic [15:0] v);
        logic [15:0] result;
        for (int n=0;n<16;n++) result[n]=v[n] && |(v & (16'hffff >> (16-n)));
        return result;
    endfunction
    // Bit 15 is implied when the lower fifteen are zero. Empty lists are
    // classified as undefined before this index can name a transfer.
    function automatic [3:0] first16(input logic [14:0] v);
        logic [3:0] r; logic [6:0] b; logic [2:0] q;
        r[3]=!(|v[7:0]); b=r[3]?v[14:8]:v[6:0];
        r[2]=!(|b[3:0]); q=r[2]?b[6:4]:b[2:0];
        r[1]=!(|q[1:0]);
        r[0]=!(r[1]?q[2]:q[0]); return r;
    endfunction
    function automatic [5:0] bank(input logic [4:0] r, mode);
        logic [5:0] result;
        result={1'b0,r};
        if (r==27) begin
            case (mode)
                5'h11:result=35; 5'h12:result=36; 5'h13:result=37;
                5'h1b:result=38; 5'h17:result=39; default:result=17;
            endcase
        end else if (r>=8 && r<=14 && mode==5'h11) result={1'b0,r}+6'd10;
        else if (r==13 || r==14) begin
            case (mode)
                5'h12:result={1'b0,r}+6'd12; 5'h13:result={1'b0,r}+6'd14;
                5'h1b:result={1'b0,r}+6'd16; 5'h17:result={1'b0,r}+6'd18;
                default:;
            endcase
        end
        return result;
    endfunction
    function automatic [3:0] classify(input logic [31:0] ins,
        input logic [4:0] raw_class, input logic thumb, und, user_mode, empty_list);
        logic [3:0] k;
        k=K_UND;
        if (ins[27:24]==4'hf) k=K_SWI;
        else if (ins[27:25]==3'b101) k=K_BRANCH;
        else if (ins[27:25]==3'b100) k=K_BLOCK;
        else if (ins[27:26]==2'b01 && !(ins[25]&&ins[4])) k=K_MEM;
        else if ((ins&32'h0fc000f0)==32'h00000090) k=K_MUL;
        else if ((ins&32'h0f8000f0)==32'h00800090) k=K_MULL;
        else if ((ins&32'h0fb00ff0)==32'h01000090) k=K_SWP;
        else if ((ins&32'h0ffffff0)==32'h012fff10) k=K_BX;
        else if ((ins&32'h0fbf0fff)==32'h010f0000) k=K_MRS;
        else if ((ins&32'h0fb0fff0)==32'h0120f000 || (ins&32'h0fb0f000)==32'h0320f000) k=K_MSR;
        else if (ins[27:24]==4'he && ins[4] && ins[11:8]==4'hf) k=user_mode?K_UND:K_CP;
        else if (ins[27:25]==0 && ins[7] && ins[4] && ins[6:5]!=0) k=K_MEM;
        else if (ins[27:26]==0 && !(ins[7]&&ins[4]&&!ins[25]) && !(!ins[20]&&ins[24:23]==2'b10)) k=K_DP;
        if (thumb && raw_class==5'b11110) k=K_BL_PREFIX;
        if (thumb && raw_class==5'b11111) k=K_BL_SUFFIX;
        if (und || (!thumb&&ins[31:28]==4'hf) ||
            (k==K_MEM&&ins[27:26]==0&&!ins[20]&&ins[6]) ||
            (thumb&&raw_class==5'b11101) || (k==K_BLOCK&&empty_list)) k=K_UND;
        return k;
    endfunction

    // A suffix is kept as its own architectural record. Paired target
    // optimization uses the dedicated prefix register, not Thumb expansion.
    arm925t_mode_decoder u_thumb (
        .i_instruction(i_word),.i_instruction_valid(1'b1),.i_offset(11'd0),
        .i_prev_prefix(1'b0),.i_irq(1'b0),.i_fiq(1'b0),.i_cpsr_ff_t(i_thumb),
        .o_instruction(expanded),.o_und(thumb_und),.o_force32_align(thumb_align),
        .o_instruction_valid(),.o_irq(),.o_fiq()
    );
    always_comb begin
        // List extraction is parallel to Thumb expansion, not downstream of it.
        reg_list=i_word[15:0];
        if (i_thumb) begin
            reg_list={8'd0,i_word[7:0]};
            if ((i_word[15:0]&16'hf600)==16'hb400 && i_word[8]) begin
                if (i_word[11]) reg_list[15]=1; else reg_list[14]=1;
            end
        end
        incoming=packet_t'(0);
        incoming.pc=i_pc; incoming.ins=expanded[31:0]; incoming.raw=i_word[15:0];
        incoming.pc_base=i_pc+(i_thumb?32'd4:32'd8);
        incoming.next_pc=i_pc+(i_thumb?32'd2:32'd4);
        incoming.mode=i_mode;incoming.thumb=i_thumb;incoming.fault=i_fault;
        incoming.und=thumb_und;incoming.align_pc=thumb_align;incoming.half_branch=expanded[34];
        incoming.list=reg_list;incoming.rest=clear_first(reg_list);
        incoming.nregs=popcount16(reg_list);incoming.first=first16(reg_list[14:0]);
        incoming.paired=previous_prefix && i_thumb && i_pc==previous_next_pc;
        incoming.predicted=i_predicted;incoming.pred_hit=i_pred_hit;incoming.pred_target=i_pred_target;
        incoming.pred_state=i_pred_state;incoming.pred_kind=i_pred_kind;
        incoming.ras_pointer=i_ras_pointer;incoming.ras_count=i_ras_count;
    end
    // Select finished local classifications, not the input of a deep shared
    // classifier. Each queue slot is already a registered instruction.
    (* keep *) wire [3:0] kind0=classify(d1[0].ins,d1[0].raw[15:11],d1[0].thumb,d1[0].und,d1[0].mode==5'h10,d1[0].nregs==0);
    (* keep *) wire [3:0] kind1=classify(d1[1].ins,d1[1].raw[15:11],d1[1].thumb,d1[1].und,d1[1].mode==5'h10,d1[1].nregs==0);
    assign front=(d1[0]&{$bits(packet_t){head_select[0]}})|
                 (d1[1]&{$bits(packet_t){head_select[1]}});
    // Complete sums in parallel; instruction classification only selects a
    // finished target and never selects the operands of its carry chain.
    (* keep *) wire [31:0] arm_target=front.pc_base+{{6{front.ins[23]}},front.ins[23:0],2'b0};
    (* keep *) wire [31:0] thumb_target=front.pc_base+{{7{front.ins[23]}},front.ins[23:0],1'b0};
    (* keep *) wire [31:0] prefix_sum=front.pc_base+{{9{front.raw[10]}},front.raw[10:0],12'd0};
    (* keep *) wire [31:0] suffix_sum=suffix_base+{20'd0,front.raw[10:0],1'b0};
    wire [31:0] fast_arm_offset={{6{i_word[23]}},i_word[23:0],2'b0};
    wire [31:0] fast_thumb_offset={{20{i_word[10]}},i_word[10:0],1'b0};
    // Include the architectural PC bias with carry-save logic. Writing
    // pc+offset+8/4 inferred TWO serial carry chains on the shortcut path.
    (* keep *) wire [31:0] fast_arm_ones=i_pc^fast_arm_offset^32'd8;
    (* keep *) wire [31:0] fast_arm_twos=(i_pc&fast_arm_offset)|((i_pc|fast_arm_offset)&32'd8);
    (* keep *) wire [31:0] fast_thumb_ones=i_pc^fast_thumb_offset^32'd4;
    (* keep *) wire [31:0] fast_thumb_twos=(i_pc&fast_thumb_offset)|((i_pc|fast_thumb_offset)&32'd4);
    (* keep *) wire [31:0] fast_arm_sum=fast_arm_ones+{fast_arm_twos[30:0],1'b0};
    (* keep *) wire [31:0] fast_thumb_sum=fast_thumb_ones+{fast_thumb_twos[30:0],1'b0};
    always_comb begin
        // Only direct B/BL takes the empty-D1 shortcut. Its controls/indices
        // are trivial and independent of general decode or list arithmetic.
        // The source is the REGISTERED fetch queue, never the cache response.
        fast_branch=decoded_t'(0);
        fast_branch.p=incoming;
        fast_branch.p.ins=i_thumb?{4'he,4'ha,{13{i_word[10]}},i_word[10:0]}:i_word;
        fast_branch.p.list=0;fast_branch.p.rest=0;fast_branch.p.nregs=0;fast_branch.p.first=0;
        fast_branch.kind=K_BRANCH;fast_branch.condition=4'he;
        fast_branch.dest[0]=bank(5'd14,i_mode);
        fast_branch.writes[0]=!i_thumb&&i_word[24];
        fast_branch.first=1;fast_branch.last=1;fast_branch.direct=1;
        fast_branch.target=i_thumb?fast_thumb_sum:fast_arm_sum;
    end
    // LATE_SHIFT. This pipeline shifts in S and adds in A, so an instruction
    // whose shifted operand is the result of the one ahead waits a clock
    // for it (two behind a load), which the ARM9, shifting and adding in
    // one stage, does not. Compiled code is full of it: a sum and its
    // shift, a loaded word and its fields ("add lr, lr, sl; lsr r9, lr, #8";
    // "ldr ip, [..]; lsr lr, ip, #16"). The inner loop of SPMark04's
    // FillRate test took 92 clocks a pixel here against the ARM9's 88,
    // with nothing for the cycle account to hold back. A plain shift, MOV
    // with a shift by a constant, has nothing to add: its Rm is taken in A
    // like any unshifted operand and A shifts it, beside the ALU
    // (arm925t_execute), with the flags of MOVS made there too, which are
    // every shift of Thumb code. Not RRX (the carry comes in), not the PC
    // as source or destination.
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic late_shift_ins(input logic [31:0] ins);
        return ins[27:25]==3'b000&&ins[24:21]==4'hd&&!ins[4]&&ins[11:5]!=0&&
            !(ins[6:5]==2'b11&&ins[11:7]==0)&&ins[15:12]!=4'd15&&ins[3:0]!=4'd15;
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    always_comb begin
        decoded=decoded_t'(0);decoded.p=front;
        decoded.kind=(kind0&{4{head_select[0]}})|(kind1&{4{head_select[1]}});
        decoded.condition=front.ins[31:28];
        if (decoded.kind==K_BL_PREFIX || decoded.kind==K_BL_SUFFIX ||
            (front.thumb&&decoded.kind==K_UND) || (!front.thumb&&front.ins[31:28]==4'hf)) decoded.condition=4'he;
        decoded.reg_shift=decoded.kind==K_DP&&!front.ins[25]&&front.ins[4];
        decoded.tag[0]=bank({1'b0,front.ins[19:16]},front.mode);
        decoded.tag[1]=bank({1'b0,front.ins[3:0]},front.mode);
        decoded.tag[2]=bank(5'd27,front.mode);
        decoded.tag[3]=bank({1'b0,front.ins[15:12]},front.mode);
        decoded.dest[0]=decoded.tag[3];decoded.dest[1]=decoded.tag[0];
        decoded.first=1;decoded.last=1;
        decoded.left=front.nregs;decoded.remaining=front.rest;decoded.transfer_reg=front.first;
        decoded.wb_offset=front.ins[23] ? $signed({1'b0,front.nregs,2'b0}) : -$signed({1'b0,front.nregs,2'b0});
        decoded.offset=front.ins[23] ? (front.ins[24]?8'sd4:8'sd0) : decoded.wb_offset+(front.ins[24]?8'sd0:8'sd4);
        transfer_mode=front.ins[22]&&!(front.ins[20]&&front.list[15])?5'h10:front.mode;
        case (decoded.kind)
            K_DP: begin
                decoded.used[0]=front.ins[24:21]!=4'd13&&front.ins[24:21]!=4'd15;
                decoded.used[1]=!front.ins[25];decoded.used[2]=decoded.reg_shift;
                if (decoded.reg_shift) decoded.tag[2]=bank({1'b0,front.ins[11:8]},front.mode);
                if (front.ins[20]&&front.ins[15:12]==15) begin decoded.tag[3]=bank(5'd27,front.mode);decoded.used[3]=1;end
            end
            K_MRS:begin decoded.used[2]=1;if(!front.ins[22])decoded.tag[2]=6'd17;end
            K_MSR:begin decoded.used[1]=!front.ins[25];decoded.used[2]=front.ins[22];end
            K_BX:decoded.used[1]=1;
            K_MEM:begin decoded.used[0]=1;decoded.used[1]=front.ins[27:26]==1?front.ins[25]:!front.ins[22];decoded.used[3]=!front.ins[20];end
            K_BLOCK:begin
                decoded.tag[3]=bank({1'b0,front.first},transfer_mode);
                decoded.dest[0]=decoded.tag[3];decoded.used[0]=1;decoded.used[3]=!front.ins[20];
                decoded.last=front.nregs==1;
                decoded.used[2]=front.ins[20]&&front.ins[22]&&decoded.last&&front.first==15;
            end
            K_CP:decoded.used[3]=!front.ins[20];
            K_SWP:decoded.used=4'b0011;
            K_MUL,K_MULL:begin
                decoded.tag[2]=bank({1'b0,front.ins[11:8]},front.mode);
                decoded.used=4'b0110;
                if(front.ins[21])decoded.used=decoded.kind==K_MUL?4'b1110:4'b1111;
                if(decoded.kind==K_MUL)decoded.dest[0]=decoded.tag[0];
            end
            K_BRANCH,K_BL_PREFIX:decoded.dest[0]=bank(5'd14,front.mode);
            K_BL_SUFFIX:begin decoded.tag[0]=bank(5'd14,front.mode);decoded.used[0]=!front.paired;decoded.dest[0]=decoded.tag[0];end
            default:;
        endcase
        // Architectural destinations, not merely populated decode lanes.
        // Loads write lane 0 at memory completion; their base update is lane
        // 1. These masks stay with D2 and its held S-entry record.
        case(decoded.kind)
            K_DP:decoded.writes[0]=front.ins[24:23]!=2'b10;
            K_MRS,K_MUL,K_BL_PREFIX,K_BL_SUFFIX:decoded.writes[0]=1;
            K_MULL:decoded.writes=3;
            K_BRANCH:decoded.writes[0]=front.ins[24];
            K_MEM:decoded.writes={front.ins[21]||!front.ins[24],front.ins[20]};
            K_BLOCK:decoded.writes={decoded.last&&front.ins[21]&&
                !(front.ins[20]&&front.list[front.ins[19:16]]),front.ins[20]};
            K_SWP:decoded.writes[0]=1;
            K_CP:decoded.writes[0]=front.ins[20]&&front.ins[15:12]!=15;
            K_MSR:if(front.ins[22]&&front.mode!=5'h10&&front.mode!=5'h1f)begin
                decoded.dest[0]=decoded.tag[2];decoded.writes[0]=1;
            end
            default:;
        endcase
        // Needed before S/A: shifted Rm, register shift count, multiply
        // factors. Bases, unshifted words, store data and accumulators are late.
        // LATE_SHIFT: not the Rm of a plain shift, which A shifts itself.
        case(decoded.kind)
            K_DP:begin
                decoded.early[1]=decoded.used[1]&&front.ins[11:4]!=0&&!late_shift_ins(front.ins);
                decoded.early[2]=decoded.reg_shift;
            end
            K_MEM:begin
                decoded.early[1]=decoded.used[1]&&front.ins[27:26]==1&&front.ins[11:4]!=0;
            end
            K_MUL,K_MULL:decoded.early=4'b0110;
            default:;
        endcase
        decoded.target=front.half_branch?thumb_target:arm_target;
        // Target selection has its own shallow class bits. It must not wait
        // for the complete ISA classifier (multiply, CP15, undefined, etc.).
        if (front.thumb&&front.raw[15:11]==5'b11110)decoded.target=prefix_sum;
        decoded.direct=front.ins[31:25]==7'b1110101&&!front.und;
        suffix_base=prefix_target;
        if (d2_valid && d2.kind==K_BL_PREFIX) suffix_base=d2.target;
        if (front.thumb&&front.raw[15:11]==5'b11111) begin
            decoded.target=suffix_sum;
            decoded.direct=!front.und&&front.paired && (prefix_valid || (d2_valid&&d2.kind==K_BL_PREFIX));
        end
        // A fetch fault is one exception record, independent of the invalid
        // instruction bits. It cannot wait for operands or expand a block.
        if(front.fault)begin decoded.direct=0;decoded.used=0;decoded.early=0;decoded.writes=0;decoded.last=1;end
    end
    assign o_early=issued.early;
    (* dont_retime *) logic self_dep;
    logic d2_self_dep;
    always_comb begin
        d2_self_dep=0;
        for(int dst=0;dst<2;dst++)for(int src=0;src<4;src++)
            d2_self_dep|=d2.writes[dst]&&d2.used[src]&&d2.tag[src]==d2.dest[dst];
    end
    assign o_self_dep=self_dep;
    assign o_waw=waw;
    // Normal-load repair is compared before its data register, alongside
    // D2/S admission. Refresh against the held owner when S cannot advance.
    always_ff @(posedge i_clk) begin
        if(i_reset||i_flush)o_return_match<=0;
        else for(int src=0;src<4;src++)
            o_return_match[src]<=i_return_next_valid&&i_return_next_tag==
                ((!out_valid||i_ready)?d2.tag[src]:issued.tag[src]);
    end
    // Both identities are compared in parallel with completion. Keep the
    // comparison nodes so synthesis cannot move the transition mux ahead
    // of a six-bit equality again.
    (* keep *) logic [1:0][3:0][1:0][1:0] d2_candidate_match, held_candidate_match;
    always_comb for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)begin
        d2_candidate_match[0][src][prod][lane]=d2.tag[src]==i_forward_tag[prod][lane];
        d2_candidate_match[1][src][prod][lane]=d2.tag[src]==i_advance_tag[prod][lane];
        held_candidate_match[0][src][prod][lane]=issued.tag[src]==i_forward_tag[prod][lane];
        held_candidate_match[1][src][prod][lane]=issued.tag[src]==i_advance_tag[prod][lane];
    end
    always_ff @(posedge i_clk)begin
        if(i_reset||i_flush)o_forward_match<=0;
        else for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)
            if(!out_valid||i_ready)o_forward_match[src][prod][lane]<=d2.used[src]&&
                i_forward_write[prod][lane]&&d2_candidate_match[i_forward_advance][src][prod][lane];
            else o_forward_match[src][prod][lane]<=issued.used[src]&&
                i_forward_write[prod][lane]&&held_candidate_match[i_forward_advance][src][prod][lane];
    end
    // Data grants are distinct from full age/pending matches. Resolve
    // M's unavailable load and the lane priority before the D2/S edge.
    // W's permission-qualified hit arrives on that SAME edge; the grant
    // is the one that holds if W's load hits (a source whose producer's
    // load has no accepted hit waits in S and never consumes the word).
    logic [3:0][4:0] grant_next;
    always_comb begin
        logic [1:0][1:0] data_match;
        logic seen;
        grant_next='0;
        for(int src=0;src<4;src++)begin
            for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)
                data_match[prod][lane]=i_forward_write[prod][lane]&&
                    ((!out_valid||i_ready)?d2.used[src]&&d2_candidate_match[i_forward_advance][src][prod][lane]:
                                          issued.used[src]&&held_candidate_match[i_forward_advance][src][prod][lane])&&
                    !(lane==0&&i_forward_load[prod]&&prod==0);
            seen=0;
            for(int rank=0;rank<4;rank++)begin
                grant_next[src][rank]=data_match[rank/2][1-rank%2]&&!seen;
                seen|=data_match[rank/2][1-rank%2];
            end
            grant_next[src][4]=!seen;
        end
    end
    always_ff @(posedge i_clk) begin
        if(i_reset||i_flush)for(int src=0;src<4;src++)
            o_forward_grant[src]<=5'b10000;
        else o_forward_grant<=grant_next;
    end
    // Retain the latency separation when a backend hold compresses the
    // relative positions of load and consumer. All comparisons terminate
    // in the S-entry register; cache ACK never qualifies S admission.
    logic load_wait_next;
    // Producer 1 is the next M record, already represented by the two
    // forwarding-tag candidates. Select their one-bit equality after W's
    // completion decision instead of comparing a late six-bit tag mux.
    always_comb begin
        load_wait_next=0;
        for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)
            if(!out_valid||i_ready)load_wait_next|=d2.used[src]&&
                (prod==0||d2.early[src])&&i_next_load_valid[prod]&&(prod==1 ? d2_candidate_match[i_forward_advance][src][0][0] : d2.tag[src]==i_next_load_tag);
            else load_wait_next|=issued.used[src]&&
                (prod==0||issued.early[src])&&i_next_load_valid[prod]&&(prod==1 ? held_candidate_match[i_forward_advance][src][0][0] : issued.tag[src]==i_next_load_tag);
    end
    always_ff @(posedge i_clk)
        if(i_reset||i_flush)o_load_wait<=0;
        else o_load_wait<=load_wait_next;
    // COND_TRIM: a block transfer whose condition is false does nothing in
    // any of its words, and the ARM9 spends one cycle on it. Here its
    // words were issued all the same, a clock each (the firmware's copy
    // routine picks its ldm/stm pairs by condition: fourteen of them, most
    // of eight registers, fail in every short copy). When the flags the
    // instruction will meet are settled (nothing in S or A can still write
    // them; an instruction that changes them at retirement holds D2 behind
    // its fence) and its condition fails, the word in D2 is its last. Words
    // issued before the flags were settled fail in A as they did. Not for
    // the forms with S (the user bank, the return from an exception),
    // which fence and redirect by their last word.
    function automatic logic cond_pass(input logic [3:0] cond, input logic [3:0] flags);
        case(cond)
            0:cond_pass=flags[2];1:cond_pass=!flags[2];
            2:cond_pass=flags[1];3:cond_pass=!flags[1];
            4:cond_pass=flags[3];5:cond_pass=!flags[3];
            6:cond_pass=flags[0];7:cond_pass=!flags[0];
            8:cond_pass=flags[1]&&!flags[2];9:cond_pass=!flags[1]||flags[2];
            10:cond_pass=flags[3]==flags[0];11:cond_pass=flags[3]!=flags[0];
            12:cond_pass=!flags[2]&&(flags[3]==flags[0]);
            13:cond_pass=flags[2]||(flags[3]!=flags[0]);
            14:cond_pass=1;default:cond_pass=0;
        endcase
    endfunction
    wire s_may_flag=out_valid&&
        (((issued.kind==K_DP||issued.kind==K_MUL||issued.kind==K_MULL)&&issued.p.ins[20])||
         (issued.kind==K_DP&&issued.p.ins[24:23]==2'b10)||issued.kind==K_MSR||issued.kind==K_CP);
    wire trim=d2.kind==K_BLOCK&&!d2.p.ins[22]&&!d2.p.fault&&!s_may_flag&&!i_a_may_flag&&
        !cond_pass(d2.condition,i_flags);
    wire d2_last=d2.last||trim;
    // ACCOUNT: the load-use interlock is the ARM9's, charged in execute to
    // the instruction that reads the load ahead of it. The instruction
    // that left D2 last, if it was a load, and its register.
    (* dont_retime *) logic [1:0] prev_load, use_load;
    (* dont_retime *) logic [5:0] prev_dest;
    logic [1:0] d2_use_load;
    always_comb begin
        d2_use_load=0;
        if(d2.first&&prev_load!=0)
            for(int src=0;src<4;src++)
                if(d2.used[src]&&d2.tag[src]==prev_dest)d2_use_load=prev_load;
    end
    assign o_use_load=use_load;
    // LINK_CALL. ARMv4 code calls through a pointer with "mov lr, pc" and a
    // write of the PC behind it (mov pc, register; bx; ldr pc): there is no
    // BLX. The predictor knew BL alone for a call, so the return from such a
    // call took the return stack's entry of the call around it, and that
    // call's own return found the stack one short. The kernel's dispatcher
    // calls every executive function this way (ekern 0x503214A4), so each
    // kernel call had two returns predicted wrong. The instruction that
    // left D2 last, if it was ARM's "mov lr, pc", marks the one behind it:
    // when that one writes the PC it is trained and repaired as a call
    // (arm925t_execute, arm925t_core), with the link the mov put in LR,
    // which is the address behind it. Not when it writes the PC with S
    // (or is a block transfer with ^): that restores the CPSR and is a
    // return from an exception. The kernel leaves for user mode with
    // "mov lr, pc; movs pc, lr" (ekern 0x503214C0) on the way out of every
    // executive call and returns to the caller by the bx lr behind it;
    // taken for a call, that pair put its own address on the return
    // stack for the bx lr to find.
    (* dont_retime *) logic prev_link, link_call;
    assign o_link_call=link_call;
    (* dont_retime *) logic late_shift;
    assign o_late_shift=late_shift;
    assign next_remaining=clear_first(d2.remaining);
    assign next_register=first16(d2.remaining[14:0]);
    assign taken_match=d2.p.pred_target=={d2.target[31:1],d2.p.thumb};
    assign fallthrough_match=d2.p.pred_target=={d2.p.next_pc[31:1],d2.p.thumb};
    assign kill_younger=i_flush||redirect_ff.valid;
    assign o_ready=count<2&&!kill_younger;
    assign accept=i_valid&&o_ready;
    assign fast_select=count==0&&!i_fault&&
        (i_thumb?i_word[15:11]==5'b11100:i_word[31:25]==7'b1110101);
    assign shortcut=accept&&fast_select&&(!d2_valid||(step&&d2_last));
    assign push=accept&&!shortcut;
    // PAYLOAD_FREE: the same terms without kill_younger (or step's i_flush).
    wire step_raw=d2_valid&&(!out_valid||i_ready_payload)&&!o_hazard&&(!redirect_ff.valid||redirect_in_d2);
    wire d2_load=(count!=0||(i_valid&&count<2&&fast_select))&&(!d2_valid||(step_raw&&d2_last));
    wire payload_en=!out_valid||i_ready_payload;
    wire d1_load=count<2;
    assign new_d2=pop||shortcut;
    assign admitted=fast_select?fast_branch:decoded;
    assign late_redirect=step&&d2.direct&&!d2.redirected&&(!d2.p.predicted||!taken_match);
    wire d2_late=d2_valid&&d2.direct&&!d2.redirected&&(!d2.p.predicted||!taken_match);
    // Only operands consumed before the S/A edge need the early ALU lock.
    // Plain ALU inputs and store data can use A's precomputed late token.
    assign early_used=d2.early;
    always_comb begin
        early_hazard=0;
        for(int src=0;src<4;src++)for(int pending=0;pending<4;pending++)
            early_hazard[src]|=early_used[src]&&i_early_valid[pending]&&d2.tag[src]==i_early_tag[pending];
    end
    // For a nonspeculative producer, any read or write conflict stalls.
    // For a speculative one, a consumer may own the destination too: its
    // pending read protects it from the older fill. Share that decision
    // per producer instead of nesting it separately under each write port.
    // WAW_PASS: a writer of a speculative load's destination that does not
    // read it passes too while that load is in A, M or the skid record,
    // and is marked (d2_waw, o_waw in S). A marked record behind it makes
    // W finish a load in order (arm925t_core, w_ordered), so no background
    // return can follow the younger write. With the load in W the writer
    // still waits for the accepted hit: W's completion this clock cannot
    // see a record that is only now leaving D2.
    logic [5:0] producer_hazard;
    logic d2_waw;
    (* dont_retime *) logic waw;
    always_comb begin
        logic [3:0] reads;
        logic [1:0] writes;
        d2_waw=0;
        for(int pending=0;pending<6;pending++)begin
            for(int src=0;src<4;src++)
                reads[src]=d2.used[src] && d2.tag[src]==i_load_tag[pending];
            for(int dst=0;dst<2;dst++)
                writes[dst]=d2.writes[dst] && d2.dest[dst]==i_load_tag[pending];
            producer_hazard[pending]=i_load_valid[pending] &&
                ((!i_load_speculate[pending] || pending==0) ?
                    ((|reads)||(|writes)) :
                    ((pending==1 && |(reads & d2.early)) ||
                     (pending==4 && (|writes) && !(|reads) && !i_w_load_hit)));
            if(pending!=0 && pending!=4 && i_load_valid[pending] && i_load_speculate[pending] &&
                (|writes) && !(|reads))d2_waw=1;
        end
        load_hazard=(|producer_hazard) ||
            (d2.writes[0] && i_locked[d2.dest[0]]) ||
            (d2.writes[1] && i_locked[d2.dest[1]]);
    end
    assign o_hazard=d2_valid&&(load_hazard||fenced||(d2.used[0]&&i_locked[d2.tag[0]]) ||
        (d2.used[1]&&i_locked[d2.tag[1]]) || (d2.used[2]&&i_locked[d2.tag[2]]) || (d2.used[3]&&i_locked[d2.tag[3]]) ||
        (|early_hazard));
    assign step=d2_valid&&(!out_valid||i_ready)&&!o_hazard&&!i_flush&&(!redirect_ff.valid||redirect_in_d2);
    assign pop=count!=0&&(!d2_valid||(step&&d2_last))&&!kill_younger;
    assign o_rf_tag=d2.tag;
    // The register file is the core's (arm925t_writeback); decode reads it
    // through o_rf_tag/i_rf_value.
    assign raw_values=i_rf_value;
    // S's shifter controls for record r, exactly as arm925t_execute forms
    // them from the issued record (its ref_* terms).
    // Both functions read a few fields of the whole record.
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic [15:0] shift_controls(input decoded_t r);
        logic [1:0] t; logic [7:0] n; logic g;
        t=r.p.ins[6:5]; n={3'd0,r.p.ins[11:7]}; g=r.reg_shift;
        if(r.kind==K_DP&&late_shift_ins(r.p.ins))begin t=0; n=0; g=1; end   // LATE_SHIFT: S passes Rm as it is
        if((r.kind==K_DP||r.kind==K_MSR)&&r.p.ins[25])begin t=3; n={3'd0,r.p.ins[11:8],1'b0}; g=1; end
        if(r.kind==K_MEM&&r.p.ins[27:26]==0)begin t=0; n=0; g=1; end
        if(r.kind!=K_DP&&r.kind!=K_MSR&&r.kind!=K_MEM)begin t=0; n=0; g=1; end
        return {t,n,(t==0?5'(-n[4:0]):n[4:0]),g};
    endfunction
    // OP1_PRE: S's operand-1 class (an immediate, the PC, the PSR), from D2.
    function automatic logic [2:0] op1_class(input decoded_t r);
        return {(r.kind==K_DP||r.kind==K_MSR)&&r.p.ins[25],r.tag[1]==15,r.tag[1]==17};
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    (* dont_retime *) logic [18:0] shift_pre_ff;
    (* dont_retime *) logic [3:0][1:0] tag_class_ff;
    assign o_tag_class=tag_class_ff;
    assign o_shift_pre={shift_pre_ff[18:16],shift_pre_ff[15:0]};
    // WT_TAGS: the tag compares, from registers; the late enable joins after.
    logic [3:0] wt_hit_a, wt_hit_b;
    always_comb for(int n=0;n<4;n++)begin
        wt_hit_a[n]=i_wr_tag_a!=16&&i_wr_tag_a<40&&i_wr_tag_a==d2.tag[n];
        wt_hit_b[n]=i_wr_pair&&i_wr_tag_b!=16&&i_wr_tag_b<40&&i_wr_tag_b==d2.tag[n];
    end
    // Capture the RF read, write data and same-edge match independently.
    // Retirement qualification ends at the match flops; it cannot traverse
    // the word mux into the wide D2/S capture. The registered write-through
    // remains C > B > A, and precedes S's younger A/M/W forwarding network.
    always_comb begin
        o_value=values;
        for (int n=0;n<4;n++) begin
            if(write_through_match[n][0])o_value[n]=write_through_data[0];
            if(write_through_match[n][1])o_value[n]=write_through_data[1];
            if(write_through_match[n][2])o_value[n]=write_through_data[2];
        end
    end
    // The S-entry payload loaded on payload_en (PAYLOAD_NORESET: in reset too).
`define S_ENTRY_PAYLOAD \
                issued<=d2;issued.last<=d2_last;values<=raw_values;self_dep<=d2_self_dep;waw<=d2_waw;use_load<=d2_use_load;link_call<=d2.first&&prev_link&&!(d2.kind==K_DP&&d2.p.ins[20])&&!(d2.kind==K_BLOCK&&d2.p.ins[22]);late_shift<=d2.kind==K_DP&&!d2.p.fault&&late_shift_ins(d2.p.ins); \
                for(int n=0;n<4;n++)tag_class_ff[n]<={d2.tag[n]==17,d2.tag[n]==15}; \
                shift_pre_ff<={op1_class(d2),shift_controls(d2)}; \
                write_through_data<={i_wr_data_c,i_wr_data_b,i_wr_data_a}; \
                for(int n=0;n<4;n++)write_through_match[n]<= \
                    {i_wr_addr_c[d2.tag[n]],i_wen&&wt_hit_b[n],i_wen&&wt_hit_a[n]}; \
                matches_taken<=taken_match;matches_fallthrough<=fallthrough_match;
    always_ff @(posedge i_clk) begin
        if(i_reset) begin
            fenced<=0;count<=0;head_select<=2'b01;tail<=0;d2_valid<=0;out_valid<=0;redirect_ff.valid<=0;redirect_in_d2<=0;
            prev_load<=0;prev_link<=0;
            d2_owner<=0;
            previous_prefix<=0;prefix_valid<=0;previous_next_pc<=0;prefix_target<=0;
            o_pending<=0;
            if(d2_load)d2_q<=admitted;
            if(payload_en)begin
                `S_ENTRY_PAYLOAD
            end
            redirect_ff.target<=0;redirect_ff.thumb<=0;redirect_ff.link<=0;
            redirect_ff.pointer<=0;redirect_ff.count<=0;redirect_ff.action<=0;
        end else begin
            redirect_ff.valid<=0;redirect_in_d2<=0;
            if(i_ready)out_valid<=0;
            if(d2_valid&&d2.kind==K_BL_PREFIX)prefix_target<=d2.target;
            if(i_serial_continue)fenced<=0;
            if(d1_load)d1[tail]<=incoming;
            if(push)begin
                tail<=!tail;
            end
            if(accept)begin
                previous_prefix<=i_thumb&&!i_fault&&i_word[15:11]==5'b11110;
                previous_next_pc<=incoming.next_pc;
            end
            if(pop)head_select<={head_select[0],head_select[1]};
            case({push,pop})2'b10:count<=count+1'b1;2'b01:count<=count-1'b1;default:;endcase
            // Capacity alone clocks the payload. A source hazard changes
            // only validity and the owner; it never drives this wide enable.
            if(payload_en)begin
                `S_ENTRY_PAYLOAD
                // W may accept a miss and install its lock on this same
                // edge. Carry that owner to S instead of observing old locks.
                for(int src=0;src<4;src++)o_pending[src]<=d2.used[src]&&
                    i_load_valid[4]&&!i_w_load_hit&&d2.tag[src]==i_load_tag[4];
            end
            if(step)begin
                if(((d2.kind==K_CP&&(!d2.p.ins[20]||d2.p.ins[19:16]==7||d2.p.ins[15:12]==15))||
                    (d2.kind==K_MSR&&(d2.p.ins[22]||d2.p.ins[16]))||d2.kind==K_SWP||
                    d2.kind==K_SWI||d2.kind==K_UND||d2.p.fault||
                    (d2.kind==K_DP&&d2.p.ins[20]&&d2.dest[0]==15)||
                    (d2.kind==K_BLOCK&&d2.p.ins[22]&&d2.p.ins[20]&&d2.p.list[15]&&d2.last)))fenced<=1;
                out_valid<=1;
                if(d2.kind==K_BL_PREFIX)prefix_valid<=!d2.p.fault;
                else prefix_valid<=0;
                if(d2_last)begin
                    prev_link<=!d2.p.thumb&&!d2.p.fault&&(d2.p.ins&32'h0fffffff)==32'h01a0e00f;
                    prev_dest<=d2.dest[0];
                    prev_load<=d2.p.fault||!d2.p.ins[20]?2'd0:
                        d2.kind==K_MEM?((d2.p.ins[27:26]==2'b01&&!d2.p.ins[22])?2'd1:2'd2):
                        d2.kind==K_BLOCK?2'd1:2'd0;
                end
                if(d2_last)d2_valid<=0;
                else begin
                    d2_q.first<=0;d2_q.left<=d2.left-1'b1;d2_q.last<=d2.left==2;
                    d2_q.writes[1]<=d2.left==2&&d2.p.ins[21]&&
                        !(d2.p.ins[20]&&d2.p.list[d2.p.ins[19:16]]);
                    d2_q.remaining<=next_remaining;d2_q.transfer_reg<=next_register;d2_q.offset<=d2.offset+8'sd4;
                    d2_q.tag[3]<=bank({1'b0,next_register},d2.p.ins[22]&&!(d2.p.ins[20]&&d2.p.list[15])?5'h10:d2.p.mode);
                    d2_q.dest[0]<=bank({1'b0,next_register},d2.p.ins[22]&&!(d2.p.ins[20]&&d2.p.list[15])?5'h10:d2.p.mode);
                    d2_q.used[0]<=0;d2_q.used[2]<=d2.p.ins[20]&&d2.p.ins[22]&&d2.left==2&&next_register==15;
                end
                if(late_redirect)begin
                    redirect_ff.valid<=1;redirect_ff.target<=d2.target;redirect_ff.thumb<=d2.p.thumb;
                    redirect_ff.link<={d2.p.next_pc[31:1],d2.p.thumb};
                    redirect_ff.pointer<=d2.p.ras_pointer;redirect_ff.count<=d2.p.ras_count;
                    redirect_ff.action<=d2.kind==K_BL_SUFFIX||d2.p.ins[24]?2'd1:2'd0;
                end
            end
            if(d2_load)begin d2_q<=admitted;d2_owner<=!d2_owner;end
            if(new_d2)begin
                d2_valid<=1;
                if(admitted.direct&&!admitted.p.predicted&&!late_redirect)begin
                    d2_q.redirected<=1;redirect_in_d2<=1;
                    redirect_ff.valid<=1;redirect_ff.target<=admitted.target;redirect_ff.thumb<=admitted.p.thumb;
                    redirect_ff.link<={admitted.p.next_pc[31:1],admitted.p.thumb};
                    redirect_ff.pointer<=admitted.p.ras_pointer;redirect_ff.count<=admitted.p.ras_count;
                    redirect_ff.action<=admitted.kind==K_BL_SUFFIX||admitted.p.ins[24]?2'd1:2'd0;
                end
            end
            if(kill_younger)begin
                count<=0;head_select<=2'b01;tail<=0;previous_prefix<=0;prefix_valid<=0;
                if(i_flush||!redirect_in_d2)d2_valid<=0;
            end
            if(i_flush)begin fenced<=0;out_valid<=0;redirect_ff.valid<=0;end
            if(kill_younger)prev_load<=0;
            if(kill_younger)prev_link<=0;
            // A valid redirect is set only by the late (step) or the admit
            // (new_d2) branch; d2_late chooses between them without step.
            redirect_ff.target<=d2_late?d2.target:admitted.target;
            redirect_ff.thumb<=d2_late?d2.p.thumb:admitted.p.thumb;
            redirect_ff.link<=d2_late?{d2.p.next_pc[31:1],d2.p.thumb}:{admitted.p.next_pc[31:1],admitted.p.thumb};
            redirect_ff.pointer<=d2_late?d2.p.ras_pointer:admitted.p.ras_pointer;
            redirect_ff.count<=d2_late?d2.p.ras_count:admitted.p.ras_count;
            redirect_ff.action<=d2_late?(d2.kind==K_BL_SUFFIX||d2.p.ins[24]?2'd1:2'd0):
                (admitted.kind==K_BL_SUFFIX||admitted.p.ins[24]?2'd1:2'd0);
        end
    end
    assign o_held={1'b0,count}+{2'd0,d2_valid}+{2'd0,out_valid};
    assign o_valid=out_valid;assign o_pc=issued.p.pc;assign o_instruction=issued.p.ins;
    assign o_mode=issued.p.mode;assign o_raw=issued.p.raw;
    assign o_pc_base=issued.p.pc_base;assign o_next_pc=issued.p.next_pc;
    assign o_thumb=issued.p.thumb;assign o_fault=issued.p.fault;assign o_force_align=issued.p.align_pc;
    assign o_kind=issued.kind;assign o_condition=issued.condition;assign o_reg_shift=issued.reg_shift;
    assign o_writes=issued.writes;
    assign o_tag=issued.tag;assign o_used=issued.used;assign o_dest=issued.dest;
    assign o_first=issued.first;assign o_last=issued.last;assign o_reg_count=issued.p.nregs;
    assign o_offset=issued.offset;assign o_writeback_offset=issued.wb_offset;assign o_transfer_reg=issued.transfer_reg;
    assign o_branch_target=issued.target;assign o_direct=issued.direct;
    assign o_match_taken=matches_taken;assign o_match_fallthrough=matches_fallthrough;
    assign o_predicted=issued.p.predicted;assign o_pred_hit=issued.p.pred_hit;assign o_pred_target=issued.p.pred_target;
    assign o_pred_state=issued.p.pred_state;assign o_pred_kind=issued.p.pred_kind;
    assign o_ras_pointer=issued.p.ras_pointer;assign o_ras_count=issued.p.ras_count;
    assign o_redirect=redirect_ff.valid;
    assign o_redirect_thumb=redirect_ff.thumb;
    assign o_redirect_target=redirect_ff.target;
    assign o_redirect_link=redirect_ff.link;
    assign o_redirect_pointer=redirect_ff.pointer;
    assign o_redirect_count=redirect_ff.count;
    assign o_redirect_action=redirect_ff.action;
`undef S_ENTRY_PAYLOAD
endmodule
