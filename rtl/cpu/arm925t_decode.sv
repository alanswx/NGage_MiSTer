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
    input logic i_done_forward,
    input logic i_a_pass_ok,
    input logic [1:0] i_forward_advance_pair,
    input logic [2:0][1:0][1:0] i_forward_write_pair,
    input logic [2:0][1:0] i_forward_load_pair,
    input logic [1:0][1:0] i_next_load_valid_pair,
    output logic o_load_wait,
    // Tags/eligibility of the producers that will exist after this edge.
    input logic [1:0][1:0][5:0] i_forward_tag, i_advance_tag,
    input logic [1:0][5:0] i_advance_a_tag, i_advance_skid_tag,
    input logic i_advance_skid,
    input logic i_forward_advance,
    input logic [1:0][1:0] i_forward_write,
    input logic [1:0] i_forward_load,
    (* dont_retime, maxfan = 16 *) output logic [3:0][4:0] o_forward_grant,
    (* preserve, dont_retime *) output logic [3:0][1:0] o_rot1_sel,
    (* dont_retime *) output logic [3:0][1:0][1:0] o_forward_match,
    output logic [3:0] o_early,
    // The S-entry instruction writes a register it also reads (ldr r2,[r2],
    // add r2,r2,#4). D2's WAW check lets it pass an older pending load of
    // that register; such a writer must not take an unaccepted W short hit.
    output logic o_self_dep,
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
    output logic [31:0] o_op1_const,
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
        logic [2:0] m_enc;
        logic [3:0] first, kind;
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
        logic [4:0] blk_mode;
        logic blk_w1_cfg, blk_u2_cfg, fence_cfg;
    } decoded_t;
    typedef struct packed {
        logic valid, thumb;
        logic [31:0] target, link;
        logic [2:0] pointer;
        logic [3:0] count;
        logic [1:0] action;
    } redirect_t;
    (* dont_retime *) redirect_t redirect_ff;
    (* preserve *) logic redirect_valid_fetch_ff;
    (* dont_retime *) logic redirect_in_d2;
    (* dont_retime, ramstyle = "logic" *) packet_t d1[0:1];
    (* dont_retime *) logic tail;
    (* preserve, dont_retime *) logic [7:0][1:0] head_sel_rep;
    (* dont_retime *) logic [1:0] count;
    (* dont_retime *) logic d2_valid, out_valid;
    (* preserve, dont_retime *) logic [3:0] out_valid_rep;
    (* dont_retime *) decoded_t d2_q, issued;
    typedef struct packed {
        logic first, last;
        logic [4:0] left;
        logic writes1;
        logic [15:0] remaining;
        logic [3:0] transfer_reg;
        logic signed [7:0] offset;
        logic [5:0] tag3, dest0;
        logic used0, used2;
    } d2_blk_t;
    (* preserve, dont_retime *) d2_blk_t d2_blk;
    (* preserve, dont_retime, maxfan = 24 *) logic [3:0][5:0] d2_rf_tag;
    (* dont_retime *) logic d2_redirected;
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic d2_blk_t blk_of(input decoded_t r);
        blk_of = '{first: r.first, last: r.last, left: r.left, writes1: r.writes[1],
                   remaining: r.remaining, transfer_reg: r.transfer_reg, offset: r.offset,
                   tag3: r.tag[3], dest0: r.dest[0], used0: r.used[0], used2: r.used[2]};
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    wire unused_d2q = &{1'b0, d2_q.p, d2_q.first, d2_q.last, d2_q.left, d2_q.writes[1],
                        d2_q.remaining, d2_q.transfer_reg, d2_q.offset, d2_q.tag[3],
                        d2_q.dest[0], d2_q.used[0], d2_q.used[2], d2_q.redirected};
    decoded_t d2;   // D2's record: d2_q, with its packet from the owned bank (D2_BANKS)
    (* dont_retime *) packet_t d2_bank [0:1];
    logic d2_owner;
    always_comb begin
        d2=d2_q;
        d2.p=d2_bank[d2_owner];
        d2.first=d2_blk.first; d2.last=d2_blk.last; d2.left=d2_blk.left;
        d2.writes[1]=d2_blk.writes1; d2.remaining=d2_blk.remaining;
        d2.transfer_reg=d2_blk.transfer_reg; d2.offset=d2_blk.offset;
        d2.tag[3]=d2_blk.tag3; d2.dest[0]=d2_blk.dest0;
        d2.used[0]=d2_blk.used0; d2.used[2]=d2_blk.used2;
        d2.redirected=d2_redirected;
    end
    always_ff @(posedge i_clk) d2_bank[!d2_owner]<=admitted.p;
    (* dont_retime *) logic [3:0][31:0] values;
    (* preserve, dont_retime *) logic [3:0][3:0][1:0] write_through_sel;
    (* dont_retime *) logic [2:0][31:0] write_through_data;
    typedef struct packed {
        logic [3:0][5:0] tag;
        logic [3:0] used, early;
        logic [1:0][5:0] dest;
        logic [1:0] writes;
    } d2_haz_t;
    (* preserve, dont_retime *) d2_haz_t d2_haz;
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic d2_haz_t haz_of(input decoded_t r);
        haz_of = '{tag: r.tag, used: r.used, early: r.early, dest: r.dest, writes: r.writes};
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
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
    logic [2:0] transfer_m_enc;
    logic [3:0][31:0] raw_values;
    logic push, pop, accept, shortcut, new_d2, late_redirect, step, kill_younger, taken_match, fallthrough_match;
    (* keep, maxfan = 24 *) logic fast_select;
    logic [3:0] early_used, early_hazard;
    logic load_hazard;
    (* dont_retime *) logic fenced;
    logic unused;
    assign unused = &{1'b0, expanded[33:32], issued.left, issued.remaining, issued.redirected,
        issued.blk_mode, issued.blk_w1_cfg, issued.blk_u2_cfg, issued.fence_cfg, issued.p.m_enc, i_rf_value,
        fast_arm_twos[31], fast_thumb_twos[31], i_forward_advance, i_forward_write, i_forward_load,
        i_next_load_tag, i_next_load_valid_pair[0][0], i_next_load_valid_pair[1][0],
        i_advance_tag[0]};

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
    function automatic [2:0] mode_enc(input logic [4:0] mode);
        case (mode)
            5'h11: return 3'd1;
            5'h12: return 3'd2;
            5'h13: return 3'd3;
            5'h1b: return 3'd4;
            5'h17: return 3'd5;
            default: return 3'd0;
        endcase
    endfunction
    // 7-input 1-ALM bank mapper using 3-bit pre-encoded mode (replaces 9-input 3-LUT bank()).
    function automatic [5:0] bank4(input logic [3:0] r, input logic [2:0] m_enc);
        if (m_enc == 3'd1 && r >= 4'd8 && r <= 4'd14)
            return {2'b0, r} + 6'd10;
        else if (m_enc >= 3'd2 && (r == 4'd13 || r == 4'd14))
            return {2'b0, r} + {2'b0, m_enc, 1'b0} + 6'd8;
        else
            return {2'b0, r};
    endfunction
    function automatic [5:0] bank_spsr(input logic [2:0] m_enc);
        return (m_enc == 3'd0) ? 6'd17 : (6'd34 + {3'd0, m_enc});
    endfunction
    // Split ARM classifier into parallel independent cones (arm_khi, arm_k00_imm, arm_k00_reg)
    // so 16-bit arm_empty_list never enters the DP/MUL/MEM/MSR k_00 cone (saves 3 LUT levels).
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic [3:0] classify_arm_khi(input logic [31:0] ins, input logic empty_list, input logic [4:0] mode);
        case (ins[27:25])
            3'b111:  return ins[24] ? K_SWI : ((ins[4] && ins[11:8]==4'hf && mode != 5'h10) ? K_CP : K_UND);
            3'b101:  return K_BRANCH;
            3'b100:  return empty_list ? K_UND : K_BLOCK;
            3'b011:  return ins[4] ? K_UND : K_MEM;
            3'b010:  return K_MEM;
            default: return K_UND;
        endcase
    endfunction
    function automatic [3:0] classify_arm_k00_imm(input logic [31:0] ins);
        if ((ins & 32'h0fb0f000) == 32'h0320f000) return K_MSR;
        else if (!(!ins[20] && ins[24:23] == 2'b10)) return K_DP;
        else return K_UND;
    endfunction
    function automatic [3:0] classify_arm_k00_reg(input logic [31:0] ins);
        logic [3:0] k;
        k = K_UND;
        if ((ins & 32'h0fc000f0) == 32'h00000090) k = K_MUL;
        else if ((ins & 32'h0f8000f0) == 32'h00800090) k = K_MULL;
        else if ((ins & 32'h0fb00ff0) == 32'h01000090) k = K_SWP;
        else if ((ins & 32'h0ffffff0) == 32'h012fff10) k = K_BX;
        else if ((ins & 32'h0fbf0fff) == 32'h010f0000) k = K_MRS;
        else if ((ins & 32'h0fb0fff0) == 32'h0120f000) k = K_MSR;
        else if (ins[7] && ins[4] && ins[6:5] != 0) k = (!ins[20] && ins[6]) ? K_UND : K_MEM;
        else if (!(ins[7] && ins[4]) && !(!ins[20] && ins[24:23] == 2'b10)) k = K_DP;
        return k;
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    // Direct 16-bit Thumb classifier (runs in parallel with arm925t_mode_decoder
    // before d1[0..1], removing 6 LUT levels of post-queue classify on d1 -> d2).
    function automatic [3:0] classify_thumb(input logic [15:0] w);
        if (w[15:12] == 4'b1111)      return w[11] ? K_BL_SUFFIX : K_BL_PREFIX;
        else if (w[15:12] == 4'b1110) return w[11] ? K_UND : K_BRANCH;
        else if (w[15:12] == 4'b1101) return w[11:8] == 4'b1111 ? K_SWI :
                                             w[11:8] == 4'b1110 ? K_UND : K_BRANCH;
        else if (w[15:12] == 4'b1100) return w[7:0] == 8'd0 ? K_UND : K_BLOCK;
        else if (w[15:12] == 4'b1011) return w[11:8] == 4'b0000 ? K_DP :
                                             w[10:9] == 2'b10 ? (w[8:0] == 9'd0 ? K_UND : K_BLOCK) : K_UND;
        else if (w[15:12] == 4'b1010) return K_DP;
        else if (w[15:13] == 3'b100)  return K_MEM;
        else if (w[15:13] == 3'b011)  return K_MEM;
        else if (w[15:12] == 4'b0101) return K_MEM;
        else if (w[15:11] == 5'b01001) return K_MEM;
        else if (w[15:10] == 6'b010001) begin
            if (w[9:8] == 2'b11) return (!w[7] && w[2:0] == 3'b000) ? K_BX : K_UND;
            else return K_DP;
        end else if (w[15:10] == 6'b010000) return w[9:6] == 4'b1101 ? K_MUL : K_DP;
        else return K_DP;
    endfunction

    // A suffix is kept as its own architectural record. Paired target
    // optimization uses the dedicated prefix register, not Thumb expansion.
    arm925t_mode_decoder u_thumb (
        .i_instruction(i_word),.i_instruction_valid(1'b1),.i_offset(11'd0),
        .i_prev_prefix(1'b0),.i_irq(1'b0),.i_fiq(1'b0),.i_cpsr_ff_t(i_thumb),
        .o_instruction(expanded),.o_und(thumb_und),.o_force32_align(thumb_align),
        .o_instruction_valid(),.o_irq(),.o_fiq()
    );
    (* keep *) wire arm_empty_list = (i_word[15:0] == 16'd0);
    (* keep *) wire [3:0] arm_khi     = classify_arm_khi(i_word, arm_empty_list, i_mode);
    (* keep *) wire [3:0] arm_k00_imm = classify_arm_k00_imm(i_word);
    (* keep *) wire [3:0] arm_k00_reg = classify_arm_k00_reg(i_word);
    (* keep *) wire [3:0] arm_kind_eff = (i_word[31:28] == 4'hf) ? K_UND :
        (i_word[27:26] != 2'b00) ? arm_khi : (i_word[25] ? arm_k00_imm : arm_k00_reg);
    (* keep *) wire [3:0] thumb_kind = classify_thumb(i_word[15:0]);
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
        incoming.mode=i_mode;incoming.m_enc=mode_enc(i_mode);incoming.thumb=i_thumb;incoming.fault=i_fault;
        incoming.und=thumb_und;incoming.align_pc=thumb_align;incoming.half_branch=expanded[34];
        incoming.list=reg_list;incoming.rest=clear_first(reg_list);
        incoming.nregs=popcount16(reg_list);incoming.first=first16(reg_list[14:0]);
        incoming.paired=previous_prefix && i_thumb && i_pc==previous_next_pc;
        incoming.predicted=i_predicted;incoming.pred_hit=i_pred_hit;incoming.pred_target=i_pred_target;
        incoming.pred_state=i_pred_state;incoming.pred_kind=i_pred_kind;
        incoming.ras_pointer=i_ras_pointer;incoming.ras_count=i_ras_count;
        incoming.kind=i_thumb ? thumb_kind : arm_kind_eff;
    end
    always_comb begin : g_front_mux
        localparam int PW = $bits(packet_t);
        localparam int SL = (PW + 7) / 8;
        logic [PW-1:0] p0, p1, pf;
        p0 = d1[0]; p1 = d1[1];
        for (int b = 0; b < PW; b++)
            pf[b] = (p0[b] & head_sel_rep[b / SL][0]) | (p1[b] & head_sel_rep[b / SL][1]);
        front = packet_t'(pf);
    end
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
        fast_branch.p.list=0;fast_branch.p.rest=0;fast_branch.p.nregs=0;fast_branch.p.first=0;fast_branch.p.kind=K_BRANCH;
        fast_branch.kind=K_BRANCH;fast_branch.condition=4'he;
        fast_branch.dest[0]=bank4(4'd14,incoming.m_enc);
        fast_branch.writes[0]=!i_thumb&&i_word[24];
        fast_branch.first=1;fast_branch.last=1;fast_branch.direct=1;
        fast_branch.target=i_thumb?fast_thumb_sum:fast_arm_sum;
    end
    always_comb begin
        decoded=decoded_t'(0);decoded.p=front;
        decoded.kind=front.kind;
        decoded.condition=front.ins[31:28];
        if (decoded.kind==K_BL_PREFIX || decoded.kind==K_BL_SUFFIX ||
            (front.thumb&&decoded.kind==K_UND) || (!front.thumb&&front.ins[31:28]==4'hf)) decoded.condition=4'he;
        decoded.reg_shift=decoded.kind==K_DP&&!front.ins[25]&&front.ins[4];
        decoded.tag[0]=bank4(front.ins[19:16],front.m_enc);
        decoded.tag[1]=bank4(front.ins[3:0],front.m_enc);
        decoded.tag[2]=bank_spsr(front.m_enc);
        decoded.tag[3]=bank4(front.ins[15:12],front.m_enc);
        decoded.dest[0]=decoded.tag[3];decoded.dest[1]=decoded.tag[0];
        decoded.first=1;decoded.last=1;
        decoded.left=front.nregs;decoded.remaining=front.rest;decoded.transfer_reg=front.first;
        decoded.wb_offset=front.ins[23] ? $signed({1'b0,front.nregs,2'b0}) : -$signed({1'b0,front.nregs,2'b0});
        decoded.offset=front.ins[23] ? (front.ins[24]?8'sd4:8'sd0) : decoded.wb_offset+(front.ins[24]?8'sd0:8'sd4);
        transfer_m_enc=front.ins[22]&&!(front.ins[20]&&front.list[15])?3'd0:front.m_enc;
        decoded.blk_mode={2'b0,transfer_m_enc};
        decoded.blk_w1_cfg=front.ins[21]&&!(front.ins[20]&&front.list[front.ins[19:16]]);
        decoded.blk_u2_cfg=front.ins[20]&&front.ins[22];
        case (decoded.kind)
            K_DP: begin
                decoded.used[0]=front.ins[24:21]!=4'd13&&front.ins[24:21]!=4'd15;
                decoded.used[1]=!front.ins[25];decoded.used[2]=decoded.reg_shift;
                if (decoded.reg_shift) decoded.tag[2]=bank4(front.ins[11:8],front.m_enc);
                if (front.ins[20]&&front.ins[15:12]==15) begin decoded.tag[3]=bank_spsr(front.m_enc);decoded.used[3]=1;end
            end
            K_MRS:begin decoded.used[2]=1;if(!front.ins[22])decoded.tag[2]=6'd17;end
            K_MSR:begin decoded.used[1]=!front.ins[25];decoded.used[2]=front.ins[22];end
            K_BX:decoded.used[1]=1;
            K_MEM:begin decoded.used[0]=1;decoded.used[1]=front.ins[27:26]==1?front.ins[25]:!front.ins[22];decoded.used[3]=!front.ins[20];end
            K_BLOCK:begin
                decoded.tag[3]=bank4(front.first,transfer_m_enc);
                decoded.dest[0]=decoded.tag[3];decoded.used[0]=1;decoded.used[3]=!front.ins[20];
                decoded.last=front.nregs==1;
                decoded.used[2]=front.ins[20]&&front.ins[22]&&decoded.last&&front.first==15;
            end
            K_CP:decoded.used[3]=!front.ins[20];
            K_SWP:decoded.used=4'b0011;
            K_MUL,K_MULL:begin
                decoded.tag[2]=bank4(front.ins[11:8],front.m_enc);
                decoded.used=4'b0110;
                if(front.ins[21])decoded.used=decoded.kind==K_MUL?4'b1110:4'b1111;
                if(decoded.kind==K_MUL)decoded.dest[0]=decoded.tag[0];
            end
            K_BRANCH,K_BL_PREFIX:decoded.dest[0]=bank4(4'd14,front.m_enc);
            K_BL_SUFFIX:begin decoded.tag[0]=bank4(4'd14,front.m_enc);decoded.used[0]=!front.paired;decoded.dest[0]=decoded.tag[0];end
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
        case(decoded.kind)
            K_DP:begin
                decoded.early[1]=decoded.used[1]&&front.ins[11:4]!=0;
                decoded.early[2]=decoded.reg_shift;
            end
            K_MEM:begin
                // AGU_PAR: A sums each base candidate with the record's own
                // offset, so a register offset is read before the S/A edge.
                decoded.early[1]=decoded.used[1];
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
        decoded.fence_cfg=front.fault||
            (decoded.kind==K_CP&&(!front.ins[20]||front.ins[19:16]==7||front.ins[15:12]==15))||
            (decoded.kind==K_MSR&&(front.ins[22]||front.ins[16]))||
            decoded.kind==K_SWP||decoded.kind==K_SWI||decoded.kind==K_UND||
            (decoded.kind==K_DP&&front.ins[20]&&decoded.dest[0]==15)||
            (decoded.kind==K_BLOCK&&front.ins[22]&&front.ins[20]&&front.list[15]);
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
    // Normal-load repair is compared before its data register, alongside
    // D2/S admission. Refresh against the held owner when S cannot advance.
    always_ff @(posedge i_clk) begin
        if(i_reset||i_flush)o_return_match<=0;
        else for(int src=0;src<4;src++)
            o_return_match[src]<=i_return_next_valid&&i_return_next_tag==
                ((!out_valid||i_ready)?d2.tag[src]:issued.tag[src]);
    end
    // Both identities are compared in parallel with completion, and both
    // done_forward=0 and done_forward=1 branches are evaluated ahead of the
    // final 2:1 mux so request_live -> o_ack_fast -> done_forward sees one LUT.
    // Compare both possible next-M owners (A vs skid) in parallel from registers
    // before selecting by registered i_advance_skid, avoiding memory_state -> mux -> compare.
    // Avoid sv2v packed-array runtime indexing (which infers 32:1 Mux trees),
    // and keep held_new_m_a local in u_decode so CSE doesn't pull it into u_execute.
    logic [3:0][1:0] d2_new_m_a, d2_new_m_skid, held_new_m_skid;
    (* keep *) logic [3:0][1:0] held_new_m_a;
    always_comb for(int src=0;src<4;src++)for(int lane=0;lane<2;lane++)begin
        d2_new_m_a[src][lane]      = d2.tag[src]     == i_advance_a_tag[lane];
        d2_new_m_skid[src][lane]   = d2.tag[src]     == i_advance_skid_tag[lane];
        held_new_m_a[src][lane]    = issued.tag[src] == i_advance_a_tag[lane];
        held_new_m_skid[src][lane] = issued.tag[src] == i_advance_skid_tag[lane];
    end
    (* keep *) logic [3:0][1:0][1:0] d2_cand0, d2_cand1, held_cand0, held_cand1;
    always_comb for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)begin
        d2_cand0[src][prod][lane]   = d2.tag[src]     == i_forward_tag[prod][lane];
        d2_cand1[src][prod][lane]   = (prod==0) ? (i_advance_skid ? d2_new_m_skid[src][lane]   : d2_new_m_a[src][lane])   : (d2.tag[src]     == i_advance_tag[1][lane]);
        held_cand0[src][prod][lane] = issued.tag[src] == i_forward_tag[prod][lane];
        held_cand1[src][prod][lane] = (prod==0) ? (i_advance_skid ? held_new_m_skid[src][lane] : held_new_m_a[src][lane]) : (issued.tag[src] == i_advance_tag[1][lane]);
    end
    (* keep, maxfan = 16 *) wire step_ready_grant  = !out_valid_rep[0] || i_ready;
    (* keep, maxfan = 16 *) wire step_ready_fmatch = !out_valid_rep[1] || i_ready;
    (* keep *) logic [2:0][3:0][1:0][1:0] fmatch_d2_cand, fmatch_held_cand, fmatch_step_cand;
    always_comb for(int c=0;c<3;c++)begin
        logic adv;
        adv = i_forward_advance_pair[(c != 0) ? 1 : 0];
        for(int src=0;src<4;src++)for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)begin
            fmatch_d2_cand[c][src][prod][lane]   = d2.used[src]&&i_forward_write_pair[c][prod][lane]&&(adv ? d2_cand1[src][prod][lane]   : d2_cand0[src][prod][lane]);
            fmatch_held_cand[c][src][prod][lane] = issued.used[src]&&i_forward_write_pair[c][prod][lane]&&(adv ? held_cand1[src][prod][lane] : held_cand0[src][prod][lane]);
        end
        fmatch_step_cand[c] = step_ready_fmatch ? fmatch_d2_cand[c] : fmatch_held_cand[c];
    end
    always_ff @(posedge i_clk)begin
        if(i_reset||i_flush)o_forward_match<=0;
        else o_forward_match<=!i_done_forward ? fmatch_step_cand[0] :
            (i_a_pass_ok ? fmatch_step_cand[2] : fmatch_step_cand[1]);
    end
    // Select d2 vs held by step_ready_grant FIRST (3-input LUT per candidate), so late
    // (i_done_forward, i_a_pass_ok) enter 1 single 5-input half-ALM LUT on o_forward_grant|d.
    (* keep *) logic [2:0][3:0][4:0] grant_d2_cand, grant_held_cand, grant_step_cand;
    (* keep *) logic [2:0][1:0] rot1_d2_cand, rot1_held_cand;
    (* keep *) logic [1:0] rot1_d2_mux, rot1_held_mux;
    (* keep *) logic [3:0][4:0] o_forward_grant_d;
    (* keep *) logic [3:0][1:0] o_rot1_sel_d;
    always_comb begin
        logic [1:0][1:0] dm_d2, dm_held;
        logic seen_d2, seen_held, adv;
        grant_d2_cand='0; grant_held_cand='0;
        rot1_d2_cand='0;  rot1_held_cand='0;
        for(int c=0;c<3;c++)begin
            adv = i_forward_advance_pair[(c != 0) ? 1 : 0];
            for(int src=0;src<4;src++)begin
                for(int prod=0;prod<2;prod++)for(int lane=0;lane<2;lane++)begin
                    dm_d2[prod][lane]=i_forward_write_pair[c][prod][lane]&&d2.used[src]&&
                        (adv ? d2_cand1[src][prod][lane] : d2_cand0[src][prod][lane])&&
                        !(lane==0&&i_forward_load_pair[c][prod]&&prod==0);
                    dm_held[prod][lane]=i_forward_write_pair[c][prod][lane]&&issued.used[src]&&
                        (adv ? held_cand1[src][prod][lane] : held_cand0[src][prod][lane])&&
                        !(lane==0&&i_forward_load_pair[c][prod]&&prod==0);
                end
                if(src==1)begin
                    rot1_d2_cand[c]   = (i_reset||i_flush) ? 2'd0 :
                                        dm_d2[0][1]        ? 2'd0 :
                                        dm_d2[0][0]        ? 2'd1 :
                                        dm_d2[1][1]        ? 2'd2 : 2'd3;
                    rot1_held_cand[c] = (i_reset||i_flush) ? 2'd0 :
                                        dm_held[0][1]      ? 2'd0 :
                                        dm_held[0][0]      ? 2'd1 :
                                        dm_held[1][1]      ? 2'd2 : 2'd3;
                end
                seen_d2=0; seen_held=0;
                for(int rank=0;rank<4;rank++)begin
                    grant_d2_cand[c][src][rank]=!(i_reset||i_flush)&&dm_d2[rank/2][1-rank%2]&&!seen_d2;
                    seen_d2|=dm_d2[rank/2][1-rank%2];
                    grant_held_cand[c][src][rank]=!(i_reset||i_flush)&&dm_held[rank/2][1-rank%2]&&!seen_held;
                    seen_held|=dm_held[rank/2][1-rank%2];
                end
                grant_d2_cand[c][src][4]=(i_reset||i_flush)||!seen_d2;
                grant_held_cand[c][src][4]=(i_reset||i_flush)||!seen_held;
            end
            grant_step_cand[c] = step_ready_grant ? grant_d2_cand[c] : grant_held_cand[c];
        end
        rot1_d2_mux    = !i_done_forward ? rot1_d2_cand[0]    : (i_a_pass_ok ? rot1_d2_cand[2]    : rot1_d2_cand[1]);
        rot1_held_mux  = !i_done_forward ? rot1_held_cand[0]  : (i_a_pass_ok ? rot1_held_cand[2]  : rot1_held_cand[1]);
        o_forward_grant_d = !i_done_forward ? grant_step_cand[0] : (i_a_pass_ok ? grant_step_cand[2] : grant_step_cand[1]);
        for(int q=0;q<4;q++)
            o_rot1_sel_d[q] = (!out_valid_rep[q] || i_ready) ? rot1_d2_mux : rot1_held_mux;
    end
    always_ff @(posedge i_clk) begin
        o_forward_grant <= o_forward_grant_d;
        o_rot1_sel      <= o_rot1_sel_d;
    end
    // Cofactor o_load_wait wrt (i_ready, i_done_forward) so all 6-bit tag compares
    // run from early flops (i_load_tag[1]=a_a_dest[0], i_load_tag[0]=d_dest[0]) and
    // (i_ready, i_done_forward) meet in ONE single 6-LUT packed directly on o_load_wait|d.
    (* keep *) logic lw_r0_df0, lw_r0_df1, lw_r1_df0, lw_r1_df1;
    always_comb begin
        logic adv0, adv1, d2_p0_r0, held_p0_r0, d2_p0_r1;
        logic d2_p1_df0, d2_p1_df1, held_p1_df0, held_p1_df1;
        logic [5:0] tag_r1;
        adv0 = i_forward_advance_pair[0];
        adv1 = i_forward_advance_pair[1];
        tag_r1 = out_valid_rep[0] ? i_load_tag[0] : i_load_tag[1];
        d2_p0_r0 = 1'b0; held_p0_r0 = 1'b0; d2_p0_r1 = 1'b0;
        d2_p1_df0 = 1'b0; d2_p1_df1 = 1'b0; held_p1_df0 = 1'b0; held_p1_df1 = 1'b0;
        for(int src=0;src<4;src++)begin
            d2_p0_r0    |= d2.used[src]     && (d2.tag[src]     == i_load_tag[1]);
            held_p0_r0  |= issued.used[src] && (issued.tag[src] == i_load_tag[1]);
            d2_p0_r1    |= d2.used[src]     && (d2.tag[src]     == tag_r1);
            d2_p1_df0   |= d2.used[src]     && d2.early[src]     && (adv0 ? d2_cand1[src][0][0]   : d2_cand0[src][0][0]);
            d2_p1_df1   |= d2.used[src]     && d2.early[src]     && (adv1 ? d2_cand1[src][0][0]   : d2_cand0[src][0][0]);
            held_p1_df0 |= issued.used[src] && issued.early[src] && (adv0 ? held_cand1[src][0][0] : held_cand0[src][0][0]);
            held_p1_df1 |= issued.used[src] && issued.early[src] && (adv1 ? held_cand1[src][0][0] : held_cand0[src][0][0]);
        end
        lw_r0_df0 = !(i_reset||i_flush) && (
            (i_next_load_valid[0]        && (!out_valid_rep[0] ? d2_p0_r0  : held_p0_r0)) ||
            (i_next_load_valid_pair[0][1]&& (!out_valid_rep[0] ? d2_p1_df0 : held_p1_df0)));
        lw_r0_df1 = !(i_reset||i_flush) && (
            (i_next_load_valid[0]        && (!out_valid_rep[0] ? d2_p0_r0  : held_p0_r0)) ||
            (i_next_load_valid_pair[1][1]&& (!out_valid_rep[0] ? d2_p1_df1 : held_p1_df1)));
        lw_r1_df0 = !(i_reset||i_flush) && (
            (i_next_load_valid[1]        && d2_p0_r1) ||
            (i_next_load_valid_pair[0][1]&& d2_p1_df0));
        lw_r1_df1 = !(i_reset||i_flush) && (
            (i_next_load_valid[1]        && d2_p0_r1) ||
            (i_next_load_valid_pair[1][1]&& d2_p1_df1));
    end
    (* keep *) wire o_load_wait_d = i_ready ? (i_done_forward ? lw_r1_df1 : lw_r1_df0) :
                                              (i_done_forward ? lw_r0_df1 : lw_r0_df0);
    always_ff @(posedge i_clk)
        o_load_wait <= o_load_wait_d;
    assign next_remaining=clear_first(d2.remaining);
    assign next_register=first16(d2.remaining[14:0]);
    assign taken_match=d2.p.pred_target=={d2.target[31:1],d2.p.thumb};
    assign fallthrough_match=d2.p.pred_target=={d2.p.next_pc[31:1],d2.p.thumb};
    assign kill_younger=i_flush||redirect_ff.valid;
    assign o_ready=count<2&&!kill_younger;
    assign accept=i_valid&&o_ready;
    assign fast_select=count==0&&!i_fault&&
        (i_thumb?i_word[15:11]==5'b11100:i_word[31:25]==7'b1110101);
    assign shortcut=accept&&fast_select&&(!d2_valid||(step&&d2.last));
    assign push=accept&&!shortcut;
    // PAYLOAD_FREE: the same terms without kill_younger (or step's i_flush).
    // Split hazard into two balanced cones (haz_lock_early vs haz_prod) and pre-factor
    // d2_step_gate / redir_step_gate in parallel so d2_load_rep and redirect_ff.valid
    // each see a single 6-LUT after haz_* instead of a 5-LUT chain.
    logic haz_lock_early, haz_prod;
    (* keep *) wire d2_has_input = (count != 0) || (i_valid && fast_select);
    // READY_LAST: the S-entry's capacity joins the two hazard terms in one
    // late select (d2_go). Every D2-side next state is "d2_go ? the value
    // if D2 may step : the value if it holds", both from registers, so the
    // capacity (A's finish, behind W's cache hit) is one level from D2's
    // registers instead of inside each load condition. With S full and not
    // ready nothing steps, which is the hazard case's value exactly; under
    // !i_flush i_ready and i_ready_payload are the same signal.
    wire redir_ok = !redirect_ff.valid || redirect_in_d2;
    (* keep, maxfan = 16 *) wire d2_go = !haz_lock_early && !haz_prod && (!out_valid_rep[2] || i_ready_payload);
    (* keep, maxfan = 16 *) wire d2_load_e1 = d2_has_input && (!d2_valid || (d2_blk.last && redir_ok));
    wire d2_load = d2_go ? d2_load_e1 : (d2_has_input && !d2_valid);
    (* keep, maxfan = 16 *) wire d2_load_rep = d2_load;
    (* keep, maxfan = 12 *) wire payload_en=!out_valid_rep[3]||i_ready_payload;
    (* keep, maxfan = 12 *) wire payload_en_val=!out_valid_rep[3]||i_ready_payload;
    wire d1_load=count<2;
    assign new_d2=pop||shortcut;
    assign admitted=fast_select?fast_branch:decoded;
    assign late_redirect=step&&d2.direct&&!d2.redirected&&(!d2.p.predicted||!taken_match);
    wire d2_late=d2_valid&&d2.direct&&!d2.redirected&&(!d2.p.predicted||!taken_match);
    wire admit_has_new = !kill_younger && ((count != 0) || (accept && fast_select));
    wire admit_unpred_dir = admitted.direct && !admitted.p.predicted;
    wire step_h1 = !i_flush && d2_valid && redir_ok;   // READY_LAST: as if S has room
    (* keep *) wire rin_d2_h0 = !i_reset && admit_has_new && !d2_valid && admit_unpred_dir;
    (* keep *) wire rin_d2_h1 = !i_reset && admit_has_new && (!d2_valid || (step_h1 && d2_blk.last)) &&
                                admit_unpred_dir && !(step_h1 && d2_late);
    (* keep *) wire d2_red_h0 = rin_d2_h0 ? 1'b1 : ((d2_has_input && !d2_valid) ? admitted.redirected : d2_redirected);
    (* keep *) wire d2_red_h1 = rin_d2_h1 ? 1'b1 : (d2_load_e1 ? admitted.redirected : d2_redirected);
    (* keep *) wire redirect_in_d2_d = d2_go ? rin_d2_h1 : rin_d2_h0;
    (* keep *) wire d2_redirected_d  = d2_go ? d2_red_h1 : d2_red_h0;
    wire admit_redir = admit_has_new && admit_unpred_dir;
    (* keep *) wire redir_no_d2     = !i_flush && !d2_valid && admit_redir;
    (* keep *) wire redir_step_gate = !i_flush && d2_valid && (!redirect_ff.valid || redirect_in_d2) && (d2_late || (d2_blk.last && admit_redir));
    // Only operands consumed before the S/A edge need the early ALU lock.
    // Plain ALU inputs and store data can use A's precomputed late token.
    // Use dedicated low-fanout d2_haz shadow registers so d2_q's 242-load fanout
    // stays off the critical o_hazard -> step_raw -> d2_load path.
    assign early_used=d2_haz.early;
    always_comb begin
        early_hazard=0;
        for(int src=0;src<4;src++)for(int pending=0;pending<4;pending++)
            early_hazard[src]|=early_used[src]&&i_early_valid[pending]&&d2_haz.tag[src]==i_early_tag[pending];
    end
    logic [5:0] producer_hazard;
    always_comb begin
        logic [3:0] reads;
        logic [1:0] writes;
        for(int pending=0;pending<6;pending++)begin
            for(int src=0;src<4;src++)
                reads[src]=d2_haz.used[src] && d2_haz.tag[src]==i_load_tag[pending];
            for(int dst=0;dst<2;dst++)
                writes[dst]=d2_haz.writes[dst] && d2_haz.dest[dst]==i_load_tag[pending];
            producer_hazard[pending]=i_load_valid[pending] &&
                ((!i_load_speculate[pending] || pending==0) ?
                    ((|reads)||(|writes)) :
                    ((pending==1 && |(reads & d2_haz.early)) ||
                     ((|writes) && !(|reads) && !(pending==4 && i_w_load_hit))));
        end
        load_hazard=(|producer_hazard) ||
            (d2_haz.writes[0] && i_locked[d2_haz.dest[0]]) ||
            (d2_haz.writes[1] && i_locked[d2_haz.dest[1]]);
    end
    (* keep, maxfan = 16 *) wire haz_lock_early_w = fenced || (|early_hazard) ||
        (d2_haz.writes[0]&&i_locked[d2_haz.dest[0]]) || (d2_haz.writes[1]&&i_locked[d2_haz.dest[1]]) ||
        (d2_haz.used[0]&&i_locked[d2_haz.tag[0]])    || (d2_haz.used[1]&&i_locked[d2_haz.tag[1]]) ||
        (d2_haz.used[2]&&i_locked[d2_haz.tag[2]])    || (d2_haz.used[3]&&i_locked[d2_haz.tag[3]]);
    (* keep, maxfan = 16 *) wire haz_prod_w = |producer_hazard;
    assign haz_lock_early = haz_lock_early_w;
    assign haz_prod       = haz_prod_w;
    assign o_hazard = d2_valid && (haz_lock_early || haz_prod);
    wire redirect_valid_nxt = redir_no_d2 || (redir_step_gate && d2_go);
    (* keep *) wire can_step_base = d2_valid && !haz_lock_early && !haz_prod && (!redirect_ff.valid || redirect_in_d2);
    (* keep *) wire out_valid_if_ready = !i_reset && !i_flush && can_step_base;
    (* keep *) wire out_valid_if_hold  = !i_reset && !i_flush && (can_step_base || out_valid);
    (* keep *) wire out_valid_d        = i_ready ? out_valid_if_ready : out_valid_if_hold;
    (* keep *) logic [3:0] out_valid_rep_d;
    always_comb for (int r = 0; r < 4; r++)
        out_valid_rep_d[r] = i_ready ? out_valid_if_ready : out_valid_if_hold;
    assign step=d2_valid&&redir_ok&&d2_go&&!i_flush;
    // Precompute d2_haz next-state candidates so i_ready drives only a single
    // 2:1 mux on the 15 block-stepped d2_haz bits (with zero ena pin usage).
    wire can_blk_step = !i_flush && can_step_base && !d2.last;
    wire [5:0] blk_bank_c = bank4(next_register, d2_q.blk_mode[2:0]);
    wire       blk_w1_c   = d2_blk.left == 2 && d2_q.blk_w1_cfg;
    wire       blk_u2_c   = d2_q.blk_u2_cfg && d2_blk.left == 2 && next_register == 15;
    d2_haz_t d2_haz_blk_step;
    d2_blk_t d2_blk_step;
    always_comb begin
        d2_haz_blk_step           = d2_haz;
        d2_haz_blk_step.writes[1] = blk_w1_c;
        d2_haz_blk_step.tag[3]    = blk_bank_c;
        d2_haz_blk_step.dest[0]   = blk_bank_c;
        d2_haz_blk_step.used[0]   = 1'b0;
        d2_haz_blk_step.used[2]   = blk_u2_c;
        d2_blk_step               = '{
            first:        1'b0,
            last:         (d2_blk.left == 5'd2),
            left:         (d2_blk.left - 5'd1),
            writes1:      blk_w1_c,
            remaining:    next_remaining,
            transfer_reg: next_register,
            offset:       (d2_blk.offset + 8'sd4),
            tag3:         blk_bank_c,
            dest0:        blk_bank_c,
            used0:        1'b0,
            used2:        blk_u2_c
        };
    end
    // Commute earlier i_ready/i_ready_payload INSIDE d2_haz/d2_blk candidates so
    // late haz_lock_early / haz_prod drive ONE single 4-input half-ALM LUT on |d.
    (* keep, maxfan = 16 *) wire d2_load_h0  = d2_has_input && !d2_valid;
    wire d2_load_h1 = d2_load_e1;
    (* keep, maxfan = 16 *) wire blk_step_h1 = !i_flush && d2_valid && !d2_blk.last && redir_ok;
    (* keep *) d2_haz_t d2_haz_h0, d2_haz_h1;
    (* keep *) d2_blk_t d2_blk_h0, d2_blk_h1;
    assign d2_haz_h0 = d2_load_h0 ? haz_of(admitted) : d2_haz;
    assign d2_haz_h1 = d2_load_h1 ? haz_of(admitted) : (blk_step_h1 ? d2_haz_blk_step : d2_haz);
    assign d2_blk_h0 = d2_load_h0 ? blk_of(admitted) : d2_blk;
    assign d2_blk_h1 = d2_load_h1 ? blk_of(admitted) : (blk_step_h1 ? d2_blk_step : d2_blk);
    (* keep *) wire d2_haz_t d2_haz_d     = d2_go ? d2_haz_h1      : d2_haz_h0;
    (* keep *) wire d2_blk_t d2_blk_d     = d2_go ? d2_blk_h1      : d2_blk_h0;
    (* keep *) logic [2:0][5:0] d2_rf_tag02_h0, d2_rf_tag02_h1, d2_rf_tag02_d;
    always_comb for (int s = 0; s < 3; s++) begin
        d2_rf_tag02_h0[s] = d2_load_h0 ? admitted.tag[s] : d2_rf_tag[s];
        d2_rf_tag02_h1[s] = d2_load_h1 ? admitted.tag[s] : d2_rf_tag[s];
        d2_rf_tag02_d[s]  = d2_go ? d2_rf_tag02_h1[s] : d2_rf_tag02_h0[s];
    end
    (* keep *) wire [5:0] rf_tag3_step = (d2_blk.last ? d2_has_input : 1'b0) ? admitted.tag[3] :
                                         (d2_blk.last ? d2_blk.tag3          : blk_bank_c);
    (* keep *) wire [5:0] rf_tag3_hold = (d2_has_input && !d2_valid) ? admitted.tag[3] : d2_blk.tag3;
    (* keep *) wire rf_tag3_act = !i_flush && d2_valid && redir_ok && (d2_blk.last ? d2_has_input : 1'b1);
    (* keep *) wire [5:0]    rf_tag3_e1   = rf_tag3_act ? rf_tag3_step : rf_tag3_hold;
    (* keep *) wire [5:0]    d2_rf_tag3_d = d2_go ? rf_tag3_e1 : rf_tag3_hold;
    (* keep *) wire          d2_owner_d   = !i_reset && (d2_go ? (d2_load_h1 ? !d2_owner : d2_owner)
                                                                                        : (d2_load_h0 ? !d2_owner : d2_owner));
    (* keep *) wire pop_h0  = !kill_younger && (count != 0) && !d2_valid;
    (* keep *) wire pop_h1  = !kill_younger && (count != 0) && (!d2_valid || (d2_blk.last && redir_ok));
    (* keep *) wire pop_now = d2_go ? pop_h1 : pop_h0;
    assign pop = pop_now;
    (* keep *) wire hs_rst = i_reset || kill_younger;
    (* keep *) logic [7:0][1:0] head_sel_d;
    always_comb for (int k = 0; k < 8; k++)
        head_sel_d[k] = hs_rst ? 2'b01 : (pop_now ? {head_sel_rep[k][0], head_sel_rep[k][1]} : head_sel_rep[k]);
    assign o_rf_tag=d2_rf_tag;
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
    (* maxfan = 1, dont_retime *) logic [31:0] op1_const_ff;
    (* dont_retime *) logic [3:0][1:0] tag_class_ff;
    assign o_tag_class=tag_class_ff;
    assign o_shift_pre={shift_pre_ff[18:16],shift_pre_ff[15:0]};
    assign o_op1_const=op1_const_ff;
    // WT_TAGS: the tag compares, from registers; the late enable joins after.
    logic [3:0] wt_hit_a, wt_hit_b;
    always_comb for(int n=0;n<4;n++)begin
        wt_hit_a[n]=i_wr_tag_a!=16&&i_wr_tag_a<40&&i_wr_tag_a==d2.tag[n];
        wt_hit_b[n]=i_wr_pair&&i_wr_tag_b!=16&&i_wr_tag_b<40&&i_wr_tag_b==d2.tag[n];
    end
    // Encode registered write-through priority C > B > A > RF as a 2-bit binary
    // index so o_value is a 6-input (single Cyclone V 6-LUT) 4:1 mux instead of 2 LUTs.
    (* keep *) logic [3:0][1:0] wt_sel_wen0, wt_sel_wen1;
    (* keep *) logic [3:0][3:0][1:0] wt_sel_d;
    always_comb for (int n=0; n<4; n++) begin
        wt_sel_wen0[n] = i_wr_addr_c[d2.tag[n]] ? 2'd3 : 2'd0;
        wt_sel_wen1[n] = i_wr_addr_c[d2.tag[n]] ? 2'd3 : (wt_hit_b[n] ? 2'd2 : (wt_hit_a[n] ? 2'd1 : 2'd0));
        for (int q=0; q<4; q++)
            wt_sel_d[q][n] = !payload_en ? write_through_sel[q][n] : (i_wen ? wt_sel_wen1[n] : wt_sel_wen0[n]);
    end
    always_comb begin
        for (int n=0; n<4; n++) begin
            for (int q=0; q<4; q++) begin
                case (write_through_sel[q][n])
                    2'd1: o_value[n][q*8 +: 8] = write_through_data[0][q*8 +: 8];
                    2'd2: o_value[n][q*8 +: 8] = write_through_data[1][q*8 +: 8];
                    2'd3: o_value[n][q*8 +: 8] = write_through_data[2][q*8 +: 8];
                    default: o_value[n][q*8 +: 8] = values[n][q*8 +: 8];
                endcase
            end
        end
    end
    // The S-entry payload loaded on payload_en (PAYLOAD_NORESET: in reset too).
`define S_ENTRY_PAYLOAD \
                issued<=d2;self_dep<=d2_self_dep; \
                for(int n=0;n<4;n++)tag_class_ff[n]<={d2.tag[n]==17,d2.tag[n]==15}; \
                shift_pre_ff<={op1_class(d2),shift_controls(d2)}; \
                op1_const_ff<=((d2.kind==K_DP||d2.kind==K_MSR)&&d2.p.ins[25]) ? {24'd0,d2.p.ins[7:0]} : (d2.reg_shift ? d2.p.pc_base+32'd4 : d2.p.pc_base); \
                matches_taken<=taken_match;matches_fallthrough<=fallthrough_match;
    wire unused_can_blk = can_blk_step;
    always_ff @(posedge i_clk) begin
        write_through_sel <= wt_sel_d;
        redirect_in_d2    <= redirect_in_d2_d;
        d2_redirected     <= d2_redirected_d;
        out_valid         <= out_valid_d;
        out_valid_rep     <= out_valid_rep_d;
        d2_haz            <= d2_haz_d;
        d2_blk            <= d2_blk_d;
        d2_rf_tag[2:0]    <= d2_rf_tag02_d;
        d2_rf_tag[3]      <= d2_rf_tag3_d;
        d2_owner          <= d2_owner_d;
        head_sel_rep      <= head_sel_d;
        if(i_reset) begin
            fenced<=0;count<=0;tail<=0;d2_valid<=0;redirect_ff.valid<=0;redirect_valid_fetch_ff<=0;
            previous_prefix<=0;prefix_valid<=0;previous_next_pc<=0;prefix_target<=0;
            o_pending<=0;
            if(d2_load_rep)begin d2_q<=admitted;end
            if(payload_en)begin
                `S_ENTRY_PAYLOAD
            end
            if(payload_en_val)begin
                values<=raw_values;
                write_through_data<={i_wr_data_c,i_wr_data_b,i_wr_data_a};
            end
            redirect_ff.target<=0;redirect_ff.thumb<=0;redirect_ff.link<=0;
            redirect_ff.pointer<=0;redirect_ff.count<=0;redirect_ff.action<=0;
        end else begin
            redirect_ff.valid<=redirect_valid_nxt;redirect_valid_fetch_ff<=redirect_valid_nxt;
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
            if(payload_en_val)begin
                values<=raw_values;
                write_through_data<={i_wr_data_c,i_wr_data_b,i_wr_data_a};
            end
            if(step)begin
                if(d2_q.fence_cfg&&d2_blk.last)fenced<=1;
                if(d2.kind==K_BL_PREFIX)prefix_valid<=!d2.p.fault;
                else prefix_valid<=0;
                if(d2.last)d2_valid<=0;
            end
            if(d2_load_rep)begin d2_q<=admitted;end
            if(new_d2)begin
                d2_valid<=1;
            end
            if (late_redirect) ;
            if(kill_younger)begin
                count<=0;tail<=0;previous_prefix<=0;prefix_valid<=0;
                if(i_flush||!redirect_in_d2)d2_valid<=0;
            end
            if(i_flush)begin fenced<=0;end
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
    assign o_redirect=redirect_valid_fetch_ff;
    wire unused_load_hazard = load_hazard;
    assign o_redirect_thumb=redirect_ff.thumb;
    assign o_redirect_target=redirect_ff.target;
    assign o_redirect_link=redirect_ff.link;
    assign o_redirect_pointer=redirect_ff.pointer;
    assign o_redirect_count=redirect_ff.count;
    assign o_redirect_action=redirect_ff.action;
`undef S_ENTRY_PAYLOAD
endmodule
