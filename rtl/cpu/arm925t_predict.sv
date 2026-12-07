// SPDX-License-Identifier: GPL-3.0-or-later
// Fetch-cycle branch predictor. Independently implemented for this project.
// The synchronous entry read and source PC are captured on the SAME edge;
// the resulting decision chooses the following fetch without another stage.
// RAS_TOP_FF: the return stack's top, stack[pointer-1], is a register of its
// own, loaded on every edge that changes the stack or the pointer, so a
// return's predicted target (and the next fetch's I-TLB lookup) starts at a
// flop instead of the pointer's decrement and an 8:1 stack read.
// VALID_BIT: the looked-up entry's valid bit is one register, loaded from
// the valid bit of each launch candidate (redirect, predicted target,
// sequential) selected as fetch selects the launch PC, so o_hit does not
// read the bitmap through read_pc (a 256:1 mux).
// STACK_STAGED: a write of the return stack is decided late in its clock (a
// repair's action, or the fetch accepted and predicted taken), and the
// stack's 256 flip-flops sat behind that decision. Both possible writes are
// registered whole in every clock, the decision leaves a flag for each, and
// the stack takes the write a clock later; staged_over gives an entry read
// from the stack with that write in, which is what the stack was in every
// clock, and every read goes through it (the staged write chosen behind the
// read's own multiplexer, not in front of it eight times).
module arm925t_predict #(
    parameter integer ENTRIES = 256,
    localparam integer INDEX_W = $clog2(ENTRIES),
    localparam integer TAG_W = 31 - INDEX_W
) (
    input logic i_clk, i_reset, i_clear,
    input logic i_lookup,
    input logic [31:0] i_pc,
    // VALID_BIT: i_pc's candidates and its selects (arm925t_fetch launch_pc).
    input logic [31:0] i_pc_redirect, i_pc_sequential,
    input logic i_sel_redirect, i_sel_predicted,
    input logic i_thumb,
    input logic i_accept,
    input logic i_update,
    input logic [31:0] i_update_pc, i_update_target,
    input logic i_update_thumb, i_update_taken, i_update_hit,
    input logic [1:0] i_update_state, i_update_kind,
    input logic i_repair,
    input logic [2:0] i_repair_pointer,
    input logic [3:0] i_repair_count,
    input logic [1:0] i_repair_action, // 0 restore, 1 call, 2 return, 3 clear
    input logic [31:0] i_repair_link,
    input logic i_split_repair,
    input logic i_redir,
    input logic i_retry_rep,
    input logic [2:0] i_retry_ptr,
    input logic [3:0] i_retry_cnt,
    output logic o_hit, o_taken,
    output logic [31:0] o_target,
    output logic [1:0] o_state, o_kind,
    output logic [2:0] o_pointer,
    output logic [3:0] o_count
);
    localparam logic [1:0] CALL = 1, RETURN = 2;
    typedef struct packed {
        logic [TAG_W-1:0] tag;
        logic thumb;
        logic [31:0] target; // bit 0 is target instruction state
        logic [1:0] state, kind;
    } entry_t;
    entry_t write_entry, read_entry, raw_entry, buf_entry;
    logic haz_raw;
    logic [ENTRIES-1:0] valid;
    // Snapshot the bitmap, not valid[late_next_pc]. Selection from read_pc
    // runs beside the RAM tag check, never after the predicted launch mux.
    logic [ENTRIES-1:0] valid_next;
    (* dont_retime *) logic read_thumb;
    (* dont_retime *) logic [31:0] read_pc;
    (* dont_retime *) logic [2:0] pointer;
    (* dont_retime *) logic [3:0] count;
    (* ramstyle = "logic" *) logic [31:0] stack [0:7];
    (* dont_retime *) logic [31:0] ras_top;   // RAS_TOP_FF: the stack's entry at pointer - 1
    // STACK_STAGED: the write decided in the clock before, a repair's or an accepted call's.
    (* dont_retime *) logic push_r_v, push_a_v;
    (* dont_retime *) logic [2:0] push_ptr_r, push_ptr_a;
    (* dont_retime *) logic [31:0] push_link_r, push_link_a;
    wire [31:0] call_link = (read_pc + (read_thumb ? 32'd2 : 32'd4)) | {31'd0,read_thumb};
    logic [1:0] update_state;
    wire write_enable = i_update && !i_reset && !i_clear;
    wire [INDEX_W-1:0] rd_index = i_pc[INDEX_W:1];
    wire [INDEX_W-1:0] wr_index = i_update_pc[INDEX_W:1];
    wire unused = &{1'b0, i_pc[0], i_update_pc[0], i_pc_redirect[31:INDEX_W+1], i_pc_redirect[0],
                    i_pc_sequential[31:INDEX_W+1], i_pc_sequential[0], raw_entry, buf_entry,
                    read_entry.tag, read_entry.thumb};

    always_comb begin
        update_state = i_update_hit ? i_update_state : 2'b01;
        if (i_update_taken) begin
            if (update_state != 2'b11) update_state = update_state + 1'b1;
        end else if (update_state != 2'b00) update_state = update_state - 1'b1;
        write_entry = {i_update_pc[31:INDEX_W+1], i_update_thumb,
                       i_update_target, update_state, i_update_kind};
    end
    arm925t_ram_nopipe #(.WIDTH($bits(entry_t)), .DEPTH(ENTRIES)) u_entries (
        .i_clk(i_clk), .i_wr_en(write_enable), .i_rd_en(i_lookup),
        .i_wr_data(write_entry), .i_wr_addr(wr_index), .i_rd_addr(rd_index),
        .o_rd_data(read_entry), .o_mem_raw(raw_entry), .o_buf_raw(buf_entry), .o_haz_raw(haz_raw)
    );
    always_comb begin
        valid_next = valid;
        if (write_enable) valid_next[wr_index] = 1'b1;
    end
    (* keep, maxfan = 32 *) wire pred_clr = i_reset || i_clear;
    always_ff @(posedge i_clk) begin
        if (pred_clr) begin
            valid <= {ENTRIES{1'b0}};
        end else begin
            valid <= valid_next;
        end
        if (i_lookup) begin
            read_pc <= i_pc;
            read_thumb <= i_thumb;
        end
    end
    (* preserve, dont_retime *) logic read_valid_bit;
    // Read the stored bitmap directly from raw M10K / buffer_ff / ras_top in parallel,
    // before hazard_ff and RETURN muxes, so valid_predicted doesn't sit behind o_target.
    wire valid_redirect = valid[i_pc_redirect[INDEX_W:1]] ||
        (write_enable && wr_index == i_pc_redirect[INDEX_W:1]);
    (* keep *) wire valid_pred_ras = valid[ras_top[INDEX_W:1]] ||
        (write_enable && wr_index == ras_top[INDEX_W:1]);
    (* keep *) wire valid_pred_mem = valid[raw_entry.target[INDEX_W:1]] ||
        (write_enable && wr_index == raw_entry.target[INDEX_W:1]);
    (* keep *) wire valid_pred_buf = valid[buf_entry.target[INDEX_W:1]] ||
        (write_enable && wr_index == buf_entry.target[INDEX_W:1]);
    wire valid_predicted = (read_entry.kind == RETURN && count != 0) ? valid_pred_ras :
                           (haz_raw ? valid_pred_buf : valid_pred_mem);
    wire valid_sequential = valid[i_pc_sequential[INDEX_W:1]] ||
        (write_enable && wr_index == i_pc_sequential[INDEX_W:1]);
    wire valid_launch = i_sel_redirect ? valid_redirect : i_sel_predicted ? valid_predicted : valid_sequential;
    always_ff @(posedge i_clk)
        if (i_reset || i_clear) read_valid_bit <= 1'b0;
        else if (i_lookup) read_valid_bit <= valid_launch;
    // Balanced 3-LUT tag compare + state[1]/valid merge without forcing
    // a high-fanout intermediate raw_tag_eq net before o_taken.
    localparam int ID_W  = TAG_W + 1;
    localparam int N_GRP = (ID_W + 2) / 3;
    wire [ID_W-1:0] raw_id = {raw_entry.tag, raw_entry.thumb};
    wire [ID_W-1:0] buf_id = {buf_entry.tag, buf_entry.thumb};
    wire [ID_W-1:0] pc_id  = {read_pc[31:INDEX_W+1], read_thumb};
    (* keep *) logic [N_GRP-1:0] raw_id_grp, buf_id_grp;
    always_comb for (int g = 0; g < N_GRP; g++) begin
        localparam int LO = 0;
        raw_id_grp[g] = 1'b1;
        buf_id_grp[g] = 1'b1;
        for (int k = LO; k < 3; k++) if (3*g + k < ID_W) begin
            raw_id_grp[g] &= (raw_id[3*g + k] == pc_id[3*g + k]);
            buf_id_grp[g] &= (buf_id[3*g + k] == pc_id[3*g + k]);
        end
    end
    (* keep, maxfan = 6 *) wire raw_eq_a = &raw_id_grp[(N_GRP/2)-1:0];
    (* keep, maxfan = 6 *) wire raw_eq_b = &raw_id_grp[N_GRP-1:(N_GRP/2)];
    wire buf_tag_eq = &buf_id_grp;
    wire buf_hit    = read_valid_bit && buf_tag_eq;
    wire buf_taken  = buf_hit && buf_entry.state[1];
    assign o_hit   = haz_raw ? buf_hit   : (read_valid_bit && raw_eq_a && raw_eq_b);
    assign o_taken = haz_raw ? buf_taken : (read_valid_bit && raw_eq_a && raw_eq_b && raw_entry.state[1]);
    assign o_target = read_entry.kind == RETURN && count != 0 ?
                      ras_top : read_entry.target;
    function automatic logic [31:0] staged_over(input logic [2:0] at, input logic [31:0] entry);
        staged_over = (push_r_v && push_ptr_r == at) ? push_link_r :
                      (push_a_v && push_ptr_a == at) ? push_link_a : entry;
    endfunction
    /* verilator lint_off UNUSEDSIGNAL */
    wire split_unused = &{1'b0, i_repair, i_redir, i_retry_rep, i_retry_ptr, i_retry_cnt};
    /* verilator lint_on UNUSEDSIGNAL */
    wire [2:0] repair_top   = 3'(i_repair_pointer - 1'b1),
               repair_under = 3'(i_repair_pointer - 2'd2),
               retry_top    = 3'(i_retry_ptr - 1'b1),
               under        = 3'(pointer - 2'd2);
    wire       do_repair    = i_split_repair ? (i_redir || i_retry_rep) : i_repair;
    wire       do_redir_call= i_split_repair ? (i_redir && i_repair_action == CALL) : (i_repair && i_repair_action == CALL);
    always_ff @(posedge i_clk) begin
        if (push_r_v) stack[push_ptr_r] <= push_link_r;
        else if (push_a_v) stack[push_ptr_a] <= push_link_a;
        push_ptr_r  <= (i_split_repair && !i_redir) ? i_retry_ptr : i_repair_pointer;
        push_link_r <= i_repair_link;
        push_ptr_a  <= pointer;
        push_link_a <= call_link;
        push_r_v <= !i_reset && do_redir_call;
        push_a_v <= !i_reset && !do_repair && !i_clear && i_accept && o_taken && read_entry.kind == CALL;
    end
    assign o_state = o_hit ? read_entry.state : 2'b01;
    assign o_kind = read_entry.kind;
    assign o_pointer = pointer;
    assign o_count = count;

    // Repair has priority over speculative prediction. Depth/pointer are
    // restored, not contents: corruption of speculative history can only
    // cause another checked prediction miss, never an architectural write.
    // Precompute redirect-repair, retry-repair, and speculative ras_top/pointer/count
    // candidates separately from registered pointers so redirect_ff.valid only drives
    // the final 2:1 mux right before ras_top/pointer/count (saves 7 LUT levels).
    (* keep *) logic [7:0][31:0] stack_live;
    always_comb for (int e = 0; e < 8; e++)
        stack_live[e] = staged_over(e[2:0], stack[e]);
    (* keep *) wire [31:0] stack_rtop   = stack_live[repair_top];
    (* keep *) wire [31:0] stack_runder = stack_live[repair_under];
    (* keep *) logic [31:0] ras_redir_nxt, ras_retry_nxt;
    logic [2:0] redir_ptr_nxt;
    logic [3:0] redir_cnt_nxt;
    always_comb begin
        ras_redir_nxt = stack_rtop;
        redir_ptr_nxt = i_repair_pointer;
        redir_cnt_nxt = i_repair_count;
        case (i_repair_action)
            CALL: begin
                ras_redir_nxt = i_repair_link;
                redir_ptr_nxt = i_repair_pointer + 1'b1;
                redir_cnt_nxt = i_repair_count == 8 ? 4'd8 : i_repair_count + 1'b1;
            end
            RETURN: if (i_repair_count != 0) begin
                ras_redir_nxt = stack_runder;
                redir_ptr_nxt = i_repair_pointer - 1'b1;
                redir_cnt_nxt = i_repair_count - 1'b1;
            end
            2'd3: begin
                redir_ptr_nxt = 3'd0;
                redir_cnt_nxt = 4'd0;
            end
            default: ;
        endcase
        ras_retry_nxt = stack_live[retry_top];
    end
    // Precompute speculative taken RAS top BEFORE late raw_eq_a / o_taken arrives,
    // so o_taken drives only one final 3-input 2:1 mux right at ras_top|d.
    (* keep *) wire [31:0] ras_taken_cand = (read_entry.kind == CALL) ? call_link :
        ((read_entry.kind == RETURN && count != 0) ? stack_live[under] : ras_top);
    (* keep *) wire [31:0] ras_nonspec_nxt = i_reset ? ras_top :
        (i_split_repair ? (i_redir ? ras_redir_nxt : (i_retry_rep ? ras_retry_nxt : ras_top))
                        : (i_repair ? ras_redir_nxt : ras_top));
    (* keep *) wire [2:0] ptr_taken_cand = (read_entry.kind == CALL) ? (pointer + 1'b1) :
        ((read_entry.kind == RETURN && count != 0) ? (pointer - 1'b1) : pointer);
    (* keep *) wire [3:0] cnt_taken_cand = (read_entry.kind == CALL) ? ((count == 4'd8) ? 4'd8 : (count + 1'b1)) :
        ((read_entry.kind == RETURN && count != 0) ? (count - 1'b1) : count);
    (* keep *) wire [2:0] ptr_nonspec_nxt = i_reset ? 3'd0 :
        (i_split_repair ? (i_redir ? redir_ptr_nxt : (i_retry_rep ? i_retry_ptr : (i_clear ? 3'd0 : pointer)))
                        : (i_repair ? redir_ptr_nxt : (i_clear ? 3'd0 : pointer)));
    (* keep *) wire [3:0] cnt_nonspec_nxt = i_reset ? 4'd0 :
        (i_split_repair ? (i_redir ? redir_cnt_nxt : (i_retry_rep ? i_retry_cnt : (i_clear ? 4'd0 : count)))
                        : (i_repair ? redir_cnt_nxt : (i_clear ? 4'd0 : count)));
    (* keep, maxfan = 8 *) logic [3:0] take_spec_ras_g;
    (* keep *) wire take_spec_ptr = !i_reset && !do_repair && !i_clear && i_accept && o_taken;
    (* keep *) wire take_spec_cnt = !i_reset && !do_repair && !i_clear && i_accept && o_taken;
    (* keep *) logic [31:0] ras_top_d;
    (* keep *) wire  [2:0]  pointer_d = take_spec_ptr ? ptr_taken_cand : ptr_nonspec_nxt;
    (* keep *) wire  [3:0]  count_d   = take_spec_cnt ? cnt_taken_cand : cnt_nonspec_nxt;
    always_comb for (int g = 0; g < 4; g++) begin
        take_spec_ras_g[g] = !i_reset && !do_repair && !i_clear && i_accept && o_taken;
        ras_top_d[g*8 +: 8] = take_spec_ras_g[g] ? ras_taken_cand[g*8 +: 8] : ras_nonspec_nxt[g*8 +: 8];
    end
    always_ff @(posedge i_clk) begin
        ras_top <= ras_top_d;
        pointer <= pointer_d;
        count   <= count_d;
    end
endmodule
