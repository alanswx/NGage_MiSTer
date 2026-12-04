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
// DIR_HISTORY: a branch's own last two outcomes take part in its direction.
// Beside each entry lie those two outcomes (a RAM of their own), the
// two-bit counter the entry always had and a two-bit counter for each
// value of the two outcomes (a RAM in two copies: one read with the entry
// at a lookup, one read at an update). Where the counter the history
// selects is saturated it gives the direction; otherwise the entry's own
// counter does, as before.
// The history is kept ahead of the outcomes: an accepted prediction of an
// entry shifts its own direction in, since in a short loop the branch is
// fetched again before its last outcome is known and a history of known
// outcomes alone would be a different one at every other fetch. The
// history a prediction was made with travels with the instruction in the
// two bits that carried the entry's counter (o_state, i_update_state). An
// update moves the counter of that history and the entry's own, from the
// set's present state, a clock after the entry itself is written (the RAM
// forwards a write to a read of the same clock, so updates in consecutive
// clocks see each other). It writes the history only where the prediction
// was not the outcome's: with a repair in its clock (the redirect of the
// branch it trains), the travelled history with the outcome shifted in,
// which also undoes what the wrong path shifted in behind it; and where no
// entry was found at the fetch, when every counter starts unsaturated at
// the outcome, so that a new branch is predicted by the entry's own
// counter until a history has repeated. A history left wrong (a wrong
// path's fetch of another branch, an update dropped behind a repair's)
// costs that branch one prediction and is repaired by it.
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
        logic [1:0] kind;
    } entry_t;
    // DIR_HISTORY. HISTORY is the width of o_state and i_update_state.
    localparam integer HISTORY = 2;
    typedef struct packed {
        logic [1:0] state;                       // the entry's own counter
        logic [(1<<HISTORY)-1:0][1:0] counter;   // one for each history
    } counters_t;
    entry_t write_entry, read_entry;
    logic [ENTRIES-1:0] valid;
    // Snapshot the bitmap, not valid[late_next_pc]. Selection from read_pc
    // runs beside the RAM tag check, never after the predicted launch mux.
    logic [ENTRIES-1:0] valid_next;
    (* dont_retime *) logic read_thumb;
    (* dont_retime *) logic [31:0] read_pc;
    (* dont_retime *) logic [2:0] pointer;
    (* dont_retime *) logic [3:0] count;
    logic [31:0] stack [0:7];
    (* dont_retime *) logic [31:0] ras_top;   // RAS_TOP_FF: the stack's entry at pointer - 1
    // STACK_STAGED: the write decided in the clock before, a repair's or an accepted call's.
    (* dont_retime *) logic push_r_v, push_a_v;
    (* dont_retime *) logic [2:0] push_ptr_r, push_ptr_a;
    (* dont_retime *) logic [31:0] push_link_r, push_link_a;
    wire [31:0] call_link = (read_pc + (read_thumb ? 32'd2 : 32'd4)) | {31'd0,read_thumb};
    wire write_enable = i_update && !i_reset && !i_clear;
    wire [INDEX_W-1:0] rd_index = i_pc[INDEX_W:1];
    wire [INDEX_W-1:0] wr_index = i_update_pc[INDEX_W:1];
    wire unused = &{1'b0, i_pc[0], i_update_pc[0], i_pc_redirect[31:INDEX_W+1], i_pc_redirect[0],
                    i_pc_sequential[31:INDEX_W+1], i_pc_sequential[0]};

    always_comb
        write_entry = {i_update_pc[31:INDEX_W+1], i_update_thumb,
                       i_update_target, i_update_kind};
    arm925t_ram_nopipe #(.WIDTH($bits(entry_t)), .DEPTH(ENTRIES)) u_entries (
        .i_clk(i_clk), .i_wr_en(write_enable), .i_rd_en(i_lookup),
        .i_wr_data(write_entry), .i_wr_addr(wr_index), .i_rd_addr(rd_index),
        .o_rd_data(read_entry)
    );
    always_comb begin
        valid_next = valid;
        if (write_enable) valid_next[wr_index] = 1'b1;
    end
    always_ff @(posedge i_clk) begin
        if (i_reset || i_clear) begin
            valid <= {ENTRIES{1'b0}};
        end else begin
            valid <= valid_next;
        end
        if (i_lookup) begin
            read_pc <= i_pc;
            read_thumb <= i_thumb;
        end
    end
    (* dont_retime *) logic read_valid_bit;
    // Read the stored bitmap independently of the late update enable.
    // A same-edge write bypasses the selected bit, after the wide read mux.
    wire valid_redirect = valid[i_pc_redirect[INDEX_W:1]] ||
        (write_enable && wr_index == i_pc_redirect[INDEX_W:1]);
    wire valid_predicted = valid[o_target[INDEX_W:1]] ||
        (write_enable && wr_index == o_target[INDEX_W:1]);
    wire valid_sequential = valid[i_pc_sequential[INDEX_W:1]] ||
        (write_enable && wr_index == i_pc_sequential[INDEX_W:1]);
    wire valid_launch = i_sel_redirect ? valid_redirect : i_sel_predicted ? valid_predicted : valid_sequential;
    always_ff @(posedge i_clk)
        if (i_reset || i_clear) read_valid_bit <= 1'b0;
        else if (i_lookup) read_valid_bit <= valid_launch;
    assign o_hit = read_valid_bit && read_entry.tag == read_pc[31:INDEX_W+1] &&
                   read_entry.thumb == read_thumb;
    // DIR_HISTORY
    counters_t counters_read, counters_old, counters_new;
    logic [HISTORY-1:0] history_read, history_write;
    logic history_wr;
    logic [INDEX_W-1:0] history_index;
    (* dont_retime *) logic train_v, train_taken, train_hit, train_repair;
    (* dont_retime *) logic [HISTORY-1:0] train_history;   // the history the prediction was made with
    (* dont_retime *) logic [INDEX_W-1:0] train_index;
    arm925t_ram_nopipe #(.WIDTH($bits(counters_t)), .DEPTH(ENTRIES)) u_counters_lookup (
        .i_clk(i_clk), .i_wr_en(train_v), .i_rd_en(i_lookup),
        .i_wr_data(counters_new), .i_wr_addr(train_index), .i_rd_addr(rd_index),
        .o_rd_data(counters_read)
    );
    arm925t_ram_nopipe #(.WIDTH($bits(counters_t)), .DEPTH(ENTRIES)) u_counters_train (
        .i_clk(i_clk), .i_wr_en(train_v), .i_rd_en(write_enable),
        .i_wr_data(counters_new), .i_wr_addr(train_index), .i_rd_addr(wr_index),
        .o_rd_data(counters_old)
    );
    arm925t_ram_nopipe #(.WIDTH(HISTORY), .DEPTH(ENTRIES)) u_history (
        .i_clk(i_clk), .i_wr_en(history_wr), .i_rd_en(i_lookup),
        .i_wr_data(history_write), .i_wr_addr(history_index), .i_rd_addr(rd_index),
        .o_rd_data(history_read)
    );
    function automatic logic [1:0] moved(input logic [1:0] counter, input logic taken);
        moved = taken ? (counter == 2'b11 ? 2'b11 : counter + 1'b1) :
                        (counter == 2'b00 ? 2'b00 : counter - 1'b1);
    endfunction
    always_comb begin
        counters_new = counters_old;
        if (!train_hit) begin
            counters_new.state = train_taken ? 2'b10 : 2'b01;
            counters_new.counter = {(1<<HISTORY){train_taken ? 2'b10 : 2'b01}};
        end else begin
            counters_new.counter[train_history] = moved(counters_old.counter[train_history], train_taken);
            counters_new.state = moved(counters_old.state, train_taken);
        end
    end
    always_ff @(posedge i_clk) begin
        train_v <= write_enable;
        train_index <= wr_index;
        train_taken <= i_update_taken;
        train_hit <= i_update_hit;
        train_history <= i_update_state;
        train_repair <= i_repair;
    end
    wire [1:0] read_counter = counters_read.counter[history_read];
    assign o_taken = o_hit && (read_counter[1] == read_counter[0] ? read_counter[1] : counters_read.state[1]);
    // The history's one write port: an update's (a new entry, a repair)
    // before an accepted prediction's.
    wire train_history_wr = train_v && (!train_hit || train_repair);
    assign history_wr = train_history_wr || (i_accept && o_hit);
    assign history_index = train_history_wr ? train_index : read_pc[INDEX_W:1];
    assign history_write = !train_history_wr ? {history_read[HISTORY-2:0], o_taken} :
                           !train_hit ? {HISTORY{train_taken}} : {train_history[HISTORY-2:0], train_taken};
    assign o_target = read_entry.kind == RETURN && count != 0 ?
                      ras_top : read_entry.target;
    function automatic logic [31:0] staged_over(input logic [2:0] at, input logic [31:0] entry);
        staged_over = (push_r_v && push_ptr_r == at) ? push_link_r :
                      (push_a_v && push_ptr_a == at) ? push_link_a : entry;
    endfunction
    wire [2:0] repair_top = 3'(i_repair_pointer - 1'b1), repair_under = 3'(i_repair_pointer - 2'd2),
               under = 3'(pointer - 2'd2);
    always_ff @(posedge i_clk) begin
        if (push_r_v) stack[push_ptr_r] <= push_link_r;
        else if (push_a_v) stack[push_ptr_a] <= push_link_a;
        push_ptr_r  <= i_repair_pointer;
        push_link_r <= i_repair_link;
        push_ptr_a  <= pointer;
        push_link_a <= call_link;
        push_r_v <= !i_reset && i_repair && i_repair_action == CALL;
        push_a_v <= !i_reset && !i_repair && !i_clear && i_accept && o_taken && read_entry.kind == CALL;
    end
    assign o_state = history_read;   // DIR_HISTORY: back in i_update_state at the update
    assign o_kind = read_entry.kind;
    assign o_pointer = pointer;
    assign o_count = count;

    // Repair has priority over speculative prediction. Depth/pointer are
    // restored, not contents: corruption of speculative history can only
    // cause another checked prediction miss, never an architectural write.
    always_ff @(posedge i_clk) begin
        if (i_reset) begin
            pointer <= 0;
            count <= 0;
        end else if (i_repair) begin
            pointer <= i_repair_pointer;
            count <= i_repair_count;
            ras_top <= staged_over(repair_top, stack[repair_top]);
            case (i_repair_action)
                CALL: begin
                    ras_top <= i_repair_link;
                    pointer <= i_repair_pointer + 1'b1;
                    count <= i_repair_count == 8 ? 4'd8 : i_repair_count + 1'b1;
                end
                RETURN: if (i_repair_count != 0) begin
                    ras_top <= staged_over(repair_under, stack[repair_under]);
                    pointer <= i_repair_pointer - 1'b1;
                    count <= i_repair_count - 1'b1;
                end
                2'd3: begin pointer <= 0; count <= 0; end
                default: ;
            endcase
        end else if (i_clear) begin
            pointer <= 0; count <= 0;
        end else if (i_accept && o_taken) begin
            case (read_entry.kind)
                CALL: begin
                    ras_top <= call_link;
                    pointer <= pointer + 1'b1;
                    if (count != 8) count <= count + 1'b1;
                end
                RETURN: if (count != 0) begin
                    ras_top <= staged_over(under, stack[under]);
                    pointer <= pointer - 1'b1;
                    count <= count - 1'b1;
                end
                default: ;
            endcase
        end
    end
endmodule
