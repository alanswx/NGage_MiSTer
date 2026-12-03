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
    logic [1:0] update_state;
    // Upper PC bits spread word-aligned ARM branches across the whole table.
    // The upper bits remain in the tag, so an alias cannot become a false hit.
    function automatic logic [INDEX_W-1:0] btb_index(input logic [31:0] pc);
        return pc[INDEX_W:1] ^ pc[2*INDEX_W:INDEX_W+1];
    endfunction

    wire write_enable = i_update && !i_reset && !i_clear;
    wire [INDEX_W-1:0] rd_index = btb_index(i_pc);
    wire [INDEX_W-1:0] wr_index = btb_index(i_update_pc);
    wire unused = &{1'b0, i_pc[0], i_update_pc[0], i_pc_redirect[31:INDEX_W+1], i_pc_redirect[0],
                    i_pc_sequential[31:INDEX_W+1], i_pc_sequential[0]};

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
    wire [INDEX_W-1:0] redirect_index = btb_index(i_pc_redirect);
    wire [INDEX_W-1:0] predicted_index = btb_index(o_target);
    wire [INDEX_W-1:0] sequential_index = btb_index(i_pc_sequential);
    wire valid_redirect = valid[redirect_index] ||
        (write_enable && wr_index == redirect_index);
    wire valid_predicted = valid[predicted_index] ||
        (write_enable && wr_index == predicted_index);
    wire valid_sequential = valid[sequential_index] ||
        (write_enable && wr_index == sequential_index);
    wire valid_launch = i_sel_redirect ? valid_redirect : i_sel_predicted ? valid_predicted : valid_sequential;
    always_ff @(posedge i_clk)
        if (i_reset || i_clear) read_valid_bit <= 1'b0;
        else if (i_lookup) read_valid_bit <= valid_launch;
    assign o_hit = read_valid_bit && read_entry.tag == read_pc[31:INDEX_W+1] &&
                   read_entry.thumb == read_thumb;
    assign o_taken = o_hit && read_entry.state[1];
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
    assign o_state = o_hit ? read_entry.state : 2'b01;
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
