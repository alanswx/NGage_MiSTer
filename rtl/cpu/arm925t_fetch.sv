// SPDX-License-Identifier: GPL-3.0-or-later
// The pipeline's F1/F2 stages and raw-word queue. The cache/TLB use the retained short-read
// interface. Prediction is attached in F1; only queue push consumes validity
// from the cache. There is no Thumb decoder or response-to-D bypass here.
// THUMB_HALF: a Thumb fetch at pc[1] stores its upper halfword in the low
// half at queue push, so decode's instruction is the queue's word without
// a thumb/pc multiplexer behind the head select.
// HEAD_FF: the queue's head entry is a register of its own, loaded on every
// edge with the entry that will be at the head after it (the next entry on
// a pop, the pushed packet when the push lands at the head, the pending
// and fault bits updated by a finishing fill), so decode reads it straight
// from flops instead of through the eight-entry select.
// QUEUE_STAGED: a push is decided late in its clock (the cache's answer for
// the fetch in F2), and the eight entries' 900 flip-flops sat behind that
// decision and the tail's decode. The pushed packet is registered whole in
// every clock with a flag and the tail it goes to, and the entry takes it
// in the next clock. The queue with that write in is what the queue was in
// every clock, and every read takes it so: the staged packet stands in for
// its entry behind the read's own select (the next entry for the head, entry
// 0 at a redirect) and in the two bits a finishing fill changes. The entries
// then load from registers alone, but for those two bits.
module arm925t_fetch #(
    parameter logic [31:0] RESET_VECTOR = 0
) (
    input logic i_clk, i_reset,
    // Backend redirect, payload and predictor update are registered by owner.
    input logic i_redirect, i_redirect_thumb,
    input logic [31:0] i_redirect_target,
    input logic [2:0] i_redirect_pointer,
    input logic [3:0] i_redirect_count,
    input logic [1:0] i_redirect_action,
    input logic [31:0] i_redirect_link,
    input logic i_predictor_clear, i_update,
    input logic [31:0] i_update_pc, i_update_target,
    input logic i_update_thumb, i_update_taken, i_update_hit,
    input logic [1:0] i_update_state, i_update_kind,
    input logic [31:0] i_data,
    input logic i_ack, i_error, i_retry,
    input logic i_fill_pending, i_fill_done, i_fill_fault,
    output logic [31:0] o_address_nxt, o_address_check, o_address,
    output logic o_use_pred_launch,
    output logic [31:0] o_pred_launch_pc, o_nonpred_launch_pc,
    output logic o_request,
    (* maxfan = 32 *) output logic o_stall,
    output logic [1:0] o_dbg_fetch,
    input logic i_ready,
    output logic o_valid,
    output logic [31:0] o_pc, o_word,
    output logic o_thumb, o_fault, o_predicted, o_pred_hit,
    output logic [31:0] o_pred_target,
    output logic [1:0] o_pred_state, o_pred_kind,
    output logic [2:0] o_ras_pointer,
    output logic [3:0] o_ras_count
);
    typedef struct packed {
        logic valid, thumb;
        logic [1:0] epoch;
        logic [31:0] pc;
    } lookup_t;
    typedef struct packed {
        logic predicted, hit;
        logic [31:0] target;
        logic [1:0] state, kind;
        logic [2:0] pointer;
        logic [3:0] count;
    } prediction_t;
    typedef struct packed {
        logic [31:0] word, pc;
        logic thumb, fault, pending;
        logic [1:0] epoch;
        prediction_t prediction;
    } packet_t;
    (* dont_retime *) lookup_t f1, f2;
    (* dont_retime *) prediction_t f2_prediction;
    (* dont_retime *) logic [31:0] sequential_pc, restart_pc;
    (* dont_retime *) logic sequential_thumb, restart_thumb, killed;
    (* dont_retime *) logic [1:0] epoch;
    (* dont_retime *) logic [2:0] tail;
    (* dont_retime *) logic [7:0] head_select;
    (* dont_retime *) logic [3:0] count;
    packet_t queue [0:7];
    // QUEUE_STAGED: the push decided in the clock before, and the queue with it.
    (* dont_retime *) logic push_v;
    (* dont_retime *) logic [2:0] push_tail;
    (* dont_retime *) packet_t push_pkt;
    prediction_t prediction;
    logic predicted, advance, push, pop, retry, launch_thumb;
    logic [31:0] launch_pc;
    // Redirect is already a backend register. Launch its RAM lookup on the
    // applying edge, rather than first copying it into sequential_pc.
    (* keep *) wire [31:0] redirect_next = {i_redirect_target[31:1],1'b0} +
                                                (i_redirect_thumb ? 32'd2 : 32'd4);
    // Both continuations are independent of the hit decision. Keep the
    // increment off the RAM -> tag -> launch-select path into sequential_pc.
    (* keep *) wire [31:0] predicted_next = {prediction.target[31:1],1'b0} +
                                              (prediction.target[0] ? 32'd2 : 32'd4);
    (* keep *) wire [31:0] sequential_next = sequential_pc +
                                              (sequential_thumb ? 32'd2 : 32'd4);
    logic unused;
    assign unused = &{1'b0, i_redirect_target[0], i_redirect_pointer, i_redirect_count,
        i_redirect_action, i_redirect_link, i_predictor_clear, i_update, i_update_pc,
        i_update_target, i_update_thumb, i_update_taken, i_update_hit,
        i_update_state, i_update_kind};

    wire redir_req = i_redirect;
    (* keep, maxfan = 16 *) wire redir_rep = i_redirect;
    wire pred_gate = f1.valid && f1.epoch == epoch && !killed;
    assign predicted = prediction.predicted && pred_gate;
    (* keep, maxfan = 12 *) wire use_pred_launch = !redir_rep && predicted;
    (* keep, maxfan = 12 *) wire use_pred_f1     = !redir_rep && predicted;
    (* keep, maxfan = 8 *)  wire use_pred_out    = !redir_rep && predicted;
    (* keep, maxfan = 8 *) wire [31:0] non_pred_launch_pc = redir_rep ? {i_redirect_target[31:1],1'b0} : sequential_pc;
    wire non_pred_launch_thumb = redir_rep ? i_redirect_thumb : sequential_thumb;
    assign launch_pc = use_pred_launch ? {prediction.target[31:1],1'b0} : non_pred_launch_pc;
    assign launch_thumb = use_pred_launch ? prediction.target[0] : non_pred_launch_thumb;
    assign o_address_nxt = launch_pc;
    assign o_use_pred_launch    = use_pred_out;
    assign o_pred_launch_pc     = {prediction.target[31:1],1'b0};
    assign o_nonpred_launch_pc  = non_pred_launch_pc;
    assign o_address_check = f1.pc;
    assign o_address = f2.pc;
    assign o_request = f2.valid && !killed && !redir_req;
    // Cache lookup metadata and the cache RAM enable advance together.
    // Queue backpressure ends here; it does not qualify the queue's D output.
    assign o_stall = (count == 8 && !killed) || (f2.valid && !i_ack);
    assign o_dbg_fetch = {f2.valid && !i_ack, count == 8 && !killed};
    assign advance = !o_stall;
    assign retry = f2.valid && i_ack && i_retry && !killed && !redir_rep;
    (* keep, maxfan = 8 *) wire retry_pred = f2.valid && i_ack && i_retry && !killed && !redir_rep;
    // Keep push_early and head_slot_match independent of late i_ack / i_retry so
    // the I-cache response drives a single 3-input gate before the 2:1 head_next mux.
    wire push_early = f2.valid && (count != 8) && !killed && !redir_rep && (f2.epoch == epoch);
    assign push = push_early && i_ack && !i_retry;
    // Registered one-hot selection avoids a binary head decoder driving all
    // packet bits. Only stored queue data appears at this boundary.
    packet_t head_select_packet, next_packet, head_next;
    (* keep *) packet_t pushed;
    (* dont_retime *) packet_t head_ff;
    wire [7:0] next_select = {head_select[6:0],head_select[7]};
    always_comb begin
        head_select_packet=packet_t'(0);
        next_packet=packet_t'(0);
        for (int q=0;q<8;q++) begin
            head_select_packet |= queue[q] & {$bits(packet_t){head_select[q]}};
            next_packet |= queue[q] & {$bits(packet_t){next_select[q]}};
        end
        // QUEUE_STAGED: the push of the clock before, where a read selects its entry.
        if (push_v && head_select[push_tail]) head_select_packet = push_pkt;
        if (push_v && next_select[push_tail]) next_packet = push_pkt;
    end
    // The packet a push writes (the queue entries' own write below).
    always_comb begin
        pushed.word = f2.thumb && f2.pc[1] ? {16'd0,i_data[31:16]} : i_data;
        pushed.pc = f2.pc;
        pushed.thumb = f2.thumb;
        pushed.epoch = f2.epoch;
        pushed.fault = i_error || (i_fill_pending && i_fill_fault);
        pushed.pending = i_fill_pending && !i_fill_done;
        pushed.prediction = f2_prediction;
    end
    // HEAD_FF: the entry at the head after this edge, with this edge's writes.
    // Put i_redirect on the outermost 2:1 mux so redirect_ff.valid never waits
    // for u_code_cache's i_ack -> head_use_pushed round-trip (when i_redirect=1,
    // push_early=0 so head_use_pushed is identically 0 anyway).
    packet_t head_redir_base, head_norm_base;
    (* keep *) packet_t head_non_push;
    (* keep *) wire head_slot_match = push_early && (pop ? next_select[tail] : head_select[tail]);
    (* keep, maxfan = 8 *) wire head_use_pushed = head_slot_match && i_ack && !i_retry;
    always_comb begin
        head_redir_base = (push_v && push_tail == 3'd0) ? push_pkt : queue[0];
        head_norm_base  = pop ? next_packet : head_ff;
        if (i_fill_done) begin
            if (head_redir_base.pending) head_redir_base.fault = head_redir_base.fault || i_fill_fault;
            head_redir_base.pending = 0;
            if (head_norm_base.pending) head_norm_base.fault = head_norm_base.fault || i_fill_fault;
            head_norm_base.pending = 0;
        end
        head_non_push = redir_rep ? head_redir_base : head_norm_base;
        head_next = head_use_pushed ? pushed : head_non_push;
    end
    always_ff @(posedge i_clk) head_ff <= head_next;
    assign o_valid = count != 0 && !head_ff.pending && head_ff.epoch == epoch;
    assign pop = o_valid && i_ready;
    assign o_pc = head_ff.pc;
    assign o_word = head_ff.word;
    assign o_thumb = head_ff.thumb;
    assign o_fault = head_ff.fault;
    assign o_predicted = head_ff.prediction.predicted;
    assign o_pred_hit = head_ff.prediction.hit;
    assign o_pred_target = head_ff.prediction.target;
    assign o_pred_state = head_ff.prediction.state;
    assign o_pred_kind = head_ff.prediction.kind;
    assign o_ras_pointer = head_ff.prediction.pointer;
    assign o_ras_count = head_ff.prediction.count;

    arm925t_predict u_predict (
            .i_clk(i_clk), .i_reset(i_reset), .i_clear(i_predictor_clear),
            .i_lookup(advance), .i_pc(launch_pc), .i_thumb(launch_thumb),
            .i_pc_redirect(i_redirect_target), .i_pc_sequential(sequential_pc),
            .i_sel_redirect(redir_rep), .i_sel_predicted(predicted),
            .i_accept(advance && f1.valid && !redir_rep && !killed),
            .i_update(i_update), .i_update_pc(i_update_pc), .i_update_target(i_update_target),
            .i_update_thumb(i_update_thumb), .i_update_taken(i_update_taken),
            .i_update_hit(i_update_hit), .i_update_state(i_update_state), .i_update_kind(i_update_kind),
            .i_repair(redir_rep || retry_pred),
            .i_repair_pointer(i_redirect_pointer),
            .i_repair_count(i_redirect_count),
            .i_repair_action(i_redirect_action),
            .i_repair_link(i_redirect_link),
            .i_split_repair(1'b1),
            .i_redir(redir_rep),
            .i_retry_rep(retry_pred),
            .i_retry_ptr(f2_prediction.pointer),
            .i_retry_cnt(f2_prediction.count),
            .o_hit(prediction.hit), .o_taken(prediction.predicted), .o_target(prediction.target),
            .o_state(prediction.state), .o_kind(prediction.kind),
            .o_pointer(prediction.pointer), .o_count(prediction.count)
        );

    // Separate entry registers prevent the queue from inferring a synchronous
    // RAM and putting its read address behind the decode backpressure chain.
    // QUEUE_STAGED: an entry takes the push of the clock before; a finishing
    // fill updates the entry as it stands in this clock, which is that push
    // where one is on its way. This clock's push goes to the stage.
    for (genvar q=0; q<8; q++) begin : g_queue
        wire staged = push_v && push_tail == q;
        wire entry_pending = staged ? push_pkt.pending : queue[q].pending;
        wire entry_fault = staged ? push_pkt.fault : queue[q].fault;
        always_ff @(posedge i_clk) begin
            if (staged) queue[q] <= push_pkt;
            if (i_fill_done) begin
                queue[q].pending <= 0;
                if (entry_pending) queue[q].fault <= entry_fault || i_fill_fault;
            end
        end
    end
    always_ff @(posedge i_clk) begin
        push_v <= push;
        push_tail <= tail;
        push_pkt <= pushed;
    end
    (* keep, maxfan = 8 *) wire use_pred_seq = !redir_rep && !retry && !killed && predicted;
    (* keep, maxfan = 8 *) logic [3:0] take_pred_seq_g;
    wire [31:0] non_pred_seq_pc = redir_rep ? redirect_next :
                                  retry      ? f2.pc :
                                  killed     ? restart_pc : sequential_next;
    wire non_pred_seq_thumb = redir_rep ? i_redirect_thumb :
                              retry      ? f2.thumb :
                              killed     ? restart_thumb : sequential_thumb;
    (* keep *) wire [31:0] seq_pc_nonpred = i_reset ? RESET_VECTOR : (advance ? non_pred_seq_pc : sequential_pc);
    (* keep *) logic [31:0] seq_pc_d;
    always_comb for (int g = 0; g < 4; g++) begin
        take_pred_seq_g[g] = !i_reset && advance && !redir_rep && !retry && !killed && predicted;
        seq_pc_d[g*8 +: 8] = take_pred_seq_g[g] ? predicted_next[g*8 +: 8] : seq_pc_nonpred[g*8 +: 8];
    end
    // Give f1 dedicated D-wires with reset folded into f1.valid and zero control-pin
    // usage on f1.pc/thumb/epoch so prediction.target/use_pred_f1 pack directly on |d.
    (* keep *) wire        f1_valid_d = !i_reset && (advance ? (redir_rep || (!retry && !killed)) : f1.valid);
    (* keep *) wire [31:0] f1_pc_nonpred = advance ? (redir_rep ? {i_redirect_target[31:1],1'b0} : sequential_pc) : f1.pc;
    (* keep *) wire [31:0] f1_pc_d    = i_reset ? 32'd0 : ((advance && use_pred_f1) ? {prediction.target[31:1],1'b0} : f1_pc_nonpred);
    (* keep *) wire        f1_thumb_nonpred = advance ? (redir_rep ? i_redirect_thumb : sequential_thumb) : f1.thumb;
    (* keep *) wire        f1_thumb_d = !i_reset && ((advance && use_pred_f1) ? prediction.target[0] : f1_thumb_nonpred);
    (* keep *) wire [1:0]  f1_epoch_d = i_reset ? 2'd0 : (advance ? (redir_rep ? (epoch + 2'd1) : epoch) : f1.epoch);
    always_ff @(posedge i_clk) begin
        f1.valid      <= f1_valid_d;
        f1.pc         <= f1_pc_d;
        f1.thumb      <= f1_thumb_d;
        f1.epoch      <= f1_epoch_d;
        sequential_pc <= seq_pc_d;
        if (i_reset) begin
            f2 <= lookup_t'(0); f2_prediction <= prediction_t'(0);
            sequential_thumb <= 0;
            restart_pc <= RESET_VECTOR; restart_thumb <= 0;
            killed <= 0; epoch <= 0; head_select <= 8'b1; tail <= 0; count <= 0;
        end else begin
            if (pop) head_select <= {head_select[6:0],head_select[7]};
            if (push) tail <= tail + 1'b1;
            case ({push,pop})
                2'b10: count <= count + 1'b1;
                2'b01: count <= count - 1'b1;
                default: ;
            endcase
            if (advance) begin
                f2 <= f1;
                f2_prediction <= prediction;
                f2_prediction.predicted <= predicted;
                sequential_thumb <= use_pred_seq ? prediction.target[0] : non_pred_seq_thumb;
                if (retry || killed || redir_rep) begin
                    f2.valid <= 0;
                end
            end
            if (redir_rep) begin
                epoch <= epoch + 1'b1;
                head_select <= 8'b1; tail <= 0; count <= 0;
                killed <= o_stall;
                restart_pc <= {i_redirect_target[31:1],1'b0};
                restart_thumb <= i_redirect_thumb;
            end else if (retry) begin
                killed <= o_stall;
                restart_pc <= f2.pc; restart_thumb <= f2.thumb;
            end else if (advance && killed) killed <= 0;
        end
    end
endmodule
