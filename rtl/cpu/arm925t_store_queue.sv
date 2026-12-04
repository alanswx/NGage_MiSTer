// SPDX-License-Identifier: GPL-3.0-or-later
// Ordered FIFO for permission-checked physical write misses. The requester
// acknowledges a CPU store only on i_push. Errors complete buffered writes,
// matching TI925T's documented buffered-abort behavior. A source arbiter
// must keep later memory transactions behind o_busy (including the last
// pop/new-push bubble). CYC/payload describe the next registered bus beat.
//
// Sixteen entries, full at thirteen. On the phone the seventeenth store of
// a burst is the first that waits, and it and every store behind it then
// goes in 6.1 clocks after the one before (QDProbe's m.burst, 2026-11-30:
// 16, 24 and 32 stores cost 17.7, 66.4 and 115.6 clocks; TI SPRU671 gives
// a buffer of 17 words). This queue hands its first word to the bus three
// clocks after it came and one every six clocks from then, so three have
// left by the seventeenth store: full at sixteen made the twentieth store
// the first to wait (40 and 74 clocks on the system bench), full at
// thirteen the seventeenth. Four entries until 2026-12-03, full at
// sixteen until 2026-12-04. The entries are LUT RAM: the read is by index in the same
// clock, and the one slot a push writes is never the one that is used in
// that clock (it is read only when the queue holds nothing beyond the entry
// being taken, and o_cyc_nxt is low then), so no read-during-write check is
// needed.
module arm925t_store_queue #(
    parameter integer AW = 4
) (
    input logic i_clk, i_reset, i_push, i_take,
    input logic [31:0] i_address, i_data,
    input logic [3:0] i_ben,
    output logic o_full, o_busy, o_cyc_nxt,
    output logic [31:0] o_address_nxt, o_data_nxt,
    output logic [3:0] o_ben_nxt
);
    localparam integer DEPTH = 1 << AW;
    localparam integer FULL = 13;
    (* ramstyle = "MLAB, no_rw_check" *) logic [67:0] entries [0:DEPTH-1];
    logic [AW-1:0] head, tail, read_index;
    logic [AW:0] count, count_nxt;
    assign read_index = head + {{(AW-1){1'b0}}, i_take};
    assign {o_address_nxt, o_data_nxt, o_ben_nxt} = entries[read_index];
    // Do not forward the CPU's live tag/address/data cone to the bus mux.
    // A newly enqueued first entry launches on the following clock.
    assign o_cyc_nxt = count > {{AW{1'b0}}, i_take};
    assign o_busy = count != 0;
    always_comb begin
        count_nxt = count;
        case ({i_push, i_take})
            2'b10: count_nxt = count + 1'b1;
            2'b01: count_nxt = count - 1'b1;
            default: ;
        endcase
    end
    always_ff @(posedge i_clk) begin
        if (i_reset) begin
            head <= '0;
            tail <= '0;
            count <= '0;
            o_full <= 1'b0;
        end else begin
            count <= count_nxt;
            o_full <= count_nxt >= FULL[AW:0];
            if (i_push) begin
                entries[tail] <= {i_address, i_data, i_ben};
                tail <= tail + 1'b1;
            end
            if (i_take) head <= head + 1'b1;
        end
    end
endmodule
