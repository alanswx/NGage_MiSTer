// SPDX-License-Identifier: GPL-3.0-or-later
// S operand forwarding selects registered M/W producer records, newest
// first. Two lanes allow long multiply/base-writeback pairs.
// Match and hazard decisions are registered before this data selector.
module arm925t_forward (
    input logic [3:0][31:0] i_value,
    input logic [3:0][4:0] i_grant,
    input logic [1:0][1:0][31:0] i_producer_value,
    output logic [3:0][31:0] o_value
);
    // The five one-hot grants (M lane1/0, W lane1/0, RF) are registered
    // before S. This module contains only a masked data OR tree.
    // Split into two parallel single-LUT cones (4-input M pair vs 6-input W+own)
    // so producer values traverse only 1 LUT + 2-input OR instead of 3-4 LUTs.
    (* keep *) logic [3:0][31:0] fwd_m, fwd_w_own;
    always_comb for(int s=0;s<4;s++)begin
        fwd_m[s]     = (i_producer_value[0][1]&{32{i_grant[s][0]}}) |
                       (i_producer_value[0][0]&{32{i_grant[s][1]}});
        fwd_w_own[s] = (i_producer_value[1][1]&{32{i_grant[s][2]}}) |
                       (i_producer_value[1][0]&{32{i_grant[s][3]}}) |
                       (i_value[s]&{32{i_grant[s][4]}});
        o_value[s]   = fwd_m[s] | fwd_w_own[s];
    end
endmodule
