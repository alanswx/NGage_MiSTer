// SPDX-License-Identifier: GPL-3.0-or-later
// ARM data processing operation numbers are instruction bits [24:21].
// Flags are NZCV. This leaf produces candidate flags; its caller controls
// architectural writes, including condition failure and SPSR restoration.
// FAST_Z: Z without the adder or the result mux. a+b+cin is zero (mod 2^32)
// exactly when every bit's carry-in equals a^b at that bit, and the carry
// out of a zero-sum bit is a|b: (a^b) == {a[30:0]|b[30:0], cin}. Each bit
// is one function of a, b and their lower neighbours, then one AND tree.
// Logical N and Z come from the logical result itself, never the adder.
module arm925t_alu #(
    parameter logic USE_PRE = 1'b0
) (
    input  logic [31:0] i_a,
    input  logic [31:0] i_b,
    input  logic [3:0]  i_op,
    input  logic        i_arith_pre,
    input  logic [3:0]  i_logic_tt,
    input  logic [3:0]  i_flags,
    input  logic        i_shift_carry,
    output logic [31:0] o_result,
    output logic [3:0]  o_flags,
    output logic        o_arith_zero,
    output logic        o_logic_zero
);
    logic inv_a, inv_b, cin, arithmetic;
    logic [31:0] a, b;
    logic [32:0] sum;
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused = &{1'b0, i_flags[3:2], i_arith_pre, i_logic_tt};
    /* verilator lint_on UNUSEDSIGNAL */
    assign inv_a = i_op == 4'h3 || i_op == 4'h7; // RSB/RSC
    assign inv_b = i_op == 4'h2 || i_op == 4'h6 || i_op == 4'ha;
    assign cin = (i_op == 4'h5 || i_op == 4'h6 || i_op == 4'h7) ?
                 i_flags[1] : (inv_a || inv_b);
    assign a = i_a ^ {32{inv_a}};
    assign b = i_b ^ {32{inv_b}};
    assign sum = {1'b0, a} + {1'b0, b} + {32'd0, cin};
    (* keep *) logic [31:0] logic_result;
    logic arith_zero, logic_zero;
    // Explicit balanced 6-LUT reduction tree for FAST_Z so Quartus maps
    // arith_zero in 3 LUT levels from (i_a, i_b) without cascading Mux10.
    (* keep *) logic [31:0] z_bit;
    (* keep *) logic [5:0]  z_grp;
    assign z_bit[0] = (a[0] ^ b[0]) == cin;
    for (genvar k = 1; k < 32; k++) begin : g_zbit
        assign z_bit[k] = (a[k] ^ b[k]) == (a[k-1] | b[k-1]);
    end
    assign z_grp[0] = &z_bit[5:0];
    assign z_grp[1] = &z_bit[11:6];
    assign z_grp[2] = &z_bit[17:12];
    assign z_grp[3] = &z_bit[23:18];
    assign z_grp[4] = &z_bit[29:24];
    assign z_grp[5] = &z_bit[31:30];
    assign arith_zero = &z_grp;
    always_comb begin
        if (USE_PRE) begin
            for (int k = 0; k < 32; k++)
                logic_result[k] = i_logic_tt[{i_a[k], i_b[k]}];
        end else begin
            case (i_op)
                4'h0, 4'h8: logic_result = i_a & i_b;
                4'h1, 4'h9: logic_result = i_a ^ i_b;
                4'hc: logic_result = i_a | i_b;
                4'he: logic_result = i_a & ~i_b;
                4'hf: logic_result = ~i_b;
                default: logic_result = i_b;
            endcase
        end
    end
    // Explicit balanced 2-LUT 6-input NOR-AND tree for logic_zero so
    // logical NZ does not cascade 3 unbalanced LUTs after logic_result.
    (* keep *) logic [5:0] lz_grp;
    assign lz_grp[0] = ~(|logic_result[5:0]);
    assign lz_grp[1] = ~(|logic_result[11:6]);
    assign lz_grp[2] = ~(|logic_result[17:12]);
    assign lz_grp[3] = ~(|logic_result[23:18]);
    assign lz_grp[4] = ~(|logic_result[29:24]);
    assign lz_grp[5] = ~(|logic_result[31:30]);
    assign logic_zero = &lz_grp;
    assign o_arith_zero = arith_zero;
    assign o_logic_zero = logic_zero;
    always_comb begin
        if (USE_PRE) begin
            arithmetic = i_arith_pre;
            o_result   = arithmetic ? sum[31:0] : logic_result;
        end else begin
            arithmetic = 1'b0;
            case (i_op)
                4'h0, 4'h8: o_result = i_a & i_b;
                4'h1, 4'h9: o_result = i_a ^ i_b;
                4'hc: o_result = i_a | i_b;
                4'hd: o_result = i_b;
                4'he: o_result = i_a & ~i_b;
                4'hf: o_result = ~i_b;
                default: begin o_result = sum[31:0]; arithmetic = 1'b1; end
            endcase
        end
        o_flags = {logic_result[31], logic_zero, i_shift_carry, i_flags[0]};
        if (arithmetic) begin
            // Arithmetic NZ does not need to wait for the logical/result mux.
            o_flags[3:2] = {sum[31], arith_zero};
            o_flags[1] = sum[32];
            o_flags[0] = (a[31] == b[31]) && (a[31] != sum[31]);
        end
    end
endmodule
