// SPDX-License-Identifier: GPL-3.0-or-later
// (C)2016-2024 Revanth Kamaraj <revanth91kamaraj@gmail.com>
// Part of the N-Gage QD core's ARM925T (rtl/cpu): the load formatting shared
// by cache hits and fills, taken out of ZAP's zap_dcache_fsm.sv (rtl/cpu/NOTICE).
function automatic [31:0] ld_transform ( input [31:0] d, input [5:0] f );
        logic [31:0] rot_d;
        logic [15:0] h_val;
        logic        b_sign, h_sign, lo_half;
        logic [1:0]  sel_mid, sel_hi;

        case ( f[5:4] )
        2'd0:    rot_d = d;
        2'd1:    rot_d = {d[7:0],  d[31:8]};
        2'd2:    rot_d = {d[15:0], d[31:16]};
        default: rot_d = {d[23:0], d[31:24]};
        endcase

        b_sign  = rot_d[7];
        h_sign  = f[5] ? d[31] : d[15];
        h_val   = f[5] ? d[31:16] : d[15:0];
        lo_half = !f[3] && !f[2] && (f[1] || f[0]);
        sel_mid = f[2] ? 2'd0 : (f[3] ? 2'd1 : ((f[1] || f[0]) ? 2'd2 : 2'd3));
        sel_hi  = (f[2] || (!f[3] && !f[1] && f[0])) ? 2'd0 :
                  (f[3] ? 2'd1 : (f[1] ? 2'd2 : 2'd3));

        ld_transform[7:0]   = lo_half ? h_val[7:0] : rot_d[7:0];
        ld_transform[15:8]  = (sel_mid == 2'd0) ? 8'd0 :
                              (sel_mid == 2'd1) ? {8{b_sign}} :
                              (sel_mid == 2'd2) ? h_val[15:8] : rot_d[15:8];
        ld_transform[31:16] = (sel_hi == 2'd0) ? 16'd0 :
                              (sel_hi == 2'd1) ? {16{b_sign}} :
                              (sel_hi == 2'd2) ? {16{h_sign}} : rot_d[31:16];
endfunction
