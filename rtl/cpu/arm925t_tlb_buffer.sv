//
// (C)2016-2024 Revanth Kamaraj (krevanth) <revanth91kamaraj@gmail.com>
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 3
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA
// 02110-1301, USA.
//
// Part of the N-Gage QD core's ARM925T (rtl/cpu). Derived from ZAP's
// zap_mem_inv_block.sv; the changes made for this core are marked "ARM925T:"
// and are listed in rtl/cpu/NOTICE and docs/CPU.md.
//
// This RTL describes RAM with single cycle invalidate. Which rows are valid
// is kept as a generation number beside each row (see below), so bulk
// invalidation happens in a single cycle without a memory write.
//

module arm925t_tlb_buffer #(
        parameter [31:0] DEPTH = 32,
        parameter [31:0] WIDTH = 32,  // Not including valid bit.
        // ARM925T: read (and write) every clock, ignoring
        // i_clken, so the data follows the read address through a hold.
        parameter logic READ_THROUGH = 1'b0
)(

        input logic                           i_clk,
        input logic                           i_reset,

        // Read enable/Clock enable.
        input logic                           i_clken,

        // Write data.
        input logic   [WIDTH-1:0]             i_wdata,

        // Write enable. Also required i_clken.
        input logic                           i_wen,

        // Invalidate entries in 1 cycle.
        input logic                           i_inv,

        // Read and write address.
        input logic   [$clog2(DEPTH)-1:0]     i_raddr,
        input logic   [$clog2(DEPTH)-1:0]     i_waddr,

        // Read data and valid.
        output logic [WIDTH-1:0]              o_rdata_pre,
        output logic                          o_rdav_pre,
        output logic [WIDTH-1:0]              o_rdata_raw,
        output logic                          o_rdav_raw,
        output logic [WIDTH-1:0]              o_wdata_q,
        output logic                          o_fwd,
        output logic                          o_fwd_ok,

        // Read data and valid.
        output logic [WIDTH-1:0]              o_rdata,
        output logic                          o_rdav
);

// ARM925T: the pre output is the synchronous RAM read, including a same-edge
// collision bypass. The caller still registers the translation/permission
// check. Invalidation clears every entry in one clock, also while held.
//
// Which entries are valid is kept as a generation number. gen counts the
// invalidations (and resets); a write stores gen beside the entry, in a
// RAM of its own with the entry's addresses and enables, and the entry
// read is valid if it was ever written and its number is still gen. An
// invalidation in the clock of a write wins: the write stores the number
// that the same edge makes old.
//
// Until 2026-11-16 the valid bits were DEPTH flip-flops and the entry's bit
// was a DEPTH:1 choice among them: before the read edge it hung behind the
// address adder, after it (4e6c677) in front of the TLB check, and either
// way it led the core's failing paths. The number's compare runs beside
// the tag's. The value is the same in every clock, with one bound: gen must
// not come round.
// At GEN_W = 48 that takes 2^48 invalidations, 31 days of one in every
// clock; the firmware makes a few thousand a second.
// ARM925T: MLAB entry storage + split-mux flip-flop valid storage.
// Invalidation clears every entry in one clock, also while held.
// For DEPTH <= 64, the valid bit is chosen before the read edge and registered
// into a single ALM FF (rdav_q); for DEPTH > 64 (256-entry small-page ways),
// a 16:1 row mux precedes a 16-bit ALM FF (row_q) and a 16:1 column mux
// follows it, avoiding both a 256:1 mux and the 2.6 ns M10K + 48-bit compare.
// ARM925T: 36-bit generation M10K (fits in 1 M10K, 2^35 invalidations) with
// post-edge collision comparison so i_raddr drives zero combinational LUTs
// before the RAM clock edge and gen equality runs in parallel with tag compare.
if (1) begin : g_short
    localparam int GEN_W = 35;
    localparam int ADR_W = $clog2(DEPTH);
    logic [GEN_W-1:0] gen = '0;
    logic [GEN_W:0]   gen_q;
    logic [WIDTH-1:0] rdata_raw;
    (* preserve, dont_retime *) logic [WIDTH-1:0] wdata_q;
    (* preserve, dont_retime *) logic             fwd_ok;
    logic [3:0]       fwd_rep;
    wire              en = READ_THROUGH || i_clken;
    arm925t_ram #(.WIDTH(WIDTH), .DEPTH(DEPTH), .SHORT_RAW(1'b1), .MLAB(1'b0)) u_ram (
        .i_clk(i_clk), .i_clken(en), .i_wr_en(i_wen),
        .i_wr_data(i_wdata), .i_wr_addr(i_waddr), .i_rd_addr(i_raddr),
        .o_rd_data_pre(), .o_rd_data(rdata_raw)
    );
    arm925t_ram #(.WIDTH(GEN_W + 1), .DEPTH(DEPTH), .SHORT_RAW(1'b1), .MLAB(1'b0)) u_gen (
        .i_clk(i_clk), .i_clken(en), .i_wr_en(i_wen),
        .i_wr_data({1'b1, gen}), .i_wr_addr(i_waddr), .i_rd_addr(i_raddr),
        .o_rd_data_pre(), .o_rd_data(gen_q)
    );
    if (READ_THROUGH) begin : g_fwd_reg
        // D-TLB: pre-register collision equality before the edge using 3 parallel
        // <=6-input compare LUTs feeding per-copy 1-fanout 3-input half-ALM LUTs
        // so all 4 fwd_rep_q[g] pack 2-per-ALM on |d in 2 LUT levels total.
        (* preserve, dont_retime *) logic [3:0] fwd_rep_q;
        (* keep *) logic [3:0] fwd_rep_d;
        if (ADR_W > 6) begin : g_wide_fwd
            (* keep *) wire eq_lo  = !i_reset && i_wen && (i_waddr[1:0] == i_raddr[1:0]);
            (* keep *) wire eq_mid = (i_waddr[4:2] == i_raddr[4:2]);
            (* keep *) wire eq_hi  = (i_waddr[ADR_W-1:5] == i_raddr[ADR_W-1:5]);
            always_comb for (int g = 0; g < 4; g++)
                fwd_rep_d[g] = eq_lo && eq_mid && eq_hi;
        end else if (ADR_W > 4) begin : g_med_fwd
            (* keep *) wire eq_lo  = !i_reset && i_wen && (i_waddr[1:0] == i_raddr[1:0]);
            (* keep *) wire eq_mid = (i_waddr[3:2] == i_raddr[3:2]);
            (* keep *) wire eq_hi  = (i_waddr[ADR_W-1:4] == i_raddr[ADR_W-1:4]);
            always_comb for (int g = 0; g < 4; g++)
                fwd_rep_d[g] = eq_lo && eq_mid && eq_hi;
        end else begin : g_narrow_fwd
            always_comb for (int g = 0; g < 4; g++)
                fwd_rep_d[g] = !i_reset && i_wen && (i_waddr == i_raddr);
        end
        always_ff @(posedge i_clk)
            fwd_rep_q <= fwd_rep_d;
        assign fwd_rep = fwd_rep_q;
    end else begin : g_fwd_post
        // I-TLB: launch_pc + FCSE arrives late before the edge; capture addresses
        // directly into FFs and compare after the edge in parallel with M10K read.
        localparam int EQ_GRP = (ADR_W + 2) / 3;
        (* preserve, dont_retime *) logic [ADR_W-1:0] raddr_q, waddr_q;
        (* preserve, dont_retime *) logic             wen_q;
        wire [3*EQ_GRP-1:0] adr_xnor = {{(3*EQ_GRP-ADR_W){1'b1}}, ~(waddr_q ^ raddr_q)};
        (* keep *) logic [EQ_GRP-1:0] adr_eq_g;
        (* keep *) logic [3:0] fwd_rep_c;
        always_ff @(posedge i_clk) begin
            if (i_reset) wen_q <= 1'b0;
            else if (en) begin
                raddr_q <= i_raddr;
                waddr_q <= i_waddr;
                wen_q   <= i_wen;
            end
        end
        always_comb begin
            for (int g = 0; g < EQ_GRP; g++) adr_eq_g[g] = &adr_xnor[3*g +: 3];
            for (int g = 0; g < 4; g++) fwd_rep_c[g] = wen_q && (&adr_eq_g);
        end
        assign fwd_rep = fwd_rep_c;
    end
    always_ff @(posedge i_clk) begin
        if (i_reset || i_inv) gen <= gen + 1'd1;
        if (en) wdata_q <= i_wdata;
        if (i_reset || i_inv) fwd_ok <= 1'b0;
        else if (en) fwd_ok <= 1'b1;
    end
    wire fwd = fwd_rep[0];
    wire rdav_raw = gen_q[GEN_W] && gen_q[GEN_W-1:0] == gen;
    assign o_rdata_raw = rdata_raw;
    assign o_rdav_raw  = rdav_raw;
    assign o_wdata_q   = wdata_q;
    assign o_fwd       = fwd;
    assign o_fwd_ok    = fwd_ok;
    always_comb for (int b = 0; b < WIDTH; b++)
        o_rdata_pre[b] = fwd_rep[(b * 4) / WIDTH] ? wdata_q[b] : rdata_raw[b];
    assign o_rdav_pre  = fwd ? fwd_ok  : rdav_raw;
    // The TLB consumes only the pre outputs. Keep the unused full outputs
    // defined as the same read instead of retaining dead pipeline registers.
    assign o_rdata = o_rdata_pre;
    assign o_rdav = o_rdav_pre;
end : g_short

endmodule

// ----------------------------------------------------------------------------
// EOF
// ----------------------------------------------------------------------------
