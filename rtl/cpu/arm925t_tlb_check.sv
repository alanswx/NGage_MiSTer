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
// zap_tlb_check.sv; the changes made for this core are marked "ARM925T:"
// and are listed in rtl/cpu/NOTICE and docs/CPU.md.
//
// Examines TLB entries to authorize access.
//

`include "arm925t_defines.svh"

module arm925t_tlb_check #(

        parameter logic [31:0] LPAGE_TLB_ENTRIES   = 32'd32,
        parameter logic [31:0] SPAGE_TLB_ENTRIES   = 32'd256,
        parameter logic [31:0] SECTION_TLB_ENTRIES = 32'd64,
        parameter logic [31:0] FPAGE_TLB_ENTRIES   = 32'd64,
        parameter logic [31:0] CPSR_MODE           = 32'd4,
        // ARM925T: ways of the small-page TLB (1, 2 or 4), each of
        // SPAGE_TLB_ENTRIES sets (arm925t_tlb).
        parameter logic [31:0] SPAGE_TLB_WAYS      = 32'd2,
        // ARM925T: accesses with the MMU off are cacheable (1 for the
        // instruction side: with the MMU off and the I-cache on, every
        // instruction fetch is cacheable; data accesses are not).
        parameter logic        MMU_OFF_CACHEABLE   = 1'd0

)
(
input logic                              i_clk,          // Clock signal.
input logic                              i_clkena,       // Clock enable.

input logic                              i_mmu_en,       // MMU enable.

input logic [31:0]                       i_va,           // Virtual address.
input logic                              i_rd,           // Read request.
input logic                              i_wr,           // Write request.

input logic [CPSR_MODE:0]                i_cpsr,         // CPSR.
input logic [1:0]                        i_sr,           // Status Register.
input logic [31:0]                       i_dac_reg,      // Domain Access Control Register.

input logic [SPAGE_TLB_WAYS-1:0][`ARM925T_SPAGE_TLB_WDT-1:0] i_sptlb_rdata, // Small page TLB, a read per way.
input logic [SPAGE_TLB_WAYS-1:0]         i_sptlb_rdav,   // TLB entry valid, per way.
input logic [SPAGE_TLB_WAYS-1:0][`ARM925T_SPAGE_TLB_WDT-1:0] i_sptlb_raw,
input logic [SPAGE_TLB_WAYS-1:0]         i_sptlb_rdav_raw,
input logic [SPAGE_TLB_WAYS-1:0][`ARM925T_SPAGE_TLB_WDT-1:0] i_sptlb_wdata,
input logic [SPAGE_TLB_WAYS-1:0]         i_sptlb_fwd,
input logic [SPAGE_TLB_WAYS-1:0]         i_sptlb_fwd_ok,

input logic [`ARM925T_LPAGE_TLB_WDT  -1:0]   i_lptlb_rdata,  // Large page TLB read data.
input logic                              i_lptlb_rdav,   // Large page TLB valid.
input logic [`ARM925T_LPAGE_TLB_WDT  -1:0]   i_lptlb_raw,
input logic                              i_lptlb_rdav_raw,
input logic [`ARM925T_LPAGE_TLB_WDT  -1:0]   i_lptlb_wdata,
input logic                              i_lptlb_fwd,
input logic                              i_lptlb_fwd_ok,

input logic [`ARM925T_SECTION_TLB_WDT-1:0]   i_setlb_rdata,  // Small page TLB read data.
input logic                              i_setlb_rdav,   // Small page TLB valid.
input logic [`ARM925T_SECTION_TLB_WDT-1:0]   i_setlb_raw,
input logic                              i_setlb_rdav_raw,
input logic [`ARM925T_SECTION_TLB_WDT-1:0]   i_setlb_wdata,
input logic                              i_setlb_fwd,
input logic                              i_setlb_fwd_ok,

input logic [`ARM925T_FPAGE_TLB_WDT-1:0]     i_fptlb_rdata,  // Fine page TLB read data.
input logic                              i_fptlb_rdav,   // Fine page TLB valid.
input logic [`ARM925T_FPAGE_TLB_WDT-1:0]     i_fptlb_raw,
input logic                              i_fptlb_rdav_raw,
input logic [`ARM925T_FPAGE_TLB_WDT-1:0]     i_fptlb_wdata,
input logic                              i_fptlb_fwd,
input logic                              i_fptlb_fwd_ok,

(* dont_retime *) output logic          o_hit_ok,       // ARM925T: translated, permitted cache hit (WB stores only).
(* dont_retime *) output logic          o_hit_ok_short,
(* dont_retime *) output logic          o_walk,         // Signal page walk.
output logic [31:0]                     o_walk_va,      // ARM925T: the address o_walk is for.
(* dont_retime *) output logic [7:0]    o_fsr,          // FSR. 0 means all OK.
(* dont_retime *) output logic [31:0]   o_far,          // Fault Address Register.
(* dont_retime *) output logic          o_cacheable,    // Cacheble stats of the PTE.
(* dont_retime *) output logic          o_bufferable,
(* dont_retime *) output logic          o_wt,           // ARM925T: C=1 B=0, write-through.
(* dont_retime *) output logic [31:0]   o_phy_addr      // Physical address.
);

`include "arm925t_localparams.svh"

localparam logic APSR_BAD = 1'd0;
localparam logic APSR_OK  = 1'd1;

(* keep, maxfan = 12 *) logic [3:1] match;
logic dummy;
logic unused;

assign unused = |{dummy, i_sptlb_rdata, i_sptlb_raw, i_sptlb_wdata, i_sptlb_rdav,
                  i_lptlb_rdata, i_lptlb_raw, i_lptlb_wdata, i_lptlb_rdav,
                  i_setlb_rdata, i_setlb_raw, i_setlb_wdata, i_setlb_rdav,
                  i_fptlb_rdata, i_fptlb_raw, i_fptlb_wdata, i_fptlb_rdav};

// 0: Small Page. ARM925T: one match and one set of results per way; the
// ways of a set never hold the same page (a page is installed only after
// a miss in every way), so at most one of them matches.
(* keep, maxfan = 12 *) logic [SPAGE_TLB_WAYS-1:0] match_sp;
logic [SPAGE_TLB_WAYS-1:0][7:0]  fsr_sp_hit;
logic [SPAGE_TLB_WAYS-1:0][31:0] phy_sp;
logic [SPAGE_TLB_WAYS-1:0]       cacheable_sp, wt_sp, bufferable_sp, hit_ok_sp_m;
logic [7:0]                      fsr_lp_hit, fsr_se_hit, fsr_fp_hit;
logic                            hit_ok_lp_m, hit_ok_se_m, hit_ok_fp_m;
wire                             is_usr = i_cpsr[ARM925T_CPSR_MODE:0] == USR;
// Precompute combined (AP, Domain) permission matrix from registered check_ff/CP15
// inputs before the TLB M10K output arrives, and bypass post-M10K write-forward muxes.
// Split static CP15 Domain lookup (zero check_ff dependency) from check_ff's
// 4-bit AP permission vector so check_ff never traverses a 16:1 domain mux.
(* keep *) logic [3:0] ap_perm_ok_sp, ap_perm_ok_lp, ap_perm_ok_se, ap_perm_ok_fp;
always_comb for (int k = 0; k < 4; k++) begin
        ap_perm_ok_sp[k] = (is_apsr_ok(is_usr, i_rd, i_wr, {k[1:0], i_sr}) == APSR_OK);
        ap_perm_ok_lp[k] = (is_apsr_ok(is_usr, i_rd, i_wr, {k[1:0], i_sr}) == APSR_OK);
        ap_perm_ok_se[k] = (is_apsr_ok(is_usr, i_rd, i_wr, {k[1:0], i_sr}) == APSR_OK);
        ap_perm_ok_fp[k] = (is_apsr_ok(is_usr, i_rd, i_wr, {k[1:0], i_sr}) == APSR_OK);
end
logic [15:0] dom_mgr, dom_cli;
logic [15:0] se_dom_mgr, se_dom_cli;
always_comb begin
        for (int d = 0; d < 16; d++) begin
                dom_mgr[d]    = (i_dac_reg[2*d +: 2] == DAC_MANAGER);
                dom_cli[d]    = (i_dac_reg[2*d +: 2] == DAC_CLIENT);
                se_dom_mgr[d] = (i_dac_reg[2*d +: 2] == DAC_MANAGER);
                se_dom_cli[d] = (i_dac_reg[2*d +: 2] == DAC_CLIENT);
        end
end
function automatic logic dom_ap2_perm(input logic [3:0] dac, input logic [1:0] ap2,
                                      input logic [15:0] mgr, input logic [15:0] cli, input logic [3:0] ap_ok);
        return mgr[dac] || (cli[dac] && ap_ok[ap2]);
endfunction
function automatic logic dom_ap8_perm(input logic [3:0] dac, input logic [1:0] sel, input logic [7:0] ap8,
                                      input logic [15:0] mgr, input logic [15:0] cli, input logic [3:0] ap_ok);
        logic [3:0] sub_ok;
        for (int s = 0; s < 4; s++)
                sub_ok[s] = ap_ok[ap8[2*s +: 2]];
        return mgr[dac] || (cli[dac] && sub_ok[sel]);
endfunction

localparam int SP_TAG_W = 20 - $clog2(SPAGE_TLB_ENTRIES);
localparam int LP_TAG_W = 16 - $clog2(LPAGE_TLB_ENTRIES);
localparam int SE_TAG_W = 12 - $clog2(SECTION_TLB_ENTRIES);
localparam int FP_TAG_W = 22 - $clog2(FPAGE_TLB_ENTRIES);

for (genvar w = 0; w < SPAGE_TLB_WAYS; w++) begin : g_sp_way
        wire [23:0] sp_xnor = {{(24-SP_TAG_W){1'b1}}, ~(i_sptlb_raw[w][`ARM925T_SPAGE_TLB__TAG] ^ i_va[`ARM925T_VA__SPAGE_TAG])};
        (* keep *) logic [7:0] sp_eq_g;
        always_comb for (int g = 0; g < 8; g++) sp_eq_g[g] = &sp_xnor[3*g +: 3];
        (* keep *) wire sp_rdav_w = i_sptlb_rdav_raw[w];
        (* keep *) wire sp_eq_lo = &sp_eq_g[3:0];
        (* keep *) wire sp_eq_hi = &sp_eq_g[7:4];
        (* keep *) wire m_raw = sp_eq_lo && sp_eq_hi && sp_rdav_w;
        wire m_w   = (i_sptlb_wdata[w][`ARM925T_SPAGE_TLB__TAG] == i_va[`ARM925T_VA__SPAGE_TAG]) && i_sptlb_fwd_ok[w];
        assign match_sp[w] = i_sptlb_fwd[w] ? m_w : m_raw;
        wire ok_raw = m_raw && (i_sptlb_raw[w][1] ^ i_sptlb_raw[w][0]) && i_sptlb_raw[w][3] &&
                      !(i_wr && !i_sptlb_raw[w][2]) &&
                      dom_ap8_perm(i_sptlb_raw[w][`ARM925T_SPAGE_TLB__DAC_SEL], i_va[`ARM925T_VA__SPAGE_AP_SEL], i_sptlb_raw[w][11:4], dom_mgr, dom_cli, ap_perm_ok_sp);
        wire ok_w   = m_w && (i_sptlb_wdata[w][1] ^ i_sptlb_wdata[w][0]) && i_sptlb_wdata[w][3] &&
                      !(i_wr && !i_sptlb_wdata[w][2]) &&
                      dom_ap8_perm(i_sptlb_wdata[w][`ARM925T_SPAGE_TLB__DAC_SEL], i_va[`ARM925T_VA__SPAGE_AP_SEL], i_sptlb_wdata[w][11:4], dom_mgr, dom_cli, ap_perm_ok_sp);
        assign hit_ok_sp_m[w]   = i_sptlb_fwd[w] ? ok_w : ok_raw;
        (* keep *) wire [7:0] fsr_sp_raw = m_raw ? get_fsr_spage(i_va[`ARM925T_VA__SPAGE_AP_SEL], is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_sptlb_raw[w][15:0])   : 8'd0;
        wire [7:0]            fsr_sp_w   = m_w   ? get_fsr_spage(i_va[`ARM925T_VA__SPAGE_AP_SEL], is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_sptlb_wdata[w][15:0]) : 8'd0;
        assign fsr_sp_hit[w]    = i_sptlb_fwd[w] ? fsr_sp_w : fsr_sp_raw;
        assign phy_sp[w]        = {i_sptlb_rdata[w][`ARM925T_SPAGE_TLB__BASE], i_va[11:0]};
        assign cacheable_sp[w]  = i_sptlb_rdata[w][3];
        assign wt_sp[w]         = i_sptlb_rdata[w][3:2] == 2'b10;
        assign bufferable_sp[w] = i_sptlb_rdata[w][2];
end : g_sp_way

// 1: Large Page (balanced 2-LUT XNOR tag compare + pre-factored lp_perm_raw)
wire [17:0] lp_xnor = {{(18-LP_TAG_W){1'b1}}, ~(i_lptlb_raw[`ARM925T_LPAGE_TLB__TAG] ^ i_va[`ARM925T_VA__LPAGE_TAG])};
(* keep *) logic [5:0] lp_eq_g;
always_comb for (int g = 0; g < 6; g++) lp_eq_g[g] = &lp_xnor[3*g +: 3];
(* keep *) wire lp_rdav_w = i_lptlb_rdav_raw;
(* keep *) wire lp_eq_lo = &lp_eq_g[2:0];
(* keep *) wire lp_eq_hi = &lp_eq_g[5:3];
(* keep *) wire lp_m_raw = lp_eq_lo && lp_eq_hi && lp_rdav_w;
wire lp_m_w   = (i_lptlb_wdata[`ARM925T_LPAGE_TLB__TAG] == i_va[`ARM925T_VA__LPAGE_TAG]) && i_lptlb_fwd_ok;
assign match[1]    = i_lptlb_fwd ? lp_m_w : lp_m_raw;
(* keep *) wire lp_perm_raw = dom_ap8_perm(i_lptlb_raw[`ARM925T_LPAGE_TLB__DAC_SEL], i_va[`ARM925T_VA__LPAGE_AP_SEL], i_lptlb_raw[11:4], dom_mgr, dom_cli, ap_perm_ok_lp);
(* keep *) wire lp_ok_raw   = lp_m_raw && i_lptlb_raw[3] && !(i_wr && !i_lptlb_raw[2]) && lp_perm_raw;
wire lp_ok_w       = lp_m_w && i_lptlb_wdata[3] && !(i_wr && !i_lptlb_wdata[2]) &&
                     dom_ap8_perm(i_lptlb_wdata[`ARM925T_LPAGE_TLB__DAC_SEL], i_va[`ARM925T_VA__LPAGE_AP_SEL], i_lptlb_wdata[11:4], dom_mgr, dom_cli, ap_perm_ok_lp);
assign hit_ok_lp_m = i_lptlb_fwd ? lp_ok_w : lp_ok_raw;
(* keep *) wire [7:0] fsr_lp_raw = lp_m_raw ? get_fsr_lpage(i_va[`ARM925T_VA__LPAGE_AP_SEL], is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_lptlb_raw[15:0])   : 8'd0;
wire [7:0]            fsr_lp_w   = lp_m_w   ? get_fsr_lpage(i_va[`ARM925T_VA__LPAGE_AP_SEL], is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_lptlb_wdata[15:0]) : 8'd0;
assign fsr_lp_hit  = i_lptlb_fwd ? fsr_lp_w : fsr_lp_raw;

// 2: Section (4 explicit 3-bit XNOR LUTs + 5-input se_m_raw keeps M10K -> se_m_raw to 2 LUTs)
wire [11:0] se_xnor = {{(12-SE_TAG_W){1'b1}}, ~(i_setlb_raw[`ARM925T_SECTION_TLB__TAG] ^ i_va[`ARM925T_VA__SECTION_TAG])};
(* keep *) wire se_rdav_w = i_setlb_rdav_raw;
(* keep *) logic [3:0] se_eq_g;
always_comb for (int g = 0; g < 4; g++) se_eq_g[g] = &se_xnor[3*g +: 3];
(* keep *) wire se_m_raw = (&se_eq_g) && se_rdav_w;
wire se_m_w   = (i_setlb_wdata[`ARM925T_SECTION_TLB__TAG] == i_va[`ARM925T_VA__SECTION_TAG]) && i_setlb_fwd_ok;
assign match[2]    = i_setlb_fwd ? se_m_w : se_m_raw;
(* keep *) wire se_perm_raw = dom_ap2_perm(i_setlb_raw[`ARM925T_SECTION_TLB__DAC_SEL], i_setlb_raw[`ARM925T_SECTION_TLB__AP], se_dom_mgr, se_dom_cli, ap_perm_ok_se);
(* keep *) wire se_ok_raw   = se_m_raw && (i_setlb_raw[1] ^ i_setlb_raw[0]) && i_setlb_raw[3] && !(i_wr && !i_setlb_raw[2]) && se_perm_raw;
wire se_ok_w       = se_m_w && (i_setlb_wdata[1] ^ i_setlb_wdata[0]) && i_setlb_wdata[3] && !(i_wr && !i_setlb_wdata[2]) &&
                     dom_ap2_perm(i_setlb_wdata[`ARM925T_SECTION_TLB__DAC_SEL], i_setlb_wdata[`ARM925T_SECTION_TLB__AP], dom_mgr, dom_cli, ap_perm_ok_se);
(* keep *) wire hit_ok_se_w = i_setlb_fwd ? se_ok_w : se_ok_raw;
assign hit_ok_se_m = hit_ok_se_w;
(* keep *) wire [7:0] fsr_se_raw = se_m_raw ? get_fsr_section(is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_setlb_raw[19:0])   : 8'd0;
wire [7:0]            fsr_se_w   = se_m_w   ? get_fsr_section(is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_setlb_wdata[19:0]) : 8'd0;
assign fsr_se_hit  = i_setlb_fwd ? fsr_se_w : fsr_se_raw;

// 3: Fine Page
wire [23:0] fp_xnor = {{(24-FP_TAG_W){1'b1}}, ~(i_fptlb_raw[`ARM925T_FPAGE_TLB__TAG] ^ i_va[`ARM925T_VA__FPAGE_TAG])};
(* keep *) logic [7:0] fp_eq_g;
always_comb for (int g = 0; g < 8; g++) fp_eq_g[g] = &fp_xnor[3*g +: 3];
(* keep *) wire fp_rdav_w = i_fptlb_rdav_raw;
(* keep *) wire fp_eq_lo = &fp_eq_g[3:0];
(* keep *) wire fp_eq_hi = &fp_eq_g[7:4];
(* keep *) wire fp_m_raw = fp_eq_lo && fp_eq_hi && fp_rdav_w;
wire fp_m_w   = (i_fptlb_wdata[`ARM925T_FPAGE_TLB__TAG] == i_va[`ARM925T_VA__FPAGE_TAG]) && i_fptlb_fwd_ok;
assign match[3]    = i_fptlb_fwd ? fp_m_w : fp_m_raw;
wire unused_tag_w  = &{1'b1, LP_TAG_W[0], SE_TAG_W[0]};
(* keep *) wire fp_perm_raw = dom_ap2_perm(i_fptlb_raw[`ARM925T_FPAGE_TLB__DAC_SEL], i_fptlb_raw[`ARM925T_FPAGE_TLB__AP], dom_mgr, dom_cli, ap_perm_ok_fp);
(* keep *) wire fp_ok_raw   = fp_m_raw && i_fptlb_raw[3] && !(i_wr && !i_fptlb_raw[2]) && fp_perm_raw;
wire fp_ok_w       = fp_m_w && i_fptlb_wdata[3] && !(i_wr && !i_fptlb_wdata[2]) &&
                     dom_ap2_perm(i_fptlb_wdata[`ARM925T_FPAGE_TLB__DAC_SEL], i_fptlb_wdata[`ARM925T_FPAGE_TLB__AP], dom_mgr, dom_cli, ap_perm_ok_fp);
assign hit_ok_fp_m = i_fptlb_fwd ? fp_ok_w : fp_ok_raw;
(* keep *) wire [7:0] fsr_fp_raw = fp_m_raw ? get_fsr_fpage(is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_fptlb_raw[9:0])   : 8'd0;
wire [7:0]            fsr_fp_w   = fp_m_w   ? get_fsr_fpage(is_usr, i_rd, i_wr, i_sr, i_dac_reg, i_fptlb_wdata[9:0]) : 8'd0;
assign fsr_fp_hit  = i_fptlb_fwd ? fsr_fp_w : fsr_fp_raw;

logic [7:0] fsr_nxt;
logic [31:0] far_nxt, phy_addr_nxt;
logic walk_nxt, cacheable_nxt, wt_nxt, bufferable_nxt, dummy_nxt, hit_ok_nxt;
wire hit_mmu_act = i_mmu_en && (i_rd || i_wr);
(* keep *) wire hit_ok_non_sp = hit_mmu_act ? (hit_ok_lp_m || hit_ok_se_m || hit_ok_fp_m) : MMU_OFF_CACHEABLE;
(* keep *) logic [SPAGE_TLB_WAYS-1:0] hit_ok_sp_act;
always_comb for (int unsigned w = 0; w < SPAGE_TLB_WAYS; w++)
        hit_ok_sp_act[w] = hit_mmu_act && hit_ok_sp_m[w];
assign hit_ok_nxt = hit_ok_non_sp || (|hit_ok_sp_act);

(* keep *) wire hit_ok_d1 = i_clkena ? (hit_ok_non_sp || (|hit_ok_sp_act)) : o_hit_ok;
(* keep *) wire hit_ok_d2 = i_clkena ? (hit_ok_non_sp || (|hit_ok_sp_act)) : o_hit_ok_short;

// Balanced 2-LUT tree for o_fsr with 5-input half-ALM final mux on o_fsr|d
// (eliminates 5-LUT RESYN cascade when 7-input fsr_nxt + i_clkena missed 6-LUT).
(* keep *) wire [7:0] fsr_or_a = fsr_lp_hit | fsr_se_hit | fsr_fp_hit | fsr_sp_hit[0];
(* keep *) logic [7:0] fsr_sp_rest;
always_comb begin
        fsr_sp_rest = 8'd0;
        for (int unsigned w = 1; w < SPAGE_TLB_WAYS; w++)
                fsr_sp_rest |= fsr_sp_hit[w];
end
(* keep, maxfan = 12 *) wire fsr_zero = i_clkena && !hit_mmu_act;
(* keep, maxfan = 12 *) wire fsr_load = i_clkena &&  hit_mmu_act;
(* keep *) wire [7:0] fsr_d = fsr_zero ? 8'd0 : (fsr_load ? (fsr_or_a | fsr_sp_rest) : o_fsr);

// ARM925T: the background-hit permission is registered with the normal
// TLB check. It remains meaningful while the walker waits for cache IDLE.
always_ff @(posedge i_clk) begin
        if (i_clkena) begin
                o_far <= far_nxt;
                o_phy_addr <= phy_addr_nxt;
                o_walk <= walk_nxt;
                o_walk_va <= i_va;
                o_cacheable <= cacheable_nxt;
                o_wt <= wt_nxt;
                o_bufferable <= bufferable_nxt;
                dummy <= dummy_nxt;
        end
        o_fsr          <= fsr_d;
        o_hit_ok       <= hit_ok_d1;
        o_hit_ok_short <= hit_ok_d2;
end
wire unused_hit_ok_nxt = &{1'b0, hit_ok_nxt, fsr_nxt};

always_comb
begin : tlb_match_logic

                // ============================================
                // Default Values Section
                // ============================================

                dummy_nxt  = 1'd0;

                // Default values. Taken for MMU disabled esp.
                fsr_nxt       = 0;        // No fault.
                far_nxt       = i_va;     // Fault address.
                phy_addr_nxt  = i_va;     // VA = PA
                walk_nxt      = 0;        // Walk disabled.
                cacheable_nxt = MMU_OFF_CACHEABLE; // ARM925T: was 0 (uncacheable).
                wt_nxt        = 0;
                bufferable_nxt = 0;

                // ==========================================
                // Code Section
                // ==========================================

                if ( i_mmu_en && (i_rd || i_wr) ) // MMU enabled and R/W operation.
                begin
                        // Keep walk_nxt out of phy_addr_nxt so walk_nxt doesn't fan out
                        // to 22 sload inputs of o_phy_addr; o_phy_addr is unused on o_walk.
                        phy_addr_nxt = {22'd0, i_va[9:0]};
                        for ( int unsigned w = 0 ; w < SPAGE_TLB_WAYS ; w++ )
                                if ( match_sp[w] ) phy_addr_nxt |= phy_sp[w];
                        if ( match[1] ) phy_addr_nxt |= {i_lptlb_rdata[`ARM925T_LPAGE_TLB__BASE], i_va[15:0]};
                        if ( match[2] ) phy_addr_nxt |= {i_setlb_rdata[`ARM925T_SECTION_TLB__BASE], i_va[19:0]};
                        if ( match[3] ) phy_addr_nxt |= {i_fptlb_rdata[`ARM925T_FPAGE_TLB__BASE], i_va[9:0]};

                        fsr_nxt = fsr_lp_hit | fsr_se_hit | fsr_fp_hit;
                        for ( int unsigned w = 0 ; w < SPAGE_TLB_WAYS ; w++ )
                                fsr_nxt |= fsr_sp_hit[w];

                        if ( !(|match_sp) && !(|match) )
                        begin
                                // No match. Trigger TLB walk.
                                walk_nxt = 1'd1;
                        end
                        else
                        begin
                                cacheable_nxt  = 1'b0;
                                wt_nxt         = 1'b0;
                                bufferable_nxt = 1'b0;

                                for ( int unsigned w = 0 ; w < SPAGE_TLB_WAYS ; w++ )
                                begin
                                        if ( match_sp[w] )
                                        begin
                                                cacheable_nxt  |= cacheable_sp[w];
                                                wt_nxt         |= wt_sp[w];
                                                bufferable_nxt |= bufferable_sp[w];
                                        end
                                end

                                if ( match[1] )
                                begin
                                        cacheable_nxt  |= i_lptlb_rdata[3];
                                        wt_nxt         |= i_lptlb_rdata[3:2] == 2'b10;
                                        bufferable_nxt |= i_lptlb_rdata[2];
                                end

                                if ( match[2] )
                                begin
                                        cacheable_nxt  |= i_setlb_rdata[3];
                                        wt_nxt         |= i_setlb_rdata[3:2] == 2'b10;
                                        bufferable_nxt |= i_setlb_rdata[2];
                                end

                                if ( match[3] )
                                begin
                                        cacheable_nxt  |= i_fptlb_rdata[3];
                                        wt_nxt         |= i_fptlb_rdata[3:2] == 2'b10;
                                        bufferable_nxt |= i_fptlb_rdata[2];
                                end
                        end
                end // Else MMU disabled.
end : tlb_match_logic

////////////////
// Functions
////////////////

function automatic [7:0] get_fsr_fpage (           // Return 0 means OK to access else is a valid FSR.
input                   user, rd, wr,              // Access properties.
input [1:0]             sr,                        // S and R bits.
input [15:0][1:0]       dac_reg,                   // DAC register.
input [9:0]             tlb                        // TLB entry.
);

          logic [3:0]  apsr; // Concat of AP and SR.
          logic [1:0]  dac;  // DAC bits.

          /* verilator lint_off VARHIDDEN */
          logic        unused;
          /* verilator lint_on VARHIDDEN */

         unused = |{tlb[1:0], tlb[`ARM925T_FPAGE_TLB__CB]};

         apsr[3:2] = tlb [ `ARM925T_FPAGE_TLB__AP ];
          dac[1:0] = dac_reg[tlb [ `ARM925T_FPAGE_TLB__DAC_SEL ]];
         apsr[1:0] = sr[1:0];

        case(dac)

        DAC_MANAGER: return '0; // No fault.

        DAC_CLIENT:
                if ( is_apsr_ok ( user, rd, wr, apsr ) == APSR_OK )
                begin
                        return '0; // No fault.
                end
                else
                begin
                        return {tlb[`ARM925T_FPAGE_TLB__DAC_SEL]  , FSR_PAGE_PERMISSION_FAULT};
                end

        default: return {tlb[`ARM925T_FPAGE_TLB__DAC_SEL],   FSR_PAGE_DOMAIN_FAULT   };

        endcase
endfunction : get_fsr_fpage

function automatic [7:0] get_fsr_section (             // Return 0 means OK to access else is a valid FSR.
input                   user, rd, wr,                  // Access properties.
input [1:0]             sr,                            // S and R bits.
input [15:0][1:0]       dac_reg,                       // DAC register.
input [19:0]            tlb                            // TLB entry.
);

         logic [3:0]  apsr; // Concat of AP and SR.
         logic [1:0]  dac;  // DAC bits.

         /* verilator lint_off VARHIDDEN */
         logic        unused;
         /* verilator lint_on VARHIDDEN */

        unused = |{tlb[19:12], tlb[9], tlb[4], tlb[`ARM925T_SECTION_TLB__CB]};

        // Get AP and DAC.
        apsr[3:2]  = tlb     [ `ARM925T_SECTION_TLB__AP ];
        dac[1:0]   = dac_reg [tlb [ `ARM925T_SECTION_TLB__DAC_SEL ]];
        apsr[1:0]  = sr      [1:0];

        // Generate error based on DAC.
        if ( tlb[1:0] == 2'b00 )
        begin
                return {tlb[`ARM925T_L1_SECTION__DAC_SEL], FSR_SECTION_TRANSLATION_FAULT};
        end
        else if ( tlb[1:0] == 2'b11 )
        begin
                return {tlb[`ARM925T_L1_SECTION__DAC_SEL], FSR_L1_EXTERNAL_ABORT};
        end
        else
        begin
                case(dac)
                DAC_MANAGER: return '0; // No fault.
                DAC_CLIENT:
                        if ( is_apsr_ok ( user, rd, wr, apsr ) == APSR_OK )
                        begin
                                return '0; // No fault.
                        end
                        else
                        begin
                                 return {tlb[`ARM925T_SECTION_TLB__DAC_SEL], FSR_SECTION_PERMISSION_FAULT};
                        end
                default: return {tlb[`ARM925T_SECTION_TLB__DAC_SEL], FSR_SECTION_DOMAIN_FAULT};
                endcase
        end

endfunction : get_fsr_section

function automatic [7:0] get_fsr_spage (               // Return 0 means OK to access else is a valid FSR.
input   [1:0]           ap_sel,                        // AP sel bits. dont care for sections or fine pages.
input                   user, rd, wr,                  // Access properties.
input [1:0]             sr,                            // S and R bits.
input [15:0][1:0]       dac_reg,                       // DAC register.
input [15:0]            tlb                            // TLB entry.
);

         logic [3:0]  apsr; // Concat of AP and SR.
         logic [1:0]  dac;  // DAC bits.

         /* verilator lint_off VARHIDDEN */
         logic  [5:0] unused;
         /* verilator lint_on VARHIDDEN */

        // Get AP and DAC via direct 4:1 mux instead of dynamic shifter.
        unused                  = {4'd0, tlb[`ARM925T_SPAGE_TLB__CB]} | {tlb[11:8], tlb[7:6]};
        case (ap_sel)
                2'd0: apsr[3:2] = tlb[5:4];
                2'd1: apsr[3:2] = tlb[7:6];
                2'd2: apsr[3:2] = tlb[9:8];
                default: apsr[3:2] = tlb[11:10];
        endcase
        dac[1:0]                = dac_reg [tlb[ `ARM925T_SPAGE_TLB__DAC_SEL ]];
        apsr[1:0]               = sr[1:0];

        // ARM925T: the domain of a small-page TLB entry is in its own field
        // (15:12); upstream took bits 8:5, part of the AP bits, so a page
        // translation fault reported the wrong domain.
        if ( tlb[1:0] == 2'b00 ) // Check needed only for section and small page.
        begin
                return {tlb[`ARM925T_SPAGE_TLB__DAC_SEL], FSR_PAGE_TRANSLATION_FAULT};
        end
        else if ( tlb[1:0] == 2'b11 )
        begin
                return {tlb[`ARM925T_SPAGE_TLB__DAC_SEL], FSR_L2_EXTERNAL_ABORT};
        end
        else
        begin
                case(dac)

                DAC_MANAGER: return '0; // No fault.

                DAC_CLIENT:
                        if ( is_apsr_ok ( user, rd, wr, apsr ) == APSR_OK )
                        begin
                                return '0; // No fault.
                        end
                        else
                        begin
                                return {tlb[`ARM925T_SPAGE_TLB__DAC_SEL]  , FSR_PAGE_PERMISSION_FAULT};
                        end

                default: return {tlb[`ARM925T_SPAGE_TLB__DAC_SEL],   FSR_PAGE_DOMAIN_FAULT};

                endcase
        end
endfunction : get_fsr_spage

function automatic [7:0] get_fsr_lpage (               // Return 0 means OK to access else is a valid FSR.
input   [1:0]           ap_sel,                        // AP sel bits. dont care for sections or fine pages.
input                   user, rd, wr,                  // Access properties.
input [1:0]             sr,                            // S and R bits.
input [15:0][1:0]       dac_reg,                       // DAC register.
input [15:0]            tlb                            // TLB entry.
);

         logic [3:0]  apsr; // Concat of AP and SR.
         logic [1:0]  dac;  // DAC bits.

         /* verilator lint_off VARHIDDEN */
         logic [5:0]  dummy;// 30-bit dummy variable. UNUSED.
         logic        unused;
         /* verilator lint_on VARHIDDEN */

        dummy  = 6'd0;
        unused = |{dummy, tlb[1:0], tlb[`ARM925T_LPAGE_TLB__CB]};

        // Get AP and DAC via direct 4:1 mux instead of dynamic shifter.
        case (ap_sel)
                2'd0: apsr[3:2] = tlb[5:4];
                2'd1: apsr[3:2] = tlb[7:6];
                2'd2: apsr[3:2] = tlb[9:8];
                default: apsr[3:2] = tlb[11:10];
        endcase
        dac[1:0]           = dac_reg[tlb[ `ARM925T_LPAGE_TLB__DAC_SEL ]];
        apsr[1:0]          = sr[1:0];

        case(dac)

        DAC_MANAGER:return '0; // No fault.

        DAC_CLIENT:
                if ( is_apsr_ok ( user, rd, wr, apsr ) == APSR_OK )
                begin
                        return '0; // No fault.
                end
                else
                begin
                        return {tlb[`ARM925T_LPAGE_TLB__DAC_SEL]  , FSR_PAGE_PERMISSION_FAULT};
                end

        default:return {tlb[`ARM925T_LPAGE_TLB__DAC_SEL],   FSR_PAGE_DOMAIN_FAULT   };

        endcase

endfunction : get_fsr_lpage

//
// Function to check APSR bits.
//
// Returns 0 for failure, 1 for okay.
// Checks AP and SR bits.
//

function automatic is_apsr_ok ( input user, input rd, input wr, input [3:0] apsr);
        casez (apsr)
                APSR_NA_NA: return APSR_BAD;               // No access.
                APSR_RO_RO: return !wr;                    // Reads allowed for all.
                APSR_RO_NA: return !user && rd;            // Only kernel reads.
                APSR_RW_NA: return !user;                  // Only kernel access.
                APSR_RW_RO: return !user | (user && rd);   // User RO, Kernel RW.
                APSR_RW_RW: return APSR_OK;                // Grant all the time.
                default   : return APSR_BAD;               // Deny all the time.
        endcase
endfunction : is_apsr_ok

endmodule : arm925t_tlb_check

// ----------------------------------------------------------------------------
// END OF FILE
// ----------------------------------------------------------------------------
