//
// (C)2016-2024 Revanth Kamaraj (krevanth) <revanth91kamaraj@gmail.com>
//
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
// zap_dcache.sv; the changes made for this core are marked "ARM925T:"
// and are listed in rtl/cpu/NOTICE and docs/CPU.md.
//
// This is the top level cache module that contains the MMU and cache.
// This is the data cache.
//

module arm925t_dcache #(
parameter logic [31:0] CACHE_SIZE             = 32'd8192,
parameter logic [31:0] SMALL_SIZE             = CACHE_SIZE, // ARM925T: the cache it is while i_small (arm925t_cache_tag_ram).
parameter logic [31:0] SPAGE_TLB_ENTRIES      = 32'd256,
parameter logic [31:0] SPAGE_TLB_WAYS         = 32'd2,   // ARM925T: ways of the small-page TLB (arm925t_tlb).
parameter logic [31:0] LPAGE_TLB_ENTRIES      = 32'd32,
parameter logic [31:0] SECTION_TLB_ENTRIES    = 32'd64,
parameter logic [31:0] FPAGE_TLB_ENTRIES      = 32'd64,
parameter logic [31:0] CACHE_LINE             = 32'd16,
parameter logic [3:0]  EXT_ABORT_FS           = 4'b1000, // ARM925T: see arm925t_dcache_fsm.
parameter logic [31:0] WAYS                   = 32'd2,   // ARM925T: 1 or 2 (arm925t_cache_tag_ram).
parameter logic [31:0] CPSR_MODE              = 32'd4

)
(

// Clock and reset.
input   logic            i_clk,
input   logic            i_reset,
input   logic            i_small,        // ARM925T: behave as SMALL_SIZE; changes only under reset

// RAM stall.
input   logic            i_stall,
output  logic            o_fill_busy,

// Signals to check (Provide 1 cycle before TLB+cache access).
input   logic   [31:0]   i_address_check,
input   logic            i_wr_check,
input   logic            i_rd_check,

// Address of TLB+Cache access
input   logic    [31:0]  i_address,

// Address of RAM read.
input   logic    [31:0]  i_address_nxt,

// Other control signals from/to processor.
input   logic            i_rd,
input   logic            i_wr,
input   logic [3:0]      i_ben,
input   logic [31:0]     i_dat,
input   logic            i_align_fault,  // ARM925T: alignment fault (see arm925t_core).
input   logic [31:0]     i_va,           // ARM925T: full address, for the FAR.
input   logic [5:0]      i_ldfmt,        // ARM925T: load format (see arm925t_core).
input logic [5:0] i_ldfmt_check,
// ARM925T: the short-port response registers, before the FSM response mux.
// Permission and hit are registered on the same check edge as the word.
output logic [31:0] o_short_data,
output logic o_short_hit,
// ARM925T: the FSM can acknowledge a hit in this clock (IDLE or a background-
// hit slot), registered. A short hit outside it is not accepted now.
output logic o_short_trust,   // o_short_live, and not the clock a fill ends (a register)
output logic  [31:0]     o_dat,
output  logic            o_ack,
output  logic            o_writeback_busy, // ARM925T: CP15 drain fence
output  logic            o_err,
output  logic [7:0]      o_fsr,
output  logic [31:0]     o_far,
output  logic            o_err2,
output  logic [3:0]      o_dbg_dcache, // ARM925T: per-transaction debug events
output  logic            o_dbg_tlb,    // accepted D-TLB walk beat (ACK or ERR)
input   logic [63:0]     i_reg_idx,
input   logic [5:0]      i_reg_idx_bin,
output  logic [63:0]     o_lock,
input logic [5:0] i_lock_owner_hold, i_lock_owner_advance,
input logic i_lock_owner_move,
output  logic           o_lock_any, o_lock_owner,
output  logic           o_lock_return,   // ARM925T: arm925t_dcache_fsm
output  logic           o_ack_fast,      // ARM925T: arm925t_dcache_fsm
output  logic           o_err_fast,      // ARM925T: arm925t_dcache_fsm
output  logic           o_fill_busy_nxt, // ARM925T: arm925t_dcache_fsm
output  logic           o_fill_keep_nxt, // ARM925T: arm925t_dcache_fsm
output  logic           o_fill_kept,     // ARM925T: arm925t_dcache_fsm
output  logic [31:0]     o_reg_dat,
output  logic [63:0]     o_reg_idx,
output  logic            o_reg_idx_valid,
output  logic [5:0]      o_reg_idx_bin,

// MMU controls from/to processor.
input   logic            i_mmu_en,
input   logic            i_writebuffer_en,
input   logic            i_swp,
input   logic            i_cache_en,
input   logic            i_cache_inv_req,
input   logic            i_cache_clean_req,
output logic             o_cache_inv_done,
output  logic            o_cache_clean_done,

// ARM925T: single-line clean/invalidate (arm925t_cache_tag_ram).
input   logic            i_line_req,
input   logic [1:0]      i_line_op,
input   logic            i_line_va,
input   logic [31:0]     i_line_addr,
input   logic            i_line_way,     // ARM925T: of an operation by index
output  logic            o_line_done,

input   logic [CPSR_MODE:0]    i_cpsr,
input   logic [1:0]            i_sr,
input   logic [31:0]           i_baddr,
input   logic [31:0]           i_dac_reg,
input  logic                   i_tlb_inv,

// Wishbone. Signals from all 4 modules are ORed.
output logic              o_wb_stb, o_wb_stb_nxt,
output logic              o_wb_cyc, o_wb_cyc_nxt,
output logic              o_wb_wen, o_wb_wen_nxt,
output logic  [3:0]       o_wb_sel, o_wb_sel_nxt,
output logic  [31:0]      o_wb_dat, o_wb_dat_nxt,
output logic  [31:0]      o_wb_adr, o_wb_adr_nxt,
output logic  [2:0]       o_wb_cti, o_wb_cti_nxt,
output logic  [1:0]       o_wb_bte, o_wb_bte_nxt, // ARM925T: fill burst order
input  logic [31:0]       i_wb_dat,
input  logic              i_wb_ack,
input  logic              i_wb_err

);

`include "arm925t_defines.svh"
`include "arm925t_localparams.svh"

localparam [3:0] SELECT_CCH = 4'b0001;
localparam [3:0] SELECT_TAG = 4'b0010;
localparam [3:0] SELECT_TLB = 4'b0100;
localparam [3:0] SELECT_POST = 4'b1000;

logic [3:0]                      wb_stb;
logic [3:0]                      wb_cyc, eligible_cyc;
logic [3:0]                      wb_wen;
logic [3:0]                      wb_sel [3:0];
logic [31:0]                     wb_dat [3:0];
logic [31:0]                     wb_adr [3:0];
logic [2:0]                      wb_cti [3:0];
logic [1:0]                      fill_bte;
logic [31:0]                     tlb_phy_addr;
logic [7:0]                      tlb_fsr;
logic [31:0]                     tlb_far;
logic                            tlb_fault;
logic                            tlb_cacheable, tlb_bufferable;
logic                            tlb_wt;        // ARM925T
logic                            tlb_busy, tlb_hit_ok, tlb_hit_ok_short;
logic tlb_hit_ready;
logic [CACHE_LINE*8-1:0]         tr_cache_line;    // the victim's line: chosen behind the registers, see way_line_ff
(* dont_retime *) logic [31:0]                     tr_cache_word;    // ARM925T: the short response's formatted hit word
logic [CACHE_LINE*8-1:0]         cf_cache_line;
logic [CACHE_LINE-1:0]           cf_cache_line_ben;
logic                            cf_cache_tag_wr_en;
logic [`ARM925T_CACHE_TAG_WDT-1:0]   tr_cache_tag, cf_cache_tag;
logic                            tr_cache_tag_valid;
logic                            tr_cache_hit_early;
logic                            tr_cache_hit, tr_cache_hit_dirty; // ARM925T
logic [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] tr_cache_way, cf_cache_way, hit_way1_ff; // ARM925T
logic                            tr_cache_tag_dirty, cf_cache_tag_dirty;
logic [WAYS-1:0][CACHE_LINE*8-1:0] raw_way_line, way_line_ff;
logic [WAYS-1:0] fwd_way, fwd_way_ff;
logic [CACHE_LINE-1:0] fwd_ben_ff;
logic [31:0] fwd_dat_ff;
logic [CACHE_LINE*8-1:0] victim_line;
logic [WAYS-1:0][`ARM925T_CACHE_TAG_WDT-1:0] raw_way_tag, way_tag_ff;
logic [WAYS-1:0] raw_way_valid, way_valid_ff, raw_way_dirty, way_dirty_ff, raw_way_hit;
logic [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] raw_victim, victim_ff;
logic [WAYS-1:0][31:0] raw_cache_words;
logic raw_cache_word_sel, raw_cache_hit, raw_cache_hit_dirty;
logic [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] cache_write_way;
logic ram_write, forward_store;
logic [31:0] compare_address;
logic                            cf_cache_clean_req, cf_cache_inv_req;
logic                            cf_line_req, tr_line_done;   // ARM925T
logic                            tr_cache_inv_done, tr_cache_clean_done;
logic [3:0]                      wb_ack;
logic [3:0]                      state_ff, state_nxt;
logic [31:0]                     cache_address;
logic                            hold;
logic                            idle, live_lookup, live_trust;
logic                            fill_busy;
logic [3:0]                      cf_dbg_dcache;
logic                            clean_line_event;
assign o_fill_busy = fill_busy;
assign o_short_data = tr_cache_word;
(* keep, maxfan = 12 *) wire short_hit_w = tr_cache_hit && tlb_hit_ok_short;
assign o_short_hit = short_hit_w;
// ARM925T: during a fill, the line it evicts keeps its tag until UNLOCK_REG
// and still gives a short hit, but its lookups are unsafe: the FSM withholds
// the ACK, and after installation the access misses. live_lookup is
// state_ff[IDLE] || hum_slot_ff, the only states with a hit ACK.
assign o_short_trust = live_trust;
localparam integer SET_W = $clog2(CACHE_SIZE / WAYS / CACHE_LINE);
localparam integer LINE_W = $clog2(CACHE_LINE);
// ARM925T: the set index bits of the cache in use (arm925t_cache_tag_ram).
logic [SET_W-1:0] set_mask;
assign set_mask = (SMALL_SIZE < CACHE_SIZE && i_small) ? SET_W'(SMALL_SIZE / WAYS / CACHE_LINE - 32'd1) :
                                                         SET_W'(CACHE_SIZE / WAYS / CACHE_LINE - 32'd1);
logic [31:0]                     lookup_address;

// ARM925T: the RAMs look up what the CPU presents, in every clock. While a
// request waits (a fill, the restore states), the CPU holds it and puts
// its address on the lookup and check ports itself (arm925t_core: HOLD
// presents W on both), so the cache needs no multiplexer of its own in
// front of the RAMs' address registers and the tag compare. There was
// one until 2026-11-16 (the request's address while the FSM asked for a
// second lookup); it chose between two equal addresses whenever its result
// was used, and sat on the core's worst timing path with 109 loads.
assign lookup_address = i_address_nxt;
logic  [3:0]                     wb_err;
logic                            unused;

// Selection 2 of Wishbone CTI[2x3] is always on all CPU supported modes.
assign wb_cti[2] = CTI_EOB;

// wb_err[1] is unused.
assign unused = |{wb_err[1]};

// Basic cache FSM - serves as manager 0.
arm925t_dcache_fsm #(.CACHE_SIZE(CACHE_SIZE), .SMALL_SIZE(SMALL_SIZE), .CACHE_LINE(CACHE_LINE), 
                 .EXT_ABORT_FS(EXT_ABORT_FS), .WAYS(WAYS) ) u_cache_fsm (
        .i_clk                  (i_clk),
        .i_reset                (i_reset),
        .i_address              (i_address),
        .i_address_check        (i_address_check),
        .i_hit_ok               (tlb_hit_ok),
        .i_cache_hit_early      (tr_cache_hit_early),
        .i_rd                   (i_rd),
        .i_wr                   (i_wr),
        .i_din                  (i_dat),
        .i_align_fault          (i_align_fault),
        .i_va                   (i_va),
        .i_ldfmt                (i_ldfmt),
        .o_idle                 (idle),
        .o_live_lookup          (live_lookup),
        .o_live_trust           (live_trust),
        .o_fill_busy            (fill_busy),
        .o_writeback_busy       (victim_writeback_busy),
        .i_ben                  (i_ben),
        .o_dat                  (o_dat),
        .o_ack                  (o_ack),
        .o_err                  (o_err),
        .o_fsr                  (o_fsr),
        .o_far                  (o_far),
        .i_cache_en             (i_cache_en),
        .i_writebuffer_en       (i_writebuffer_en && i_mmu_en),
        .i_bufferable           (tlb_bufferable),
        .i_swp                  (i_swp),
        .i_post_full            (post_full),
        .o_post_push            (post_push),
        .i_cache_inv            (i_cache_inv_req),
        .i_cache_clean          (i_cache_clean_req),
        .o_cache_inv_done       (o_cache_inv_done),
        .o_cache_clean_done     (o_cache_clean_done),
        .i_line_req             (i_line_req),
        .o_line_done            (o_line_done),
        .o_line_req             (cf_line_req),
        .i_line_done_tr         (tr_line_done),
        .i_cache_line           (tr_cache_line),
        .i_cache_word           (tr_cache_word),
        .i_cache_tag_dirty      (tr_cache_tag_dirty),
        .i_cache_tag            (tr_cache_tag),
        .i_cache_tag_valid      (tr_cache_tag_valid),
        .i_cache_hit            (tr_cache_hit),
        .i_cache_hit_dirty      (tr_cache_hit_dirty),
        .i_cache_way            (tr_cache_way),
        .o_cache_way            (cf_cache_way),
        .o_cache_tag            (cf_cache_tag),
        .o_cache_tag_dirty      (cf_cache_tag_dirty),
        .o_cache_tag_wr_en      (cf_cache_tag_wr_en),
        .o_cache_line           (cf_cache_line),
        .o_cache_line_ben       (cf_cache_line_ben),
        .o_cache_clean_req      (cf_cache_clean_req),
        .i_cache_clean_done     (tr_cache_clean_done),
        .o_cache_inv_req        (cf_cache_inv_req),
        .i_cache_inv_done       (tr_cache_inv_done),
        .i_phy_addr             (tlb_phy_addr),
        .i_fsr                  (tlb_fsr),
        .i_far                  (tlb_far),
        .i_fault                (tlb_fault),
        .i_cacheable            (tlb_cacheable),
        .i_wt                   (tlb_wt),
        .i_busy                 (tlb_busy),
        .i_tlb_hit_ready        (tlb_hit_ready),
        .o_err2                 (o_err2),
        .o_dbg_dcache           (cf_dbg_dcache),
        .o_address              (cache_address),
        .o_wb_cyc_nxt           (wb_cyc[0]),
        .o_hold                 (hold),
        .i_reg_idx              (i_reg_idx),
        .i_reg_idx_bin          (i_reg_idx_bin),
        .o_lock                 (o_lock),
        .i_lock_owner_hold(i_lock_owner_hold),
        .i_lock_owner_advance(i_lock_owner_advance),
        .i_lock_owner_move(i_lock_owner_move),
        .o_lock_any             (o_lock_any),
        .o_lock_owner           (o_lock_owner),
        .o_lock_return          (o_lock_return),
        .o_ack_fast             (o_ack_fast),
        .o_err_fast             (o_err_fast),
        .o_fill_busy_nxt        (o_fill_busy_nxt),
        .o_fill_keep_nxt        (o_fill_keep_nxt),
        .o_fill_kept            (o_fill_kept),
        .o_reg_dat              (o_reg_dat),
        .o_reg_idx              (o_reg_idx),
        .o_reg_idx_valid        (o_reg_idx_valid),
        .o_reg_idx_bin          (o_reg_idx_bin),

        /* verilator lint_off PINCONNECTEMPTY */
        .o_wb_cyc_ff            (),
        .o_wb_stb_ff            (),
        .o_wb_adr_ff            (),
        .o_wb_dat_ff            (),
        .o_wb_sel_ff            (),
        .o_wb_wen_ff            (),
        .o_wb_cti_ff            (),
        /* verilator lint_on PINCONNECTEMPTY */

        .o_wb_stb_nxt           (wb_stb[0]),
        .o_wb_adr_nxt           (wb_adr[0]),
        .o_wb_dat_nxt           (wb_dat[0]),
        .o_wb_sel_nxt           (wb_sel[0]),
        .o_wb_wen_nxt           (wb_wen[0]),
        .o_wb_cti_nxt           (wb_cti[0]),
        .o_wb_bte_nxt           (fill_bte),
        .i_wb_dat               (i_wb_dat),
        .i_wb_ack               (wb_ack[0]),
        .i_wb_err               (wb_err[0])
);

// Buffered write misses have their own bus source. While entries remain,
// no later fill, page-table read or maintenance write may pass them. An
// already launched bus beat is held to completion by the existing arbiter.
// Note: whenever post_push == 1, u_cache_fsm is in IDLE with post_eligible == 1
// and !tlb_busy, so wb_cyc[2:0] == 3'b000 identically; omitting !post_push here
// keeps victim_ff/tr_cache_hit/tlb_fault out of Wishbone arbitration.
logic post_push, post_full, post_busy, victim_writeback_busy;
assign o_writeback_busy = victim_writeback_busy || post_busy;
assign eligible_cyc = {wb_cyc[3], wb_cyc[2:0] & {3{!post_busy}}};
`ifndef SYNTHESIS
always_ff @(posedge i_clk)
        if (!i_reset)
                assert (!(post_push && (|wb_cyc[2:0])))
                        else $fatal(1, "arm925t_dcache: post_push concurrent with wb_cyc[2:0]");
`endif
assign wb_stb[3] = wb_cyc[3];
assign wb_wen[3] = 1'b1;
assign wb_cti[3] = CTI_EOB;
arm925t_store_queue u_post (
        .i_clk(i_clk), .i_reset(i_reset), .i_push(post_push),
        .i_address(tlb_phy_addr), .i_data(i_dat),
        .i_ben(i_ben),
        .o_full(post_full), .o_busy(post_busy),
        .o_cyc_nxt(wb_cyc[3]), .o_address_nxt(wb_adr[3]),
        .o_data_nxt(wb_dat[3]), .o_ben_nxt(wb_sel[3]),
        .i_take(wb_ack[3] || wb_err[3])
);

// Cache Tag RAM - As a manager - this performs cache clean - manager 1.
// ARM925T: enlarged two-way D-caches retain the reported 8 KB geometry
// for index maintenance. The tag manager visits all physical set colours.
// Valid flags by sixteen sets: the lookup address comes late from execute,
// and a flag's read multiplexer stands between it and the RAMs' read edge.
arm925t_cache_tag_ram #(.CACHE_SIZE(CACHE_SIZE), .SMALL_SIZE(SMALL_SIZE), .CACHE_LINE(CACHE_LINE), .WAYS(WAYS),
                   .REG_COLLISION(1'b1),
                   .USE_TAG_WR_FOR_DATA(1'b1),
                   .ACCEPTED_HIT_UPDATE(1'b1),
                   .VALID_GROUP(32'd16),
                   .INDEX_SIZE((WAYS == 2 && CACHE_SIZE > 8192) ? 32'd8192 : CACHE_SIZE)) u_cache_tag_ram (
        .i_clk                  (i_clk),
        .i_reset                (i_reset),
        .i_small                (i_small),
        .i_address_nxt          (lookup_address),
        .i_address              (cache_address),
        .i_lookup_address       (compare_address),            // ARM925T
        .o_cache_hit_early      (tr_cache_hit_early),
        // Held/stale lookups must not update replacement state.
        .i_access               ((i_rd_check || i_wr_check) && idle),
        // ARM925T: only the accepted response updates LRU, including HUM. Its
        // way is registered; a younger check probe may be held or replayed.
        .i_accepted_hit         ((i_rd || i_wr) && o_ack && !o_err && !o_err2 && live_lookup && tr_cache_hit),
        .i_accepted_address     (i_address),
        .i_accepted_way         (hit_way1_ff),
        .i_idle                 (1'b0),
        .o_cache_hit            (raw_cache_hit),
        .o_cache_hit_dirty      (raw_cache_hit_dirty),
        /* verilator lint_off PINCONNECTEMPTY */
        .o_cache_way            (),
        /* verilator lint_on PINCONNECTEMPTY */
        .i_cache_way            (cache_write_way),
        .i_hold                 (hold || i_stall),
        .i_cache_en             (i_cache_en),
        .i_cache_line           (cf_cache_line),
        /* verilator lint_off PINCONNECTEMPTY */
        .o_cache_line           (),
        /* verilator lint_on PINCONNECTEMPTY */
        .o_cache_way_line       (raw_way_line),
        .o_cache_way_tag        (raw_way_tag),
        .o_cache_way_valid      (raw_way_valid),
        .o_cache_way_dirty      (raw_way_dirty),
        .o_cache_way_hit        (raw_way_hit),
        .o_cache_victim         (raw_victim),
        .o_cache_words          (raw_cache_words),
        .o_cache_word_sel       (raw_cache_word_sel),
        .i_cache_line_ben       (cf_cache_line_ben),
        .i_cache_tag_wr_en      (cf_cache_tag_wr_en && ram_write),
        .i_cache_tag            (cf_cache_tag),
        .i_cache_tag_dirty      (cf_cache_tag_dirty),
        /* verilator lint_off PINCONNECTEMPTY */
        .o_cache_tag            (),
        .o_cache_tag_valid      (),
        .o_cache_tag_dirty      (),
        /* verilator lint_on PINCONNECTEMPTY */
        .i_cache_inv_req        (cf_cache_inv_req),
        .o_cache_inv_done       (tr_cache_inv_done),
        .i_cache_clean_req      (cf_cache_clean_req),
        .o_cache_clean_done     (tr_cache_clean_done),
        .i_line_req             (cf_line_req),
        .i_line_op              (i_line_op),
        .i_line_va              (i_line_va),
        .i_line_addr            (i_line_addr),
        .i_line_way             (i_line_way),
        .o_line_done            (tr_line_done),

        /* verilator lint_off PINCONNECTEMPTY */
        .o_wb_cyc_ff            (),
        .o_wb_stb_ff            (),
        .o_wb_adr_ff            (),
        .o_wb_dat_ff            (),
        .o_wb_sel_ff            (),
        .o_wb_wen_ff            (),
        .o_wb_cti_ff            (),
        /* verilator lint_on PINCONNECTEMPTY */

        .o_wb_cyc_nxt           (wb_cyc[1]),
        .o_wb_stb_nxt           (wb_stb[1]),
        .o_wb_adr_nxt           (wb_adr[1]),
        .o_wb_dat_nxt           (wb_dat[1]),
        .o_wb_sel_nxt           (wb_sel[1]),
        .o_wb_wen_nxt           (wb_wen[1]),
        .o_wb_cti_nxt           (wb_cti[1]),
        .i_wb_dat               (i_wb_dat),
        .i_wb_ack               (wb_ack[1])
);

// ARM925T: compare the E-launched RAM result in M1, then capture M2.
// The FSM still classifies the ordered request after the registered TLB
// permission check. A store writes its registered way, never the younger
// probe's hit way. On a miss no speculative store write reaches the RAM.
assign compare_address = i_address_check;
// The FSM exposes its saved victim way. Stores while the lookup is live
// use the registered live hit way.
assign cache_write_way = live_lookup ? hit_way1_ff : cf_cache_way;
assign ram_write = !live_lookup || tr_cache_hit;
// Under live_lookup==1, cache_address == i_address and cf_cache_tag[TAG] == i_address[CACHE_TAG]
// identically; using i_address directly avoids routing o_live_lookup (fanout 192) through the
// 82-load o_address/o_cache_tag muxes before the set/tag compare.
(* keep *) wire fwd_same_set = !( |((compare_address[LINE_W +: SET_W] ^ i_address[LINE_W +: SET_W]) & set_mask) );
assign forward_store = live_lookup && cf_cache_tag_wr_en && tr_cache_hit && fwd_same_set;
always_comb for (int w=0; w<WAYS; w++)
    fwd_way[w] = forward_store &&
        raw_way_tag[w][`ARM925T_CACHE_TAG__TAG] == i_address[`ARM925T_VA__CACHE_TAG];
always_comb begin
    victim_line = (WAYS > 1 && victim_ff[0]) ? way_line_ff[WAYS-1] : way_line_ff[0];
    tr_cache_line = victim_line;
    for (int b=0; b<CACHE_LINE; b++)
        if (((WAYS > 1 && victim_ff[0]) ? fwd_way_ff[WAYS-1] : fwd_way_ff[0]) && fwd_ben_ff[b])
            tr_cache_line[8*b +: 8] = fwd_dat_ff[8*(b%4) +: 8];
end
assign tr_cache_tag       = (WAYS > 1 && victim_ff[0]) ? way_tag_ff[WAYS-1]   : way_tag_ff[0];
assign tr_cache_tag_valid = (WAYS > 1 && victim_ff[0]) ? way_valid_ff[WAYS-1] : way_valid_ff[0];
assign tr_cache_tag_dirty = (WAYS > 1 && victim_ff[0]) ?
    (way_dirty_ff[WAYS-1] || fwd_way_ff[WAYS-1]) :
    (way_dirty_ff[0]      || fwd_way_ff[0]);
assign tr_cache_way       = (WAYS == 1) ? 1'd0 : (tr_cache_hit ? hit_way1_ff : victim_ff);
`include "arm925t_load_format.svh"
generate if (1) begin : g_short_response
    logic [31:0] formatted;
    // ARM925T: W already owns registered store data, byte enables and way.
    // Build the possible word result independently of the FSM's full-line
    // write enables. Permission/acceptance selects the finished result;
    // it no longer traverses byte merge and load formatting in series.
    // WAY_FORMAT: each way's candidate is finished (merge and format)
    // before the hit chooses; the hit, the last-arriving term, drives only
    // the final 2:1 select. Equal to the serial form for every way.
    logic [WAYS-1:0][31:0] raw_fmt_w, st_fmt_w;
    logic       fmt_lo_half;
    logic [1:0] fmt_sel_mid, fmt_sel_hi;
    wire fwd_same_word = (compare_address[LINE_W-1:2] == i_address[LINE_W-1:2]);
    always_comb begin
        fmt_lo_half = !i_ldfmt_check[3] && !i_ldfmt_check[2] && (i_ldfmt_check[1] || i_ldfmt_check[0]);
        fmt_sel_mid = i_ldfmt_check[2] ? 2'd0 : (i_ldfmt_check[3] ? 2'd1 : ((i_ldfmt_check[1] || i_ldfmt_check[0]) ? 2'd2 : 2'd3));
        fmt_sel_hi  = (i_ldfmt_check[2] || (!i_ldfmt_check[3] && !i_ldfmt_check[1] && i_ldfmt_check[0])) ? 2'd0 :
                      (i_ldfmt_check[3] ? 2'd1 : (i_ldfmt_check[1] ? 2'd2 : 2'd3));
    end
    for (genvar w=0; w<WAYS; w++) begin : g_way_fmt
        logic [31:0] way_store;
        always_comb begin
            way_store = raw_cache_words[w];
            for (int b=0; b<4; b++)
                if (i_ben[b]) way_store[8*b +: 8] = i_dat[8*b +: 8];
        end
        for (genvar s=0; s<2; s++) begin : g_src_fmt
            wire [31:0] src_d = (s == 0) ? raw_cache_words[w] : way_store;
            (* keep *) logic [31:0] rot_d;
            (* keep, maxfan = 8 *) logic [2:0] b_sign_rep;
            (* keep, maxfan = 8 *) logic [1:0] h_sign_rep;
            wire [15:0] h_val = i_ldfmt_check[5] ? src_d[31:16] : src_d[15:0];
            (* keep *) logic [31:0] fmt_out;
            always_comb begin
                case (i_ldfmt_check[5:4])
                    2'd0:    rot_d = src_d;
                    2'd1:    rot_d = {src_d[7:0],  src_d[31:8]};
                    2'd2:    rot_d = {src_d[15:0], src_d[31:16]};
                    default: rot_d = {src_d[23:0], src_d[31:24]};
                endcase
                for (int r=0; r<3; r++) b_sign_rep[r] = src_d[{i_ldfmt_check[5:4], 3'd7}];
                for (int r=0; r<2; r++) h_sign_rep[r] = i_ldfmt_check[5] ? src_d[31] : src_d[15];
                fmt_out = {
                    (fmt_sel_hi  == 2'd0) ? 8'd0 : (fmt_sel_hi  == 2'd1) ? {8{b_sign_rep[2]}} : (fmt_sel_hi  == 2'd2) ? {8{h_sign_rep[1]}} : rot_d[31:24],
                    (fmt_sel_hi  == 2'd0) ? 8'd0 : (fmt_sel_hi  == 2'd1) ? {8{b_sign_rep[1]}} : (fmt_sel_hi  == 2'd2) ? {8{h_sign_rep[0]}} : rot_d[23:16],
                    (fmt_sel_mid == 2'd0) ? 8'd0 : (fmt_sel_mid == 2'd1) ? {8{b_sign_rep[0]}} : (fmt_sel_mid == 2'd2) ? h_val[15:8]        : rot_d[15:8],
                    fmt_lo_half ? h_val[7:0] : rot_d[7:0]
                };
            end
            if (s == 0) begin : g_raw_fmt
                assign raw_fmt_w[w] = fmt_out;
            end else begin : g_st_fmt
                assign st_fmt_w[w]  = fmt_out;
            end
`ifndef SYNTHESIS
            always_ff @(posedge i_clk) if (!i_reset)
                assert (fmt_out == ld_transform(src_d, i_ldfmt_check))
                    else $fatal(1, "arm925t_dcache: fmt_out mismatch");
`endif
        end
    end
    wire sel_way1 = (WAYS > 1) && raw_cache_word_sel;
    // Pre-mux store-forwarded vs raw formatted word per way independently of late
    // sel_way1 (word_sel_w) so word_sel_w drives only 1 final 3-input half-ALM LUT.
    (* keep, maxfan = 12 *) wire take_fwd_w0 = forward_store && fwd_same_word && (cache_write_way == '0);
    (* keep, maxfan = 12 *) wire take_fwd_w1 = forward_store && fwd_same_word && (cache_write_way != '0);
    (* keep *) wire [31:0] fmt_way0 = take_fwd_w0 ? st_fmt_w[0]      : raw_fmt_w[0];
    (* keep *) wire [31:0] fmt_way1 = take_fwd_w1 ? st_fmt_w[WAYS-1] : raw_fmt_w[WAYS-1];
    always_comb formatted = sel_way1 ? fmt_way1 : fmt_way0;
    wire [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] raw_hit_way1 = (WAYS > 1) ? raw_way_hit[WAYS-1] : 1'b0;
    (* keep, maxfan = 24 *) wire short_en = !hold && !i_stall;
    always_ff @(posedge i_clk) begin
        if (short_en) begin
            way_line_ff <= raw_way_line;
            way_tag_ff <= raw_way_tag;
            way_valid_ff <= raw_way_valid;
            way_dirty_ff <= raw_way_dirty;
            fwd_way_ff <= fwd_way;
            fwd_ben_ff <= cf_cache_line_ben;
            fwd_dat_ff <= cf_cache_line[31:0];
            victim_ff <= raw_victim;
            tr_cache_word <= formatted;
        end
        hit_way1_ff        <= short_en ? raw_hit_way1 : hit_way1_ff;
        tr_cache_hit       <= short_en ? raw_cache_hit : tr_cache_hit;
        tr_cache_hit_dirty <= short_en ? (raw_cache_hit_dirty ||
            (forward_store && raw_cache_hit && raw_hit_way1 == cache_write_way)) : tr_cache_hit_dirty;
    end
end : g_short_response endgenerate

// TLB control module. Includes TLB RAM inside - Manager 2.
arm925t_tlb #(
        .CHECK_WALK            (1'b1),
        .LPAGE_TLB_ENTRIES      (LPAGE_TLB_ENTRIES),
        .SPAGE_TLB_ENTRIES      (SPAGE_TLB_ENTRIES),
        .SPAGE_TLB_WAYS         (SPAGE_TLB_WAYS),
        .SECTION_TLB_ENTRIES    (SECTION_TLB_ENTRIES),
        .FPAGE_TLB_ENTRIES      (FPAGE_TLB_ENTRIES)
)
u_tlb (
        .i_clk          (i_clk),
        .i_reset        (i_reset),
        .i_address      (i_address),
        .i_address_nxt  (i_address_nxt),
        .i_address_check(i_address_check),
        .i_idle         (idle),
        .i_access       (i_rd || i_wr),
        .i_access_done  (o_ack && (i_rd || i_wr) && !o_err2 && !i_stall),
        .i_wr_check     (i_wr_check),
        .i_rd_check     (i_rd_check),
        // Preserve all TLB reads and the permission-check result while
        // the CPU waits for a fill. Cache RAMs must still accept writes.
        .i_hold         (hold || i_stall || (fill_busy && (i_rd || i_wr) && !o_ack)),
        .i_cpsr         (i_cpsr),
        .i_sr           (i_sr),
        .i_dac_reg      (i_dac_reg),
        .i_baddr        (i_baddr),
        .i_mmu_en       (i_mmu_en),
        .i_inv          (i_tlb_inv),
        .o_phy_addr     (tlb_phy_addr),
        .o_fsr          (tlb_fsr),
        .o_far          (tlb_far),
        .o_fault        (tlb_fault),
        .o_cacheable    (tlb_cacheable),
        .o_wt           (tlb_wt),
        .o_bufferable   (tlb_bufferable),
        .o_busy         (tlb_busy),
        .o_hit_ready    (tlb_hit_ready),
        .o_hit_ok       (tlb_hit_ok),
        .o_hit_ok_short (tlb_hit_ok_short),
        .o_wb_stb_nxt   (wb_stb[2]),
        .o_wb_cyc_nxt   (wb_cyc[2]),
        .o_wb_adr_nxt   (wb_adr[2]),
        .o_wb_wen_nxt   (wb_wen[2]),
        .o_wb_sel_nxt   (wb_sel[2]),
        .o_wb_dat_nxt   (wb_dat[2]),
        .i_wb_dat       (i_wb_dat),
        .i_wb_ack       (wb_ack[2]),
        .i_wb_err       (wb_err[2])
);

// Sequential Block
// ARM925T: explicit whole-cache and line cleaning use the tag manager,
// while evictions use the cache FSM. Count each line at its last beat.
always_ff @(posedge i_clk)
        if (i_reset)
                clean_line_event <= 1'b0;
        else
                clean_line_event <= state_ff == SELECT_TAG && o_wb_stb &&
                    o_wb_wen && o_wb_cti == CTI_EOB && (i_wb_ack || i_wb_err);

assign o_dbg_dcache = cf_dbg_dcache | {1'b0, clean_line_event, 2'b0};
assign o_dbg_tlb = state_ff == SELECT_TLB && o_wb_cyc && o_wb_stb && (i_wb_ack || i_wb_err);

always_ff @ ( posedge i_clk )
begin
        if ( i_reset )
        begin
                state_ff <= SELECT_CCH;
                o_wb_stb <= 1'd0;
                o_wb_cyc <= 1'd0;
                o_wb_adr <= 'x;
                o_wb_cti <= CTI_EOB;
                o_wb_bte <= 2'b00;
                o_wb_sel <= 'x;
                o_wb_dat <= 'x;
                o_wb_wen <= 'x;
        end
        else
        begin
                state_ff <= state_nxt;
                o_wb_stb <= o_wb_stb_nxt;
                o_wb_cyc <= o_wb_cyc_nxt;
                o_wb_adr <= o_wb_adr_nxt;
                o_wb_cti <= o_wb_cti_nxt;
                o_wb_bte <= o_wb_bte_nxt;
                o_wb_sel <= o_wb_sel_nxt;
                o_wb_dat <= o_wb_dat_nxt;
                o_wb_wen <= o_wb_wen_nxt;
        end
end

// Next state logic.
always_comb
begin
        // Change state only if strobe is inactive or strobe has just completed.
        if ( !o_wb_stb || (o_wb_stb && (i_wb_ack || i_wb_err)) )
        begin
                casez(eligible_cyc)
                4'b1??? : state_nxt = SELECT_POST;
                4'b01?? : state_nxt = SELECT_TLB;
                4'b001? : state_nxt = SELECT_TAG;
                4'b0001 : state_nxt = SELECT_CCH;
                default: state_nxt = state_ff;
                endcase
        end
        else
        begin
            state_nxt = state_ff;
        end
end

// Route ACKs to respective managers.
always_comb
begin
        case(state_ff)
        SELECT_CCH      : {wb_err, wb_ack} = {3'd0, i_wb_err, 3'd0, i_wb_ack};
        SELECT_TAG      : {wb_err, wb_ack} = {2'd0, i_wb_err, 1'd0, 2'd0, i_wb_ack, 1'd0};
        SELECT_TLB      : {wb_err, wb_ack} = {1'd0, i_wb_err, 2'd0, 1'd0, i_wb_ack, 2'd0};
        SELECT_POST     : {wb_err, wb_ack} = {i_wb_err, 3'd0, i_wb_ack, 3'd0};
        default         : {wb_err, wb_ack } = {8{1'dx}};
        endcase
end

//
// ARM925T: the next CYC is any manager's when the bus may change hands
// (the condition the state machine uses), else the current manager's: the
// value the mux below would give, since the manager the priority select
// chooses has CYC whenever any has; one level after the acknowledge
// instead of through the select (timing).
//
assign o_wb_cyc_nxt = ( !o_wb_stb || (o_wb_stb && (i_wb_ack || i_wb_err)) ) ? (|eligible_cyc) : (|(state_ff & wb_cyc));

// ARM925T: compute the selected strobe directly, alongside arbitration.
// The hold case still uses the current owner; a new request retains the
// TLB > tag > cache priority even if a manager's CYC and STB differ.
assign o_wb_stb_nxt = (!o_wb_stb || i_wb_ack || i_wb_err) ?
        ((eligible_cyc[3] && wb_stb[3]) ||
         (!eligible_cyc[3] && eligible_cyc[2] && wb_stb[2]) ||
         (!eligible_cyc[3] && !eligible_cyc[2] && eligible_cyc[1] && wb_stb[1]) ||
         (!eligible_cyc[3] && !eligible_cyc[2] && !eligible_cyc[1] && eligible_cyc[0] && wb_stb[0])) :
        (|(state_ff & wb_stb));

// Pre-mux non-POST Wishbone address and write-data independently of late o_post_push
// (eligible_cyc[3]) so o_post_push drives only one final 2:1 mux before u_wb_merger.
(* keep *) logic [31:0] non_post_wb_adr, non_post_wb_dat;
(* keep *) logic [31:0] d_wb_adr_mux;
(* keep, maxfan = 12 *) logic take_post_adr, take_post_dat;
wire unused_wb_dat2 = |wb_dat[2];
always_comb begin
        logic [3:0] np_sel;
        if (!o_wb_stb || (o_wb_stb && (i_wb_ack || i_wb_err))) begin
                take_post_adr = eligible_cyc[3];
                take_post_dat = eligible_cyc[3] || (state_ff[3] && (eligible_cyc[2:0] == 3'b000));
                np_sel = eligible_cyc[2] ? SELECT_TLB :
                         eligible_cyc[1] ? SELECT_TAG :
                         eligible_cyc[0] ? SELECT_CCH : state_ff;
        end else begin
                take_post_adr = state_ff[3];
                take_post_dat = state_ff[3];
                np_sel = state_ff;
        end
        case (np_sel)
                SELECT_TLB: begin non_post_wb_adr = wb_adr[2]; non_post_wb_dat = 32'd0;     end
                SELECT_TAG: begin non_post_wb_adr = wb_adr[1]; non_post_wb_dat = wb_dat[1]; end
                default:    begin non_post_wb_adr = wb_adr[0]; non_post_wb_dat = wb_dat[0]; end
        endcase
        d_wb_adr_mux = take_post_adr ? wb_adr[3] : non_post_wb_adr;
end

// Combo signals for external MUXing.
always_comb
begin
        case(state_nxt)
        SELECT_POST:
        begin
                o_wb_cti_nxt = CTI_EOB;
                o_wb_bte_nxt = 2'b00;
                o_wb_sel_nxt = wb_sel[3];
                o_wb_wen_nxt = 1'b1;
        end
        SELECT_CCH:
        begin
                o_wb_cti_nxt = wb_cti[0];
                o_wb_bte_nxt = fill_bte;
                o_wb_sel_nxt = wb_sel[0];
                o_wb_wen_nxt = wb_wen[0];
        end
        SELECT_TAG:
        begin
                o_wb_cti_nxt = wb_cti[1];
                o_wb_bte_nxt = 2'b00;
                o_wb_sel_nxt = wb_sel[1];
                o_wb_wen_nxt = wb_wen[1];
        end
        SELECT_TLB:
        begin
                o_wb_cti_nxt = wb_cti[2];
                o_wb_bte_nxt = 2'b00;
                o_wb_sel_nxt = wb_sel[2];
                o_wb_wen_nxt = wb_wen[2];
        end
        default:
        begin
                o_wb_cti_nxt = 'x;
                o_wb_bte_nxt = 'x;
                o_wb_sel_nxt = 'x;
                o_wb_wen_nxt = 'x;
        end
        endcase
        o_wb_dat_nxt = take_post_dat ? wb_dat[3] : non_post_wb_dat;
        o_wb_adr_nxt = d_wb_adr_mux;
end

endmodule : arm925t_dcache

// ----------------------------------------------------------------------------
// END OF FILE
// ----------------------------------------------------------------------------
