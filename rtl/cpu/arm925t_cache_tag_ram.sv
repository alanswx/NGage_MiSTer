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
// zap_cache_tag_ram.sv; the changes made for this core are marked "ARM925T:"
// and are listed in rtl/cpu/NOTICE and docs/CPU.md.
//
// This is the tag RAM and data RAM unit. The tag RAM holds both the
// virtual tag and the physical address. The physical address is used to
// avoid translation during clean operations. The cache data RAM is also
// present in this unit. This unit has a dedicated memory interface
// because it can perform global clean and flush by itself without
// depending on the cache controller.
//
// ARM925T: WAYS ways (1 or 2). Each way is a tag RAM and a data RAM of
// CACHE_SIZE/WAYS bytes, all read together at the set index of
// i_address_nxt. The hit (o_cache_hit) and the way of interest
// (o_cache_way: the way holding i_lookup_address, else the way a fill
// would take: an invalid way, else the least recently used) are found
// here. o_cache_words are the ways' words at the lookup address, chosen
// from the lines by the address bits (registers) before the hit chooses
// the way (o_cache_word_sel, the hit on way 1), so that the late select
// passes one 32-bit mux and the FSM can format each word in parallel
// with the compares; o_cache_line is the victim's line for a write-back;
// o_cache_tag, o_cache_tag_valid and o_cache_tag_dirty are the victim's
// too, all chosen from registers alone, so the
// FSM's miss decision does not wait for the compares (a hit is a hit
// whatever they say); o_cache_hit_dirty is the hit way's dirty bit. A
// write while the FSM is idle (i_idle) is a store hit: it goes to the way
// that hits, to no way on a miss, so the FSM presents it whatever the
// compares say and they gate the write enables directly. Any other write
// goes to i_cache_way, which the FSM returns from
// o_cache_way (buffered across a fill). One LRU bit per set, the TI925T's
// fixed LRU (TI SPRU671), updated on hits and fills; it is read with the
// set, pipelined and forwarded like the valid bits, so that the way of
// interest is one level of logic past the tag compares. Metadata lives in
// synchronous M10Ks: VALID_GROUP valid banks and sixteen dirty banks per way,
// plus one LRU RAM. A group of VALID_GROUP sets has a live flag, cleared
// atomically on invalidate; the first install rewrites the whole group,
// without epoch rollover.
// Dirty banking retains the original 16-line-per-clock maintenance scan.
// The RAMs are read on the first edge (ZAP's short read) with their collision
// bypass; ZAP's three-stage forwarding form was removed on 2026-10-25.
// ACCEPTED_HIT_UPDATE retains the short D-port's accepted-response LRU owner,
// independently of a younger/held lookup. A whole-cache clean
// walks the lines of every way; a single-line operation by VA finds the
// way holding the tag, one by index takes i_line_way.
//

`include "arm925t_defines.svh"

module arm925t_cache_tag_ram #(

parameter logic ACCEPTED_HIT_UPDATE = 1'b0,
// ARM925T: the read/write set collision as a register loaded on
// the RAM address registers' own edge, not compared after them.
parameter logic REG_COLLISION = 1'b0,
parameter logic TRACK_DIRTY = 1'b1, // The instruction cache is read-only.
parameter logic USE_TAG_WR_FOR_DATA = 1'b0, // Use scalar tag_ram_wr_en for data RAM wren_a.
parameter logic [31:0] CACHE_SIZE = 32'd1024, // Bytes, all ways together.
parameter logic [31:0] CACHE_LINE = 32'd16,
parameter logic [31:0] WAYS       = 32'd2,    // ARM925T: 1 or 2.
// ARM925T: capacity visible to software's by-index maintenance loops.
// Larger physical caches visit every set colour for each reported index.
parameter logic [31:0] INDEX_SIZE = CACHE_SIZE,
// ARM925T: the smaller cache this one behaves as while i_small is high
// (the core's "real cache sizes" setting): the same ways and lines, fewer
// sets. Every set index is then cut to the small cache's (set_mask), the
// sets above it are never read or written, and the whole-cache clean
// walks the small cache's lines in the small cache's clocks. The tags are
// the small cache's in either setting (arm925t_defines.svh). i_small may
// change only under reset. CACHE_SIZE: no such setting, i_small is unused.
parameter logic [31:0] SMALL_SIZE = CACHE_SIZE,
// ARM925T: the sets of a way that share a live flag and a word of the valid
// RAM (a lane each): a power of two. The flags are read through a
// multiplexer from the set index before the RAMs' read edge, LINES /
// VALID_GROUP wide, and the lanes through one VALID_GROUP wide behind the
// RAM; the D-cache's lookup address is the later of the two.
parameter logic [31:0] VALID_GROUP = 32'd4,
// ARM925T: the valid and dirty banks of a way in one byte-lane RAM each
// group (a bank per byte lane, byte enables): the banks share their read
// and write addresses, so the RAM ports are the same; one M10K holds four
// banks instead of one each (always).
// ARM925T: a way's data byte lanes in one byte-enabled RAM (arm925t_ram_bytes)
// instead of one RAM per byte; the lanes share the clock enable and the
// read and write addresses. Enabled for both I-cache and D-cache so I-cache
// packs 4 bytes per M10K instead of stretching 32 byte M10Ks vertically.
localparam logic       DATA_PACK  = 1'b1

)(

input   logic                            i_clk,
input   logic                            i_reset,
input   logic                            i_small,           // ARM925T: behave as SMALL_SIZE
input   logic    [31:0]                  i_address_nxt,
input   logic    [31:0]                  i_address,
input   logic                            i_hold,
input   logic                            i_cache_en,
input   logic    [CACHE_LINE*8-1:0]      i_cache_line,
input   logic    [CACHE_LINE-1:0]        i_cache_line_ben,
output  logic    [CACHE_LINE*8-1:0]      o_cache_line,
output  logic    [WAYS-1:0][31:0]        o_cache_words,     // ARM925T: each way's word at the lookup address
output  logic                             o_cache_word_sel,  // ARM925T: the hit way's word is o_cache_words[1]
// Each way's line and tag as the RAMs give them, and the way that
// o_cache_line, o_cache_tag and the victim's flags are of: for a user that
// registers both ways and chooses afterwards (the D-cache's victim line).
output  logic    [WAYS-1:0][CACHE_LINE*8-1:0]       o_cache_way_line,
output  logic    [WAYS-1:0][`ARM925T_CACHE_TAG_WDT-1:0] o_cache_way_tag,
output  logic    [WAYS-1:0]                         o_cache_way_valid,
output  logic    [WAYS-1:0]                         o_cache_way_dirty,
output  logic    [WAYS-1:0]                         o_cache_way_hit,
output  logic    [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] o_cache_victim,
input   logic                            i_cache_tag_wr_en,
input   logic    [`ARM925T_CACHE_TAG_WDT-1:0]i_cache_tag,
input   logic                            i_cache_tag_dirty,

output  logic    [`ARM925T_CACHE_TAG_WDT-1:0] o_cache_tag,
output  logic                             o_cache_tag_valid,
output  logic                             o_cache_tag_dirty,

//
// ARM925T: the access being looked up (the FSM's i_address, three cycles
// after i_address_nxt, as the RAMs' outputs) and whether it is an access
// at all (for the LRU); the hit and the way of interest for it; the way
// a write (i_cache_tag_wr_en, i_cache_line_ben at i_address) goes to.
//
input   logic    [31:0]                   i_lookup_address,
(* dont_retime *) output logic o_cache_hit_early,
input   logic                             i_access,
input   logic                             i_accepted_hit,
input   logic [31:0]                      i_accepted_address,
input   logic [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] i_accepted_way,
input   logic                             i_idle,
output  logic                             o_cache_hit,
output  logic                             o_cache_hit_dirty,
output  logic    [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] o_cache_way,
input   logic    [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] i_cache_way,

input   logic                             i_cache_clean_req,

/* verilator lint_off UNOPTFLAT */
output  logic                             o_cache_clean_done,
/* verilator lint_on UNOPTFLAT */

input   logic                             i_cache_inv_req,

/* verilator lint_off UNOPTFLAT */
output  logic                             o_cache_inv_done,
/* verilator lint_on UNOPTFLAT */

//
// ARM925T: single-line operation. While i_line_req is high, clean
// (i_line_op[0]) and/or invalidate (i_line_op[1]) the line at
// i_line_addr's index; with i_line_va, the way whose tag matches
// i_line_addr, if any (an operation by VA), else way i_line_way, whatever
// it holds (by index). o_line_done answers until i_line_req falls.
//
input   logic                             i_line_req,
input   logic    [1:0]                    i_line_op,
input   logic                             i_line_va,
input   logic    [31:0]                   i_line_addr,
input   logic    [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] i_line_way,
output  logic                             o_line_done,

//
// Cache clean operations occur through these ports.
// Bus access ports.
//
output  logic                             o_wb_cyc_ff, o_wb_cyc_nxt,
output  logic                             o_wb_stb_ff, o_wb_stb_nxt,
output  logic     [31:0]                  o_wb_adr_ff, o_wb_adr_nxt,
output  logic     [31:0]                  o_wb_dat_ff, o_wb_dat_nxt,
output  logic     [3:0]                   o_wb_sel_ff, o_wb_sel_nxt,
output  logic                             o_wb_wen_ff, o_wb_wen_nxt,
output  logic     [2:0]                   o_wb_cti_ff, o_wb_cti_nxt,
input logic      [31:0]                   i_wb_dat,
input logic                               i_wb_ack

);

// ----------------------------------------------------------------------------

`include "arm925t_localparams.svh"

// ARM925T: lines of a way (sets), lines of all ways, and their widths.
localparam [31:0] LINES     = CACHE_SIZE / WAYS / CACHE_LINE;
localparam [31:0] LINES_ALL = CACHE_SIZE / CACHE_LINE;
localparam [31:0] INDEX_LINES = INDEX_SIZE / WAYS / CACHE_LINE;
localparam [31:0] INDEX_MASK = INDEX_LINES - 32'd1;
localparam [31:0] SET_W     = $clog2(LINES);
localparam [31:0] WAY_W     = WAYS > 1 ? $clog2(WAYS) : 32'd1;
localparam [31:0] FLAT_W    = $clog2(LINES_ALL);      // A line of any way: {way, set}.
localparam [31:0] VG_W      = $clog2(VALID_GROUP);    // A set's lane in its valid group.

localparam [31:0] NUMBER_OF_DIRTY_BLOCKS = LINES_ALL/16; // Keep cache size > 16 bytes.

// ARM925T: the small cache's sets, their width, its lines of all ways as
// {way, set} and its dirty blocks.
localparam [31:0] SMALL_LINES  = SMALL_SIZE / WAYS / CACHE_LINE;
localparam [31:0] SMALL_SET_W  = $clog2(SMALL_LINES);
localparam [31:0] SMALL_FLAT_W = $clog2(SMALL_SIZE / CACHE_LINE);
localparam [31:0] SMALL_BLOCKS = SMALL_SIZE / CACHE_LINE / 16;

// States.
typedef enum logic [12:0] {
        IDLE                           = 13'b0_0000_0000_0001,
        CACHE_CLEAN_GET_ADDRESS        = 13'b0_0000_0000_0010,
        CACHE_CLEAN_WRITE_PRE_PRE_WAIT = 13'b0_0000_0000_0100,
        CACHE_CLEAN_WRITE_PRE_WAIT     = 13'b0_0000_0000_1000,
        CACHE_CLEAN_WRITE_PRE          = 13'b0_0000_0001_0000,
        CACHE_CLEAN_WRITE              = 13'b0_0000_0010_0000,
        CACHE_INV                      = 13'b0_0000_0100_0000,
        LINE_W0                        = 13'b0_0000_1000_0000, // ARM925T: line operation
        LINE_W1                        = 13'b0_0001_0000_0000,
        LINE_W2                        = 13'b0_0010_0000_0000,
        LINE_W3                        = 13'b0_0100_0000_0000,
        LINE_CHECK                     = 13'b0_1000_0000_0000,
        LINE_INV                       = 13'b1_0000_0000_0000,
        `ARM925T_DEFAULT_XX
} t_state;

// Padding widths.
localparam [31:0] BLK_CTR_PAD = 32 - $clog2(NUMBER_OF_DIRTY_BLOCKS) - 1;
localparam [31:0] ADR_CTR_PAD = 32 - $clog2(CACHE_LINE/4) - 1;
localparam [31:0] ZERO_WDT    = $clog2(CACHE_LINE/4) + 1;

// ----------------------------------------------------------------------------

// Metadata arrays are synchronous block RAMs. Only group-initialized flags
// remain flops, so reset does not require a sweep of the dirty RAM.
logic [15:0] dirty_scan;
logic        dirty_scan_zero;
logic [WAYS-1:0][15:0] dirty_group_q, dirty_raw_group_q;
logic [WAYS-1:0]       way_dirty_live;
logic valid_write_en;
logic [SET_W-1:0] valid_write_set;
logic [WAYS-1:0] valid_write_way;
logic valid_write_data;
logic [SET_W-1:0] dirty_write_set;
logic [SET_W-5:0] dirty_read_group;
logic [3:0] dirty_read_bit_ff;
logic [WAYS-1:0] dirty_s1_raw, valid_s1_raw;
logic [SET_W-1:0] hit_upd_set;
logic [WAY_W-1:0] hit_upd_way;
logic [`ARM925T_CACHE_TAG_WDT-1:0]             tag_ram_wr_data;
logic                                      tag_ram_wr_en;
logic [SET_W-1:0]                          tag_ram_wr_addr;     // The set written.
logic [WAYS-1:0]                           wr_sel;              // ARM925T: the way written, one-hot (none: no write).
logic [SET_W-1:0]                          rd_set;   // The set read, in every way.
logic [FLAT_W-1:0]                         rd_flat_ff, rd_flat_nxt;           // ARM925T: the clean walk's or line operation's line.
logic [WAY_W-1:0]                          rd_way;                            // ARM925T: its way.
logic [SET_W-1:0]                          lk_set;              // ARM925T: the lookup's set.
logic                                      take;                // ARM925T: a write-back beat is acknowledged
logic [$clog2(CACHE_LINE/4):0]             adr_ctr_inc;         // ARM925T: the next beat, from registers
logic                                      beat_cur_ok, beat_inc_ok;
logic [2:0]                                cti_cur, cti_inc;
logic [31:0]                               wb_adr_cur, wb_adr_inc, wb_word_cur, wb_word_inc;
logic                                      tag_ram_clear;
logic                                      tag_ram_clean;
t_state                                    state_ff, state_nxt;
(* preserve, dont_retime *) logic          state_is_idle_ff, state_is_idle_w_ff;
logic [$clog2(NUMBER_OF_DIRTY_BLOCKS):0]   blk_ctr_ff, blk_ctr_nxt;
logic [$clog2(CACHE_LINE/4):0]             adr_ctr_ff, adr_ctr_nxt;
logic [WAYS-1:0]                           dirty_q;   // ARM925T: per way, aligned with the RAMs' reads.
logic [WAYS-1:0]                           valid_q;
logic [WAYS-1:0]                           hit;                 // ARM925T: per way.
logic [WAY_W-1:0]                          sel, victim;         // ARM925T: the way of interest; the way a fill takes.
logic [WAYS-1:0][`ARM925T_CACHE_TAG_WDT-1:0]   tag_q;               // ARM925T: the tag RAMs' outputs.
logic [WAYS-1:0][CACHE_LINE*8-1:0]         line_q;              // ARM925T: the data RAMs' outputs.
logic [`ARM925T_CACHE_TAG_WDT-1:0]             walk_tag;            // ARM925T: the walk's or line operation's line.
logic [$clog2(CACHE_LINE)-3:0]             lk_word;             // ARM925T: the lookup's word in its line.
logic [CACHE_LINE*8-1:0]                   walk_line;
logic                                      lru_q; // ARM925T: the set's LRU bit, aligned with the RAMs' reads.
logic                                      hit_upd_en;          // ARM925T: a hit updates the LRU bit of lk_set.
logic                                      hit_pend_en, hit_pend_val; // ARM925T: that update, written a cycle later.
logic [SET_W-1:0]                          hit_pend_set;
logic                                      cache_clean_done_nxt, cache_clean_done_ff;
logic                                      line_mode_ff, line_mode_nxt;   // ARM925T
logic                                      line_hit_ff, line_hit_nxt;     // ARM925T
logic                                      line_done_ff, line_done_nxt;   // ARM925T
logic                                      line_clear;                    // ARM925T
logic                                      pend_en, pend_dirty;           // ARM925T: write-behind
logic [SET_W-1:0]                          pend_addr;                     // ARM925T
logic [WAYS-1:0]                           pend_sel;                      // ARM925T: its way, one-hot

// ARM925T: the small cache is in use; the set index bits that count.
logic                                      in_small;
logic [SET_W-1:0]                          set_mask;
logic [SMALL_FLAT_W-1:0]                   small_flat;          // the clean walk's line, as the small cache counts it
assign in_small    = (SMALL_SIZE < CACHE_SIZE) && i_small;
assign set_mask = in_small ? SET_W'(SMALL_LINES - 32'd1) : SET_W'(LINES - 32'd1);
// The tag bits a lookup compares: all of them in the small cache. In the
// large one the tag's lowest bits are index bits, equal for every line of
// the set read; they are left out, so that a compare against the lines
// of another set (a lookup the FSM does not use) answers as the large
// cache with its own, shorter tag would: the two then agree in every clock.
localparam [31:0] TAG_W = 32 - $clog2(CACHE_LINE) - SMALL_SET_W;
logic [TAG_W-1:0] tag_mask;
assign tag_mask = in_small ? {TAG_W{1'b1}} : ~TAG_W'(LINES / SMALL_LINES - 32'd1);
// (Plain vectors for the compares: sv2v writes an operator between two
// slices of the tag arrays out as one line of 200,000 characters.)
logic [WAYS-1:0][TAG_W-1:0] tag_va;                             // each way's tag, its address part
logic [TAG_W-1:0]           lk_tag, line_tag;                   // the same bits of the lookup's and the line operation's address
assign lk_tag   = i_lookup_address[31 -: TAG_W];
assign line_tag = i_line_addr[31 -: TAG_W];

logic                                      unused;
logic [BLK_CTR_PAD-1:0]                    dummy;
logic [CACHE_LINE*8-32-1:0]                line_dummy;
logic                                      cache_unused0;
logic                                      cache_unused1;
logic [WAYS-1:0][CACHE_LINE*8-1:0]         w_dummy;
logic [WAYS-1:0][`ARM925T_CACHE_TAG_WDT-1:0]   w_dummy_1;

initial
begin
        assert ( WAYS == 1 || WAYS == 2 ) else
        $fatal(2, "arm925t_cache_tag_ram: WAYS must be 1 or 2.");
        assert ( VALID_GROUP == (32'd1 << VG_W) && VALID_GROUP >= 2 && VALID_GROUP < LINES ) else
        $fatal(2, "arm925t_cache_tag_ram: VALID_GROUP must be a power of two below the sets of a way.");
end

assign cache_unused0 = |{i_address[31: $clog2(CACHE_LINE)+SET_W], i_address[$clog2(CACHE_LINE)-1:0],
                         i_lookup_address[$clog2(CACHE_LINE)-1:0]};
assign cache_unused1 = |{i_address_nxt[31: $clog2(CACHE_LINE)+SET_W], i_address_nxt[$clog2(CACHE_LINE)-1:0]};
assign        unused = |{dummy, line_dummy, i_wb_dat, cache_unused0, cache_unused1, w_dummy, w_dummy_1,
                          pend_dirty, dirty_write_set[3:0], meta_d_write, dirty_read_group};   // (read by the dirty RAMs only, which the I-cache has not)

// ARM925T: a line of any way as an index into valid and dirty.
function automatic [FLAT_W-1:0] flat ( input [WAY_W-1:0] w, input [SET_W-1:0] s );
        return FLAT_W'({w, s});
endfunction : flat

// ----------------------------------------------------------------------------

// ARM925T: one tag RAM and one data RAM per way, read at the same set.
if (1) begin : g_short_ram
        // ARM925T: one descriptor for the entire cache. The RAM read and
        // write data capture are unchanged; equality belongs AFTER this
        // edge, not after A's adder and before 32 byte-lane registers.
        (* dont_retime *) logic [SET_W-1:0] rd_addr_q, wr_addr_q;
        logic [WAYS-1:0] tag_en_q;
        logic [WAYS-1:0][CACHE_LINE-1:0] byte_en_q;
        logic [`ARM925T_CACHE_TAG_WDT-1:0] tag_data_q;
        logic [CACHE_LINE*8-1:0] line_data_q;
        // REG_COLLISION: collision_q is rd_addr_q == wr_addr_q, compared
        // before the edge via a dedicated local rd_set_coll copy and balanced
        // 2-LUT equality tree so it never detours through lru_mem at X66.
        (* dont_retime, maxfan = 48 *) logic collision_q;
        (* keep *) wire [SET_W-1:0] rd_set_coll = state_is_idle_ff ?
                (i_address_nxt [`ARM925T_VA__CACHE_INDEX] & set_mask) : rd_flat_ff [SET_W-1:0];
        wire [11:0] coll_xnor = {{(12-SET_W){1'b1}}, ~(rd_set_coll ^ tag_ram_wr_addr)};
        (* keep *) logic [3:0] coll_eq_g;
        always_comb for (int g = 0; g < 4; g++) coll_eq_g[g] = &coll_xnor[3*g +: 3];
        wire collision = REG_COLLISION ? collision_q : rd_addr_q == wr_addr_q;
        always_ff @(posedge i_clk) if (!i_hold) begin
                rd_addr_q <= rd_set_coll;
                wr_addr_q <= tag_ram_wr_addr;
                collision_q <= &coll_eq_g;
                tag_data_q <= tag_ram_wr_data;
                line_data_q <= i_cache_line;
                for (int w=0; w<WAYS; w++) begin
                        tag_en_q[w] <= tag_ram_wr_en && wr_sel[w];
                        byte_en_q[w] <= i_cache_line_ben & {CACHE_LINE{USE_TAG_WR_FOR_DATA ? (tag_ram_wr_en && wr_sel[w]) : wr_sel[w]}};
                end
        end
        logic [WAYS-1:0][CACHE_LINE*8-1:0] way_raw_read;
        for (genvar w=0; w<WAYS; w++) begin : g_way
                (* keep *) wire [SET_W-1:0] rd_set_tag = state_is_idle_ff ?
                        i_address_nxt [`ARM925T_VA__CACHE_INDEX] & set_mask : rd_flat_ff [SET_W-1:0];
                /* verilator lint_off UNUSEDSIGNAL */
                (* keep *) wire [SET_W-1:0] rd_set_data = state_is_idle_ff ?
                        i_address_nxt [`ARM925T_VA__CACHE_INDEX] & set_mask : rd_flat_ff [SET_W-1:0];
                (* keep *) wire [SET_W-1:0] rd_set_word = state_is_idle_w_ff ?
                        i_address_nxt [`ARM925T_VA__CACHE_INDEX] & set_mask : rd_flat_ff [SET_W-1:0];
                (* keep *) logic [(CACHE_LINE/8)-1:0][SET_W-1:0] rd_set_bgrp;
                /* verilator lint_on UNUSEDSIGNAL */
                always_comb for (int g=0; g<(CACHE_LINE/8); g++)
                        rd_set_bgrp[g] = state_is_idle_ff ?
                                (i_address_nxt [`ARM925T_VA__CACHE_INDEX] & set_mask) : rd_flat_ff [SET_W-1:0];
                logic [`ARM925T_CACHE_TAG_WDT-1:0] tag_read;
                // Use the port's module-level RAM template: Quartus 17
                // maps inline arrays in this enclosing cache to registers.
                arm925t_ram #(.WIDTH(`ARM925T_CACHE_TAG_WDT), .DEPTH(LINES), .SHORT_RAW(1'b1)) u_tag (
                    .i_clk(i_clk), .i_clken(!i_hold),
                    .i_wr_en(tag_ram_wr_en && wr_sel[w]), .i_wr_data(tag_ram_wr_data),
                    .i_wr_addr(tag_ram_wr_addr), .i_rd_addr(rd_set_tag),
                    .o_rd_data(tag_read), .o_rd_data_pre());
                assign tag_q[w] = collision && tag_en_q[w] ? tag_data_q : tag_read;
                logic [CACHE_LINE*8-1:0] packed_read, packed_word_read;
                if (DATA_PACK) begin : g_packed_data
                        arm925t_ram_bytes_wren #(.BYTES(CACHE_LINE), .DEPTH(LINES)) u_data (
                            .i_clk(i_clk), .i_clken(!i_hold),
                            .i_wren(USE_TAG_WR_FOR_DATA ? (tag_ram_wr_en && wr_sel[w]) : (|(i_cache_line_ben & {CACHE_LINE{wr_sel[w]}}))),
                            .i_wr_en(USE_TAG_WR_FOR_DATA ? i_cache_line_ben : (i_cache_line_ben & {CACHE_LINE{wr_sel[w]}})),
                            .i_wr_data(i_cache_line),
                            .i_wr_addr(tag_ram_wr_addr), .i_rd_addr(rd_set_data),
                            .o_rd_data(packed_read));
                        // Dedicated local M10K shadow for short-hit word extraction avoids
                        // a 2.04 ns cross-chip wire from victim/walk line_q M10Ks.
                        arm925t_ram_bytes_wren #(.BYTES(CACHE_LINE), .DEPTH(LINES)) u_data_word (
                            .i_clk(i_clk), .i_clken(!i_hold),
                            .i_wren(USE_TAG_WR_FOR_DATA ? (tag_ram_wr_en && wr_sel[w]) : (|(i_cache_line_ben & {CACHE_LINE{wr_sel[w]}}))),
                            .i_wr_en(USE_TAG_WR_FOR_DATA ? i_cache_line_ben : (i_cache_line_ben & {CACHE_LINE{wr_sel[w]}})),
                            .i_wr_data(i_cache_line),
                            .i_wr_addr(tag_ram_wr_addr), .i_rd_addr(rd_set_word),
                            .o_rd_data(packed_word_read));
                end else begin : g_byte_data
                        assign packed_read      = '0;
                        assign packed_word_read = '0;
                end
                for (genvar b=0; b<CACHE_LINE; b++) begin : g_byte
                        logic [7:0] data_read, word_data_read;
                        if (DATA_PACK) begin : g_packed
                                assign data_read      = packed_read[8*b +: 8];
                                assign word_data_read = packed_word_read[8*b +: 8];
                        end else begin : g_ram
                        arm925t_ram #(.WIDTH(32'd8), .DEPTH(LINES), .SHORT_RAW(1'b1)) u_data (
                            .i_clk(i_clk), .i_clken(!i_hold),
                            .i_wr_en((USE_TAG_WR_FOR_DATA ? (tag_ram_wr_en && wr_sel[w]) : wr_sel[w]) && i_cache_line_ben[b]),
                            .i_wr_data(i_cache_line[8*b +: 8]),
                            .i_wr_addr(tag_ram_wr_addr), .i_rd_addr(rd_set_bgrp[b/8]),
                            .o_rd_data(data_read), .o_rd_data_pre());
                        assign word_data_read = data_read;
                        end
                        assign way_raw_read[w][8*b +: 8] = word_data_read;
                        assign line_q[w][8*b +: 8] = collision && byte_en_q[w][b] ?
                                line_data_q[8*b +: 8] : data_read;
                end
                // Commute the 4:1 lk_word mux ahead of collision bypass so M10K portbdataout
                // sees one 4:1 mux instead of collision-mux -> 4:1 word-mux in series.
                (* keep *) wire [31:0] raw_word_ram = way_raw_read[w][32 * lk_word +: 32];
                (* keep *) wire [3:0]  coll_word_en = byte_en_q[w][4 * lk_word +: 4];
                (* keep *) wire [31:0] coll_word_dat = line_data_q[32 * lk_word +: 32];
                always_comb for (int wb=0; wb<4; wb++)
                        o_cache_words[w][8*wb +: 8] = (collision && coll_word_en[wb]) ?
                                coll_word_dat[8*wb +: 8] : raw_word_ram[8*wb +: 8];
                assign w_dummy[w] = line_q[w];
                assign w_dummy_1[w] = tag_q[w];
        end
end : g_short_ram

// ----------------------------------------------------------------------------

assign lk_set  = i_lookup_address[`ARM925T_VA__CACHE_INDEX] & set_mask;
assign lk_word = i_lookup_address[$clog2(CACHE_LINE)-1:2];

localparam int TAG_EQ_GRP = (TAG_W + 2) / 3;
(* keep *) logic [WAYS-1:0] tag_eq_w;
for (genvar wt = 0; wt < WAYS; wt++) begin : g_tag_eq
        wire [3*TAG_EQ_GRP-1:0] tx = {{(3*TAG_EQ_GRP-TAG_W){1'b1}}, ~((tag_q[wt][TAG_W-1:0] ^ lk_tag) & tag_mask)};
        (* keep *) logic [TAG_EQ_GRP-1:0] tg;
        always_comb for (int g = 0; g < TAG_EQ_GRP; g++) tg[g] = &tx[3*g +: 3];
        (* keep *) wire t_lo = &tg[(TAG_EQ_GRP/2)-1:0];
        (* keep *) wire t_hi = &tg[TAG_EQ_GRP-1:(TAG_EQ_GRP/2)];
        assign tag_eq_w[wt] = t_lo && t_hi;
end
always_comb
begin
        for ( int w = 0; w < WAYS; w++ )
        begin
                tag_va[w] = tag_q[w][TAG_W-1:0];
                hit[w] = valid_q[w] && tag_eq_w[w];
        end
end

// ARM925T: compare one stage early for the background-hit ACK. The
// second-stage tag includes RAM forwarding through the preceding edge;
// metadata's write-behind update needs its matching pending-valid bypass.
// A current hit write cannot change tag identity. A current fill write
// changes only the reserved victim/filling lines, which the D-cache FSM
// excludes from HUM. Maintenance never enables a HUM slot.
always_ff @(posedge i_clk)
        if (i_reset) o_cache_hit_early <= 1'b0;
        else if (!i_hold)
                o_cache_hit_early <= |hit;

assign o_cache_way_line  = line_q;
assign o_cache_way_tag   = tag_q;
assign o_cache_way_valid = valid_q;
assign o_cache_way_dirty = dirty_q;
assign o_cache_way_hit   = hit;
assign o_cache_victim    = victim;

if ( WAYS == 1 )
begin : g_direct
        assign victim            = 1'd0;
        assign sel               = 1'd0;
        assign lru_q             = 1'd0;
        assign hit_pend_en       = 1'd0;
        assign hit_pend_val      = 1'd0;
        assign hit_pend_set      = '0;
        assign o_cache_tag       = tag_q[0];
        assign o_cache_line      = line_q[0];
        assign o_cache_word_sel  = 1'd0;
        assign o_cache_tag_valid = valid_q[0];
        assign o_cache_tag_dirty = dirty_q[0];
        assign o_cache_hit_dirty = dirty_q[0];
        assign walk_tag          = tag_q[0];
        assign walk_line         = line_q[0];
end
else
begin : g_lru
        //
        // The LRU bit of a set names the way to fill next: after a hit or a
        // fill, the other way. The bit is read with the set the RAMs read
        // and pipelined three deep with the pending updates forwarded (as
        // the valid bits are), so that the victim is a register's worth of
        // logic at the output. Both updates are written a cycle behind
        // (write-behind, as the tag writes): the hit's through hit_pend_*,
        // the fill's through pend_*. The hit, the later event, wins a set.
        //
        assign victim            = !valid_q[0] ? 1'd0 : !valid_q[1] ? 1'd1 :
            (ACCEPTED_HIT_UPDATE && i_accepted_hit && hit_upd_set == lk_set) ? ~i_accepted_way : lru_q;
        assign sel               = hit[1] ? 1'd1 : hit[0] ? 1'd0 : victim;
        assign hit_upd_en        = ACCEPTED_HIT_UPDATE ? i_accepted_hit : i_access && o_cache_hit;
        assign hit_upd_set       = ACCEPTED_HIT_UPDATE ? i_accepted_address[`ARM925T_VA__CACHE_INDEX] & set_mask : lk_set;
        assign hit_upd_way       = ACCEPTED_HIT_UPDATE ? i_accepted_way : sel;

        // Explicit 2:1 muxes: a variable part-select of the packed arrays
        // became a multiply by the tag width in the generated netlist, and
        // Quartus put it in a DSP block on the hit path. The tag, valid,
        // dirty bits and the line are the victim's (registers only); the
        // hit chooses only between the two words, and only way 1's hit
        // matters for that (on a miss the word is not used).
        (* keep, maxfan = 12 *) wire word_sel_w = valid_q[1] && tag_eq_w[1];
        assign o_cache_tag       = victim ? tag_q[1]   : tag_q[0];
        assign o_cache_line      = victim ? line_q[1]  : line_q[0];
        assign o_cache_word_sel  = word_sel_w;
        assign o_cache_tag_valid = victim ? valid_q[1] : valid_q[0];
        assign o_cache_tag_dirty = victim ? dirty_q[1] : dirty_q[0];
        assign o_cache_hit_dirty = hit[1] ? dirty_q[1] : dirty_q[0];
        assign walk_tag          = rd_way ? tag_q[1]  : tag_q[0];
        assign walk_line         = rd_way ? line_q[1] : line_q[0];

        // The pending updates (last cycle's, registered), forwarded into the
        // reads in flight at every stage; the hit's wins a set.
        function automatic logic lru_fwd ( input [SET_W-1:0] set, input logic prev );
                return set == hit_pend_set && hit_pend_en              ? hit_pend_val :
                       set == pend_addr    && pend_en && (|pend_sel) ? pend_sel[0]  :
                       prev;
        endfunction

        always_ff @ ( posedge i_clk )
        begin
                if ( i_reset )
                begin
                        hit_pend_en <= 1'd0;
                end
                else
                begin
                        hit_pend_en <= hit_upd_en && (!i_hold || (ACCEPTED_HIT_UPDATE && i_accepted_hit));
                end

                hit_pend_set <= hit_upd_set;
                hit_pend_val <= ~hit_upd_way;
        end

        // One RAM write port. Hits take priority; an independent coincident
        // fill waits in one entry. The exclusive install slot bounds this
        // backlog. A newer hit to that set supersedes the deferred fill.
        (* ramstyle = "M10K" *) logic lru_mem [LINES-1:0];
        logic lru_read, lru_read_fwd, lru_read_value;
        logic [SET_W-1:0] lru_read_set_q,lru_write_set_q;
        logic defer_en, defer_val;
        logic [SET_W-1:0] defer_set;
        logic lru_wr_en, lru_wr_val;
        logic [SET_W-1:0] lru_wr_set;
        wire fill_update = pend_en && (|pend_sel);
        assign lru_wr_en = hit_pend_en || fill_update || defer_en;
        assign lru_wr_set = hit_pend_en ? hit_pend_set : fill_update ? pend_addr : defer_set;
        assign lru_wr_val = hit_pend_en ? hit_pend_val : fill_update ? pend_sel[0] : defer_val;
        always_ff @(posedge i_clk) begin
                if (lru_wr_en) lru_mem[lru_wr_set] <= lru_wr_val;
                if (!i_hold || tag_ram_clear || line_clear) begin
                        lru_read <= lru_mem[rd_set];
                        lru_read_fwd <= lru_wr_en;
                        lru_read_set_q<=rd_set;lru_write_set_q<=lru_wr_set;
                        lru_read_value <= lru_wr_val;
                end
                if (i_reset || tag_ram_clear) defer_en <= 1'b0;
                else begin
                        if (lru_wr_en && lru_wr_set == defer_set) defer_en <= 1'b0;
                        if (hit_pend_en && fill_update && hit_pend_set != pend_addr) begin
                                defer_en <= 1'b1;
                                defer_set <= pend_addr;
                                defer_val <= pend_sel[0];
                        end
                end
        end
        wire lru_first = lru_read_fwd && lru_read_set_q==lru_write_set_q ? lru_read_value : lru_read;
        if (1) begin : g_short
                logic hit_en,tag_en,deferred_en,hit_value,tag_value,deferred_value;
                logic [SET_W-1:0] read_set,hit_set,tag_set,deferred_set;
                always_ff @(posedge i_clk) if (!i_hold || tag_ram_clear || line_clear) begin
                        read_set<=rd_set;hit_set<=hit_upd_set;tag_set<=tag_ram_wr_addr;deferred_set<=defer_set;
                        hit_en<=hit_upd_en;tag_en<=tag_ram_wr_en&&(|wr_sel);deferred_en<=defer_en;
                        hit_value<=~hit_upd_way;tag_value<=wr_sel[0];deferred_value<=defer_val;
                end
                assign lru_q = hit_en && hit_set==read_set ? hit_value :
                    tag_en && tag_set==read_set ? tag_value :
                    deferred_en && deferred_set==read_set ? deferred_value : lru_first;
        end : g_short

end

assign o_cache_hit       = |hit;
assign o_cache_way       = sel;

// The way a write goes to: idle, the way that hits (a store hit); else the
// way the FSM buffered with the address (a fill, a clean, a write-through).
always_comb
begin
        for ( int w = 0; w < WAYS; w++ )
        begin
                wr_sel[w]    = i_idle ? hit[w] : ( i_cache_way == WAY_W'(w) );
        end
end

// ----------------------------------------------------------------------------

//
// ARM925T: the valid and dirty bits are written one cycle after the tag RAM
// (write-behind), so that the late write enable from the D-cache FSM drives
// one register instead of the enables of every valid and dirty flop
// (timing). The reads in flight take the live write only into the output
// stage (the lookup two behind the writer, which is at the output in the
// cycle after the write) and the pending write, from pend_*, into every
// stage; upstream forwarded the live write into all three stages, so the
// live enable, a function of the tag compare, sat in front of each. Same
// cycles. Tag writes happen only in IDLE, where no clean, clear or line
// operation is active. Maintenance reads the same registered metadata.
//
always_ff @ ( posedge i_clk )
begin
        if ( i_reset )
        begin
                pend_en <= 1'd0;
        end
        else
        begin
                pend_en <= tag_ram_wr_en && !i_hold;
        end

        pend_addr  <= tag_ram_wr_addr;
        pend_sel   <= wr_sel;
        pend_dirty <= i_cache_tag_dirty;
end

// ARM925T: valid bits are VALID_GROUP interleaved RAM banks per way. One
// live flag per group of VALID_GROUP sets acts as a non-wrapping generation:
// invalidate clears those flags in the original single clock. The next
// install in a dead group writes all the group's bank entries, setting only
// the installed line. No stale RAM bit can become live again; there is no
// epoch rollover.
always_comb begin
        valid_write_en = pend_en || line_clear;
        valid_write_set = pend_addr;
        valid_write_way = pend_sel;
        valid_write_data = 1'b1;
        if (line_clear) begin
                valid_write_set = rd_flat_ff[SET_W-1:0];
                for (int w=0; w<WAYS; w++) valid_write_way[w] = rd_way == WAY_W'(w);
                valid_write_data = 1'b0;
        end
        // (The dirty write's way, enable and data are formed per way below.)
        dirty_write_set = pend_addr;
        if (tag_ram_clean || line_clear) dirty_write_set = rd_flat_ff[SET_W-1:0];
        dirty_read_group = rd_set[SET_W-1:4];
        if (state_ff == IDLE && i_cache_clean_req) dirty_read_group = '0;
        else if (!line_mode_ff && state_ff != IDLE && state_ff != CACHE_INV)
                dirty_read_group = blk_ctr_nxt[SET_W-5:0] & set_mask[SET_W-1:4];
end
// The block counter is {way, block of the way}, of the cache in use.
wire [WAY_W-1:0] clean_way = in_small ? WAY_W'(blk_ctr_ff >> (SMALL_SET_W-4)) : WAY_W'(blk_ctr_ff >> (SET_W-4));
assign dirty_scan = dirty_group_q[clean_way];
(* keep *) wire [WAYS-1:0] dirty_raw_zero;
for (genvar wz=0; wz<WAYS; wz++) begin : g_dirty_raw_zero
    assign dirty_raw_zero[wz] = (dirty_raw_group_q[wz] == 16'd0);
end
// Parallelize the 16-bit NOR with the 32:1 dirty_init_snap_q mux, and precompute
// both blk_ctr_ff and (blk_ctr_ff + 1) read-group indices from registers.
assign dirty_scan_zero = !way_dirty_live[clean_way] || dirty_raw_zero[clean_way];
(* keep *) wire [SET_W-5:0] blk_cur_dgrp = blk_ctr_ff[SET_W-5:0] & set_mask[SET_W-1:4];
(* keep *) wire [SET_W-5:0] blk_inc_dgrp = (SET_W-4)'(blk_ctr_ff[SET_W-5:0] + 1'd1) & set_mask[SET_W-1:4];
wire clean_scan_step = (state_ff == CACHE_CLEAN_GET_ADDRESS) && dirty_scan_zero;
assign small_flat = {blk_ctr_ff[$clog2(SMALL_BLOCKS)-1:0], 4'b0} + SMALL_FLAT_W'(pri_enc(dirty_scan));
always_ff @(posedge i_clk) if (!i_hold || tag_ram_clean || line_clear) dirty_read_bit_ff <= rd_set[3:0];

// ARM925T: metadata uses RAM banks; the short port compares captured
// descriptors after their RAM-read edge, as the tag/byte data port does.
// Valid and dirty maintenance enables are deliberately independent.
(* preserve, dont_retime *) logic [SET_W-1:VG_W] meta_v_read, meta_v_write, meta_v_pending;
(* preserve, dont_retime *) logic [SET_W-1:0] meta_now_v_read, meta_now_v_write;
(* preserve, dont_retime *) logic [WAYS-1:0] meta_now_v_en, meta_pending_en;
logic [SET_W-1:4] meta_d_write;
logic [SET_W-5:0] meta_d_read;
logic [SET_W-1:0] meta_now_d_read, meta_now_d_write;
logic [WAYS-1:0] meta_now_d_en;
logic meta_now_dirty;
if (1) begin : g_short_descriptors
    // Dedicated 1-fanout 5-input half-ALM D-wires prevent sharing one rd_set_desc LUT
    // across meta_v_read, meta_now_v_read, and mnd_read_q (eliminating |asdata).
    wire [SET_W-1:0] nxt_set_masked = i_address_nxt[`ARM925T_VA__CACHE_INDEX] & set_mask;
    (* keep, maxfan = 12 *) wire en_v_desc = !i_hold || tag_ram_clear || line_clear;
    (* keep *) wire [SET_W-1:VG_W] meta_v_read_d     = en_v_desc ? (state_is_idle_ff ? nxt_set_masked[SET_W-1:VG_W] : rd_flat_ff[SET_W-1:VG_W]) : meta_v_read;
    (* keep *) wire [SET_W-1:0]    meta_now_v_read_d = en_v_desc ? (state_is_idle_ff ? nxt_set_masked               : rd_flat_ff[SET_W-1:0])    : meta_now_v_read;
    always_ff @(posedge i_clk) begin
        meta_v_read     <= meta_v_read_d;
        meta_v_write    <= en_v_desc ? valid_write_set[SET_W-1:VG_W]   : meta_v_write;
        meta_v_pending  <= en_v_desc ? pend_addr[SET_W-1:VG_W]         : meta_v_pending;
        meta_now_v_read <= meta_now_v_read_d;
        meta_now_v_write<= en_v_desc ? tag_ram_wr_addr                 : meta_now_v_write;
        if (i_reset) begin
            meta_now_v_en<=0;meta_pending_en<=0;
        end else begin
            meta_pending_en<=en_v_desc ? (pend_sel&{WAYS{pend_en}})       : meta_pending_en;
            meta_now_v_en  <=en_v_desc ? (wr_sel&{WAYS{tag_ram_wr_en}})   : meta_now_v_en;
        end
    end
    (* dont_retime *) logic [SET_W-1:0] mnd_read_q, mnd_write_q;
    (* dont_retime *) logic [WAYS-1:0]  mnd_en_q;
    (* dont_retime *) logic             mnd_dirty_q;
    (* keep, maxfan = 12 *) wire en_d_desc = !i_hold || tag_ram_clean || line_clear;
    (* keep *) wire [SET_W-1:0] mnd_read_d = en_d_desc ? (state_is_idle_ff ? nxt_set_masked : rd_flat_ff[SET_W-1:0]) : mnd_read_q;
    always_ff @(posedge i_clk) begin
        mnd_read_q  <= mnd_read_d;
        mnd_write_q <= en_d_desc ? tag_ram_wr_addr   : mnd_write_q;
        mnd_dirty_q <= en_d_desc ? i_cache_tag_dirty : mnd_dirty_q;
        if (i_reset) mnd_en_q <= '0;
        else         mnd_en_q <= en_d_desc ? (wr_sel & {WAYS{tag_ram_wr_en}}) : mnd_en_q;
    end
    assign meta_now_d_read  = mnd_read_q;
    assign meta_now_d_write = mnd_write_q;
    assign meta_now_d_en    = mnd_en_q;
    assign meta_now_dirty   = mnd_dirty_q;
    if (TRACK_DIRTY) begin : g_dirty_desc
        (* preserve, dont_retime *) logic [SET_W-1:4] md_write_q;
        (* preserve, dont_retime *) logic [SET_W-5:0] md_read_q;
        (* keep *) wire use_idle_dgrp_desc = state_is_idle_ff && !i_cache_clean_req;
        (* keep *) logic [SET_W-5:0] non_idle_cur_desc;
        always_comb non_idle_cur_desc = state_is_idle_ff ? '0 :
            (!line_mode_ff && !state_ff[6]) ? blk_cur_dgrp : rd_flat_ff[SET_W-1:4];
        (* keep *) wire [SET_W-5:0] non_idle_dgrp_desc = clean_scan_step ? blk_inc_dgrp : non_idle_cur_desc;
        (* keep *) wire [SET_W-5:0] dirty_grp_desc = use_idle_dgrp_desc ?
            (i_address_nxt[$clog2(CACHE_LINE)+SET_W-1 : $clog2(CACHE_LINE)+4] & set_mask[SET_W-1:4]) :
            non_idle_dgrp_desc;
        always_ff @(posedge i_clk) begin
            md_read_q   <= en_d_desc ? dirty_grp_desc             : md_read_q;
            md_write_q  <= en_d_desc ? dirty_write_set[SET_W-1:4] : md_write_q;
        end
        assign meta_d_read  = md_read_q;
        assign meta_d_write = md_write_q;
    end else begin : g_nodirty_desc
        wire unused_nd = |{dirty_write_set[SET_W-1:4], clean_scan_step, blk_cur_dgrp, blk_inc_dgrp, meta_d_read, meta_d_write};
        assign meta_d_read  = '0;
        assign meta_d_write = '0;
    end
end : g_short_descriptors

for (genvar w=0; w<WAYS; w++) begin : g_metadata
        (* keep *) wire [VG_W-1:0] rd_vbit_ff = state_is_idle_ff ?
                (i_address_nxt[$clog2(CACHE_LINE)+VG_W-1 : $clog2(CACHE_LINE)] & set_mask[VG_W-1:0]) :
                rd_flat_ff[VG_W-1:0];
        (* keep *) wire [SET_W-VG_W-1:0] rd_vgrp_ff = state_is_idle_ff ?
                (i_address_nxt[$clog2(CACHE_LINE)+SET_W-1 : $clog2(CACHE_LINE)+VG_W] & set_mask[SET_W-1:VG_W]) :
                rd_flat_ff[SET_W-1:VG_W];
        (* keep *) wire [SET_W-VG_W-1:0] rd_vgrp_ram = state_is_idle_ff ?
                (i_address_nxt[$clog2(CACHE_LINE)+SET_W-1 : $clog2(CACHE_LINE)+VG_W] & set_mask[SET_W-1:VG_W]) :
                rd_flat_ff[SET_W-1:VG_W];
        logic [LINES/VALID_GROUP-1:0] valid_live;
        // Snapshot the bitmap straight from FFs to FFs (zero mux before the clock edge!),
        // and perform the group-select mux AFTER the clock edge beside the M10K read.
        (* preserve, dont_retime *) logic [LINES/VALID_GROUP-1:0] valid_live_snap_q;
        (* preserve, dont_retime *) logic [SET_W-VG_W-1:0]        valid_grp_idx_q;
        (* preserve, dont_retime *) logic                         pend_valid_live_q;
        logic valid_live_q;
        logic [VALID_GROUP-1:0] valid_group_q;
        logic [VG_W-1:0] valid_read_bit;
        always_ff @(posedge i_clk) begin
                if (i_reset || tag_ram_clear || !i_cache_en) begin
                        valid_live        <= '0;
                        pend_valid_live_q <= 1'b0;
                end else begin
                        if (pend_en && pend_sel[w]) valid_live[pend_addr[SET_W-1:VG_W]] <= 1'b1;
                        pend_valid_live_q <= valid_live[tag_ram_wr_addr[SET_W-1:VG_W]] ||
                            (pend_en && pend_sel[w] && pend_addr[SET_W-1:VG_W] == tag_ram_wr_addr[SET_W-1:VG_W]);
                end
                if (!i_hold || tag_ram_clear || line_clear) begin
                        valid_read_bit    <= rd_vbit_ff;
                        valid_grp_idx_q   <= rd_vgrp_ff;
                        valid_live_snap_q <= valid_live;
                end
                if (i_reset) begin
                        valid_live_snap_q <= '0;
                        valid_grp_idx_q   <= '0;
                end
        end
        assign valid_live_q = valid_live_snap_q[valid_grp_idx_q];
        logic [VALID_GROUP-1:0] valid_lane_we, valid_lane_wd, valid_lane_q;
        if (1) begin : g_valid_lanes
                arm925t_cache_metadata_lanes #(.DEPTH(LINES/VALID_GROUP), .LANES(VALID_GROUP)) valid_rams (
                        .i_clk(i_clk), .i_read_en(!i_hold || tag_ram_clear || line_clear),
                        .i_write(valid_write_en && valid_write_way[w]),
                        .i_write_en(valid_lane_we), .i_write_data(valid_lane_wd),
                        .i_read_address(rd_vgrp_ram),
                        .i_write_address(valid_write_set[SET_W-1:VG_W]), .o_data(valid_lane_q)
                );
        end : g_valid_lanes
        logic [VALID_GROUP-1:0] v_coll_vec, v_fwd_vec;
        for (genvar b=0; b<VALID_GROUP; b++) begin : g_valid_bank
                logic read_bit, collision, forward_bit;
                wire write_bank = valid_write_en && valid_write_way[w] &&
                    ((!pend_valid_live_q && valid_write_data) ||
                     valid_write_set[VG_W-1:0] == b[VG_W-1:0]);
                wire write_bit = valid_write_set[VG_W-1:0] == b[VG_W-1:0] && valid_write_data;
                if (1) begin : g_packed
                        assign valid_lane_we[b] = write_bank; assign valid_lane_wd[b] = write_bit;
                        assign read_bit = valid_lane_q[b];
                end : g_packed
                always_ff @(posedge i_clk) begin
                        if (!i_hold || tag_ram_clear || line_clear) begin
                                collision <= write_bank;
                                forward_bit <= write_bit;
                        end
                end
                assign v_coll_vec[b]    = collision;
                assign v_fwd_vec[b]     = forward_bit;
                assign valid_group_q[b] = collision && meta_v_write==meta_v_read ? forward_bit : read_bit;
        end
        // Commute 16:1 valid_read_bit mux ahead of collision bypass and pre-reduce
        // registered valid_live/pending/now-forward controls so M10K v_ram_sel sees
        // only 1 LUT to valid_q / hit_way1_ff instead of 4 serial LUTs.
        (* keep *) wire v_ram_sel  = valid_lane_q[valid_read_bit];
        (* keep *) wire v_coll_sel = v_coll_vec[valid_read_bit] && (meta_v_write == meta_v_read);
        (* keep *) wire v_fwd_sel  = v_fwd_vec[valid_read_bit];
        wire v_live_pend = valid_live_q || (meta_pending_en[w] && meta_v_pending == meta_v_read);
        wire v_now_hit   = meta_now_v_en[w] && (meta_now_v_write == meta_now_v_read);
        (* keep *) wire v_force_1  = v_now_hit || (v_live_pend && v_coll_sel && v_fwd_sel);
        (* keep *) wire v_pass_ram = v_live_pend && !v_coll_sel;
        wire v_bit_q = v_coll_sel ? v_fwd_sel : v_ram_sel;
        wire unused_vg = |valid_group_q;
        assign valid_s1_raw[w] = v_live_pend && v_bit_q;

        // Sixteen banks preserve the old 16-line-per-clock clean scanner.
        // No serial walk is introduced for clean/test-and-clean. Each bank
        // has a synchronous read and one update port; no array read mux.
        if (TRACK_DIRTY) begin : g_dirty
        (* keep *) wire use_idle_dgrp = state_is_idle_ff && !i_cache_clean_req;
        (* keep *) wire [SET_W-5:0] non_idle_cur_dgrp = state_is_idle_ff ? '0 :
                (!line_mode_ff && !state_ff[6]) ? blk_cur_dgrp : rd_flat_ff[SET_W-1:4];
        (* keep *) wire [SET_W-5:0] non_idle_dgrp = clean_scan_step ? blk_inc_dgrp : non_idle_cur_dgrp;
        (* keep *) wire [SET_W-5:0] rd_dgrp_ff  = use_idle_dgrp ?
                (i_address_nxt[$clog2(CACHE_LINE)+SET_W-1 : $clog2(CACHE_LINE)+4] & set_mask[SET_W-1:4]) :
                non_idle_dgrp;
        (* keep *) wire [SET_W-5:0] rd_dgrp_ram = use_idle_dgrp ?
                (i_address_nxt[$clog2(CACHE_LINE)+SET_W-1 : $clog2(CACHE_LINE)+4] & set_mask[SET_W-1:4]) :
                non_idle_dgrp;
        logic [LINES/16-1:0] dirty_initialized;
        // Snapshot dirty_initialized FF-to-FF (zero mux after AGU_PAR!) and index after the edge.
        (* preserve, dont_retime *) logic [LINES/16-1:0] dirty_init_snap_q;
        (* preserve, dont_retime *) logic [SET_W-5:0]    dirty_grp_idx_q;
        (* preserve, dont_retime *) logic dirty_update_q;
        (* preserve, dont_retime *) logic pend_dirty_init_q, walk_dirty_init_q;
        logic dirty_initialized_q;
        (* keep, maxfan = 16 *) wire dirty_walk = tag_ram_clean || line_clear;   // a clear by the walk or a line operation
        wire pend_here = pend_en && pend_sel[w];
        wire walk_here = rd_way == WAY_W'(w);
        wire pend_initialized = pend_dirty_init_q;
        wire walk_initialized = walk_dirty_init_q;
        wire dirty_write_here = dirty_walk ? walk_here : pend_here;   // dirty_write_en && dirty_write_way[w]
        always_ff @(posedge i_clk) begin
                if (i_reset) begin
                        dirty_initialized <= '0;
                        pend_dirty_init_q <= 1'b0;
                        walk_dirty_init_q <= 1'b0;
                end else begin
                        if (dirty_walk) begin
                                if (walk_here) dirty_initialized[rd_flat_ff[SET_W-1:4]] <= 1'b1;
                        end else if (pend_here) begin
                                dirty_initialized[pend_addr[SET_W-1:4]] <= 1'b1;
                        end
                        pend_dirty_init_q <= dirty_initialized[tag_ram_wr_addr[SET_W-1:4]] ||
                            (dirty_walk && walk_here && rd_flat_ff[SET_W-1:4] == tag_ram_wr_addr[SET_W-1:4]) ||
                            (!dirty_walk && pend_here && pend_addr[SET_W-1:4] == tag_ram_wr_addr[SET_W-1:4]);
                        walk_dirty_init_q <= dirty_initialized[rd_flat_ff[SET_W-1:4]] ||
                            (dirty_walk && walk_here) ||
                            (!dirty_walk && pend_here && pend_addr[SET_W-1:4] == rd_flat_ff[SET_W-1:4]);
                end
                if (!i_hold || tag_ram_clean || line_clear) begin
                        dirty_init_snap_q <= dirty_initialized;
                        dirty_grp_idx_q   <= rd_dgrp_ff;
                end
                if (!i_hold || tag_ram_clean || line_clear) dirty_update_q<=dirty_write_here;
                if (i_reset) begin
                        dirty_update_q    <= 0;
                        dirty_init_snap_q <= '0;
                        dirty_grp_idx_q   <= '0;
                end
        end
        assign dirty_initialized_q = dirty_init_snap_q[dirty_grp_idx_q];
        logic [15:0] dirty_lane_we, dirty_lane_wd, dirty_lane_q;
        if (1) begin : g_dirty_lanes
                arm925t_cache_metadata_lanes #(.DEPTH(LINES/16), .LANES(16)) dirty_rams (
                        .i_clk(i_clk), .i_read_en(!i_hold || tag_ram_clean || line_clear),
                        .i_write(dirty_write_here),
                        .i_write_en(dirty_lane_we), .i_write_data(dirty_lane_wd),
                        .i_read_address(rd_dgrp_ram),
                        .i_write_address(dirty_write_set[SET_W-1:4]), .o_data(dirty_lane_q)
                );
        end : g_dirty_lanes
        assign way_dirty_live[w] = dirty_initialized_q || (dirty_update_q && meta_d_write==meta_d_read);
        for (genvar b=0; b<16; b++) begin : g_bank
                logic read_bit, collision, forward_bit;
                wire pend_bank = pend_here && (!pend_initialized || pend_addr[3:0] == b[3:0]);
                wire walk_bank = walk_here && (!walk_initialized || rd_flat_ff[3:0] == b[3:0]);
                wire write_bank = dirty_walk ? walk_bank : pend_bank;
                wire write_bit = !dirty_walk && pend_addr[3:0] == b[3:0] && pend_dirty;   // the walk writes zero
                if (1) begin : g_packed
                        assign dirty_lane_we[b] = write_bank; assign dirty_lane_wd[b] = write_bit;
                        assign read_bit = dirty_lane_q[b];
                end : g_packed
                always_ff @(posedge i_clk) begin
                        if (!i_hold || tag_ram_clean || line_clear) begin
                                collision <= write_bank;
                                forward_bit <= write_bit;
                        end
                end
                assign dirty_raw_group_q[w][b] = collision && meta_d_write==meta_d_read ? forward_bit : read_bit;
                assign dirty_group_q[w][b]     = way_dirty_live[w] && dirty_raw_group_q[w][b];
        end
        end else begin : g_read_only
                assign way_dirty_live[w]    = 1'b0;
                assign dirty_raw_group_q[w] = 16'b0;
                assign dirty_group_q[w]     = 16'b0;
        end
        assign dirty_s1_raw[w] = dirty_group_q[w][dirty_read_bit_ff];
        wire unused_vs1 = valid_s1_raw[w];
        if (1) begin : g_short
                assign valid_q[w] = v_force_1 || (v_pass_ram && v_ram_sel);
                assign dirty_q[w] = meta_now_d_en[w] && meta_now_d_write==meta_now_d_read ? meta_now_dirty : dirty_s1_raw[w];
        end : g_short
end

// ----------------------------------------------------------------------------

always_ff @ ( posedge i_clk )
begin
        if ( i_reset )
        begin
                o_wb_cyc_ff             <= 0;
                o_wb_stb_ff             <= 0;
                o_wb_wen_ff             <= 'x;
                o_wb_sel_ff             <= 'x;
                o_wb_dat_ff             <= 'x;
                o_wb_cti_ff             <= CTI_EOB;
                o_wb_adr_ff             <= 'x;
                adr_ctr_ff              <= 0;
                blk_ctr_ff              <= 0;
                cache_clean_done_ff     <= 0;
                rd_flat_ff              <= 0;
                line_mode_ff            <= 0;
                line_hit_ff             <= 0;
                line_done_ff            <= 0;

                // STATE
                state_ff                <= IDLE;
                state_is_idle_ff        <= 1'b1;
                state_is_idle_w_ff      <= 1'b1;
        end
        else
        begin
                o_wb_cyc_ff             <= o_wb_cyc_nxt;
                o_wb_stb_ff             <= o_wb_stb_nxt;
                o_wb_wen_ff             <= o_wb_wen_nxt;
                o_wb_sel_ff             <= o_wb_sel_nxt;
                o_wb_dat_ff             <= o_wb_dat_nxt;
                o_wb_cti_ff             <= o_wb_cti_nxt;
                o_wb_adr_ff             <= o_wb_adr_nxt;
                adr_ctr_ff              <= adr_ctr_nxt;
                blk_ctr_ff              <= blk_ctr_nxt;
                cache_clean_done_ff     <= cache_clean_done_nxt;
                rd_flat_ff              <= rd_flat_nxt;
                line_mode_ff            <= line_mode_nxt;
                line_hit_ff             <= line_hit_nxt;
                line_done_ff            <= line_done_nxt;
                // The state is one-hot and IDLE is bit 0: the bit is the
                // compare, without the 13-bit equality behind state_nxt.
                state_is_idle_ff        <= state_nxt[0];
                state_is_idle_w_ff      <= state_nxt[0];

                // STATE
                state_ff                <= state_nxt;
        end
end

// ----------------------------------------------------------------------------

// The set the RAMs read: the next access in IDLE, else the walk's or line
// operation's line (ARM925T: and its way, for that line's outputs).
assign rd_set = state_ff == IDLE ?
                i_address_nxt [`ARM925T_VA__CACHE_INDEX] & set_mask :
                rd_flat_ff [SET_W-1:0];

assign rd_way = WAY_W'(rd_flat_ff >> SET_W);

// ARM925T: the write-back's next beat is chosen by the acknowledge between
// the current beat and the next, both formed from registers (timing).
assign take        = i_wb_ack && o_wb_stb_ff;
assign adr_ctr_inc = adr_ctr_ff + {{(ZERO_WDT-1){1'd0}}, 1'd1};
assign beat_cur_ok = {{ADR_CTR_PAD{1'd0}}, adr_ctr_ff}  <= ((CACHE_LINE/4) - 1);
assign beat_inc_ok = {{ADR_CTR_PAD{1'd0}}, adr_ctr_inc} <= ((CACHE_LINE/4) - 1);
assign cti_cur     = ({{ADR_CTR_PAD{1'd0}}, adr_ctr_ff}  != (CACHE_LINE/4)-1) ? CTI_BURST : CTI_EOB;
assign cti_inc     = ({{ADR_CTR_PAD{1'd0}}, adr_ctr_inc} != (CACHE_LINE/4)-1) ? CTI_BURST : CTI_EOB;
assign wb_adr_cur  = {walk_tag[`ARM925T_CACHE_TAG__PA], {$clog2(CACHE_LINE){1'd0}}} + ({{(ADR_CTR_PAD-2){1'd0}}, adr_ctr_ff,  2'd0});
assign wb_adr_inc  = {walk_tag[`ARM925T_CACHE_TAG__PA], {$clog2(CACHE_LINE){1'd0}}} + ({{(ADR_CTR_PAD-2){1'd0}}, adr_ctr_inc, 2'd0});
assign wb_word_cur = walk_line[32 * adr_ctr_ff[$clog2(CACHE_LINE/4)-1:0]  +: 32];
assign wb_word_inc = walk_line[32 * adr_ctr_inc[$clog2(CACHE_LINE/4)-1:0] +: 32];
(* keep *) wire [31:0] tr_wb_dat_notake = (state_ff == IDLE) ? 32'd0 :
        (state_ff == CACHE_CLEAN_WRITE) ? (beat_cur_ok ? wb_word_cur : 32'd0) : o_wb_dat_ff;
(* keep *) wire [31:0] tr_wb_dat_take   = (state_ff == IDLE) ? 32'd0 :
        (state_ff == CACHE_CLEAN_WRITE) ? ((o_wb_stb_ff ? beat_inc_ok : beat_cur_ok) ?
                (o_wb_stb_ff ? wb_word_inc : wb_word_cur) : 32'd0) : o_wb_dat_ff;

always_comb
begin:blk1

        // --------------------------------------------------
        // Local Vars Section
        // --------------------------------------------------

        logic [31:0] data;

        // --------------------------------------------------
        // Defaults Value Section
        // (Done to avoid combo loops/incomplete assignments).
        // --------------------------------------------------

        line_dummy              = {(CACHE_LINE*8-32){1'd0}};
        data                    = '0;
        dummy                   = '0;
        state_nxt               = state_ff;
        rd_flat_nxt             = {blk_ctr_ff[$clog2(NUMBER_OF_DIRTY_BLOCKS)-1:0], 4'b0} + FLAT_W'(pri_enc(dirty_scan));
        // ARM925T: the small cache's line, counted as it counts, in this cache's {way, set}.
        if (in_small)
                rd_flat_nxt     = flat ( WAY_W'(small_flat >> SMALL_SET_W), SET_W'(small_flat[SMALL_SET_W-1:0]) );
        tag_ram_wr_addr         = i_address[`ARM925T_VA__CACHE_INDEX] & set_mask;
        tag_ram_wr_en           = 0;
        tag_ram_clear           = 0;
        tag_ram_clean           = 0;
        adr_ctr_nxt             = adr_ctr_ff;
        blk_ctr_nxt             = blk_ctr_ff;
        cache_clean_done_nxt    = cache_clean_done_ff;
        o_cache_inv_done        = 0;
        line_mode_nxt           = line_mode_ff;
        line_hit_nxt            = line_hit_ff;
        line_done_nxt           = line_done_ff & i_line_req;
        line_clear              = 0;
        o_wb_cyc_nxt            = 1'd0;
        o_wb_stb_nxt            = 1'd0;
        o_wb_adr_nxt            = o_wb_adr_ff;
        o_wb_dat_nxt            = o_wb_dat_ff;
        o_wb_sel_nxt            = o_wb_sel_ff;
        o_wb_wen_nxt            = o_wb_wen_ff;
        o_wb_cti_nxt            = o_wb_cti_ff;
        tag_ram_wr_data         = i_cache_tag; // ARM925T: enable qualifies the payload.
        o_cache_clean_done      = cache_clean_done_ff;
        o_line_done             = line_done_ff;

        // --------------------------------------------------
        // FSM Code Section
        // --------------------------------------------------

        case ( state_ff )

        IDLE:
        begin
                `arm925t_kill_access;

                tag_ram_wr_addr = i_address     [`ARM925T_VA__CACHE_INDEX] & set_mask;
                tag_ram_wr_en   = i_cache_tag_wr_en;
                tag_ram_wr_data = i_cache_tag;

                cache_clean_done_nxt = 1'd0;

                if ( i_cache_clean_req && !cache_clean_done_ff )
                begin
                        tag_ram_wr_en = 0;
                        blk_ctr_nxt   = 0;

                        state_nxt     = CACHE_CLEAN_GET_ADDRESS;
                end
                else if ( i_cache_inv_req && !cache_clean_done_ff )
                begin
                        tag_ram_wr_en = 0;
                        state_nxt     = CACHE_INV;
                end
                else if ( i_line_req && !line_done_ff )
                begin
                        // ARM925T: read the line's tag, data, valid, dirty.
                        tag_ram_wr_en       = 0;
                        rd_flat_nxt         = flat ( i_line_way, i_line_addr[`ARM925T_VA__CACHE_INDEX] & set_mask );
                        // By-VA names an actual line. By-index names a
                        // reported set: start with its first physical colour.
                        if (!i_line_va && INDEX_SIZE < CACHE_SIZE)
                                rd_flat_nxt = flat (i_line_way,
                                    i_line_addr[`ARM925T_VA__CACHE_INDEX] & set_mask & INDEX_MASK[SET_W-1:0]);
                        line_mode_nxt       = 1'd1;
                        state_nxt           = LINE_W0;
                end
        end

        // ARM925T: wait for the pipelined RAMs (as for a clean).
        LINE_W0: begin rd_flat_nxt = rd_flat_ff; state_nxt = LINE_W1; end
        LINE_W1: begin rd_flat_nxt = rd_flat_ff; state_nxt = LINE_W2; end
        LINE_W2: begin rd_flat_nxt = rd_flat_ff; state_nxt = LINE_W3; end
        LINE_W3: begin rd_flat_nxt = rd_flat_ff; state_nxt = LINE_CHECK; end

        LINE_CHECK:
        begin
                // ARM925T: the way: by VA, the one holding the tag; by
                // index, i_line_way (already in rd_flat_ff).
                rd_flat_nxt  = rd_flat_ff;
                line_hit_nxt = 1'd0;

                for ( int w = 0; w < WAYS; w++ )
                begin
                        if ( valid_q[w] &&
                             ( i_line_va ? !( |((tag_va[w] ^ line_tag) & tag_mask) )
                                         : WAY_W'(w) == rd_way ) )
                        begin
                                line_hit_nxt = 1'd1;
                                rd_flat_nxt  = flat ( WAY_W'(w), rd_flat_ff[SET_W-1:0] );
                        end
                end

                adr_ctr_nxt = 0;

                if ( i_line_op[0] && line_hit_nxt && dirty_q[WAY_W'(rd_flat_nxt >> SET_W)] )
                begin
                        // Write the line back (CACHE_CLEAN_WRITE returns to LINE_INV).
                        state_nxt = CACHE_CLEAN_WRITE;
                end
                else
                begin
                        state_nxt = LINE_INV;
                end
        end

        LINE_INV:
        begin
                rd_flat_nxt         = rd_flat_ff;
                line_clear          = i_line_op[1] && line_hit_ff;
                line_mode_nxt       = 1'd0;
                line_done_nxt       = 1'd1;
                state_nxt           = IDLE;
                // ARM925T: c0 still reports the phone's 8 KB D-cache.
                // Its index loop must clean/invalidate added sets too.
                // Reuse the maintenance read/write pipeline, preserving the
                // selected way and low set bits. No live hit-path logic.
                // (The small cache has the reported sets and no more: one visit.)
                if (!i_line_va && INDEX_SIZE < CACHE_SIZE && !in_small &&
                    (rd_flat_ff & FLAT_W'(LINES - INDEX_LINES)) != FLAT_W'(LINES - INDEX_LINES))
                begin
                        rd_flat_nxt   = rd_flat_ff + FLAT_W'(INDEX_LINES);
                        line_mode_nxt = 1'd1;
                        line_done_nxt = 1'd0;
                        state_nxt     = LINE_W0;
                end
        end

        CACHE_CLEAN_GET_ADDRESS:
        begin
                if ( dirty_scan_zero )
                begin
                        // Move to next block.
                        {dummy, blk_ctr_nxt} = {dummy, blk_ctr_ff} + 32'd1;

                        if ( {{BLK_CTR_PAD{1'd0}}, blk_ctr_ff} == (in_small ? SMALL_BLOCKS : NUMBER_OF_DIRTY_BLOCKS) - 1 )
                        begin
                                state_nxt            = IDLE;
                                cache_clean_done_nxt = 1'd1;
                        end
                end
                else
                begin
                        // Go to state.
                        state_nxt = CACHE_CLEAN_WRITE_PRE_PRE_WAIT;
                end

                adr_ctr_nxt     = 0; // Initialize address counter.
        end

        CACHE_CLEAN_WRITE_PRE_PRE_WAIT:
        begin
                state_nxt = CACHE_CLEAN_WRITE_PRE_WAIT;
        end

        CACHE_CLEAN_WRITE_PRE_WAIT: // Since RAM is pipelined.
        begin
                state_nxt       = CACHE_CLEAN_WRITE_PRE;
        end

        CACHE_CLEAN_WRITE_PRE: // Since RAM is pipelined.
        begin
                state_nxt       = CACHE_CLEAN_WRITE;
        end

        CACHE_CLEAN_WRITE:
        begin
                // ARM925T: a single-line write-back keeps reading its line.
                if ( line_mode_ff )
                begin
                        rd_flat_nxt = rd_flat_ff;
                end

                adr_ctr_nxt = take ? adr_ctr_inc : adr_ctr_ff;

                if ( !(take ? beat_inc_ok : beat_cur_ok) )
                begin
                        // Remove dirty marking. BUG FIX.
                        tag_ram_clean = 1;

                        // Kill access.
                        `arm925t_kill_access;

                        // Go to new state (ARM925T: back to the line operation).
                        state_nxt = line_mode_ff ? LINE_INV : CACHE_CLEAN_GET_ADDRESS;
                end
                else
                begin
                        data  = take ? wb_word_inc : wb_word_cur;

                        o_wb_cyc_nxt = 1'd1;
                        o_wb_stb_nxt = 1'd1;
                        o_wb_wen_nxt = 1'd1;

                        // Perform a Wishbone write using Physical Address.
                        // Uses WB burst protocol for higher efficency.
                        o_wb_dat_nxt = data;
                        o_wb_adr_nxt = take ? wb_adr_inc : wb_adr_cur;
                        o_wb_cti_nxt = take ? cti_inc : cti_cur;
                        o_wb_sel_nxt = 4'b1111;
                end
        end

        CACHE_INV:
        begin
                tag_ram_clear    = 1'd1;
                state_nxt        = IDLE;
                o_cache_inv_done = 1'd1;
        end

        // ------------------------------------------------------
        // Default Section (To simplify synthesis)
        // ------------------------------------------------------

        default: // Cannot happen.
        begin
                // Assigning X here can simplify synthesis.

                line_dummy              = 'x;
                data                    = 'x;
                dummy                   = 'x;
                state_nxt               = XX;
                rd_flat_nxt             = 'x;
                tag_ram_wr_addr         = 'x;
                tag_ram_wr_en           = 'x;
                tag_ram_clear           = 'x;
                tag_ram_clean           = 'x;
                adr_ctr_nxt             = 'x;
                blk_ctr_nxt             = 'x;
                cache_clean_done_nxt    = 'x;
                o_cache_inv_done        = 'x;
                o_wb_cyc_nxt            = 1'd0;
                o_wb_stb_nxt            = 1'd0;
                o_wb_adr_nxt            = 'x;
                o_wb_dat_nxt            = 'x;
                o_wb_sel_nxt            = 'x;
                o_wb_wen_nxt            = 'x;
                o_wb_cti_nxt            = 'x;
                tag_ram_wr_data         = 'x;
                o_cache_clean_done      = 'x;
        end
        endcase
        // Direct one-hot state bit decode avoids 13-bit enum equality + default-'x expansion.
        tag_ram_clean = state_ff[5] && !(take ? beat_inc_ok : beat_cur_ok);
        tag_ram_clear = state_ff[6];
        line_clear    = state_ff[12] && i_line_op[1] && line_hit_ff;
        o_wb_dat_nxt = i_wb_ack ? tr_wb_dat_take : tr_wb_dat_notake;
end:blk1

// -----------------------------------------------------------------------------

// Priority encoder. Bit 0 is prioritized.
function automatic  [4:0] pri_enc ( input [15:0] in );
                casez ( in )
                16'b???????????????1: return 5'd0;
                16'b??????????????10: return 5'd1;
                16'b?????????????100: return 5'd2;
                16'b????????????1000: return 5'd3;
                16'b???????????10000: return 5'd4;
                16'b??????????100000: return 5'd5;
                16'b?????????1000000: return 5'd6;
                16'b????????10000000: return 5'd7;
                16'b???????100000000: return 5'd8;
                16'b??????1000000000: return 5'd9;
                16'b?????10000000000: return 5'd10;
                16'b????100000000000: return 5'd11;
                16'b???1000000000000: return 5'd12;
                16'b??10000000000000: return 5'd13;
                16'b?100000000000000: return 5'd14;
                16'b1000000000000000: return 5'd15;
                default             : return 5'b11111;
                endcase
endfunction : pri_enc

// -----------------------------------------------------------------------------

endmodule : arm925t_cache_tag_ram

// ----------------------------------------------------------------------------
// END OF FILE
// ----------------------------------------------------------------------------

// A separate inference boundary is intentional. Quartus 17 loses ramstyle
// on scalar memories inside nested generate loops after sv2v elaboration,
// and otherwise implements the small dirty banks as registers.
// ARM925T: LANES one-bit banks with shared read and write
// addresses in one RAM, each bank in its own byte lane with its own write
// enable (byte enables), so Quartus packs four banks into an M10K. The
// unused bits of each byte are written zero. i_write is the RAM's write
// enable, which the caller gives as it knows it (a write always has a lane,
// so it is the lanes' enables ORed, without the OR behind a late choice).
module arm925t_cache_metadata_lanes #(
        parameter integer DEPTH = 32,
        parameter integer LANES = 4
) (
        input logic i_clk,
        input logic i_read_en,
        input logic i_write,
        input logic [LANES-1:0] i_write_en,
        input logic [LANES-1:0] i_write_data,
        input logic [$clog2(DEPTH)-1:0] i_read_address,
        input logic [$clog2(DEPTH)-1:0] i_write_address,
        output logic [LANES-1:0] o_data
);
        logic [LANES-1:0][7:0] wdata, q;
        always_comb for (int l = 0; l < LANES; l++) wdata[l] = {7'd0, i_write_data[l]};
        always_comb for (int l = 0; l < LANES; l++) o_data[l] = q[l][0];
        // Intel's primitive directly (see arm925t_ram_bytes): four lanes per M10K.
        localparam integer W = 8*LANES, BYTES = LANES;
        altsyncram #(
                .operation_mode("DUAL_PORT"), .ram_block_type("M10K"), .intended_device_family("Cyclone V"),
                .lpm_type("altsyncram"), .power_up_uninitialized("FALSE"),
                .width_a(W), .widthad_a($clog2(DEPTH)), .numwords_a(DEPTH),
                .width_b(W), .widthad_b($clog2(DEPTH)), .numwords_b(DEPTH),
                .width_byteena_a(BYTES), .byte_size(8),
                .address_reg_b("CLOCK0"), .outdata_reg_b("UNREGISTERED"),
                .clock_enable_input_a("NORMAL"), .clock_enable_input_b("NORMAL"),
                .clock_enable_output_b("BYPASS"), .rdcontrol_reg_b("CLOCK0"),
                .read_during_write_mode_mixed_ports("OLD_DATA"),
                .address_aclr_b("NONE"), .outdata_aclr_b("NONE")
        ) u_ram (
                .clock0(i_clk), .clocken0(1'b1), .wren_a(i_write), .address_a(i_write_address), .data_a(wdata),
                .byteena_a(i_write_en), .address_b(i_read_address), .rden_b(i_read_en), .q_b(q)
        );
endmodule
