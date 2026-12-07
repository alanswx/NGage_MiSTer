//
//  (C)2016-2024 Revanth Kamaraj (krevanth) <revanth91kamaraj@gmail.com>
//
//  This program is free software; you can redistribute it and/or
//  modify it under the terms of the GNU General Public License
//  as published by the Free Software Foundation; either version 3
//  of the License, or (at your option) any later version.
//
//  This program is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU General Public License for more details.
//
//  You should have received a copy of the GNU General Public License
//  along with this program; if not, write to the Free Software
//  Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA
//  02110-1301, USA.
//
//  Part of the N-Gage QD core's ARM925T (rtl/cpu). Derived from ZAP's
//  zap_cache_fsm.sv; the changes made for this core are marked "ARM925T:"
//  and are listed in rtl/cpu/NOTICE and docs/CPU.md.
//
//  This is the core state machine for the memory subsystem. Talks to both
//  processor and the TLB controller. Cache uploads and downloads are done
//  using an incrementing burst on the Wishbone bus for maximum efficiency
//

`include "arm925t_defines.svh"

module arm925t_icache_fsm   #(
        parameter logic [31:0] CACHE_SIZE    = 32'd16384,  // Bytes.
        parameter logic [31:0] SMALL_SIZE    = CACHE_SIZE, // ARM925T: the tags' geometry (arm925t_defines.svh).
        parameter logic [31:0] CACHE_LINE    = 32'd16,
        parameter logic [31:0] WAYS          = 32'd2      // ARM925T: ways (arm925t_cache_tag_ram).
)

// ----------------------------------------------
//  Port List
// ----------------------------------------------

(

// Clock and reset
input   logic                      i_clk,
input   logic                      i_reset,

// From/to processor
input   logic    [31:0]            i_address,
input   logic    [31:0]            i_address_check, // ARM925T: next lookup
input   logic                      i_stall,
input   logic                      i_rd,
input   logic                      i_wr,
input   logic    [31:0]            i_din,
input   logic    [3:0]             i_ben,

output  logic     [31:0]            o_dat,
(* maxfan = 8 *) output logic       o_ack,
output logic                        o_ack_tlb,
output  logic                       o_err,
output  logic     [7:0]             o_fsr,
output  logic     [31:0]            o_far,
output  logic                       o_err2,
// ARM925T: words with pending=1 must not execute until done resolves fault.
// A first-beat no-late-error guarantee permits pending=0 during a demand fill.
output  logic                       o_fill_pending,
output  logic                       o_fill_done,
output  logic                       o_fill_fault,
// ARM925T: observation taps, pruned when the debug outputs are unused.
// [0] demand burst completed (including a fault), [1] demand bus wait.
output  logic [1:0]                 o_dbg_icache,

// From/To CP15 unit
input   logic                      i_cache_en,
input   logic                      i_cache_inv,
input   logic                      i_cache_clean,

output  logic                       o_cache_inv_done,
output  logic                       o_cache_clean_done,

// From/to cache.
input   logic    [CACHE_LINE*8-1:0]     i_cache_line,       // the victim's line
input   logic    [WAYS-1:0][31:0]       i_cache_words,      // ARM925T: each way's word at i_address
input   logic                           i_cache_word_sel,   // ARM925T: the hit way's is [1]

input   logic                           i_cache_tag_dirty,
input   logic  [`ARM925T_CACHE_TAG_WDT-1:0] i_cache_tag,
input   logic                           i_cache_tag_valid,
// ARM925T: the tag RAM's hit and way of interest for i_address; the way a
// tag or line write goes to (the lookup's way, kept across a fill).
input   logic                           i_cache_hit,
input   logic  [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] i_cache_way,
output  logic  [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] o_cache_way,

output  logic   [`ARM925T_CACHE_TAG_WDT-1:0] o_cache_tag,
output  logic                            o_cache_tag_dirty,
output  logic                            o_cache_tag_wr_en,

output  logic     [CACHE_LINE*8-1:0] o_cache_line,
output  logic     [CACHE_LINE-1:0]   o_cache_line_ben,

output  logic                       o_cache_clean_req,
input   logic                       i_cache_clean_done,

output  logic                       o_cache_inv_req,
input   logic                       i_cache_inv_done,

output logic [31:0]                 o_address,

// From/to TLB unit
input   logic    [31:0]            i_phy_addr,
input   logic    [7:0]             i_fsr,
input   logic    [31:0]            i_far,
input   logic                      i_fault,
input   logic                      i_cacheable,
input   logic                      i_busy,
output  logic                      o_hold,

// Cache state
output  logic                      o_idle,

// Bus access ports.
output  logic                   o_wb_cyc_ff, o_wb_cyc_nxt,
output  logic                   o_wb_stb_ff, o_wb_stb_nxt,
output  logic     [31:0]        o_wb_adr_ff, o_wb_adr_nxt,
output  logic     [31:0]        o_wb_dat_ff, o_wb_dat_nxt,
output  logic     [3:0]         o_wb_sel_ff, o_wb_sel_nxt,
output  logic                   o_wb_wen_ff, o_wb_wen_nxt,
output  logic     [2:0]         o_wb_cti_ff, o_wb_cti_nxt,
output  logic     [1:0]         o_wb_bte_nxt,
input   logic                   i_wb_ack,
input   logic    [31:0]         i_wb_dat,
input   logic                   i_wb_err,
input   logic                   i_wb_no_late_error

);

// ----------------------------------------------------------------------------
// Includes and Localparams
// ----------------------------------------------------------------------------

`include "arm925t_localparams.svh"
`include "arm925t_defines.svh"

// States
localparam [3:0] IDLE                 = 4'd0; // Resting state.
localparam [3:0] UNCACHEABLE          = 4'd1; // Uncacheable access.
localparam [3:0] UNCACHEABLE_PREPARE  = 4'd2; // Prepare uncacheable access.
localparam [3:0] CLEAN_SINGLE         = 4'd3; // Ultimately cleans up cache line. Parent state
localparam [3:0] FETCH_SINGLE         = 4'd4; // Ultimately validates cache line. Parent state
localparam [3:0] INVALIDATE           = 4'd5; // Cache invalidate parent state
localparam [3:0] CLEAN                = 4'd6; // Cache clean parent state
localparam [3:0] UNC_DONE             = 4'd7; // ARM925T: uncacheable access completes

localparam [3:0] FILL_COMPLETE        = 4'd8; // Commit or abort the buffered fetches.

localparam [31:0] NUMBER_OF_STATES    = 32'd9;

localparam [31:0] ADR_PAD              =  32'd32 - $clog2(CACHE_LINE/4) - 32'd1;
localparam [31:0] ADR_PAD_MINUS_2      =  ADR_PAD - 32'd2;
localparam [31:0] LINE_PAD             = (CACHE_LINE * 32'd8) - 32'd32;

// ----------------------------------------------------------------------------
// Variables
// ----------------------------------------------------------------------------

logic                                     cache_dirty;

logic [$clog2(NUMBER_OF_STATES)-1:0]      state_ff, state_nxt;
logic [31:0]                              buf_ff [(CACHE_LINE/4)-1:0];
logic [31:0]                              buf_nxt[(CACHE_LINE/4)-1:0];
logic                                     cache_clean_req_nxt,
                                          cache_clean_req_ff;
logic                                     cache_inv_req_nxt,
                                          cache_inv_req_ff;
logic [$clog2(CACHE_LINE/4):0]            adr_ctr_ff, adr_ctr_nxt; // Needs to take on 0,1,2,3, ... CACHE_LINE/4
logic                                     rhit, whit;              // For debug only.

// From/to processor
logic    [31:0]                           address;
logic                                     wr;
logic    [31:0]                           din;
logic    [3:0]                            ben; // Valid only for writes.
logic    [CACHE_LINE*8-1:0]               cache_line;
logic  [`ARM925T_CACHE_TAG_WDT-1:0]           cache_tag; // Tag
logic    [31:0]                           phy_addr;

// ARM925T: a burst's next beat is chosen by the acknowledge between two
// candidates formed from registers, the current beat's and the next's,
// instead of being computed after it (timing).
logic                                     take;
logic [$clog2(CACHE_LINE/4):0]            adr_ctr_inc;
logic                                     beat_cur_ok, beat_inc_ok;
logic [2:0]                               cti_cur, cti_inc;
logic [31:0]                              wb_adr_cur, wb_adr_inc;       // the write-back's beats
logic [31:0]                              fetch_adr_cur, fetch_adr_inc; // the fill's beats

assign take          = o_wb_stb_ff && (i_wb_ack | i_wb_err);
assign adr_ctr_inc   = adr_ctr_ff + {{$clog2(CACHE_LINE/4){1'd0}}, 1'd1};
assign beat_cur_ok   = {{ADR_PAD{1'd0}}, adr_ctr_ff}  <= ((CACHE_LINE/4) - 1);
assign beat_inc_ok   = {{ADR_PAD{1'd0}}, adr_ctr_inc} <= ((CACHE_LINE/4) - 1);
assign cti_cur       = ({{ADR_PAD{1'd0}}, adr_ctr_ff}  != ((CACHE_LINE/4) - 1)) ? CTI_BURST : CTI_EOB;
assign cti_inc       = ({{ADR_PAD{1'd0}}, adr_ctr_inc} != ((CACHE_LINE/4) - 1)) ? CTI_BURST : CTI_EOB;
assign wb_adr_cur    = {cache_tag[`ARM925T_CACHE_TAG__PA], {$clog2(CACHE_LINE){1'd0}}} + ({{ADR_PAD_MINUS_2{1'd0}}, adr_ctr_ff,  2'd0});
assign wb_adr_inc    = {cache_tag[`ARM925T_CACHE_TAG__PA], {$clog2(CACHE_LINE){1'd0}}} + ({{ADR_PAD_MINUS_2{1'd0}}, adr_ctr_inc, 2'd0});
assign fetch_adr_cur = {phy_addr[31:$clog2(CACHE_LINE)], fetch_word_cur, 2'b00};
assign fetch_adr_inc = {phy_addr[31:$clog2(CACHE_LINE)], fetch_word_inc, 2'b00};
// ARM925T: rotate only the 16-byte demand fill's word index. The beat
// counter still counts from zero to three for EOB.
logic [$clog2(CACHE_LINE/4)-1:0] fetch_start_ff, fetch_start_nxt;
logic [$clog2(CACHE_LINE/4)-1:0] fetch_word_cur, fetch_word_inc;
logic fetch_wrap_ff, fetch_wrap_nxt;
assign fetch_word_cur = fetch_start_ff + adr_ctr_ff[$clog2(CACHE_LINE/4)-1:0];
assign fetch_word_inc = fetch_start_ff + adr_ctr_inc[$clog2(CACHE_LINE/4)-1:0];
assign o_wb_bte_nxt = state_ff == FETCH_SINGLE && fetch_wrap_ff ? 2'b01 : 2'b00;
logic  [(WAYS > 1 ? $clog2(WAYS) : 1)-1:0] way;       // ARM925T: the line's way


// ARM925T: one registered word bypasses the tag/data lookup during a
// fill. Select the next lookup when the PC pipeline advances, or
// refresh the held lookup when it stalls (including a just-arrived beat).
// The valid mask belongs to this fill only; never use a previous line's data.
(* keep *) logic [CACHE_LINE/4-1:0] fill_valid_nxt;
logic [CACHE_LINE/4-1:0] fill_valid_ff;
logic fill_fault_ff, fill_fault_nxt;
logic [31:0] fill_lookup, response_dat_ff;
logic fill_ready_ff;
logic fill_no_late_error_ff;
(* preserve, dont_retime *) logic fill_done_out_ff, fill_fault_out_ff;
// Avoid routing the full 9-state state_nxt Mux68 cone (including CLEAN_SINGLE)
// into fill_*_ff synchronous clears: fill state is only live in FETCH_SINGLE
// and stalled FILL_COMPLETE, and always passes through IDLE before another fill.
wire fill_active_keep = (state_ff == FETCH_SINGLE) ||
                        (state_ff == FILL_COMPLETE && !i_cache_inv && !i_cache_clean && i_stall);
wire fill_done_nxt    = (state_ff == FETCH_SINGLE && !(take ? beat_inc_ok : beat_cur_ok)) ||
                        (state_ff == FILL_COMPLETE && !i_cache_inv && !i_cache_clean && i_stall);
(* keep *) wire fill_line_match   = (fill_lookup[31:$clog2(CACHE_LINE)] == address[31:$clog2(CACHE_LINE)]);
(* keep *) wire fill_ready_notake = !i_reset && fill_active_keep && fill_line_match &&
                                    fill_valid_ff[fill_lookup[$clog2(CACHE_LINE)-1:2]];
(* keep *) wire fill_ready_take   = !i_reset && fill_active_keep && fill_line_match &&
                                    (fill_valid_ff[fill_lookup[$clog2(CACHE_LINE)-1:2]] ||
                                     (state_ff == FETCH_SINGLE &&
                                      o_wb_adr_ff[$clog2(CACHE_LINE)-1:2] == fill_lookup[$clog2(CACHE_LINE)-1:2]));
// The producer's first-beat guarantee is sampled alongside that beat's
// data/valid bit. No word can ACK through fill_ready_ff before this edge.
// Only ordinary 16-byte demand fills qualify.
// This bit removes only the FIFO execution quarantine, not translation,
// permission, per-word validity, cache-control or redirect checks.
always_ff @(posedge i_clk)
        if (i_reset || !fill_active_keep)
                fill_no_late_error_ff <= 1'b0;
        else if (state_ff == FETCH_SINGLE && take && adr_ctr_ff == 0)
                fill_no_late_error_ff <= CACHE_LINE == 16 && fetch_wrap_ff &&
                                         i_wb_no_late_error && !i_wb_err;
assign fill_lookup = i_stall ? i_address : i_address_check;
assign o_dbg_icache[0] = state_ff == FETCH_SINGLE && take && o_wb_cti_ff == CTI_EOB;
assign o_dbg_icache[1] = state_ff == FETCH_SINGLE && o_wb_cyc_ff && o_wb_stb_ff && !take;
// Pending means provisional execution, not physical bus occupancy. The
// separate debug demand-fill taps still observe the entire transaction.
assign o_fill_pending = state_ff == FETCH_SINGLE && !fill_no_late_error_ff;
assign o_fill_done = fill_done_out_ff;
assign o_fill_fault = fill_fault_out_ff;

always_ff @(posedge i_clk)
begin
        if (i_reset) begin
                fill_done_out_ff  <= 1'b0;
                fill_fault_out_ff <= 1'b0;
        end else begin
                fill_done_out_ff  <= fill_done_nxt;
                fill_fault_out_ff <= fill_done_nxt && fill_fault_nxt;
        end
        if (i_reset || !fill_active_keep)
        begin
                fill_valid_ff <= '0;
                fill_fault_ff <= 1'd0;
        end
        else
        begin
                fill_valid_ff <= fill_valid_nxt;
                fill_fault_ff <= fill_fault_nxt;
        end
        fill_ready_ff <= take ? fill_ready_take : fill_ready_notake;
        if (state_ff == UNCACHEABLE && (i_wb_ack || i_wb_err))
                response_dat_ff <= i_wb_dat;
        else if (state_ff != UNC_DONE)
                response_dat_ff <= (state_ff == FETCH_SINGLE && take &&
                                    o_wb_adr_ff[$clog2(CACHE_LINE)-1:2] == fill_lookup[$clog2(CACHE_LINE)-1:2]) ?
                                   i_wb_dat : buf_ff[fill_lookup[$clog2(CACHE_LINE)-1:2]];
end


logic                                     unused;

// ----------------------------------------------------------------------------
// Logic
// ----------------------------------------------------------------------------

// Unused
assign unused = |{rhit, whit, phy_addr[$clog2(CACHE_LINE)-1:0]};

// Tie flops to the output
assign o_cache_clean_req = cache_clean_req_ff; // Tie req flop to output.
assign o_cache_inv_req   = cache_inv_req_ff;   // Tie inv flop to output.

// Alias (ARM925T: the tag compare is in the tag RAM, i_cache_hit)
assign cache_dirty = i_cache_tag_dirty;

// Buffers
always_ff @ ( posedge i_clk )
begin
        if ( state_ff == IDLE )
        begin
                address         <= i_address ;
                wr              <= i_wr;
                din             <= i_din;
                ben             <= i_ben;
                cache_line      <= i_cache_line;
                cache_tag       <= i_cache_tag;
                phy_addr        <= i_phy_addr;
                way             <= i_cache_way;
        end
end

// Sequential Block
always_ff @ ( posedge i_clk )
begin
        if ( i_reset )
        begin
                // Things that are assigned to 'x on
                // reset indicates that they do not
                // actually need to be reset.

                o_wb_cyc_ff             <= 0;
                o_wb_stb_ff             <= 0;
                o_wb_wen_ff             <= 'x;
                o_wb_sel_ff             <= 'x;
                o_wb_dat_ff             <= 'x;
                o_wb_cti_ff             <= CTI_EOB;
                o_wb_adr_ff             <= 'x;
                cache_clean_req_ff      <= 0;
                cache_inv_req_ff        <= 0;
                adr_ctr_ff              <= 0;
                fetch_start_ff          <= '0;
                fetch_wrap_ff           <= 1'b0;

                // STATE
                state_ff                <= IDLE;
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
                cache_clean_req_ff      <= cache_clean_req_nxt;
                cache_inv_req_ff        <= cache_inv_req_nxt;
                adr_ctr_ff              <= adr_ctr_nxt;
                fetch_start_ff          <= fetch_start_nxt;
                fetch_wrap_ff           <= fetch_wrap_nxt;

                // STATE
                state_ff                <= state_nxt;
        end
end

always_ff @ ( posedge i_clk )
begin
        for(int i=0;i<CACHE_LINE/4;i++)
        begin
                buf_ff[i] <= buf_nxt[i];
        end
end

//
// ARM925T: the bus response of an uncacheable access is registered and
// passed on in UNC_DONE, a cycle later, so that the bus acknowledge is not
// in the same cycle as the pipeline's stall (timing).
//
logic        unc_err_ff;

always_ff @ ( posedge i_clk )
begin
        if ( state_ff == UNCACHEABLE && (i_wb_ack || i_wb_err) )
        begin
                unc_err_ff <= i_wb_err;
        end
end

// Idle indication
always_ff @ ( posedge i_clk )
begin
        o_idle <= ~(|state_nxt);
end

// Output data port (ARM925T: the word of the way that hits, selected in
// the tag RAM by the address before the hit; only the hit chooses here).
assign o_dat = (state_ff == UNC_DONE || state_ff == FETCH_SINGLE || state_ff == FILL_COMPLETE) ?
               response_dat_ff :
               i_cache_word_sel ? i_cache_words[(WAYS > 1) ? 1 : 0] : i_cache_words[0];

// ==========================================================
// STATE MACHINE (Next State Logic)
// ==========================================================

// ARM925T: compute o_ack in a dedicated combinational block that never reads
// i_stall (code_stall depends combinationally on o_ack in arm925t_core).
// Precompute ack_if_req and ack_if_noreq from state/cache predicates so late
// i_rd (which carries redirect_ff.valid) enters only a single final 2:1 mux.
(* keep *) logic ack_if_req, ack_if_noreq;
always_comb
begin : ack_comb
        ack_if_req   = 1'd0;
        ack_if_noreq = 1'd0;

        case (state_ff)
        IDLE:
        begin
                ack_if_noreq = !(i_cache_inv || i_cache_clean);
                ack_if_req   = !(i_cache_inv || i_cache_clean) &&
                               (i_fault || i_busy || (i_cache_en && i_cacheable && i_cache_hit));
        end

        UNCACHEABLE_PREPARE,
        UNCACHEABLE,
        INVALIDATE,
        CLEAN:
        begin
                ack_if_req   = 1'd0;
                ack_if_noreq = 1'd0;
        end

        UNC_DONE,
        CLEAN_SINGLE,
        FILL_COMPLETE:
        begin
                ack_if_req   = 1'd1;
                ack_if_noreq = 1'd1;
        end

        FETCH_SINGLE:
        begin
                ack_if_noreq = 1'd0;
                ack_if_req   = !i_wr && !wr && fill_ready_ff && !fill_fault_ff &&
                               !i_busy && !i_fault && i_cache_en && i_cacheable &&
                               !i_cache_inv && !i_cache_clean;
        end

        default:
        begin
                ack_if_req   = 'x;
                ack_if_noreq = 'x;
        end
        endcase

        o_ack     = (i_rd || i_wr) ? ack_if_req : ack_if_noreq;
        o_ack_tlb = (i_rd || i_wr) && ack_if_req;
end : ack_comb

// Pre-compute non-IDLE bus strobe ahead of late i_rd (which carries o_redirect)
// so i_rd traverses ONE single LUT into o_wb_stb_nxt instead of 3 kept LUTs.
(* keep *) wire idle_unc_gate =
        (state_ff == IDLE && !i_cache_inv && !i_cache_clean && !i_fault && !i_busy && !i_cache_en);
(* keep *) wire stb_other_noack =
        (state_ff == UNCACHEABLE_PREPARE) ||
        (state_ff == UNCACHEABLE && o_wb_stb_ff) ||
        ((state_ff == CLEAN_SINGLE || state_ff == FETCH_SINGLE) && beat_cur_ok);
(* keep *) wire stb_other_ack =
        (state_ff == UNCACHEABLE_PREPARE) ||
        ((state_ff == CLEAN_SINGLE || state_ff == FETCH_SINGLE) && (o_wb_stb_ff ? beat_inc_ok : beat_cur_ok));
(* keep *) wire stb_other = (i_wb_ack || i_wb_err) ? stb_other_ack : stb_other_noack;
assign o_wb_stb_nxt = stb_other || (idle_unc_gate && (i_rd || i_wr));
assign o_wb_cyc_nxt = o_wb_stb_nxt;

task automatic kill_bus_payload;
        o_wb_wen_nxt = 1'b0;
        o_wb_adr_nxt = 32'b0;
        o_wb_dat_nxt = 32'b0;
        o_wb_sel_nxt = 4'b0;
        o_wb_cti_nxt = CTI_EOB;
endtask

localparam int FC_LINE_W = 32 - $clog2(CACHE_LINE);
localparam int FC_NGRP   = (FC_LINE_W + 2) / 3;
wire [3*FC_NGRP-1:0] fc_xnor = {{(3*FC_NGRP-FC_LINE_W){1'b1}}, ~(i_address[31:$clog2(CACHE_LINE)] ^ address[31:$clog2(CACHE_LINE)])};
(* keep *) logic [FC_NGRP-1:0] fc_eq_g;
always_comb for (int g = 0; g < FC_NGRP; g++) fc_eq_g[g] = &fc_xnor[3*g +: 3];
(* keep *) wire fc_eq_lo = &fc_eq_g[(FC_NGRP/2)-1:0];
(* keep *) wire fc_eq_hi = &fc_eq_g[FC_NGRP-1:(FC_NGRP/2)];

always_comb
begin:blk1

       // -----------------------------------------
       // Local Vars Section
       // ----------------------------------------

       logic [$clog2(CACHE_LINE/4)-1:0] tmp;

        // ---------------------------------------
        // Default Values Section
        // (Done To Avoid Combo Loops/Incomplete Assignments)
        // ---------------------------------------

        tmp                     = {($clog2(CACHE_LINE/4)){1'd0}};
        state_nxt               = state_ff;
        fill_valid_nxt          = fill_valid_ff;
        fill_fault_nxt          = fill_fault_ff;
        adr_ctr_nxt             = adr_ctr_ff;
        fetch_start_nxt         = fetch_start_ff;
        fetch_wrap_nxt          = fetch_wrap_ff;
        o_wb_adr_nxt            = o_wb_adr_ff;
        o_wb_dat_nxt            = o_wb_dat_ff;
        o_wb_cti_nxt            = o_wb_cti_ff;
        o_wb_wen_nxt            = o_wb_wen_ff;
        o_wb_sel_nxt            = o_wb_sel_ff;
        cache_clean_req_nxt     = cache_clean_req_ff;
        cache_inv_req_nxt       = cache_clean_req_ff;
        o_fsr                   = 0;
        o_far                   = 0;
        o_cache_tag             = 0;
        o_cache_inv_done        = 0;
        o_cache_clean_done      = 0;
        o_cache_tag_dirty       = 0;
        o_cache_tag_wr_en       = 0;
        o_cache_line            = 0;
        o_cache_line_ben        = 0;
        o_hold                  = 1'd0;
        o_err                   = 0;
        o_err2                  = 0;
        o_address               = address;
        o_cache_way             = way;

        for(int i=0;i<CACHE_LINE/4;i++)
        begin
                buf_nxt[i]    = buf_ff[i];
        end

        rhit                     = 0;
        whit                     = 0;

        // --------------------------------------
        // FSM Code Section
        // --------------------------------------

        case(state_ff)

        IDLE:
        begin
                kill_bus_payload();



                if ( i_cache_inv )
                begin
                        state_nxt   = INVALIDATE;
                end
                else if ( i_cache_clean )
                begin
                        state_nxt   = CLEAN;
                end
                else if ( !i_rd && !i_wr )
                begin
                end
                else if ( i_fault )
                begin
                        // MMU access fault.
                        o_err        = 1'd1;
                        o_fsr        = i_fsr;
                        o_far        = i_far;
                end
                else if ( i_busy )
                begin
                        // Wait it out
                        o_err2      = 1'd1;
                end
                else if ( i_rd || i_wr )
                begin
                        if ( !i_cache_en )
                        begin
                                        state_nxt       = UNCACHEABLE;
                                        // ARM925T: translated address, as in arm925t_dcache_fsm.
                                        o_wb_adr_nxt    = i_phy_addr;
                                        o_wb_dat_nxt    = i_din;
                                        o_wb_wen_nxt    = i_wr;
                                        o_wb_sel_nxt    = i_ben;
                                        o_wb_cti_nxt    = CTI_EOB;
                        end
                        else if ( i_cacheable )
                        begin
                                // ARM925T: the valid bit is the victim's: a
                                // hit is a hit whatever it says.
                                casez ({i_cache_hit,i_cache_tag_valid})

                                2'b1?: // Cache Hit
                                begin
                                        if ( i_rd ) // Read request.
                                        begin
                                                rhit         = 1'd1;
                                        end
                                        else if ( i_wr ) // Write request
                                        begin
                                                whit         = 1'd1;

                                                o_cache_line =
                                                {(CACHE_LINE/4){i_din}};

                                                o_cache_line_ben  = ben_comp (
                                                        i_address[$clog2(CACHE_LINE)-1:2],
                                                        i_ben );

                                                // Write to tag and also write out physical address.
                                                o_cache_tag_wr_en                = 1'd1;
                                                o_cache_tag[`ARM925T_CACHE_TAG__TAG] = i_address[`ARM925T_VA__CACHE_TAG];
                                                o_cache_tag_dirty                = 1'd1;

                                                o_cache_tag[`ARM925T_CACHE_TAG__PA]  =
                                                i_phy_addr[31:$clog2(CACHE_LINE)];

                                                o_address                        = i_address;
                                                o_cache_way                      = i_cache_way;
                                        end
                                end

                                default: // Cache Miss (2'b01 or 2'b00)
                                begin
                                        begin
                                                // ARM925T: hold the lookup; the fill buffer
                                                // will answer it without a PC replay.

                                                if ( i_cache_tag_valid && cache_dirty )
                                                begin
                                                        // Set up counter
                                                        adr_ctr_nxt = 0;

                                                        // Clean a single cache line
                                                        state_nxt = CLEAN_SINGLE;
                                                end
                                                else if ( i_rd | i_wr )
                                                begin
                                                        // Set up counter
                                                        adr_ctr_nxt = 0;

                                                        // No address arithmetic follows ACK:
                                                        // current/next wrapped candidates use these
                                                        // miss-start registers in FETCH_SINGLE.
                                                        fetch_start_nxt = CACHE_LINE == 16 ?
                                                            i_phy_addr[$clog2(CACHE_LINE)-1:2] : '0;
                                                        fetch_wrap_nxt = CACHE_LINE == 16;
                                                        state_nxt = FETCH_SINGLE;
                                                end
                                        end
                                end
                                endcase
                        end
                        else // Non cacheable.
                        begin
                                        state_nxt = UNCACHEABLE_PREPARE;
                                        o_hold    = 1'd1;
                                

                        end
                end

        end

        UNCACHEABLE_PREPARE:
        begin
                o_hold          = 1'd1;
                state_nxt       = UNCACHEABLE;
                o_wb_adr_nxt    = i_phy_addr;
                o_wb_dat_nxt    = i_din;
                o_wb_wen_nxt    = i_wr;
                o_wb_sel_nxt    = i_ben;
                o_wb_cti_nxt    = CTI_EOB;
        end

        UNCACHEABLE:
        // Uncacheable reads and writes definitely go through this.
        begin
                o_hold = 1'd1;

                if ( i_wb_ack | i_wb_err )
                begin
                        // ARM925T: complete in UNC_DONE (registered response).
                        state_nxt       = UNC_DONE;

                        kill_bus_payload();
                end
        end

        UNC_DONE: // ARM925T
        begin
                o_hold          = 1'd0;
                state_nxt       = IDLE;
                o_err           = unc_err_ff;
                o_fsr[3:0]      = TERMINAL_EXCEPTION;
        end

        CLEAN_SINGLE: // Clean single cache line (unreachable when cache_dirty == 0)
        begin
                if ( cache_dirty )
                begin
                        o_err2 = i_rd || i_wr ? 1'd1 : 1'd0;
                        adr_ctr_nxt = take ? adr_ctr_inc : adr_ctr_ff;

                        if ( take ? beat_inc_ok : beat_cur_ok )
                        begin
                                o_wb_wen_nxt = 1'd1;
                                o_wb_dat_nxt = take ? clean_single_d(cache_line, adr_ctr_inc) : clean_single_d(cache_line, adr_ctr_ff);
                                o_wb_adr_nxt = take ? wb_adr_inc : wb_adr_cur;
                                o_wb_cti_nxt = take ? cti_inc : cti_cur;
                                o_wb_sel_nxt = 4'b1111;
                        end
                        else
                        begin
                                kill_bus_payload();
                                state_nxt = IDLE;

                                o_cache_tag_wr_en                      = 1'd1;
                                o_cache_tag[`ARM925T_CACHE_TAG__TAG]   = cache_tag[`ARM925T_CACHE_TAG__TAG];
                                o_cache_tag_dirty                      = 1'd0;
                                o_cache_tag[`ARM925T_CACHE_TAG__PA]    = cache_tag[`ARM925T_CACHE_TAG__PA];
                        end
                end
                else
                begin
                        kill_bus_payload();
                        state_nxt = IDLE;
                end
        end

        FETCH_SINGLE: // ARM925T: fill in the background, restart into the FIFO.
        begin
                adr_ctr_nxt = take ? adr_ctr_inc : adr_ctr_ff;
                if (take)
                begin
                        // Index by the registered bus address, not beat
                        // ordinal: the first beat may be any word in the line.
                        buf_nxt[o_wb_adr_ff[$clog2(CACHE_LINE)-1:2]] = i_wb_dat;
                        fill_valid_nxt[o_wb_adr_ff[$clog2(CACHE_LINE)-1:2]] = 1'd1;
                        fill_fault_nxt = fill_fault_ff | i_wb_err;
                end

                if (wr)
                begin
                        tmp = address[$clog2(CACHE_LINE/4)+1:2];
                        buf_nxt[tmp][7:0]   = ben[0] ? din[7:0]   : buf_nxt[tmp][7:0];
                        buf_nxt[tmp][15:8]  = ben[1] ? din[15:8]  : buf_nxt[tmp][15:8];
                        buf_nxt[tmp][23:16] = ben[2] ? din[23:16] : buf_nxt[tmp][23:16];
                        buf_nxt[tmp][31:24] = ben[3] ? din[31:24] : buf_nxt[tmp][31:24];
                end

                if (take ? beat_inc_ok : beat_cur_ok)
                begin
                        o_wb_wen_nxt = 1'b0;
                        o_wb_sel_nxt = 4'b1111;
                        o_wb_adr_nxt = take ? fetch_adr_inc : fetch_adr_cur;
                        o_wb_cti_nxt = take ? cti_inc : cti_cur;
                        o_wb_dat_nxt = 32'b0;
                end
                else
                begin
                        kill_bus_payload();
                        state_nxt = FILL_COMPLETE;
                end
        end

        FILL_COMPLETE:
        begin
                // Balanced 2-LUT XNOR line comparison cuts 1 LUT off address -> retry_pred -> u_predict.
                o_err = fill_fault_ff && (i_rd || i_wr) && fc_eq_lo && fc_eq_hi;
                o_err2 = !o_err && (i_rd || i_wr) &&
                         !(fill_ready_ff && !fill_fault_ff && i_rd && !i_wr && !wr &&
                           !i_busy && !i_fault && i_cache_en && i_cacheable &&
                           !i_cache_inv && !i_cache_clean);
                o_fsr[3:0] = TERMINAL_EXCEPTION;
                o_far = address;

                // RAM writes require !i_stall. A full FIFO may defer the
                // installation, but done releases its provisional head so
                // it can drain. Answer a ready word directly, otherwise replay
                // only the unanswered current lookup. The RAM collision bypass
                // forwards this write to the already-pipelined lookups.
                if (i_cache_inv || i_cache_clean)
                begin
                        // A CP15 fence can hold decode with the FIFO full.
                        // Do not wait for that FIFO to drain before servicing
                        // the fence. This clean I-side line may be discarded;
                        // an invalidate would discard it immediately anyway.
                        state_nxt = IDLE;
                end
                else if (!i_stall)
                begin
                        if (!fill_fault_ff)
                        begin
                                for (int i=0; i<CACHE_LINE/4; i++)
                                        o_cache_line[32*i +: 32] = buf_ff[i];
                                o_cache_line_ben = {CACHE_LINE{1'd1}};
                                o_cache_tag_wr_en = 1'd1;
                                o_cache_tag[`ARM925T_CACHE_TAG__TAG] = address[`ARM925T_VA__CACHE_TAG];
                                o_cache_tag[`ARM925T_CACHE_TAG__PA] = phy_addr[31:$clog2(CACHE_LINE)];
                                o_cache_tag_dirty = wr;
                        end
                        state_nxt = IDLE;
                end
        end

        INVALIDATE: // Invalidate the cache - Almost Single Cycle
        begin
                cache_inv_req_nxt = 1'd1;
                cache_clean_req_nxt = 1'd0;

                if ( i_cache_inv_done )
                begin
                        cache_inv_req_nxt    = 1'd0;
                        state_nxt            = IDLE;
                        o_cache_inv_done     = 1'd1;
                end
        end

        CLEAN:  // Force cache to clean itself
        begin
                cache_clean_req_nxt = 1'd1;
                cache_inv_req_nxt   = 1'd0;

                if ( i_cache_clean_done )
                begin
                        cache_clean_req_nxt  = 1'd0;
                        state_nxt            = IDLE;
                        o_cache_clean_done   = 1'd1;
                end
        end

        // ------------------------------
        // Default Section
        // ------------------------------

        default:
        begin
                // Assigning X is OK to do and will result
                // in better synthesis.

                tmp                     = 'x;
                state_nxt               = 'x;
                adr_ctr_nxt             = 'x;
                o_wb_adr_nxt            = 'x;
                o_wb_dat_nxt            = 'x;
                o_wb_cti_nxt            = 'x;
                o_wb_wen_nxt            = 'x;
                o_wb_sel_nxt            = 'x;
                cache_clean_req_nxt     = 'x;
                cache_inv_req_nxt       = 'x;
                o_fsr                   = 'x;
                o_far                   = 'x;
                o_cache_tag             = 'x;
                o_cache_inv_done        = 'x;
                o_cache_clean_done      = 'x;
                o_cache_tag_dirty       = 'x;
                o_cache_tag_wr_en       = 'x;
                o_cache_line            = 'x;
                o_cache_line_ben        = 'x;
                o_hold                  = 'x;
                o_err                   = 'x;
                o_err2                  = 'x;
                o_address               = 'x;
                o_cache_way             = 'x;

                for(int i=0;i<CACHE_LINE/4;i++)
                begin
                        buf_nxt[i] = 'x;
                end

                rhit                     = 'x;
                whit                     = 'x;
        end
        endcase

        // ARM925T: a clear (cache off, invalidate, clean, or i_pf_inv's
        // pulse) drops the buffer in any state; one in flight is dropped
        // when its burst ends.
end:blk1

// ----------------------------------------------------------------------------
// Tasks and functions.
// ----------------------------------------------------------------------------

function automatic [31:0] adapt_cache_data (
        input [$clog2(CACHE_LINE) - 3:0] shift,
        input [CACHE_LINE*8-1:0]         data
);
        localparam [31:0] W = $clog2(CACHE_LINE) + 3;

        /* verilator lint_off UNUSEDSIGNAL */
        logic [LINE_PAD-1:0] dummy;
        /* verilator lint_on UNUSEDSIGNAL */

        logic [W-1:0] shamt;

        shamt                     = {shift, 5'd0};
        {dummy, adapt_cache_data} =  data >> shamt;

endfunction : adapt_cache_data

function automatic [CACHE_LINE-1:0] ben_comp (
        input [$clog2(CACHE_LINE) - 3:0] shift,
        input [3:0]                      bv
);
localparam [31:0] W = $clog2(CACHE_LINE);
        logic [W-1:0] shamt;

        shamt    = {shift, 2'd0};
        ben_comp = {{(CACHE_LINE - 32'd4){1'd0}}, bv} << shamt;

endfunction : ben_comp

function automatic [31:0] clean_single_d (
        input [CACHE_LINE*8-1:0]        cl,
        input [$clog2(CACHE_LINE/4):0]  sh
);
logic [$clog2(CACHE_LINE/4) + 5:0] shamt;

/* verilator lint_off UNUSEDSIGNAL */
logic [CACHE_LINE*8-32-1:0] dummy;
/* verilator lint_on UNUSEDSIGNAL */

        shamt                   = {sh, 5'd0};
        {dummy, clean_single_d} = cl >> shamt; // Select specific 32-bit.

endfunction : clean_single_d

endmodule : arm925t_icache_fsm

// ----------------------------------------------------------------------------
// END OF FILE
// ----------------------------------------------------------------------------
