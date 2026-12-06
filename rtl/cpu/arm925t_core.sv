// SPDX-License-Identifier: GPL-3.0-or-later
// The ARM925T's integer pipeline and its integration. Banked retirement and
// CP15 reuse ZAP by Revanth Kamaraj (rtl/cpu/NOTICE). See docs/CPU.md (The
// pipeline) for the stages.
// The names below label parts of this file; comments here and in the
// project's log (docs/PROGRESS-LOG.md) use them. The stages have their own
// (arm925t_fetch, arm925t_predict, arm925t_decode, arm925t_execute).
// REG_DONE: an access the D-cache acknowledges for certain from registered
// predicates (i_data_ack_fast: a cacheable IDLE access, hit or miss, a hit
// under a miss, or an uncached access's UNC_DONE) completes W in its clock;
// any other acknowledge (an MMU or alignment fault, the TLB busy retry) is
// registered and completes W one clock later, with the request withdrawn
// from the cache in that clock.
// REQ_FF: the cache request (the request, less W's flush and a fill's end)
// is one register, loaded from their next values.
// RETURN_READY_FF: the return owner's lock comes from the cache's
// registered lookup of lock_nxt (arm925t_dcache_fsm o_lock_return).
// TRUST_FF: the trust (the cache FSM's i_data_short_trust) and W's hit
// candidate are registers of their own.
// LOAD_CLASS: M, W and the skid record carry their load-ownership and
// speculation classes as record bits (ld, sp), set where a record is formed
// or changed, instead of decoding them from kind, last and dest every clock.
// W_CLASS: W's static completion terms (exception, coprocessor, SWP, block
// writeback) are registers loaded from M's record when W takes it.
// REDIRECT_EQ: W's redirect compares each load-word source with the
// predicted target in parallel and selects the result.
// EARLY_NOHIT: A's early locks are released on the clock A finishes only if
// it finishes without W's short hit, otherwise a clock later: a clock lost
// only when a load's A consumer and an early (S-needed) user of that
// consumer meet at exactly that spacing.
module arm925t_core #(
        parameter logic [31:0] DATA_CACHE_SIZE = 8192,
        parameter logic [31:0] CODE_CACHE_SIZE = 16384,
        parameter logic [31:0] DATA_CACHE_LINE = 16,
        parameter logic [31:0] DATA_CACHE_WAYS = 2,     // ARM925T
        parameter logic [31:0] CODE_CACHE_LINE = 16,

        // Reset vector. Safe to not override.
        parameter logic [31:0] RESET_VECTOR     = 32'd0,

        // Initial CPSR. Safe to not override.
        parameter logic [31:0] CPSR_INIT        = {24'd0, 1'd1,1'd1,1'd0,5'b10011},

        // Number of branch predictor entries.
        parameter logic [31:0] BP_ENTRIES       = 32'd512,

        // Depth of FIFO.
        parameter logic [31:0] FIFO_DEPTH       = 32'd16,

        // RAS depth.
        parameter logic [31:0] RAS_DEPTH        = 32'd4,

        // CPSR mode.
        parameter logic [31:0] CPSR_MODE        = 32'd4,

        // ARM925T options (see arm925t_top).
        parameter logic [31:0] CP15_ID          = 32'h54029252,
        parameter logic [31:0] CP15_CTYPE       = 32'h05109149
)
(

// ------------------------------------------------
// Trace port
// ------------------------------------------------

// ------------------------------------------------
// Clock and reset. Reset is synchronous.
// ------------------------------------------------

input logic                              i_clk,
input logic                              i_reset,

// -------------------------------------------------
// Wishbone memory access for data.
// -------------------------------------------------

output logic                             o_data_wb_we,
output logic                             o_data_wb_cyc,
output logic                             o_data_wb_stb,
output logic[31:0]                       o_data_wb_adr,
input logic                              i_data_wb_ack,
input logic                              i_data_wb_err,
input logic  [31:0]                      i_data_wb_dat,
input logic [31:0] i_data_short_data,
input logic i_data_short_hit,
input logic i_data_ack_fast,      // arm925t_dcache_fsm o_ack_fast (REG_DONE)
input logic i_data_err_fast,      // arm925t_dcache_fsm o_err_fast: UNC_DONE's bus error
input logic i_data_short_trust,   // i_data_short_live && !fill_end_raw, registered in the cache FSM
output logic [31:0]                      o_data_wb_dat,
output logic  [3:0]                      o_data_wb_sel,

// Next state stuff for Wishbone data.
output logic [31:0]                      o_data_wb_adr_nxt,

// Check.
output logic [31:0]                      o_data_wb_adr_check,
output logic                             o_data_wb_we_check,
output logic                             o_data_wb_re_check,

// Force user view.
output logic                             o_data_wb_swp,
output logic                             o_mem_translate,

// ARM925T: the access on o_data_wb_* breaks the alignment rule (control bit
// A) and its full virtual address, for the FAR.
output logic                             o_data_wb_align_fault,
output logic [31:0]                      o_data_wb_va,
// ARM925T: how a load on o_data_wb_* turns the word into the register
// value (address bits 1:0, signed byte, unsigned byte, signed halfword,
// unsigned halfword), for loads the D-cache completes in the background.
output logic [5:0]                       o_data_wb_ldfmt,
output logic [5:0]                       o_data_wb_ldfmt_check,

// ARM925T: single-line D-cache operation (arm925t_cp15).
output logic                             o_dcache_line_req,
output logic [1:0]                       o_dcache_line_op,
output logic                             o_dcache_line_va,
output logic [31:0]                      o_dcache_line_addr,
output logic                             o_dcache_line_way,   // ARM925T
output logic                             o_dcache_line_all,   // ARM925T, LINE_ALL
input  logic                             i_dcache_line_done,
input  logic                             i_dcache_writeback_busy,

// --------------------------------------------------
// Interrupts. Active high.
// --------------------------------------------------

input logic                              i_fiq,                  // FIQ signal.
input logic                              i_irq,                  // IRQ signal.
input logic                              i_account,              // ACCOUNT: the ARM9's cycle counts (arm925t_execute)

// ---------------------------------------------------
// Wishbone instruction access ports.
// ---------------------------------------------------

output logic     [31:0]                  o_instr_wb_adr, // Code address.
output logic                             o_instr_wb_cyc, // Qualified fetch request.
output logic                             o_instr_wb_stb, // Qualified fetch request.
output logic                             o_instr_wb_we,  // Always 0.
input logic [31:0]                       i_instr_wb_dat, // A 32-bit ZAP instruction.
input logic [31:0]                       i_instr_data_early,
input logic                              i_instr_hit,
input logic                              i_instr_wb_ack, // Instruction available.
input logic                              i_instr_wb_err, // Instruction abort fault.
output logic [3:0]                       o_instr_wb_sel, // wishbone byte select.

// Instruction wishbone nxt ports.
output logic     [31:0]                  o_instr_wb_adr_nxt,

// Check address.
output logic    [31:0]                   o_instr_wb_adr_check,

// Determines user or supervisory mode. Cache must use this for VM.
output logic      [CPSR_MODE:0]           o_cpsr,

// ARM925T: the mode of the data access being checked (with o_mem_translate)
output logic      [CPSR_MODE:0]           o_mem_cpsr,

// -----------------------------------------------------
// For MMU/cache connectivity.
// -----------------------------------------------------

output logic                             o_code_stall,
output logic                             o_data_stall,
input logic                              i_data_fill_busy,
input logic                              i_data_post_full,       // ACCOUNT: the write buffer takes no store
input logic                              i_data_fill_busy_nxt,   // REQ_FF
// The D-cache kept the waiting request's lookups through the end of the
// fill: in the clock the fill has ended (i_data_fill_kept; its next value
// for the request register) the response is that request's and current.
input logic                              i_data_fill_keep_nxt,
input logic                              i_data_fill_kept,
input logic      [31:0]                  i_fsr,
input logic      [31:0]                  i_far,
output logic      [31:0]                 o_dac,
output logic      [31:0]                 o_baddr,
output logic                             o_mmu_en,
output logic                             o_mmu_en_d,   // the same, for the data side (arm925t_cp15)
output logic      [1:0]                  o_sr,
output logic      [7:0]                  o_pid,
output logic                             o_dcache_inv,
output logic                             o_icache_inv,
output logic                             o_dcache_clean,
output logic                             o_icache_clean,
output logic                             o_dtlb_inv,
output logic                             o_itlb_inv,
output logic                             o_writebuffer_en,
output logic                             o_dcache_en,
output logic                             o_icache_en,
input   logic                            i_dcache_inv_done,
input   logic                            i_icache_inv_done,
input   logic                            i_dcache_clean_done,
input   logic                            i_icache_clean_done,
input   logic                            i_icache_err2,
input logic i_icache_fill_pending, i_icache_fill_done, i_icache_fill_fault,
input   logic                            i_dcache_err2,

// -----------------------------------------------------
// Background load.
// -----------------------------------------------------

input   logic [63:0]                     i_dc_reg_idx, // Register to load to.
input   logic [31:0]                     i_dc_reg_dat, // Register data.
input   logic [63:0]                     i_dc_lock,    // Register that is locked.
input   logic                            i_dc_lock_any, i_dc_lock_owner,
input   logic                            i_dc_lock_return,       // RETURN_READY_FF
output logic [5:0] o_dc_lock_owner_hold, o_dc_lock_owner_advance,
output logic o_dc_lock_owner_move,
output  logic [63:0]                     o_dc_reg_idx, // Register index.
output  logic [5:0]                      o_dc_reg_idx_bin, // Binary index.

// -----------------------------------------------------
// ARM925T: debug trace taps, the writeback stage's inputs
// (rtl/mister/dbg_trace.sv watches them as sim/harness/coreboot_main.cpp does).
// -----------------------------------------------------

output  logic                            o_dbg_wb_valid,
output  logic                            o_dbg_wfi,       // ARM925T: in wait for interrupt
output  logic                            o_dbg_wb_dvalid,
output  logic                            o_dbg_wb_uop_last,
output  logic [1:0]                      o_dbg_wb_dabt,
output  logic                            o_dbg_wb_pabt,
output  logic                            o_dbg_wb_und,
output  logic                            o_dbg_wb_swi,
output  logic                            o_dbg_wb_irq,
output  logic                            o_dbg_wb_fiq,
output  logic [31:0]                     o_dbg_wb_pc,
output  logic [31:0]                     o_dbg_wb_cpsr,
output  logic [31:0]                     o_dbg_wb_cpsr_nxt,
// ARM925T: where the clocks go (rtl/mister/dbg_counters.sv): the data
// side's bus wait, the fetch's, no instruction out of the fetch FIFO, the
// issue, shifter and decode stalls, the ALU's flush (a branch the predictor
// got wrong) and the writeback's (an exception, a CP15 fence).
output  logic [7:0]                      o_dbg_stall,
output logic [1:0] o_dbg_fetch,
// FILL_GATE: the I-cache may start a line fill; a lookup it leaves
// unanswered now is a miss
output logic o_instr_fill_ok,
input logic i_icache_gate,
output logic o_instr_walk_ok     // WALK_GATE

);

    logic d_ready;
    logic d_valid;
    logic [31:0] d_pc;
    logic [31:0] d_instruction;
    logic [31:0] d_pc_base;
    logic [31:0] d_next_pc;
    logic [15:0] d_raw;
    logic [4:0] d_mode;
    logic d_thumb;
    logic d_fault;
    logic d_force_align;
    logic d_reg_shift;
    logic [18:0] d_shift_pre;
    logic [3:0] d_kind;
    logic [3:0] d_condition;
    logic [3:0][5:0] d_tag;
    logic [3:0] d_used,d_early;
    logic d_self_dep;
    logic d_waw,a_waw,a_may_flag;
    logic d_link_call,a_link_call;   // LINK_CALL (arm925t_decode)
    logic d_late_shift;              // LATE_SHIFT (arm925t_decode)
    logic [1:0] d_use_load;
    // ACCOUNT (arm925t_execute): the clocks the phone's CPU would wait for
    // memory as this one does: W's request unanswered (a miss, a walk, an
    // uncached access, a store the full write buffer cannot take), a line
    // being filled, the fetch waiting for its cache. Not every clock W is
    // held: the reloads behind a hold and a wait for anything else are the
    // pipeline's own time, but for the reload that brings a store to W while
    // the write buffer is full: that store waits for the buffer on the
    // phone too, from the store before it on. A register: the count is a
    // clock late, not short.
    (* dont_retime *) logic mem_wait;
    logic reload_store;
    // FILL_GATE. This pipeline fetches up to a dozen instructions ahead of
    // execute, the ARM9 two. A fetch that missed started its line fill at
    // once, also when an instruction ahead of it then jumped away: a jump
    // the predictor had not seen cost a fill of the line behind it (16
    // clocks at the phone's pace, and a line of the cache) before its
    // target could be fetched. The phone fills that line only when the
    // jump is one of the last two words of its line (QDProbe's two sleds:
    // 40.6 clocks a stub against 20.6; this CPU 42.5 for both on the
    // board, 2026-12-04). With the ARM9's cycle counts a fill starts when
    // the missing word is what the ARM9 would be fetching: no more than
    // two instructions between the fetch and the end of A. Until then the
    // I-cache leaves the lookup unanswered, and a redirect takes it away.
    // The wait is the pipeline's own time (the instructions ahead are
    // executing), not memory's. After 255 clocks the fill starts anyway.
    logic [3:0] f_ahead;
    logic [7:0] gate_wait;
    wire few_ahead=({1'b0,f_ahead}+{4'd0,a_a_valid})<=5'd2;
    assign o_instr_fill_ok=!i_account||few_ahead||gate_wait==8'hFF;
    wire fill_gated=i_icache_gate&&!o_instr_fill_ok;
    always_ff @(posedge i_clk)
        if(i_reset||o_instr_fill_ok||!o_dbg_fetch[1])gate_wait<=0;
        else gate_wait<=gate_wait+1'b1;
    always_ff @(posedge i_clk)
        mem_wait<=!i_reset&&((request&&!request_done)||i_data_fill_busy||(o_dbg_fetch[1]&&!fill_gated)||
            (i_data_post_full&&reload_store));
    logic [3:0][1:0][1:0] d_forward_match;
    logic [3:0][4:0] d_forward_grant;
    logic [1:0][1:0] forward_write;
    logic [31:0] a_btb_pc;
    logic a_btb_thumb,a_record_pred_hit,a_record_thumb;
    logic [2:0] a_record_pointer;
    logic [3:0] a_record_count;
    logic [1:0] a_record_pred_state;
    logic [3:0][31:0] d_value;
    logic [1:0][5:0] d_dest;
    logic d_first;
    logic d_last;
    logic [4:0] d_reg_count;
    logic signed [7:0] d_offset;
    logic signed [7:0] d_writeback_offset;
    logic [3:0] d_transfer_reg;
    logic [31:0] d_branch_target;
    logic d_direct;
    logic d_match_taken;
    logic d_match_fallthrough;
    logic d_predicted;
    logic d_pred_hit;
    logic [31:0] d_pred_target;
    logic [1:0] d_pred_state;
    logic [1:0] d_pred_kind;
    logic [2:0] d_ras_pointer;
    logic [3:0] d_ras_count;
    logic d_hazard;
    logic a_execute_ready,a_execute_ready_payload;
    logic [1:0] d_writes;   // WRITES_PRE
    logic [3:0][1:0] d_tag_class;   // TAG_PRE
    logic a_valid;
    logic [31:0] a_pc;
    logic [31:0] a_instruction;
    logic [31:0] a_cpsr;
    logic [31:0] a_cpsr_next;
    logic [3:0] a_kind;
    logic a_thumb;
    logic a_fault;
    logic a_first;
    logic a_last;
    logic a_condition_pass;
    logic [1:0][5:0] a_dest;
    logic [1:0][31:0] a_result;
    logic [1:0] a_write;
    logic a_write_flags;
    logic a_pc_write,a_pc_resolved;
    logic a_memory;
    logic a_store;
    logic [31:0] a_data_address;
    logic a_a_can_finish_nohit;   // EARLY_NOHIT
    logic [31:0] a_store_data;
    logic [3:0] a_flags;
    logic a_redirect;
    logic a_redirect_thumb;
    logic [31:0] a_redirect_target;
    logic [31:0] a_redirect_link;
    logic [2:0] a_redirect_pointer;
    logic [3:0] a_redirect_count;
    logic [1:0] a_redirect_action;
    logic a_btb_update;
    logic a_btb_taken;
    logic a_btb_hit;
    logic [31:0] a_btb_target;
    logic [1:0] a_btb_state;
    logic [1:0] a_btb_kind;
    logic a_a_valid;
    logic a_a_can_finish;
    logic [1:0] a_s_write;
    logic [1:0][5:0] a_a_dest;
    logic [1:0] a_a_write;
    logic a_shift_wait;
    logic a_multiply_wait;
    logic a_a_load,a_predicted;
    logic [31:0] a_psr_source,a_saved_psr,a_original_base,a_next_pc,a_prediction_target;
    logic [5:0] a_spsr_tag;
    localparam logic [3:0] DP=0,MRS=1,MSR=2,BR=3,BX=4,MEM=5,BLOCK=6,
        CP=7,UND=8,SWI=9,PREFIX=10,SUFFIX=11,SWP=12,MUL=13,MULL=14;
    typedef struct packed {
        logic valid,pass,thumb,fault,first,last,memory,store,pc_write,pc_resolved,predicted;
        logic irq,fiq,align_fault,user_access,load_writer;
        logic waw;     // WAW_PASS: passed D2 behind an unresolved load of its destination
        logic link_call;   // LINK_CALL: behind "mov lr, pc": a write of the PC is a call
        logic [31:0] pc,ins,flags,next_flags,address,fcse_address,store_data,original_base;
        logic [31:0] psr_source,saved_psr,next_pc,pred_target,resolved_target;
        logic resolved_thumb;
        logic [5:0] spsr_tag;
        logic [1:0][5:0] dest;
        logic [1:0][31:0] result;
        logic [1:0] writes;
        logic [5:0] format;
        logic [3:0] sel;
        logic [2:0] ras_pointer;
        logic [3:0] ras_count;
        logic [3:0] kind;
        logic pred_hit;
        logic [1:0] pred_state;
        logic ld,sp;   // LOAD_CLASS: ld_of and sp_of of the record's own fields
    } record_t;
    // LOAD_CLASS: a record owns a load result (ld) / is a speculative load
    // (sp), the terms load_valid and load_speculate use.
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic ld_of(input record_t r);
        ld_of=(r.memory&&!r.store)||r.load_writer;
    endfunction
    function automatic logic sp_of(input record_t r);
        sp_of=(r.kind==MEM||(r.kind==BLOCK&&r.last))&&r.dest[0]!=15;
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    // W_CLASS: W's static completion terms.
    typedef struct packed {logic exc,cp,keep,swp,blkwb,pc_load,mem_immediate;} w_cls_t;
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic w_cls_t w_cls_of(input record_t r);
        w_cls_of.exc=r.fault||r.irq||r.fiq||(r.pass&&(r.kind==SWI||r.kind==UND));
        w_cls_of.cp=r.pass&&r.kind==CP;
        // CP_KEEP: a CP15 write that acts on the data side alone (at
        // w_serial): c7 with CRm 6, 10 or 14 and opcode 2 of 0 to 2 (the
        // D-cache or a line of it invalidated, cleaned, or both), c7,c10,4
        // (the write buffer drained), c8,c6,0 and 1 (the D-TLB).
        w_cls_of.keep=r.kind==CP&&!r.ins[20]&&(
            (r.ins[19:16]==4'd7&&((r.ins[7:5]<3'd3&&r.ins[1:0]==2'b10&&r.ins[3:2]!=2'b00)||
                                  {r.ins[7:5],r.ins[3:0]}==7'b100_1010))||
            (r.ins[19:16]==4'd8&&r.ins[7:6]==2'b00&&r.ins[3:0]==4'b0110));
        w_cls_of.swp=r.kind==SWP;
        w_cls_of.blkwb=r.kind==BLOCK&&r.ins[21];
        // Decode PC-load retirement before W's completion fanout. These
        // predicates belong to the same owner as the other W classes.
        w_cls_of.pc_load=r.memory&&!r.store&&r.dest[0]==15&&r.kind!=SWP;
        w_cls_of.mem_immediate=r.store||(r.kind!=SWP&&r.dest[0]!=15);
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    (* dont_retime *) w_cls_t w_cls;
    w_cls_t w_cls_next;
    wire w_cp=w_cls.cp;
    wire w_swp=w_cls.swp;
    wire w_blkwb=w_cls.blkwb;
    wire w_pc_load=w_cls.pc_load;
    wire w_mem_immediate=w_cls.mem_immediate;
    typedef enum logic [3:0] {RUN,HOLD,RELOAD0,RELOAD1,RETRY0,RETRY1,
        LOAD_RETURN,SWAP0,SWAP1,RESTORE,ABORT} memory_state_t;
    (* dont_retime *) record_t m,w,skid;
    record_t input_record;
    /* verilator lint_off UNUSEDSIGNAL */
    /* verilator lint_on UNUSEDSIGNAL */
    record_t m_next,w_next,skid_next,next_check_record;
    memory_state_t memory_state_next;
    typedef struct packed {
        logic [31:0] address;
        logic [4:0] mode;
        logic user_access;
        logic [5:0] format;
        logic rd,wr;
    } check_t;
    (* dont_retime *) check_t check_ff;
    (* dont_retime, maxfan = 32 *) logic request_live;   // REQ_FF
    (* dont_retime *) logic late_done,late_err,late_err2;  // REG_DONE
    (* dont_retime *) logic [31:0] late_dat;
    logic resp_err,resp_err2;
    logic [31:0] resp_dat;
    logic next_check_enable;

    (* dont_retime *) memory_state_t memory_state;
    (* dont_retime *) logic [31:0] saved_load;
    (* dont_retime *) logic [63:0] w_load_select;
    (* dont_retime *) logic w_waited;
    // TRUST_FF: w.memory&&!w_waited in a register of its own, loaded from
    // the next state of both; it starts W's short-hit terms without
    // w.memory's fanout. Equal to that term on every clock.
    (* dont_retime *) logic w_hit_candidate;
    wire w_locked=i_dc_lock_owner;
    // The query owner follows the exact W capture schedule. The cache
    // samples this owner against lock_nxt, including a simultaneous clear
    // and new miss installation. No stale lock_ff summary is acceptable.
    assign o_dc_lock_owner_hold=w.dest[0];
    assign o_dc_lock_owner_advance=m.dest[0];
    assign o_dc_lock_owner_move=(memory_state==RUN&&done)||memory_state==RELOAD1||quick_reload;
    wire w_return=|(i_dc_reg_idx&w_load_select);
    wire scalar_replay=1'b0; // Retain consumers; scalar completion never flushes independent work.
    (* dont_retime *) logic [31:0] return_data;
    logic return_next_valid,return_ready;
    logic [3:0] d_return_match;
    logic [1:0][31:0] operand_return_data;
    logic [1:0] forward_load;
    // Normal completion is qualified against the lock installed on its
    // accepting edge. A miss ACK installs a lock, not a usable data word.
    assign return_next_valid=wb_complete&&w.memory&&w.load_writer&&!wb_exception;
    // The accepting edge can install a miss lock. Test the registered
    // return owner after that edge; never qualify it with the old lock.
    // Only this one ready bit fans out to the eight registered matches.
    assign return_ready=!i_dc_lock_return;
    assign operand_return_data={i_dc_reg_dat,return_data};
    always_ff @(posedge i_clk) begin
        return_data<=load_data;
    end
    (* dont_retime *) logic swap_write,cp_seen,cp_finished;
    (* dont_retime *) logic [3:0] cp_flags;
    (* dont_retime, maxfan = 32 *) logic wb_flush;
    (* dont_retime *) logic wb_thumb;
    // maxfan: the clear reaches the predictor's 256-entry valid bitmap.
    (* dont_retime, maxfan = 32 *) logic predictor_clear;
    (* dont_retime *) logic [31:0] wb_target,wb_repair_link;
    (* dont_retime *) logic [2:0] wb_repair_pointer;
    (* dont_retime *) logic [3:0] wb_repair_count;
    (* dont_retime *) logic [1:0] wb_repair_action;
    (* dont_retime *) logic w_train,w_train_thumb,w_train_hit;
    (* dont_retime *) logic [31:0] w_train_pc,w_train_target;
    (* dont_retime *) logic [1:0] w_train_state,w_train_kind;
    logic train,train_thumb,train_taken,train_hit;
    logic [31:0] train_pc,train_target;
    logic [1:0] train_state,train_kind;
    logic [31:0] f_address_nxt,f_address_check,f_address;
    logic [31:0] cpsr,cpsr_next,wb_flags,wb_data0,wb_data1,return_target,psr_mask;
    logic [5:0] wb_tag0,wb_tag1;
    logic wb_valid,wb_cfail,wb_pair,wb_last,wb_complete,wb_redirect;
    logic wb_dabt,wb_pabt,wb_irq,wb_fiq,wb_swi,wb_und,wb_exception;
    logic w_exception,w_serial,request,request_done,retry,defer_load,done;
    /* verilator lint_off UNUSEDSIGNAL */
    /* verilator lint_on UNUSEDSIGNAL */
    logic backend_ready,wb_restore,return_event,return_thumb,return_kind;
    logic fill_was_busy;
    // A fill's end leaves W's response from before the installation, and W
    // looks it up again (RETRY0), unless the cache kept the lookups of the
    // request that waited (i_data_fill_kept): that request is presented in
    // the same clock.
    // The short-hit trust keeps the plain end of the fill (fill_end_raw).
    wire fill_end_raw=fill_was_busy&&!i_data_fill_busy;
    wire fill_ended=fill_end_raw&&!i_data_fill_kept;
    always_ff @(posedge i_clk) fill_was_busy<=!i_reset&&i_data_fill_busy;
    logic [39:0] wc,locked;
    logic [3:0][5:0] rf_tag,early_tag;
    logic [3:0][31:0] rf_value;
    logic [3:0] early_valid;
    logic [5:0][5:0] load_tag;
    logic [5:0] load_valid,load_speculate;
    logic [5:0] next_load_tag;
    logic [1:0] next_load_valid;
    logic d_load_wait;
    logic [3:0] d_pending;
    logic [1:0][1:0][31:0] mw_value;
    logic [1:0][1:0][5:0] mw_tag;
    logic [1:0][1:0] mw_write;
    logic [31:0] copro_reg_wr_data,copro_reg_rd_data;
    logic [5:0] copro_reg_wr_index,copro_reg_rd_index;
    logic copro_done,copro_reg_en,align_en,hivecs,l4_enable;
    logic cp_request;
    logic a_serial_continue;
    (* dont_retime *) logic w_serial_continue;
    (* dont_retime *) logic w_keep_continue;   // CP_KEEP: decode is let go
    wire cp_read=w.kind==CP&&w.ins[20]&&w.ins[19:16]!=7;
    logic [31:0] load_data;
    wire [31:0] vector_base=hivecs?32'hffff0000:32'd0;
    function automatic [31:0] fcse(input logic [31:0] address);
        return address[31:25]==0?{o_pid[6:0],address[24:0]}:address;
    endfunction
    assign cpsr=o_dbg_wb_cpsr;
    assign backend_ready=memory_state==RUN&&!wb_flush;
    // No cache response belongs to either reserved younger record here.
    // Resume them directly; the two RAM-lookup reload clocks serve memory
    // records only. This decision updates registered capacity, never issue.
    wire quick_reload=memory_state==HOLD&&done&&
        !(m.valid&&m.memory)&&!(skid.valid&&skid.memory);
    assign early_tag={a_a_dest,d_dest};
    assign early_valid={a_a_write&{2{a_a_valid&&!a_a_can_finish_nohit}},a_s_write}&
        {early_tag[3]!=15,early_tag[2]!=15,early_tag[1]!=15,early_tag[0]!=15};
    // Pipeline load ownership and the cache's registered background lock are
    // separate. No cache ACK or producer readiness is searched in forwarding.
    assign load_tag={skid.dest[0],w.dest[0],m.dest[0],a_dest[0],a_a_dest[0],d_dest[0]};
    assign load_valid={skid.valid&&skid.ld,
        w.valid&&w.ld,m.valid&&m.ld,
        1'b0,a_a_load,
        d_valid&&!d_fault&&((d_kind==MEM||d_kind==BLOCK)?d_instruction[20]:d_kind==SWP||(d_kind==CP&&d_instruction[20]&&d_dest[0]!=15))};
    // Scalar consumers may enter S/A before the result is known; their
    // registered operand locks retain them until a hit or completion.
    // Only the final non-PC block word may use the scalar schedule. Earlier
    // words retain partial-LDM protection; an abort restores Rn and kills
    // younger records before any can retire. SWP/PC retain their interlock.
    assign load_speculate={skid.sp,w.sp,
        m.sp,1'b0,(a_kind==MEM||(a_kind==BLOCK&&a_last))&&a_dest[0]!=15,(d_kind==MEM||(d_kind==BLOCK&&d_last))&&d_dest[0]!=15};
    assign locked=i_dc_lock[39:0];
    assign mw_tag={w.dest,m.dest};
    assign mw_value[0]=m.result;
    // FREE_SELECT: a W load word is consumed only with W's hit (otherwise
    // its consumers wait), so it needs no hit gate of its own.
    assign mw_value[1]={w.result[1],w.load_writer?
        i_data_short_data:w.result[0]};
    // Producer masks travel with the registered records. Load ownership
    // produces a match even before data is ready; execute retains the
    // operand instead of selecting the unavailable word. An empty,
    // killed or condition-failed record has no writers; S never qualifies
    // the mask through the record's live valid/pass/fault cone.
    assign mw_write[0]=m.writes|{1'b0,m.load_writer};
    assign mw_write[1]=w.writes|{1'b0,w.load_writer};
    // Keep class roots visible to Quartus's fanout duplication. Identical
    // equations preserve retirement/reload timing; no delayed completion.
    (* keep, maxfan = 32 *) logic [2:0] complete_class;
    (* keep, maxfan = 32 *) wire done_forward=!w.valid||complete_class[2];
    wire quick_forward=memory_state==HOLD&&done_forward&&
        !(m.valid&&m.memory)&&!(skid.valid&&skid.memory);
    always_comb for(int consumer=0;consumer<3;consumer++)begin
        complete_class[consumer]=0;
        if(w.valid&&!wb_flush)begin
            if(memory_state==ABORT)complete_class[consumer]=1;
            else if(w_exception)complete_class[consumer]=!i_dc_lock_any;
            else if(w_cp)complete_class[consumer]=cp_finished;
            else if(memory_state==LOAD_RETURN)complete_class[consumer]=!w_locked&&!w_swp;
            else if(memory_state==RUN||memory_state==HOLD)
                complete_class[consumer]=!w.memory||(request_done&&!retry&&(resp_err||(w_mem_immediate&&!w_ordered)||fast_pc_hit));
        end
        // Restore Rn on an aborting block before the exception writes ABT LR.
        if(request_done&&resp_err&&w_blkwb)complete_class[consumer]=0;
    end
    logic [1:0][1:0][5:0] advance_tag;
    (* keep, maxfan = 32 *) wire forward_advance=(memory_state==RUN&&done_forward)||memory_state==RELOAD1||quick_forward;
    assign advance_tag={m.dest,(memory_state==RELOAD1||memory_state==HOLD)?skid.dest:input_record.dest};
    always_comb begin
        forward_write={mw_write[1],mw_write[0]};
        forward_load={w.load_writer,m.load_writer};
        if(memory_state==RUN&&done_forward)begin
            forward_write[0]=input_record.writes|{1'b0,input_record.load_writer};
            forward_load={m.load_writer,input_record.load_writer};
            forward_write[1]=m.writes|{1'b0,m.load_writer};
        end
        if(memory_state==RELOAD1||quick_forward)begin
            forward_write[0]=skid.writes|{1'b0,skid.load_writer};
            forward_load={m.load_writer,skid.load_writer};
            forward_write[1]=m.writes|{1'b0,m.load_writer};
        end
        if((memory_state==HOLD&&done_forward&&!quick_forward)||(memory_state==ABORT&&done_forward)||
            (memory_state==LOAD_RETURN&&!w_locked&&w.kind!=SWP&&done_forward))begin forward_write[1]=0;forward_load[1]=0;end
        next_load_tag=a_a_dest[0];
        next_load_valid={m.load_writer,a_a_load&&!a_a_can_finish};
        if(d_valid&&a_execute_ready)begin
            next_load_tag=d_dest[0];
            next_load_valid[0]=!d_fault&&((d_kind==MEM||d_kind==BLOCK)?d_instruction[20]:d_kind==SWP||(d_kind==CP&&d_instruction[20]&&d_dest[0]!=15));
        end
        if(memory_state==RUN&&done_forward)next_load_valid[1]=input_record.load_writer;
        if(memory_state==RELOAD1||quick_forward)next_load_valid[1]=skid.load_writer;
        if(a_redirect)next_load_valid[0]=0;
        if(wb_flush)begin forward_write=0;forward_load=0;next_load_valid=0;end
    end
    // LATE_HOLD_STATIC: forward_write with A's record not entering M.
    logic [1:0][1:0] forward_write_hold;
    always_comb begin
        forward_write_hold=forward_write;
        if(memory_state==RUN&&done_forward)forward_write_hold[0]=0;
        if(wb_flush)forward_write_hold=0;
    end
    assign wc=i_dc_reg_idx[39:0];
    // TRAIN_HOLD. The predictor takes one update a clock: execute's (a
    // branch that finished A) or retirement's (a return, a load of the
    // PC). Retirement's went first and execute's was dropped when both
    // came in one clock, and they do whenever a branch finishes A two
    // clocks behind a return: the branch that tests what a call returned
    // ("bl f; cmp r0, #0; bne ..."), with the pipeline running freely. Such
    // a branch was never learned and cost a redirect every time it was
    // taken. The one that does not go is held and goes in the next clock
    // that has no update with a claim before it. An update whose own
    // instruction redirects in this clock goes at once (the predictor
    // repairs the entry's history under that redirect); a held one never
    // redirected, and it does not go in a clock with a redirect.
    typedef struct packed {
        logic [31:0] pc,target;
        logic thumb,taken,hit;
        logic [1:0] state,kind;
    } train_t;
    (* dont_retime *) train_t train_held;
    (* dont_retime *) logic train_held_valid;
    train_t train_w,train_a,train_now;
    assign train_w='{pc:w_train_pc,target:w_train_target,thumb:w_train_thumb,taken:1'b1,
        hit:w_train_hit,state:w_train_state,kind:w_train_kind};
    assign train_a='{pc:a_btb_pc,target:a_btb_target,thumb:a_btb_thumb,taken:a_btb_taken,
        hit:a_btb_hit,state:a_btb_state,kind:a_btb_kind};
    wire train_a_first=a_btb_update&&a_redirect&&!(w_train&&wb_flush);
    wire train_sel_w=w_train&&!train_a_first;
    wire train_sel_held=!w_train&&!train_a_first&&train_held_valid&&!wb_flush&&!a_redirect;
    wire train_sel_a=train_a_first||(!w_train&&!train_sel_held&&a_btb_update);
    // What waits: retirement's behind execute's redirect; execute's behind
    // retirement's (not behind a flush from there: it is of the wrong
    // path) or behind the held one.
    wire train_wait_w=train_a_first&&w_train;
    wire train_wait_a=a_btb_update&&((train_sel_w&&!wb_flush)||train_sel_held);
    always_ff @(posedge i_clk) begin
        if(i_reset)train_held_valid<=0;
        else if(train_wait_w||train_wait_a)train_held_valid<=1;
        else if(train_sel_held)train_held_valid<=0;
        if(train_wait_w)train_held<=train_w;
        else if(train_wait_a)train_held<=train_a;
    end
    assign train_now=train_sel_w?train_w:train_sel_held?train_held:train_a;
    assign train=train_sel_w||train_sel_held||train_sel_a;
    assign train_pc=train_now.pc;
    assign train_target=train_now.target;
    assign train_thumb=train_now.thumb;
    assign train_taken=train_now.taken;
    assign train_hit=train_now.hit;
    assign train_state=train_now.state;
    assign train_kind=train_now.kind;

    // Format beside M's registered address, never after S forwarding/ALU.
    always_comb begin
        input_record='0;
        input_record.valid=a_valid&&backend_ready;
        input_record.pc=a_pc;input_record.ins=a_instruction;input_record.kind=a_kind;
        input_record.pass=a_condition_pass;input_record.thumb=a_thumb;input_record.fault=a_fault;
        input_record.first=a_first;input_record.last=a_last;input_record.pc_write=a_pc_write;
        input_record.pc_resolved=a_pc_resolved;
        input_record.waw=a_waw;
        input_record.link_call=a_link_call;
        input_record.flags=a_cpsr;input_record.next_flags=a_cpsr_next;
        input_record.dest=a_dest;input_record.result=a_result;
        input_record.writes=a_write&{2{input_record.valid}};
        input_record.load_writer=(a_memory&&!a_store||(a_kind==CP&&a_instruction[20]&&a_condition_pass))&&a_dest[0]!=15&&input_record.valid;
        // Scalar Rd == Rn writeback: the load (RF port B) wins over the
        // address update (port A). Expose only that architectural writer to
        // M/W forwarding, including a permission-qualified short hit.
        if(a_kind==MEM&&input_record.load_writer&&a_dest[0]==a_dest[1])input_record.writes[1]=0;
        input_record.memory=a_memory;input_record.store=a_store&&a_kind!=SWP;
        input_record.address=a_data_address;
        input_record.fcse_address=fcse(a_data_address);input_record.store_data=a_store_data;
        input_record.original_base=a_original_base;input_record.psr_source=a_psr_source;
        input_record.saved_psr=a_saved_psr;input_record.spsr_tag=a_spsr_tag;
        input_record.next_pc=a_next_pc;input_record.predicted=a_predicted;
        input_record.pred_target=a_prediction_target;
        input_record.resolved_target=a_redirect_target;input_record.resolved_thumb=a_record_thumb;
        input_record.ras_pointer=a_record_pointer;input_record.ras_count=a_record_count;
        input_record.pred_hit=a_record_pred_hit;input_record.pred_state=a_record_pred_state;
        input_record.irq=a_first&&i_irq&&!a_cpsr[7];
        input_record.fiq=a_first&&i_fiq&&!a_cpsr[6];
        input_record.sel=15;input_record.format={a_data_address[1:0],4'b0};
        input_record.align_fault=align_en&&|a_data_address[1:0];
        input_record.user_access=a_kind==MEM&&!a_instruction[24]&&a_instruction[21];
        if((a_kind==MEM&&a_instruction[27:26]==1&&a_instruction[22])||
           (a_kind==SWP&&a_instruction[22]))begin
            input_record.sel=4'b1<<a_data_address[1:0];
            input_record.store_data={4{a_store_data[7:0]}};
            input_record.format[2]=1;input_record.align_fault=0;
        end else if(a_kind==MEM&&a_instruction[27:26]==0)case(a_instruction[6:5])
            1:begin input_record.sel=a_data_address[1]?4'b1100:4'b0011;
                input_record.store_data={2{a_store_data[15:0]}};
                input_record.format[0]=1;input_record.align_fault=align_en&&a_data_address[0];end
            2:begin input_record.sel=4'b1<<a_data_address[1:0];
                input_record.format[3]=1;input_record.align_fault=0;end
            3:begin input_record.sel=a_data_address[1]?4'b1100:4'b0011;
                input_record.format[1]=1;input_record.align_fault=align_en&&a_data_address[0];end
            default:;
        endcase
        if(a_kind==BLOCK)input_record.format=0;
        input_record.ld=ld_of(input_record);input_record.sp=sp_of(input_record);
    end
    always_comb begin
        m_next=m;w_next=w;skid_next=skid;memory_state_next=memory_state;w_cls_next=w_cls;
            case(memory_state)
                RUN:if(done)begin m_next=input_record;w_next=m;w_cls_next=w_cls_of(m);end
                    else begin skid_next=input_record;memory_state_next=HOLD;end
                HOLD:if(done)begin
                    if(quick_reload)begin w_next=m;w_cls_next=w_cls_of(m);m_next=skid;skid_next.valid=0;skid_next.writes=0;skid_next.load_writer=0;memory_state_next=RUN;end
                    else begin w_next.valid=0;w_next.writes=0;w_next.load_writer=0;memory_state_next=RELOAD0;end
                end
                RELOAD0:memory_state_next=RELOAD1;
                RELOAD1:begin w_next=m;w_cls_next=w_cls_of(m);m_next=skid;skid_next.valid=0;skid_next.writes=0;memory_state_next=RUN;end
                RETRY0:memory_state_next=RETRY1;
                RETRY1:memory_state_next=HOLD;
                LOAD_RETURN:if(!w_locked)begin
                    if(w.kind==SWP)begin w_next.store=1;w_next.ld=w_next.load_writer;w_cls_next.mem_immediate=1;memory_state_next=SWAP0;end
                    else if(done)begin w_next.valid=0;w_next.writes=0;w_next.load_writer=0;memory_state_next=RELOAD0;end
                end
                SWAP0:memory_state_next=SWAP1;
                SWAP1:memory_state_next=HOLD;
                RESTORE:memory_state_next=ABORT;
                ABORT:if(done)begin w_next.valid=0;w_next.writes=0;w_next.load_writer=0;memory_state_next=RELOAD0;end
                default:memory_state_next=RUN;
            endcase
            // A request arriving immediately after installation has a response
            // captured before the new tag/data existed. Re-read that owner
            // before exposing it to IDLE; otherwise a false miss can evict
            // the freshly installed dirty store line.
            if(retry||(fill_ended&&!late_done&&w.valid&&w.memory&&
                (memory_state==RUN||memory_state==HOLD)))memory_state_next=RETRY0;
            if(defer_load)begin memory_state_next=LOAD_RETURN;end
            if(request_done&&resp_err&&w_blkwb)memory_state_next=RESTORE;
            if(wb_flush)begin
                m_next.valid=0;w_next.valid=0;skid_next.valid=0;
                m_next.writes=0;w_next.writes=0;skid_next.writes=0;
                m_next.load_writer=0;w_next.load_writer=0;skid_next.load_writer=0;memory_state_next=RUN;

            end
    end
    // Capture the complete translation owner beside the existing cache
    // lookup ownership transitions. FCSE was applied when A entered M.
    always_comb begin
        next_check_record=(memory_state_next==HOLD||memory_state_next==RETRY1||memory_state_next==SWAP1)?w_next:m_next;
        next_check_enable=memory_state_next==RUN||memory_state_next==HOLD||memory_state_next==RELOAD1||memory_state_next==RETRY1||memory_state_next==SWAP1;
    end
    always_ff @(posedge i_clk) begin
        if(i_reset)begin check_ff<='0;request_live<=0;end
        else begin
            check_ff.address<={next_check_record.fcse_address[31:2],2'b0};
            check_ff.mode<=next_check_record.flags[CPSR_MODE:0];
            check_ff.user_access<=next_check_record.user_access;
            check_ff.format<=next_check_record.format;
            check_ff.rd<=next_check_enable&&next_check_record.valid&&next_check_record.memory&&!next_check_record.store;
            check_ff.wr<=next_check_enable&&next_check_record.valid&&next_check_record.memory&&next_check_record.store;
            request_live<=(w_next.valid&&w_next.memory&&
                !(w_next.fault||w_next.irq||w_next.fiq||(w_next.pass&&(w_next.kind==SWI||w_next.kind==UND)))&&
                (memory_state_next==RUN||memory_state_next==HOLD))&&!wb_redirect&&
                !(i_data_fill_busy&&!i_data_fill_busy_nxt&&!i_data_fill_keep_nxt);
        end
    end
    wire [31:2] lookup_address=memory_state==RELOAD0?m.address[31:2]:
        memory_state==RELOAD1?skid.address[31:2]:
        (memory_state==HOLD||memory_state==RETRY0||memory_state==RETRY1||memory_state==SWAP0||memory_state==SWAP1)?w.address[31:2]:a_data_address[31:2];
    assign o_data_wb_adr_nxt={lookup_address[31:25]==0?o_pid[6:0]:lookup_address[31:25],lookup_address[24:2],2'b0};
    assign o_data_wb_adr_check=check_ff.address;
    assign o_data_wb_adr={w.fcse_address[31:2],2'b0};
    assign o_data_wb_re_check=check_ff.rd&&!wb_flush;
    assign o_data_wb_we_check=check_ff.wr&&!wb_flush;
    assign o_data_wb_ldfmt_check=check_ff.format;
    assign o_mem_cpsr=check_ff.mode;
    assign o_mem_translate=check_ff.user_access;
    assign o_data_wb_swp=w_swp;
    assign o_data_wb_cyc=request;assign o_data_wb_stb=request;assign o_data_wb_we=w.store;
    assign o_data_wb_dat=w.store_data;assign o_data_wb_sel=w.sel;
    assign o_data_wb_va=w.address;assign o_data_wb_ldfmt=w.format;
    assign o_data_wb_align_fault=w.align_fault;
    assign o_dc_reg_idx_bin=w.dest[0];assign o_dc_reg_idx=w_load_select;
    assign o_data_stall=0;
    assign o_instr_wb_adr_nxt=fcse(f_address_nxt);
    assign o_instr_wb_adr_check=fcse(f_address_check);
    assign o_instr_wb_adr=fcse(f_address);assign o_instr_wb_cyc=o_instr_wb_stb;
    assign o_instr_wb_we=0;assign o_instr_wb_sel=15;assign o_cpsr=cpsr[CPSR_MODE:0];

    // CP_KEEP. A CP15 write is followed by nothing until it is done: decode
    // lets no instruction past D2 behind one (fenced), and W's completion
    // empties the pipeline and fetches again from the next instruction,
    // because what was fetched behind a write of the control register, the
    // table base, the domains, the process ID or the instruction side's
    // caches and TLB may no longer be what the program is to run. That
    // costs 17 clocks a write. A write that acts on the data side alone
    // changes nothing an instruction already fetched depends on (the
    // D-cache or one of its lines invalidated or cleaned, the write buffer
    // drained, the D-TLB invalidated): those are not followed by a fetch
    // again, and decode is let go in the clock the write enters W. The
    // instruction behind it comes as far as A while the operation runs and
    // waits there (the stages behind W take nothing while W is not done),
    // so that no data access is looked up, checked or walked for until the
    // operation is over. EKA1 cleans and invalidates the D-cache line by
    // line at every move of a process's data (c7,c14,2: 605,000 times in
    // Tony Hawk's start, 52,600 a second), with the write buffer drained
    // and the D-TLB invalidated behind it.
    assign w_serial=(w.kind==CP&&!cp_read&&!w_cls.keep)||
        (w.kind==MSR&&(w.ins[22]||(w.pass&&w.ins[16]&&w.flags[4:0]!=5'h10&&w.psr_source[4:0]!=w.flags[4:0])))||w.kind==SWP||w.kind==SWI||w.kind==UND||w.fault||
        (w.kind==DP&&w.ins[20]&&w.dest[0]==15)||
        (w.kind==BLOCK&&w.ins[22]&&w.ins[20]&&w.ins[15]&&w.last);
    assign w_exception=w_cls.exc;
    assign cp_request=w.valid&&w_cp&&!w_exception&&(cp_read||(!i_dc_lock_any&&!i_data_fill_busy))&&!wb_flush;
    // REQ_FF: the request, less W's flush and a fill's end, as one register.
    // REG_DONE: a non-fast acknowledge waits in late_done for one clock;
    // the request is withdrawn from the cache in that clock.
    assign request=request_live&&!late_done;
    assign reload_store=(memory_state==RELOAD0||memory_state==RELOAD1)&&m.valid&&m.memory&&m.store;
    wire ack_now=request&&i_data_ack_fast;
    assign request_done=ack_now||late_done;
    assign resp_err=(late_done?late_err:ack_now&&i_data_err_fast);
    assign resp_err2=late_done&&late_err2;
    assign resp_dat=late_done?late_dat:i_data_wb_dat;
    assign retry=request_done&&resp_err2;
    always_ff @(posedge i_clk)begin
        late_done<=!i_reset&&request&&(i_data_wb_ack||i_data_wb_err)&&!i_data_ack_fast;
        late_err<=i_data_wb_err;late_err2<=i_dcache_err2;late_dat<=i_data_wb_dat;
    end
    // A first-pass PC hit is already permission-qualified and formatted in
    // the M/W short-response register. Retire it once here; W's registered
    // recovery owns any redirect. Miss/hold/retry/SWP still use LOAD_RETURN.
    wire fast_pc_hit=w_pc_load&&i_data_short_hit&&!w_waited;
    // WAW_PASS: a record behind W passed D2 as a writer of an unresolved
    // load's destination. While one is in S, A, M or the skid record, a
    // scalar load finishes in W only with its accepted first-clock hit;
    // otherwise it waits for its word like a PC load (LOAD_RETURN) and
    // retires in order, so that no background return follows the younger
    // write. The mark is not matched to the load: any marked record makes
    // every such load ordered.
    // WALK_GATE. The I-TLB's tables are walked only for a fetch that is
    // the next instruction to execute: nothing in the fetch queue, in
    // decode, in A, M, the skid record or W (a redirect comes in the clock
    // its instruction is still in A or W, and takes the fetch away). The
    // TLB registers this and asks it of two clocks running, with no fetch
    // answered since (arm925t_tlb). The ARM9 fetches two instructions
    // behind the one it executes, in a straight line; this pipeline
    // fetches a dozen ahead and through predicted branches and returns,
    // and a prediction that is out of date sends a fetch to an address
    // the program does not go to. If the I-TLB had no entry for it the
    // tables were walked and an entry installed for whatever the address
    // mapped to at that moment. EKA1 moves a process's data chunks in and
    // out of one range of addresses at every change of process and
    // invalidates the D-TLB alone, because no program fetches from
    // another's data: such an entry stayed. SPMark04's FillRate runs code
    // it has written into its heap, and a predicted return into that code
    // while another process was in, with the page's entry out of the
    // I-TLB, had it fetch the other process's memory when it came back
    // (KERN-EXEC 3 on the board with TLB_64, 2026-12-05; without the
    // limit the page's own entry was nearly always still there, and no
    // walk was made). A wrong-path fetch that needs a walk now waits like
    // any fetch whose walk is not finished, and the redirect takes it
    // away. With the caches as built too: this is not a matter of timing.
    //
    // Instructions that stand in the queue or in decode with nothing in
    // A, M or W for 255 clocks are waiting for the fetch itself (the first
    // half of a Thumb BL whose second half is on the next page): the walk
    // is made then.
    logic [7:0] walk_wait;
    wire back_empty=!a_a_valid&&!m.valid&&!skid.valid&&!w.valid;
    assign o_instr_walk_ok=back_empty&&(f_ahead==4'd0||walk_wait==8'hFF);
    always_ff @(posedge i_clk)
        if(i_reset||!back_empty||f_ahead==4'd0)walk_wait<=0;
        else if(walk_wait!=8'hFF)walk_wait<=walk_wait+1'b1;
    wire waw_behind=(d_valid&&d_waw)||(a_a_valid&&a_waw)||(m.valid&&m.waw)||(skid.valid&&skid.waw);
    wire w_ordered=waw_behind&&w.sp&&!w.store&&!w_load_hit;
    assign defer_load=request_done&&!retry&&!resp_err&&!w.store&&((w.dest[0]==15&&!fast_pc_hit)||w.kind==SWP||w_ordered);
    assign load_data=(memory_state==LOAD_RETURN||swap_write)?saved_load:fast_pc_hit?i_data_short_data:resp_dat;
    // A retiring PC load either owns its saved deferred word or is a
    // first-pass short hit. The live slow-response formatter is never
    // consumed by a retiring redirect; keep it out of the target compare.
    wire [31:0] pc_load_data=(memory_state==LOAD_RETURN||swap_write)?saved_load:i_data_short_data;
    // Raw write-port class follows the W owner, independently of its
    // eventual completion. A data abort is the only late class override.
    // Architectural write enable, CPSR/exception control and trace remain
    // qualified by completion in the original writeback control tree.
    (* dont_retime *) logic [5:1] rf_static_class;
    logic [5:0] rf_class;
    always_ff @(posedge i_clk) begin
        if(i_reset)rf_static_class<=0;
        else begin
            rf_static_class[1]<=w_next.valid&&w_next.fiq;
            rf_static_class[2]<=w_next.valid&&w_next.irq;
            rf_static_class[3]<=w_next.valid&&w_next.fault;
            rf_static_class[4]<=w_next.valid&&w_next.pass&&w_next.kind==SWI;
            rf_static_class[5]<=w_next.valid&&w_next.pass&&w_next.kind==UND;
        end
    end
    assign rf_class=memory_state==RESTORE?6'd0:{rf_static_class,(memory_state==ABORT)||(request_done&&resp_err)};
    assign wb_restore=memory_state==RESTORE;
    // REDIRECT_EQ: the return target's upper 30 bits against the prediction,
    // once per source, in parallel; the load-word select then picks one bit.
    logic [3:0] target_hi_eq;
    logic target_mismatch;
    logic target_raw_bit1;
    always_comb begin
        target_hi_eq[0]=w.pred_target[31:2]==saved_load[31:2];
        target_hi_eq[1]=w.pred_target[31:2]==i_data_short_data[31:2];
        target_hi_eq[2]=w.pred_target[31:2]==w.address[31:2];
        target_hi_eq[3]=w.pred_target[31:2]==w.result[0][31:2];
    end
    wire [1:0] target_source=!w.memory?(w.kind==SUFFIX?2'd2:2'd3):
        (memory_state==LOAD_RETURN||swap_write)?2'd0:2'd1;
    always_comb begin
        wb_complete=complete_class[0];
        done=!w.valid||complete_class[1];
        wb_dabt=wb_complete&&(memory_state==ABORT||(request_done&&resp_err));
        wb_fiq=wb_complete&&!wb_dabt&&w.fiq;
        wb_irq=wb_complete&&!wb_dabt&&!wb_fiq&&w.irq;
        wb_pabt=wb_complete&&!wb_dabt&&!wb_fiq&&!wb_irq&&w.fault;
        wb_swi=wb_complete&&!wb_dabt&&!wb_fiq&&!wb_irq&&!wb_pabt&&w.pass&&w.kind==SWI;
        wb_und=wb_complete&&!wb_dabt&&!wb_fiq&&!wb_irq&&!wb_pabt&&w.pass&&w.kind==UND;
        wb_exception=wb_dabt||wb_fiq||wb_irq||wb_pabt||wb_swi||wb_und;
        wb_valid=(wb_complete&&w.pass&&!wb_exception)||wb_restore;
        wb_cfail=wb_complete&&!w.pass&&!wb_exception;
        wb_last=w.last&&!wb_restore;
        wb_flags=w.next_flags;wb_tag0=w.writes[0]?w.dest[0]:6'd16;
        wb_data0=w.result[0];wb_tag1=w.dest[1];wb_data1=w.result[1];wb_pair=w.writes[1];
        psr_mask={{8{w.ins[19]}},{8{w.ins[18]}},{8{w.ins[17]}},{8{w.ins[16]}}}&32'hf00000ff;
        if(!w.ins[22])begin psr_mask[5]=0;if(w.flags[4:0]==5'h10)psr_mask[27:0]=0;end
        if(w.memory)begin
            wb_tag0=w.writes[1]?w.dest[1]:6'd16;wb_data0=w.result[1];
            wb_pair=!w.store||w.kind==SWP;wb_tag1=w.dest[0];wb_data1=load_data;
            if(w.kind==BLOCK&&w.ins[22]&&w.ins[20]&&w.dest[0]==15)wb_flags=w.saved_psr&32'hf00000ff;
        end
        if(w.kind==BX&&w.pass)wb_flags[5]=w.resolved_thumb;
        if(w.kind==DP&&w.pc_write&&w.ins[20])wb_flags=w.saved_psr&32'hf00000ff;
        if(w.kind==MSR)begin
            if(w.ins[22]&&w.flags[4:0]!=5'h10&&w.flags[4:0]!=5'h1f)begin
                wb_tag0=w.spsr_tag;wb_data0=(w.saved_psr&~psr_mask)|(w.psr_source&psr_mask);
            end else if(!w.ins[22])wb_flags=(w.flags&~psr_mask)|(w.psr_source&psr_mask);
        end
        if(w.kind==CP&&w.pass)wb_flags[31:28]=cp_flags;
        if(|rf_class)begin wb_data0=w.pc+32'd4;wb_pair=0;end
        if(wb_exception)wb_flags=w.flags;
        if(wb_restore)begin wb_tag0=w.dest[1];wb_data0=w.original_base;wb_pair=0;wb_flags=w.flags;end
        return_event=w.pass&&(w.pc_write||(w.memory&&!w.store&&w.dest[0]==15));
        return_target=w.memory?pc_load_data:w.kind==SUFFIX?w.address:w.result[0];
        target_raw_bit1=return_target[1];
        return_thumb=wb_flags[5];
        if(w.memory&&w.dest[0]==15&&!l4_enable)return_thumb=return_target[0];
        return_target=return_thumb?{return_target[31:1],1'b0}:{return_target[31:2],2'b0};
        target_mismatch=!target_hi_eq[target_source]||
            w.pred_target[1]!=(return_thumb&&target_raw_bit1)||w.pred_target[0]!=return_thumb;
        return_kind=(w.kind==BLOCK&&w.dest[0]==15)||((w.ins&32'h0fffffff)==32'h01a0f00e);
        wb_redirect=wb_complete&&(wb_exception||w_serial||scalar_replay||
            (return_event&&!w.pc_resolved&&(!w.predicted||target_mismatch||
             (w.kind==DP&&w.ins[20])||(w.kind==BLOCK&&w.ins[22])))||
            (w.pass&&w.kind==SWP));
    end

    always_ff @(posedge i_clk)begin
        if(i_reset)begin
            m<='0;w<='0;skid<='0;memory_state<=RUN;saved_load<=0;swap_write<=0;w_cls<=0;
            w_load_select<=1;w_waited<=0;w_hit_candidate<=0;
            wb_flush<=0;wb_target<=RESET_VECTOR;wb_thumb<=0;predictor_clear<=0;
            wb_repair_pointer<=0;wb_repair_count<=0;wb_repair_action<=0;wb_repair_link<=0;
            cp_seen<=0;cp_finished<=0;cp_flags<=0;w_serial_continue<=0;w_keep_continue<=0;
            w_train<=0;w_train_pc<=0;w_train_target<=0;w_train_thumb<=0;w_train_hit<=0;w_train_state<=0;w_train_kind<=0;
        end else begin
            w_serial_continue<=wb_complete&&cp_read&&w.dest[0]==15&&!wb_exception;
            w_keep_continue<=w_next.valid&&w_cls_next.keep&&!(w.valid&&w_cls.keep);
            // PRED_KEEP: the predictor is emptied by a write of the CP15
            // control register only (the MMU or a cache switched: another
            // address space). Until 2026-12-04 by every coprocessor write
            // and every MSR that redirects (a mode change, a write of the
            // SPSR). The firmware's kernel does those on the way into and
            // out of every call (the domain register and the SPSR, the
            // scheduler's mode), 4,800 to 9,400 times a second in the
            // games, and what followed each one learned every branch and
            // return again at this pipeline's 7 clocks for a wrong one.
            // A prediction is a hint: A checks every predicted instruction
            // against what it does, a stale entry like any other.
            wb_flush<=wb_redirect;predictor_clear<=wb_redirect&&w.pass&&w.kind==CP&&w.ins[19:16]==4'd1;
            // W's pre-instruction checkpoint owns this recovery. Restore it
            // and apply only the retiring instruction's actual action once.
            // An exception cancels that instruction; it has no RAS action.
            wb_repair_pointer<=w.ras_pointer;wb_repair_count<=w.ras_count;
            wb_repair_link<={w.next_pc[31:1],w.thumb};
            wb_repair_action<=wb_exception||!w.pass?2'd0:
                (w.kind==BR&&w.ins[24])||w.kind==SUFFIX||(w.link_call&&(w.kind==BX||return_event))?2'd1:
                return_event&&return_kind?2'd2:2'd0;
            wb_thumb<=wb_exception?1'b0:cpsr_next[5];
            wb_target<=wb_dabt?vector_base+16:wb_fiq?vector_base+28:wb_irq?vector_base+24:
                wb_pabt?vector_base+12:wb_swi?vector_base+8:wb_und?vector_base+4:
                return_event?return_target:w.next_pc;
            w_train<=wb_complete&&return_event&&!wb_exception;
            w_train_pc<=w.pc;w_train_target<={return_target[31:1],return_thumb};
            w_train_thumb<=w.thumb;w_train_hit<=w.pred_hit;w_train_state<=w.pred_state;
            w_train_kind<=w.link_call?2'd1:return_kind?2'd2:2'd0;
            if(cp_request&&!cp_seen)begin cp_seen<=1;cp_flags<=w.flags[31:28];end
            if(cp_request&&copro_reg_en&&copro_reg_wr_index==15)cp_flags<=copro_reg_wr_data[31:28];
            if(cp_request&&copro_done)cp_finished<=1;
            if(wb_complete)begin cp_seen<=0;cp_finished<=0;swap_write<=0;end
            if(w_return)saved_load<=i_dc_reg_dat;
            if(w.valid&&!done)w_waited<=1;
            if((memory_state==RUN&&done)||memory_state==RELOAD1||quick_reload)begin
                w_load_select<=64'd1<<m.dest[0];w_waited<=0;
            end
            m<=m_next;w<=w_next;skid<=skid_next;memory_state<=memory_state_next;w_cls<=w_cls_next;
            if(memory_state==LOAD_RETURN&&!w_locked&&w.kind==SWP)swap_write<=1;
            if(defer_load)saved_load<=resp_dat;
            if(wb_flush)begin w_waited<=0;swap_write<=0;cp_seen<=0;cp_finished<=0;end
            // w_waited's next value, from the three assignments above.
            w_hit_candidate<=w_next.memory&&(wb_flush||(memory_state==RUN&&done)||memory_state==RELOAD1||quick_reload||
                !((w.valid&&!done)||w_waited));

        end
    end
    assign o_dbg_wb_valid=wb_valid;assign o_dbg_wb_dvalid=wb_cfail;
    assign o_dbg_wb_uop_last=wb_last;assign o_dbg_wb_dabt={1'b0,wb_dabt};
    assign o_dbg_wb_pabt=wb_pabt;assign o_dbg_wb_fiq=wb_fiq;assign o_dbg_wb_irq=wb_irq;
    assign o_dbg_wb_swi=wb_swi;assign o_dbg_wb_und=wb_und;
    assign o_dbg_wb_pc=w.pc+(w.thumb?32'd4:32'd8);assign o_dbg_wb_cpsr_nxt=cpsr_next;
    assign o_dbg_stall={wb_flush,a_redirect,w.valid&&w.kind==CP,a_multiply_wait||a_shift_wait,
        d_hazard||!a_execute_ready,!d_valid,o_code_stall,memory_state!=RUN};
    wire [31:0] data_pc8=w.pc+(w.thumb?32'd4:32'd8);
    wire [31:0] pc=d_pc,ins=d_instruction,ex_result=a_result[0];
    wire load_capture=|i_dc_reg_idx;
    wire [63:0] load_commit=0;
    wire [31:0] load_value=load_data;
    wire unused=&{1'b0,1'b1,BP_ENTRIES,FIFO_DEPTH,RAS_DEPTH,CP,UND,SWI,MRS,BR,PREFIX,MUL,MULL,
        i_instr_data_early,i_instr_hit,cp_seen,d_ready,d_raw,d_mode,d_reg_count,d_transfer_reg,d_pred_kind,
        a_flags,a_write_flags,a_store,a_btb_kind,a_predicted,a_psr_source,a_saved_psr,a_spsr_tag,
        d_early,data_pc8,pc,ins,ex_result,load_capture,load_commit,load_value,i_dc_lock[63:40]};

    // A first-clock W short hit is trusted as a load that completes now.
    // A short hit on a fill's departing victim is not accepted
    // (i_data_short_live low); after installation the load misses and
    // only then locks its register. The fill-end clock's response predates
    // installation and W re-reads it (RETRY0), typically for the first
    // load after a W flush. Neither may be trusted where completion order
    // matters:
    // - D2's WAW check: an independent younger writer passed before the
    //   lock existed, hit and retired first; the older load's background
    //   return then overwrote it (the EKA1 kernel's ip, 0x50321574).
    // - S/A, for a younger writer that READS the destination (ldr r2,[r2]):
    //   D2 passes it on the premise that it waits for the older load's
    //   data. Taking the departing line's word early let it retire before
    //   the background return, which overwrote it (the handle lookup's r2
    //   at 0x503CBDC6, the user data abort at 25 s). arm925t_execute
    //   applies i_load_trust only to such writers (d_self_dep); other
    //   readers may take the word, the departing line's current data.
    wire w_load_hit=w_hit_candidate&&i_data_short_hit&&i_data_short_trust;
    arm925t_front_decode #(.RESET_VECTOR(RESET_VECTOR)) u_front_decode (
        .i_w_load_hit(w_load_hit),.o_self_dep(d_self_dep),.o_waw(d_waw),.i_flags(a_flags),.i_a_may_flag(a_may_flag),.o_use_load(d_use_load),.o_link_call(d_link_call),.o_late_shift(d_late_shift),.o_pending(d_pending),.o_writes(d_writes),.o_early(d_early),.i_forward_tag(mw_tag),.i_advance_tag(advance_tag),.i_forward_advance(forward_advance),
        .i_forward_load(forward_load),.o_forward_grant(d_forward_grant),.i_forward_write(forward_write),.o_forward_match(d_forward_match),.i_clk(i_clk),
        .i_return_next_valid(return_next_valid),.i_return_next_tag(w.dest[0]),.o_return_match(d_return_match),
        .i_reset(i_reset),
        .i_flush(wb_flush||a_redirect),
        .i_serial_continue(a_serial_continue||w_serial_continue||w_keep_continue),
        .i_mode(cpsr[4:0]),
        .i_wen(wb_valid),
        .i_wr_tag_a(wb_tag0),.i_wr_tag_b(wb_tag1),.i_wr_pair(wb_pair),
        .i_wr_addr_c(wc),
        .i_locked(locked),
        .i_rf_value(rf_value),.o_rf_tag(rf_tag),.i_load_tag(load_tag),.i_load_valid(load_valid),.i_load_speculate(load_speculate),.i_next_load_tag(next_load_tag),.i_next_load_valid(next_load_valid),.o_load_wait(d_load_wait),
        .i_early_tag(early_tag),
        .i_early_valid(early_valid),
        .i_wr_data_a(wb_data0),
        .i_wr_data_b(wb_data1),
        .i_wr_data_c(i_dc_reg_dat),
        .i_ready(a_execute_ready),
        .i_ready_payload(a_execute_ready_payload),
        .i_backend_target(wb_flush?wb_target:a_redirect_target),
        .i_backend_link(wb_flush?wb_repair_link:a_redirect_link),
        .i_backend_thumb(wb_flush?wb_thumb:a_redirect_thumb),
        .i_backend_pointer(wb_flush?wb_repair_pointer:a_redirect_pointer),
        .i_backend_count(wb_flush?wb_repair_count:a_redirect_count),
        .i_backend_action(wb_flush?wb_repair_action:a_redirect_action),
        .i_predictor_clear(predictor_clear),
        .i_update(train),
        .i_update_pc(train_pc),
        .i_update_target(train_target),
        .i_update_thumb(train_thumb),
        .i_update_taken(train_taken),
        .i_update_hit(train_hit),
        .i_update_state(train_state),
        .i_update_kind(train_kind),
        .i_data(i_instr_wb_dat),
        .i_ack(i_instr_wb_ack),
        .i_error(i_instr_wb_err),
        .i_retry(i_icache_err2),
        .i_fill_pending(i_icache_fill_pending),
        .i_fill_done(i_icache_fill_done),
        .i_fill_fault(i_icache_fill_fault),
        .o_ready(d_ready),
        .o_valid(d_valid),
        .o_pc(d_pc),
        .o_instruction(d_instruction),
        .o_pc_base(d_pc_base),
        .o_next_pc(d_next_pc),
        .o_raw(d_raw),
        .o_mode(d_mode),
        .o_thumb(d_thumb),
        .o_fault(d_fault),
        .o_force_align(d_force_align),
        .o_reg_shift(d_reg_shift),
        .o_shift_pre(d_shift_pre),.o_tag_class(d_tag_class),
        .o_kind(d_kind),
        .o_condition(d_condition),
        .o_tag(d_tag),
        .o_used(d_used),
        .o_value(d_value),
        .o_dest(d_dest),
        .o_first(d_first),
        .o_last(d_last),
        .o_reg_count(d_reg_count),
        .o_offset(d_offset),
        .o_writeback_offset(d_writeback_offset),
        .o_transfer_reg(d_transfer_reg),
        .o_branch_target(d_branch_target),
        .o_direct(d_direct),
        .o_match_taken(d_match_taken),
        .o_match_fallthrough(d_match_fallthrough),
        .o_predicted(d_predicted),
        .o_pred_hit(d_pred_hit),
        .o_pred_target(d_pred_target),
        .o_pred_state(d_pred_state),
        .o_pred_kind(d_pred_kind),
        .o_ras_pointer(d_ras_pointer),
        .o_ras_count(d_ras_count),
        .o_hazard(d_hazard),
        // D2's redirect is applied inside front_decode (fetch); not used here.
        .o_redirect(),.o_redirect_thumb(),.o_redirect_target(),.o_redirect_link(),
        .o_redirect_pointer(),.o_redirect_count(),.o_redirect_action(),
        .o_address_nxt(f_address_nxt),
        .o_address_check(f_address_check),
        .o_address(f_address),
        .o_request(o_instr_wb_stb),
        .o_stall(o_code_stall),.o_dbg_fetch(o_dbg_fetch),.o_ahead(f_ahead)
    );
    arm925t_execute u_execute (
        .i_pending(d_pending),.i_admit(backend_ready),.i_load_wait(d_load_wait),
        .i_load_owner({w.load_writer,m.load_writer}),.i_next_load_owner(forward_load),
        .i_load_hit(w_hit_candidate&&i_data_short_hit),.i_load_trust(i_data_short_trust),.i_self_dep(d_self_dep),.i_waw(d_waw),.o_a_waw(a_waw),.i_link_call(d_link_call),.o_a_link_call(a_link_call),.i_late_shift(d_late_shift),.o_a_may_flag(a_may_flag),.i_account(i_account),.i_mem_wait(mem_wait),.i_use_load(d_use_load),
        .i_return_select(i_dc_reg_idx),.i_return_data(operand_return_data),
        .i_return_next_valid(return_next_valid),.i_return_next_tag(w.dest[0]),
        .i_return_ready(return_ready),.i_return_s_match(d_return_match),.i_forward_grant(d_forward_grant),.i_forward_match(d_forward_match),.i_next_tag(mw_tag),.i_advance_tag(advance_tag),.i_next_advance(forward_advance),
        .i_advance_a_tag(input_record.dest),.i_advance_skid_tag(skid.dest),
        .i_advance_skid(memory_state==RELOAD1||memory_state==HOLD),.i_next_write(forward_write),.i_next_write_hold(forward_write_hold),.i_early(d_early),
        .o_btb_pc(a_btb_pc),.o_btb_thumb(a_btb_thumb),
        .o_record_pointer(a_record_pointer),.o_record_count(a_record_count),
        .o_record_pred_hit(a_record_pred_hit),.o_record_pred_state(a_record_pred_state),.o_record_thumb(a_record_thumb),
        .o_a_load(a_a_load),.o_psr_source(a_psr_source),.o_saved_psr(a_saved_psr),.o_original_base(a_original_base),.o_next_pc(a_next_pc),.o_prediction_target(a_prediction_target),.o_spsr_tag(a_spsr_tag),.o_predicted(a_predicted),
        .i_clk(i_clk),
        .i_reset(i_reset),
        .i_flush(wb_flush),
        .i_flags_refresh(w_serial_continue),.o_serial_continue(a_serial_continue),
        .i_cpsr({cpsr[31:6],d_thumb,cpsr[4:0]}),
        .i_valid(d_valid),
        .i_pc(d_pc),
        .i_instruction(d_instruction),
        .i_pc_base(d_pc_base),
        .i_next_pc(d_next_pc),
        .i_thumb(d_thumb),
        .i_fault(d_fault),
        .i_force_align(d_force_align),
        .i_reg_shift(d_reg_shift),
        .i_shift_pre(d_shift_pre),.i_tag_class(d_tag_class),
        .i_first(d_first),
        .i_last(d_last),
        .i_kind(d_kind),.i_writes(d_writes),
        .i_condition(d_condition),
        .i_tag(d_tag),
        .i_used(d_used),
        .i_value(d_value),
        .i_dest(d_dest),
        .i_offset(d_offset),
        .i_writeback_offset(d_writeback_offset),
        .i_branch_target(d_branch_target),
        .i_pred_target(d_pred_target),
        .i_direct(d_direct),
        .i_predicted(d_predicted),
        .i_match_taken(d_match_taken),
        .i_match_fallthrough(d_match_fallthrough),
        .i_pred_hit(d_pred_hit),
        .i_pred_state(d_pred_state),
        .i_ras_pointer(d_ras_pointer),
        .i_ras_count(d_ras_count),
        .i_mw_value(mw_value),
        .i_w_load_data(i_data_short_data),.i_w_alu_data(w.result[0]),
        .i_mw_tag(mw_tag),
        .i_mw_valid(mw_write),
        .i_ready(backend_ready),
        .o_ready(a_execute_ready),.o_ready_payload(a_execute_ready_payload),
        .o_valid(a_valid),
        .o_pc(a_pc),
        .o_instruction(a_instruction),
        .o_cpsr(a_cpsr),
        .o_cpsr_next(a_cpsr_next),
        .o_kind(a_kind),
        .o_thumb(a_thumb),
        .o_fault(a_fault),
        .o_first(a_first),
        .o_last(a_last),
        .o_condition_pass(a_condition_pass),
        .o_dest(a_dest),
        .o_result(a_result),
        .o_write(a_write),
        .o_write_flags(a_write_flags),
        .o_pc_write(a_pc_write),
        .o_pc_resolved(a_pc_resolved),
        .o_memory(a_memory),
        .o_store(a_store),
        .o_address(a_data_address),
        .o_store_data(a_store_data),
        .o_flags(a_flags),
        .o_redirect(a_redirect),
        .o_redirect_thumb(a_redirect_thumb),
        .o_redirect_target(a_redirect_target),
        .o_redirect_link(a_redirect_link),
        .o_redirect_pointer(a_redirect_pointer),
        .o_redirect_count(a_redirect_count),
        .o_redirect_action(a_redirect_action),
        .o_btb_update(a_btb_update),
        .o_btb_taken(a_btb_taken),
        .o_btb_hit(a_btb_hit),
        .o_btb_target(a_btb_target),
        .o_btb_state(a_btb_state),
        .o_btb_kind(a_btb_kind),
        .o_a_valid(a_a_valid),
        .o_a_can_finish(a_a_can_finish),.o_a_can_finish_nohit(a_a_can_finish_nohit),
        .o_s_write(a_s_write),
        .o_a_dest(a_a_dest),
        .o_a_write(a_a_write),
        .o_shift_wait(a_shift_wait),
        .o_multiply_wait(a_multiply_wait)
    );

    arm925t_writeback #(.PHY_REGS(40),.FLAG_WDT(32),.CPSR_INIT(CPSR_INIT)) u_writeback (
        .i_rf_class(rf_class),.i_clk(i_clk),.i_reset(i_reset),.i_valid(wb_valid),
        .i_l4_enable(l4_enable),
        .i_rd_index_0(rf_tag[0]),.i_rd_index_1(rf_tag[1]),
        .i_rd_index_2(rf_tag[2]),.i_rd_index_3(rf_tag[3]),
        .i_mem_load_ff(wb_pair),.i_wr_index(wb_tag0),.i_wr_data(wb_data0),
        .i_flags(wb_flags),.i_wr_index_1(wb_tag1),.i_wr_data_1(wb_data1),
        .i_wr_index_2(i_dc_reg_idx[39:0]),.i_wr_data_2(i_dc_reg_dat),
        .i_irq(wb_irq),.i_fiq(wb_fiq),.i_instr_abt(wb_pabt),
        .i_data_abt({1'b0,wb_dabt}),.i_swi(wb_swi),.i_und(wb_und),
        .i_pc_plus_8_buf_ff(o_dbg_wb_pc),.i_copro_reg_en(copro_reg_en),
        // MRC only writes the RF; the coprocessor reads through the
        // register file's port E, which is its alone.
        .i_copro_reg_wr_index(copro_reg_wr_index),.i_copro_reg_rd_index(copro_reg_rd_index),
        .i_copro_reg_wr_data(copro_reg_wr_data),.o_copro_reg_rd_data_ff(copro_reg_rd_data),
        .o_rd_data_0(rf_value[0]),.o_rd_data_1(rf_value[1]),
        .o_rd_data_2(rf_value[2]),.o_rd_data_3(rf_value[3]),
        .o_cpsr_nxt(cpsr_next),.o_dbg_cpsr_ff(o_dbg_wb_cpsr)
    );

arm925t_cp15 #(
.PHY_REGS(40),
.CP15_ID(CP15_ID),
.CP15_CTYPE(CP15_CTYPE),
.DATA_CACHE_SIZE(DATA_CACHE_SIZE),
.CODE_CACHE_SIZE(CODE_CACHE_SIZE),
.DATA_CACHE_LINE(DATA_CACHE_LINE),
.DATA_CACHE_WAYS(DATA_CACHE_WAYS),
.CODE_CACHE_LINE(CODE_CACHE_LINE)
) u_cp15 (
        .i_clk                  (i_clk),
        .i_reset                (i_reset),
        .i_cp_word              (w.ins),
        .i_cp_dav               (cp_request && !cp_seen),
        .o_cp_done              (copro_done),
        .i_cpsr                 (cpsr),
        .o_reg_en               (copro_reg_en),
        .o_reg_wr_data          (copro_reg_wr_data),
        .i_reg_rd_data          (copro_reg_rd_data),
        .o_reg_wr_index         (copro_reg_wr_index),
        .o_reg_rd_index         (copro_reg_rd_index),

        .i_fsr                  (i_fsr),
        .i_far                  (i_far),
        .o_dac                  (o_dac),
        .o_baddr                (o_baddr),
        .o_mmu_en               (o_mmu_en),
        .o_mmu_en_d             (o_mmu_en_d),
        .o_wfi                  (o_dbg_wfi),
        .o_sr                   (o_sr),
        .o_pid                  (o_pid),
        .o_l4_enable            (l4_enable),
        .o_dcache_inv           (o_dcache_inv),
        .o_icache_inv           (o_icache_inv),
        .o_dcache_clean         (o_dcache_clean),
        .o_icache_clean         (o_icache_clean),
        .o_dtlb_inv             (o_dtlb_inv),
        .o_itlb_inv             (o_itlb_inv),
        .o_writebuffer_en       (o_writebuffer_en),
        .o_dcache_en            (o_dcache_en),
        .o_icache_en            (o_icache_en),
        .i_dcache_inv_done      (i_dcache_inv_done),
        .i_icache_inv_done      (i_icache_inv_done),
        .i_dcache_clean_done    (i_dcache_clean_done),
        .i_icache_clean_done    (i_icache_clean_done),
        .i_irq                  (i_irq),
        .i_fiq                  (i_fiq),
        .o_hivecs               (hivecs),
        .o_align_en             (align_en),
        .o_dcache_line_req      (o_dcache_line_req),
        .o_dcache_line_op       (o_dcache_line_op),
        .o_dcache_line_va       (o_dcache_line_va),
        .o_dcache_line_addr     (o_dcache_line_addr),
        .o_dcache_line_way      (o_dcache_line_way),
        .o_dcache_line_all      (o_dcache_line_all),
        .i_dcache_line_done     (i_dcache_line_done),
        .i_dcache_writeback_busy (i_dcache_writeback_busy)
);

endmodule
