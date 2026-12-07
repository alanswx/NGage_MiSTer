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
output logic                             o_data_wb_re_stb,
output logic                             o_data_wb_we_stb,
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
input  logic                             i_dcache_line_done,
input  logic                             i_dcache_writeback_busy,

// --------------------------------------------------
// Interrupts. Active high.
// --------------------------------------------------

input logic                              i_fiq,                  // FIQ signal.
input logic                              i_irq,                  // IRQ signal.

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
input   logic                            i_dc_reg_idx_valid,
input   logic [5:0]                      i_dc_reg_idx_bin,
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
output logic [1:0] o_dbg_fetch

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
    logic [3:0][1:0] d_rot1_sel;
    logic [31:0] d_op1_const;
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
    logic a_pc_write;
    logic a_memory;
    logic a_store;
    logic [31:0] a_data_address,a_lookup_address,a_lookup_fcse_address;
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
        logic valid,pass,thumb,fault,first,last,memory,store,pc_write,predicted;
        logic irq,fiq,align_fault,user_access,load_writer;
        logic [1:0] wb0_sel;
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
    // W_CLASS: W's static completion and redirect terms, precomputed at M->W.
    typedef struct packed {logic exc,cp,swp,blkwb,pc_load,mem_immediate,serial,return_kind,ret_uncond,dest0_pc;} w_cls_t;
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic w_cls_t w_cls_of(input record_t r);
        logic r_cp_read;
        r_cp_read=r.kind==CP&&r.ins[20]&&r.ins[19:16]!=7;
        w_cls_of.exc=r.fault||r.irq||r.fiq||(r.pass&&(r.kind==SWI||r.kind==UND));
        w_cls_of.cp=r.pass&&r.kind==CP;
        w_cls_of.swp=r.kind==SWP;
        w_cls_of.blkwb=r.kind==BLOCK&&r.ins[21];
        // Decode PC-load retirement before W's completion fanout. These
        // predicates belong to the same owner as the other W classes.
        w_cls_of.pc_load=r.memory&&!r.store&&r.dest[0]==15&&r.kind!=SWP;
        w_cls_of.mem_immediate=r.store||(r.kind!=SWP&&r.dest[0]!=15);
        w_cls_of.serial=(r.kind==CP&&!r_cp_read)||
            (r.kind==MSR&&(r.ins[22]||(r.pass&&r.ins[16]&&r.flags[4:0]!=5'h10&&r.psr_source[4:0]!=r.flags[4:0])))||
            r.kind==SWP||r.kind==SWI||r.kind==UND||r.fault||
            (r.kind==DP&&r.ins[20]&&r.dest[0]==15)||
            (r.kind==BLOCK&&r.ins[22]&&r.ins[20]&&r.ins[15]&&r.last);
        w_cls_of.return_kind=(r.kind==BLOCK&&r.dest[0]==15)||((r.ins&32'h0fffffff)==32'h01a0f00e);
        w_cls_of.ret_uncond=!r.predicted||(r.kind==DP&&r.ins[20])||(r.kind==BLOCK&&r.ins[22]);
        w_cls_of.dest0_pc=(r.dest[0]==6'd15);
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
    (* preserve, dont_retime *) check_t check_ff;
    logic request_live;   // REQ_FF
    (* preserve, dont_retime *) logic request_rd_live, request_wr_live;
    logic late_done,late_err,late_err2;  // REG_DONE
    (* preserve, dont_retime *) logic late_done_req;
    (* dont_retime *) logic [31:0] late_dat;
    logic resp_err,resp_err2;
    logic [31:0] resp_dat;
    logic next_check_enable;

    memory_state_t memory_state;
    (* dont_retime *) logic [31:0] saved_load;
    logic tm_saved_ff;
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
    (* preserve, dont_retime *) logic wb_flush;
    (* preserve, dont_retime *) logic wb_flush_chk, wb_flush_dec, wb_flush_fetch, wb_flush_btgt, wb_flush_blnk, wb_flush_ex;
    (* preserve, dont_retime *) logic [3:0] state_is_run_rep;
    (* preserve, dont_retime *) logic w_load_owner_ff;
    (* preserve, dont_retime *) logic [3:0] w_load_mw_sel_ff, w_load_rot_sel_ff;
    (* preserve, dont_retime *) logic [4:0] dec_mode_ff;
    (* preserve, dont_retime *) logic [1:0] advance_skid_ff;
    (* preserve, dont_retime *) logic [3:0] forward_adv0_rep, qf_rep;
    (* preserve, dont_retime *) logic forward_adv1_ff;
    (* preserve, dont_retime *) logic [1:0][1:0] fwh_df0_ff, fwh_df1_ff;
    (* preserve, dont_retime *) logic            fwh_lr_mask_ff, fwa_run_en_ff;
    (* preserve, dont_retime *) logic [1:0][1:0] fwp_df0_ff, fwp_df1_ff;
    (* preserve, dont_retime *) logic [1:0]      flp_df0_ff, flp_df1_ff;
    (* preserve, dont_retime *) logic            fwp_lr_mask_ff, fwp_run_en_ff;
    (* preserve, dont_retime *) logic [1:0]      ex_rdy_rep;
    logic wb_restore_ff;
    (* preserve, dont_retime *) logic [31:0] w_alu_agu_ff, w_res1_agu_ff, m_alu_agu_ff, m_res1_agu_ff;
    (* preserve, dont_retime *) logic [31:0] w_rot_ff, w_rot1_ff, m_rot0_ff, m_rot1_ff;
    (* preserve, dont_retime *) logic        w_res0_eq_pred_hi, w_addr_eq_pred_hi;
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
    logic        f_use_pred_launch;
    logic [31:0] f_pred_launch_pc, f_nonpred_launch_pc;
    logic [31:0] f2_fcse_adr_ff;
    logic        a_a_load_spec;
    logic [31:0] cpsr,cpsr_next,wb_flags,wb_data0,wb_data1,return_target;
    logic [5:0] wb_tag0,wb_tag1;
    logic wb_valid,wb_cfail,wb_pair,wb_pair_rf,wb_last,wb_complete,wb_redirect;
    logic wb_dabt,wb_pabt,wb_irq,wb_fiq,wb_swi,wb_und,wb_exception;
    logic w_exception,w_serial,request,request_done,retry;
    (* keep, maxfan = 16 *) logic defer_load;
    (* keep, maxfan = 24 *) logic done;
    /* verilator lint_off UNUSEDSIGNAL */
    /* verilator lint_on UNUSEDSIGNAL */
    logic backend_ready,wb_restore,return_event,return_thumb,return_kind;
    logic fill_was_busy;
    // A fill's end leaves W's response from before the installation, and W
    // looks it up again (RETRY0), unless the cache kept the lookups of the
    // request that waited (i_data_fill_kept): that request is presented in
    // the same clock.
    // The short-hit trust keeps the plain end of the fill (fill_end_raw).
    (* preserve, dont_retime *) logic fill_ended_ff;
    wire fill_end_raw=fill_was_busy&&!i_data_fill_busy;
    wire fill_ended=fill_ended_ff;
    always_ff @(posedge i_clk) begin
        fill_was_busy <= !i_reset && i_data_fill_busy;
        fill_ended_ff <= !i_reset && i_data_fill_busy && !i_data_fill_busy_nxt && !i_data_fill_keep_nxt;
    end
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
        m.sp,1'b0,a_a_load_spec,(d_kind==MEM||(d_kind==BLOCK&&d_last))&&d_dest[0]!=15};
    assign locked=i_dc_lock[39:0];
    assign mw_tag={w.dest,m.dest};
    assign mw_value[0]=m.result;
    // FREE_SELECT: a W load word is consumed only with W's hit (otherwise
    // its consumers wait), so it needs no hit gate of its own.
    assign mw_value[1][1]=w.result[1];
    (* keep *) logic [31:0] w_rot0_or_ld;
    always_comb for(int q=0;q<4;q++) begin
        mw_value[1][0][q*8 +: 8]=w_load_mw_sel_ff[q]?i_data_short_data[q*8 +: 8]:w.result[0][q*8 +: 8];
        w_rot0_or_ld[q*8 +: 8]=w_load_rot_sel_ff[q]?i_data_short_data[q*8 +: 8]:w_rot_ff[q*8 +: 8];
    end
    // Producer masks travel with the registered records. Load ownership
    // produces a match even before data is ready; execute retains the
    // operand instead of selecting the unavailable word. An empty,
    // killed or condition-failed record has no writers; S never qualifies
    // the mask through the record's live valid/pass/fault cone.
    assign mw_write[0]=m.writes|{1'b0,m.load_writer};
    assign mw_write[1]=w.writes|{1'b0,w.load_writer};
    // Keep class roots visible to Quartus's fanout duplication. Identical
    // equations preserve retirement/reload timing; no delayed completion.
    logic [1:0] a_pass_w0;
    logic       a_pass_lw;
    (* keep, maxfan = 32 *) logic [8:0] complete_class;
    logic complete_class_rf;
    (* keep, maxfan = 32 *) logic done_forward;
    (* keep, maxfan = 12 *) logic done_forward_dec;
    (* keep, maxfan = 12 *) logic done_forward_ex;
    (* keep *) wire complete_class_dec=complete_class[5];
    (* keep, maxfan = 16 *) logic        done_mlo;
    (* keep, maxfan = 16 *) logic [1:0]  done_mlo_a, done_mlo_r, done_mlo_m;
    (* keep, maxfan = 16 *) logic        done_wbm;
    (* keep *) wire done_fwh=!w.valid||complete_class[8];
    (* keep *) wire fast_pc_hit_cc=w_pc_load&&i_data_short_hit&&!w_waited;
    wire quick_forward=qf_rep[0]&&done_forward;
    // Pre-factor static non-memory completion vs RUN/HOLD memory completion using
    // request_live directly (when late_done==1, req_d==1 regardless of request_live)
    // so cc_c* / done_c* take 2 LUTs from flops instead of 4 LUTs through !late_done_req.
    (* keep *) wire cc_nonmem_base = w.valid && !wb_flush && (
        (memory_state == ABORT) ? 1'b1 :
        w_exception             ? !i_dc_lock_any :
        w_cp                    ? cp_finished :
        (memory_state == LOAD_RETURN) ? (!w_locked && !w_swp) :
        ((memory_state == RUN || memory_state == HOLD) && !w.memory));
    (* keep *) wire cc_mem_gate = w.valid && !wb_flush && (memory_state == RUN || memory_state == HOLD) && w.memory;
    (* keep *) logic cc_c0, cc_c10, cc_c11, done_c0, done_c10, done_c11;
    always_comb begin
        logic m_c0, m_c10, m_c11, kb_0, kb_1;
        kb_0  = late_done && late_err && w_blkwb;
        kb_1  = (late_done ? late_err : (request_live && i_data_err_fast)) && (late_done || request_live) && w_blkwb;
        m_c0  = late_done && !late_err2 && (late_err || w_mem_immediate);
        m_c10 = late_done ? (!late_err2 && (late_err || w_mem_immediate))
                          : (request_live && (i_data_err_fast || w_mem_immediate));
        m_c11 = late_done ? (!late_err2 && (late_err || w_mem_immediate))
                          : (request_live && (i_data_err_fast || w_mem_immediate || (w_pc_load && !w_waited)));
        cc_c0    = !kb_0 && (cc_nonmem_base || (cc_mem_gate && m_c0));
        cc_c10   = !kb_1 && (cc_nonmem_base || (cc_mem_gate && m_c10));
        cc_c11   = !kb_1 && (cc_nonmem_base || (cc_mem_gate && m_c11));
        done_c0  = !w.valid || cc_c0;
        done_c10 = !w.valid || cc_c10;
        done_c11 = !w.valid || cc_c11;
        for (int consumer = 0; consumer < 9; consumer++)
            complete_class[consumer] = !i_data_ack_fast ? cc_c0 : (i_data_short_hit ? cc_c11 : cc_c10);
        complete_class_rf = !i_data_ack_fast ? cc_c0   : (i_data_short_hit ? cc_c11   : cc_c10);
        done              = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
        done_forward      = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
        done_forward_dec  = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
        done_forward_ex   = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
        done_mlo          = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
        done_wbm          = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
        for (int g = 0; g < 2; g++) begin
            done_mlo_a[g] = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
            done_mlo_r[g] = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
            done_mlo_m[g] = !i_data_ack_fast ? done_c0 : (i_data_short_hit ? done_c11 : done_c10);
        end
    end
    logic [1:0][1:0][5:0] advance_tag;
    (* keep, maxfan = 32 *) wire forward_advance=(memory_state==RUN&&done_forward)||memory_state==RELOAD1||quick_forward;
    assign advance_tag={m.dest,(memory_state==RELOAD1||memory_state==HOLD)?skid.dest:input_record.dest};
    (* keep *) logic [1:0] forward_advance_pair;
    (* keep *) logic [2:0][1:0][1:0] dec_fwd_write_pair;
    (* keep *) logic [2:0][1:0]      dec_fwd_load_pair;
    (* keep *) logic [1:0][1:0]      forward_load_pair;
    logic [1:0][1:0] next_load_valid_pair;
    always_comb begin
        forward_advance_pair[0] = forward_adv0_rep[0];
        forward_advance_pair[1] = forward_adv1_ff;
        dec_fwd_write_pair[0]   = fwp_df0_ff;
        dec_fwd_write_pair[1][0]= fwp_run_en_ff ? 2'b00     : fwp_df1_ff[0];
        dec_fwd_write_pair[1][1]= (fwp_lr_mask_ff && !w_locked) ? 2'b00 : fwp_df1_ff[1];
        dec_fwd_write_pair[2][0]= fwp_run_en_ff ? a_pass_w0 : fwp_df1_ff[0];
        dec_fwd_write_pair[2][1]= (fwp_lr_mask_ff && !w_locked) ? 2'b00 : fwp_df1_ff[1];
        dec_fwd_load_pair[0]    = flp_df0_ff;
        dec_fwd_load_pair[1][0] = fwp_run_en_ff ? 1'b0      : flp_df1_ff[0];
        dec_fwd_load_pair[1][1] = (fwp_lr_mask_ff && !w_locked) ? 1'b0  : flp_df1_ff[1];
        dec_fwd_load_pair[2][0] = fwp_run_en_ff ? a_pass_lw : flp_df1_ff[0];
        dec_fwd_load_pair[2][1] = (fwp_lr_mask_ff && !w_locked) ? 1'b0  : flp_df1_ff[1];
        forward_load_pair[0]    = flp_df0_ff;
        forward_load_pair[1]    = { (fwp_lr_mask_ff && !w_locked) ? 1'b0 : flp_df1_ff[1],
                                    fwp_run_en_ff ? (a_valid && a_condition_pass && a_pass_lw) : flp_df1_ff[0] };
        for (int df = 0; df < 2; df++) begin
            logic qf;
            qf = df[0] && qf_rep[0];
            next_load_valid_pair[df] = {m.load_writer, a_a_load && !a_a_can_finish};
            if (d_valid && a_execute_ready)
                next_load_valid_pair[df][0] = !d_fault && ((d_kind == MEM || d_kind == BLOCK) ? d_instruction[20] : d_kind == SWP || (d_kind == CP && d_instruction[20] && d_dest[0] != 15));
            if (state_is_run_rep[0] && df[0]) next_load_valid_pair[df][1] = input_record.load_writer;
            if (forward_adv0_rep[0] || qf) next_load_valid_pair[df][1] = skid.load_writer;
            if (a_redirect) next_load_valid_pair[df][0] = 0;
            if (wb_flush) next_load_valid_pair[df] = 0;
        end
    end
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
            (memory_state==LOAD_RETURN&&!w_locked&&!w_swp&&done_forward))begin forward_write[1]=0;forward_load[1]=0;end
        next_load_tag=a_a_dest[0];
        if(d_valid&&a_execute_ready) next_load_tag=d_dest[0];
        // Carry {nlv0_rdy1, nlv0_rdy0} on i_next_load_valid so u_decode cofactors
        // o_load_wait wrt (i_ready, i_done_forward) in a single final 6-LUT.
        begin
            logic nlv0_aa, nlv0_d;
            nlv0_aa = !wb_flush && !a_redirect && a_a_load && !a_a_can_finish;
            nlv0_d  = !wb_flush && !a_redirect && !d_fault &&
                      ((d_kind==MEM||d_kind==BLOCK)?d_instruction[20]:d_kind==SWP||(d_kind==CP&&d_instruction[20]&&d_dest[0]!=15));
            next_load_valid = {d_valid ? nlv0_d : nlv0_aa, nlv0_aa};
        end
        if(wb_flush)begin forward_write=0;forward_load=0;end
    end
    // LATE_HOLD_STATIC: forward_write with A's record not entering M.
    // ACCEPT_STATIC: under u_execute's accept==1, space==1 guarantees that if
    // a_a_valid==1 then a_valid==1 && backend_ready==1, so u_execute's i_next_write
    // uses registered a_a_valid instead of combinational a_valid (a_wait).
    logic [1:0][1:0] forward_write_hold, forward_write_accept;
    (* keep *) logic [1:0][1:0][1:0] forward_write_hold_pair, forward_write_accept_pair;
    always_comb begin
        forward_write_hold_pair[0]      = fwh_df0_ff;
        forward_write_hold_pair[1][0]   = fwh_df1_ff[0];
        forward_write_hold_pair[1][1]   = (fwh_lr_mask_ff && !w_locked) ? 2'b00 : fwh_df1_ff[1];
        forward_write_accept_pair[0]    = fwh_df0_ff;
        forward_write_accept_pair[1][0] = fwa_run_en_ff ? (a_condition_pass ? a_pass_w0 : 2'b00) : fwh_df1_ff[0];
        forward_write_accept_pair[1][1] = (fwh_lr_mask_ff && !w_locked) ? 2'b00 : fwh_df1_ff[1];
        forward_write_hold   = done_forward_ex ? forward_write_hold_pair[1]   : forward_write_hold_pair[0];
        forward_write_accept = done_forward_ex ? forward_write_accept_pair[1] : forward_write_accept_pair[0];
    end
    assign wc=i_dc_reg_idx[39:0];
    assign train=w_train||a_btb_update;
    assign train_pc=w_train?w_train_pc:a_btb_pc;
    assign train_target=w_train?w_train_target:a_btb_target;
    assign train_thumb=w_train?w_train_thumb:a_btb_thumb;
    assign train_taken=w_train||a_btb_taken;
    assign train_hit=w_train?w_train_hit:a_btb_hit;
    assign train_state=w_train?w_train_state:a_btb_state;
    assign train_kind=w_train?w_train_kind:a_btb_kind;

    // Format beside M's registered address, never after S forwarding/ALU.
    always_comb begin
        input_record='0;
        input_record.valid=a_valid&&ex_rdy_rep[1];
        input_record.pc=a_pc;input_record.ins=a_instruction;input_record.kind=a_kind;
        input_record.pass=a_condition_pass;input_record.thumb=a_thumb;input_record.fault=a_fault;
        input_record.first=a_first;input_record.last=a_last;input_record.pc_write=a_pc_write;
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
        input_record.fcse_address=a_lookup_fcse_address;input_record.store_data=a_store_data;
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
        input_record.wb0_sel = (input_record.valid && (input_record.fiq || input_record.irq || input_record.fault ||
                                (input_record.pass && (input_record.kind==SWI || input_record.kind==UND)))) ? 2'd3 :
                               (input_record.kind==MSR && input_record.ins[22] &&
                                input_record.flags[4:0]!=5'h10 && input_record.flags[4:0]!=5'h1f) ? 2'd2 :
                               input_record.memory ? 2'd1 : 2'd0;
        input_record.ld=ld_of(input_record);input_record.sp=sp_of(input_record);
    end
    always_comb begin
        m_next=m;w_next=w;skid_next=skid;memory_state_next=memory_state;w_cls_next=w_cls;
            case(memory_state)
                RUN:if(done)begin m_next=input_record;w_next=m;w_cls_next=w_cls_of(m);end
                    else begin skid_next=input_record;memory_state_next=HOLD;end
                HOLD:if(done)begin
                    if(quick_reload)begin w_next=m;w_cls_next=w_cls_of(m);m_next=skid;skid_next.valid=0;skid_next.wb0_sel=2'd0;skid_next.writes=0;skid_next.load_writer=0;memory_state_next=RUN;end
                    else begin w_next.valid=0;w_next.writes=0;w_next.load_writer=0;memory_state_next=RELOAD0;end
                end
                RELOAD0:memory_state_next=RELOAD1;
                RELOAD1:begin w_next=m;w_cls_next=w_cls_of(m);m_next=skid;skid_next.valid=0;skid_next.wb0_sel=2'd0;skid_next.writes=0;memory_state_next=RUN;end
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
                m_next.wb0_sel=2'd0;w_next.wb0_sel=2'd0;skid_next.wb0_sel=2'd0;
                m_next.writes=0;w_next.writes=0;skid_next.writes=0;
                m_next.load_writer=0;w_next.load_writer=0;skid_next.load_writer=0;memory_state_next=RUN;

            end
    end
    // Capture the complete translation owner beside the existing cache
    // lookup ownership transitions. FCSE was applied when A entered M.
    // Cofactor check_ff.{w,m,skid} payload and rd/wr wrt (i_data_ack_fast, i_data_short_hit),
    // and select late input_record (a_lookup_fcse_address) in a single final 4-LUT on |d.
    function automatic logic [1:0] chk_wms_sel_of(
        input logic force_nw, input logic d_in,
        input memory_state_t ms, input logic qf_m
    );
        logic take_w;
        case (ms)
            RUN, HOLD:                    take_w = !force_nw && !d_in;
            RETRY0, RETRY1, SWAP0, SWAP1: take_w = !force_nw;
            default:                      take_w = 1'b0;
        endcase
        return take_w ? 2'd0 :
               (ms == RELOAD1 || (ms == HOLD && d_in && qf_m)) ? 2'd2 : 2'd1;
    endfunction
    logic chk_rd_base_d0, chk_rd_base_d1, chk_wr_base_d0, chk_wr_base_d1, chk_static_ok_w;
    (* keep *) logic [37:0] chk_wms_c0, chk_wms_c10, chk_wms_c11;
    (* keep *) logic        chk_rd_c0,  chk_rd_c10,  chk_rd_c11;
    (* keep *) logic        chk_wr_c0,  chk_wr_c10,  chk_wr_c11;
    always_comb begin
        logic chk_rd_d0, chk_rd_d1, chk_wr_d0, chk_wr_d1;
        next_check_record=(memory_state_next==HOLD||memory_state_next==RETRY1||memory_state_next==SWAP1)?w_next:m_next;
        next_check_enable=memory_state_next==RUN||memory_state_next==HOLD||memory_state_next==RELOAD1||memory_state_next==RETRY1||memory_state_next==SWAP1;
        chk_static_ok_w = !wb_flush && !(fill_ended && !late_done && w.valid && w.memory && (memory_state==RUN || memory_state==HOLD));
        case (memory_state)
            RUN, HOLD, RETRY0, SWAP0, RETRY1, SWAP1: begin
                chk_rd_d0 = w.valid && w.memory && !w.store;
                chk_wr_d0 = w.valid && w.memory &&  w.store;
            end
            RELOAD0: begin
                chk_rd_d0 = m.valid && m.memory && !m.store;
                chk_wr_d0 = m.valid && m.memory &&  m.store;
            end
            RELOAD1: begin
                chk_rd_d0 = skid.valid && skid.memory && !skid.store;
                chk_wr_d0 = skid.valid && skid.memory &&  skid.store;
            end
            default: begin
                chk_rd_d0 = 1'b0;
                chk_wr_d0 = 1'b0;
            end
        endcase
        case (memory_state)
            RUN: begin
                chk_rd_d1 = input_record.valid && input_record.memory && !input_record.store;
                chk_wr_d1 = input_record.valid && input_record.memory &&  input_record.store;
            end
            HOLD: begin
                chk_rd_d1 = qf_m_now && skid.valid && skid.memory && !skid.store;
                chk_wr_d1 = qf_m_now && skid.valid && skid.memory &&  skid.store;
            end
            RELOAD0: begin
                chk_rd_d1 = m.valid && m.memory && !m.store;
                chk_wr_d1 = m.valid && m.memory &&  m.store;
            end
            RELOAD1: begin
                chk_rd_d1 = skid.valid && skid.memory && !skid.store;
                chk_wr_d1 = skid.valid && skid.memory &&  skid.store;
            end
            RETRY1, SWAP1: begin
                chk_rd_d1 = w.valid && w.memory && !w.store;
                chk_wr_d1 = w.valid && w.memory &&  w.store;
            end
            default: begin
                chk_rd_d1 = 1'b0;
                chk_wr_d1 = 1'b0;
            end
        endcase
        chk_rd_base_d0 = chk_static_ok_w && chk_rd_d0;
        chk_rd_base_d1 = chk_static_ok_w && chk_rd_d1;
        chk_wr_base_d0 = chk_static_ok_w && chk_wr_d0;
        chk_wr_base_d1 = chk_static_ok_w && chk_wr_d1;
    end
    // Pre-factor request_live's w_next/memory_state_next terms ahead of late wb_redirect
    // so wb_redir_no_tms / wb_redir_need_tms / tm_short pack into 1 single 5-LUT on |d.
    (* keep *) wire req_live_base = (w_next.valid && w_next.memory &&
        !(w_next.fault || w_next.irq || w_next.fiq || (w_next.pass && (w_next.kind == SWI || w_next.kind == UND))) &&
        (memory_state_next == RUN || memory_state_next == HOLD)) &&
        !(i_data_fill_busy && !i_data_fill_busy_nxt && !i_data_fill_keep_nxt);
    (* keep *) wire req_rd_live_base = req_live_base && !w_next.store;
    (* keep *) wire req_wr_live_base = req_live_base &&  w_next.store;
    (* keep *) logic wb_redir_no_tms, wb_redir_need_tms;
    logic redir_no_tms_static;
    wire unused_next_chk = &{1'b0, next_check_record, next_check_enable, done_fwh};
    wire w_chk_usr  = w.user_access || (w.flags[4:0] == 5'h10);
    wire m_chk_usr  = m.user_access || (m.flags[4:0] == 5'h10);
    wire sk_chk_usr = skid.user_access || (skid.flags[4:0] == 5'h10);
    wire in_chk_usr = input_record.user_access || (input_record.flags[4:0] == 5'h10);
    wire [37:0] in_chk_pay = {input_record.fcse_address[31:2], !in_chk_usr, in_chk_usr, input_record.format};
    wire [37:0] sk_chk_pay = {skid.fcse_address[31:2],         !sk_chk_usr, sk_chk_usr, skid.format};
    wire [37:0] m_chk_pay  = {m.fcse_address[31:2],            !m_chk_usr,  m_chk_usr,  m.format};
    wire [37:0] w_chk_pay  = {w.fcse_address[31:2],            !w_chk_usr,  w_chk_usr,  w.format};
    function automatic logic calc_chk_rkill(
        input logic ack_f, input logic sh_hit,
        input logic req_c, input logic ld_c, input logic lerr_c, input logic lerr2_c, input logic err_f,
        input logic w_st_c, input logic dest0_pc_c, input logic w_pcl_c, input logic w_wait_c, input logic w_swp_c, input logic w_bwb_c
    );
        logic req_d, ret_d, r_err, fpc, def_k;
        req_d = (req_c && ack_f) || ld_c;
        ret_d = req_d && ld_c && lerr2_c;
        r_err = ld_c ? lerr_c : (req_c && ack_f && err_f);
        fpc   = w_pcl_c && sh_hit && !w_wait_c;
        def_k = req_d && !ret_d && !r_err && !w_st_c && ((dest0_pc_c && !fpc) || w_swp_c);
        return ret_d || def_k || (req_d && r_err && w_bwb_c);
    endfunction
    always_comb begin
        logic rk_0, rk_10, rk_11;
        logic [1:0] sel_0, sel_10, sel_11;
        rk_0   = calc_chk_rkill(1'b0, 1'b0, request_live, late_done, late_err, late_err2, i_data_err_fast, w.store, w_cls.dest0_pc, w_pc_load, w_waited, w_swp, w_blkwb);
        rk_10  = calc_chk_rkill(1'b1, 1'b0, request_live, late_done, late_err, late_err2, i_data_err_fast, w.store, w_cls.dest0_pc, w_pc_load, w_waited, w_swp, w_blkwb);
        rk_11  = calc_chk_rkill(1'b1, 1'b1, request_live, late_done, late_err, late_err2, i_data_err_fast, w.store, w_cls.dest0_pc, w_pc_load, w_waited, w_swp, w_blkwb);
        sel_0  = chk_wms_sel_of(!chk_static_ok_w || rk_0,  done_c0,  memory_state, qf_m_now);
        sel_10 = chk_wms_sel_of(!chk_static_ok_w || rk_10, done_c10, memory_state, qf_m_now);
        sel_11 = chk_wms_sel_of(!chk_static_ok_w || rk_11, done_c11, memory_state, qf_m_now);
        chk_wms_c0  = (sel_0  == 2'd2) ? sk_chk_pay : ((sel_0  == 2'd1) ? m_chk_pay : w_chk_pay);
        chk_wms_c10 = (sel_10 == 2'd2) ? sk_chk_pay : ((sel_10 == 2'd1) ? m_chk_pay : w_chk_pay);
        chk_wms_c11 = (sel_11 == 2'd2) ? sk_chk_pay : ((sel_11 == 2'd1) ? m_chk_pay : w_chk_pay);
        chk_rd_c0   = !i_reset && !rk_0  && (done_c0  ? chk_rd_base_d1 : chk_rd_base_d0);
        chk_rd_c10  = !i_reset && !rk_10 && (done_c10 ? chk_rd_base_d1 : chk_rd_base_d0);
        chk_rd_c11  = !i_reset && !rk_11 && (done_c11 ? chk_rd_base_d1 : chk_rd_base_d0);
        chk_wr_c0   = !i_reset && !rk_0  && (done_c0  ? chk_wr_base_d1 : chk_wr_base_d0);
        chk_wr_c10  = !i_reset && !rk_10 && (done_c10 ? chk_wr_base_d1 : chk_wr_base_d0);
        chk_wr_c11  = !i_reset && !rk_11 && (done_c11 ? chk_wr_base_d1 : chk_wr_base_d0);
    end
    (* keep *) wire [37:0] chk_wms_mux = !i_data_ack_fast ? chk_wms_c0 : (i_data_short_hit ? chk_wms_c11 : chk_wms_c10);
    (* keep, maxfan = 16 *) wire take_in_chk = state_is_run_rep[3] && done;
    (* keep *) wire [37:0] sel_chk_pay = take_in_chk ? in_chk_pay : chk_wms_mux;
    (* keep *) wire        chk_rd_d    = !i_data_ack_fast ? chk_rd_c0  : (i_data_short_hit ? chk_rd_c11  : chk_rd_c10);
    (* keep *) wire        chk_wr_d    = !i_data_ack_fast ? chk_wr_c0  : (i_data_short_hit ? chk_wr_c11  : chk_wr_c10);
    wire [31:2] sel_chk_adr  = sel_chk_pay[37:8];
    wire        sel_chk_nusr = sel_chk_pay[7];
    wire        sel_chk_usr  = sel_chk_pay[6];
    wire [5:0]  sel_chk_fmt  = sel_chk_pay[5:0];
    always_ff @(posedge i_clk) begin
        check_ff.address     <= {sel_chk_adr, 2'b0};
        check_ff.mode        <= {3'b100, sel_chk_nusr, sel_chk_nusr};
        check_ff.user_access <= sel_chk_usr;
        check_ff.format      <= sel_chk_fmt;
        check_ff.rd          <= chk_rd_d;
        check_ff.wr          <= chk_wr_d;
        request_live         <= !i_reset && req_live_base    && !wb_redir_no_tms && !(wb_redir_need_tms && tm_short);
        request_rd_live      <= !i_reset && req_rd_live_base && !wb_redir_no_tms && !(wb_redir_need_tms && tm_short);
        request_wr_live      <= !i_reset && req_wr_live_base && !wb_redir_no_tms && !(wb_redir_need_tms && tm_short);
    end
`ifndef SYNTHESIS
    always_ff @(posedge i_clk) if (!i_reset) begin
        assert (!(late_done && !w_waited))
            else $fatal(1, "arm925t_core: late_done without w_waited");
        assert (late_done == late_done_req)
            else $fatal(1, "arm925t_core: late_done != late_done_req");
        assert (fill_ended_ff == (fill_was_busy && !i_data_fill_busy && !i_data_fill_kept))
            else $fatal(1, "arm925t_core: fill_ended_ff mismatch");
        assert (chk_rd_d ==
                (next_check_enable && next_check_record.valid && next_check_record.memory && !next_check_record.store))
            else $fatal(1, "arm925t_core: check_ff.rd mismatch");
        assert (chk_wr_d ==
                (next_check_enable && next_check_record.valid && next_check_record.memory && next_check_record.store))
            else $fatal(1, "arm925t_core: check_ff.wr mismatch");
        assert (sel_chk_adr == next_check_record.fcse_address[31:2])
            else $fatal(1, "arm925t_core: check_ff.address mismatch");
        assert (sel_chk_usr == (next_check_record.user_access || next_check_record.flags[4:0] == 5'h10))
            else $fatal(1, "arm925t_core: check_ff.usr mismatch");
        assert (sel_chk_fmt == next_check_record.format)
            else $fatal(1, "arm925t_core: check_ff.format mismatch");
        assert (ex_rdy_rep[0] == backend_ready && fwa_run_en_ff == backend_ready)
            else $fatal(1, "arm925t_core: ex_rdy_rep mismatch");
        assert (wb_restore_ff == (memory_state == RESTORE))
            else $fatal(1, "arm925t_core: wb_restore_ff mismatch");
        assert (state_is_run_rep[0] == (memory_state == RUN))
            else $fatal(1, "arm925t_core: state_is_run_rep mismatch");
        assert (qf_rep[0] == ((memory_state == HOLD) && qf_m_now))
            else $fatal(1, "arm925t_core: qf_rep mismatch");
        assert (o_data_wb_re_stb == (!o_data_wb_we && o_data_wb_stb))
            else $fatal(1, "arm925t_core: o_data_wb_re_stb mismatch");
        assert (o_data_wb_we_stb == ( o_data_wb_we && o_data_wb_stb))
            else $fatal(1, "arm925t_core: o_data_wb_we_stb mismatch");
        assert (wb_redirect == (wb_complete && (wb_exception || w_serial || scalar_replay ||
                (return_event && (w_cls.ret_uncond || target_mismatch)) || (w.pass && w_swp))))
            else $fatal(1, "arm925t_core: wb_redirect Shannon mismatch");
        if (!wb_flush_ex && d_valid)
            for (int s = 0; s < 4; s++) if (d_tag_class[s][0] || d_tag_class[s][1])
                assert (d_forward_grant[s] == 5'b10000)
                    else $fatal(1, "arm925t_core: PC/PSR source matched M/W producer");
    end
`endif
    wire use_override_adr_nxt = (memory_state==RELOAD0||memory_state==RELOAD1||memory_state==HOLD||
                                 memory_state==RETRY0||memory_state==RETRY1||memory_state==SWAP0||memory_state==SWAP1);
    (* keep, maxfan = 16 *) wire use_ovr_adr_lo = (memory_state==RELOAD0||memory_state==RELOAD1||memory_state==HOLD||
                                                   memory_state==RETRY0||memory_state==RETRY1||memory_state==SWAP0||memory_state==SWAP1);
    (* keep *) wire [31:2] override_fcse_adr = memory_state==RELOAD0 ? m.fcse_address[31:2] :
                                               forward_adv0_rep[3]   ? skid.fcse_address[31:2] :
                                               w.fcse_address[31:2];
    (* keep, maxfan = 4 *) wire [31:14] lookup_fcse_hi = use_override_adr_nxt ? override_fcse_adr[31:14] : a_lookup_fcse_address[31:14];
    (* keep, maxfan = 8 *) wire [13:2] lookup_fcse_lo = use_ovr_adr_lo ? override_fcse_adr[13:2] : a_lookup_fcse_address[13:2];
    assign o_data_wb_adr_nxt={lookup_fcse_hi,lookup_fcse_lo,2'b0};
    assign o_data_wb_adr_check=check_ff.address;
    assign o_data_wb_adr={w.fcse_address[31:2],2'b0};
    assign o_data_wb_re_check=check_ff.rd&&!wb_flush_chk;
    assign o_data_wb_we_check=check_ff.wr&&!wb_flush_chk;
    assign o_data_wb_ldfmt_check=check_ff.format;
    assign o_mem_cpsr=check_ff.mode;
    assign o_mem_translate=check_ff.user_access;
    assign o_data_wb_swp=w_swp;
    assign o_data_wb_cyc=request;assign o_data_wb_stb=request;assign o_data_wb_we=w.store;
    assign o_data_wb_re_stb=request_rd_live&&!late_done_req;
    assign o_data_wb_we_stb=request_wr_live&&!late_done_req;
    assign o_data_wb_dat=w.store_data;assign o_data_wb_sel=w.sel;
    assign o_data_wb_va=w.address;assign o_data_wb_ldfmt=w.format;
    assign o_data_wb_align_fault=w.align_fault;
    assign o_dc_reg_idx_bin=w.dest[0];assign o_dc_reg_idx=w_load_select;
    assign o_data_stall=0;
    wire f_pred_zero_hi    = (f_pred_launch_pc[31:25]    == 7'd0);
    wire f_nonpred_zero_hi = (f_nonpred_launch_pc[31:25] == 7'd0);
    (* keep *) wire [6:0] f_pred_fcse_hi    = f_pred_zero_hi    ? o_pid[6:0] : f_pred_launch_pc[31:25];
    (* keep *) wire [6:0] f_nonpred_fcse_hi = f_nonpred_zero_hi ? o_pid[6:0] : f_nonpred_launch_pc[31:25];
    assign o_instr_wb_adr_nxt = {f_use_pred_launch ? f_pred_fcse_hi : f_nonpred_fcse_hi, f_address_nxt[24:0]};
    wire unused_f_adr_nxt = &{1'b0, f_address_nxt[31:25], f_pred_launch_pc[24:0], f_nonpred_launch_pc[24:0], f_address, fv_cof_in0[18:16], fv_cof_in0[1:0], fv_cof_in1[16]};
    // Pre-register (f1.pc[31:25] == 7'd0) alongside f1.pc so ic_fcse_hi takes 1 single 3-LUT.
    (* preserve, dont_retime *) logic [3:0] f1_zero_hi_rep;
    (* keep *) logic [3:0] f1_zero_hi_d;
    always_comb for (int r = 0; r < 4; r++)
        f1_zero_hi_d[r] = i_reset ? 1'b1 : (!o_code_stall ? (f_use_pred_launch ? f_pred_zero_hi : f_nonpred_zero_hi) : f1_zero_hi_rep[r]);
    (* keep, maxfan = 6 *) logic [6:0] ic_fcse_hi;
    always_comb for (int b = 0; b < 7; b++)
        ic_fcse_hi[b] = f1_zero_hi_rep[b / 2] ? o_pid[b] : f_address_check[25 + b];
    assign o_instr_wb_adr_check={ic_fcse_hi, f_address_check[24:0]};
    always_ff @(posedge i_clk) begin
        f1_zero_hi_rep <= f1_zero_hi_d;
        if (i_reset) f2_fcse_adr_ff <= 32'd0;
        else if (!o_code_stall) f2_fcse_adr_ff <= o_instr_wb_adr_check;
    end
    assign o_instr_wb_adr=f2_fcse_adr_ff;assign o_instr_wb_cyc=o_instr_wb_stb;
`ifndef SYNTHESIS
    always_ff @(posedge i_clk) if (!i_reset) begin
        assert (f1_zero_hi_rep[0] == (f_address_check[31:25] == 7'd0)) else $fatal(1, "arm925t_core: f1_zero_hi_rep mismatch");
        if (o_instr_wb_stb) assert (o_instr_wb_adr == fcse(f_address)) else $fatal(1, "arm925t_core: f2_fcse_adr_ff mismatch");
    end
`endif
    assign o_instr_wb_we=0;assign o_instr_wb_sel=15;assign o_cpsr=cpsr[CPSR_MODE:0];

    assign w_serial=w_cls.serial;
    assign w_exception=w_cls.exc;
    assign cp_request=w.valid&&w_cp&&!w_exception&&(cp_read||(!i_dc_lock_any&&!i_data_fill_busy))&&!wb_flush;
    // REQ_FF: the request, less W's flush and a fill's end, as one register.
    // REG_DONE: a non-fast acknowledge waits in late_done for one clock;
    // the request is withdrawn from the cache in that clock.
    // i_data_err_fast (unc_err_fast_ff) asserts only in UNC_DONE where i_data_ack_fast==1,
    // so resp_err and (request_done && resp_err) depend purely on registered flops.
    assign request=request_live&&!late_done_req;
    wire ack_now=request&&i_data_ack_fast;
    assign request_done=ack_now||late_done;
    assign resp_err=(late_done ? late_err : (request && i_data_err_fast));
    assign resp_err2=late_done&&late_err2;
    assign resp_dat=late_done?late_dat:i_data_wb_dat;
    assign retry=request_done&&resp_err2;
`ifndef SYNTHESIS
    always_ff @(posedge i_clk) if (!i_reset) begin
        assert (!(late_done && !w_waited))
            else $fatal(1, "arm925t_core: late_done without w_waited");
        assert (late_done == late_done_req)
            else $fatal(1, "arm925t_core: late_done != late_done_req");
        assert (fill_ended_ff == (fill_was_busy && !i_data_fill_busy && !i_data_fill_kept))
            else $fatal(1, "arm925t_core: fill_ended_ff mismatch");
        assert (resp_err == (late_done ? late_err : (ack_now && i_data_err_fast)))
            else $fatal(1, "arm925t_core: resp_err fast mismatch");
        assert ((request_done && resp_err) == resp_err)
            else $fatal(1, "arm925t_core: request_done && resp_err mismatch");
    end
`endif
    always_ff @(posedge i_clk)begin
        logic ld_nxt;
        ld_nxt=!i_reset&&request&&(i_data_wb_ack||i_data_wb_err)&&!i_data_ack_fast;
        late_done<=ld_nxt;late_done_req<=ld_nxt;
        late_err<=i_data_wb_err;late_err2<=i_dcache_err2;late_dat<=i_data_wb_dat;
    end
    // A first-pass PC hit is already permission-qualified and formatted in
    // the M/W short-response register. Retire it once here; W's registered
    // recovery owns any redirect. Miss/hold/retry/SWP still use LOAD_RETURN.
    assign defer_load=request_done&&!retry&&!resp_err&&!w.store&&((w_cls.dest0_pc&&!fast_pc_hit_cc)||w_swp);
    (* keep *) wire load_use_short_ret = !(memory_state==LOAD_RETURN || swap_write) && w_pc_load && !w_waited && i_data_short_hit;
    (* keep *) wire [31:0] load_data_base = (memory_state==LOAD_RETURN || swap_write) ? saved_load : resp_dat;
    assign load_data = load_use_short_ret ? i_data_short_data : load_data_base;
    (* keep, maxfan = 8 *) wire wb_use_short_dec = w.memory && !(memory_state==LOAD_RETURN || swap_write) && w_pc_load && !w_waited && i_data_short_hit;
    (* keep, maxfan = 8 *) wire wb_use_short_rf  = w.memory && !(memory_state==LOAD_RETURN || swap_write) && w_pc_load && !w_waited && i_data_short_hit;
    (* keep *) wire [31:0] wb_data1_base = !w.memory ? w.result[1] : load_data_base;
    // A retiring PC load either owns its saved deferred word or is a
    // first-pass short hit. The live slow-response formatter is never
    // consumed by a retiring redirect; keep it out of the target compare.
    wire [31:0] pc_load_data=(memory_state==LOAD_RETURN||swap_write)?saved_load:i_data_short_data;
    // Pre-register W's base port-0 tag and data at M->W so W's MSR/memory/exception
    // muxes don't sit on the critical w -> held_data_a register-file capture path.
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic [31:0] psr_mask_of(input record_t r);
        logic [31:0] pm;
        pm={{8{r.ins[19]}},{8{r.ins[18]}},{8{r.ins[17]}},{8{r.ins[16]}}}&32'hf00000ff;
        if(!r.ins[22])begin pm[5]=0;if(r.flags[4:0]==5'h10)pm[27:0]=0;end
        return pm;
    endfunction
    function automatic logic [5:0] wb_tag0_of(input record_t r);
        logic [5:0] t;
        t=r.writes[0]?r.dest[0]:6'd16;
        if(r.memory)t=r.writes[1]?r.dest[1]:6'd16;
        if(r.kind==MSR&&r.ins[22]&&r.flags[4:0]!=5'h10&&r.flags[4:0]!=5'h1f)t=r.spsr_tag;
        return t;
    endfunction
    function automatic logic [31:0] wb_data0_of(input record_t r);
        logic [31:0] pm;
        pm=psr_mask_of(r);
        case (r.wb0_sel)
            2'd1: return r.result[1];
            2'd2: return (r.saved_psr & ~pm) | (r.psr_source & pm);
            2'd3: return r.pc + 32'd4;
            default: return r.result[0];
        endcase
    endfunction
    function automatic logic [31:0] wb_flags_of(input record_t r);
        logic [31:0] f, pm;
        f=r.next_flags;
        pm=psr_mask_of(r);
        if(r.memory&&r.kind==BLOCK&&r.ins[22]&&r.ins[20]&&r.dest[0]==15)f=r.saved_psr&32'hf00000ff;
        if(r.kind==BX&&r.pass)f[5]=r.resolved_thumb;
        if(r.kind==DP&&r.pc_write&&r.ins[20])f=r.saved_psr&32'hf00000ff;
        if(r.kind==MSR&&!r.ins[22])f=(r.flags&~pm)|(r.psr_source&pm);
        return f;
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    (* preserve, dont_retime *) logic [5:0]  w_wb_tag0_base;
    (* preserve, dont_retime *) logic [31:0] w_wb_data0_base;
    (* preserve, dont_retime *) logic [31:0] w_wb_flags_base;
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
    assign rf_class=wb_restore_ff?6'd0:{rf_static_class,(memory_state==ABORT)||resp_err};
    assign wb_restore=wb_restore_ff;
    function automatic logic calc_tm_word(
        input logic [31:0] pred_t,
        input logic [31:0] word,
        input logic        dest0_pc,
        input logic        l4_en,
        input logic        flag_t
    );
        logic th;
        th = (dest0_pc && !l4_en) ? word[0] : flag_t;
        return (pred_t[31:2] != word[31:2]) || (pred_t[1] != (th && word[1])) || (pred_t[0] != th);
    endfunction
    // REDIRECT_EQ: w.result[0], w.address, and saved_load equality vs w.pred_target are
    // pre-registered; i_data_short_data uses a flat 1D (* keep *) 2-LUT balanced tree.
    (* keep *) logic [9:0] short_eq_g;
    (* keep *) logic [1:0] short_eq_h;
    (* keep *) logic tm_short, tm_nonmem;
    wire tm_saved = tm_saved_ff;
    logic target_mismatch;
    always_comb begin
        logic th_short, th_nonmem, r1_nonmem;
        for (int g = 0; g < 10; g++) begin
            short_eq_g[g] = (w.pred_target[2 + 3*g +: 3] == i_data_short_data[2 + 3*g +: 3]);
        end
        short_eq_h[0] = &short_eq_g[4:0]; short_eq_h[1] = &short_eq_g[9:5];
        th_short  = (w_cls.dest0_pc && !l4_enable) ? i_data_short_data[0] : w_wb_flags_base[5];
        th_nonmem = w_wb_flags_base[5];
        r1_nonmem = (w.kind == SUFFIX) ? w.address[1] : w.result[0][1];
        tm_short  = !(&short_eq_h) || (w.pred_target[1] != (th_short  && i_data_short_data[1])) || (w.pred_target[0] != th_short);
        tm_nonmem = !(w.kind == SUFFIX ? w_addr_eq_pred_hi : w_res0_eq_pred_hi) ||
                    (w.pred_target[1] != (th_nonmem && r1_nonmem)) || (w.pred_target[0] != th_nonmem);
    end
`ifndef SYNTHESIS
    always_ff @(posedge i_clk) if (!i_reset && w.valid && return_event && w.memory && (memory_state==LOAD_RETURN || swap_write))
        assert (tm_saved_ff == calc_tm_word(w.pred_target, saved_load, w_cls.dest0_pc, l4_enable, w_wb_flags_base[5]))
            else $fatal(1, "arm925t_core: tm_saved_ff mismatch");
`endif
    logic wb_valid_rf, wb_dabt_rf;
    logic wb_fiq_rf, wb_irq_rf, wb_pabt_rf, wb_swi_rf, wb_und_rf;
    logic wb_valid_dec;
    always_comb begin
        logic wb_exc_rf, wb_dabt_dec, wb_exc_dec;
        wb_complete=complete_class[0];
        wb_dabt=wb_complete&&(memory_state==ABORT||resp_err);
        wb_fiq=wb_complete&&!wb_dabt&&w.fiq;
        wb_irq=wb_complete&&!wb_dabt&&!wb_fiq&&w.irq;
        wb_pabt=wb_complete&&!wb_dabt&&!wb_fiq&&!wb_irq&&w.fault;
        wb_swi=wb_complete&&!wb_dabt&&!wb_fiq&&!wb_irq&&!wb_pabt&&w.pass&&w.kind==SWI;
        wb_und=wb_complete&&!wb_dabt&&!wb_fiq&&!wb_irq&&!wb_pabt&&!wb_swi&&w.pass&&w.kind==UND;
        wb_exception=wb_dabt||wb_fiq||wb_irq||wb_pabt||wb_swi||wb_und;
        wb_valid=(wb_complete&&w.pass&&!wb_exception)||wb_restore;
        wb_dabt_dec=complete_class_dec&&(memory_state==ABORT||resp_err);
        wb_exc_dec=wb_dabt_dec||(complete_class_dec&&(w.fiq||w.irq||w.fault||(w.pass&&(w.kind==SWI||w.kind==UND))));
        wb_valid_dec=(complete_class_dec&&w.pass&&!wb_exc_dec)||wb_restore;
        wb_dabt_rf=complete_class_rf&&(memory_state==ABORT||resp_err);
        wb_fiq_rf=complete_class_rf&&!wb_dabt_rf&&w.fiq;
        wb_irq_rf=complete_class_rf&&!wb_dabt_rf&&!wb_fiq_rf&&w.irq;
        wb_pabt_rf=complete_class_rf&&!wb_dabt_rf&&!wb_fiq_rf&&!wb_irq_rf&&w.fault;
        wb_swi_rf=complete_class_rf&&!wb_dabt_rf&&!wb_fiq_rf&&!wb_irq_rf&&!wb_pabt_rf&&w.pass&&w.kind==SWI;
        wb_und_rf=complete_class_rf&&!wb_dabt_rf&&!wb_fiq_rf&&!wb_irq_rf&&!wb_pabt_rf&&!wb_swi_rf&&w.pass&&w.kind==UND;
        wb_exc_rf=wb_dabt_rf||wb_fiq_rf||wb_irq_rf||wb_pabt_rf||wb_swi_rf||wb_und_rf;
        wb_valid_rf=(complete_class_rf&&w.pass&&!wb_exc_rf)||wb_restore;
        wb_cfail=wb_complete&&!w.pass&&!wb_exception;
        wb_last=w.last&&!wb_restore;
        wb_flags=w_wb_flags_base;wb_tag0=w_wb_tag0_base;
        wb_data0=w_wb_data0_base;wb_tag1=w.dest[1];wb_pair=w.writes[1];wb_pair_rf=w.writes[1];
        if(w.memory)begin
            wb_pair=!w.store||w.kind==SWP;wb_pair_rf=!w.store||w.kind==SWP;wb_tag1=w.dest[0];
        end
        wb_data1=wb_use_short_dec ? i_data_short_data : wb_data1_base;
        if(w.kind==CP&&w.pass)wb_flags[31:28]=cp_flags;
        if(|rf_class)wb_pair=0;
        if(wb_restore)begin wb_tag0=w.dest[1];wb_data0=w.original_base;wb_pair=0;wb_pair_rf=0;wb_flags=w.flags;end
        return_event=w.pass&&(w.pc_write||(w.memory&&!w.store&&w_cls.dest0_pc));
        return_target=w.memory?pc_load_data:w.kind==SUFFIX?w.address:w.result[0];
        return_thumb=wb_flags[5];
        if(w.memory&&w_cls.dest0_pc&&!l4_enable)return_thumb=return_target[0];
        return_target=return_thumb?{return_target[31:1],1'b0}:{return_target[31:2],2'b0};
        target_mismatch = !w.memory ? tm_nonmem :
            ((memory_state==LOAD_RETURN||swap_write) ? tm_saved : tm_short);
        return_kind=w_cls.return_kind;
        wb_redir_no_tms = wb_complete && redir_no_tms_static;
        wb_redir_need_tms = wb_complete && return_event && !w_cls.ret_uncond && w.memory && !(memory_state==LOAD_RETURN || swap_write);
        wb_redirect = wb_redir_no_tms || (wb_redir_need_tms && tm_short);
    end

    // Cofactor wb_flush_d[0..6] directly wrt (i_data_ack_fast, i_data_short_hit)
    // in 1 single 5-input half-ALM LUT per flop (bypassing complete_class[0] -> wb_redir_no_tms).
    wire redir_tms_gate = return_event && !w_cls.ret_uncond && w.memory && !(memory_state==LOAD_RETURN || swap_write);
    (* keep *) wire wb_redir_cond = redir_no_tms_static || (redir_tms_gate && tm_short);
    (* keep *) wire fl_c0  = !i_reset && cc_c0  && wb_redir_cond;
    (* keep *) wire fl_c10 = !i_reset && cc_c10 && wb_redir_cond;
    (* keep *) wire fl_c11 = !i_reset && cc_c11 && wb_redir_cond;
    (* keep *) logic [6:0] wb_flush_d;
    always_comb for (int k = 0; k < 7; k++)
        wb_flush_d[k] = !i_data_ack_fast ? fl_c0 : (i_data_short_hit ? fl_c11 : fl_c10);

    wire qf_m_now = !(m.valid&&m.memory)&&!(skid.valid&&skid.memory);
    (* keep *) wire move_c0  = forward_adv0_rep[3] || ((state_is_run_rep[3] || qf_rep[3]) && done_c0);
    (* keep *) wire move_c10 = forward_adv0_rep[3] || ((state_is_run_rep[3] || qf_rep[3]) && done_c10);
    (* keep *) wire move_c11 = forward_adv0_rep[3] || ((state_is_run_rep[3] || qf_rep[3]) && done_c11);
    (* keep, maxfan = 12 *) wire w_wb_move_base = !i_data_ack_fast ? move_c0 : (i_data_short_hit ? move_c11 : move_c10);
    (* keep, maxfan = 12 *) wire w_wb_move_agu  = !i_data_ack_fast ? move_c0 : (i_data_short_hit ? move_c11 : move_c10);
    (* keep, maxfan = 12 *) wire w_wb_move_rot  = !i_data_ack_fast ? move_c0 : (i_data_short_hit ? move_c11 : move_c10);
    (* keep *) wire [31:0] m_wb_data0_nxt = wb_data0_of(m);
    (* keep *) wire [31:0] m_wb_flags_nxt = wb_flags_of(m);
    (* keep *) wire        m_res0_eq_pred = (m.result[0][31:2] == m.pred_target[31:2]);
    (* keep *) wire        m_addr_eq_pred = (m.address[31:2]   == m.pred_target[31:2]);
    // 3-input half-ALM final muxes on m_*_ff and m.result guarantee 2-per-ALM |d packing
    // (avoiding 6-LUT half-ALM exhaustion that previously pushed half the flops onto |asdata).
    (* keep *) wire [1:0][31:0] m_hold_d0 = forward_adv0_rep[1] ? skid.result : m.result;
    (* keep *) wire [1:0][31:0] m_sk_d1   = (qf_rep[1] || forward_adv0_rep[1]) ? skid.result : m.result;
    (* keep *) wire [1:0][31:0] m_hold_d1 = state_is_run_rep[1] ? input_record.result : m_sk_d1;
    (* keep, maxfan = 12 *) wire take_in_sk = state_is_run_rep[2] && !done_mlo;
    (* keep *) logic [31:0] m_alu_agu_nxt, m_res1_agu_nxt, m_rot0_nxt, m_rot1_nxt;
    (* keep *) logic [1:0][31:0] m_res_reg_nxt;
    always_comb for (int g = 0; g < 2; g++) begin
        m_alu_agu_nxt[g*16 +: 16]    = done_mlo_a[g] ? m_hold_d1[0][g*16 +: 16] : m_hold_d0[0][g*16 +: 16];
        m_res1_agu_nxt[g*16 +: 16]   = done_mlo_a[g] ? m_hold_d1[1][g*16 +: 16] : m_hold_d0[1][g*16 +: 16];
        m_rot0_nxt[g*16 +: 16]       = done_mlo_r[g] ? m_hold_d1[0][g*16 +: 16] : m_hold_d0[0][g*16 +: 16];
        m_rot1_nxt[g*16 +: 16]       = done_mlo_r[g] ? m_hold_d1[1][g*16 +: 16] : m_hold_d0[1][g*16 +: 16];
        m_res_reg_nxt[0][g*16 +: 16] = done_mlo_m[g] ? m_hold_d1[0][g*16 +: 16] : m_hold_d0[0][g*16 +: 16];
        m_res_reg_nxt[1][g*16 +: 16] = done_mlo_m[g] ? m_hold_d1[1][g*16 +: 16] : m_hold_d0[1][g*16 +: 16];
    end
    wire [1:0][31:0] sk_res_reg_nxt = take_in_sk ? input_record.result : skid.result;
    // Put late input_record.next_flags (o_cpsr_next) on the outermost 4-input half-ALM mux
    // so ALU flags enter only 1 LUT right on m[431:428]|d instead of 2 serial LUTs.
    (* keep *) wire [3:0] m_nf_keep = (done_mlo_m[1] ? (qf_rep[2] || forward_adv0_rep[2]) : forward_adv0_rep[2]) ?
                                      skid.next_flags[31:28] : m.next_flags[31:28];
    (* keep *) wire [3:0] m_nf_nxt  = (state_is_run_rep[2] && done_mlo_m[1]) ? input_record.next_flags[31:28] : m_nf_keep;
    (* keep *) wire [3:0] sk_nf_nxt = take_in_sk ? input_record.next_flags[31:28] : skid.next_flags[31:28];
    (* keep *) wire [31:0] m_fcse_keep = (done_mlo_m[0] ? (qf_rep[2] || forward_adv0_rep[2]) : forward_adv0_rep[2]) ?
                                         skid.fcse_address : m.fcse_address;
    (* keep *) wire [31:0] m_fcse_nxt  = (state_is_run_rep[2] && done_mlo_m[0]) ? input_record.fcse_address : m_fcse_keep;
    (* keep *) wire [31:0] sk_fcse_nxt = take_in_sk ? input_record.fcse_address : skid.fcse_address;
    // Cofactor w_wb_tag0_base wrt done_wbm with i_reset folded in (1 3-LUT on |d).
    wire [5:0] m_wb_tag0_nxt = m.valid ? wb_tag0_of(m) : 6'd16;
    (* keep *) wire [5:0] w_wb_tag0_d0 = (i_reset || wb_flush) ? 6'd16 :
                                         (forward_adv0_rep[3] ? m_wb_tag0_nxt : (w.valid ? w_wb_tag0_base : 6'd16));
    (* keep *) wire [5:0] w_wb_tag0_d1 = (i_reset || wb_flush) ? 6'd16 :
                                         ((state_is_run_rep[3] || forward_adv0_rep[3] || qf_rep[3]) ? m_wb_tag0_nxt :
                                          ((memory_state == HOLD || (memory_state == LOAD_RETURN && !w_locked && !w_cls.swp) || memory_state == ABORT || !w.valid) ? 6'd16 : w_wb_tag0_base));
    (* keep *) wire [5:0]  w_wb_tag0_d  = done_wbm      ? w_wb_tag0_d1   : w_wb_tag0_d0;
    (* keep *) wire [31:0] w_wb_data0_d = w_wb_move_base ? m_wb_data0_nxt : w_wb_data0_base;
    (* keep *) wire [31:0] w_wb_flags_d = w_wb_move_base ? m_wb_flags_nxt : w_wb_flags_base;
    (* keep *) wire [31:0] w_alu_agu_d  = w_wb_move_agu  ? m.result[0]    : w_alu_agu_ff;
    (* keep *) wire [31:0] w_res1_agu_d = w_wb_move_agu  ? m.result[1]    : w_res1_agu_ff;
    (* keep *) wire [31:0] w_rot_d      = w_wb_move_rot  ? m.result[0]    : w_rot_ff;
    (* keep *) wire [31:0] w_rot1_d     = w_wb_move_rot  ? m.result[1]    : w_rot1_ff;
    // Use pre-registered state_is_run_rep / qf_rep / forward_adv0_rep + 2-LUT cofactored
    // done_wbm and distinct preserved flush flops so none of the 9 w_load_* flops share |asdata.
    wire [4:0] w_lw_fl_vec = {wb_flush_blnk, wb_flush_btgt, wb_flush_ex, wb_flush_dec, wb_flush};
    (* keep *) logic [8:0] w_lw_all_nxt;
    always_comb for (int k = 0; k < 9; k++) begin
        logic fl_k, lw0_k, lw1_k;
        fl_k  = w_lw_fl_vec[k % 5];
        lw0_k = !i_reset && !fl_k && (forward_adv0_rep[k % 4] ? m.load_writer : w.load_writer);
        lw1_k = !i_reset && !fl_k &&
            ((state_is_run_rep[k % 4] || qf_rep[k % 4] || forward_adv0_rep[k % 4]) ? m.load_writer :
             ((memory_state == HOLD || (memory_state == LOAD_RETURN && !w_locked && !w_cls.swp) || memory_state == ABORT) ? 1'b0 : w.load_writer));
        w_lw_all_nxt[k] = done_wbm ? lw1_k : lw0_k;
    end
    wire w_load_owner_nxt         = w_lw_all_nxt[0];
    wire [3:0] w_load_mw_sel_nxt  = w_lw_all_nxt[4:1];
    wire [3:0] w_load_rot_sel_nxt = w_lw_all_nxt[8:5];
    (* keep *) wire wb_restore_nxt = !i_reset && !wb_flush && resp_err && w_blkwb;
    // Hoist redir_no_tms_static above wb_redir_no_tms for clean single-pass elaboration.
    assign redir_no_tms_static =
        (memory_state == ABORT || resp_err || w_exception) || w_serial || scalar_replay ||
        (return_event && (w_cls.ret_uncond || (!w.memory ? tm_nonmem : ((memory_state==LOAD_RETURN||swap_write) ? tm_saved : 1'b0)))) ||
        (w.pass && w_swp);
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic [18:0] calc_fwh_cof(
        input logic ack_f, input logic sh_hit, input logic redir_stat,
        input memory_state_t ms_cur,
        input logic qf_cur, fill_end_cur,
        input logic req_cur, ld_cur, lerr_cur, lerr2_cur, err_f_cur,
        input logic w_store_i, w_pcl_k, w_wait_k, w_bwb_k, dest0_pc_k,
        input logic flush_cur, locked_cur,
        input logic cc_val, input logic d_val,
        input logic w_v, w_mem, w_swp_k, w_lw_i, input logic [1:0] w_wr_i,
        input logic m_v, m_mem, m_swp_k, m_lw_i, input logic [1:0] m_wr_i,
        input logic sk_v, sk_mem, sk_lw_i,       input logic [1:0] sk_wr_i,
        input logic in_v, in_mem, in_lw_i,       input logic [1:0] in_wr_i
    );
        memory_state_t ms_n;
        logic wn_v, wn_mem, wn_swp, wn_lw, mn_v, mn_mem, mn_lw, sn_v, sn_mem, sn_lw;
        logic [1:0] wn_wr, mn_wr, sn_wr, w_mw, m_mw, s_mw;
        logic qf_n, lr_m, run_e, req_d, ret_c, r_err, fpc, def_c, rest_c, ms_kill, qf_rh;
        logic [1:0][1:0] fh0, fh1;
        logic [1:0]      fp0, fp1;
        logic [13:0]     pay14;
        req_d   = (req_cur && ack_f) || ld_cur;
        ret_c   = req_d && ld_cur && lerr2_cur;
        r_err   = ld_cur ? lerr_cur : (req_cur && ack_f && err_f_cur);
        fpc     = w_pcl_k && sh_hit && !w_wait_k;
        def_c   = req_d && !ret_c && !r_err && !w_store_i && ((dest0_pc_k && !fpc) || w_swp_k);
        rest_c  = req_d && r_err && w_bwb_k;
        ms_kill = ret_c || (fill_end_cur && !ld_cur && w_v && w_mem && (ms_cur==RUN || ms_cur==HOLD)) || def_c || rest_c;
        qf_rh   = (ms_cur==HOLD && qf_cur) || (ms_cur==RUN && !(m_v && m_mem) && !(in_v && in_mem));
        ms_n=ms_cur;
        wn_v=w_v; wn_mem=w_mem; wn_swp=w_swp_k; wn_lw=w_lw_i; wn_wr=w_wr_i;
        mn_v=m_v; mn_mem=m_mem; mn_lw=m_lw_i;   mn_wr=m_wr_i;
        sn_v=sk_v; sn_mem=sk_mem; sn_lw=sk_lw_i; sn_wr=sk_wr_i;
        case(ms_cur)
            RUN: if(d_val)begin mn_v=in_v;mn_mem=in_mem;mn_lw=in_lw_i;mn_wr=in_wr_i; wn_v=m_v;wn_mem=m_mem;wn_swp=m_swp_k;wn_lw=m_lw_i;wn_wr=m_wr_i; end
                 else begin sn_v=in_v;sn_mem=in_mem;sn_lw=in_lw_i;sn_wr=in_wr_i; ms_n=HOLD; end
            HOLD: if(d_val)begin
                if(qf_cur)begin wn_v=m_v;wn_mem=m_mem;wn_swp=m_swp_k;wn_lw=m_lw_i;wn_wr=m_wr_i; mn_v=sk_v;mn_mem=sk_mem;mn_lw=sk_lw_i;mn_wr=sk_wr_i; sn_v=0;sn_wr=0;sn_lw=0;ms_n=RUN; end
                else begin wn_v=0;wn_wr=0;wn_lw=0;ms_n=RELOAD0; end
            end
            RELOAD0: ms_n=RELOAD1;
            RELOAD1: begin wn_v=m_v;wn_mem=m_mem;wn_swp=m_swp_k;wn_lw=m_lw_i;wn_wr=m_wr_i; mn_v=sk_v;mn_mem=sk_mem;mn_lw=sk_lw_i;mn_wr=sk_wr_i; sn_v=0;sn_wr=0;ms_n=RUN; end
            RETRY0: ms_n=RETRY1;
            RETRY1: ms_n=HOLD;
            LOAD_RETURN: if(!locked_cur)begin
                if(w_swp_k) ms_n=SWAP0;
                else if(d_val) begin wn_v=0;wn_wr=0;wn_lw=0;ms_n=RELOAD0; end
            end
            SWAP0: ms_n=SWAP1;
            SWAP1: ms_n=HOLD;
            RESTORE: ms_n=ABORT;
            ABORT: if(d_val) begin wn_v=0;wn_wr=0;wn_lw=0;ms_n=RELOAD0; end
            default: ms_n=RUN;
        endcase
        if(ret_c||(fill_end_cur&&!ld_cur&&w_v&&w_mem&&(ms_cur==RUN||ms_cur==HOLD))) ms_n=RETRY0;
        if(def_c)  ms_n=LOAD_RETURN;
        if(rest_c) ms_n=RESTORE;
        if(flush_cur) begin mn_v=0;wn_v=0;sn_v=0; mn_wr=0;wn_wr=0;sn_wr=0; mn_lw=0;wn_lw=0;sn_lw=0; ms_n=RUN; end
        w_mw = wn_wr | {1'b0, wn_lw};
        m_mw = mn_wr | {1'b0, mn_lw};
        s_mw = sn_wr | {1'b0, sn_lw};
        qf_n = !flush_cur && !ms_kill && ((ms_cur==RETRY1 || ms_cur==SWAP1) ? qf_cur : (!d_val && qf_rh));
        lr_m = (ms_n==LOAD_RETURN) && !wn_swp;
        run_e= flush_cur || (!ms_kill && (d_val ? (ms_cur==RUN || ms_cur==RELOAD1 || (ms_cur==HOLD && qf_cur)) : (ms_cur==RELOAD1)));
        fh0  = (ms_n==RELOAD1) ? {m_mw, s_mw} : {w_mw, m_mw};
        fp0  = (ms_n==RELOAD1) ? {mn_lw, sn_lw} : {wn_lw, mn_lw};
        fh1  = {w_mw, m_mw};
        fp1  = {wn_lw, mn_lw};
        if (run_e) begin fh1 = {m_mw, 2'b00}; fp1 = {mn_lw, 1'b0}; end
        if (ms_n==RELOAD1 || qf_n) begin fh1 = {m_mw, s_mw}; fp1 = {mn_lw, sn_lw}; end
        if ((ms_n==HOLD && !qf_n) || (ms_n==ABORT)) begin fh1[1] = 2'b00; fp1[1] = 1'b0; end
        pay14 = (cc_val && redir_stat) ? 14'd0 : {fh0, fh1, fp0, fp1, lr_m, run_e};
        return {run_e, (ms_n==RELOAD1 || ms_n==HOLD), (ms_n==RELOAD1), (run_e || (ms_n==RELOAD1) || qf_n), qf_n, pay14};
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    // Cofactor calc_fwh_cof wrt BOTH (i_data_ack_fast, i_data_short_hit) AND late a_valid
    // so o_hit_ok_short -> a_load_hit_v -> a_valid selects only at the final 5-input LUT.
    wire in_raw_lw = ((a_memory && !a_store) || (a_kind == CP && a_instruction[20] && a_condition_pass)) && a_dest[0] != 15;
    wire [1:0] in_raw_wr = {a_write[1] && !(a_kind == MEM && in_raw_lw && a_dest[0] == a_dest[1]), a_write[0]};
    wire       in_v_if1  = ex_rdy_rep[1];
    wire       in_lw_if1 = in_raw_lw && ex_rdy_rep[1];
    wire [1:0] in_wr_if1 = in_raw_wr & {2{ex_rdy_rep[1]}};
    (* keep *) logic [18:0] fwh_in0_c0, fwh_in0_c10, fwh_in0_c11;
    (* keep *) logic [18:0] fwh_in1_c0, fwh_in1_c10, fwh_in1_c11;
    always_comb begin
        fwh_in0_c0 = calc_fwh_cof(1'b0, 1'b0, redir_no_tms_static, memory_state, qf_m_now, fill_ended,
            request_live, late_done, late_err, late_err2, i_data_err_fast,
            w.store, w_pc_load, w_waited, w_blkwb, w_cls.dest0_pc, wb_flush, w_locked,
            cc_c0, done_c0,
            w.valid, w.memory, w_cls.swp, w.load_writer, w.writes,
            m.valid, m.memory, (m.kind==SWP), m.load_writer, m.writes,
            skid.valid, skid.memory, skid.load_writer, skid.writes,
            1'b0, a_memory, 1'b0, 2'b00);
        fwh_in0_c10 = calc_fwh_cof(1'b1, 1'b0, redir_no_tms_static, memory_state, qf_m_now, fill_ended,
            request_live, late_done, late_err, late_err2, i_data_err_fast,
            w.store, w_pc_load, w_waited, w_blkwb, w_cls.dest0_pc, wb_flush, w_locked,
            cc_c10, done_c10,
            w.valid, w.memory, w_cls.swp, w.load_writer, w.writes,
            m.valid, m.memory, (m.kind==SWP), m.load_writer, m.writes,
            skid.valid, skid.memory, skid.load_writer, skid.writes,
            1'b0, a_memory, 1'b0, 2'b00);
        fwh_in0_c11 = calc_fwh_cof(1'b1, 1'b1, redir_no_tms_static, memory_state, qf_m_now, fill_ended,
            request_live, late_done, late_err, late_err2, i_data_err_fast,
            w.store, w_pc_load, w_waited, w_blkwb, w_cls.dest0_pc, wb_flush, w_locked,
            cc_c11, done_c11,
            w.valid, w.memory, w_cls.swp, w.load_writer, w.writes,
            m.valid, m.memory, (m.kind==SWP), m.load_writer, m.writes,
            skid.valid, skid.memory, skid.load_writer, skid.writes,
            1'b0, a_memory, 1'b0, 2'b00);
        fwh_in1_c0 = calc_fwh_cof(1'b0, 1'b0, redir_no_tms_static, memory_state, qf_m_now, fill_ended,
            request_live, late_done, late_err, late_err2, i_data_err_fast,
            w.store, w_pc_load, w_waited, w_blkwb, w_cls.dest0_pc, wb_flush, w_locked,
            cc_c0, done_c0,
            w.valid, w.memory, w_cls.swp, w.load_writer, w.writes,
            m.valid, m.memory, (m.kind==SWP), m.load_writer, m.writes,
            skid.valid, skid.memory, skid.load_writer, skid.writes,
            in_v_if1, a_memory, in_lw_if1, in_wr_if1);
        fwh_in1_c10 = calc_fwh_cof(1'b1, 1'b0, redir_no_tms_static, memory_state, qf_m_now, fill_ended,
            request_live, late_done, late_err, late_err2, i_data_err_fast,
            w.store, w_pc_load, w_waited, w_blkwb, w_cls.dest0_pc, wb_flush, w_locked,
            cc_c10, done_c10,
            w.valid, w.memory, w_cls.swp, w.load_writer, w.writes,
            m.valid, m.memory, (m.kind==SWP), m.load_writer, m.writes,
            skid.valid, skid.memory, skid.load_writer, skid.writes,
            in_v_if1, a_memory, in_lw_if1, in_wr_if1);
        fwh_in1_c11 = calc_fwh_cof(1'b1, 1'b1, redir_no_tms_static, memory_state, qf_m_now, fill_ended,
            request_live, late_done, late_err, late_err2, i_data_err_fast,
            w.store, w_pc_load, w_waited, w_blkwb, w_cls.dest0_pc, wb_flush, w_locked,
            cc_c11, done_c11,
            w.valid, w.memory, w_cls.swp, w.load_writer, w.writes,
            m.valid, m.memory, (m.kind==SWP), m.load_writer, m.writes,
            skid.valid, skid.memory, skid.load_writer, skid.writes,
            in_v_if1, a_memory, in_lw_if1, in_wr_if1);
    end
    (* keep *) wire [18:0] fv_cof_in0 = !i_data_ack_fast ? fwh_in0_c0 : (i_data_short_hit ? fwh_in0_c11 : fwh_in0_c10);
    (* keep *) wire [18:0] fv_cof_in1 = !i_data_ack_fast ? fwh_in1_c0 : (i_data_short_hit ? fwh_in1_c11 : fwh_in1_c10);
    (* keep, maxfan = 12 *) wire fv_pay_ok_ex  = !i_reset && !wb_flush_ex  && !(wb_redir_need_tms && tm_short);
    (* keep, maxfan = 12 *) wire fv_pay_ok_dec = !i_reset && !wb_flush_dec && !(wb_redir_need_tms && tm_short);
    wire kill_fv_pay = i_reset || (wb_redir_need_tms && tm_short);
    // Dedicated 1-fanout reset-folded D-wires using distinct preserved flush flops
    // guarantee every single fwh/fwp/flp/run/qf/adv0 flop packs on |d (zero |asdata).
    wire [3:0] fv_fl_vec = {wb_flush_ex, wb_flush_dec, wb_flush_chk, wb_flush};
    (* keep *) logic [3:0] forward_adv0_d, qf_rep_d, state_is_run_d, ex_run_en_d;
    always_comb for (int k = 0; k < 4; k++) begin
        forward_adv0_d[k] = !i_reset && !fv_fl_vec[k] && (memory_state == RELOAD0);
        qf_rep_d[k]       = !i_reset && !fv_fl_vec[k] && (a_valid ? fv_cof_in1[14] : fv_cof_in0[14]);
        state_is_run_d[k] = i_reset || fv_fl_vec[k] || fv_cof_in1[18];
        ex_run_en_d[k]    = i_reset ? 1'b1 : (!kill_fv_pay && (fv_cof_in1[0] || (fv_fl_vec[k] && !(complete_class[0] && redir_no_tms_static))));
    end
    (* keep *) wire [1:0] advance_skid_d = i_reset ? 2'b00 : {2{fv_cof_in1[17]}};
    (* keep *) wire       forward_adv1_d = i_reset || (a_valid ? fv_cof_in1[15] : fv_cof_in0[15]);
    (* keep *) wire [3:0] fwh_df0_d      = fv_pay_ok_ex  ? (a_valid ? fv_cof_in1[13:10] : fv_cof_in0[13:10]) : 4'd0;
    (* keep *) wire [3:0] fwh_df1_d      = fv_pay_ok_ex  ? (a_valid ? fv_cof_in1[9:6]   : fv_cof_in0[9:6])   : 4'd0;
    (* keep *) wire       fwh_lr_mask_d  = !kill_fv_pay && fv_cof_in1[1];
    (* keep *) wire [3:0] fwp_df0_d      = fv_pay_ok_dec ? (a_valid ? fv_cof_in1[13:10] : fv_cof_in0[13:10]) : 4'd0;
    (* keep *) wire [3:0] fwp_df1_d      = fv_pay_ok_dec ? (a_valid ? fv_cof_in1[9:6]   : fv_cof_in0[9:6])   : 4'd0;
    (* keep *) wire [1:0] flp_df0_d      = fv_pay_ok_dec ? (a_valid ? fv_cof_in1[5:4]   : fv_cof_in0[5:4])   : 2'd0;
    (* keep *) wire [1:0] flp_df1_d      = fv_pay_ok_dec ? (a_valid ? fv_cof_in1[3:2]   : fv_cof_in0[3:2])   : 2'd0;
    (* keep *) wire       fwp_lr_mask_d  = !kill_fv_pay && fv_cof_in1[1];
    // Dedicated dec_mode_d feeds back dec_mode_ff when !complete_class_dec so CSE
    // cannot merge dec_mode_d and u_writeback|cpsr_ff_d[4:0] onto cpsr_ff|asdata.
    (* keep *) wire [4:0] dec_mode_d0 = (wb_restore && !copro_reg_en) ? wb_flags[4:0] : dec_mode_ff;
    (* keep *) wire [4:0] dec_mode_d  = i_reset ? CPSR_INIT[4:0] : (!complete_class_dec ? dec_mode_d0 : cpsr_next[4:0]);
    always_ff @(posedge i_clk)begin
        wb_flush       <= wb_flush_d[0];
        wb_flush_chk   <= wb_flush_d[1];
        wb_flush_dec   <= wb_flush_d[2];
        wb_flush_fetch <= wb_flush_d[3];
        wb_flush_btgt  <= wb_flush_d[4];
        wb_flush_blnk  <= wb_flush_d[5];
        wb_flush_ex    <= wb_flush_d[6];
        ex_rdy_rep          <= ex_run_en_d[1:0];
        state_is_run_rep    <= state_is_run_d;
        wb_restore_ff       <= wb_restore_nxt;
        w_load_owner_ff     <= w_load_owner_nxt;
        w_load_mw_sel_ff    <= w_load_mw_sel_nxt;
        w_load_rot_sel_ff   <= w_load_rot_sel_nxt;
        w_wb_tag0_base      <= w_wb_tag0_d;
        advance_skid_ff     <= advance_skid_d;
        forward_adv0_rep    <= forward_adv0_d;
        forward_adv1_ff     <= forward_adv1_d;
        qf_rep              <= qf_rep_d;
        fwh_df0_ff          <= fwh_df0_d;
        fwh_df1_ff          <= fwh_df1_d;
        fwh_lr_mask_ff      <= fwh_lr_mask_d;
        fwa_run_en_ff       <= ex_run_en_d[2];
        fwp_df0_ff          <= fwp_df0_d;
        fwp_df1_ff          <= fwp_df1_d;
        flp_df0_ff          <= flp_df0_d;
        flp_df1_ff          <= flp_df1_d;
        fwp_lr_mask_ff      <= fwp_lr_mask_d;
        fwp_run_en_ff       <= ex_run_en_d[3];
        dec_mode_ff         <= dec_mode_d;
        if(i_reset)begin
            m<='0;w<='0;skid<='0;memory_state<=RUN;saved_load<=0;tm_saved_ff<=0;swap_write<=0;w_cls<=w_cls_of(record_t'(0));
            w_load_select<=1;w_waited<=0;w_hit_candidate<=0;
            w_res0_eq_pred_hi<=1'b1;w_addr_eq_pred_hi<=1'b1;
            wb_target<=RESET_VECTOR;wb_thumb<=0;predictor_clear<=0;
            wb_repair_pointer<=0;wb_repair_count<=0;wb_repair_action<=0;wb_repair_link<=0;
            cp_seen<=0;cp_finished<=0;cp_flags<=0;w_serial_continue<=0;
            w_train<=0;w_train_pc<=0;w_train_target<=0;w_train_thumb<=0;w_train_hit<=0;w_train_state<=0;w_train_kind<=0;
        end else begin
            w_serial_continue<=wb_complete&&cp_read&&w_cls.dest0_pc&&!wb_exception;
            predictor_clear<=wb_redirect&&w.pass&&(w.kind==CP||w.kind==MSR);
            // W's pre-instruction checkpoint owns this recovery. Restore it
            // and apply only the retiring instruction's actual action once.
            // An exception cancels that instruction; it has no RAS action.
            wb_repair_pointer<=w.ras_pointer;wb_repair_count<=w.ras_count;
            wb_repair_link<={w.next_pc[31:1],w.thumb};
            wb_repair_action<=wb_exception||!w.pass?2'd0:
                (w.kind==BR&&w.ins[24])||w.kind==SUFFIX?2'd1:
                return_event&&return_kind?2'd2:2'd0;
            wb_thumb<=wb_exception?1'b0:cpsr_next[5];
            begin
                logic [4:0] exc_vec_lo;
                exc_vec_lo = wb_dabt ? 5'd16 : wb_fiq ? 5'd28 : wb_irq ? 5'd24 :
                             wb_pabt ? 5'd12 : wb_swi ? 5'd8  : 5'd4;
                wb_target <= wb_exception ? {vector_base[31:5], exc_vec_lo} :
                             (return_event ? return_target : w.next_pc);
            end
            w_train<=wb_complete&&return_event&&!wb_exception;
            w_train_pc<=w.pc;w_train_target<={return_target[31:1],return_thumb};
            w_train_thumb<=w.thumb;w_train_hit<=w.pred_hit;w_train_state<=w.pred_state;
            w_train_kind<=return_kind?2'd2:2'd0;
            if(cp_request&&!cp_seen)begin cp_seen<=1;cp_flags<=w.flags[31:28];end
            if(cp_request&&copro_reg_en&&copro_reg_wr_index==15)cp_flags<=copro_reg_wr_data[31:28];
            if(cp_request&&copro_done)cp_finished<=1;
            if(wb_complete)begin cp_seen<=0;cp_finished<=0;swap_write<=0;end
            if(w_return)begin saved_load<=i_dc_reg_dat;tm_saved_ff<=calc_tm_word(w.pred_target,i_dc_reg_dat,w_cls.dest0_pc,l4_enable,w_wb_flags_base[5]);end
            if(w.valid&&!done)w_waited<=1;
            w_res0_eq_pred_hi<=w_wb_move_base ? m_res0_eq_pred : w_res0_eq_pred_hi;
            w_addr_eq_pred_hi<=w_wb_move_base ? m_addr_eq_pred : w_addr_eq_pred_hi;
            if((memory_state==RUN&&done)||memory_state==RELOAD1||quick_reload)begin
                w_load_select<=64'd1<<m.dest[0];w_waited<=0;
            end
            m<=m_next;m.result<=m_res_reg_nxt;w<=w_next;skid<=skid_next;skid.result<=sk_res_reg_nxt;memory_state<=memory_state_next;w_cls<=w_cls_next;
            if(memory_state==LOAD_RETURN&&!w_locked&&w.kind==SWP)swap_write<=1;
            if(defer_load)begin saved_load<=resp_dat;tm_saved_ff<=calc_tm_word(w.pred_target,resp_dat,w_cls.dest0_pc,l4_enable,w_wb_flags_base[5]);end
            if(wb_flush)begin w_waited<=0;swap_write<=0;cp_seen<=0;cp_finished<=0;end
            // w_waited's next value, from the three assignments above.
            w_hit_candidate<=w_next.memory&&(wb_flush||(memory_state==RUN&&done)||memory_state==RELOAD1||quick_reload||
                !((w.valid&&!done)||w_waited));

        end
        // PAYLOAD_NORESET: data-only shadow registers read solely under w.valid / m.valid,
        // updated via fast d-pin 2:1 muxes with zero reset/sload/ena control-pin usage.
        w_wb_data0_base  <= w_wb_data0_d;
        w_wb_flags_base  <= w_wb_flags_d;
        w_alu_agu_ff     <= w_alu_agu_d;
        w_res1_agu_ff    <= w_res1_agu_d;
        w_rot_ff         <= w_rot_d;
        w_rot1_ff        <= w_rot1_d;
        m_alu_agu_ff     <= m_alu_agu_nxt;
        m_res1_agu_ff    <= m_res1_agu_nxt;
        m_rot0_ff        <= m_rot0_nxt;
        m_rot1_ff        <= m_rot1_nxt;
        m.next_flags[31:28]    <= m_nf_nxt;
        skid.next_flags[31:28] <= sk_nf_nxt;
        m.fcse_address         <= m_fcse_nxt;
        skid.fcse_address      <= sk_fcse_nxt;
    end
`ifndef SYNTHESIS
    always_ff @(posedge i_clk) if (!i_reset) begin
        assert (!(late_done && !w_waited))
            else $fatal(1, "arm925t_core: late_done without w_waited");
        assert (late_done == late_done_req)
            else $fatal(1, "arm925t_core: late_done != late_done_req");
        assert (fill_ended_ff == (fill_was_busy && !i_data_fill_busy && !i_data_fill_kept))
            else $fatal(1, "arm925t_core: fill_ended_ff mismatch");
        assert (w_load_owner_nxt == (!i_reset && w_next.load_writer))
            else $fatal(1, "arm925t_core: w_load_owner_nxt mismatch");
        assert (w_wb_tag0_d == (w_next.valid ? wb_tag0_of(w_next) : 6'd16))
            else $fatal(1, "arm925t_core: w_wb_tag0_d mismatch");
        assert (fv_cof_in1[18] == (memory_state_next == RUN))
            else $fatal(1, "arm925t_core: fv_cof[18] mismatch");
        assert (fv_cof_in1[17] == (memory_state_next == RELOAD1 || memory_state_next == HOLD))
            else $fatal(1, "arm925t_core: fv_cof[17] mismatch");
        assert (fv_cof_in1[16] == (memory_state_next == RELOAD1) && forward_adv0_d[0] == (!i_reset && (memory_state_next == RELOAD1)))
            else $fatal(1, "arm925t_core: fv_cof[16] / forward_adv0_d mismatch");
        assert ((a_valid ? fv_cof_in1[14] : fv_cof_in0[14]) == ((memory_state_next==HOLD) && !(m_next.valid&&m_next.memory) && !(skid_next.valid&&skid_next.memory)))
            else $fatal(1, "arm925t_core: fv_cof[14] mismatch");
        assert (dec_mode_d == cpsr_next[4:0])
            else $fatal(1, "arm925t_core: dec_mode_d mismatch");
        assert (wb_flush_d[0] == (!i_reset && wb_redirect))
            else $fatal(1, "arm925t_core: wb_flush_d mismatch");
        assert ((complete_class[0] && redir_no_tms_static) == wb_redir_no_tms)
            else $fatal(1, "arm925t_core: redir_no_tms_static mismatch");
        assert (m_nf_nxt == m_next.next_flags[31:28] && sk_nf_nxt == skid_next.next_flags[31:28])
            else $fatal(1, "arm925t_core: m_nf_nxt/sk_nf_nxt mismatch");
    end
`endif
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
    wire unused=&{1'b0,1'b1,BP_ENTRIES,FIFO_DEPTH,RAS_DEPTH,CP,UND,SWI,MRS,BR,PREFIX,MUL,MULL,vector_base[4:0],
        i_instr_data_early,i_instr_hit,cp_seen,d_ready,d_raw,d_mode,d_reg_count,d_transfer_reg,d_pred_kind,
        a_lookup_address,a_flags,a_write_flags,a_store,a_btb_kind,a_predicted,a_psr_source,a_saved_psr,a_spsr_tag,
        d_early,data_pc8,pc,ins,ex_result,load_capture,load_commit,load_value,i_dc_lock[63:40],complete_class[7:6],complete_class[4:1],target_mismatch,fill_end_raw,i_data_fill_kept};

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
    (* keep, maxfan = 8 *) wire a_pass_ok_dec = a_valid && a_condition_pass;
    arm925t_front_decode #(.RESET_VECTOR(RESET_VECTOR)) u_front_decode (
        .i_w_load_hit(w_load_hit),.o_self_dep(d_self_dep),.o_pending(d_pending),.o_writes(d_writes),.o_early(d_early),.i_forward_tag(mw_tag),.i_advance_tag(advance_tag),
        .i_advance_a_tag(input_record.dest),.i_advance_skid_tag(skid.dest),.i_advance_skid(advance_skid_ff[0]),.i_forward_advance(forward_advance),
        .i_forward_load(forward_load),.o_forward_grant(d_forward_grant),.o_rot1_sel(d_rot1_sel),.i_forward_write(forward_write),.o_forward_match(d_forward_match),.i_clk(i_clk),
        .i_return_next_valid(return_next_valid),.i_return_next_tag(w.dest[0]),.o_return_match(d_return_match),
        .i_reset(i_reset),
        .i_flush(wb_flush_dec||a_redirect),.i_flush_fetch(wb_flush_fetch||a_redirect),
        .i_serial_continue(a_serial_continue||w_serial_continue),
        .i_mode(dec_mode_ff),
        .i_wen(wb_valid_dec),
        .i_wr_tag_a(wb_tag0),.i_wr_tag_b(wb_tag1),.i_wr_pair(wb_pair),
        .i_wr_addr_c(wc),
        .i_locked(locked),
        .i_rf_value(rf_value),.o_rf_tag(rf_tag),.i_load_tag(load_tag),.i_load_valid(load_valid),.i_load_speculate(load_speculate),
        .i_next_load_tag(next_load_tag),.i_next_load_valid(next_load_valid),
        .i_done_forward(done_forward_dec),.i_a_pass_ok(a_pass_ok_dec),.i_forward_advance_pair(forward_advance_pair),
        .i_forward_write_pair(dec_fwd_write_pair),.i_forward_load_pair(dec_fwd_load_pair),
        .i_next_load_valid_pair(next_load_valid_pair),.o_load_wait(d_load_wait),
        .i_early_tag(early_tag),
        .i_early_valid(early_valid),
        .i_wr_data_a(wb_data0),
        .i_wr_data_b(wb_data1),
        .i_wr_data_c(i_dc_reg_dat),
        .i_ready(a_execute_ready),
        .i_ready_payload(a_execute_ready_payload),
        .i_backend_target(wb_flush_btgt?wb_target:a_redirect_target),
        .i_backend_link(wb_flush_blnk?wb_repair_link:a_redirect_link),
        .i_backend_thumb(wb_flush_blnk?wb_thumb:a_redirect_thumb),
        .i_backend_pointer(wb_flush_blnk?wb_repair_pointer:a_redirect_pointer),
        .i_backend_count(wb_flush_blnk?wb_repair_count:a_redirect_count),
        .i_backend_action(wb_flush_blnk?wb_repair_action:a_redirect_action),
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
        .o_shift_pre(d_shift_pre),.o_op1_const(d_op1_const),.o_tag_class(d_tag_class),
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
        .o_use_pred_launch(f_use_pred_launch),.o_pred_launch_pc(f_pred_launch_pc),.o_nonpred_launch_pc(f_nonpred_launch_pc),
        .o_address_check(f_address_check),
        .o_address(f_address),
        .o_request(o_instr_wb_stb),
        .o_stall(o_code_stall),.o_dbg_fetch(o_dbg_fetch)
    );
    arm925t_execute u_execute (
        .i_pending(d_pending),.i_admit(ex_rdy_rep[0]),.i_load_wait(d_load_wait),
        .i_load_owner({w_load_owner_ff,m.load_writer}),.i_next_load_owner(forward_load),
        .i_load_hit(w_hit_candidate&&i_data_short_hit),.i_load_trust(i_data_short_trust),.i_self_dep(d_self_dep),
        .i_return_select(i_dc_reg_idx),.i_use_ret_c_tag(1'b1),.i_return_c_valid(i_dc_reg_idx_valid),.i_return_c_tag(i_dc_reg_idx_bin),.i_return_data(operand_return_data),
        .i_return_next_valid(return_next_valid),.i_return_next_tag(w.dest[0]),
        .i_return_ready(return_ready),.i_return_s_match(d_return_match),.i_forward_grant(d_forward_grant),.i_rot1_sel(d_rot1_sel),.i_forward_match(d_forward_match),.i_next_tag(mw_tag),.i_advance_tag(advance_tag),.i_next_advance(forward_advance),
        .i_done_forward(done_forward_ex),.i_next_advance_pair(forward_advance_pair),
        .i_advance_a_tag(input_record.dest),.i_advance_skid_tag(skid.dest),
        .i_advance_skid(advance_skid_ff[1]),.i_next_write(forward_write_accept),.i_next_write_hold(forward_write_hold),
        .i_next_write_pair(forward_write_accept_pair),.i_next_write_hold_pair(forward_write_hold_pair),
        .i_next_load_owner_pair(forward_load_pair),.i_early(d_early),
        .o_btb_pc(a_btb_pc),.o_btb_thumb(a_btb_thumb),
        .o_record_pointer(a_record_pointer),.o_record_count(a_record_count),
        .o_record_pred_hit(a_record_pred_hit),.o_record_pred_state(a_record_pred_state),.o_record_thumb(a_record_thumb),
        .o_a_load(a_a_load),.o_a_load_spec(a_a_load_spec),.o_psr_source(a_psr_source),.o_saved_psr(a_saved_psr),.o_original_base(a_original_base),.o_next_pc(a_next_pc),.o_prediction_target(a_prediction_target),.o_spsr_tag(a_spsr_tag),.o_predicted(a_predicted),
        .i_clk(i_clk),
        .i_reset(i_reset),
        .i_flush(wb_flush_ex),
        .i_flags_refresh(w_serial_continue),.o_serial_continue(a_serial_continue),
        .i_cpsr({cpsr[31:6],d_thumb,cpsr[4:0]}),.i_pid(o_pid[6:0]),
        .i_valid(d_valid),
        .i_pc(d_pc),
        .i_instruction(d_instruction),
        .i_pc_base(d_pc_base),
        .i_next_pc(d_next_pc),
        .i_thumb(d_thumb),
        .i_fault(d_fault),
        .i_force_align(d_force_align),
        .i_reg_shift(d_reg_shift),
        .i_shift_pre(d_shift_pre),.i_op1_const(d_op1_const),.i_tag_class(d_tag_class),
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
        .i_w_load_data(i_data_short_data),.i_w_alu_data(w_alu_agu_ff),.i_w1_alu_agu(w_res1_agu_ff),.i_w_result0(w.result[0]),
        .i_m0_alu_agu(m_alu_agu_ff),.i_m1_alu_agu(m_res1_agu_ff),
        .i_w_rot_data(w_rot_ff),.i_w_alu_late_data(w_rot0_or_ld),.i_w1_rot_data(w_rot1_ff),.i_m0_rot_data(m_rot0_ff),.i_m1_rot_data(m_rot1_ff),
        .i_mw_tag(mw_tag),
        .i_mw_valid(mw_write),
        .i_ready(ex_rdy_rep[0]),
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
        .o_memory(a_memory),
        .o_store(a_store),
        .o_address(a_data_address),.o_lookup_address(a_lookup_address),.o_lookup_fcse_address(a_lookup_fcse_address),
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
        .o_a_pass_w0(a_pass_w0),.o_a_pass_lw(a_pass_lw),
        .o_shift_wait(a_shift_wait),
        .o_multiply_wait(a_multiply_wait)
    );

    arm925t_writeback #(.PHY_REGS(40),.FLAG_WDT(32),.CPSR_INIT(CPSR_INIT)) u_writeback (
        .i_rf_class(rf_class),.i_clk(i_clk),.i_reset(i_reset),.i_valid(wb_valid_rf),
        .i_complete_rf(complete_class_rf),.i_dabt_raw(memory_state==ABORT||resp_err),
        .i_w_pass(w.pass),.i_wb_restore(wb_restore),
        .i_l4_enable(l4_enable),
        .i_rd_index_0(rf_tag[0]),.i_rd_index_1(rf_tag[1]),
        .i_rd_index_2(rf_tag[2]),.i_rd_index_3(rf_tag[3]),
        .i_mem_load_ff(wb_pair_rf),.i_wr_index(wb_tag0),.i_wr_data(wb_data0),
        .i_flags(wb_flags),.i_wr_index_1(wb_tag1),.i_wr_data_1(wb_data1),
        .i_wr_data_1_base(wb_data1_base),.i_wr_data_1_short(i_data_short_data),.i_use_short_1(wb_use_short_rf),
        .i_wr_index_2(i_dc_reg_idx[39:0]),.i_wr_data_2(i_dc_reg_dat),
        .i_irq(wb_irq_rf),.i_fiq(wb_fiq_rf),.i_instr_abt(wb_pabt_rf),
        .i_data_abt({1'b0,wb_dabt_rf}),.i_swi(wb_swi_rf),.i_und(wb_und_rf),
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
        .i_dcache_line_done     (i_dcache_line_done),
        .i_dcache_writeback_busy (i_dcache_writeback_busy)
);

endmodule
