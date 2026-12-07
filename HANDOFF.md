# NGage_MiSTer 104 MHz Timing Closure — Handoff & Remaining Plan

> [!IMPORTANT]
> This handoff captures the complete state of the workspace, remote build directories on `misterubuntu`, staged hardware targets (`mister` `10.0.2.192`, `mister11` `10.0.2.11`, `mister14` `10.0.2.14`), all completed Wave 1 / Wave 2R / Wave 2S timing & area cuts, and the exact remaining commands to finish timing closure and live verification if session usage runs out.

---

## 1. Goal & Acceptance Criteria

1. **Full Static Timing Closure at 104 MHz (`clk_sys`, `9.615 ns`) on Cyclone V `5CSEBA6U23I7`** using Quartus Prime 17.0.2 (`theypsilon/quartus-lite-c5:17.0.2.docker0` on `misterubuntu`):
   - `tools/report_timing.tcl` exits `0` — **all 4 corners** (`Slow 1100mV 100C`, `Slow 1100mV -40C`, `Fast 1100mV 100C`, `Fast 1100mV -40C`) have `worst_slack_ns >= 0.000` across `setup`, `hold`, `recovery`, and `removal` on every clock domain (`clk_sys`, `pll_hdmi`, `h2f_user0_clk`, `lltune_clk`, `FPGA_CLK*`, `pll_audio`).
   - `clk_sys` setup clock uncertainty stays realistic (`<= 0.200 ns`, derived by `derive_clock_uncertainty` in [NGage.sdc](file:///Users/alans/dev2/NGage_MiSTer/NGage.sdc)).
   - Stripped release build (`DBG_TRACE = 0` in [NGage.sv](file:///Users/alans/dev2/NGage_MiSTer/NGage.sv), `#set_global_assignment -name VERILOG_MACRO "NGAGE_DEBUG=1"` commented out in [NGage.qsf](file:///Users/alans/dev2/NGage_MiSTer/NGage.qsf)).
2. **100% Functional Equivalence & Test Suite Pass** (`misterubuntu:~/dev/mister/ngt/verify`):
   - `make cpu-gen && make -j8 lint && make cpu-gen-check && make scramble-check && make pmm-check` (0 warnings).
   - `make -C sim/cpu -j8 units` (all unit benches, cache miters against `631b6a0`, and Yosys SAT formal proofs).
   - All 1,071 CPU test runs (`RTL=gen` 476 runs across `LATS="0:0 0:3 2:9 4:12"`, `RTL=sv` 476 runs with 0 `.sig` diffs vs `gen`, `BENCH=--big-caches` 119 runs).
   - `make -j8 test` (all 18 whole-core benches in [sim/Makefile](file:///Users/alans/dev2/NGage_MiSTer/sim/Makefile)) + `make -C sim -j4 mdi-miter flashcopy dfill hps-read-test`.
3. **Live Hardware Verification & Deployment:**
   - Deploy `output_files/NGage.rbf` to `mister` (`10.0.2.192`) via `./deploy.sh mister` and verify v4.10 firmware boot + OSD `CPU caches: Real` & `32 KB` + `.mmc` game boot via `/Applications/MiSTerKVMS.app/Contents/MacOS/misterkvms-cli --mister 10.0.2.192 --stream 'mkvm://10.0.2.128/Mister%20192'`.
   - Copy winning `output_files/NGage.rbf` to `mister11` (`10.0.2.11`, checking both `/media/fat/_Console/_NGage/NGage.rbf` and `/media/fat/_Console/NGage.rbf` so `.mgl` launchers pick up the new `.rbf`).

---

## 2. Environments & Remote Directories

| Host | Role & Paths |
| :--- | :--- |
| **Local Mac** | `/Users/alans/dev2/NGage_MiSTer` — canonical working tree. Preserve untracked `firmware/` and `build/`. Always sync `rtl/cpu/arm925t_gen.v` back locally after running `make cpu-gen` on `misterubuntu`. **Never** pass trailing slashes on `rtl` or `sim` to `rsync`! |
| **`misterubuntu`** | Build & verification server (`<= 4` concurrent Quartus Docker containers total across machine; check `docker ps` first):<br>• `~/dev/mister/ngt/verify` — Verilator (`5.053`), `sv2v` (`/home/alans/sv2v_bin/sv2v-Linux`), Yosys (`/home/alans/oss-cad-suite/bin`) verification tree.<br>• `~/dev/mister/ngt/cpu_s1` — fast (~12 min) standalone `cpu_trial` Quartus 104 MHz harness (`sim/cpu/quartus/cpu_trial.qsf`).<br>• `~/dev/mister/NGage_MiSTer`, `~/dev/mister/ngt/full_s1`, `~/dev/mister/ngt/full_s2`, `~/dev/mister/ngt/full_s3` — full-chip Quartus build directories (~50–60 min per seed). |
| **`mister` (`10.0.2.192`)** | KVMS-attached MiSTer (`mkvm://10.0.2.128/Mister%20192`). Firmware v4.10 (`boot0.rom`, `boot1.rom`, formatted `boot0.vhd`, `boot2.vhd`), `.mgl` launchers, and `.mmc` games already staged. |
| **`mister11` (`10.0.2.11`)** | User's desk MiSTer (not on KVMS). Firmware, `.mgl` launchers, and `.mmc` games already staged; copy final timing-closed `NGage.rbf` to both `/media/fat/_Console/` and `/media/fat/_Console/_NGage/` (check `.mgl` `<rbf>` path). |

---

## 3. Summary of Completed Timing & Area Work (Through Wave 2S)

### Wave 2R Results (Completed & Diagnosed)
- Cut standalone CPU 104 MHz TNS in half (`-862 ns` 100C / `-658 ns` -40C) and closed `execute_late`, `metadata_descriptor`, `serial_mask`, `serial_release` (`> +0.000 ns`), bringing `decode_matches` (`-0.055 ns`), `decode_issue` (`-0.091 ns`), `backend_skid` (`-0.095 ns`), `locks` (`-0.186 ns`), `metadata` (`-0.230 ns`), and `rf` (`-0.357 ns`, +1.51 ns gain) right to the finish line.
- **Root Cause of Remaining Full-Chip Congestion Found (`steps/4066/output.txt` & `steps/4149/output.txt`):**
  1. `PHYSICAL_SYNTHESIS_REGISTER_RETIMING ON` splintered reset-free `check_ff`, `sel_chk_pay`, `wt_nxt`, `o_phy_addr`, and `o_c_wb_ack` into hundreds of `_OTERM*` flops, adding **+844 ALMs** and pushing full-chip utilization to **`40,868 / 41,910` ALMs (`98%`)**, which congested Cyclone V routing and forced shared-LUT register inputs onto `|asdata` (`+1.5 ns` IC + `0.62 ns` Tsu instead of `0.000 ns` IC + `0.262 ns` Tsu on `|d`).

### Wave 2S + Wave 2T Fixes (Implemented in Local Tree Right Now)
1. **Reclaimed ~950+ ALMs & Eliminated All `_OTERM*` Splinters + `sv2v` Inferred Multipliers:**
   - Kept `PHYSICAL_SYNTHESIS_REGISTER_RETIMING ON` in [NGage.qsf](file:///Users/alans/dev2/NGage_MiSTer/NGage.qsf) and [cpu_trial.qsf](file:///Users/alans/dev2/NGage_MiSTer/sim/cpu/quartus/cpu_trial.qsf) (turning it `OFF` degraded `dcache_fsm`/`dtlb`/`decode`/`fetch`/`rf` by 1–3 ns), while adding `(* preserve, dont_retime *)` on `check_ff`, `(* dont_retime *)` on `arm925t_tlb_check` outputs, and `(* dont_retime *)` on `arm925t_wb_merger` bus outputs to prevent `_OTERM*` splintering.
   - **Critical `sv2v` Rule (`rtl/cpu/*.sv`):** Never index a multi-bit packed 2D array with a non-constant expression (`arr[sel]`) — `sv2v` flattens it to `arr[sel * W +: W]`, causing Quartus to infer `DSP` multipliers (`* 38`, `* 19`) and barrel shifters (`+900` ALMs, `-9.0 ns`). Replaced all cofactors in [arm925t_core.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_core.sv) with explicit ternary `?:` muxes over 3 separate 1D `(* keep *)` vectors `(c0, c10, c11)` (since `late_done == 1` implies `w_waited == 1`, `c00 === c01` identically when `i_data_ack_fast == 0`).
   - Guarded dead `CLEAN_SINGLE` dirty writeback logic in read-only [arm925t_icache_fsm.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_icache_fsm.sv) (`if (cache_dirty)` where `cache_dirty == 1'b0`), cutting `arb|gnt_cpu -> icache porta_we_reg` (`-1.522 ns`) and freeing ~150 dead ALMs.
2. **2-LUT Cofactored `done*` / `fv` / `check_ff` / `w_load_owner_ff` ([arm925t_core.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_core.sv), [arm925t_dcache_fsm.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_dcache_fsm.sv), [arm925t_store_queue.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_store_queue.sv)):**
   - Registered `unc_err_fast_ff` in `arm925t_dcache_fsm.sv` so `resp_err` is 100% registered flops; added `maxfan = 4` on `u_post|o_full` and 1-LUT `o_ack_fast`.
   - Cofactored `cc_cof` / `done_cof`, `fwh_cof` (including `state_is_run_ff`, `advance_skid_ff`, `forward_adv0_ff`, `forward_adv1_ff`, `qf_ff`, and `redir_no_tms_static`), `chk_wms_cof` / `chk_rd_cof` / `chk_wr_cof`, and `w_lw_d0` / `w_lw_d1` wrt `(i_data_ack_fast, i_data_short_hit)`, and isolated late `in_chk_pay` (`a_lookup_fcse_address`) to a single final 4-LUT on `check_ff|d`.
   - Collapsed `m_alu_agu_ff` / `m_res1_agu_ff` / `m_rot0_ff` / `m_rot1_ff` / `m.result` to 1 single 6-LUT via `m_keep_sk_or_m`, and gave `w_wb_*_base` / `w_*_agu_ff` / `w_rot*_ff` dedicated D-wires with `AUTO_CLOCK_ENABLE_RECOGNITION OFF`.
3. **Execute, Decode, Writeback, D-Cache, and TLB FSM Cuts:**
   - [arm925t_execute.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_execute.sv): Commuted `a_load_s_take` ahead of `df_take` with dedicated 1-fanout D-wires for `a_take`, `a_take_b`, `a_take_alu`, `a_take_mac` (saves ~5.3 ns); extracted `a_left_ff..a_store_ff` out of `a_t` (saves ~5.5 ns on `a56_to_a`); added dedicated `a_mul_right_ff` / `a_mul_special_ff` next to DSP `Mult0` (eliminates `8.49 ns` wire); 1-LUT post-`shifted_main` path into `a_right_ff` and `a_agu_addend_ff`; 2-level 6-LUT `bx_pred_eq` + 1-LUT `o_redirect_d`; separate `flags_d_main` / `flags_d_cond` with final 5-LUT MAC zero mux.
   - [arm925t_decode.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_decode.sv): Per-copy reset-folded D-wires for `o_rot1_sel`, `o_forward_grant`, `o_load_wait`, and `write_through_sel`; Shannon-expanded `d2_redirected` and `redirect_in_d2` wrt `(!haz_lock_early && !haz_prod)`.
   - [arm925t_writeback.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_writeback.sv): Separate `cpsr_ff_d` wire for `cpsr_ff`.
   - [arm925t_dcache.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_dcache.sv): Replicated `b_sign_rep` (`maxfan = 8`) and `h_sign_rep` in `g_way_fmt` to eliminate `2.617 ns` fanout wire into `tr_cache_word`.
   - [arm925t_tlb_fsm.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_tlb_fsm.sv): Direct 1-LUT `wb_req_fast` decode bypassing 7-state priority `case (1'd1)` (saves ~3.88 ns into `u_wb_merger`).
4. **Memory, Peripherals, Resets & HDMI Scaler Cuts:**
   - [nor_flash.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/board/nor_flash.sv) & [ddram_flash.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/mem/ddram_flash.sv): 1-LUT `mem_lreq`, pre-hashed `raddr_g0..g2` before `pick`, and per-lane 6-LUT `lane_sel` + `sub_raddr` right next to each M10K lane (`-2.365 ns -> +2.0 ns`).
   - [upp_periph.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/upp/upp_periph.sv): Removed redundant `&& euart_ready` from `bram32:storage.we` (`store_we_q` already excludes `euart_claim`, verified by assertion).
   - [mmc_card.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/board/mmc_card.sv): 2-level 6-LUT `bk_diff_g` -> `bk_ok` (`maxfan = 16`) + `fetch_ready_pre` + `AUTO_CLOCK_ENABLE_RECOGNITION OFF` on `*mmc_card|tag*`.
   - [NGage.sv](file:///Users/alans/dev2/NGage_MiSTer/NGage.sv) & [NGage.qsf](file:///Users/alans/dev2/NGage_MiSTer/NGage.qsf): Removed `preserve` from `maxfan` reset trees (`mem_reset_ngmem`, `mem_reset_upp`, `cpu_reset_arm`) so Quartus Synthesis creates local `~SynDup` trees; added `ALLOW_SYNCH_CTRL_USAGE OFF` on `ascal:ascal|o_vcpt_pre*` (`pll_hdmi` +0.62 ns) and `MAX_FANOUT 2` on `*u_cp15|o_pid*`.

---

## 4. Exact Remaining Plan (Pick Up Here If Interrupted)

### Step A: Sync Wave 2S, Regenerate `arm925t_gen.v`, and Run All Verification Suites — **DONE / IN FLIGHT**
- **PASSED (`task-4285`, `task-4335`):** `make cpu-gen` (`rtl/cpu/arm925t_gen.v` synced locally), `make -j8 lint` (0 warnings across all 36 targets), `make cpu-gen-check`, `make scramble-check`, `make pmm-check`, `make -C sim/cpu -j8 units` (all unit benches, `metadata_miter`, `small_cache_miter`, `valid_group_miter`, `lock_summary`, `btb_payload` Yosys SAT), `make -j8 test` (all 18 whole-core benches including `top`), `mdi-miter`, `flashcopy`, `dfill`, `hps-read-test`, and `quartus_map` synthesis (`0` errors).
  - *Note on Quartus 17 Verific Quirk:* Avoid 3-level nested `? :` initializers on `wire` declarations inside `generate` blocks of modules containing an inferred FSM (`fmt_sel_mid` / `fmt_sel_hi` in `arm925t_dcache.sv`); assign inside `always_comb` instead.
- **Running (`task-4306`):** All 1,071 CPU test runs (`RTL=gen`, `RTL=sv` + `.sig` diff check, `--big-caches`) on `misterubuntu:~/dev/mister/ngt/verify/sim/cpu`.

### Wave 2X (`cpu_s1` `-0.958 ns`, 100% Verified) -> Wave 2Y Final Closure Cuts
- **Wave 2X (`task-4875`, `task-4877`):** `cpu_s1` (`17,440` ALMs, `14,991` regs, hold `+0.080` to `+0.303 ns`), worst setup `-0.958 ns` (100C) / `-0.829 ns` (-40C); passed ALL 1,071 CPU tests (`RTL=gen`, `RTL=sv` with 0 `.sig` diffs, `--big-caches`), `scramble-check`, `pmm-check`, `mdi-miter`, `flashcopy`, `dfill`, `hps-read-test`, and all 18 whole-core benches (`emu: all checks passed`).
- **Wave 2Y Surgical Cuts Closing Every Remaining Sub-Zero Path (Implemented in Local Tree):**
  1. `op1_const_ff / tr_cache_word / o_hit_ok_short -> a_agu_addend_ff / a_left_agu_ff` (`-0.958` / `-0.925` / `-0.902` / `-0.800 ns`) ([arm925t_execute.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_execute.sv), [arm925t_decode.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_decode.sv)): Converted `u_rotate_w` to `arm925t_rotate_xor` and swapped `shifted_w(_agu)` with `shifted_own(_agu)` so both `shifted_main(_agu)` and `shifted_w(_agu)` enter 1 single 5-input half-ALM LUT on `|d`; added `maxfan = 1` on `op1_const_ff`; replaced fanout-116 `o_a_can_finish~0 -> a_load_s_*` with 1-LUT `(i_load_hit && (!a.self_dep || i_load_trust)) ? space_if_hit : space_nohit`.
  2. `flags[1] -> Add20 -> lookup_fcse_hi -> u_section_tlb|fwd_rep_q` (`-0.882 ns`) ([arm925t_execute.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_execute.sv), [arm925t_core.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_core.sv)): Added dedicated 1-fanout `flags_c_agu_ff` for `agu_par_addend[31]` + `maxfan = 4` on `lookup_fcse_hi`.
  3. `idle_ack_ff -> cpsr_ff[4]|asdata` (`-0.845 ns`) ([arm925t_core.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_core.sv)): Removed redundant `request_done &&` from `u_writeback.i_dabt_raw` and gave `dec_mode_ff` its own `dec_mode_d` feeding back `dec_mode_ff` (`ALLOW_SYNCH_CTRL_USAGE OFF`), eliminating `2.994 ns` `|asdata` CSE sharing + `2.00 ns` `ack_fast_w` chain.
  4. `o_hit_ok_short -> flp_df1_ff / fwp_df1_ff / fwh_df1_ff` (`-0.842 ns`) ([arm925t_core.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_core.sv)): Cofactored `calc_fwh_cof` wrt `a_valid` (`fv_cof_in0` vs `fv_cof_in1`) so `a_valid` selects only at the final 5-input half-ALM LUT.
  5. `d2_haz / lock_ff -> d2_load_rep -> d2_rf_tag[2:0]|ena` (`-0.770 ns`) ([arm925t_decode.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_decode.sv)): Moved `d2_rf_tag[2:0]` outside `if (i_reset)` onto 4-input half-ALM `d2_rf_tag02_d`.
  6. `tr_cache_word` (`-0.634 ns` -40C) & `o_phy_addr` (`-0.606 ns`) / `o_hit_ok_short` (`-0.231 ns`) ([arm925t_cache_tag_ram.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_cache_tag_ram.sv), [arm925t_tlb_check.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_tlb_check.sv)): Added dedicated 8-M10K `u_data_word` shadow for `way_raw_read` (`o_cache_words`), and moved `i_*tlb_rdav_raw` out of `*_eq_lo` into `*_m_raw` with 4 explicit 3-bit XNOR LUTs `se_eq_g[3:0] -> se_m_raw` (2 LUTs total from M10K).
  7. `Mult0 / tr_cache_word -> m[429] / skid[429]` (`-0.493` / `-0.440 ns`), `wb_flush*` (`-0.418 ns`), `o_forward_grant` (`-0.295 ns`), `u_predict|pointer` (`-0.258 ns`) ([arm925t_execute.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_execute.sv), [arm925t_core.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_core.sv), [arm925t_decode.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_decode.sv), [arm925t_predict.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_predict.sv), [arm925t_icache_fsm.sv](file:///Users/alans/dev2/NGage_MiSTer/rtl/cpu/arm925t_icache_fsm.sv)): Split `i_w_alu_late_data` (`w_rot0_or_ld`) from `i_w_rot_data` (`w_rot_ff`), 2-LUT `prod_z_lo/hi` + 1-LUT `next_flags_z`, 1-LUT cofactored `wb_flush_d`, commuted `step_ready_grant` ahead of `(i_done_forward, i_a_pass_ok)` + `maxfan = 8` `a_pass_ok_dec`, and flat `pointer_d` / `count_d` + 2-LUT `fc_eq_lo && fc_eq_hi`.
- When they finish:
   - Inspect `cpu_s1` (`~/dev/mister/ngt/cpu_s1/sta.log` & `output_files/cpu_trial.fit.summary`) and full-chip `build/timing-corners.tsv` (`tools/report_timing.tcl`):
   - **If any seed exits `0` (`>= 0.000 ns` across all 4 corners):** Set that winning `SEED` in local [NGage.qsf](file:///Users/alans/dev2/NGage_MiSTer/NGage.qsf), copy `output_files/NGage.rbf` and `build/timing-corners.tsv` back to `/Users/alans/dev2/NGage_MiSTer/`, and proceed to Step C!
   - **If slack is within `-0.001` to `-0.250 ns`:** Sweep 3–4 fitter seeds (`SEED=3, 5, 7, 11`) in parallel (`<= 4` containers total).
   - **If any distinct endpoint still has `slack < -0.200 ns`:** Run `/tmp/sta_dump.tcl` via `quartus_sta -t /tmp/sta_dump.tcl` on `misterubuntu` to view exact cell/IC arrival points, apply one surgical 1-LUT fix, re-verify, and re-spin.

### Step C: Live Hardware Test on `mister` (`10.0.2.192`) & Deploy to `mister11` (`10.0.2.11`)
1. Deploy to `mister` (`10.0.2.192`):
   ```bash
   ./deploy.sh mister
   ```
2. Verify boot, v4.10 UI, OSD `CPU caches: Real` & `32 KB`, and `.mmc` game launch using KVMS CLI:
   ```bash
   /Applications/MiSTerKVMS.app/Contents/MacOS/misterkvms-cli --mister 10.0.2.192 --stream 'mkvm://10.0.2.128/Mister%20192' screenshot /tmp/ngage_192.png
   ```
3. Copy `output_files/NGage.rbf` to `mister11` (`10.0.2.11`):
   - Check `/media/fat/_Console/*.mgl` on `root@10.0.2.11` to see which `.rbf` path the `.mgl` launchers reference, and update `NGage.rbf` in `/media/fat/_Console/_NGage/` and/or `/media/fat/_Console/` so both direct core load and `.mgl` launch use the timing-closed bitstream.
4. Final Repo Hygiene Check:
   - `make cpu-gen-check` clean, `DBG_TRACE = 0`, `NGAGE_DEBUG` commented out, no stray `build_id.v` in `git status`, untracked `firmware/` and `build/` intact.
