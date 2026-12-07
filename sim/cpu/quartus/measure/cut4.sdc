# 104 MHz, the N-Gage QD's CPU clock and the core's clk_sys. Pins are not
# timed: the trial registers them on both sides.
create_clock -name clk -period 9.615 [get_ports clk]
derive_clock_uncertainty
set_false_path -from [all_inputs] -to [all_registers]
set_false_path -from [all_registers] -to [all_outputs]
# MEASUREMENT ONLY
set tgt [get_registers {*u_fetch|head_ff* *u_decode|d2_* *u_decode|redirect* *u_decode|head_sel_rep* *u_decode|count* *u_execute|a_* *u_execute|a[* *u_data_cache|*}]
set_multicycle_path -setup 2 -to $tgt
set_multicycle_path -hold 1 -to $tgt
