# Stage-cut measurement (not a working build)

CPU-only trial fits (`sim/cpu/quartus/run.sh`, seed 1) of this commit's RTL
at 104 MHz, with the registers named in each `cutN.sdc` given two clocks.
The relaxations are cumulative. They are NOT valid constraints: the RTL
still needs one clock on these paths. The runs only show how much slack
would remain if a pipeline register were added at each place.

| File | Registers relaxed (cumulative) | Worst setup slack, slow 100C |
|---|---|---|
| (none) | unmodified `cpu_trial.sdc` | -1.398 ns |
| cut1.sdc | fetch queue head | -1.365 ns |
| cut2.sdc | + decode D2 registers | -1.062 ns |
| cut3.sdc | + execute `a_*` registers | -1.717 ns |
| cut4.sdc | + everything into the data cache | -0.599 ns |

To reproduce one: copy `cutN.sdc` over `sim/cpu/quartus/cpu_trial.sdc` and
run `sim/cpu/quartus/run.sh`. One seed each, so each figure is good to
about +/-0.4 ns. The best real full-chip fit of this commit is -1.30 ns.
Details: the 2026-12-07 entry in `docs/PROGRESS-LOG.md`.
