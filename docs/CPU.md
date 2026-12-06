# CPU: the ARM925T

The N-Gage QD's processor is the TI ARM925T inside Nokia's UPP_WD2 ASIC: an
ARM9TDMI integer core (ARMv4T: ARM and Thumb), TI's CP15 with an MMU, a
16 KB instruction cache and an 8 KB data cache (2-way, 16-byte lines).

The core's CPU is this project's own implementation of it, `arm925t`:

- an eight-stage integer pipeline written for this project
  (`arm925t_core` and its stage files);
- caches, an MMU, CP15, a register file, a writeback stage and a bus
  merger derived from the ZAP processor (Revanth Kamaraj,
  GPL-3.0-or-later) and changed to behave as the ARM925T's. ZAP's own
  pipeline is not part of it.

Every module and file is named `arm925t_*`. `rtl/cpu/NOTICE` lists which
files come from ZAP and what was changed in them.

Earlier names, for reading docs/PROGRESS-LOG.md and the reports in
docs/consults: until 2026-11-18 the pipeline was called "V2" or "ARM9V2"
(`arm9v2_*` in `rtl/cpu/arm9v2/`), the ZAP-derived files were `zap_*` in
`rtl/cpu/zap/`, and the module below the top was `zap_top`. Two other
pipelines existed in October 2026 and are gone: ZAP's own 17 stages, and a
first replacement called "ARM9" (`rtl/cpu/arm9/`, of which only the ALU
remains, as `arm925t_alu`). "ARM9" in a test's name means the architecture.

This document covers the design, every known difference from a real
ARM925T, how it is tested, and the FPGA numbers.

## Files

- `rtl/cpu/arm925t.sv`: the top, which the rest of the core instantiates.
  It holds the core's configuration: constants, the two cache sizes as
  its only parameters, and `real_caches`, its one setting.
- `rtl/cpu/arm925t_top.sv`: the pipeline, the two caches with their MMUs,
  the interrupt synchroniser and the bus merger.
- `arm925t_core.sv` with `arm925t_fetch`, `arm925t_front_decode`,
  `arm925t_decode`, `arm925t_execute`, `arm925t_forward`, `arm925t_rotate`,
  `arm925t_alu` and `arm925t_predict`: the pipeline. `arm925t_writeback`
  and `arm925t_register_file`: retirement and the banked registers.
  `arm925t_cp15`: the coprocessor.
- `arm925t_icache` and `arm925t_dcache` (each with its `_fsm`),
  `arm925t_cache_tag_ram`, `arm925t_store_queue`: the caches.
  `arm925t_tlb`, `arm925t_tlb_check`, `arm925t_tlb_fsm`,
  `arm925t_tlb_buffer`: the MMU.
- `rtl/cpu/NOTICE` and `rtl/cpu/LICENSE`: provenance and licence. Changes
  to the ZAP-derived files are tagged `ARM925T:` in the source.
- Every parameter's default in these files is the value the core is built
  with.
- The sources are the one design the core is built from. They have no
  feature switches: the timing work's one-bit parameters were folded in on
  2026-11-18, each at the value the core was built with, and the forms
  they chose between are gone (git history has them). Seven one-bit
  parameters remain, each because two instances of a module differ in it
  (the instruction side and the data side, or two RAMs). The cache
  unit's sizes are parameters as before (the line, the ways, the two
  sizes), and since 2026-12-02 VALID_GROUP, the sets a valid flag stands
  for, is one of them: both caches set it to sixteen. Names such as
  `FREE_SELECT` or `REG_DONE` in comments and in docs/PROGRESS-LOG.md
  label parts of the design; the head of the file that holds a part says
  what it is.
- Nothing in the sources exists only for simulation: no behavioural RAMs,
  no reference models, no assertions (two checks of the cache parameters'
  ranges are all that is left). The RAMs are Altera's megafunctions,
  which the benches model (`sim/stubs`), and the checks are the benches'.
- `rtl/cpu/arm925t_gen.v`: the Verilog-2005 netlist Quartus compiles,
  made by `tools/gen_cpu.sh` (sv2v, plus the Quartus fix described in
  the script). `make cpu-gen` regenerates it and
  `make cpu-gen-check` fails when it is out of date, so regenerate after
  any change under `rtl/cpu/`.
- `sim/cpu/`: the Verilator bench, the tests, the unit benches of the
  pipeline's parts (`sim/cpu/units`), the QEMU comparison, the boot bench
  (see Verification), and standalone Quartus trials of the CPU and its
  parts (`sim/cpu/quartus`).

## Interface

`arm925t` has one clock, a synchronous active-high reset, two interrupt
inputs and one memory bus master.

Configuration. `arm925t` has two parameters, the cache sizes in bytes as
they are built (`ICACHE_SIZE`, `DCACHE_SIZE`, 32 KB each; `emu` in
`NGage.sv` and the CPU bench pass them on), kept for speed tests with other
sizes: a bench takes `VEXTRA=-GDCACHE_SIZE=16384`, a Quartus build a
changed default in `NGage.sv`. It has one setting, the input `real_caches`:
high, the caches are the phone's sizes; low, the sizes built (the menu's
"CPU caches", below). Everything else is one configuration, constants in
`arm925t.sv`, so that no build and no test runs with another:

- The reset value of control bit V, the ARM925T's HIVECS pin, is 0
  (vectors and reset address at 0; the N-Gage boots from CS0 at 0).
- The caches are 2-way with 16-byte lines. With `real_caches` their sizes
  are the phone's own, 16 KB for instructions (512 sets) and 8 KB for data
  (256 sets, VA[11:4]). They were 32 KB each from 2026-11-09 to
  NGage_20261114, which put SPMark04's 3D tests 18 to 38 % above a real
  phone, and 16 KB each in the first release of 2026-11-16, because the
  8 KB D-cache was then 4 % short of the phone in the fill-rate test; the
  shorter end of a line fill (below) closed that, and with the phone's
  sizes nothing is below it (docs/PROGRESS-LOG.md, 2026-11-16).
- "CPU caches" in the core's menu (2026-11-27) chooses between the phone's
  sizes (Real, the default) and 32 KB each. The RAMs are built for 32 KB,
  1024 sets a way. For the phone's sizes the set index is cut to the
  smaller cache's (`set_mask` in `arm925t_cache_tag_ram.sv`, and the
  D-cache's own same-set compare), the sets above it are never read or
  written, the whole-cache clean counts the smaller cache's lines, and an
  operation by index visits one set. The tag is the smaller cache's in
  either setting: at 32 KB its lowest bits repeat index bits and are left
  out of the lookup's compare. So Real does in every clock what a cache
  built small does, and 32 KB what one built at 32 KB does (Verification).
  A cache cannot change its size with lines in it: `emu` takes the menu's
  choice only while the CPU is in reset. Built large, the caches cost the
  core about 1,100 ALMs, 46 M10Ks and 0.3 ns of mean setup slack in either
  setting (FPGA resources and timing).
- The cache type register reports 16 KB and 8 KB in either setting; at
  32 KB an operation by index then visits the four sets of the D-cache
  that share the reported index. The caches are VIVT and rely on the firmware's
  alias and DMA maintenance, as the phone's do; the
  [capacity analysis](consults/2026-10-23-codex-dcache-report.md) of
  2026-10-23 has what a larger D-cache would cost and need.
- The small-page TLBs have two ways of 256 entries; the section, large-page
  and tiny-page buffers are 64, 32 and 64 entries, one way. With
  `real_caches` a side holds 64 entries between them, as the phone's TLB
  does (TLB_64, The memory system).

Ports:

- `clk`, `reset`: reset is synchronous; drive it from a flip-flop.
- `irq`, `fiq`: level-sensitive, active high (the inverse of nIRQ/nFIQ).
  They pass a two-flop synchroniser (`arm925t_sync2`).
- `bus_req`, `bus_we`, `bus_addr[31:0]`, `bus_be[3:0]`, `bus_wdata[31:0]`,
  `bus_burst`: the request, straight from flip-flops.
- `bus_rdata[31:0]`, `bus_ack`, `bus_err`: the response.

Bus protocol:

- A request is held, unchanged, until the cycle in which `bus_ack` or
  `bus_err` is high. That cycle completes it and carries the read data. The
  next request can start in the following cycle, so a responder must not
  take `bus_req` in its ack cycle as a new request.
- `bus_addr` is a byte address with bits 1:0 zero. `bus_be` selects the
  bytes (`bus_be[0]` = bits 7:0) for writes and for uncached reads; reads
  return the whole word.
- `bus_burst = 1` marks a beat of a cache-line burst that is followed by
  the next word. Line fills and write-backs are `CACHE_LINE / 4` beats from
  the line's first word, with `bus_burst` high on all but the last. Uncached
  accesses, table walks and fetches with the I-cache off are single beats.
- `bus_err` ends the request with an external abort: a data abort for a
  data access or a table walk, a prefetch abort for a fetch.
- On the core's Wishbone port (the memory system): `wb_cyc = wb_stb =
  bus_req`, `wb_cti = bus_burst ? 3'b010 : 3'b111`, `wb_bte = 2'b00`.

## In the core

`NGage.sv` instantiates `arm925t` as the master of the memory system's
Wishbone port (`ngage_mem`, CPU side of its arbiter; the DMA controller is
the other master), with `irq`/`fiq` from the UPP interrupt controller
(`upp_periph`).

- Reset: a flip-flop holds the CPU in reset with the memory system and
  until both flash arrays are in DDR3 and any active C: restore has finished
  (`NGage.sv`). It then boots from CS0 at 0 and runs
  until the next core reset (OSD reset, the user button, new firmware).
- The picture is black until the firmware wakes the panel through the
  UPP's LCD interface. (A memory test and a test picture shared the bus and
  the panel until 2026-11-10.)

## Architecture

### The pipeline

Eight stages, single issue, in order (`arm925t_core.sv`):

| Stage | Work |
|---|---|
| F1 | The PC is a register; the predictor's, the I-cache's and the I-TLB's reads start from it. |
| F2 | Cache compare, way selection and permission; the raw instruction word goes into the fetch queue with its PC, state and prediction. |
| D1 | The Thumb expander; instruction class and register tags; the sequencing of LDM/STM. |
| D2 | The register file read, hazards against pending destinations, unconditional direct branches. |
| S | Operand selection (forwarding) and the rotator; the multiplier's first stage. |
| A | ALU, condition and flags, the effective address, the end of a multiply. Redirects are registered here. |
| M | The D-cache RAMs' read, launched by A; the D-TLB lookup and the cache compare from M's address register. |
| W | The cache's registered response, register writes, faults and retirement. |

It has a branch predictor (the ARM925T has none) and a fetch queue
between F2 and D1. A correctly predicted branch loses no fetch slot. CP15
operations are carried out in order while the pipeline waits.

The predictor (`arm925t_predict`) is a table of 2,048 entries, one for a
branch address by its bits 11:1 with the rest as a tag, each with the
target, the kind (call, return, other) and a two-bit counter, and a
return stack of eight entries. (The core's parameters BP_ENTRIES = 512 and
RAS_DEPTH = 4 reach nothing; these are the module's own sizes.) It had
256 entries by the bits 8:1 until 2026-12-04 (TABLE_2048): the phone's
ARM9 pays 3 cycles for every taken branch and 1 for an untaken one, this
pipeline 1 clock for a branch it predicted and 4 to 8 for one it did
not, and with 256 entries SPMark04's 3D tests left a third more of their
taken branches without a prediction than a table without a limit would
(`model/plugins/btbsim.c` puts the model's branches through tables of
several sizes; the figures are in the log of that day). 2,048 are within
a tenth of that limit. An entry is valid by the number of the last clear
at its writing, kept in the entry: the 256 valid flip-flops and the three
256:1 selects that read them for the next fetch's candidates are gone.
Since
2026-12-04 a branch's own last two outcomes take part in its direction
(DIR_HISTORY): beside the entry lie those two outcomes and a two-bit
counter for each of their four values, and where the counter they select
is saturated it decides; otherwise the entry's counter does, as before.
The history is kept ahead of the outcomes (an accepted prediction shifts
its own direction in, and a redirect of the branch puts the true one
back), because a branch in a short loop is fetched again before its last
outcome is known; the history a prediction was made with travels with
the instruction, in the two bits that carried the entry's counter, and
its update moves the counter of that history. A branch taken every other
time, two and two, or two times of three is predicted once seen a few
times (`arm9_brpattern`: the loop with an alternating branch 4.6 clocks a
pass, 11.6 before); three of four needs a third outcome and is as it was,
and a branch on a random bit costs what it did, 9.0 clocks a pass against
the 5.6 of its two paths (half its passes are redirected, 7 clocks each).

The table and the return stack are emptied by a write of the CP15
control register and by reset, by nothing else (PRED_KEEP, 2026-12-04). A
prediction is a hint: A checks every predicted instruction against what
it does, a stale entry like any other, so nothing has to be forgotten
when the address space or the mode changes. Until then every coprocessor
write and every MSR that redirects (a change of mode, a write of the
SPSR) emptied both. The firmware's kernel does those on the way into and
out of every call (the SPSR, the domain register, the scheduler's mode),
4,800 to 9,400 times a second in the games, and the code behind each
call learned its branches and returns again, 7 clocks each. Four calls
and their returns behind a write of the SPSR took 65 clocks for the 30
they take alone; they take 30 now (`arm9_pred_keep_rtl`).

The predictor takes one update a clock: execute's (a branch that
finished A) or retirement's (a return by mov pc, lr or by a load of the
PC, which are settled there). Until 2026-12-04 retirement's went first
and execute's was dropped when both came in one clock, and they do
whenever a branch finishes A two clocks behind such a return: the branch
that tests what a call returned (bl f; cmp r0, #0; bne), with the
pipeline running freely. That branch was never learned and cost a
redirect every time it was taken. Now (TRAIN_HOLD in `arm925t_core`) the
update that does not go is held a clock; one whose own instruction
redirects in this clock goes at once, because the predictor repairs the
entry's history under that redirect, and a held one does not go in a
clock with a redirect. Six calls each followed by a compare and a taken
branch had five redirects a pass where the callee returned by mov pc, lr
and have none (`arm9_train_hold_rtl`; the bench counts redirects, its
registers 0x68 and 0x6C).

ARMv4 code has no BLX: it calls through a register or a table with
mov lr, pc and a write of the PC behind it (mov pc, register; bx; ldr
pc). The predictor knew BL alone for a call, so the return from such a
call took the return stack's entry of the call around it and that call's
own return found the stack one short. The firmware's kernel calls every
executive function this way (ekern 0x503214A4), so a kernel call had two
returns predicted wrong. Since 2026-12-04 (LINK_CALL in `arm925t_decode`)
the instruction that follows ARM's mov lr, pc is marked, and when it
writes the PC it is trained as a call and the redirect's repair pushes
its link, the address behind it (`arm9_link_call_rtl`). Not when it
writes the PC with S or is a block transfer with ^, which restore the
CPSR: the kernel leaves for user mode with mov lr, pc; movs pc, lr on
the way out of every executive call and returns to the caller by the
bx lr behind it, and that pair is no call.

A branch that was predicted wrongly, or not at all, is redirected from A
when A has its target as a register: a conditional branch, BX, and (since
2026-12-03, PC_EARLY in `arm925t_execute`) a data-processing write of the
PC without S. Of those, a MOV is checked against the prediction as BX is,
its result being its operand; any other operation (add pc, pc, register)
is redirected from A only when nothing was predicted for it, because a
compare behind the adder would be the longest path into the front end. A
predicted one with the wrong target, a load into the PC and every S form
are found at retirement, two clocks later. In clocks, the jump and the
instruction it lands on: 2 when the prediction is right, 9 from A, 11
from retirement (`arm9_pcjump`).

A load that misses the D-cache does not hold the pipeline: W retires it
with its register locked, instructions that neither read nor write that
register go on, and the cache writes the word when it arrives (the
background return). A younger writer of the register must not retire
before that return, which would then overwrite it. Until 2026-12-03 such
a writer waited in D2 until the load ahead was known to have hit, which
cost every reloaded register up to three clocks whether anything missed
or not. Now (WAW_PASS in `arm925t_decode` and `arm925t_core`) a writer
that does not read the register passes D2 while the load is in A, M or
the skid record, and carries a mark; while a marked record is in S, A, M
or the skid record, a scalar load finishes in W only with its accepted
first-clock hit, and otherwise waits there for its word as a load into
the PC does and retires in order. With the load already in W the writer
still waits for the accepted hit, because W's decision of that clock
cannot see a record that is only then leaving D2. Four pairs of a load
and an add take 8 clocks whether they load one register or four, and 12
when the add reads the load (`arm9_reload`; 14 and 15 before);
`arm9_waw_order_rtl` holds the order through misses.

A block transfer is issued a word a clock from D2, before A has looked at
its condition, so one whose condition failed cost its register count in
clocks where the ARM9 spends one cycle. Since 2026-12-04 (COND_TRIM in
`arm925t_decode`) D2 ends the instruction at the word it holds when the
flags the instruction will meet are settled (nothing in S or A can still
write them) and the condition is false; words issued before that fail in
A as they did. The forms with S are left alone. It matters because the
firmware's copy routine picks its ldm/stm pairs by condition: a copy of
16 to 255 bytes passes fourteen of them, most of eight registers, and
all but the ones for its length fail. Four failing pairs of eight
registers take 12 clocks (64 before; the ARM9 8) in `arm9_condblock`,
which also holds that a failing transfer changes no register, base or
memory.

The shifter is in S and the ALU in A, a stage apart, where the ARM9 has
both in one. An operand that is to be shifted, and the amount of a shift
by a register, must be in S a clock before an operand that is only
added, so an instruction that shifts the result of the one ahead waits a
clock for it, and two behind a load, where the ARM9 waits none and one.
Compiled code is full of that: a sum and its shift, a loaded word and its
fields. Since 2026-12-04 (LATE_SHIFT in `arm925t_decode` and
`arm925t_execute`) a plain shift, MOV with a shift by a constant, takes
its Rm in A like any unshifted operand, and A shifts it with a shifter
of its own beside the ALU; a plain shift has nothing to add. With S the
flags are made there too: C is the shifter's, N the result's top bit,
and Z is read from the operand under the mask of the bits the shift
leaves, so that no zero test stands behind the shifter. That takes in
every shift of Thumb code, which has no other kind and keeps a byte or a
halfword with a pair of them. Not RRX, which takes the carry in, and not
with the PC as source or destination. What still waits a clock more
than on the ARM9: a loaded word as the amount of a shift, and the result
of the instruction ahead (or a loaded word) as the shifted operand of an
instruction that also adds, or as the scaled index of an address.
`arm9_pairs` has sixteen of each such pair in a window with the ARM9's
cycles beside them (in Thumb a sum and its shift take 2 clocks, a load
and its shift 3, the pair of shifts that keeps a halfword 2: the ARM9's;
3, 4 and 3.9 before), and `arm9_texel` is the case it was
found in: the inner loop of SPMark04's FillRate test as the benchmark
generates it on the phone, 60 instructions a pixel with 15 loads, 6
multiplies and 7 shifts. The ARM9 takes 88 cycles a pixel. The pipeline
took 92.1 clocks and takes 86.1; with the cycle account on, the window
is the ARM9's 88. `late_shift` checks every kind of shift by a set of
amounts against the same shift by a register, with S the flags as well,
and Thumb's shifts with their N, Z and C.

**The ARM9's cycle counts** (ACCOUNT in `arm925t_execute`, since
2026-12-04 on branch `accuracy`). The pipeline above is quicker than the
ARM9 at most things and slower at a few, and the phone's timing is the
ARM9's. With the phone's caches chosen (the menu's "CPU caches: Real",
`real_caches`), every instruction that finishes A is charged what it
costs on the ARM9, and the next may not finish while clocks are still
owed: a count goes up by an instruction's cost and down by one a clock,
and A waits while it is above zero. The costs are the ones QDProbe read
on the phone: 1; a data operation with a register-specified shift 2; any
taken branch 3; a load into the PC 5; a multiply 2 + m and a long one
3 + m, with m the multiplier's significant bytes (sign bytes do not
count, but for the unsigned long ones); a block transfer a clock a
word, one more for a load, three more with the PC; SWI and an undefined
instruction 3; an instruction whose condition fails 1; and an
instruction that reads the register the one ahead of it loaded 1 more,
2 behind a byte or halfword load (decode says so; not behind a load
whose condition failed, which the phone's time for the firmware's copy
routine shows). Where the pipeline is
the slower one (a redirect costs it 7 clocks more than a right
prediction, the ARM9's taken branch 2 more than an untaken one) the
count goes below zero and what follows runs freely until it is made up,
to 4,096 clocks. Clocks in which the phone's CPU would be waiting for
memory as this one is are not counted: W's request unanswered (a miss, a
walk, an uncached access, a store the full write buffer cannot take), a
line being filled, the fetch waiting for its cache, and the reload that
brings a store to W while the write buffer is full. The reloads behind
any other hold are the pipeline's own clocks and are counted. The memory
bus keeps the phone's pace itself (`rtl/upp/upp_bus.sv`, PACE: the SDRAM
always, with a row of 1 KB open in each of its four banks of 4 MB as
the phone's chip has them, and the flash with the menu's "Flash: Real",
a line of it 46 clocks at the CPU against 20.6 from the SDRAM). A walk
of the tables for a small page, two reads, takes 30.9 clocks when the
two tables lie in different banks and 46.7 when they share one; the
phone's took 28.7 in one run of QDProbe and 45 in the other. With "CPU caches:
32 KB" the account is off and the pipeline runs as described above: that
setting is the fast one.

**The line behind a jump** (FILL_GATE in `arm925t_core`, with the cycle
counts). The fetch runs up to a dozen instructions ahead of execute (the
queue's eight, decode's two, D2 and S), the ARM9's two. A fetch that
missed used to start its line fill at once, so a jump the predictor had
not seen cost a fill of the line behind it before its target could be
fetched: 16 clocks at the phone's pace, and a line of the cache. The
phone fills that line only when the jump is one of the last two words of
its own line. So with the cycle counts on, the I-cache leaves a missing
lookup unanswered until no more than two instructions stand between the
fetch and the end of A (what the ARM9 would be fetching), and a redirect
before that takes the lookup away. The wait is the pipeline's own time,
not a memory wait: the instructions ahead are executing. QDProbe's two
sleds on the system bench (`make -C sim dfill`, sa and sb): 43.5 clocks a
stub where the jump is the stub's third word (the phone 40.6) and 23.3
where it is the second (20.6); both were 42.5 on the board before. The
flash sector-copy bench makes 25 % fewer line fills in the same number
of clocks (there the fills behind jumps ran under its data reads). What
it costs: after the fill the missing word has the whole
pipeline to cross and only two instructions were left to cover that, so
straight code that misses every line takes 3 clocks a line more (ifill
10.1 against 7.1) where nothing around it leaves the count a clock to
give back. Test `arm9_fill_gate_rtl` counts the lines filled.

**No walk for a fetch that is not executed** (WALK_GATE in
`arm925t_core`, at either cache setting: it is not a matter of timing).
The fetch also runs through predicted branches and returns, and a
prediction that is out of date sends it to an address the program does
not go to. The I-TLB's tables used to be walked for such a fetch like
for any other, and the entry stayed, for whatever the address mapped to
at that moment. An ARM9 cannot make that entry: it fetches the two
instructions behind the one it executes and nothing else. EKA1 counts
on it: it moves a process's data chunks in and out of one range of
addresses at every change of process and invalidates the D-TLB alone.
SPMark04's FillRate runs code it has written into its heap; a predicted
return into that code while another process was in left an I-TLB entry
for the other process's memory at the heap's address, and the test was
closed with KERN-EXEC 3 when it came back (on the board with TLB_64,
2026-12-05: until then the page's own entry was nearly always still in
the TLB, so no walk was made; the fault was in the design from the
start). The I-TLB now walks only for a fetch that is the next
instruction to execute: the request itself, with nothing in the fetch
queue, decode, A, M, the skid record or W in the two clocks before and
no fetch answered since (the TLB takes this from registers of its own;
taken straight from the pipeline it cost the fits a quarter of a
nanosecond). Until then the miss waits as it does while a walk runs,
and a redirect takes it away. Test
`arm9_itlb_spec_rtl`: a call taught to go to a page, the page given
other memory with the D-TLB alone invalidated, the call misled there and
taken back, the page given its memory again: the page's routine runs
(the other one's ran before, at either setting).

`arm9_phone` runs QDProbe's 28 CPU kernels, 16 passes each: with the
account on every window is the phone's measured figure (the loop of
subs and bne 4 clocks a pass, four taken branches 16, four multiplies
16 to 28 by the multiplier, four loads with an add that reads them 16,
byte loads 20, a call and its return 10, the branch by pattern 7, 8 and
7.5), but for the block transfers' window, a clock over in sixteen
passes.

The cycle shapes are pinned by tests with exact counts (`arm9_cycles`,
`arm9_slots`, `arm9_branch_slots`, `arm9_predict`, `arm9_brpattern`,
`arm9_condblock`, `arm9_pairs`, `arm9_pcjump`, `arm9_phone`,
`arm9_reload`, `arm9_stream_timing`, `arm9_tail`, `arm9_texel`). Each has two sets of counts in
`sim/cpu/units`: `X-cycles.txt`, the pipeline's own, checked in the runs
with the caches as built (`--big-caches`: the account is off), and
`X-arm9.txt`, checked with the phone's caches (the account is on). The
stages have unit benches there (`make -C sim/cpu units`).

Three sets of registers in the front of the pipeline used to load under a
decision that comes late in its clock; since 2026-12-02 they load without
it, and no clock of the CPU changed (Verification has the checks):

- The fetch queue (`arm925t_fetch`, QUEUE_STAGED). A push is decided by the
  cache's answer for the fetch in F2. The pushed packet is registered whole
  in every clock with a flag and its tail, and the entry takes it in the
  next clock; every read takes the staged packet in place of its entry.
- The predictor's return stack (`arm925t_predict`, STACK_STAGED). A write
  is decided by a repair's action or by the fetch accepted and predicted
  taken. Both possible writes are registered, the stack takes one in the
  next clock, and a read takes the staged write in place of its entry.
- The predictor's training fields (`arm925t_execute`, BTB_FREE). They
  load on every clock with a record in A; only `o_btb_update` waits for
  A's finish, and the predictor reads the fields under it alone.

How the pipeline came to this shape, with the measurements behind each
boundary, is in docs/consults/2026-10-pipeline-design-record.md. That
record was written during the work under the name ARM9V2 and compares
against the ZAP pipeline it replaced; it is history, not a description
of the code.

### The memory system

Derived from ZAP's (rtl/cpu/NOTICE):

- Caches: the ARM925T's geometry, 2-way set-associative with its LRU
  replacement, virtually indexed and tagged, write-back with write
  allocate (and write-through per page, below), 16-byte lines. Each way
  is a tag RAM and a data RAM read at the same set (I: 512 sets, VA[12:4];
  D: 256 sets, VA[11:4]); in the D-cache one LRU bit per set names the way
  to fill next, updated on hits and fills, and in the I-cache the low bit
  of a shift register that steps at every fill does (VICTIM_RANDOM, since
  2026-12-04: the phone's I-cache replaces so, below); an invalid way is
  filled first; a dirty victim
  is written back before the fill. The D-cache keeps each line's physical
  address, so cleaning needs no table walk. A way's valid bits are a live
  flag for every sixteen sets (flip-flops, cleared in one clock by an
  invalidate) and a block RAM with a lane a set, which the first install
  into a dead group rewrites whole; its dirty bits are the same by
  sixteen (`arm925t_cache_tag_ram`, VALID_GROUP; four sets a flag until
  2026-12-02).
- MMU: ARMv4 sections, coarse and fine tables with large, small and tiny
  pages, domains, access permissions with S and R, FCSE PID. Separate I and
  D TLBs, each four buffers, one per page size: 64 sections, 32 large and
  64 tiny pages, direct-mapped, and the small pages in two ways of 256
  entries (a set's ways are replaced in turn). A hardware table walker on the bus.
- TLB_64 (`arm925t_tlb`, since 2026-12-04): with the phone's caches each
  side keeps 64 entries in all, replaced by chance, as the ARM925T's
  fully associative TLB of 64 does. A directory of 64 slots names the
  place (buffer, row, way) of each entry held, and beside every row is
  the slot of the entry last put there. In the clock behind an install
  the new entry takes the slot of the entry its own row put out, else a
  free slot, else the slot a shift register points at, whose entry is
  then dropped by a write to its buffer's generation RAM
  (`arm925t_tlb_buffer`, i_drop). A page dropped is walked for again when
  it is next used, by the real walker. No lookup and no walk passes
  through any of it: the directory is brought up to date while the check
  is stale behind the install. Test `arm9_tlb64_rtl`: 56 pages by turns
  never walk, 80 walk for 36 to 40 % of the accesses on either side and
  with sections among them (37 % by a random choice among 64; the phone
  38 %); with "CPU caches: 32 KB" nothing is limited.
  `arm9_tlb64_mix_rtl` holds what the pages hold while entries go:
  stores, loads, calls and block transfers over 192 pages. On the whole core
  (`make -C sim dfill`, t60 and t80) 3,056 of 8,160 loads from 80 pages
  walk, and a load costs 9.1 clocks more than from 60 pages (the phone
  11.0 more).
- CP15 (`arm925t_cp15.sv`): carries out MCR/MRC while the pipeline waits.

### ARM925T behaviour

Identity and CP15:

- c0 reads the main ID 0x54029252 and cache type 0x05109149 (2-way,
  16-byte lines, 16 KB I, 8 KB D). With TI configuration bit O set the ID
  reads part 0x915, as on QEMU's ti925t. Writes to c0 are ignored.
- c1 control: M, A, C, W, S, R, I and V are writable; bits 6:4 read 1, B
  (bit 7) and the rest read 0. Reset value 0x70 (V is 0 at reset).
- c2 TTB, c3 DACR, c5 FSR, c6 FAR: as ARMv4. FSR and FAR change only on
  data aborts (ZAP also wrote them on uncached accesses); an external
  abort reports status 0b1000. A prefetch abort does not change them.
- c7: the ARM925T operations: c7,c7,0 (flush I+D), c7,c5,0 and c7,c5,1
  (flush I; the entry form flushes the whole I-cache), c7,c6,0 (flush D),
  c7,c10,0 (clean D), the single-line D operations by address (c7,c6,1,
  c7,c10,1, c7,c14,1) and by index (c7,c6,2, c7,c10,2, c7,c14,2, TI operand:
  set from bit 4, way in bit 31), c7,c10,4 (drain write buffer) and
  c7,c13,1 (prefetch I line) as no-ops, c7,c0,4 wait for interrupt. Any
  other c7 operation cleans and flushes both caches. Cache operations reset
  I_max/I_min, as QEMU does.
- c7 line operations of the D-cache (by address: the line that holds
  it; by index: with TI configuration C = 0 both ways of the set, in
  one visit of the tag RAM since 2026-12-05, LINE_ALL): 13 and 14 clocks
  on the bench with the phone's caches (27 and 38 before LINE_ALL, 24
  and 26 before CP_KEEP below).
- c8: flush I, D or both TLBs; the entry forms flush the whole TLB.
- c10 TLB lockdown: stored and read back, no effect.
- c13 FCSE PID: bits 31:25.
- c15 (TI): configuration (c15,c1,0, bits 7:5 and 2:0), I_max (c15,c2,0),
  I_min (c15,c3,0), thread ID (c15,c4,0), wait for interrupt (c15,c8,2,
  and c15,c8,0 as on QEMU). Status (c15,c8,0 read) and everything else in
  c4, c9, c11, c12, c14 and c15 read 0 and ignore writes.
- MCR/MRC from User mode, to a coprocessor other than CP15, CDP, LDC and STC
  are UNDEFINED. A CP15 operation starts only after every older instruction
  has retired, and nothing behind a write goes past decode until the
  write is in W. After a write the instruction stream is fetched again,
  so code after a cache, TLB or MMU change runs with the new state: 16
  clocks (the domain register; 17 until 2026-12-05).
- CP_KEEP (`arm925t_core`, since 2026-12-05): not after a write that
  acts on the data side alone, which changes nothing an instruction
  already fetched depends on: c7 with CRm 6, 10 or 14 and opcode 2 of 0
  to 2 (the D-cache or a line of it invalidated, cleaned or both),
  c7,c10,4 (the write buffer drained) and c8,c6,0 and 1 (the D-TLB).
  Decode is let go in the clock such a write enters W; the instruction
  behind it comes as far as A while the operation runs and waits there
  (the stages behind W take nothing while W is not done), so no data
  access is looked up, checked or walked for until the operation is
  over, and the D-cache's state machine still sees no access when the
  operation starts. 8 clocks for the drain and the D-TLB (17). EKA1
  cleans and invalidates the D-cache a line an operation behind every
  move of a process's data, 52,600 operations a second in Tony Hawk's
  start. With it four clocks came out of the operation itself: a
  write's register is asked for in the clock the write is offered (not
  the next), the D-cache's state machine asks the tag RAM in its first
  clock of the operation, the second way of a set is checked in the
  first way's clock of invalidation when it has nothing to write back,
  and a line operation's end is reported without a clock between.
  `arm9_cp_keep_rtl`: loads, stores, branches, calls, returns, SWI, an
  abort and interrupts directly behind these operations, the kernel's
  loop over a cache of dirty lines, and a bound on the drain's clocks
  that the fetch again does not meet.

Exceptions and modes:

- Control bit V moves the vectors to 0xFFFF0000.
- Alignment faults with bit A: word accesses (LDR, STR, LDM, STM, SWP,
  Thumb loads and stores) not on a word boundary and halfword accesses not
  on a halfword boundary abort with FSR 0b0001 and FAR = the address;
  nothing is transferred and the base is not written back. With A clear,
  unaligned LDR and SWP rotate (ARMv4), STR and LDM/STM ignore the low bits.
- The Thumb SWI and undefined-instruction exceptions return to the next
  instruction.

Instruction set:

- ARMv5 instructions are UNDEFINED: CLZ, BLX (both), BKPT, QADD and
  friends, the 16-bit multiplies, LDRD/STRD, PLD, the "2" coprocessor
  forms, anything with condition NV; Thumb BLX and BKPT.
- An UNDEFINED instruction traps only if its condition passes.
- PSRs have only NZCV, I, F, T and the mode; Q and the reserved bits read 0.
- Interworking as ARMv4T: only BX changes state (POP {pc} and LDR pc do
  not).
- The Thumb BL pair is executed as two instructions, as on the ARM9TDMI
  (each half can be interrupted; a lone second half works).

Memory system:

- Write-through pages (C=1, B=0): stores go to memory at once (through the
  store queue when control bit W is set) and update a
  line that hits; no allocation on a store miss (ZAP treated every
  cacheable page as write-back).
- Single-line D-cache operations (above), used by the Symbian kernel's
  index loops and by drivers for DMA buffers.
- With the MMU on and a cache off, uncached accesses use the physical
  address (ZAP put the virtual address on the bus).
- With the MMU off and the I-cache on, instruction fetches are cacheable,
  as on the ARM920T family (ZAP cached nothing with the MMU off); data
  accesses stay uncached. The firmware's bootstrap runs this way (control
  0x1272 from its first instructions). Uncached, its flash code took about
  20 clocks an instruction, and its delay loops, which count instructions,
  ran about 15 times longer than on the phone.

Bugs fixed in the parts that came from ZAP (found by the tests; fixes to
ZAP's own pipeline, which is gone, are in git history):

- Fine page tables were walked with the coarse layout.
- Page faults reported the wrong domain.
- The CP15 register array had 14 entries, so writes to c14/c15 went out of
  range; the I- and D-cache line-size parameters were swapped (harmless
  while they are equal).
- A load that misses the D-cache is acknowledged at once and its register
  written when the line arrives; that write took the whole word, so byte,
  halfword, signed and unaligned loads that missed returned the wrong
  value (found by the boot bench: the bootstrap's integrity check reads
  the stored digest with LDRB from flash). The D-cache keeps the load's
  format with the miss and applies it (`arm925t_load_format.svh`).
- Instruction fetches were permission-checked as User mode whenever the
  data side's LDRT/STRT flag was set (found by the boot bench: the kernel
  took a prefetch abort in a privileged-only section). Fetches are
  checked in the current mode.
- A cache line write-back could change its address in the middle of the
  burst (found by the bench's bus checker).
- Data accesses are permission-checked in the mode carried with the
  access, not the mode at the time of the check, which a younger MOVS PC
  or MSR may already have changed (found by the full-core boot bench: the
  flash driver's FIQ handler writes through a privileged-only section and
  returns to user mode two instructions later).

Timing changes in the caches (no change in behaviour; the first two cost
cycles):

- Registered bus responses: both cache state machines latch the bus
  acknowledge, error and data of an uncacheable access and complete it in
  a new state (UNC_DONE) one cycle later, so that the bus acknowledge is
  not in the same cycle as the pipeline stall. One more cycle per
  uncacheable access.
- A load that missed the D-cache writes its register in a new state
  (UNLOCK_WR) from a latched value instead of straight from the line
  buffer. One more cycle per load miss.
- The end of a D-cache line fill (2026-11-16). A request that waits for a
  fill (the next miss, or a store to the line being filled) used to be
  looked up again twice after the line was written: by the cache in three
  restore states (RELOOKUP0-2) and then by the CPU for three more clocks
  (its RETRY states), eight clocks from the write to the request's
  acceptance. Now the cache keeps the waiting request on its lookup and
  compare addresses during the fill; when the request has waited through
  the three clocks before the first idle clock, the response in that clock
  is its own and includes the new line (the RAMs' same-edge write bypass),
  the cache says so (`o_fill_kept`) and the CPU presents the request there:
  two clocks from the write (UNLOCK_REG, UNLOCK_WR, accepted). A request
  that arrived in the last two busy clocks is held one or two clocks more
  instead of the CPU's three. A sequential walk of loads (`make -C sim
  dfill`, 16 KB D-cache) costs 19.3 clocks a line where it cost 25.3; a
  load whose word is used at once 20.3 (25.3). A walk that leaves every
  line dirty is unchanged (41.4, was 42.1): there the SDRAM decides, its
  first read word comes 23 clocks after the request when a written-back
  line went before it, 8 otherwise. Since 2026-11-19 the memory bus reads
  ahead (`rtl/upp/upp_bus.sv`): a fill of the 16 bytes behind the last one
  read comes from its read-ahead line, the first word after 2 clocks and
  one a clock, and the walk costs 17.8 clocks a line, the load whose word
  is used at once 16.8. On branch `accuracy` (2026-12-04) the bus reads
  nothing ahead and holds the SDRAM's answers to the phone's measured
  figures (PACE in `rtl/upp/upp_bus.sv`): with the ARM9's cycle counts
  on, the walk costs 26.2 clocks a line there, 20.2 of them the fill, the
  phone's 20.4 to 20.9.

## Differences from a real ARM925T

Functional:

- Replacement in the D-cache is the TI925T's fixed LRU (TI SPRU671; the
  control register's RR bit reads zero), one bit per set; in the I-cache
  it is by chance, which is what the phone's I-cache shows whatever the
  document says. Index operations take
  the TI operand (set in bits 11:4, way in bit 31): with TI configuration
  C clear they act on both ways of the set, with C set on the named way.
- No cache lockdown (c9 reads 0, writes ignored).
- Turning a cache off invalidates it (the valid bits are cleared while the
  cache is disabled). Dirty D-cache lines are lost if the D-cache is turned
  off without cleaning it first; the ARM925T keeps them.
- Store misses and the write buffer (since 2026-11-09, `arm925t_store_queue.sv`):
  with control bit W set and the MMU on, a write-back store miss is posted
  to a sixteen-entry queue of permission-checked physical writes (four
  entries until 2026-12-03) and
  allocates no line, as on the TI925T (read-allocate: TI SPRU671,
  Table 1). Write-through stores (hits update their line as well) and
  bufferable uncached stores (C=0, B=1) are posted too (Table 2). The
  queue drains in order ahead of any later fill, table walk or
  maintenance write, c7,c10,4 waits for it, and a bus error on a posted
  write is dropped. Its size is not the part's (TI gives 17 words) but
  what the phone's bursts show: there the seventeenth store of a burst is
  the first to wait, and each store from then goes in 6.1 clocks after
  the one before (16, 24 and 32 stores cost 17.7, 66.4 and 115.6
  clocks). On branch `accuracy` (2026-12-04) the bus takes a word every
  6 clocks, the first three clocks after it came, and the queue is full
  at thirteen of its sixteen entries, which makes the seventeenth store
  the first to wait here too (20, 69 and 119 clocks, `make -C sim
  dfill`). Until then it was full at sixteen and drained at the module's
  speed (3.1 clocks a word): a burst first waited after about 24
  stores. An
  uncached SWP stays
  synchronous; a store miss whose victim is
  a dirty copy of the same physical line cleans and fills as before; with
  W clear a store miss allocates, as every store miss did until this
  change ([the write-allocation analysis](consults/2026-10-23-codex-walloc-report.md)).
  Tests: walloc_posted_rtl.S, buffer_modes.S; the allocation tests
  (walloc, dstore, dcsize, dhold, dhum) run with W clear.
- The TLBs are a buffer per page size instead of the ARM925T's 64-entry
  fully associative TLBs (measured on the phone: 64 entries on each
  side, replaced by chance): sections, large and tiny pages direct-mapped,
  small pages set-associative (since 2026-11-15). Since 2026-12-04 the
  buffers of a side hold 64 entries between them with the phone's
  caches (TLB_64 above), so a side misses when the phone's does; what is
  left of the difference is that an entry can also be put out by its own
  row, which the phone's TLB has no rows for. With one way, two small
  pages 1 MB apart evicted each other at every access, a two-level walk
  each time, and EKA1's chunks start on megabyte boundaries, so pages at
  the same offset in two chunks did exactly that: the phone's 2D drawing
  ran at 60 to 85 % of a real phone's rate depending on where its buffers
  lay (test `arm9_tlb_assoc_rtl`). The other three buffers can still do
  it (two sections 64 MB apart share an entry; not measured in the
  firmware). Until 2026-12-04 the instruction side walked a page twice
  after a miss: the next fetch address was checked against the entry
  from before the install, and that check started a walk of its own. An
  install now makes the registered check stale on both sides, and no
  walk starts on a stale check. TLB lockdown has no effect. Until 2026-12-04 the
  data side also walked for a page it held when a store had waited
  exactly one clock for the write buffer: the check after the hold used
  entries read for the next instruction's address, and a miss was
  registered after the store had gone into the buffer on the check
  before. With the SDRAM at the phone's pace that was about every 46th
  store of a stream the bus bounds (7.4 clocks a store on the board for
  the phone's 6.1). Such a check starts no walk now (`arm925t_tlb`,
  READ_SAME; test `arm9_store_hold_rtl`).
- An external abort on a cacheable line fill or write-back is ignored (the
  line is filled with the data returned). External aborts on uncached
  accesses and table walks are reported.
- The value stored by STR and STM for the PC is the instruction address +
  8 (as QEMU). This is IMPLEMENTATION DEFINED; the ARM7TDMI and, most
  likely, the ARM9TDMI store + 12.
- Other UNPREDICTABLE cases are this CPU's own, not the ARM9TDMI's: LDM/STM with an
  empty register list, STM with writeback and the base in the list but not
  first, misaligned LDRH/LDRSH with A clear (not rotated as on the
  ARM7TDMI), register-specified shifts with the PC as an operand (not
  + 12), data-processing tests with Rd = 15 (no mode change). These are the ARM7TDMI-specific
  checks of gba-tests that are skipped (Verification).
- Instruction fetch runs further ahead: along predicted paths and up to
  the fetch queue's depth, the ARM9TDMI only the next two
  instructions. With the I-cache off (or an uncached code page) these
  fetches reach the bus, so memory past the end of the executed code can
  be read. Harmless for memory; a read-sensitive device register would
  have to sit right after uncached code to be affected.
- No CP14 (debug communications channel): its MRC/MCR are UNDEFINED. No
  EmbeddedICE, JTAG or ETM.
- Big-endian mode is not available (B reads 0).

Timing (instructions take this pipeline's cycle counts, not the
ARM9TDMI's; see The pipeline above for where the exact counts are kept):

- Eight stages with a branch predictor instead of five without: a
  correctly predicted branch costs one issue slot, a mispredicted or
  unpredicted one a refill of the front end (the ARM9TDMI: three cycles
  for every taken branch).
- Multiplies take a fixed number of clocks; there is no early termination
  by operand size.
- The wait of an instruction that uses a load's value is this pipeline's,
  not the ARM9TDMI's one or two interlock cycles.
- A line is fetched in full on a miss; a store that is not posted (W
  clear, or C=0 B=0) waits until the bus acknowledges it.

Measured on a real N-Gage QD (2026-11-30). `tools/phoneprobe` builds
QDProbe, a program for the phone's menu that times loops against the
64 Hz tick; the same file ran on the core (NGage_20261128.rbf, CPU caches
Real). The results are in `tools/phoneprobe/results`, and
`report.py PHONE CORE` prints them side by side. In clocks, the loop's
own instructions taken off; the full table and the method are in
docs/PROGRESS-LOG.md (2026-11-30):

| | phone | core |
|---|---|---|
| Taken branch | 3 | 1 predicted, 7 mispredicted |
| bl and return | 6 | 2 |
| ldr pc | 5 | 3 |
| add pc, pc, register | 3 | 10 (rarely predicted) |
| MUL | 2 + m, m = 1 to 4 by the multiplier's significant bytes | 2 |
| UMULL, SMULL | 3 + m | 2 |
| ldr and an add that uses it | 3 | 3.75 |
| ldr and an add that does not | 2 | 3.5 |
| ldrb or ldrsh and an add that uses it | 4 | 3.75 |
| stm of 8 and ldm of 8 | 17 | 16 |
| I line fill | 16.3 | 8 to 9 after the line before it, 21 to 22 otherwise |
| D line fill from SDRAM, same row | 20.4 to 20.9 | 13.6 to 17.5 |
| D line fill from SDRAM after a row change | 28.5 | 22.9 |
| D line fill from flash | 46 | 10.8 |
| Store to SDRAM, sustained | 6.1 a word | 3.1 a word |
| Write buffer | 16 to 17 words | 4 to 6 words; since 2026-12-03 sixteen entries, a burst first waits after about 24; on branch `accuracy` after 16 |
| Dirty line's write-back | 32 | 8.5 to 13.6 |
| TLB entries, data and code | 64 and 64 | no miss up to 384 and 120 pages; 64 and 64 since 2026-12-04 (TLB_64) |
| TLB miss | about 30 (the data side 45 in one of two runs) | not measured |
| User::TickCount in a loop | 57.7 | 74.0 |
| Mem::Copy of 64 bytes | 116.5 | 195.0; 181.1 with the sixteen-entry write buffer |

What the phone showed beyond the table:

- The cache geometry is the ARM925T's in every figure (8 KB and 16 KB,
  2 ways, 16-byte lines), and the clock is 104 MHz.
- A store allocates no line, and a load after it still misses, as here
  with W set.
- The phone completes the fill of a line it fetched behind a taken
  branch. With the cycle counts this CPU fills that line when the phone
  does (FILL_GATE above); with "CPU caches: 32 KB" it fills the line
  behind every jump the predictor had not seen.
- Three lines in one D set miss every time on the phone, as with this
  CPU's LRU. Three lines in one I set miss two times in three on the
  phone (QDProbe's second sled, three stubs 8 KB apart: 23.7 clocks a
  stub, 0.7 fills), which replacement by chance gives and an LRU bit does
  not (every one misses, each line being the one just put out). The
  I-cache's way to replace is a shift register's bit since 2026-12-04
  (`arm925t_cache_tag_ram`, VICTIM_RANDOM; `arm9_iways_rtl`: 399 fills in
  600 turns of three lines, 600 before). With four and more lines in a
  set the phone's rows read as a miss every time, where chance gives 86 %
  and more: not looked into.
- The TLBs behave as 64 entries with random replacement: no miss up to
  64 pages, a gradual rise after: 3.3 % of the accesses with 65 pages by
  turns, 6.2 % with 66, 22 % with 72, 38 % with 80, 57 % with 96, 82 %
  with 128. A choice by chance among 64 gives 3.0, 6.0, 21, 37, 58 and
  80 %; entries replaced in turn would miss every time from 65.

The core's own figures, traced on 2026-12-03 (docs/PROGRESS-LOG.md):
- 17 and 24 loads 1 KB apart cost 31.7 and 56.9 clocks a load where 16
  and 32 cost 25.1: gone with the sixteen-entry write buffer (25.1 for
  all four; the phone 31.3).
- A load followed by an add that does not use it cost 1.5 clocks more
  than the two instructions when the next load wrote the same register:
  an independent younger writer of a pending load's destination waited
  in D2 until the load was known to have hit (it must not be overwritten
  by a load that misses and returns late), 4 minus the distance in
  clocks. Since 2026-12-03 it passes, and the load retires in order
  instead when it does not hit at once (The pipeline, above).
- The jump by a register is predicted from the 256-entry table like any
  branch; the probe's sled has more jump sites than the table tells
  apart. Unpredicted it cost 11 clocks (redirect at retirement; bx 9,
  b 6); since 2026-12-03 it is redirected from A like BX, 9 (The
  pipeline, above).
- CP15 operations wait for older instructions to retire.
- Memory is the MiSTer's: SDRAM and flash-in-DDR3 timing, not the
  phone's (docs/UPP_WD2.md).

SPMark04 on the board against a real N-Gage QD is the measure of the
whole: docs/PROGRESS-LOG.md, 2026-11-16.

## Verification

`make -C sim/cpu bins run` assembles the tests and runs them on the RTL
here; `make -C sim/cpu all` runs them on the Verilator machine instead
(`remote`), runs QEMU (`qemu`) and compares (`diff`). `make -C sim/cpu
units` runs the unit benches of the pipeline's parts and the proofs: the
D-cache's lock summary, the cache metadata against its last reviewed
form, the 32 KB cache told to be the phone's against the phone's, and
the checks of the timing changes of 2026-12-02 below.
Results land in `sim/cpu/build/`.

The timing changes of 2026-12-02 (docs/PROGRESS-LOG.md) each have a
check in `sim/cpu/units` that holds the changed part against the part
before the change, read from git at 631b6a0, in every clock:

- `valid_group_miter.py`: the cache unit with its valid flags by groups
  of sixteen, eight and four sets, its dirty writes in their new order
  and the RAMs' write enables, against the unit before: every output and
  the registered metadata, the D-cache's and the I-cache's configurations,
  each as the phone's cache and at 32 KB, 600,000 clocks of random
  requests a pair with resets in the run.
- `fetch_queue_miter.py` and `return_stack_miter.py`: the fetch stage and
  the predictor beside the ones before on the same arbitrary inputs, three
  million clocks each; every output, and for the fetch stage every entry
  of the queue, its pointers and its head.
- `btb_payload.py`: the execute stage's sources differ from the ones
  before in nothing but where the seven training fields are assigned; a
  yosys proof that, from any state, after one clock `o_btb_update` high
  means the fields equal registers loaded under A's finish as before; and
  two predictors on the same inputs, one with its training fields
  scrambled in every clock without an update, equal in every output.
- `mmu_en_copy.py`: a yosys proof that CP15's two MMU enable registers
  are equal after any clock from any state.

Each counts the cases its change could break and fails without them, and
each was tried against faults put into the changed part (the log lists
them). `sim/harness/mdi_miter.py` (`make -C sim mdi-miter`) does the same
for `upp_mdi`'s running flag, and the peripheral bench asserts the flag
against the control word in every clock.

Every test and bench runs the CPU in the core's configuration: the
modules' own defaults, with nothing overridden, and the caches at the
phone's sizes (`real_caches` high). `BENCH=--big-caches` with a `RESULTS`
folder of its own runs the tests at 32 KB. The two cache-size parameters
are for speed trials on a build or a bench run of their own (`VEXTRA`),
not for tests.

The cache setting was checked against the CPU without it (2026-11-27;
119 tests at three bus latencies, every log with its clock and
instruction counts, every signature and trace): at the phone's sizes
equal to the sources before the setting, at 32 KB equal to those sources
built with 32 KB caches. `sim/cpu/units/small_cache_miter.py` holds the
first half in the unit targets: the cache unit built at 32 KB with
`i_small` against the unit built small, every output and the registered
metadata, 400,000 clocks of random requests, for the D-cache's and the
I-cache's configurations.

### Bench

`sim/cpu/tb/tb_cpu.sv` instantiates the wrapper (the generated netlist by
default, `RTL=sv` for the SystemVerilog; the RAM models of `sim/stubs`
with either) with probes into the writeback stage. `sim/cpu/tb/main.cpp` provides 16 MB of RAM at 0, 64 KB at
0xFFFF0000 (high vectors), bench registers at 0xF0000000 (console, stop,
interrupt lines and timers, cycle and instruction counters, a fixed-latency
override) and a bus error everywhere else. It answers the bus after a
random latency (`--lat MIN:MAX`; every test runs at 0:0, 0:3 and 2:9) and
checks the protocol: a request must stay unchanged until acknowledged, and
a burst must continue at the next word. It writes a retirement trace (one
line per instruction or exception with the registers after it) and the
signature area.

Each test (`sim/cpu/tests/*.S`, with `crt0.S` and `test.inc`) checks its
own results (a failed CHECK ends the test with its number) and records
checkpoints (all registers and the CPSR) in the signature.

### Directed tests

- `alu`, `shift`, `mul`: data processing, the barrel shifter, multiplies.
- `late_shift`: the plain shifts that A does itself (LATE_SHIFT), every
  kind by a set of amounts, with the operand from the instruction ahead,
  from a load, from two ahead and from the register file, against the
  same shift by a register; with S the result and the flags, from two
  sets of flags; Thumb's shifts with N, Z and C; a failed condition
  leaves the register and the flags alone.
- `ldst`, `ldm`: loads and stores of every size and addressing mode;
  LDM/STM in every mode, user bank, exception return, base-restored data
  aborts part-way through.
- `modes`, `exc`, `irq`: PSRs and banked registers, SWI and undefined
  instructions (which coprocessor instructions trap), IRQ and FIQ entry,
  masking, nesting, interrupts in Thumb state, a long computation
  interrupted hundreds of times.
- `thumb`: every Thumb format, interworking, BL, SWI and UND from Thumb;
  SP-relative stores read back through another register and the other way
  round.
- `bpred`: a MOV PC, LR that shares a branch-predictor entry with a taken
  branch, called by a conditional BL predicted not taken.
- `tbl_irq`: Thumb BL pairs interrupted at every cycle offset (also
  between the halves), the handler returning as the Symbian kernel does
  (a CP15 write, then LDM ^ with the PC).
- `fiq_movs`, `fiq_perm`: FIQ at every point around the kernel's MOVS PC,
  LR mode switch (the FIQ bank checked), and a privileged FIQ handler
  doing the flash driver's stores to a privileged-only section followed
  by MOVEQS PC, LR back to user mode.
- `cp15`, `v5und`, `align`, `rtl_misc`: CP15 as the firmware uses it, the
  ARMv5 instructions that must trap, alignment faults, and ARM925T details
  QEMU does not model (control register read-as values, PID masking,
  rotated unaligned loads, high vectors, the lone Thumb BL suffix, wait for
  interrupt).
- `mmu_sect`, `mmu_page`: sections, coarse and fine tables with all page
  sizes, domains, permissions with S and R, user-mode accesses, every fault
  type with FSR and FAR, prefetch aborts, LDRT/STRT from a privileged-only
  code section.
- `icache_rtl`, `dcache_rtl`: three lines of one set, code run in turn
  and rewritten behind the cache, or data dirtied in turn and read back
  through an uncached alias; what the cache still holds shows the two
  ways and the LRU choice, and the D-side's index operations act on the
  named way.
- `iprefetch_rtl` (written for the removed I-cache prefetch; it still
  checks the I-cache's sequential and invalidate behaviour): sequential code over 32 lines
  (cold, warm, backward; an execution-bound variant), a branch away from a
  prefetched line, the I-cache invalidates (all and by MVA) with code
  rewritten behind the buffer, and sequential code across a 4 KB page end
  into a page mapped elsewhere (poison at the contiguous address) and up to
  an unmapped page. Exact results, loose cycle shape.
- `cache`, `cache_rtl`: 64 KB through the 8 KB D-cache (evictions and
  write-backs), bytes and halfwords in cached lines, loads of every size
  and unaligned loads that miss, LDM/STM across lines,
  clean and flush by VA and by index with uncached aliases, write-through
  pages, self-modifying code; and what only the RTL can show (dirty data
  stays in the cache until cleaned, line operations touch only their line,
  the I-cache keeps old code until flushed, also with the MMU off).

### Random tests

`sim/cpu/tools/gen_random.py --seed N` writes a seeded random ARM program
(`randN`): data processing with every opcode, condition, S bit and operand
form, multiplies, loads and stores of every size and addressing mode,
LDM/STM, SWP, MSR/MRS and short branches, with checkpoints every 20
instructions. With `--thumb` (`trandN`) it writes a Thumb program: formats
1-5 (shifts, add/subtract, 8-bit immediates, the 16 ALU operations, the
high-register forms), loads and stores of every size with immediate and
register offsets, PUSH/POP, LDMIA/STMIA, ADD Rd, PC and conditional
branches, with checkpoints through an ARM veneer. With `--cache`
(`crandN`, `ctrandN`) the program runs with the MMU on (RAM identity-mapped,
write-back) and both caches enabled, so the same mix hits and misses. The
programs check nothing themselves; the RTL and QEMU (which has no caches)
must agree. Seeds 1-8 of all four kinds run by default (`RAND_SEEDS=...`
for more).

### gba-tests

The ARM and Thumb suites of jsmolka/gba-tests (MIT; the test bodies are in
`sim/cpu/ext/gba-tests`, unmodified) are translated from FASMARM syntax by
`sim/cpu/tools/fasm2gas.py`, with a driver for this bench that records
failures and carries on. The translation was checked against upstream's
prebuilt ROMs: the same 1813 ARM words and 1052 Thumb halfwords, apart
from two padding halfwords.

161 of the 183 ARM tests and 101 of the 109 Thumb tests run; the rest test
ARM7TDMI behaviour that ARMv4 leaves UNPREDICTABLE or IMPLEMENTATION
DEFINED, or need GBA memory (`GBA_SKIP_*` in `sim/cpu/Makefile`):

- ARM 224, 225: PC as an operand with a register-specified shift.
- ARM 234, 235: CMP with Rd = 15 (QEMU makes it UNDEFINED).
- ARM 356, 510: the stored PC (+ 12 on the ARM7TDMI).
- ARM 362: a load from 0x80000000 (no memory there on the bench).
- ARM 408, 409; Thumb 211, 212, 219: misaligned halfword loads.
- ARM 513-515, 530-532; Thumb 227-229: empty register lists.
- ARM 522-529; Thumb 230, 231: STM with the base in the list, not first.

`gba_arm` and `gba_thumb` run on the RTL only. `gba_arm_q` and
`gba_thumb_q` also leave out the unaligned word accesses QEMU aborts on
(ARM 354, 355, 407, 452, 508; Thumb 204, 216, 221, 225, 233) and are
compared with QEMU. armwrestler was not used: it has no licence.

### Comparison with QEMU

`sim/cpu/qemu/run.sh` runs each binary on QEMU's ti925t (`-M none`, 16 MB
of RAM at 0, nothing else, so everything else is an external abort, as on
the bench). GDB, connected through QEMU's stub on a pipe, stops at the halt
loop and dumps the signature area. QEMU also logs every instruction with
the registers before it (`-d exec,cpu,nochain`, one instruction per
translation block). `tools/cmp_sig.py` compares the signatures word by
word; `tools/cmp_trace.py` turns both logs into (PC, registers before)
lists and compares them instruction by instruction. It folds interrupts
and prefetch aborts into the next instruction, treats a Thumb BL pair as
one instruction (QEMU runs it as one, except when the first half is the
last halfword of a 1 KB page), skips registers still waiting for a
background load, and ignores PSR bit 8 and the flags until both first
agree.

Tests tagged `@@ qemu: no` (bench registers, interrupts, high RAM,
ARM925T details) run on the RTL only. QEMU's ti925t differs from the
ARM925T in ways the compared tests avoid: every unaligned word access
aborts even with A clear; c13 adds the unmasked PID; CP14 reads return 0;
PSRs carry the ARMv6 A bit; the second half of a Thumb BLX pair executes.

### The real boot code

Until the release of 2026-11-28 the firmware's boot also ran on the CPU
alone, against a copy of the reference model's devices in the bench
(`sim/cpu/tb/ngage.h`, `--machine ngage`), device access for device access
against the model. That bench booted the firmware with the stand-in for
the cellular software and was last run in October 2026: its copy of the
devices has neither the flash scrambler nor what the unmodified firmware
needs, and its make targets are gone with the stand-in. `tb/ngage.h` and
the option are still in the bench's sources (docs/TODO.md). The firmware
now boots on the whole core, below, and the model that it is compared
with runs the same unmodified images.

- `make -C sim/cpu boot-model` builds the model from git HEAD on the
  Verilator server (`sim/cpu/model/build_linux.sh`: the steps of
  `model/build.sh` for Linux) and runs it on the flash images with the
  release's C: and PMM (`sim/cpu/model/run_model.sh`: `-icount
  shift=4,sleep=off`, RTC at 2004-06-01 12:00:00) with a QEMU plugin
  (`sim/cpu/model/trace_plugin.c`) that logs every device access,
  interrupt and exception, and instructions in a window if asked
  (`MODEL_TRACE=start=N,count=M`).

### The whole core

`sim/harness/coreboot_main.cpp` (`make -C sim coreboot`, on the Verilator
server) runs `NGage.sv`'s `emu` with everything in it: the CPU, the memory
system with the SDRAM chip model and the DDRAM port model, the UPP
peripherals, the LCD and the keypad. The flash images (`tools/mkimage.py`)
go into DDR3 and are marked loaded with a one-word ioctl download each, as
the OSD's load does; an MMC image sits on SD slot 0; MiSTer's RTC is set
to 2004-06-01 12:00:00. The bench writes the LCD picture as a PNG each
time it changes, the audio output as a WAV, the kernel's STI text,
and with `--devlog` every device access and every interrupt and exception
in the plugin's format. `--keys` plays a key script (simulated seconds).

Here the peripherals run in real time (104 MHz clocks), while the model's
time follows its instruction count, so interrupts land on other
instructions. `cmp_dev.py` is exact up to the first timer interrupt that
lands elsewhere; after that `sim/cpu/boot/cmp_flow.py` compares what does
not depend on it: the synchronous exceptions (SWIs, aborts) in order, the
device accesses outside the interrupt controller, timers and CBUS in
order, and the writes per device block.

### Results

The state at the release of 2026-11-16 (docs/PROGRESS-LOG.md), and again
after the renaming of 2026-11-18, which changed no logic:

- The CPU suite: every test at three bus latencies on the generated
  netlist and on the SystemVerilog sources (which checks the sv2v
  conversion), all passing; the tests QEMU can run agree with it in
  signature and instruction by instruction.
- The unit benches and proofs of `sim/cpu/units`.
- On the whole core: `make test` (the device benches and the top),
  `make -C sim flashcopy` and `dfill` (the CPU running the flash driver's
  copy loop and a line-fill walk against the memory system; both end on a
  fixed clock count, which changes with any change in the CPU's cycle
  behaviour), and `hps-read-test`.

## FPGA resources and timing

Whole-core compiles of `NGage.qsf` in Quartus 17.0.2 Lite on the build
server (`./build.sh remote compile`; `tools/seed_sweep.sh` for several
fitter seeds at once). A given source, seed and build date fit the same
every time; the date is the core's version string, and another day's
build of the same source and seed can fit differently (0.2 ns in the one
case measured, 2026-11-20).

- The release, NGage_20261202.rbf (seed 80 of forty, GitHub's build of
  2026-12-02, with that day's timing pass: eight exact changes, each of
  which takes a group of registers out of the failing paths or shortens
  its path; docs/PROGRESS-LOG.md): worst setup slack -1.377 ns at the
  slow 100C corner and -1.384 ns at slow -40C against 104 MHz, with
  2,355 and 1,546 failing endpoints. Hold slack is positive at every
  corner (0.066 ns at the least). 36,502 ALMs (87 %), 41,744 registers,
  481 of 553 M10Ks.
- Its sources' forty seeds, worse of the two slow corners: -1.97 ns on
  average (-1.38 to -2.81), 3,748 failing endpoints and -1,699 ns of
  negative slack a fit at slow 100C. The sources before the pass
  (631b6a0), twenty seeds built the same day: -2.51 (-1.95 to -3.11),
  6,801 and -3,630; on the twenty seeds both have, -1.94 against -2.51.
  36,514 ALMs (36,565 before), 41,726 registers (42,563), 481 M10Ks
  (469: the caches' valid RAMs). A copy of either tree with one unread
  register more, another netlist of the same logic, moves its mean by up
  to 0.25 ns; every copy of the changed tree stays ahead of every copy
  of the one before, by 0.3 ns at the least. The same Quartus under Wine
  on a Mac puts the two trees level (-2.16 against -2.09 over eight
  seeds), with the changes' own path groups gone there too.
- The release before, NGage_20261128.rbf since 2026-11-30 (seed 90 of
  forty, GitHub's build of b81f6bb on 2026-11-28, with the sound stream's
  first buffer taken): -1.706 ns at the slow 100C corner and -1.533 ns
  at slow -40C, hold 0.012 ns at the least, 37,482 ALMs.
- The file it had replaced under the same name (seed 160, GitHub's build
  of bf506ab on 2026-11-28, without the sound fix): -1.600 ns and
  -1.629 ns, hold 0.115 ns at the least, 37,270 ALMs (89 %), 469 of 553
  M10Ks.
- The release of 2026-11-20 (seed 31337, before pull request 10
  and the cache setting): -1.148 ns and -1.321 ns; sixteen seeds of its
  sources lay between that and -1.988 ns. 33,938 ALMs.
- With pull request 10 (2026-11-27, sixteen seeds): -1.621 to -2.148 ns at
  the worse corner, 36.2 k ALMs, 423 of 553 M10Ks. With the caches built
  at 32 KB for the menu's choice (the same sixteen seeds, then twenty
  more built on the 28th): -1.629 to -2.786 ns, mean -2.17 against -1.86
  for the sixteen and -2.18 for the twenty; three of the thirty-six are
  above -1.8 ns. 37.3 k ALMs (89 %), 469 M10Ks. The larger caches' own
  paths join the worst: the D-cache's valid flags (a flag for four sets,
  read through a 256:1 multiplexer from the W address) and its data RAM's
  byte enables.
- So the timing report does not show 104 MHz; the core runs on the board
  regardless. The failing paths are in the CPU (the D-cache's answer and
  the TLB result into the pipeline's hot readers) and, counted by
  endpoints, in the memory side (the CPU's bus address into the memory
  bus's registers, the peripheral bus into the DMA's). What was tried,
  and why only a deeper pipeline is left for the core itself, is in
  docs/PROGRESS-LOG.md (the entries of 2026-11-09, 2026-11-16 and
  2026-12-02).
- Changing any name or any logic in the CPU re-rolls the fit: the worst
  slack then has to be found again over several seeds.

## Plan for the timing-fidelity pass

The goal is ARM9TDMI cycle counts at 104 MHz, without changing behaviour.
Done on branch `accuracy` in December 2026, not as step 2 below has it:
the costs are charged where an instruction finishes A and A waits (The
pipeline, ACCOUNT), the SDRAM is paced on the memory bus and the flash
with the menu's "Flash: Real", and the TLBs hold the phone's 64 entries
(TLB_64). The plan as it was written:

1. Cycle-cost model: a table of ARM9TDMI cycle counts per instruction
   class from the ARM9TDMI TRM (data processing 1, +1 with a register
   shift, +2 when it writes the PC; loads 1 plus the load-use interlock;
   LDM/STM by register count; multiplies by operand size; branches 3;
   exception entry), plus the ARM925T's memory side: cache misses with
   16-byte line fills at the UPP_WD2 memory timing, and the write buffer.
   The phone's own figures for all of these were measured on 2026-11-30
   (the table under Differences from a real ARM925T): they are the
   model's numbers, in place of the manuals'.
2. Clock-enable throttling: a cycle accountant beside the writeback stage
   adds up the ARM9TDMI cost of each retired instruction, and the core
   runs with a clock enable that holds it (all stages, and the bus
   interface's view of time) whenever it is ahead of the accumulated
   ARM9TDMI time. Where the pipeline is faster it waits; where it is
   slower (mispredicted branches) the debt is paid back later. The
   peripherals see accesses at times close to the real phone's.
3. Real cache geometry: done, both caches 2-way with LRU, so that hit
   rates (and so the time between bus accesses) match and the index
   operations address real ways. Still unlike the part: a cache turned off loses its contents (a
   store miss no longer allocates when W is set, see above).
4. Measure with QDProbe against the phone's result
   (`tools/phoneprobe/results`) and against known firmware timing loops
   (the boot's delay loops, the kernel's tick calibration), then tune.

## Remaining gaps

- The timing report misses 104 MHz by about 1.4 ns on the best seed (see
  FPGA resources and timing).
- No cache or TLB lockdown; cache disable discards the D-cache contents;
  external aborts on line fills are lost. The section, large-page and
  tiny-page TLBs are direct-mapped (two sections 64 MB apart put each
  other out).
- Stored PC is + 8 (probably + 12 on the ARM925T).
- Cycle timing is this pipeline's, not the ARM9TDMI's (see the plan
  above).
