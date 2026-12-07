# To do

The open work on the core, in the order it is meant to be taken. The
aims since 2026-12-07 (the user): first that the core meets its timing
at 104 MHz, then that it is fast, which is the better thing for a
player; never below a real N-Gage QD's speed. Accuracy to the phone is
kept where it costs neither, and its small items wait for later
releases. The phone's figures are in the progress log entry of
2026-11-15 (SPMark04: 3D Game 8.05 fps, 3D PolyCount 27.52 Ktriangles/s,
2D Image 37.33 fps, Disk Access 2.64 files/s and the rest).

Difficulty: **low** a parameter or a small block; **medium** new RTL or
stand-in code with some reverse engineering; **high** a large design;
**blocked** needs something we do not have.

With pull request 10 the core runs the original NOS, not the stand-in. The
entries below that name the stand-in describe the core before that: each
needs looking at again under the original NOS before it is worked on.

## In progress

- [ ] **Timing at 104 MHz, on a core built for speed** (the user's plan
  since 2026-12-07; before it, from 2026-12-03: every difference QDProbe
  found first, then timing). No negative slack is the goal, and a best
  seed better than -1.0 ns the first mark (master's is -1.384, seed 80,
  with the version date fixed). Done that day on branch `accuracy`: what
  held the core to the phone's pace is out (the cycle account, the fill
  gate, the SDRAM's and the flash's pace, the limit of 64 TLB entries),
  with the menu's "Flash" and "CPU caches"; the caches are 32 KB each
  and the flash is fast. The fixes and speed-ups of the branch stay.
  Next, in order: the sweep of that tree; the date converter's path
  (`pmm_date`, the worst path of master's best fit at the cold corner,
  22 levels that need not be one clock); then the structural step, one
  more stage on the data side, so that the TLB's check and the cache's
  answer need not reach execute within one clock. Path-by-path cuts and
  seeds alone have held the best seed between -1.15 and -1.7 ns since
  early November.
- [x] **Small-page TLB with two ways** and **caches of 16 KB and 16 KB**:
  released as NGage_20261116.rbf (2D Image 38.0 fps against the phone's
  37.33, 3D score 522 against 485, nothing under the phone).
- [x] **The data line fill's cost** and the phone's own 8 KB D-cache:
  released on 2026-11-16 (the second NGage_20261116.rbf). A request that
  waits through a fill is taken two clocks after the line is written
  instead of eight; with 16 KB I and 8 KB D FillRate is 1.73 Mtexels/s
  (the phone's; it was 1.66) and nothing is under the phone. What is left
  in a fill: 2 clocks to the bus, 8 to the first word, 6 for three more
  (a 16-bit SDRAM, two clocks a word), 2 to install; after a dirty line's
  write-back the SDRAM's first word takes 23.
- [x] **The timing work's exact changes**: released on 2026-11-16 (the
  third NGage_20261116.rbf, seed 50, -1.362 / -1.414 ns; the release
  before: -1.597 / -1.553). The fitter's placement effort at 4, the
  D-cache's relookup multiplexers gone, TLB valid bits as generation
  numbers, the register file's held masks decoded, the D-cache's victim
  line and store merge behind their registers, the memory system's reset
  as a register, two more register sets in the peripheral bus's two-clock
  set. The core is the release before's clock for clock (the same clock
  counts in flashcopy and dfill, the same SPMark04 figures).
- [x] **A read-ahead line for SDRAM line fills** (taken out again on
  branch `accuracy`, 2026-12-04: the phone has none, see SDRAM bus timing
  below): released as
  NGage_20261119.rbf (seed 5, -1.478 / -1.412 ns), since 2026-11-20
  NGage_20261120.rbf (the same sources, seed 31337 of sixteen, -1.148 /
  -1.321 ns). A line fill reads the
  row's next 16 bytes too and the memory bus keeps them for the next fill
  (`rtl/upp/upp_bus.sv`, `rtl/mem/sdram.sv`). On the board 3D Game 8.88 ->
  8.98 fps and PolyCount 28.41 -> 29.67, nothing slower. In `make -C sim
  dfill`, clocks a load: seq 19.3 -> 17.8, use 20.3 -> 16.8, copy 34.2 ->
  21.3, rmw 32.1 -> 25.5; row and two (another row every load) unchanged.
  With it: the board's reset button during an SDRAM read no longer leaves
  the core unable to read the SDRAM.
- [ ] **Timing**: the aims are hardware accuracy, the benchmarks (nothing
  under the phone) and no negative slack (the user, 2026-11-16). What a
  day of measuring says (log, 2026-11-16): the CPU core's own stages are
  1.1 to 1.9 ns short at 104 MHz on this device, with everything else
  given two clocks; what passes between the core and the caches 0.7 to
  1.3 ns. Fitter effort is in (0.26 ns); router effort, a synthesis seed,
  freeing block RAM, a placement region for the core (0.5 ns worse) and a
  register on the D-cache's answer (0.15 ns at most) do nothing. An
  eight-seed mean of one tree is good to 0.2 ns only: trees differ by
  their synthesis result, so compare over several trees and count failing
  endpoints too. Meeting the clock means a deeper pipeline in the core:
  a project of its own, not started, waiting for the user's word. Its
  budget: the 16 KB D-cache gives 3.6 % in the 3D tests and nothing in
  2D Image (1.9 % over the phone). Its first step is measurement: which
  stage splits the core needs.
- [ ] **Held back from the release, to come back with a sweep of their
  own** (2c7623a, ecd84e1): the flash store's registers (lookup, DDR3
  read channel, cached-copy update). They cost a clock on flash misses
  and word reads, and FillRate, on the edge of a whole second, read 1.67
  instead of 1.73 with them: they need the fill rate off that edge first.
  (The return stack's write a clock later came back on 2026-12-02, below;
  upp_haudio is gone since pull request 10.)
- [x] **The timing pass of 2026-12-02** (the log of that day), merged and
  released as NGage_20261202.rbf: eight exact changes, each taking its
  own register group out of the failing paths (the fetch queue, the
  predictor's return stack, the dirty RAM's write side, what starts at
  the MMU enable and at the MDI control word, the predictor's training
  fields) or shortening it (the caches' valid flags, by sixteen sets
  now). No clock changes: the CPU suite's 2,380 result files are those
  of the sources before, and SPMark04 on the board reads what the
  release before read. On GitHub's builds, twenty seeds each on the same
  day, the worst slack is -1.94 ns on average against -2.51, with half
  the failing endpoints; the released seed has -1.38. On the Mac's
  Quartus the worst slack does not move.
- [ ] **Timing leads from that pass's fits**, in their order: the CPU's
  bus address into the memory bus's first clock (the read-ahead line's
  compare and enables, the SDRAM write data); the peripheral bus's
  payload into the DMA's registers, which are written no earlier than an
  access's second clock (a two-clock constraint, with a proof); the NEM-4
  profile flag, a register that changes only when a firmware loads and
  starts 150 failing endpoints a fit, a quarter of them the copies of the
  CPU's reset register (copies for its consumer groups, as the MMU enable
  got); the return stack's top register and the fetch queue's head
  register; the dirty RAM's scan. And one path by itself: the date
  converter's day number (`pmm_date`, up to 22 logic levels in the one
  clock of its start), which fails in every fit and is the worst path of
  all in 11 of that tree's 80 slow-corner reports, the best seed's among
  them. Compare trees on twenty seeds built the
  same day, with a copy that differs by an unread register as the
  control: four seeds of one netlist do not rank changes worth less than
  0.4 ns.
- [ ] **Benchmark runs**: all nine SPMark04 tests once from a fresh C: for
  each candidate core (no second run of the 3D set, no file checks).

## Speed fidelity (the core is faster than the phone here)

**Since 2026-12-07 this section is a record, not a list of work.** The
core is meant to be faster than the phone. Taken out again that day, on
branch `accuracy` (the last tree with them is ed37f72): the ARM9's cycle
account, the gate on line fills, the SDRAM's and the flash's pace with
the "Flash" option and its program times, the limit of 64 TLB entries,
the write buffer's full mark at thirteen, and the "CPU caches" option.
Entries below that give those as done describe the branch until then.
What stays of this section's work: the write buffer of sixteen, the
single walk for an instruction TLB miss, no walk for a fetch that is not
executed or for a check read of another address, the I-cache's
replacement, and the CP15 line operations.

- [ ] "CPU caches: 32 KB" is faster than any phone by design (SPMark04's 3D
  Game 9.69 against 8.98 fps, PolyCount 37.5 against 29.7); the default,
  Real, is the phone's sizes. Built large, the caches cost every build
  about 0.3 ns of mean slack (their valid flags are by sixteen sets
  since 2026-12-02, which shortens that path by a level but does not
  take it out of the failing ones), and the storage tests are 2 to
  7 % lower at 32 KB (the whole-cache clean's 96 more clocks and four
  sets for an operation by index).
- [x] **The phone's own figures** (2026-11-30): QDProbe ran on a real QD
  and on the released core. Table in docs/CPU.md (Differences from a real
  ARM925T), all of it in the log entry of that day; the entries below
  carry its numbers, in clocks.
- [x] Flash bus timing: the memory controller's registers are storage
  and flash reads came at the core's own speed: a D line from flash 46
  clocks on the phone, 10.8 here; system calls whose code is not in the
  cache 804 and 1,286 against 358 and 841. Since 2026-12-04 (branch
  `accuracy`, PACE for the flash in `rtl/upp/upp_bus.sv`) the menu has
  "Flash: Fast / Real": with Real a line read's words are answered at
  the phone's pace, counted from the request, so a line the core must
  first fetch from its own store ends when any other does: 46 clocks at
  the CPU in `make -C sim dfill` (fseq, ffar), 11 with Fast. Reads
  outside bursts go through the halfword engine and are not paced. On
  the board with Real the probe's loads from the ROM take 50.6 clocks a
  line (51.0), and a system call with none of its code in the cache 785
  clocks more than without (804).
- [ ] **With "Flash: Real" the core is slower than the phone in places
  the flash's speed had hidden**: SPMark04's 2D Image 36.83 fps against
  the phone's 37.33, and Tony Hawk is closed with ViewSrv 11 between 22
  and 24 s after its start (the view server's limit missed; nothing of
  the kind with Fast, and seven other games start). So Fast is the
  menu's default. Measured 2026-12-05 on a build with the flash's pace
  adjustable: Tony Hawk is closed with a flash line of 46, 43 and 40
  clocks and not with 34, and still with 46 and the cycle account off:
  1.0 to 1.9 million clocks a second too many in that start, and not
  the instructions' cycle counts.
- [ ] **A CP15 write costs more here than on the phone** (as it was:
  17 clocks and more, the pipeline behind it emptied and fetched
  again; clean and invalidate a D line by index 38, 74 with the caches
  as built). EKA1 cleans and invalidates the whole D-cache a line an
  operation behind a move of chunks: 52,600 operations a second in Tony
  Hawk's start, 605,000 in all. Done so far, 2026-12-05: the two ways
  of a set in one visit of the tag RAM (LINE_ALL, 26 clocks), then no
  fetch again behind the writes of the data side and four clocks out of
  the operation (CP_KEEP): 14 clocks by index (26 as built), 13 by
  address, 8 for the drain and the D-TLB; the domain register and the
  other writes 16. Over that start it is 24 clocks less for each of
  the 605,000, 14.5 million clocks, where the build with the flash's
  pace adjustable says the start is late by 12.7 to 25.4 million:
  whether that is enough is for the board to say (not run yet). The
  cycle account does not hide the cost: it charges a CP15 write one
  clock and lets what follows run freely until 4,096 clocks are made
  up, and a pass over the cache (512 operations) is behind by more than
  that at 38 clocks and at 14. Open:
  - what the phone takes for one is not known (a QDProbe row cannot ask
    it in user mode; a row that times a call to another process could),
    and the account's one clock is the least it can be;
  - the clocks of a dirty line's write-back are counted as the
    pipeline's own, though the phone's bus takes them too: of no
    effect while a pass is behind by more than the 4,096 clocks, a
    run ahead of the phone of up to that once the operation is quicker;
  - two more clocks are to be had (W finished straight from CP15's
    answer, the tag RAM's answer a clock sooner), each with paths into
    W's completion or the cache's handshake;
  - the domain register is written 4,800 to 9,400 times a second in
    the games at 16 clocks: 0.1 % of the time, left as it is.
- [x] SDRAM bus timing. Measured on the phone: a line 20.4 to 20.9 clocks
  (28.5 after a row change) against 13.6 to 17.5 (22.9) here; a store
  6.1 a word against 3.1; a dirty line's write-back 32 against 8.5 to
  13.6. Since 2026-12-04 (branch `accuracy`, PACE in
  `rtl/upp/upp_bus.sv`) the bus holds the SDRAM's answers to the phone's
  figures and reads no line ahead: in `make -C sim dfill` a line 20.2,
  after a row change 28.0. On the board since that day (QDProbe's rows
  of 2026-12-04, the last build's): a line that misses 23.4 clocks
  against the phone's 23.7, after a row change 31.0 against 31.3, a
  store 6.1 against 6.2; SPMark04's 2D Image, the near one, 37.3 to
  37.4 fps against the phone's 37.33.
- [x] The write buffer: sixteen entries since 2026-12-03 (the phone 16 to
  17 words, four entries before). QDProbe on the board: a burst first
  waits after about 24 stores (6 before, the phone 17: the entries drain
  at 3.1 clocks a word here against 6.1, which is the bus timing entry
  above), Mem::Copy of 64 bytes 181 clocks (195), and the 17 and 24
  loads 1 KB apart cost what 16 and 32 do.
- [ ] Flash program and erase times and the MMC clock (26 MHz against
  8.66 MHz, `MMC_DIV`, left fast at the user's word): Contacts, Calendar
  and Disk Access run 1.3 to 5.8 times the phone. The program time has a
  figure from the phone since 2026-12-04: QDProbe writes a file of 64 KB
  to C: in 63 and 71 ticks of 1/64 s there; on the board, with the
  flash's reads at the phone's pace, in 49 with the assumed 10 us a word
  and in 55 with 14 (1.5 ticks a microsecond: the phone's 63 is 19 us;
  a run with 18 us took 88, with an erase in it), and SPMark04's
  Contacts (the phone 2.37 a second) is 3.00 with 10 us and 2.29 with
  18 (17 us). "Flash: Real" programs a word in 16 us
  (`rtl/board/nor_flash.sv`, real_pace), which keeps both at or above
  the phone's; Fast keeps 10 us. The 16 is not yet on the board.
  Calendar and Disk Access are still 2.7 and 6.5 times the phone's with
  Real (6.27 and 17.30): the erase time (0.7 s a sector, assumed) has no
  figure, and the card's clock is the user's choice.
- [x] CPU cycle timing: no branch predictor on the phone (a taken branch
  3, bl and return 6, here 1 and 2), MUL of 3 to 6 and long multiplies of
  4 to 7 (here 2). Since 2026-12-04 (branch `accuracy`, ACCOUNT in
  docs/CPU.md) every instruction is charged the ARM9's cost and the next
  waits while clocks are owed, with "CPU caches: Real"; "32 KB" runs the
  pipeline as it is. In simulation QDProbe's 28 CPU kernels take the
  phone's measured clocks (`arm9_phone`). On the board since that day:
  the probe's CPU rows are the phone's but for the branch by a 32-bit
  pattern (8.1 against 7.4) and on a random bit (9.0 against 8.5).
- [x] The instruction side walked a page twice after a TLB miss (found
  2026-11-15): the fetch address behind the walk was checked in the
  install's clock against the entry from before, and that check started
  a second walk. Since 2026-12-04 an install makes the registered check
  stale on both sides and no walk starts on a stale check
  (`arm925t_tlb`; `arm9_tlb_assoc_rtl` holds that code and data make the
  same number of walks). On the board since 2026-12-04 (2180a92). (The
  rate given here at first, "both TLBs emptied 5,900 times a second in
  FillRate", came from a plugin that counted a conditional instruction
  when it did not run: the I-TLB is emptied by entry 17 times a second
  there, the D-TLB 88 times.)
- [x] A walk of the tables cost more than the phone's: 46.7 clocks for a
  small page (`make -C sim dfill`, tw3) against 28.7 on the phone, and
  45 in one of its two runs. Two causes, both in the memory, mended
  2026-12-04. The bus's pace knew one open row of the SDRAM in all; the
  phone's figures are those of a row open in each of four banks (28.7:
  the two tables in two banks, no change of row; 45: in one). And the
  core's own SDRAM module had its banks by address bits 13:12, so two
  reads in different banks of the phone met in one bank of the module
  whenever those bits agreed; its banks are the phone's now (bits
  23:22). In the bench a walk is 46.7 clocks with the tables in one bank
  and 30.9 with them in two. Not yet on the board.
- [x] The TLBs held more than the phone's: no miss up to 384 data pages
  and 120 code pages by turns, where the phone misses from 65 on either
  side (about 30 clocks a miss, the data side 45 in one of two runs).
  Since 2026-12-04 (TLB_64 in docs/CPU.md) a side's buffers hold 64
  entries between them with the phone's caches, the entry to go taken
  by chance: `arm9_tlb64_rtl`, 56 pages never walk and 80 walk for 36 to
  40 % of the accesses (the phone 38 %). On the board (ca38b93, seed
  70) QDProbe's data pages miss from 65 on at the phone's rates (3.7
  clocks a load with 65 pages against 3.70, and 45 clocks a walk, the
  phone's first run), the code pages from 66 on; SPMark04 was closed
  with KERN-EXEC 3 on that build, which was the entry below.
- [x] **The I-TLB's tables were walked for fetches the program never
  made** (a predicted branch or return that is out of date), and the
  entry stayed for whatever the address mapped to then. EKA1 invalidates
  only the D-TLB when it moves data chunks at a change of process, so
  such an entry for another process's memory survived: SPMark04's
  FillRate, which runs code in its heap, was closed with KERN-EXEC 3 on
  the board once the TLB dropped entries (2026-12-05). In the design
  from the start, at either cache setting; seen only with TLB_64 because
  the right entry was otherwise nearly always still held. Since
  2026-12-05 (WALK_GATE in docs/CPU.md) the I-TLB walks only for a
  fetch that is the next instruction to execute (`arm9_itlb_spec_rtl`).
  Not yet on the board.
- [ ] Section, large-page and tiny-page TLBs are still one way: two
  sections 64 MB apart put each other out at every access, which the
  phone's fully associative TLB does not do. Not measured in the
  firmware.
- [x] The phone's I-cache replaces at random (three lines in a set miss
  two times in three, here every time). Since 2026-12-04 (branch
  `accuracy`, VICTIM_RANDOM in docs/CPU.md) the I-cache's way to replace
  is a shift register's bit: two in three in simulation. On the board
  three stubs in one set take 24.5 clocks a stub against the phone's
  23.7. (The line the phone fetches behind a taken branch is filled as
  the phone fills it since the same day: FILL_GATE, below.)

## Speed fidelity (the core is slower than the phone here)

Found by QDProbe on 2026-11-30. The aim is never below the phone.

- [ ] A mispredicted branch costs 7 clocks more than a predicted one, the
  phone's taken branch 3: a branch taken every other time made its loop
  11.5 clocks against 7.5, the probe's 32-bit pattern 8.7 against 7.4, a
  branch on a random bit 9.0 against 8.5. Since 2026-12-04 (branch
  `accuracy`, DIR_HISTORY in docs/CPU.md) the predictor keeps each
  branch's last two outcomes: on the board the alternating loop takes
  4.5 clocks a pass and the 32-bit pattern 8.1. The random bit is as it
  was; it would equal the phone with the redirect one clock shorter (a
  conditional branch settled in S with A's flags: a path behind the ALU
  into the fetch address; left until the cycle accountant shows whether
  it matters).
- [ ] A jump by a register (add pc, pc, register) costs 10 clocks against
  3. It is predicted from the table like any branch, and the probe's
  sled had more jump sites than the table of 256 told apart (32 of the
  stubs; the table has 2,048 entries since 2026-12-04, TABLE_2048 in
  docs/CPU.md, which tells 256 of them apart: on the board 256 stubs
  take the phone's 5.1 clocks, 384 take 7.8 against 5.2). Since 2026-12-03 (branch `accuracy`, not merged) an
  unpredicted one and a `mov pc` with the wrong target are redirected
  from A, 9 clocks in place of 11; a predicted `add pc` with the wrong
  target and a load into the PC still wait for retirement. On the board
  a stub of the probe's sled takes 10.2 clocks against the phone's 5.2
  (12.1 before). What is left is the pipeline's length (the
  mispredicted branch above): any redirect from A costs 7 clocks more
  than a right prediction.
- [x] A load followed by an add cost 3.75 clocks when the add used the
  value and 3.5 when it did not; the phone 3 and 2. The probe loads one
  register four times, and a younger writer of a pending load's
  destination that did not read it waited in D2 until the load had hit.
  Since 2026-12-04 (branch `accuracy`, not merged) the writer
  passes, and a load with such a writer behind it retires in order when
  it does not hit at once (docs/CPU.md, The pipeline). On the board the
  probe's passes take 14.0 and 10.0 clocks against the phone's 16.1 and
  12.1 (17.0 and 15.9 before).
- [ ] A block transfer whose condition fails cost a clock a register,
  the phone one cycle. Found 2026-12-04 behind Mem::Copy of 64 bytes
  (181.1 clocks against 116.5): the firmware's copy routine picks its
  ldm/stm pairs by condition, fourteen of them in every copy of 16 to
  255 bytes. Since the same day (branch `accuracy`, COND_TRIM in
  docs/CPU.md) decode ends such an instruction once the flags are
  settled: four failing pairs of eight registers 12 clocks in simulation
  (64 before). On the board Mem::Copy of 64 bytes takes 120.4 clocks
  (116.5): 3 % are left.
- [x] A small system call in a loop: User::TickCount 73.8 clocks against
  57.7 to 61.7. It did not move with the reloaded register, and by two
  clocks with the earlier redirect of a jump by a register. Found
  2026-12-04: the kernel writes the SPSR and the domain register and
  changes mode around every call, and each of those emptied the branch
  predictor, so the code behind every call (4,800 to 9,400 a second in
  the games) learned its branches again. The predictor keeps its
  entries now (PRED_KEEP in docs/CPU.md). On the board it stood at 67.4
  after that. Found the same day: the kernel's dispatcher calls the
  function through a pointer (mov lr, pc; ldr pc), which the predictor
  did not take for a call, so the function's return and the return to
  the caller were both predicted wrong. They are calls now (LINK_CALL in
  docs/CPU.md), and the kernel's way into user mode behind the call
  (mov lr, pc; movs pc, lr) is not: taken for one at first, it put its
  own address on the return stack and the row did not move. On the
  board with both: 60.2 clocks, between the phone's two runs. (Left in
  it: the exception's entry and return, each a redirect from
  retirement, which the cycle account makes up for.)
- [ ] An instruction that shifts the result of the one ahead waits a
  clock for it, and two behind a load; the ARM9 none and one (the
  shifter is in S, the ALU in A). Found 2026-12-04 in the inner loop of
  SPMark04's FillRate test, which the benchmark generates at run time:
  92.1 clocks a pixel against the ARM9's 88, with nothing for the cycle
  account to hold back. Since the same day (LATE_SHIFT in docs/CPU.md)
  a plain shift, MOV with a shift by a constant and without S, is
  shifted in A: the loop takes 86.1 clocks, and 88 with the account on
  (`arm9_texel`); on the board FillRate reads the phone's 1.73 (1.66
  before). The shifts that set the flags are shifted there too,
  which are every shift of Thumb code: the pair of them that keeps a
  halfword took 3.9 clocks and takes the ARM9's 2. Still a clock over
  the ARM9 (`arm9_pairs`): the result of the instruction ahead or a
  loaded word as the shifted operand of an instruction that also adds,
  or as the scaled index of an address; a loaded word as the amount of
  a shift.
- [x] The branch two instructions behind a return by mov pc, lr or a
  load of the PC (bl f; cmp r0, #0; bne) was never learned when the
  pipeline ran freely: its update for the predictor came in the clock
  of the return's and was dropped. Since 2026-12-04 it waits a clock
  (TRAIN_HOLD in docs/CPU.md; `arm9_train_hold_rtl`).
- [ ] A jump to a code line that is not in the cache and does not follow
  the last one filled: a sled stub cost 32.9 against 20.6, and 42.5 with
  the SDRAM at the phone's pace. The fetch runs a dozen instructions
  ahead and filled the line behind every jump the predictor had not
  seen; the phone fills it only behind a jump in the last two words of
  a line. Since 2026-12-04 (branch `accuracy`, FILL_GATE in docs/CPU.md)
  a fill waits until the missing word is what the ARM9 would be
  fetching: 23.3 clocks a stub on the system bench (and 43.5 against
  the phone's 40.6 for the sled whose jumps are in the third word).
  What is left is the jump itself, the entry above. On the board 23.4
  clocks a stub against the phone's 20.3, and 43.5 against 40.6 for the
  sled whose jumps are in the third word (every other line); with a
  stub in every line that sled takes 29.2 against 20.6.

## Things a player can run into

- [ ] The UEMK's clock interrupts: rtc.dll sets the clock in nine steps
  that wait for UEMK interrupts 15 and 12 (register 21 bits 0 and 3, masks
  in register 22; cbus.dll reads them when CTSI status bit 15 at
  `0x0C150100` is set) and writes minutes and hours to registers 2 and 3,
  with bit 7 of 3 set for one purpose and clear for the other (the time's
  load and the alarm; which is which is open). The core makes none of it,
  so a time set in the phone is never stored as set; the date comes from
  MiSTer's clock at each start instead (`rtl/mister/pmm_date.sv`), and a
  time set in the phone lasts until the next start (medium).
- [x] Game audio with the original NOS: PCM goes through MDI to the DSP
  peer (`rtl/upp/upp_dsp_pcm.v`, `upp_pcm.v`). Listened to on a MiSTer on
  2026-12-01 with the release NGage_20261128.rbf: it works.
- [ ] The original N-Gage's firmware 4.03 in this core: not run through on
  a MiSTer (docs/FIRMWARE-PROFILES.md, "Remaining validation").
- [ ] A boot of the whole core against the reference model, now that both
  run the unmodified firmware: `make -C sim coreboot` with `--devlog` and
  `make -C sim/cpu boot-model`, compared by `sim/cpu/boot/cmp_flow.py`. Not
  run yet with these images (medium; the core's run takes hours).
  `boot-model` itself has not been run since its change of 2026-11-28: the
  build server no longer has the glib and pixman development files that
  `sim/cpu/model/build_linux.sh` takes as its DEPS_ROOT.
- [ ] The model's first start depends on the two group 50 records in
  `releases/boot2.vhd`: without them Startup.app asks NOS for one before
  NOS has written them and waits for ever, where the core has them written
  in time (`tools/mkpmm.py` has the story). Which of the model's timings
  makes the order differ is not known (low).
- [ ] Left from the stand-in, to go at the core's next change: the RTC
  date register at `0x0C1F0100` (`rtl/upp/upp_periph.sv`, `upp_cbus.sv`,
  `model/hw/ngage_cbus.c`), the comments in `rtl/upp` and `NGage.sv` that
  speak of the stand-in or its audio device, and `NGage.sdc`'s two-clock
  set, which still names `upp_haudio`'s rate accumulator (it matches
  nothing now; `upp_pcm`'s `facc` is written from the MDI side; the
  paths from `upp_mdi|control` are gone since 2026-12-02, when the
  running flag became a register, and those from the bus's error
  and the grants into the audio blocks meet timing in all but one fit of
  twenty or forty). And in the CPU's bench: `sim/cpu/tb/ngage.h` and
  `main.cpp`'s `--machine ngage`, the October copy of the model's devices,
  which no target uses any more (low; the CPU suite has to be rerun after
  it).
- [ ] What the phone's DSP does with a sound buffer longer than a half
  (docs/UPP_WD2.md, "The DSP's PCM playback"): the core plays it past the
  half's end, into what the other half holds by then (low).
- [ ] Requests of Symbian's side that NOS answers on the phone through a
  network: dialling a number, network search, GPRS, SMS. With the test SIM
  and no radio NOS answers them itself; what each shows on the phone has
  not been gone through (low to medium each).
- [ ] The System Agent's current-call variable (`0x100052CB`), which the
  Phone app publishes once its call engine is up: not in our notes. Left
  unknown, games take it for a call in progress (Snakes pauses its music
  at start; github.com/plasticbugs/n-gage, docs/hardware.md section 8).
  Check what our boot leaves there (low).
- [ ] Sound in Java games, tones and a second audio stream: never checked
  (low to test, medium to fix).
- [ ] Vibration to gamepad rumble: Call of Duty, Shadowkey and Worms World
  Party carry the vibration library (medium). The path, half traced on
  2026-11-16: the games' `VIBRACTRL.DLL` (N-Gage SDK 2.5; it reads the
  profile's `VibrAlert` setting) loads the ROM's `vbrdrv.dll`
  (`0x510EE1C0` in 4.10), which calls DSClient.dll: start and stop
  (its export slot at `0x50FF6DFC`, with 0 and 1) and an intensity of 0
  to 40 (two fifths of the caller's 0 to 100, `0x510EE3D4`). From DosSrv on it is a modem
  message, not a UEMK access of ours: on the first N-Gage's firmware it is
  resource `0x1C`, message `0x0C` with `[10]` on/off and `0x0E` with
  `[10]` the level 0-100, each answered with the message number + 1
  (github.com/nortido/NGage-MiSTer, `hps/guest/nos_isi.c`). Open: see the
  request our firmware sends (a game with vibration on, the stand-in's
  log), answer it and give the level to the gamepad.
- [ ] Bluetooth play between two cores: a link at HCI level, not a radio
  (high).

## Accuracy with little to show for it

- [ ] Check the stand-in's replies against the decoded NOS code; a real
  IMEI (medium).
- [ ] The rest of the UEMK: power-off, lights, charger, RTC alarm, its
  interrupt line (low to medium).
- [ ] The display: the panel's reset line (GENIO4, which lcd.ldd pulses)
  and its tearing-effect line (GENIO28, which nothing in the Symbian ROM
  reads) are not connected; the bus timing and the panel's refresh rate
  are assumed; power-on delays are missing (low).
- [ ] TLB lockdown, write-buffer depth (4 entries against 17 words), a
  cache switched off loses its contents (medium).
- [ ] Interrupt sources that never fire (LCDBuffer, FlashCopyRdy,
  infrared, the GPIOs), the OS-timer status (low to medium).
- [ ] Clock switching and sleep on the 32 kHz clock (medium).
- [ ] MMC card extras (stream read, erase, lock); flash lock state and
  sector map (low).
- [ ] Serial ports, infrared, microphone (medium).
- [ ] JTAG, EmbeddedICE, big-endian mode (medium, never exercised).

## Blocked

- [ ] The DSP and the real audio path: type and code unknown. NOS runs
  against a peer that answers at the message level
  (`rtl/upp/upp_mdi_peer.v`).
- [ ] The radio chain. The SIM is a test card with made-up identities
  (`rtl/upp/upp_test_sim.v`).
- [ ] The ASIC's boot ROM: never dumped.
- [ ] The LCD controller's identity: needs a module taken apart.

## Standing

- [ ] 104 MHz timing closure: see "Timing" under In progress.
- [ ] The development board's wrong bits on file reads (2026-11-14/15):
  one bit of its own memory, physical `0x1908D7F4` bit 30, takes no
  writes (found 2026-11-16, memtester agrees); not the core. Linux is
  kept off that page since 2026-11-16 (a reservation in the boot loader's
  `u-boot.txt`). The read probes around board sessions are dropped.
