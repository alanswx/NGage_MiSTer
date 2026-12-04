#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""The branch predictor simulation's report (model/plugins/btbsim.c,
NGAGE_BTBSIM in model/run.sh): for each simulated table the branches it
predicted and the kinds it did not, and what those cost the core's
pipeline over the phone's ARM9 (a taken branch is 3 cycles there, an
untaken one 1; the pipeline takes 1 clock for a branch it predicted,
about 4 for an unconditional direct one it had no entry for, and about 8
for the rest).

usage: btbstat.py BTBSIM.TXT [CPI]
  CPI  the phone's clocks an instruction, for the share of the run time
       (default 1.7)
Run with python3 -I. Files are read as data only.
"""
import sys


def main():
    lines = open(sys.argv[1]).read().split("\n")
    cpi = float(sys.argv[2]) if len(sys.argv) > 2 else 1.7
    n0, n1, _ = (int(x) for x in lines[0].split()[1:])
    n = n1 - n0
    branches, taken, other = (int(x) for x in lines[1].split()[1:])
    kinds = [int(x) for x in lines[2].split()[1:]]
    linked = [int(l.split()[1]) for l in lines if l.startswith("linked ")]
    print("%.0f M instructions (%.1f guest seconds), %d branches in 1000, %.1f M taken, %.2f M other transfers"
          % (n / 1e6, n / 62.5e6, branches * 1000 // max(n, 1), taken / 1e6, other / 1e6))
    print("taken, in millions: direct %.1f, conditional %.1f, call %.1f, return %.1f, indirect %.1f"
          % tuple(k / 1e6 for k in kinds))
    if linked:
        print("of the indirect ones %.2f M stand behind \"mov lr, pc\" (calls through a pointer)" % (linked[0] / 1e6))
    print("%-36s %7s %7s %7s %7s %7s %7s | %9s %6s" % ("table (millions)", "right", "right-", "late d", "late",
                                                     "target", "dir", "clocks", "share"))
    for line in lines:
        if not line.startswith("table|"):
            continue
        f = line.split("|")
        ok, ok_nt, late_d, late, target, wrong = (int(x) for x in f[2:8])
        over = late_d * 1 + (late + target) * 5 + wrong * 7
        print("%-36s %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f | %8.1fM %5.1f%%"
              % (f[1], ok / 1e6, ok_nt / 1e6, late_d / 1e6, late / 1e6, target / 1e6, wrong / 1e6,
                 over / 1e6, over * 100 / (n * cpi)))
    print("right: taken and predicted; right-: not taken, not predicted taken; late d: an unconditional direct")
    print("branch without an entry; late: taken, no entry or predicted not taken; target: predicted elsewhere;")
    print("dir: not taken, predicted taken. clocks: what they cost over the ARM9 (1, 5, 5, 7 each), and its")
    print("share of the phone's time at %.1f clocks an instruction." % cpi)
    sites = [l.split() for l in lines if l.startswith("site ")]
    if sites:
        print("the first table's late and target events by branch address (the first 12):")
        for s in sites[:12]:
            print("  %s %8d" % (s[1], int(s[2])))


main()
