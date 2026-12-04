#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""The instruction-cache simulation's report (model/plugins/icsim.c,
NGAGE_ICSIM in model/run.sh): the lines each simulated cache filled, how
many of them from the ROM (the flash), and how far behind the last branch
the missing words of the first cache stood.

usage: icstat.py ICSIM.TXT
Run with python3 -I. Files are read as data only.
"""
import sys


def main():
    lines = open(sys.argv[1]).read().split("\n")
    n0, n1, _ = (int(x) for x in lines[0].split()[1:])
    n = n1 - n0
    blocks = int(lines[1].split()[1])
    print("%.0f M instructions (%.1f guest seconds), %.1f M blocks (%.1f instructions each)"
          % (n / 1e6, n / 62.5e6, blocks / 1e6, n / max(blocks, 1)))
    print("%-36s %10s %10s %8s %10s" % ("cache", "fills", "from ROM", "in 1000", "flushes"))
    for l in lines:
        if l.startswith("cache|"):
            f = l.split("|")
            fills, rom, flushes = int(f[3]), int(f[4]), int(f[5])
            print("%-36s %10d %10d %8.2f %10d" % (f[1], fills, rom, fills * 1000 / max(n, 1), flushes))
    behind = [[int(x) for x in l.split()[1:]] for l in lines if l.startswith("behind ")]
    run = [int(l.split()[2]) for l in lines if l.startswith("run ")]
    total = sum(b[1] + b[2] for b in behind) or 1
    print("the first cache's fills by instructions behind the last branch (0 = a taken branch's target):")
    print("%8s %10s %10s %7s %9s %s" % ("behind", "ROM", "RAM", "share", "to here", "instructions there"))
    acc = 0
    for (i, rom, ram), r in zip(behind, run):
        acc += rom + ram
        print("%8s %10d %10d %6.1f%% %8.1f%% %6.1f%%"
              % (("%d+" % i) if i == len(behind) - 1 else i, rom, ram, (rom + ram) * 100 / total, acc * 100 / total,
                 r * 100 / max(sum(run), 1)))
    for l in lines:
        if l.startswith("pc "):
            _, a, c = l.split()
            print("  line %s %s" % (a, c))


if __name__ == "__main__":
    main()
