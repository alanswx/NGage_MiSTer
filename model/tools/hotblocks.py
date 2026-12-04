#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""The busiest blocks of a model run (model/plugins/hotblocks.c, NGAGE_HOT
in model/run.sh): where the instructions were executed, megabyte by
megabyte, and the busiest blocks disassembled with how often they ran.

usage: hotblocks.py HOT.TXT [BLOCKS]
  BLOCKS  how many blocks to disassemble (default 60)
Needs arm-none-eabi-objdump. Run with python3 -I. Files are read as data
only.
"""
import os
import subprocess
import sys
import tempfile


def disassemble(first, thumb, code):
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
        f.write(code)
        name = f.name
    try:
        cmd = ["arm-none-eabi-objdump", "-D", "-b", "binary", "-marm", "--adjust-vma=0x%x" % first]
        if thumb:
            cmd.append("-Mforce-thumb")
        out = subprocess.run(cmd + [name], capture_output=True, text=True).stdout.split("\n")
    finally:
        os.unlink(name)
    return [l.strip() for l in out if ":\t" in l]


def main():
    lines = open(sys.argv[1]).read().split("\n")
    show = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    n0, n1, _ = (int(x) for x in lines[0].split()[1:])
    n = n1 - n0
    blocks = {}
    for l in lines:
        if l.startswith("block "):
            _, first, thumb, count, runs, code = l.split()
            key = (int(first, 16), int(thumb), code)
            blocks[key] = blocks.get(key, 0) + int(runs)
    rows = sorted((runs * (len(code) // (4 if thumb else 8)), first, thumb, code, runs)
                  for (first, thumb, code), runs in blocks.items())
    rows.reverse()
    seen = sum(r[0] for r in rows)
    print("%.0f M instructions in the window, %.0f M (%.0f %%) in the %d blocks listed in the file"
          % (n / 1e6, seen / 1e6, seen * 100 / max(n, 1), len(rows)))
    by_mb = {}
    for work, first, thumb, code, runs in rows:
        k = (first >> 20, thumb)
        by_mb[k] = by_mb.get(k, 0) + work
    for (mb, thumb), work in sorted(by_mb.items(), key=lambda x: -x[1])[:12]:
        print("  0x%03x00000 %-5s %6.1f %%" % (mb, "Thumb" if thumb else "ARM", work * 100 / max(n, 1)))
    acc = 0
    for work, first, thumb, code, runs in rows[:show]:
        acc += work
        print("\n%08x %s, %d runs, %.2f %% of the instructions (%.1f %% to here)"
              % (first, "Thumb" if thumb else "ARM", runs, work * 100 / max(n, 1), acc * 100 / max(n, 1)))
        for l in disassemble(first, thumb, bytes.fromhex(code)):
            print("    " + l)


if __name__ == "__main__":
    main()
