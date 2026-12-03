#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""CP15's two MMU enable registers are one register twice.

arm925t_cp15 has o_mmu_en for the instruction side and o_mmu_en_d, kept
apart from it for the fit, for the data side. Proved with yosys on the
module as sv2v converts it: from any state, after one clock the two are
equal, whatever the inputs (reset among them). A copy made wrong (loaded a
clock late) must fail the same proof.
"""
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[3]
out = root / 'sim/cpu/build/mmu-en-copy'
out.mkdir(parents=True, exist_ok=True)
verilog = subprocess.check_output(['sv2v', '-I', str(root / 'rtl/cpu'), '--top=arm925t_cp15',
                                   str(root / 'rtl/cpu/arm925t_cp15.sv')], text=True)
assert verilog.count('o_mmu_en_d <= r[1][0];') == 1 and verilog.count('o_mmu_en <= r[1][0];') == 1
end = verilog.index('endmodule', verilog.index('module arm925t_cp15'))
check = '\talways @* assert(o_mmu_en == o_mmu_en_d);\n'
command = 'read_verilog -formal %s; prep -top arm925t_cp15; flatten; memory_map; chformal -lower; ' \
          'sat -seq 2 -prove-asserts -prove-skip 1 -verify'
(out / 'proof.v').write_text(verilog[:end] + check + verilog[end:])
with (out / 'proof.log').open('w') as log:
    subprocess.run(['yosys', '-p', command % 'proof.v'], cwd=out, stdout=log, stderr=subprocess.STDOUT, check=True)
assert 'SUCCESS!' in (out / 'proof.log').read_text()
late = verilog[:end].replace('o_mmu_en_d <= r[1][0];', 'o_mmu_en_d <= o_mmu_en;')
(out / 'broken.v').write_text(late + check + verilog[end:])
broken = subprocess.run(['yosys', '-p', command % 'broken.v'], cwd=out, capture_output=True, text=True)
assert broken.returncode != 0 and 'FAIL' in broken.stdout.upper(), 'the proof passes on a copy loaded a clock late'
print('PASS: o_mmu_en_d equals o_mmu_en after any clock, from any state')
