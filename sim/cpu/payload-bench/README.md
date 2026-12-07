# Original payload CPU benchmarks

Run the same 15 fixed-work kernels used in the original N-Gage CPU comparisons
on this checkout's generated ARM925T RTL. The suite measures retired-PC
windows. Each workload checks its output in the guest and in an independent
Unicorn run. It measures a synthetic memory responder with separate code and
data waits and reports cycles per unit of work.

| Group | Workloads |
| --- | --- |
| SPMark04 | 16 Matrix4 products, 32 Matrix4 transposes |
| GLES | 16 triangle edge setups, 176×208 16-bit fill, 1,023-pixel 16-bit tail, 2,051-byte 8-bit tail |
| Super Monkey Ball | Forward and reverse texture loops |
| Sega Rally | Span, fill, and full 176×208 scan with the original FbsCli helpers |
| Asphalt Urban GT | Table, double lookup, and single lookup loops |
| JPEG | Original Thumb 8×8 error diffusion block |

## Run

Use Python 3 with Unicorn and Pillow 12.1 or later, the GNU ARM cross toolchain
(`arm-none-eabi-gcc`, `ld`, `objcopy`, and `nm`), and the locally
installed `jotego/simulator:arm64` Docker image. The container runs offline
with the selected RTL and testbench copied to the run directory. Proprietary
inputs are supplied from local dumps and stay out of Git.

Point `--rom` at the decoded NEM-4 factory `core.bin`. The SPMark directory
contains `3DTEST.DLL`, `libGLES_CM.dll`, and `TEST.JPG`. The game fixtures
root uses the layout below, which also matches the original project's
`tests/cpu` directory. The runner checks each file it uses against the
previously qualified content hash.

```text
super_monkey_ball/local/SuperMonkeyBall.app
sega_rally/local/6R12.app
asphalt_urban_gt/local/6R67.app
```

From the repository root:

```sh
python3 sim/cpu/payload-bench/run.py --list
python3 sim/cpu/payload-bench/run.py --name baseline \
  --rom /path/to/core.bin --spmark-dir /path/to/SPMark --fixtures /path/to/games
```

The default is all 15 workloads at `0:0` and `2:9` code:data extra waits
with Real caches (16 KiB I-cache and 8 KiB D-cache). Use repeatable
`--case` and `--profile` options for a smaller run. For example, use
`--case fill16_tail --profile 0:0` with the ROM and SPMark directory.
Use `--cache real --cache 32k` to measure both cache geometries in the
same run.

Before measuring an SV change, update the generated CPU with
`make cpu-gen`. The runner measures the generated source selected by the
FPGA project. Each run builds the model once and reuses it across cases.

## Read and compare

Results go to `build/cpu-payload/NAME/result.json`. Use a new name for each
run. The receipt includes input and harness hashes, seven raw windows per
workload and profile, medians across the last five windows, and result
checks. Each result must repeat exactly, and a deliberately wrong output must
fail at the guest result mailbox. The first two windows warm the caches.
The JPEG check also matches the original instruction histogram with explicit
Thumb BL suffix accounting.

Repeat the command with a new name and add
`--baseline build/cpu-payload/baseline/result.json` to print per-workload
cycle and throughput changes. The two runs must use the same testbench,
tool image, guest bytes, reference outputs, cache settings, and wait
profiles. Workloads use the existing synthetic contract where scalar beats
have independent waits and read bursts transfer two halfwords per word.
Cycle counts are for bounded CPU/cache workloads and depend on that
contract. Measurements of physical SDRAM, device contention, or whole
applications require their respective system benchmarks.
