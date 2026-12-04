// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * hotblocks: a QEMU TCG plugin for the reference model. It counts how
 * often each translated block runs in a stretch of guest time and writes
 * the busiest with their code, so that the instructions a benchmark
 * spends its time in can be read (model/tools/hotblocks.py disassembles
 * them and prints the mix).
 *
 *   NGAGE_HOT=FILE,t0=SEC,t1=SEC model/run.sh ...
 *
 * Counters cover guest seconds t0 to t1 (instructions / 62.5 million with
 * the model's default -icount shift=4). FILE is text, written at t1 and at
 * exit:
 *   window N0 N1 N                   the instruction counts
 *   block ADDRESS THUMB N RUNS HEX   a block: its first address, 1 for
 *                                    Thumb, its instructions, how often it
 *                                    was started, its code (the busiest
 *                                    1,500 by instructions executed)
 * A block that reads a device register is started twice (QEMU gives it up
 * at the read and runs the rest as blocks of its own).
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <glib.h>
#include <qemu-plugin.h>
QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

typedef struct { uint32_t first, bytes, n; uint8_t thumb; uint64_t runs; uint8_t *code; } Tb;

static struct qemu_plugin_scoreboard *score;
static qemu_plugin_u64 insns;
static uint64_t n0, n1 = UINT64_MAX;
static bool reported;
static char *outname;
static GPtrArray *all;

static gint by_work(gconstpointer a, gconstpointer b)
{
    const Tb *x = *(Tb *const *)a, *y = *(Tb *const *)b;
    uint64_t wx = x->runs * x->n, wy = y->runs * y->n;
    return wx < wy ? 1 : wx > wy ? -1 : 0;
}

static void report(uint64_t n)
{
    if (reported || !outname) return;
    reported = true;
    FILE *fp = fopen(outname, "w");
    if (!fp) return;
    fprintf(fp, "window %" PRIu64 " %" PRIu64 " %" PRIu64 "\n", n0, n1, n);
    g_ptr_array_sort(all, by_work);
    for (guint i = 0; i < all->len && i < 1500; i++) {
        Tb *b = g_ptr_array_index(all, i);
        if (!b->runs) break;
        fprintf(fp, "block %08x %d %u %" PRIu64 " ", b->first, b->thumb, b->n, b->runs);
        for (uint32_t j = 0; j < b->bytes; j++) fprintf(fp, "%02x", b->code[j]);
        fprintf(fp, "\n");
    }
    fclose(fp);
}

static void tb_exec(unsigned int vcpu, void *udata)
{
    Tb *b = udata;
    uint64_t n = qemu_plugin_u64_get(insns, vcpu);
    if (n >= n1) { report(n); return; }
    if (n >= n0) b->runs++;
}

static void tb_trans(struct qemu_plugin_tb *tb, void *udata)
{
    size_t n = qemu_plugin_tb_n_insns(tb);
    struct qemu_plugin_insn *last = qemu_plugin_tb_get_insn(tb, n - 1);
    Tb *b = g_new0(Tb, 1);
    b->first = (uint32_t)qemu_plugin_tb_vaddr(tb);
    b->bytes = (uint32_t)qemu_plugin_insn_vaddr(last) + (uint32_t)qemu_plugin_insn_size(last) - b->first;
    b->n = (uint32_t)n;
    b->thumb = qemu_plugin_insn_size(last) == 2;
    b->code = g_malloc0(b->bytes + 4);
    for (size_t i = 0; i < n; i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint32_t at = (uint32_t)qemu_plugin_insn_vaddr(insn) - b->first;
        size_t size = qemu_plugin_insn_size(insn);
        if (at + size <= b->bytes) qemu_plugin_insn_data(insn, b->code + at, size);
    }
    g_ptr_array_add(all, b);
    qemu_plugin_register_vcpu_tb_exec_cb(tb, tb_exec, QEMU_PLUGIN_CB_NO_REGS, b);
    qemu_plugin_register_vcpu_tb_exec_inline_per_vcpu(tb, QEMU_PLUGIN_INLINE_ADD_U64, insns, n);
}

static void at_exit(void *udata) { report(qemu_plugin_u64_sum(insns)); }

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info, int argc, char **argv)
{
    for (int i = 0; i < argc; i++) {
        if (g_str_has_prefix(argv[i], "out=")) outname = g_strdup(argv[i] + 4);
        else if (g_str_has_prefix(argv[i], "t0=")) n0 = (uint64_t)(atof(argv[i] + 3) * 62.5e6);
        else if (g_str_has_prefix(argv[i], "t1=")) n1 = (uint64_t)(atof(argv[i] + 3) * 62.5e6);
    }
    all = g_ptr_array_new();
    score = qemu_plugin_scoreboard_new(sizeof(uint64_t));
    insns = qemu_plugin_scoreboard_u64(score);
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans, NULL);
    qemu_plugin_register_atexit_cb(id, at_exit, NULL);
    return 0;
}
