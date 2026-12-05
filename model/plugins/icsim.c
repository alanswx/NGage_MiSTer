// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * icsim: a QEMU TCG plugin for the reference model. Every instruction
 * executed goes through simulated instruction caches (the phone's: 16 KB,
 * two ways, 16-byte lines), so a run tells how many lines a stretch of the
 * firmware fills, from which memory, and how far behind the last branch
 * the missing word stands (model/tools/icstat.py prints the report).
 *
 *   NGAGE_ICSIM=FILE,t0=SEC,t1=SEC model/run.sh ...
 *
 * The distance matters to the core, not to the phone: the ARM9 has the
 * missing word in execute two cycles after its line arrives, this pipeline
 * six clocks after, and it may start the fill early only where no
 * instruction ahead of the word can still change the PC (arm925t_core,
 * FILL_GATE). A miss is counted by the number of instructions executed
 * since the last one that is a branch of any kind, taken or not (0 = the
 * target of a taken one).
 *
 * The caches are virtually indexed and tagged; the way to replace is taken
 * by chance (the core's shift register, one step a fill) or by LRU. The
 * kernel's invalidations of the whole cache (c7,c5,0 and c7,c7,0) are
 * applied when they are executed: QEMU calls a plugin for a conditional
 * instruction whether or not it runs, and the kernel's switch of threads
 * passes a conditional one thousands of times a second without running
 * it. (Until the night of 2026-12-04 every pass counted as an
 * invalidation: fills, flushes and the distances of any report from
 * before are far too high.)
 *
 * Counters cover guest seconds t0 to t1 (instructions / 62.5 million with
 * the model's default -icount shift=4); the caches run from the start. FILE
 * is text, written at t1 and at exit:
 *   window N0 N1 N           the instruction counts
 *   blocks N                 translation blocks started
 *   cache|name|line lookups|fills|fills from ROM|invalidations
 *   behind I ROM RAM         first cache's fills by the distance behind the
 *                            last branch (16 = that or more)
 *   run I N                  instructions executed, by the same distance
 *                            (what share of the code stands how far behind)
 *   pc ADDRESS FILLS         first cache's fills by line (the top 60)
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <glib.h>
#include <qemu-plugin.h>
QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

typedef struct { uint32_t tag[2]; uint8_t valid[2], lru; } Set;
typedef struct {
    const char *name;
    uint32_t bytes;
    int lru;
    uint32_t sets;
    uint16_t lfsr;
    Set *s;
    uint64_t lookups, fills, rom, flushes;
} Cache;

static Cache caches[] = {
    { "16K 2-way 16B, by chance (phone)", 16384, 0 },
    { "16K 2-way 16B, LRU",               16384, 1 },
    { "32K 2-way 16B, LRU",               32768, 1 },
    { "8K 2-way 16B, by chance",           8192, 0 },
};
#define NC (sizeof(caches) / sizeof(caches[0]))
#define DIST 17

typedef struct { uint32_t first, bytes, n; uint8_t step, branch; } Tb;   /* step: bytes an instruction; branch: its last one is a branch */

static struct qemu_plugin_scoreboard *score;
static qemu_plugin_u64 insns;
static uint64_t n0, n1 = UINT64_MAX, blocks;
static uint64_t behind[DIST][2], run[DIST];
static uint32_t since;          /* instructions executed since the last branch */
static uint32_t expect;         /* where the block before ends */
static bool reported;
static char *outname;
static GHashTable *pcs;

static bool is_rom(uint32_t a) { return (a >> 28) == 5; }

static struct qemu_plugin_register *cpsr_reg;
static GByteArray *regbuf;

/* The ARM condition field against the CPSR's flags. */
static bool condition(uint32_t cond, uint32_t cpsr)
{
    bool n = cpsr >> 31, z = (cpsr >> 30) & 1, c = (cpsr >> 29) & 1, v = (cpsr >> 28) & 1, r;
    switch (cond >> 1) {
    case 0: r = z; break;
    case 1: r = c; break;
    case 2: r = n; break;
    case 3: r = v; break;
    case 4: r = c && !z; break;
    case 5: r = n == v; break;
    case 6: r = !z && n == v; break;
    default: return true;
    }
    return r != (cond & 1);
}

static gint by_count(gconstpointer a, gconstpointer b, gpointer t)
{
    guint x = GPOINTER_TO_UINT(g_hash_table_lookup(t, a)), y = GPOINTER_TO_UINT(g_hash_table_lookup(t, b));
    return x < y ? 1 : x > y ? -1 : 0;
}

static void report(uint64_t n)
{
    if (reported || !outname) return;
    reported = true;
    FILE *fp = fopen(outname, "w");
    if (!fp) return;
    fprintf(fp, "window %" PRIu64 " %" PRIu64 " %" PRIu64 "\n", n0, n1, n);
    fprintf(fp, "blocks %" PRIu64 "\n", blocks);
    for (size_t i = 0; i < NC; i++)
        fprintf(fp, "cache|%s|%" PRIu64 "|%" PRIu64 "|%" PRIu64 "|%" PRIu64 "\n", caches[i].name, caches[i].lookups, caches[i].fills, caches[i].rom, caches[i].flushes);
    for (int i = 0; i < DIST; i++) fprintf(fp, "behind %d %" PRIu64 " %" PRIu64 "\n", i, behind[i][1], behind[i][0]);
    for (int i = 0; i < DIST; i++) fprintf(fp, "run %d %" PRIu64 "\n", i, run[i]);
    GList *keys = g_list_sort_with_data(g_hash_table_get_keys(pcs), by_count, pcs);
    int k = 0;
    for (GList *l = keys; l; l = l->next) {
        fprintf(fp, "pc %08x %u\n", GPOINTER_TO_UINT(l->data), GPOINTER_TO_UINT(g_hash_table_lookup(pcs, l->data)));
        if (++k >= 60) break;
    }
    g_list_free(keys);
    fclose(fp);
}

/* One line looked up; true if it had to be filled. */
static inline bool line(Cache *c, uint32_t a, bool counting)
{
    uint32_t l = a >> 4;
    Set *s = &c->s[l & (c->sets - 1)];
    if (counting) c->lookups++;
    for (int w = 0; w < 2; w++)
        if (s->valid[w] && s->tag[w] == l) { s->lru = !w; return false; }
    int w = !s->valid[0] ? 0 : !s->valid[1] ? 1 : c->lru ? s->lru : (c->lfsr & 1);
    c->lfsr = (uint16_t)((c->lfsr >> 1) ^ ((-(c->lfsr & 1)) & 0xB400));
    s->valid[w] = 1; s->tag[w] = l; s->lru = !w;
    if (counting) { c->fills++; if (is_rom(a)) c->rom++; }
    return true;
}

static void tb_exec(unsigned int vcpu, void *udata)
{
    Tb *b = udata;
    uint64_t n = qemu_plugin_u64_get(insns, vcpu);
    if (n >= n1) { report(n); return; }
    bool counting = n >= n0;
    if (b->first != expect) since = 0;          /* taken, or an exception */
    if (counting) blocks++;
    uint32_t a = b->first, end = b->first + b->bytes, i = since;
    while (a < end) {
        uint32_t next = (a | 15) + 1;
        if (next > end) next = end;
        uint32_t d = i < DIST - 1 ? i : DIST - 1;
        for (size_t c = 0; c < NC; c++)
            if (line(&caches[c], a, counting) && c == 0 && counting) {
                behind[d][is_rom(a) ? 1 : 0]++;
                gpointer k = GUINT_TO_POINTER(a & ~15u);
                g_hash_table_insert(pcs, k, GUINT_TO_POINTER(GPOINTER_TO_UINT(g_hash_table_lookup(pcs, k)) + 1));
            }
        uint32_t k = (next - a) / b->step;
        if (counting)
            for (uint32_t j = 0; j < k; j++) { uint32_t e = i + j < DIST - 1 ? i + j : DIST - 1; run[e]++; }
        i += k;
        a = next;
    }
    since = b->branch ? 0 : i;
    expect = end;
}

static void flush(unsigned int vcpu, void *udata)
{
    uint32_t word = (uint32_t)(uintptr_t)udata, cpsr = 0;
    if ((word >> 28) != 14 && cpsr_reg) {
        g_byte_array_set_size(regbuf, 0);
        if (qemu_plugin_read_register(cpsr_reg, regbuf) && regbuf->len >= 4) {
            memcpy(&cpsr, regbuf->data, 4);
            if (!condition(word >> 28, cpsr)) return;
        }
    }
    for (size_t c = 0; c < NC; c++) {
        memset(caches[c].s, 0, sizeof(Set) * caches[c].sets);
        caches[c].flushes++;
    }
}

static bool is_branch(uint32_t w, size_t size)
{
    if (size == 2) {
        uint32_t h = w & 0xFFFF;
        return (h & 0xF000) == 0xD000 || (h & 0xF800) == 0xE000 || (h & 0xF000) == 0xF000 ||
               (h & 0xFF00) == 0x4700 || (h & 0xFF00) == 0xBD00 || (h & 0xFC87) == 0x4487;
    }
    if ((w >> 28) == 15) return true;
    if ((w & 0x0E000000) == 0x0A000000) return true;                         /* B, BL */
    if ((w & 0x0FFFFFF0) == 0x012FFF10) return true;                         /* BX */
    if ((w & 0x0F000000) == 0x0F000000) return true;                         /* SWI */
    if ((w & 0x0E108000) == 0x08108000) return true;                         /* LDM with pc */
    if ((w & 0x0C10F000) == 0x0410F000) return true;                         /* LDR pc */
    if ((w & 0x0C00F000) == 0x0000F000 && (w & 0x01900000) != 0x01100000) return true;   /* a data operation that writes pc */
    return false;
}

static void tb_trans(struct qemu_plugin_tb *tb, void *udata)
{
    size_t n = qemu_plugin_tb_n_insns(tb);
    struct qemu_plugin_insn *last = qemu_plugin_tb_get_insn(tb, n - 1);
    size_t size = qemu_plugin_insn_size(last);
    uint32_t w = 0;
    Tb *b = g_new0(Tb, 1);
    qemu_plugin_insn_data(last, &w, size > 4 ? 4 : size);
    b->first = (uint32_t)qemu_plugin_tb_vaddr(tb);
    b->bytes = (uint32_t)qemu_plugin_insn_vaddr(last) + (uint32_t)size - b->first;
    b->n = (uint32_t)n;
    b->step = size == 2 ? 2 : 4;
    b->branch = is_branch(w, size);
    qemu_plugin_register_vcpu_tb_exec_cb(tb, tb_exec, QEMU_PLUGIN_CB_NO_REGS, b);
    qemu_plugin_register_vcpu_tb_exec_inline_per_vcpu(tb, QEMU_PLUGIN_INLINE_ADD_U64, insns, n);
    for (size_t i = 0; i < n; i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint32_t x = 0;
        if (qemu_plugin_insn_size(insn) == 4 && qemu_plugin_insn_data(insn, &x, 4) == 4 &&
            ((x & 0x0FFF0FFF) == 0x0E070F15 || (x & 0x0FFF0FFF) == 0x0E070F17))
            qemu_plugin_register_vcpu_insn_exec_cb(insn, flush, QEMU_PLUGIN_CB_R_REGS, (void *)(uintptr_t)x);
    }
}

static void at_exit(void *udata) { report(qemu_plugin_u64_sum(insns)); }

static void vcpu_init(unsigned int vcpu, void *udata)
{
    g_autoptr(GArray) regs = qemu_plugin_get_registers();
    for (guint i = 0; i < regs->len; i++) {
        qemu_plugin_reg_descriptor *d = &g_array_index(regs, qemu_plugin_reg_descriptor, i);
        if (!strcmp(d->name, "cpsr")) cpsr_reg = d->handle;
    }
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info, int argc, char **argv)
{
    for (int i = 0; i < argc; i++) {
        if (g_str_has_prefix(argv[i], "out=")) outname = g_strdup(argv[i] + 4);
        else if (g_str_has_prefix(argv[i], "t0=")) n0 = (uint64_t)(atof(argv[i] + 3) * 62.5e6);
        else if (g_str_has_prefix(argv[i], "t1=")) n1 = (uint64_t)(atof(argv[i] + 3) * 62.5e6);
    }
    for (size_t i = 0; i < NC; i++) {
        caches[i].sets = caches[i].bytes / 32;
        caches[i].s = g_new0(Set, caches[i].sets);
        caches[i].lfsr = 0xACE1;
    }
    pcs = g_hash_table_new(g_direct_hash, g_direct_equal);
    score = qemu_plugin_scoreboard_new(sizeof(uint64_t));
    insns = qemu_plugin_scoreboard_u64(score);
    regbuf = g_byte_array_new();
    qemu_plugin_register_vcpu_init_cb(id, vcpu_init, NULL);
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans, NULL);
    qemu_plugin_register_atexit_cb(id, at_exit, NULL);
    return 0;
}
