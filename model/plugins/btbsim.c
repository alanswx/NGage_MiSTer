// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * btbsim: a QEMU TCG plugin for the reference model. Every control
 * transfer of the guest goes through a set of simulated branch predictors
 * shaped like the core's (rtl/cpu/arm925t_predict.sv: a direct-mapped table
 * by the branch's address with the whole address as tag, the target, the
 * kind and a two-bit counter, and a return stack of eight), so a run tells
 * how the core's table and larger or differently indexed ones would do on
 * the same code (model/tools/btbstat.py prints the report).
 *
 *   NGAGE_BTBSIM=FILE,t0=SEC,t1=SEC model/run.sh ...
 *
 * What the phone's ARM9 pays for a branch is fixed: 3 cycles taken, 1 not.
 * The core's pipeline pays 1 clock for a branch it predicted and about 8
 * for one it did not (an unconditional direct branch the table does not
 * hold is redirected from decode, about 4). The report counts, per table:
 *   ok        taken, predicted with the right target (2 clocks under the ARM9)
 *   ok_nt     not taken, not predicted taken (level)
 *   late_d    taken, unconditional and direct, no entry (about 1 over)
 *   late      taken, no entry or predicted not taken (about 5 over)
 *   target    taken, predicted with another target (about 5 over)
 *   dir       not taken, predicted taken (about 7 over)
 * A translation block ends at every branch, so a branch is the last
 * instruction of the block before and taken when the next block does not
 * start behind it. A block that ends without a branch (a page's end) and
 * is followed elsewhere is an exception or an interrupt: counted, and the
 * tables marked "cleared" are emptied there (the core until 2026-12-04
 * emptied its table at the kernel's mode changes and SPSR writes, which
 * come with every exception).
 *
 * Training as the core's: every branch executed writes its entry (a
 * conditional one also when it is not taken, with the counter one down),
 * calls push the return stack and returns pop it when they are taken,
 * conditional ones too (until the evening of 2026-12-04 the plugin left
 * conditional BL and conditional returns out). The direction is the
 * entry's two-bit counter, or for the tables named so:
 *   history N   the branch's own last N outcomes choose one of 2^N two-bit
 *               counters in the entry, which decides when it is saturated
 *               (the entry's counter otherwise): the core's DIR_HISTORY is
 *               N = 2, here with the history of the outcomes themselves
 *               (the core keeps it ahead of them and repairs it)
 *   global N    a table of 4,096 two-bit counters by the address and the
 *               last N conditional outcomes of all branches (gshare); the
 *               entry gives the target
 *   link calls  a jump by a register or a load of the PC straight behind
 *               "mov lr, pc" is a call and pushes the return stack (ARMv4
 *               code calls through a pointer so; the core's predictor
 *               knows BL only, and the return behind such a call pops an
 *               entry that is not its own)
 *
 * Counters cover guest seconds t0 to t1 (instructions / 62.5 million with
 * the model's default -icount shift=4); the tables run from the start.
 * FILE is text, written at t1 and at exit:
 *   window N0 N1 N             the instruction counts
 *   events BRANCHES TAKEN EXCEPTIONS
 *   kinds DIRECT COND CALL RETURN INDIRECT   taken transfers by kind
 *   linked N                   of the indirect ones, behind "mov lr, pc"
 *   table|name|ok|ok_nt|late_d|late|target|dir
 *   site ADDRESS COUNT          the first table's late and target events by branch
 *   wrong ADDRESS COUNT WORD TO the core-like table's (2,048, two outcomes) wrong
 *                               targets by branch, with the instruction and
 *                               where it went the last time
 *   went ADDRESS COUNT          the same events by where the branch went
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <glib.h>
#include <qemu-plugin.h>
QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

enum { K_NONE, K_DIRECT, K_COND, K_CALL, K_RETURN, K_INDIRECT, K_CONDIND };
typedef struct { uint32_t first, last, fall, word; uint8_t kind, thumb, linked, role; } Tb;   /* role: 1 call, 2 return */
typedef struct { uint32_t site, target; uint8_t valid, ret, ctr, hist; uint8_t pat[16]; } Ent;
typedef struct {
    const char *name;
    uint32_t entries;
    int arm_by_word;        /* ARM code indexed by bits above 1:0, Thumb by bits above 0 */
    int cleared;            /* emptied at every exception */
    int local;              /* the branch's own last outcomes: 0, 2 or 4 */
    int global;             /* gshare with that many outcomes: 0 or up to 12 */
    int link;               /* a jump behind "mov lr, pc" pushes the return stack */
    Ent *e;
    uint8_t *pht; uint32_t ghist;
    uint32_t ras[8]; int top, depth;
    uint64_t ok, ok_nt, late_d, late, target, dir;
} Table;

static Table tables[] = {
    { "256 by 8:1 (core)",                    256, 0, 0 },
    { "256 by 8:1, cleared at exceptions",    256, 0, 1 },
    { "256, ARM by 9:2",                      256, 1, 0 },
    { "512 by 9:1",                           512, 0, 0 },
    { "1024 by 10:1",                        1024, 0, 0 },
    { "1024, ARM by 11:2",                   1024, 1, 0 },
    { "2048 by 11:1",                        2048, 0, 0 },
    { "4096 by 12:1",                        4096, 0, 0 },
    { "16384 by 14:1",                      16384, 0, 0 },
    { "1048576 (no capacity)",            1048576, 0, 0 },
    { "2048, history 2 (as the core)",       2048, 0, 0, 2, 0 },
    { "2048, history 4",                     2048, 0, 0, 4, 0 },
    { "2048, global 8",                      2048, 0, 0, 0, 8 },
    { "2048, global 12",                     2048, 0, 0, 0, 12 },
    { "65536, history 2",                   65536, 0, 0, 2, 0 },
    { "65536, history 4",                   65536, 0, 0, 4, 0 },
    { "65536, global 12",                   65536, 0, 0, 0, 12 },
    { "2048, link calls",                    2048, 0, 0, 0, 0, 1 },
    { "2048, history 2, link calls",         2048, 0, 0, 2, 0, 1 },
    { "65536, history 2, link calls",       65536, 0, 0, 2, 0, 1 },
};
#define NT (sizeof tables / sizeof tables[0])

static const char *outname = "btbsim.txt";
static struct qemu_plugin_scoreboard *score;
static qemu_plugin_u64 insns;
static uint64_t n0, n1 = UINT64_MAX;
static bool done;
static Tb *prev;
/* prev ran to its last instruction. A block that reads a device register is
   given up at that read and the rest of it runs as blocks of its own (QEMU's
   cpu_io_recompile, with the instruction counter on): its start is reported,
   its end never happens. Until the evening of 2026-12-04 the plugin took
   every started block for a finished one, so the return behind a register
   read was counted twice, the first time to the instruction behind the
   read: 1.37 million wrong targets in FillRate's window that were its own
   (ekern's read helper at 0x5031E6B0), and a return stack out of step
   behind each. */
static bool ended;
static uint64_t branches, taken_n, exceptions, kinds[8], linked_n;
static GHashTable *site_bad, *site_target, *site_word, *site_went, *went_n;
#define CORE_LIKE 10        /* "2048, history 2 (as the core)" */

static gint by_count(gconstpointer a, gconstpointer b, gpointer t)
{
    guint x = GPOINTER_TO_UINT(g_hash_table_lookup(t, a)), y = GPOINTER_TO_UINT(g_hash_table_lookup(t, b));
    return x < y ? 1 : x > y ? -1 : 0;
}

static void report(uint64_t n)
{
    if (done) return;
    done = true;
    FILE *fp = fopen(outname, "w");
    if (!fp) return;
    fprintf(fp, "window %" PRIu64 " %" PRIu64 " %" PRIu64 "\n", n0, n < n1 ? n : n1, n);
    fprintf(fp, "events %" PRIu64 " %" PRIu64 " %" PRIu64 "\n", branches, taken_n, exceptions);
    fprintf(fp, "kinds %" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64 "\n",
            kinds[K_DIRECT], kinds[K_COND] + kinds[K_CONDIND], kinds[K_CALL], kinds[K_RETURN], kinds[K_INDIRECT]);
    fprintf(fp, "linked %" PRIu64 "\n", linked_n);
    for (size_t i = 0; i < NT; i++) {
        Table *t = &tables[i];
        fprintf(fp, "table|%s|%" PRIu64 "|%" PRIu64 "|%" PRIu64 "|%" PRIu64 "|%" PRIu64 "|%" PRIu64 "\n",
                t->name, t->ok, t->ok_nt, t->late_d, t->late, t->target, t->dir);
    }
    GList *keys = g_list_sort_with_data(g_hash_table_get_keys(site_bad), by_count, site_bad);
    int k = 0;
    for (GList *l = keys; l; l = l->next) {
        fprintf(fp, "site %08x %u\n", GPOINTER_TO_UINT(l->data), GPOINTER_TO_UINT(g_hash_table_lookup(site_bad, l->data)));
        if (++k >= 2000) break;
    }
    g_list_free(keys);
    keys = g_list_sort_with_data(g_hash_table_get_keys(site_target), by_count, site_target);
    k = 0;
    for (GList *l = keys; l; l = l->next) {
        fprintf(fp, "wrong %08x %u %08x %08x\n", GPOINTER_TO_UINT(l->data), GPOINTER_TO_UINT(g_hash_table_lookup(site_target, l->data)),
                GPOINTER_TO_UINT(g_hash_table_lookup(site_word, l->data)), GPOINTER_TO_UINT(g_hash_table_lookup(site_went, l->data)));
        if (++k >= 200) break;
    }
    g_list_free(keys);
    keys = g_list_sort_with_data(g_hash_table_get_keys(went_n), by_count, went_n);
    k = 0;
    for (GList *l = keys; l; l = l->next) {
        fprintf(fp, "went %08x %u\n", GPOINTER_TO_UINT(l->data), GPOINTER_TO_UINT(g_hash_table_lookup(went_n, l->data)));
        if (++k >= 60) break;
    }
    g_list_free(keys);
    fclose(fp);
}

static inline void one(Table *t, const Tb *b, bool taken, uint32_t target, bool counting, bool first)
{
    uint32_t site = b->last | b->thumb;
    uint32_t idx = ((t->arm_by_word && !b->thumb) ? b->last >> 2 : b->last >> 1) & (t->entries - 1);
    Ent *e = &t->e[idx];
    bool hit = e->valid && e->site == site;
    bool cond = b->kind == K_COND || b->kind == K_CONDIND;
    uint32_t gi = 0;
    bool pred = hit && e->ctr >= 2;
    if (hit && t->local) {
        uint8_t c = e->pat[e->hist];
        if (c == 0 || c == 3) pred = c == 3;
    }
    if (t->global) {
        gi = ((b->last >> 1) ^ (t->ghist & ((1u << t->global) - 1))) & 4095;
        if (hit && cond) pred = t->pht[gi] >= 2;
    }
    uint32_t ptarget = hit && e->ret && t->depth ? t->ras[(t->top - 1) & 7] : e->target;
    if (counting) {
        bool bad = false;
        if (taken) {
            if (pred && ptarget == target) t->ok++;
            else if (pred) { t->target++; bad = true; }
            else if (!hit && (b->kind == K_DIRECT || b->kind == K_CALL)) t->late_d++;
            else { t->late++; bad = true; }
        } else if (pred) t->dir++;
        else t->ok_nt++;
        if (taken && pred && ptarget != target && t == &tables[CORE_LIKE]) {
            gpointer k = GUINT_TO_POINTER(site);
            g_hash_table_insert(site_target, k, GUINT_TO_POINTER(GPOINTER_TO_UINT(g_hash_table_lookup(site_target, k)) + 1));
            g_hash_table_insert(site_word, k, GUINT_TO_POINTER(b->word));
            g_hash_table_insert(site_went, k, GUINT_TO_POINTER(target));
            k = GUINT_TO_POINTER(target);
            g_hash_table_insert(went_n, k, GUINT_TO_POINTER(GPOINTER_TO_UINT(g_hash_table_lookup(went_n, k)) + 1));
        }
        if (bad && first) {
            gpointer k = GUINT_TO_POINTER(site);
            g_hash_table_insert(site_bad, k, GUINT_TO_POINTER(GPOINTER_TO_UINT(g_hash_table_lookup(site_bad, k)) + 1));
        }
    }
    /* the return stack, as the redirects' repairs leave it */
    if (taken && (b->role == 1 || (t->link && b->linked))) {
        t->ras[t->top & 7] = b->fall | b->thumb;
        t->top = (t->top + 1) & 7;
        if (t->depth < 8) t->depth++;
    } else if (taken && b->role == 2 && t->depth) {
        t->top = (t->top - 1) & 7;
        t->depth--;
    }
    /* training: every branch executed writes its entry */
    uint8_t ctr = hit ? e->ctr : 1;
    if (taken) { if (ctr < 3) ctr++; } else if (ctr > 0) ctr--;
    if (taken || cond) {
        if (t->local) {
            uint8_t mask = (1u << t->local) - 1;
            if (!hit) {
                memset(e->pat, taken ? 2 : 1, sizeof e->pat);
                e->hist = taken ? mask : 0;
            } else {
                uint8_t *c = &e->pat[e->hist];
                if (taken) { if (*c < 3) (*c)++; } else if (*c > 0) (*c)--;
                e->hist = ((e->hist << 1) | taken) & mask;
            }
        }
        e->valid = 1; e->site = site; e->ctr = ctr; e->ret = b->role == 2;
        if (taken) e->target = target; else if (!hit) e->target = 0;
    }
    if (t->global && cond) {
        uint8_t *c = &t->pht[gi];
        if (taken) { if (*c < 3) (*c)++; } else if (*c > 0) (*c)--;
        t->ghist = (t->ghist << 1) | taken;
    }
}

static void tb_exec(unsigned int vcpu, void *udata)
{
    Tb *cur = udata;
    uint64_t n = qemu_plugin_u64_get(insns, vcpu);
    if (n >= n1) { report(n); prev = cur; ended = false; return; }
    bool counting = n >= n0;
    if (prev && !ended) {
        /* given up inside: at a register read (the rest of it follows), or
           by an exception (its handler follows) */
        if (cur->first <= prev->first || cur->first > prev->last) {
            if (counting) exceptions++;
            for (size_t i = 0; i < NT; i++) {
                Table *t = &tables[i];
                if (t->cleared) { memset(t->e, 0, sizeof(Ent) * t->entries); t->depth = 0; }
            }
        }
    } else if (prev) {
        bool taken = cur->first != prev->fall;
        if (prev->kind == K_NONE) {
            if (taken) {
                if (counting) exceptions++;
                for (size_t i = 0; i < NT; i++) {
                    Table *t = &tables[i];
                    if (t->cleared) { memset(t->e, 0, sizeof(Ent) * t->entries); t->depth = 0; }
                }
            }
        } else {
            if (counting) { branches++; if (taken) { taken_n++; kinds[prev->kind]++; linked_n += prev->linked; } }
            uint32_t target = cur->first | cur->thumb;
            for (size_t i = 0; i < NT; i++) one(&tables[i], prev, taken, target, counting, i == 0);
        }
    }
    prev = cur;
    ended = false;
}

static void tb_last(unsigned int vcpu, void *udata) { ended = true; }

/* What the instruction is as a transfer: K_ (how it is counted and predicted),
   and whether it is a call or a return when it is taken, conditional or not
   (the core takes a conditional BL for a call and a conditional return for
   a return, arm925t_execute / arm925t_core). */
static uint8_t classify(uint32_t w, size_t size, uint8_t *role)
{
    *role = 0;
    if (size == 2) {
        uint32_t h = w & 0xFFFF;
        if ((h & 0xF000) == 0xD000) return (h & 0x0F00) == 0x0F00 ? K_NONE : (h & 0x0F00) == 0x0E00 ? K_NONE : K_COND;
        if ((h & 0xF800) == 0xE000) return K_DIRECT;
        if ((h & 0xF800) == 0xF800) { *role = 1; return K_CALL; }           /* BL's second half */
        if ((h & 0xFF87) == 0x4700) { if (((h >> 3) & 15) == 14) { *role = 2; return K_RETURN; } return K_INDIRECT; }   /* BX */
        if ((h & 0xFF00) == 0xBD00) { *role = 2; return K_RETURN; }         /* POP {.., pc} */
        if ((h & 0xFC87) == 0x4487 && (h & 0x0300) != 0x0100) {             /* ADD/MOV pc */
            if (((h >> 3) & 15) == 14) { *role = 2; return K_RETURN; }
            return K_INDIRECT;
        }
        return K_NONE;
    }
    uint32_t cond = w >> 28;
    bool al = cond == 14;
    if (cond == 15) return K_NONE;
    if ((w & 0x0F000000) == 0x0A000000) return al ? K_DIRECT : K_COND;
    if ((w & 0x0F000000) == 0x0B000000) { *role = 1; return al ? K_CALL : K_COND; }
    if ((w & 0x0FFFFFF0) == 0x012FFF10) { if ((w & 15) == 14) *role = 2; return !al ? K_CONDIND : *role ? K_RETURN : K_INDIRECT; }
    if ((w & 0x0FFFFFFF) == 0x01A0F00E) { *role = 2; return al ? K_RETURN : K_CONDIND; }
    if ((w & 0x0E108000) == 0x08108000) { *role = 2; return al ? K_RETURN : K_CONDIND; }   /* LDM with pc */
    if ((w & 0x0C10F000) == 0x0410F000) return al ? K_INDIRECT : K_CONDIND;  /* LDR pc */
    if ((w & 0x0C00F000) == 0x0000F000 && (w & 0x01900000) != 0x01100000)    /* a data operation that writes pc */
        return al ? K_INDIRECT : K_CONDIND;
    return K_NONE;
}

static void tb_trans(struct qemu_plugin_tb *tb, void *udata)
{
    size_t n = qemu_plugin_tb_n_insns(tb);
    struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, n - 1);
    Tb *b = g_new0(Tb, 1);
    uint32_t w = 0;
    size_t size = qemu_plugin_insn_size(insn);
    qemu_plugin_insn_data(insn, &w, size > 4 ? 4 : size);
    b->first = (uint32_t)qemu_plugin_tb_vaddr(tb);
    b->last = (uint32_t)qemu_plugin_insn_vaddr(insn);
    b->fall = b->last + (uint32_t)size;
    b->thumb = size == 2;
    b->kind = classify(w, size, &b->role);
    b->word = w;
    if (n >= 2 && size == 4 && (b->kind == K_INDIRECT || b->kind == K_CONDIND)) {
        struct qemu_plugin_insn *before = qemu_plugin_tb_get_insn(tb, n - 2);
        uint32_t wb = 0;
        /* not behind it: a write of the PC that restores the CPSR (a data
           operation with S, a block transfer with ^), which is how the
           kernel leaves for user mode: mov lr, pc; movs pc, lr */
        bool restores = ((w & 0x0C100000) == 0x00100000) || ((w & 0x0E400000) == 0x08400000);
        if (qemu_plugin_insn_size(before) == 4 && qemu_plugin_insn_data(before, &wb, 4) == 4 && wb == 0xE1A0E00F && !restores)
            b->linked = 1;
    }
    qemu_plugin_register_vcpu_tb_exec_cb(tb, tb_exec, QEMU_PLUGIN_CB_NO_REGS, b);
    qemu_plugin_register_vcpu_insn_exec_cb(insn, tb_last, QEMU_PLUGIN_CB_NO_REGS, NULL);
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
    for (size_t i = 0; i < NT; i++) {
        tables[i].e = g_new0(Ent, tables[i].entries);
        tables[i].pht = g_malloc(4096);
        memset(tables[i].pht, 1, 4096);
    }
    site_bad = g_hash_table_new(g_direct_hash, g_direct_equal);
    site_target = g_hash_table_new(g_direct_hash, g_direct_equal);
    site_word = g_hash_table_new(g_direct_hash, g_direct_equal);
    site_went = g_hash_table_new(g_direct_hash, g_direct_equal);
    went_n = g_hash_table_new(g_direct_hash, g_direct_equal);
    score = qemu_plugin_scoreboard_new(sizeof(uint64_t));
    insns = qemu_plugin_scoreboard_u64(score);
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans, NULL);
    qemu_plugin_register_atexit_cb(id, at_exit, NULL);
    return 0;
}
