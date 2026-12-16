/*
 * The per-CPU TranslationBlock jump cache.
 *
 *  Copyright (c) 2003 Fabrice Bellard
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef ACCEL_TCG_TB_JMP_CACHE_H
#define ACCEL_TCG_TB_JMP_CACHE_H

#include "qemu/rcu.h"
#include "exec/cpu-common.h"

#define TB_JMP_CACHE_BITS 12
#define TB_JMP_CACHE_SIZE (1 << TB_JMP_CACHE_BITS)

/*
 * Invalidated in parallel; all accesses to 'tb' must be atomic.
 * A valid entry is read/written by a single CPU, therefore there is
 * no need for qatomic_rcu_read() and pc is always consistent with a
 * non-NULL value of 'tb'.  Strictly speaking pc is only needed for
 * CF_PCREL, but it's used always for simplicity.
 */
typedef struct CPUJumpCache {
    struct {
        TranslationBlock *tb;
        vaddr pc;
    } array[TB_JMP_CACHE_SIZE];
} CPUJumpCache;

/*
 * a cpu keeps one jump cache per address space id it has recently run, so
 * an asid switch (tcg_switch_jmp_cache) swaps caches instead of clearing
 * the one in use.  cpu->tb_jmp_cache always points at the active member.
 *
 * a full flush must empty every member.  to keep it as cheap as clearing a
 * single cache, only the active member is cleared at once; the others are
 * cleared when next switched to, which flush_gen tells apart: a member is
 * known clean of every flush up to gen[i].
 *
 * only the owning cpu (or a caller in exclusive context) touches the
 * bookkeeping fields.  any thread may clear entries in any member, and
 * any thread may call tcg_flush_jmp_cache, so flush_gen is atomic and the
 * members are never freed before the set is.
 */
#define TB_JMP_CACHE_SETS 16
#define TB_JMP_CACHE_TAG_NONE UINT64_MAX

typedef struct CPUJumpCacheSet {
    struct rcu_head rcu;
    CPUJumpCache *cache[TB_JMP_CACHE_SETS];
    uint64_t tag[TB_JMP_CACHE_SETS];
    uint64_t last_use[TB_JMP_CACHE_SETS];
    uint32_t gen[TB_JMP_CACHE_SETS];
    uint32_t flush_gen;
    uint64_t clock;
    unsigned active;
} CPUJumpCacheSet;

static inline void tb_jmp_cache_clear(CPUJumpCache *jc)
{
    for (int i = 0; i < TB_JMP_CACHE_SIZE; i++) {
        qatomic_set(&jc->array[i].tb, NULL);
    }
}

#endif /* ACCEL_TCG_TB_JMP_CACHE_H */
