// SPDX-License-Identifier: GPL-2.0-only
/* region_test.c - proves the opaque region layer is (a) zero-cost vs the raw
 * idiom and (b) makes a wrong-region access a COMPILE ERROR.
 * Built by build/test_region.sh -- not part of the firmware image. */
#include "common/region.h"

/* (a) ZERO-COST: the raw cached-DDR read idiom ... */
u32 t_raw(u32 pa) { nss_sync_inv((void *)pa); return *(volatile u32 *)pa; }
/* ... and the region accessor must objdump IDENTICAL (inlines vanish). */
u32 t_rgn(u32 pa) { return nomap_rd(nomap_at(pa)); }

/* correct usage compiles fine: each region touched by its own idiom */
u32  t_imem(void)        { return imem_rd(imem_at(0x1000)); }      /* moveio */
u32  t_tcm (void)        { return tcm_rd(tcm_at(0x100)); }         /* plain */
void t_pub (u32 pa,u32 v){ nomap_pub(nomap_at(pa), v); }           /* store+drain */

#ifdef REGION_NEGATIVE_TEST
/* WRONG: nomap bytes (cached DDR) touched with the IMEM moveio idiom.
 * imem_rd() wants an imem_t; nomap_at() yields a nomap_t -> incompatible type. */
u32 t_bad_idiom(u32 pa) { return imem_rd(nomap_at(pa)); }

/* WRONG: a raw u32 paddr where a typed handle is required -> no implicit build. */
u32 t_bad_raw(u32 pa)   { return nomap_rd(pa); }

/* WRONG: dereferencing a handle directly -> it's a struct, not a pointer. */
u32 t_bad_deref(tcm_t r) { return *r; }
#endif
