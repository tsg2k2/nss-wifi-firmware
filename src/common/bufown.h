/* SPDX-License-Identifier: GPL-2.0-only */
/* bufown.h -- "a descriptor handle is an INDEX, not an IDENTITY", encoded as a type.
 *
 * A handle that came from a descriptor (a FIFO position, a sequence number, a SW_COOKIE) is not
 * proof of WHICH buffer it names. A buffer may only be handed back to the EDMA through
 * RXFILL_POST, which takes a bufown_t; a bare address does not compile. bufown_t has two
 * producers, named after the two legitimate reasons to post a buffer:
 *
 *   BUFOWN_RETAINED(pa)  provenance: this lane dequeued the buffer and never handed it to any
 *                        other owner, so nobody else could have taken it.
 *   BUFOWN_PROVEN(pa)    proof: a foreign descriptor named this buffer and every identity
 *                        clause passed. Mint it only where those clauses are (WBM_ID_ACCEPT).
 *
 * Everything here is a macro over a one-word struct, so it costs nothing in the image. C cannot
 * stop a deliberate forge (BUFOWN_PROVEN(anything) compiles); this removes the accidental
 * unchecked recycle. */
#ifndef NSS_BUFOWN_H
#define NSS_BUFOWN_H

typedef struct { u32 pa; } bufown_t;	/* a pool buffer this lane may hand back to the EDMA */

#define BUFOWN_RETAINED(pa)	((bufown_t){ (pa) })	/* never left our possession */
#define BUFOWN_PROVEN(pa)	((bufown_t){ (pa) })	/* a foreign descriptor named it AND the identity clauses passed */

/* SOLE consumer. Writes one RXFILL slot {buffer, size} with the raw-PA moveio pair (a cached
 * write can lose the size word). Takes the token, so an unproven address cannot reach the ring.
 * It also bounds-checks the address against this lane's contiguous frame pool: refusing a post
 * costs one buffer, pointing the MAC at memory that is not ours is silent SoC-wide corruption.
 * nbuf == 0 means the host never published the pool geometry; the post then goes unchecked.
 * An EXPRESSION: 1 = posted, 0 = refused (outside the pool window, counted in `wild`). The caller
 * advances its ring head ONLY on 1 -- a refused post leaves last lap's entry in the slot, and a
 * head moved past it hands the EDMA that buffer again. */
#define RXFILL_POST_CK(rfb_pa, hp, ne, b, bsz, lo, nbuf, sh, wild) ({		\
	u32 _bpa = (b).pa, _ok = 1u;						\
	if ((nbuf) && (((_bpa) - (lo)) >= ((nbuf) << (sh)))) {			\
		(wild)++;							\
		_ok = 0u;							\
	} else {								\
		u32 _rfp = (rfb_pa) + ((hp) & ((ne) - 1u)) * 8u;		\
		tcm_io_write(_rfp, _bpa); tcm_io_write(_rfp + 4u, (bsz));	\
	}									\
	_ok;									\
})
/* unchecked form, for builds/paths with no pool window published */
#define RXFILL_POST(rfb_pa, hp, ne, b, bsz) do {				\
	u32 _rfp = (rfb_pa) + ((hp) & ((ne) - 1u)) * 8u;			\
	tcm_io_write(_rfp, (b).pa); tcm_io_write(_rfp + 4u, (bsz));		\
} while (0)

#endif /* NSS_BUFOWN_H */
