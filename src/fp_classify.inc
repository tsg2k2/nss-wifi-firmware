/* SPDX-License-Identifier: GPL-2.0-only */
/* fp_classify.inc — fast-path B's 5-tuple classify, in its own file so the HOST TESTS can
 * exercise it without pulling in the whole lane engine.
 *
 * TEXTUALLY INCLUDED at the exact point it used to be defined, so this is a pure relocation:
 * same tokens, same order, byte-identical blob (verified). It is NOT moved into
 * nss_stages.c -- reordering functions in this TU shifts engine codegen, and this compiler's
 * frame-slot bug is triggered by exactly that.
 *
 * What it decides: a non-control unicast frame whose 5-tuple is NOT in the host's flow-set is
 * a SEED and must go to the exception ring so conntrack can see it. Injecting it instead
 * black-holes the flow -- the PPE drops flow-misses, and a to-router flow never gets an entry.
 * So a false HIT here silently eats traffic, and a false MISS costs only the slow path.
 */
/* ★ PER-BUCKET HIT COUNTERS. The HPPE's own flow counters read 0 for every
 * flow -- their enable is unknown (ppe_flowtable's own header says so) -- so nf sees no
 * activity and tears every offloaded flow down on the 30 s timeout. For a wifi flow that
 * clears its flow-set bucket, and the next frames become exception seeds: the periodic
 * storm of exception seeds. Counting hits HERE gives ppe_flowtable the activity signal it needs.
 *
 * Kept in .bss and incremented per hit (a cached store to core-local DDR, the same class of
 * access refg_out already does per frame); the DDR copy the host reads is published in
 * bounded slices off the hot path (dl_pub_forensic). Counting inside fp_lookup -- which has
 * already computed the bucket -- keeps uplink_reap_pass's frame untouched. */
#define FP_HITS_N	1024u			/* slots (ways) covered; the host stages capmask 0x3ff */
static u32 g_fp_hits[FP_HITS_N];
#define FP_HITS_MAXPUB	64u			/* most DDR writes one publish call may do (bounded cost) */
static u32 g_fp_pub[FP_HITS_N];			/* what the host has been told (publish shadow) */
static u32 g_fp_pub_slice;			/* where the change scan resumes (the first live lane only) */
static u32 g_fp_hits_oob;			/* hits whose bucket fell outside the array (wild capmask) */

/* The set probe both families share: is (w0, w1, ports, w3) armed? Counts the hit.
 *
 * ★ 4-WAY SET-ASSOCIATIVE (NSS_FP_SET_WAYS). Direct-mapped,
 * two live flows that hashed to one bucket left the loser unarmed for its whole life -- every
 * frame of it an exception seed (measured: one three-radio run in four, 1.6-3.1 M seeds/min,
 * host idle 96 % -> 64-77 %). Two ways (one 32-B line) still left a third colliding flow out
 * with ~40 uplink-direction flows (fp_set_full 2-3 per 10-min run, one run 199k seeds/min).
 * A set is now FOUR 16-B entries = two consecutive 32-B lines, 64-B aligned:
 * set = (h & capmask) & ~3, ways set..set|3. The probe invalidates both lines and PREFETCHES
 * the second before comparing the first, so the second miss overlaps the first compare
 * (the frame_locate pattern); a hit in way 0/1 never waits on line two. The host arms the
 * hashed slot when it can, else its line partner, else a way of the other line. Each way is
 * compared in full (w3 first), in order 0..3, first hit wins, so a way torn mid-rewrite
 * cannot mask a later way nor pair its words with another way's.
 *
 * The last way is set | (capmask & 3): capmask is UNTRUSTED mailbox input, and every slot
 * probed is <= set | (capmask & 3), a submask of capmask, so a capmask that is not pow2-1
 * (or 0) never has the probe read a slot past the mask -- it degrades to fewer ways. The
 * second line is touched only when capmask & 2 (only then is any of its ways probed). The
 * set pairing needs a 64-B-aligned base: the probe misses on any other (FP_SET_ALIGN below;
 * NSS_FP_SET_OFF 0x260000 is aligned). */
#ifdef NSS_FP_SET_WAYS
#define FP_SET_ALIGN	NSS_FP_SET_ALIGN	/* the contract's: one set = two 32-B lines */
_Static_assert(NSS_FP_SET_WAYS == 4u && NSS_FP_FLOW_SZ == 16u && NSS_FP_SET_ALIGN == 64u,
	       "fp_probe compares exactly four 16-B ways in two consecutive 32-B lines");
#else
#define FP_SET_ALIGN	64u			/* a pre-set contract header (the 6.12 tree's): its host
						 * arms the hashed slot, which is way (h & 3) of the set */
#endif
/* Returns 0 on a miss, 1 on a flow hit, and on a LAYER-2 hit (w3's protocol byte FP_FLOW_L2)
 * the entry's egress word w2, which is not a key there and must carry FP_L2_EG to count. */
DLTCM static __attribute__((noinline)) u32 fp_probe(u32 w0, u32 w1, u32 sp, u32 dp, u32 w3,
						    u32 base, u32 capmask)
{
	u32 k, last, epa, w2, l2 = FP_FLOW_L2 && (w3 & 0xffu) == FP_FLOW_L2;

	/* Word-ABI probe: an entry is FOUR u32s the host wrote with writel()
	 * (w0=sip w1=dip w2=sp|dp<<16 w3=proto|VALID[|V6]|tag) -- host-writel <-> fw-u32-load
	 * is the identity every mbox field already relies on, so the compare is
	 * endian-question-free. The plain reads pair with the line invalidates per the
	 * audited xpeek_warm contract (a prefetch after the invalidate fetches the same DDR
	 * truth the load's own miss would). */
	if (base & (FP_SET_ALIGN - 1u))
		return 0;		/* a set would straddle three lines: miss (slow path), never guess */
	k    = fp_hash(w0, w1, (u16)sp, (u16)dp, (u8)(w3 & 0xffu)) & capmask & ~3u;
	last = k | (capmask & 3u);
	epa  = base + k * 16u;
	xline_inv(epa);
	if (capmask & 2u) {		/* ways 2..3 are probed: drop line two, start its fill now */
		xline_inv(epa + 32u);
		xline_prefetch(epa + 32u);
	}
	for (; k <= last; k++, epa += 16u) {
		if (xpeek_warm(epa + 12u) == w3 &&
		    xpeek_warm(epa)       == w0 &&
		    xpeek_warm(epa + 4u)  == w1 &&
		    (((w2 = xpeek_warm(epa + 8u)) == (sp | (dp << 16)) && !l2) ||
		     (l2 && (w2 & FP_L2_EG)))) {
			/* counted against the WAY the flow is in: the host reads that slot. The
			 * index is bounded by the array, never by the (untrusted) mask. */
			if (k < FP_HITS_N)
				g_fp_hits[k]++;
			else
				g_fp_hits_oob++;	/* counted, never stored: the refusal must be observable */
			return l2 ? w2 : 1u;
		}
	}
	return 0;
}

/* One copy of the miss stamp (it was expanded at every miss site -- scarce fetchable TCM).
 * ★ UNCACHED: a cached store + line writeback per MISSED frame, from every lane, on mailbox
 * line 0x380 -- the line nss_pass is published on by moveio -- would be the concurrent-cache-op
 * collision class, at seed rate. One moveio write: last-miss-wins as before. */
DLTCM static int fp_miss(xbytes_t b, u32 r)
{
	mb_pub_io(fp_miss_why, r | ((u32)b[12] << 8) | ((u32)b[13] << 16) | ((u32)b[14] << 24));
	return 0;
}
#define FP_WHY(r) fp_miss(b, (r))

/*
 * A TCP FIN or RST is the host's, flow-set hit or not (miss reason 8). The PPE redirects one that
 * hits a flow to the CPU so the flowtable sees the teardown, but an injected frame entered at the
 * CPU port and the redirect hands it back there, to port 0, which no host netdev owns: the
 * teardown was lost. A WiFi -> WAN flow still closed, on the wired side's FIN; a routed
 * WiFi <-> WiFi flow, both halves injected, held its entries and its sockets until the flowtable
 * timed it out (seen as an iperf3 server that stayed "busy"). Excepted, it reaches
 * conntrack the way a wired FIN does.
 */
#define FP_TCP_TEARDOWN	0x05u	/* FIN | RST, the flags byte at TCP offset 13 */

#if FP_FLOW_V6
/* IPv6: a bare header straight to TCP/UDP -- any extension
 * header stays on the slow path. Its ports sit at bytes 54..57, past the 48 bytes
 * frame_locate invalidated, so the lines holding them are invalidated here (a DMA-written
 * buffer the CPU never wrote: dropping the lines loses nothing). */
DLTCM static __attribute__((noinline)) int fp_lookup6(xbytes_t b, u32 len, u32 base, u32 capmask, u32 tag)
{
	u32 nh = b[20], s, d;

	if ((b[14] >> 4) != 6u)
		return FP_WHY(5u);
	if (len < 58u)			/* 14 + 40 + the two ports: shorter reads past the frame */
		return FP_WHY(7u);
	if (nh != 6u && nh != 17u)		/* extension header or not TCP/UDP -> slow */
		return FP_WHY(3u);
	xline_inv((u32)b + 48u);
	xline_inv((u32)b + 57u);
	if (nh == 6u) {			/* the flags byte, 14 + 40 + 13 */
		if (len < 68u)
			return FP_WHY(7u);
		xline_inv((u32)b + 67u);
		if (b[67] & FP_TCP_TEARDOWN)
			return FP_WHY(8u);
	}
#define B32(o) (((u32)b[o] << 24) | ((u32)b[(o) + 1] << 16) | ((u32)b[(o) + 2] << 8) | b[(o) + 3])
	s = fp_fold6(B32(22), B32(26), B32(30), B32(34));
	d = fp_fold6(B32(38), B32(42), B32(46), B32(50));
#undef B32
	if (fp_probe(s, d, ((u32)b[54] << 8) | b[55], ((u32)b[56] << 8) | b[57],
		     nh | FP_FLOW_VALID | FP_FLOW_V6 | tag, base, capmask))
		return 1;
	return FP_WHY(4u);
}
#endif

/* Fast-path B: is this uplink 802.3 frame's 5-tuple a host-programmed PPE flow? A hit is injected
 * (FLOW mode) and the PPE NATs it; a miss goes to the host exc ring, never to the PPE, which drops
 * a flow miss on ipq8074. The flow-set entries are written live by the host, so each probe
 * invalidates the entry it reads.
 * len = the 802.3 frame length (frame_locate's msdu length). Reasons stamped in fp_miss_why [7:0]:
 * 1 etype, 2 IHL, 3 proto / v6 next header, 4 not in the set, 5 v6 version, 6 IPv4 FRAGMENT,
 * 7 too short for the headers the 5-tuple is read from, 8 a TCP FIN or RST (FP_TCP_TEARDOWN). */
DLTCM static __attribute__((noinline)) int fp_lookup3(xbytes_t b, u32 len, u32 base, u32 capmask, u32 tag)
{
	u32 sip, dip, sp, dp, proto;

	/* fp_miss_why: fp_seeded counts a layout reject and a genuine table miss
	 * IDENTICALLY, which makes "seeded >> injected" unreadable. Stamp the reason
	 * (+ the bytes that decided it) so the two are distinguishable. Miss path
	 * only -- these frames are already headed for the exc ring. */
#if FP_FLOW_V6
	if (b[12] == 0x86u && b[13] == 0xddu)
		return fp_lookup6(b, len, base, capmask, tag);
#endif
	if (b[12] != 0x08u || b[13] != 0x00u)	/* IPv4 (or IPv6 above) only */
		return FP_WHY(1u);
	if ((b[14] & 0x0fu) != 0x05u)		/* IHL!=5 (options) -> slow */
		return FP_WHY(2u);
	if (len < 38u)			/* 14 + 20 + the two ports: shorter reads past the frame */
		return FP_WHY(7u);
	/* ★ EVERY IPv4 FRAGMENT MISSES: MF set or a nonzero offset (flags/offset word,
	 * bytes 20-21). The first fragment carries the ports and would HIT, be injected, and the host
	 * would reassemble only the rest -- the datagram lost and the fragment queue held for 30 s.
	 * Linux slow-paths all fragments; so does this. */
	if ((b[20] & 0x3fu) || b[21])
		return FP_WHY(6u);
	proto = b[23];
	if (proto != 6u && proto != 17u)	/* TCP/UDP only */
		return FP_WHY(3u);
	if (proto == 6u && (len < 48u || (b[47] & FP_TCP_TEARDOWN)))	/* 14 + 20 + 13: in the head */
		return FP_WHY(8u);
	sip = ((u32)b[26] << 24) | ((u32)b[27] << 16) | ((u32)b[28] << 8) | b[29];
	dip = ((u32)b[30] << 24) | ((u32)b[31] << 16) | ((u32)b[32] << 8) | b[33];
	sp  = ((u32)b[34] << 8) | b[35];
	dp  = ((u32)b[36] << 8) | b[37];
	if (fp_probe(sip, dip, sp, dp, proto | FP_FLOW_VALID | tag, base, capmask))
		return 1;
	return FP_WHY(4u);			/* parsed fine, 5-tuple simply not in the set */
}
#undef FP_WHY

/* The classify: 0 = miss (a seed), 1 = a routed flow (inject into the PPE), else a layer-2
 * hit's egress word (FP_L2_EG set: inject straight out that port). Every entry is bound to
 * its client: the frame's source MAC must carry the armed tag. The layer-2 probe runs only
 * after the 5-tuple missed, so a routed frame never pays for it; it reads only the
 * destination MAC, bytes 0..5 of the head frame_locate invalidated. */
DLTCM static u32 fp_lookup(xbytes_t b, u32 len, u32 base, u32 capmask, u32 salt)
{
	u32 tag = fp_mactag(salt, ((u32)b[6] << 24) | ((u32)b[7] << 16) | ((u32)b[8] << 8) | b[9],
			    ((u32)b[10] << 8) | b[11]);

	if (fp_lookup3(b, len, base, capmask, tag))
		return 1u;
#if FP_L2_EG
	return fp_probe(((u32)b[0] << 24) | ((u32)b[1] << 16) | ((u32)b[2] << 8) | b[3],
			((u32)b[4] << 24) | ((u32)b[5] << 16), 0u, 0u,
			FP_FLOW_L2 | FP_FLOW_VALID | tag, base, capmask);
#else
	return 0u;
#endif
}
