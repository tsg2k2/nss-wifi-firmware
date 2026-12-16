// SPDX-License-Identifier: GPL-2.0-only
/*
 * rsc_table.c - the image's remoteproc resource table (nss_abi_rsc.h).
 *
 * Its own translation unit: nothing in the firmware reads it. The host reads it from the ELF
 * (.resource_table) and from where it is loaded:
 *   NSS_RSC_INIT     the remoteproc driver writes these ranges before it releases the core.
 *                    They are the configuration the firmware reads before the host has
 *                    written any this boot -- the mailbox, the ring headers, the lane geometry,
 *                    the relay inputs -- and the reserved region is no-map DDR that survives a
 *                    warm reboot. Zeroed, an unstaged lane starts from values the firmware's
 *                    own bounds checks reject instead of a previous boot's leftovers.
 *   NSS_RSC_SERVICE  what this image is, checked by nss-wifi before the release.
 * The list is what the loader used to hard-code (its mailbox clear, nss_wipe_stale_config and
 * the relay-row poison), now declared by the image that reads those words.
 */
#include "nss_abi.h"
#include "nss_abi_rsc.h"

#define NSS_RSC_ENTRIES	2u

/* The layout remoteproc parses (include/linux/remoteproc.h): struct resource_table {ver, num,
 * reserved[2], offset[num]}, then each entry as struct fw_rsc_hdr {type} + its payload. The kernel
 * header does not build freestanding, so the header words are spelled here in the contract's own
 * field type, and the offsets remoteproc reads them at are pinned below. */
struct nss_fw_rsc_table {
	/* struct resource_table */
	NSS_RSC_U32	ver;
	NSS_RSC_U32	num;
	NSS_RSC_U32	reserved[2];
	NSS_RSC_U32	offset[NSS_RSC_ENTRIES];
	/* the entries: struct fw_rsc_hdr (type) + the payload */
	NSS_RSC_U32	init_type;
	struct nss_rsc_init init;
	NSS_RSC_U32	svc_type;
	struct nss_rsc_service svc;
};

#define RSC_OFF(f)	((NSS_RSC_U32)__builtin_offsetof(struct nss_fw_rsc_table, f))
_Static_assert(sizeof(NSS_RSC_U32) == 4u, "the resource table is 32-bit words");
_Static_assert(RSC_OFF(ver) == 0u && RSC_OFF(num) == 4u && RSC_OFF(reserved) == 8u &&
	       RSC_OFF(offset) == 16u, "struct resource_table header layout");
_Static_assert(RSC_OFF(init) == RSC_OFF(init_type) + 4u && RSC_OFF(svc) == RSC_OFF(svc_type) + 4u,
	       "an entry's payload follows its struct fw_rsc_hdr");
#define ZERO(off, sz)	{ NSS_BASE + (off), (sz), 0u }
#define POISON(off, sz)	{ NSS_BASE + (off), (sz), 0xffffffffu }

/* the relay-input rows the host relay and quiesce read: one word per HW thread, 16 threads */
#define CRUMB_ROW	(16u * 4u)

#if NSS_BASE == NSS_FW_LINK_PA
/* core 0: the mailbox, every carve the Wi-Fi service reads as configuration, the relay rows.
 * NOT here: the handoff and buffer-table carves, which ath11k owns and publishes at its probe
 * (before this core is loaded), and the downlink frame pools, which are data, bounded by the
 * firmware's own buf_oob check, and up to 32 MB. The lane tables (NSS_RGN_LANEXT) are the firmware's
 * own state, which its .bss held until they grew past the image: zeroed like the .bss was. */
#define INIT_LIST							\
	ZERO(NSS_MB0_OFF, NSS_MB_SIZE),					\
	ZERO(NSS_RGN_EXC_OFF, NSS_RGN_EXC_SZ),				\
	ZERO(NSS_RGN_RBR_OFF, NSS_RGN_RBR_SZ),				\
	ZERO(NSS_RGN_LANEGEOM_OFF, NSS_RGN_LANEGEOM_SZ),		\
	ZERO(NSS_RGN_FPSET_OFF, NSS_RGN_FPSET_SZ),			\
	ZERO(NSS_RGN_INJECT_OFF, NSS_RGN_INJECT_SZ),			\
	ZERO(NSS_RGN_DL_OFF, NSS_RGN_DL_SZ),				\
	ZERO(NSS_RGN_TXSTAGE_OFF, NSS_RGN_TXSTAGE_SZ),			\
	ZERO(NSS_RGN_SCRATCH_OFF, NSS_RGN_SCRATCH_SZ),			\
	ZERO(NSS_RGN_ULGEOM_OFF, NSS_RGN_ULGEOM_SZ),			\
	ZERO(NSS_RGN_REFG_OFF, NSS_RGN_REFG_SZ),			\
	ZERO(NSS_RGN_LANEXT_OFF, NSS_RGN_LANEXT_SZ),			\
	/* 0xffffffff = "never published": the relay skips the lane until the	\
	 * firmware's first real publish, and the quiesce expects no ack */	\
	POISON(NSS_MB0_OFF + NSS_CRUMB_WBMTP, CRUMB_ROW),		\
	POISON(NSS_MB0_OFF + NSS_CRUMB_TCLHP, CRUMB_ROW),		\
	POISON(NSS_MB0_OFF + NSS_CRUMB_GOACK, CRUMB_ROW)
#else
/* core 1: its own mailbox in its half; the Wi-Fi carves are core 0's */
#define INIT_LIST	ZERO(NSS_MB0_OFF, NSS_MB_SIZE)
#endif

/* counted from the list itself: a hand count that lagged an added range would make the host apply
 * only the first `num` entries, and the new carve would keep the previous boot's data */
#define INIT_ENTRIES	((NSS_RSC_U32)(sizeof((const struct nss_rsc_init_ent[]){ INIT_LIST }) / \
				       sizeof(struct nss_rsc_init_ent)))

_Static_assert(INIT_ENTRIES <= NSS_RSC_INIT_MAX, "NSS_RSC_INIT: raise NSS_RSC_INIT_MAX");
_Static_assert(NSS_GOACK_NEVER == 0xffffffffu, "the GO-ack poison is the POISON fill");

__attribute__((section(".resource_table"), used, aligned(8)))
const struct nss_fw_rsc_table nss_rsc_table = {
	.ver		= 1u,
	.num		= NSS_RSC_ENTRIES,
	.offset		= { RSC_OFF(init_type), RSC_OFF(svc_type) },
	.init_type	= NSS_RSC_INIT,
	.init		= { .num = INIT_ENTRIES, .ent = { INIT_LIST } },
	.svc_type	= NSS_RSC_SERVICE,
	.svc		= {
		.services	= NSS_FWB_SVC_WIFI,
		.abi_stamp	= NSS_ABI_STAMP,
		.abi_version	= NSS_ABI_VERSION,
		.workers	= LANE_COUNT - 1u,
		.mbox_da	= NSS_BASE + NSS_MB0_OFF,
		.mbox_len	= NSS_MB_SIZE,
		.caps		= NSS_CAP_IMEM_RINGS	/* dl_config adopts the EDMA's ring bases: the IMEM carve too */
				| NSS_CAP_DEEP_RINGS	/* ... and the deep IMEM carve, rings up to NSS_DL_NENT_MAX_DEEP (ABI 3.7) */
				| NSS_CAP_LIVE_TUNE	/* the per-lane AQL / CoDel / cap targets are read live (ABI 3.8) */
				| NSS_CAP_SPARSE_TID	/* sparse flows' frames take the host's TID (ABI 3.9) */
				| NSS_CAP_PRIO_FLOWS	/* priority flows bypass the cap and the backlog (ABI 3.9) */
				| NSS_CAP_SD_EXC,	/* the shutdown manifest covers the exception ring (ABI 3.11) */
	},
};
