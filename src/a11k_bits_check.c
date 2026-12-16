// SPDX-License-Identifier: GPL-2.0-only
/* a11k_bits_check.c - compile-time cross-check of common/a11k_bits.h (the HW
 * descriptor bitfields the freestanding datapath engine decodes by hand) against
 * the REAL ath11k backports headers. Built -fsyntax-only from gen.sh (ATH11K=1),
 * same include pattern as nss_ath11k_leaves.c; nothing is linked.
 *
 * If a backports bump moves one of these bits, THIS fails the build — instead of
 * the REO wild-DMA filter silently passing link descriptors to the refill ring
 * (the full-SoC AXI wedge class) or the WBM classifier misreading TX status. */
#include "hal_desc.h"
#include "common/a11k_bits.h"
#include "common/hal_ath11k.h"	/* A11K_TCL_DESC_WORDS */
/* HTT_TX_WBM_COMP_INFO0_STATUS lives in dp.h, which drags in the full kernel
 * struct machinery (list_head/spinlock_t) the freestanding build can't parse.
 * gen.sh grep-checks that field's GENMASK against A11K_WBM_HTT_STATUS separately. */

/* ★ The TCL descriptor the fw writes must be exactly the ring's entry size. ath11k derives
 * that entry size as sizeof(hal_tlv_hdr) + sizeof(hal_tcl_data_cmd); the fw writes a fixed
 * A11K_TCL_DESC_WORDS. A backports bump that resizes either struct would otherwise make the
 * fw overrun every slot -- and the LAST slot writes past the ring, into host memory. */
_Static_assert(((sizeof(struct hal_tlv_hdr) + sizeof(struct hal_tcl_data_cmd)) >> 2) ==
	       A11K_TCL_DESC_WORDS,
	       "the TCL descriptor size moved in ath11k: the fw would write past every ring slot");

_Static_assert(HAL_REO_DEST_RING_INFO0_BUFFER_TYPE == (1u << A11K_REO_INFO0_BUF_TYPE_SH),
	       "REO info0 buffer_type bit drifted from a11k_bits.h");
_Static_assert(HAL_REO_DEST_RING_INFO0_PUSH_REASON ==
	       (A11K_REO_INFO0_PUSH_REASON_MASK << A11K_REO_INFO0_PUSH_REASON_SH),
	       "REO info0 push_reason field drifted from a11k_bits.h");
_Static_assert(HAL_REO_DEST_RING_PUSH_REASON_ROUTING_INSTRUCTION == A11K_REO_PUSH_ROUTING,
	       "REO ROUTING_INSTRUCTION value drifted from a11k_bits.h");
_Static_assert(HAL_REO_DEST_RING_INFO0_ERROR_CODE ==
	       (A11K_REO_INFO0_ERR_CODE_MASK << A11K_REO_INFO0_ERR_CODE_SH),
	       "REO info0 error_code field drifted from a11k_bits.h");
_Static_assert(BUFFER_ADDR_INFO1_SW_COOKIE ==
	       (A11K_REO_INFO1_COOKIE_MASK << A11K_REO_INFO1_COOKIE_SH),
	       "REO info1 SW_COOKIE field drifted from a11k_bits.h (exc cookie slice)");
_Static_assert(HAL_WBM_RELEASE_INFO0_REL_SRC_MODULE == A11K_WBM_REL_SRC_MASK,
	       "WBM release rel_src field drifted from a11k_bits.h");
_Static_assert(HAL_WBM_REL_SRC_MODULE_FW == A11K_WBM_REL_SRC_FW,
	       "WBM rel_src FW value drifted from a11k_bits.h");
_Static_assert(HAL_WBM_RELEASE_INFO0_TQM_RELEASE_REASON ==
	       (A11K_WBM_TQM_REASON_MASK << A11K_WBM_TQM_REASON_SH),
	       "WBM TQM release_reason field drifted from a11k_bits.h");
_Static_assert(HAL_TCL_DATA_CMD_INFO2_TID == A11K_TCL_INFO2_TID_MASK,
	       "TCL info2 TID field drifted from a11k_bits.h");
