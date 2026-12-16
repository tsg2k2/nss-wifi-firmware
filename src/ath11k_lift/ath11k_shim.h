/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ATH11K_SHIM_H
#define ATH11K_SHIM_H
/*
 * ath11k_shim.h - freestanding substrate for LIFTING ath11k (and qca-nss-dp)
 * leaf datapath functions onto the bare-metal UBI32 NSS core.
 *
 * The point of the lift: instead of
 * hand-re-deriving ath11k's descriptor FORMATS (and letting them drift from the
 * host driver), the NSS firmware uses ath11k's OWN structs + field macros +
 * leaf encode/decode functions, verbatim. This header is the ONLY thing we
 * write: it neuters ath11k's kernel-coupled umbrella header (core.h) and
 * supplies the handful of primitives the leaf functions actually touch.
 *
 * Trick: ath11k's hal_desc.h / hal_tx.h / hal.h all `#include "core.h"`, which
 * drags in the entire kernel (sk_buff, napi, locks, ...). We pre-define core.h's
 * include guard here so that include becomes a no-op, then provide the small set
 * of types/macros the format layer needs. Both the A53 host and the UBI32 core
 * are little-endian, so every le<->cpu conversion is the identity.
 */

/* --- neuter the kernel-coupled ath11k umbrella headers --- */
#define ATH11K_CORE_H		/* core.h body skipped */
#define ATH11K_HAL_H		/* hal.h body skipped if pulled (we re-provide consts) */

/* --- kernel attribute macros (normally from linux/compiler.h) --- */
#define __packed		__attribute__((packed))
#define __aligned(x)		__attribute__((aligned(x)))
#define __must_check
#define __maybe_unused		__attribute__((unused))
#define __always_unused		__attribute__((unused))
#define __bitwise
#define __force

/* --- fixed-width types (UBI32 is ILP32, LE) --- */
typedef unsigned char		u8;
typedef unsigned short		u16;
typedef unsigned int		u32;
typedef unsigned long long	u64;
typedef signed char		s8;
typedef short			s16;
typedef int			s32;
typedef long long		s64;
typedef unsigned char		uint8_t;
typedef unsigned short		uint16_t;
typedef unsigned int		uint32_t;
typedef unsigned long long	uint64_t;

/* __le* are just storage; on a LE target they are bit-identical to host order. */
typedef u16 __le16;
typedef u32 __le32;
typedef u64 __le64;
typedef u16 __be16;
typedef u32 __be32;

/* dma_addr_t kept 64-bit so ath11k's `(uint64_t)paddr >> 32` stays well-defined
 * (yields 0 for our <4GB physical addresses; the high BUFFER_ADDR field is 0). */
typedef u64 dma_addr_t;
typedef __SIZE_TYPE__ size_t;	/* identical to <stddef.h> -> no conflict */

#ifndef __cplusplus
typedef _Bool bool;
#define true 1
#define false 0
#endif

#ifndef NULL
#define NULL ((void *)0)
#endif

/* --- byte-order helpers: identity on LE --- */
#define __le16_to_cpu(x)	((u16)(x))
#define __le32_to_cpu(x)	((u32)(x))
#define __le64_to_cpu(x)	((u64)(x))
#define __cpu_to_le16(x)	((__le16)(x))
#define __cpu_to_le32(x)	((__le32)(x))
#define __cpu_to_le64(x)	((__le64)(x))
#define le16_to_cpu(x)		((u16)(x))
#define le32_to_cpu(x)		((u32)(x))
#define le64_to_cpu(x)		((u64)(x))
#define cpu_to_le16(x)		((__le16)(x))
#define cpu_to_le32(x)		((__le32)(x))
#define cpu_to_le64(x)		((__le64)(x))

/* --- bits.h / bitfield.h subset --- */
#define BIT(n)			(1u << (n))
#define GENMASK(h, l)		(((~0u) << (l)) & (~0u >> (31u - (h))))
#define __bf_shf(x)		((u32)__builtin_ffsll(x) - 1u)
#define FIELD_GET(_mask, _reg)	\
	((typeof(_mask))(((_reg) & (_mask)) >> __bf_shf(_mask)))
#define FIELD_PREP(_mask, _val)	\
	(((u32)(_val) << __bf_shf(_mask)) & (_mask))

/* hal.h constant the TX leaf references (hal.h itself is neutered). */
#define HAL_ADDR_MSB_REG_SHIFT	32

/* linux/if_ether.h constants referenced by rx_desc.h struct fields. */
#define ETH_ALEN	6
#define ETH_HLEN	14

/* --- enable_mesh stub: ath11k_hal_tx_cmd_desc_setup's signature takes a
 * `struct ath11k_base *ab` and, ONLY under `if (ti->enable_mesh)`, calls
 * ab->hw_params.hw_ops->tx_mesh_enable(). Our datapath never sets enable_mesh,
 * so that branch is dead; we provide just enough of the type to compile member
 * access. Callers pass ab = NULL. --- */
struct ath11k_base;
struct hal_tcl_data_cmd;
struct ath11k_hw_ops {
	void (*tx_mesh_enable)(struct ath11k_base *ab,
			       struct hal_tcl_data_cmd *tcl_cmd);
};
struct ath11k_hw_params_stub {
	struct ath11k_hw_ops *hw_ops;
};
struct ath11k_base {
	struct ath11k_hw_params_stub hw_params;
};

#endif /* ATH11K_SHIM_H */
