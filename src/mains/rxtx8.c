// SPDX-License-Identifier: GPL-2.0-only
/* mains/rxtx8.c — composition root for the per-lane dual-role RX+TX datapath; the only
 * production main. The datapath does not run here: crt.S spawns the HMT worker lanes and routes
 * each HW thread (tid0 -> hmt_aggregator(), tid1 parks, tid2.. -> hmt_thread() on its own
 * ring set). This file only pulls the translation units together. */
#include "nss_lib.c"

