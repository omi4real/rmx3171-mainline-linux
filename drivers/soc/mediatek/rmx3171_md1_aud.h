/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Opt-in CCCI audio transport (ccci_aud: CCIF Q0 TX ch 5 / RX ch 4 +
 * bounded SMEM_USER_RAW_AUDIO mmap) for Realme Narzo 30A (RMX3171).
 */

#ifndef __RMX3171_MD1_AUD_H__
#define __RMX3171_MD1_AUD_H__

#include <linux/types.h>

#define RMX3171_AUD_CH_RX		4U
#define RMX3171_AUD_CH_TX		5U
#define RMX3171_AUD_CCCI_MAGIC		0xffffffffU

/* 16 B ccci_header + 3568 B stream payload (Gen93 0x0e00 CCIF MTU) */
#define RMX3171_AUD_MAX_TX_PKT		3584U
#define RMX3171_AUD_MAX_RX_PKT		4096U
#define RMX3171_AUD_RX_RING_SLOTS	64U
#define RMX3171_AUD_TX_WAIT_MS		200U

/* SMEM_USER_RAW_AUDIO (ID 9, feature 0x1a): 52 KiB window */
#define RMX3171_AUD_SMEM_AP_PHYS	0x7201b000ULL
#define RMX3171_AUD_SMEM_MD_PHYS	0x4001b000U
#define RMX3171_AUD_SMEM_SIZE		0x0000d000UL

struct device;
struct rmx3171_aud;

typedef int (*rmx3171_aud_q0_tx_fn)(void *priv, const void *pkt, u32 len,
				    unsigned int wait_ms);

struct rmx3171_aud_config {
	struct device *dev;
	const char *tag;
	phys_addr_t smem_base;
	size_t smem_size;
	rmx3171_aud_q0_tx_fn q0_tx;
	void *tx_priv;
};

struct rmx3171_aud_stats {
	u32 tx;
	u32 rx;
	u32 drop;
};

struct rmx3171_aud *rmx3171_aud_alloc(const struct rmx3171_aud_config *cfg);
int rmx3171_aud_register(struct rmx3171_aud *aud);
void rmx3171_aud_rx(struct rmx3171_aud *aud, const void *pkt, u32 len);
void rmx3171_aud_md_fault(struct rmx3171_aud *aud);
void rmx3171_aud_get_stats(struct rmx3171_aud *aud,
			   struct rmx3171_aud_stats *stats);
void rmx3171_aud_prepare_teardown(struct rmx3171_aud *aud);
void rmx3171_aud_teardown(struct rmx3171_aud *aud);

#endif /* __RMX3171_MD1_AUD_H__ */
