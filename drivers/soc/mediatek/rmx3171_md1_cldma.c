// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6768 Gen93 CLDMA (HIF=0) data engine and mainline WWAN raw-IP netdev glue
 * for Realme Narzo 30A (RMX3171).
 *
 * Register layout, 16-byte TGPD/TBD/RGPD descriptor formats, asymmetric
 * TX/RX framing (raw IP on TX; 4-byte lhif_header + raw IP on RX), and CCMNI
 * queue mapping follow the hardware-verified MT6768 Gen93 specification.
 */

#define pr_fmt(fmt) "rmx3171_md1_cldma: " fmt

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/errno.h>
#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/kernel.h>
#include <linux/netdevice.h>
#include <linux/netlink.h>
#include <linux/platform_device.h>
#include <linux/rcupdate.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/tcp.h>
#include <linux/types.h>
#include <linux/u64_stats_sync.h>
#include <linux/workqueue.h>
#include <linux/wwan.h>
#include <net/ip.h>
#include <net/pkt_sched.h>
#include <net/rtnetlink.h>

#include "rmx3171_md1_cldma.h"

#if IS_ENABLED(CONFIG_WWAN)

/* Ring geometry and CCMNI port limits */
#define CLDMA_TXQ_NUM			4U
#define CLDMA_TX_RING_SIZE		256U
#define CLDMA_TX_STOP_FREE		2U
#define CLDMA_TX_WAKE_FREE		32U
#define CLDMA_RX_RING_SIZE		512U
#define CLDMA_RX_BUF_SIZE		0x0e00U /* 3584 B */
#define CLDMA_MAX_LINKS			8U      /* ccmni0..7; index 8 is unused hole */
#define CLDMA_RESERVED_HOLE_ID		8U
#define CLDMA_MAX_MTU			(CLDMA_RX_BUF_SIZE - sizeof(struct cldma_lhif_hdr))
#define CLDMA_DMA_MASK_BITS		36U
#define CLDMA_STOP_POLL_US		5000U

/* AP_PDN (0x1021b000) TX (IN) registers */
#define CLDMA_AP_UL_START_ADDR(q)	(0x000U + 4U * (q))
#define CLDMA_AP_UL_START_ADDR_4MSB	0x010U
#define CLDMA_AP_UL_STATUS		0x028U
#define CLDMA_AP_UL_START_CMD		0x030U
#define CLDMA_AP_UL_RESUME_CMD		0x034U
#define CLDMA_AP_UL_STOP_CMD		0x038U

/* AP_AO (0x10014000) TX shadow (IN_AO) registers */
#define CLDMA_AP_UL_START_ADDR_BK(q)	(0x004U + 4U * (q))
#define CLDMA_AP_UL_START_ADDR_BK_4MSB	0x014U

/* AP_AO (0x10014000) RX (OUT_AO) registers */
#define CLDMA_AP_SO_CFG			0x400U
#define CLDMA_AP_SO_START_ADDR(q)	(0x404U + 4U * (q))
#define CLDMA_AP_SO_START_ADDR_4MSB	0x40cU
#define CLDMA_AP_SO_STATUS		0x414U
#define CLDMA_AP_SO_MTU_SIZE		0x418U

#define CLDMA_SO_CFG_OUT_EN		BIT(0)

/* AP_PDN (0x1021b000) RX (OUT) command registers */
#define CLDMA_AP_SO_START_CMD		0x404U
#define CLDMA_AP_SO_RESUME_CMD		0x408U
#define CLDMA_AP_SO_STOP_CMD		0x40cU

/* AP_PDN (0x1021b000) L2/L3 TX & RX IRQ registers */
#define CLDMA_AP_L2TISAR0		0x800U
#define CLDMA_AP_L2TIMR0		0x804U
#define CLDMA_AP_L2TIMCR0		0x808U
#define CLDMA_AP_L2TIMSR0		0x80cU
#define CLDMA_AP_L3TISAR0		0x810U
#define CLDMA_AP_L3TISAR1		0x814U
#define CLDMA_AP_L3TIMCR0		0x820U
#define CLDMA_AP_L3TIMCR1		0x824U
#define CLDMA_AP_L3TIMSR0		0x828U
#define CLDMA_AP_L3TIMSR1		0x82cU

#define CLDMA_AP_L2RISAR0		0x830U
#define CLDMA_AP_L3RISAR0		0x838U
#define CLDMA_AP_L3RISAR1		0x83cU
#define CLDMA_AP_L3RIMCR0		0x848U
#define CLDMA_AP_L3RIMCR1		0x84cU
#define CLDMA_AP_L3RIMSR0		0x850U
#define CLDMA_AP_L3RIMSR1		0x854U
#define CLDMA_AP_IP_BUSY		0x860U

/* AP_AO (0x10014000) RX L2 IRQ mask registers (NOTE: in AP_AO bank) */
#define CLDMA_AP_L2RIMR0		0x800U
#define CLDMA_AP_L2RIMCR0		0x804U
#define CLDMA_AP_L2RIMSR0		0x808U

/* Bitmasks */
#define CLDMA_BM_ALL_QUEUE		0x0fU
#define CLDMA_L2_TX_DONE_MASK		GENMASK(3, 0)
#define CLDMA_L2_TX_EMPTY_MASK		GENMASK(7, 4)
#define CLDMA_L2_TX_ERR_MASK		GENMASK(11, 8)
#define CLDMA_L2_TX_MASK_ALL		0x0fffU
#define CLDMA_L2_RX_DONE_BIT		BIT(0)
#define CLDMA_L2_RX_EMPTY_BIT		BIT(1)
#define CLDMA_L2_RX_ERR_BIT		BIT(2)
#define CLDMA_L2_RX_ACTIVE_BIT		BIT(8)
#define CLDMA_L2_RX_ISR_MASK		(CLDMA_L2_RX_DONE_BIT | CLDMA_L2_RX_EMPTY_BIT)
#define CLDMA_L2_RX_UNMASK_ALL		0x0007U
#define CLDMA_L3_MASK_ALL		0xffffffffU

/* Descriptor flags */
#define CLDMA_GPD_FLAG_HWO		BIT(0)
#define CLDMA_GPD_FLAG_BDP		BIT(1)
#define CLDMA_GPD_FLAG_IOC		BIT(7)
#define CLDMA_TGPD_INIT_FLAGS		(CLDMA_GPD_FLAG_IOC | CLDMA_GPD_FLAG_BDP) /* 0x82 */
#define CLDMA_TGPD_SUBMIT_FLAGS		(CLDMA_TGPD_INIT_FLAGS | CLDMA_GPD_FLAG_HWO)
#define CLDMA_RGPD_INIT_FLAGS		(CLDMA_GPD_FLAG_IOC | CLDMA_GPD_FLAG_HWO) /* 0x81 */
#define CLDMA_TGPD_NONUSED_SUBMIT	1U
#define CLDMA_TGPD_NONUSED_COLLECT	2U
#define CLDMA_TGPD_TX_FLAG_PRIO		0x1000U
#define CLDMA_BD_FLAG_EOL		BIT(0)

/* 16-byte TX GPD (4MSB byte is at +0x02) */
struct cldma_tgpd {
	u8 gpd_flags;
	u8 non_used;
	u8 addr_4msb;
	u8 netif_id;
	__le32 next_gpd_ptr;
	__le32 data_buff_ptr;
	__le16 data_buff_len;
	__le16 tx_flags;
} __packed;

/* 16-byte TX BD (4MSB byte is at +0x02) */
struct cldma_tbd {
	u8 bd_flags;
	u8 non_used;
	u8 addr_4msb;
	u8 reserved;
	__le32 next_bd_ptr;
	__le32 data_buff_ptr;
	__le16 data_buff_len;
	__le16 reserved2;
} __packed;

/* 16-byte RX GPD (4MSB byte is at +0x0e) */
struct cldma_rgpd {
	u8 gpd_flags;
	u8 reserved;
	__le16 allow_len;
	__le32 next_gpd_ptr;
	__le32 data_buff_ptr;
	__le16 data_buff_len;
	u8 addr_4msb;
	u8 debug_id;
} __packed;

/* 4-byte LHIF RX header prepended before raw IP bytes */
struct cldma_lhif_hdr {
	__le16 pdcp_count;
	__le16 word1;
} __packed;

#define CLDMA_LHIF_NETIF_MASK		GENMASK(12, 8)
#define CLDMA_LHIF_FLOW_MASK		GENMASK(6, 4)
#define CLDMA_LHIF_PKT_TYPE_MASK	GENMASK(3, 0)

static_assert(sizeof(struct cldma_tgpd) == 16);
static_assert(offsetof(struct cldma_tgpd, addr_4msb) == 0x02);
static_assert(offsetof(struct cldma_tgpd, netif_id) == 0x03);
static_assert(offsetof(struct cldma_tgpd, next_gpd_ptr) == 0x04);
static_assert(offsetof(struct cldma_tgpd, data_buff_ptr) == 0x08);
static_assert(offsetof(struct cldma_tgpd, data_buff_len) == 0x0c);
static_assert(offsetof(struct cldma_tgpd, tx_flags) == 0x0e);

static_assert(sizeof(struct cldma_tbd) == 16);
static_assert(offsetof(struct cldma_tbd, addr_4msb) == 0x02);
static_assert(offsetof(struct cldma_tbd, next_bd_ptr) == 0x04);
static_assert(offsetof(struct cldma_tbd, data_buff_ptr) == 0x08);
static_assert(offsetof(struct cldma_tbd, data_buff_len) == 0x0c);

static_assert(sizeof(struct cldma_rgpd) == 16);
static_assert(offsetof(struct cldma_rgpd, allow_len) == 0x02);
static_assert(offsetof(struct cldma_rgpd, next_gpd_ptr) == 0x04);
static_assert(offsetof(struct cldma_rgpd, data_buff_ptr) == 0x08);
static_assert(offsetof(struct cldma_rgpd, data_buff_len) == 0x0c);
static_assert(offsetof(struct cldma_rgpd, addr_4msb) == 0x0e);
static_assert(offsetof(struct cldma_rgpd, debug_id) == 0x0f);

static_assert(sizeof(struct cldma_lhif_hdr) == 4);

struct cldma_tx_slot {
	struct cldma_tgpd *tgpd;
	dma_addr_t tgpd_dma;
	struct cldma_tbd *tbd;
	dma_addr_t tbd_dma;
	struct sk_buff *skb;
	dma_addr_t data_dma;
	u16 data_len;
};

struct cldma_tx_queue {
	struct rmx3171_cldma *cldma;
	u8 qid;
	spinlock_t lock; /* Protects ring head/tail/used and slot descriptors */
	struct cldma_tx_slot *slots;
	u16 head;
	u16 tail;
	u16 used;
	u64 tx_packets;
	u64 tx_reclaimed;
	u64 tx_full_events;
};

struct cldma_rx_slot {
	struct cldma_rgpd *rgpd;
	dma_addr_t rgpd_dma;
	dma_addr_t next_rgpd_dma;
	struct sk_buff *skb;
	dma_addr_t data_dma;
};

struct cldma_rx_queue {
	struct cldma_rx_slot *slots;
	u16 idx;
};

struct rmx3171_cldma_link {
	struct rmx3171_cldma *cldma;
	struct net_device *ndev;
	u8 if_id;
	u8 txq_normal;
	u8 txq_ack;
	struct u64_stats_sync tx_syncp;
	u64_stats_t tx_packets;
	u64_stats_t tx_bytes;
	struct u64_stats_sync rx_syncp;
	u64_stats_t rx_packets;
	u64_stats_t rx_bytes;
	atomic64_t tx_dropped;
	atomic64_t tx_errors;
};

struct rmx3171_cldma {
	struct platform_device *pdev;
	struct device *dev;
	void __iomem *ap_ao;
	void __iomem *ap_pdn;
	int irq;

	struct dma_pool *tgpd_pool;
	struct dma_pool *tbd_pool;
	struct dma_pool *rgpd_pool;

	struct cldma_tx_queue txq[CLDMA_TXQ_NUM];
	struct cldma_rx_queue rxq;

	spinlock_t kick_lock; /* Serializes UL_START_CMD / UL_RESUME_CMD / tx_started */
	bool tx_started;
	bool hw_started;
	bool irq_requested;
	bool napi_added;
	bool napi_enabled;
	bool wwan_registered;
	bool stopping;

	struct net_device *napi_dev;
	struct napi_struct rx_napi;
	struct work_struct tx_work;
	atomic_t tx_irq_pending;
	atomic_t rx_empty_seen;

	struct rmx3171_cldma_link __rcu *links[CLDMA_MAX_LINKS];

	/* Diagnostic counters */
	atomic64_t irq_total;
	atomic64_t tx_irqs;
	atomic64_t tx_err_irqs;
	atomic64_t rx_irqs;
	atomic64_t rx_empty_irqs;
	atomic64_t rx_err_irqs;
	atomic64_t rx_packets;
	atomic64_t rx_bytes;
	atomic64_t rx_len_err;
	atomic64_t rx_proto_err;
	atomic64_t rx_nolink_drop;
	atomic64_t rx_alloc_err;
	atomic64_t rx_dma_err;
};

static inline u8 cldma_pack_4msb(dma_addr_t hi_addr, dma_addr_t lo_addr)
{
	return (((u8)upper_32_bits(hi_addr) & 0x0fU) << 4) |
	       ((u8)upper_32_bits(lo_addr) & 0x0fU);
}

static inline void cldma_ack_ip_busy(struct rmx3171_cldma *cldma)
{
	u32 val = readl(cldma->ap_pdn + CLDMA_AP_IP_BUSY);

	writel(val, cldma->ap_pdn + CLDMA_AP_IP_BUSY);
}

static void cldma_ccmni_txq_map(u8 if_id, u8 *normal_q, u8 *ack_q)
{
	switch (if_id) {
	case 0:
	case 1:
	case 7:
		*normal_q = 0;
		*ack_q = 1;
		break;
	case 2:
	case 3:
	case 4:
	case 5:
	case 6:
	default:
		*normal_q = 2;
		*ack_q = 2;
		break;
	}
}

static bool cldma_is_tcp_ack(const struct sk_buff *skb)
{
	const u8 *data = skb->data;
	u8 ver;

	if (skb->len < sizeof(struct iphdr))
		return false;

	ver = data[0] >> 4;
	if (ver == 4) {
		const struct iphdr *iph = (const struct iphdr *)data;
		const struct tcphdr *tcph;
		unsigned int ihl, tot_len, th_len;

		if (iph->protocol != IPPROTO_TCP)
			return false;
		if (ntohs(iph->frag_off) & (IP_MF | IP_OFFSET))
			return false;
		ihl = iph->ihl * 4U;
		if (ihl < sizeof(*iph) || skb->len < ihl + sizeof(*tcph))
			return false;
		tot_len = ntohs(iph->tot_len);
		tcph = (const struct tcphdr *)(data + ihl);
		th_len = tcph->doff * 4U;
		if (th_len < sizeof(*tcph) || tot_len > ihl + th_len)
			return false;
		return tcph->ack && !tcph->syn && !tcph->fin && !tcph->rst;
	}

	if (ver == 6 && skb->len >= sizeof(struct ipv6hdr) + sizeof(struct tcphdr)) {
		const struct ipv6hdr *ip6h = (const struct ipv6hdr *)data;
		const struct tcphdr *tcph;
		unsigned int payload_len, th_len;

		if (ip6h->nexthdr != IPPROTO_TCP)
			return false;
		payload_len = ntohs(ip6h->payload_len);
		tcph = (const struct tcphdr *)(data + sizeof(*ip6h));
		th_len = tcph->doff * 4U;
		if (th_len < sizeof(*tcph) || payload_len > th_len)
			return false;
		return tcph->ack && !tcph->syn && !tcph->fin && !tcph->rst;
	}

	return false;
}

static void cldma_kick_txq(struct rmx3171_cldma *cldma, u8 qid)
{
	unsigned long flags;

	spin_lock_irqsave(&cldma->kick_lock, flags);
	if (!READ_ONCE(cldma->stopping)) {
		if (!cldma->tx_started) {
			writel(CLDMA_BM_ALL_QUEUE,
			       cldma->ap_pdn + CLDMA_AP_UL_START_CMD);
			(void)readl(cldma->ap_pdn + CLDMA_AP_UL_START_CMD);
			cldma->tx_started = true;
		} else if (!(readl(cldma->ap_pdn + CLDMA_AP_UL_STATUS) &
			     BIT(qid))) {
			writel(BIT(qid),
			       cldma->ap_pdn + CLDMA_AP_UL_RESUME_CMD);
			(void)readl(cldma->ap_pdn + CLDMA_AP_UL_RESUME_CMD);
		}
	}
	spin_unlock_irqrestore(&cldma->kick_lock, flags);
}

static void cldma_wake_links_for_txq(struct rmx3171_cldma *cldma, u8 qid)
{
	unsigned int i;

	rcu_read_lock();
	for (i = 0; i < CLDMA_MAX_LINKS; i++) {
		struct rmx3171_cldma_link *link;

		link = rcu_dereference(cldma->links[i]);
		if (!link || !link->ndev)
			continue;
		if (link->txq_normal != qid && link->txq_ack != qid)
			continue;
		if (netif_running(link->ndev) &&
		    netif_queue_stopped(link->ndev))
			netif_wake_queue(link->ndev);
	}
	rcu_read_unlock();
}

static void cldma_reclaim_txq(struct cldma_tx_queue *txq)
{
	struct rmx3171_cldma *cldma = txq->cldma;
	struct sk_buff_head free_list;
	bool need_resume = false;
	bool wake_links = false;
	u16 free_slots;

	__skb_queue_head_init(&free_list);

	spin_lock_bh(&txq->lock);
	while (txq->used > 0) {
		struct cldma_tx_slot *slot = &txq->slots[txq->tail];

		if (READ_ONCE(slot->tgpd->gpd_flags) & CLDMA_GPD_FLAG_HWO)
			break;

		dma_rmb();
		slot->tgpd->non_used = CLDMA_TGPD_NONUSED_COLLECT;
		slot->tgpd->data_buff_len = 0;
		slot->tbd->data_buff_len = 0;

		if (slot->data_dma) {
			dma_unmap_single(cldma->dev, slot->data_dma,
					 slot->data_len, DMA_TO_DEVICE);
			slot->data_dma = 0;
			slot->data_len = 0;
		}
		if (slot->skb) {
			__skb_queue_tail(&free_list, slot->skb);
			slot->skb = NULL;
		}

		txq->tail = (txq->tail + 1U) & (CLDMA_TX_RING_SIZE - 1U);
		txq->used--;
		txq->tx_reclaimed++;
	}

	free_slots = (CLDMA_TX_RING_SIZE - 1U) - txq->used;
	if (txq->used > 0 && !READ_ONCE(cldma->stopping))
		need_resume = true;
	if (free_slots >= CLDMA_TX_WAKE_FREE && !READ_ONCE(cldma->stopping))
		wake_links = true;
	spin_unlock_bh(&txq->lock);

	if (need_resume)
		cldma_kick_txq(cldma, txq->qid);

	if (wake_links)
		cldma_wake_links_for_txq(cldma, txq->qid);

	while (!skb_queue_empty(&free_list))
		dev_consume_skb_any(__skb_dequeue(&free_list));
}

static void rmx3171_cldma_tx_work(struct work_struct *work)
{
	struct rmx3171_cldma *cldma =
		container_of(work, struct rmx3171_cldma, tx_work);
	u32 pending;
	u8 q;

	if (READ_ONCE(cldma->stopping))
		return;

	cldma_ack_ip_busy(cldma);
	pending = (u32)atomic_xchg(&cldma->tx_irq_pending, 0);

	for (q = 0; q < CLDMA_TXQ_NUM; q++) {
		if ((pending & (BIT(q) | BIT(q + 4U))) ||
		    READ_ONCE(cldma->txq[q].used) > 0)
			cldma_reclaim_txq(&cldma->txq[q]);
	}
}

static void cldma_rearm_rgpd_inplace(struct cldma_rx_slot *slot)
{
	slot->rgpd->allow_len = cpu_to_le16(CLDMA_RX_BUF_SIZE);
	slot->rgpd->data_buff_len = 0;
	slot->rgpd->debug_id = 0;
	dma_wmb();
	WRITE_ONCE(slot->rgpd->gpd_flags, CLDMA_RGPD_INIT_FLAGS);
}

static int rmx3171_cldma_rx_poll(struct napi_struct *napi, int budget)
{
	struct rmx3171_cldma *cldma =
		container_of(napi, struct rmx3171_cldma, rx_napi);
	struct cldma_rx_queue *rxq = &cldma->rxq;
	int work_done = 0;

	while (work_done < budget) {
		struct cldma_rx_slot *slot = &rxq->slots[rxq->idx];
		struct sk_buff *old_skb, *new_skb;
		const struct cldma_lhif_hdr *lhif;
		struct rmx3171_cldma_link *link;
		struct net_device *ndev;
		dma_addr_t old_dma, new_dma;
		u16 rx_len, word1;
		__be16 proto;
		u8 flags, netif_id;

		flags = READ_ONCE(slot->rgpd->gpd_flags);
		if (flags & CLDMA_GPD_FLAG_HWO)
			break;

		dma_rmb();
		rx_len = le16_to_cpu(slot->rgpd->data_buff_len);
		if (rx_len <= sizeof(*lhif) || rx_len > CLDMA_RX_BUF_SIZE) {
			atomic64_inc(&cldma->rx_len_err);
			cldma_rearm_rgpd_inplace(slot);
			rxq->idx = (rxq->idx + 1U) & (CLDMA_RX_RING_SIZE - 1U);
			work_done++;
			continue;
		}

		new_skb = alloc_skb(CLDMA_RX_BUF_SIZE, GFP_ATOMIC);
		if (!new_skb) {
			atomic64_inc(&cldma->rx_alloc_err);
			cldma_rearm_rgpd_inplace(slot);
			rxq->idx = (rxq->idx + 1U) & (CLDMA_RX_RING_SIZE - 1U);
			work_done++;
			continue;
		}

		new_dma = dma_map_single(cldma->dev, new_skb->data,
					 CLDMA_RX_BUF_SIZE, DMA_FROM_DEVICE);
		if (dma_mapping_error(cldma->dev, new_dma)) {
			dev_kfree_skb(new_skb);
			atomic64_inc(&cldma->rx_dma_err);
			cldma_rearm_rgpd_inplace(slot);
			rxq->idx = (rxq->idx + 1U) & (CLDMA_RX_RING_SIZE - 1U);
			work_done++;
			continue;
		}

		old_skb = slot->skb;
		old_dma = slot->data_dma;
		dma_unmap_single(cldma->dev, old_dma, CLDMA_RX_BUF_SIZE,
				 DMA_FROM_DEVICE);

		/* Refill RGPD with the fresh replacement buffer */
		slot->skb = new_skb;
		slot->data_dma = new_dma;
		slot->rgpd->allow_len = cpu_to_le16(CLDMA_RX_BUF_SIZE);
		slot->rgpd->data_buff_ptr = cpu_to_le32(lower_32_bits(new_dma));
		slot->rgpd->data_buff_len = 0;
		slot->rgpd->addr_4msb = cldma_pack_4msb(slot->next_rgpd_dma,
							new_dma);
		slot->rgpd->debug_id = 0;
		dma_wmb();
		WRITE_ONCE(slot->rgpd->gpd_flags, CLDMA_RGPD_INIT_FLAGS);

		rxq->idx = (rxq->idx + 1U) & (CLDMA_RX_RING_SIZE - 1U);
		work_done++;

		skb_put(old_skb, rx_len);
		lhif = (const struct cldma_lhif_hdr *)old_skb->data;
		word1 = le16_to_cpu(lhif->word1);
		netif_id = FIELD_GET(CLDMA_LHIF_NETIF_MASK, word1);
		skb_pull(old_skb, sizeof(*lhif));

		switch (old_skb->data[0] & 0xf0U) {
		case 0x40U:
			proto = htons(ETH_P_IP);
			break;
		case 0x60U:
			proto = htons(ETH_P_IPV6);
			break;
		default:
			atomic64_inc(&cldma->rx_proto_err);
			dev_kfree_skb(old_skb);
			continue;
		}

		rcu_read_lock();
		link = (netif_id < CLDMA_MAX_LINKS) ?
		       rcu_dereference(cldma->links[netif_id]) : NULL;
		if (!link || !netif_running(link->ndev)) {
			rcu_read_unlock();
			atomic64_inc(&cldma->rx_nolink_drop);
			dev_kfree_skb(old_skb);
			continue;
		}

		ndev = link->ndev;
		old_skb->dev = ndev;
		old_skb->protocol = proto;
		skb_reset_network_header(old_skb);

		u64_stats_update_begin(&link->rx_syncp);
		u64_stats_inc(&link->rx_packets);
		u64_stats_add(&link->rx_bytes, old_skb->len);
		u64_stats_update_end(&link->rx_syncp);

		atomic64_inc(&cldma->rx_packets);
		atomic64_add(old_skb->len, &cldma->rx_bytes);

		napi_gro_receive(napi, old_skb);
		rcu_read_unlock();
	}

	cldma_ack_ip_busy(cldma);

	if (atomic_xchg(&cldma->rx_empty_seen, 0) &&
	    !READ_ONCE(cldma->stopping) &&
	    !(readl(cldma->ap_ao + CLDMA_AP_SO_STATUS) & BIT(0))) {
		writel(BIT(0), cldma->ap_pdn + CLDMA_AP_SO_RESUME_CMD);
		(void)readl(cldma->ap_pdn + CLDMA_AP_SO_RESUME_CMD);
	}

	if (work_done < budget && napi_complete_done(napi, work_done)) {
		if (!READ_ONCE(cldma->stopping)) {
			writel(CLDMA_L2_RX_UNMASK_ALL,
			       cldma->ap_ao + CLDMA_AP_L2RIMCR0);
			if (!(READ_ONCE(rxq->slots[rxq->idx].rgpd->gpd_flags) &
			      CLDMA_GPD_FLAG_HWO))
				napi_schedule(napi);
		}
	}

	return work_done;
}

static irqreturn_t rmx3171_cldma_isr(int irq, void *dev_id)
{
	struct rmx3171_cldma *cldma = dev_id;
	u32 l2_tx, l2_tx_mask, tx_pend;
	u32 l2_rx, l2_rx_mask, rx_pend;
	bool handled = false;

	atomic64_inc(&cldma->irq_total);

	l2_tx = readl(cldma->ap_pdn + CLDMA_AP_L2TISAR0);
	l2_tx_mask = readl(cldma->ap_pdn + CLDMA_AP_L2TIMR0);
	tx_pend = l2_tx & ~l2_tx_mask & CLDMA_L2_TX_MASK_ALL;

	l2_rx = readl(cldma->ap_pdn + CLDMA_AP_L2RISAR0);
	l2_rx_mask = readl(cldma->ap_ao + CLDMA_AP_L2RIMR0);
	rx_pend = l2_rx & ~l2_rx_mask & CLDMA_L2_RX_UNMASK_ALL;

	if (rx_pend) {
		handled = true;
		atomic64_inc(&cldma->rx_irqs);

		if (rx_pend & CLDMA_L2_RX_EMPTY_BIT) {
			atomic64_inc(&cldma->rx_empty_irqs);
			atomic_set(&cldma->rx_empty_seen, 1);
		}
		if (rx_pend & CLDMA_L2_RX_ERR_BIT) {
			u32 l3_r0 = readl(cldma->ap_pdn + CLDMA_AP_L3RISAR0);
			u32 l3_r1 = readl(cldma->ap_pdn + CLDMA_AP_L3RISAR1);

			if (l3_r0)
				writel(l3_r0, cldma->ap_pdn + CLDMA_AP_L3RISAR0);
			if (l3_r1)
				writel(l3_r1, cldma->ap_pdn + CLDMA_AP_L3RISAR1);
			atomic64_inc(&cldma->rx_err_irqs);
			dev_warn_ratelimited(cldma->dev,
					     "CLDMA RX err L2RISAR0=0x%08x L3=(0x%08x,0x%08x)\n",
					     l2_rx, l3_r0, l3_r1);
		}

		/* Mask RX done+empty (0x3) in AP_AO before clearing W1C L2RISAR0 */
		writel(CLDMA_L2_RX_ISR_MASK, cldma->ap_ao + CLDMA_AP_L2RIMSR0);
		writel(rx_pend, cldma->ap_pdn + CLDMA_AP_L2RISAR0);

		if (likely(!READ_ONCE(cldma->stopping)))
			napi_schedule(&cldma->rx_napi);
	}

	if (tx_pend) {
		handled = true;
		atomic64_inc(&cldma->tx_irqs);

		if (tx_pend & CLDMA_L2_TX_ERR_MASK) {
			u32 l3_t0 = readl(cldma->ap_pdn + CLDMA_AP_L3TISAR0);
			u32 l3_t1 = readl(cldma->ap_pdn + CLDMA_AP_L3TISAR1);

			if (l3_t0)
				writel(l3_t0, cldma->ap_pdn + CLDMA_AP_L3TISAR0);
			if (l3_t1)
				writel(l3_t1, cldma->ap_pdn + CLDMA_AP_L3TISAR1);
			atomic64_inc(&cldma->tx_err_irqs);
			dev_warn_ratelimited(cldma->dev,
					     "CLDMA TX err L2TISAR0=0x%08x L3=(0x%08x,0x%08x)\n",
					     l2_tx, l3_t0, l3_t1);
		}

		writel(tx_pend, cldma->ap_pdn + CLDMA_AP_L2TISAR0);
		atomic_or((int)tx_pend, &cldma->tx_irq_pending);

		if (likely(!READ_ONCE(cldma->stopping)))
			schedule_work(&cldma->tx_work);
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static int rmx3171_cldma_ndo_open(struct net_device *ndev)
{
	struct rmx3171_cldma_link *link = wwan_netdev_drvpriv(ndev);

	if (READ_ONCE(link->cldma->stopping))
		return -ENODEV;

	netif_carrier_on(ndev);
	netif_start_queue(ndev);
	return 0;
}

static int rmx3171_cldma_ndo_stop(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	netif_carrier_off(ndev);
	return 0;
}

static netdev_tx_t rmx3171_cldma_ndo_start_xmit(struct sk_buff *skb,
						struct net_device *ndev)
{
	struct rmx3171_cldma_link *link = wwan_netdev_drvpriv(ndev);
	struct rmx3171_cldma *cldma = link->cldma;
	struct cldma_tx_queue *txq;
	struct cldma_tx_slot *slot;
	dma_addr_t data_dma;
	unsigned int skb_len;
	bool is_ack;
	u16 tx_flags;
	u16 free_slots;
	u8 qid;

	if (unlikely(READ_ONCE(cldma->stopping))) {
		atomic64_inc(&link->tx_dropped);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	if (unlikely(skb_linearize(skb))) {
		atomic64_inc(&link->tx_dropped);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	skb_len = skb->len;
	if (unlikely(skb_len == 0 || skb_len > CLDMA_RX_BUF_SIZE ||
		     ((skb->data[0] & 0xf0U) != 0x40U &&
		      (skb->data[0] & 0xf0U) != 0x60U))) {
		atomic64_inc(&link->tx_dropped);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	is_ack = cldma_is_tcp_ack(skb);
	qid = is_ack ? link->txq_ack : link->txq_normal;
	tx_flags = is_ack ? CLDMA_TGPD_TX_FLAG_PRIO : 0U;
	txq = &cldma->txq[qid];

	spin_lock(&txq->lock);
	if (unlikely(txq->used >= CLDMA_TX_RING_SIZE - 1U)) {
		txq->tx_full_events++;
		netif_stop_queue(ndev);
		spin_unlock(&txq->lock);
		return NETDEV_TX_BUSY;
	}

	data_dma = dma_map_single(cldma->dev, skb->data, skb_len,
				  DMA_TO_DEVICE);
	if (unlikely(dma_mapping_error(cldma->dev, data_dma))) {
		spin_unlock(&txq->lock);
		atomic64_inc(&link->tx_errors);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	slot = &txq->slots[txq->head];
	slot->skb = skb;
	slot->data_dma = data_dma;
	slot->data_len = (u16)skb_len;

	/* Populate single EOL TBD pointing to linear raw IP payload */
	slot->tbd->bd_flags = CLDMA_BD_FLAG_EOL;
	slot->tbd->non_used = 1U;
	slot->tbd->addr_4msb = cldma_pack_4msb(0, data_dma);
	slot->tbd->reserved = 0;
	slot->tbd->next_bd_ptr = 0;
	slot->tbd->data_buff_ptr = cpu_to_le32(lower_32_bits(data_dma));
	slot->tbd->data_buff_len = cpu_to_le16(skb_len);
	slot->tbd->reserved2 = 0;

	/* Populate TGPD (next_gpd_ptr, data_buff_ptr -> TBD, addr_4msb are static) */
	slot->tgpd->non_used = CLDMA_TGPD_NONUSED_SUBMIT;
	slot->tgpd->netif_id = link->if_id;
	slot->tgpd->data_buff_len = cpu_to_le16(skb_len);
	slot->tgpd->tx_flags = cpu_to_le16(tx_flags);

	/* Ensure TBD and TGPD fields are visible in memory before setting HWO */
	dma_wmb();
	WRITE_ONCE(slot->tgpd->gpd_flags, CLDMA_TGPD_SUBMIT_FLAGS);
	dma_wmb();

	txq->head = (txq->head + 1U) & (CLDMA_TX_RING_SIZE - 1U);
	txq->used++;
	txq->tx_packets++;

	free_slots = (CLDMA_TX_RING_SIZE - 1U) - txq->used;
	if (free_slots < CLDMA_TX_STOP_FREE)
		netif_stop_queue(ndev);

	cldma_kick_txq(cldma, qid);
	spin_unlock(&txq->lock);

	u64_stats_update_begin(&link->tx_syncp);
	u64_stats_inc(&link->tx_packets);
	u64_stats_add(&link->tx_bytes, skb_len);
	u64_stats_update_end(&link->tx_syncp);

	return NETDEV_TX_OK;
}

static void rmx3171_cldma_ndo_tx_timeout(struct net_device *ndev,
					 unsigned int txqueue)
{
	struct rmx3171_cldma_link *link = wwan_netdev_drvpriv(ndev);
	struct rmx3171_cldma *cldma = link->cldma;

	atomic64_inc(&link->tx_errors);
	netdev_warn(ndev,
		    "CLDMA TX timeout on ccmni%u (UL_STATUS=0x%08x L2TISAR0=0x%08x)\n",
		    link->if_id,
		    readl(cldma->ap_pdn + CLDMA_AP_UL_STATUS),
		    readl(cldma->ap_pdn + CLDMA_AP_L2TISAR0));

	if (!READ_ONCE(cldma->stopping))
		schedule_work(&cldma->tx_work);
}

static void rmx3171_cldma_ndo_get_stats64(struct net_device *ndev,
					  struct rtnl_link_stats64 *stats)
{
	struct rmx3171_cldma_link *link = wwan_netdev_drvpriv(ndev);
	unsigned int start;

	do {
		start = u64_stats_fetch_begin(&link->rx_syncp);
		stats->rx_packets = u64_stats_read(&link->rx_packets);
		stats->rx_bytes = u64_stats_read(&link->rx_bytes);
	} while (u64_stats_fetch_retry(&link->rx_syncp, start));

	do {
		start = u64_stats_fetch_begin(&link->tx_syncp);
		stats->tx_packets = u64_stats_read(&link->tx_packets);
		stats->tx_bytes = u64_stats_read(&link->tx_bytes);
	} while (u64_stats_fetch_retry(&link->tx_syncp, start));

	stats->tx_dropped = atomic64_read(&link->tx_dropped);
	stats->tx_errors = atomic64_read(&link->tx_errors);
}

static const struct net_device_ops rmx3171_cldma_netdev_ops = {
	.ndo_open = rmx3171_cldma_ndo_open,
	.ndo_stop = rmx3171_cldma_ndo_stop,
	.ndo_start_xmit = rmx3171_cldma_ndo_start_xmit,
	.ndo_tx_timeout = rmx3171_cldma_ndo_tx_timeout,
	.ndo_get_stats64 = rmx3171_cldma_ndo_get_stats64,
};

static void rmx3171_cldma_wwan_setup(struct net_device *ndev)
{
	ndev->header_ops = NULL;
	ndev->type = ARPHRD_NONE;
	ndev->mtu = ETH_DATA_LEN;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = CLDMA_MAX_MTU;
	ndev->tx_queue_len = DEFAULT_TX_QUEUE_LEN;
	ndev->watchdog_timeo = 5 * HZ;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->features = NETIF_F_VLAN_CHALLENGED;
	ndev->needs_free_netdev = true;
	ndev->netdev_ops = &rmx3171_cldma_netdev_ops;
}

static int rmx3171_cldma_wwan_newlink(void *ctxt, struct net_device *ndev,
				      u32 if_id,
				      struct netlink_ext_ack *extack)
{
	struct rmx3171_cldma *cldma = ctxt;
	struct rmx3171_cldma_link *link;
	int ret;

	if (if_id == CLDMA_RESERVED_HOLE_ID || if_id >= CLDMA_MAX_LINKS) {
		NL_SET_ERR_MSG_MOD(extack,
				   "Invalid CCMNI link ID (valid 0..7; 8 is reserved hole)");
		return -EINVAL;
	}

	if (rcu_access_pointer(cldma->links[if_id])) {
		NL_SET_ERR_MSG_MOD(extack, "CCMNI link ID already exists");
		return -EEXIST;
	}

	link = wwan_netdev_drvpriv(ndev);
	link->cldma = cldma;
	link->ndev = ndev;
	link->if_id = (u8)if_id;
	cldma_ccmni_txq_map(link->if_id, &link->txq_normal, &link->txq_ack);
	u64_stats_init(&link->tx_syncp);
	u64_stats_init(&link->rx_syncp);
	atomic64_set(&link->tx_dropped, 0);
	atomic64_set(&link->tx_errors, 0);

	ret = register_netdevice(ndev);
	if (ret)
		return ret;

	netif_device_attach(ndev);
	rcu_assign_pointer(cldma->links[if_id], link);

	dev_info(cldma->dev,
		 "cldma: registered WWAN netdev %s (ccmni%u -> txq=%u ack_txq=%u)\n",
		 netdev_name(ndev), link->if_id, link->txq_normal,
		 link->txq_ack);
	return 0;
}

static void rmx3171_cldma_wwan_dellink(void *ctxt, struct net_device *ndev,
				       struct list_head *head)
{
	struct rmx3171_cldma_link *link = wwan_netdev_drvpriv(ndev);
	struct rmx3171_cldma *cldma = ctxt;
	u8 if_id = link->if_id;

	if (if_id < CLDMA_MAX_LINKS &&
	    rcu_access_pointer(cldma->links[if_id]) == link) {
		RCU_INIT_POINTER(cldma->links[if_id], NULL);
		synchronize_rcu();
	}

	unregister_netdevice_queue(ndev, head);
}

static const struct wwan_ops rmx3171_cldma_wwan_ops = {
	.priv_size = sizeof(struct rmx3171_cldma_link),
	.setup = rmx3171_cldma_wwan_setup,
	.newlink = rmx3171_cldma_wwan_newlink,
	.dellink = rmx3171_cldma_wwan_dellink,
};

static int cldma_alloc_tx_rings(struct rmx3171_cldma *cldma)
{
	u8 q;

	for (q = 0; q < CLDMA_TXQ_NUM; q++) {
		struct cldma_tx_queue *txq = &cldma->txq[q];
		u16 i;

		txq->cldma = cldma;
		txq->qid = q;
		spin_lock_init(&txq->lock);

		txq->slots = kcalloc(CLDMA_TX_RING_SIZE, sizeof(*txq->slots),
				     GFP_KERNEL);
		if (!txq->slots)
			return -ENOMEM;

		for (i = 0; i < CLDMA_TX_RING_SIZE; i++) {
			struct cldma_tx_slot *slot = &txq->slots[i];

			slot->tgpd = dma_pool_zalloc(cldma->tgpd_pool,
						     GFP_KERNEL,
						     &slot->tgpd_dma);
			if (!slot->tgpd)
				return -ENOMEM;

			slot->tbd = dma_pool_zalloc(cldma->tbd_pool,
						    GFP_KERNEL,
						    &slot->tbd_dma);
			if (!slot->tbd)
				return -ENOMEM;
		}

		/* Link circular TGPD chain; stock init gpd_flags=0x82 (HWO=0) */
		for (i = 0; i < CLDMA_TX_RING_SIZE; i++) {
			struct cldma_tx_slot *slot = &txq->slots[i];
			dma_addr_t next_dma =
				txq->slots[(i + 1U) & (CLDMA_TX_RING_SIZE - 1U)].tgpd_dma;

			slot->tgpd->gpd_flags = CLDMA_TGPD_INIT_FLAGS;
			slot->tgpd->non_used = 0;
			slot->tgpd->addr_4msb = cldma_pack_4msb(next_dma,
								slot->tbd_dma);
			slot->tgpd->netif_id = 0;
			slot->tgpd->next_gpd_ptr =
				cpu_to_le32(lower_32_bits(next_dma));
			slot->tgpd->data_buff_ptr =
				cpu_to_le32(lower_32_bits(slot->tbd_dma));
			slot->tgpd->data_buff_len = 0;
			slot->tgpd->tx_flags = 0;

			slot->tbd->bd_flags = CLDMA_BD_FLAG_EOL;
			slot->tbd->non_used = 1U;
		}
	}

	return 0;
}

static int cldma_alloc_rx_ring(struct rmx3171_cldma *cldma)
{
	struct cldma_rx_queue *rxq = &cldma->rxq;
	u16 i;

	rxq->slots = kcalloc(CLDMA_RX_RING_SIZE, sizeof(*rxq->slots),
			     GFP_KERNEL);
	if (!rxq->slots)
		return -ENOMEM;

	for (i = 0; i < CLDMA_RX_RING_SIZE; i++) {
		struct cldma_rx_slot *slot = &rxq->slots[i];

		slot->rgpd = dma_pool_zalloc(cldma->rgpd_pool, GFP_KERNEL,
					     &slot->rgpd_dma);
		if (!slot->rgpd)
			return -ENOMEM;

		slot->skb = alloc_skb(CLDMA_RX_BUF_SIZE, GFP_KERNEL);
		if (!slot->skb)
			return -ENOMEM;

		slot->data_dma = dma_map_single(cldma->dev, slot->skb->data,
						CLDMA_RX_BUF_SIZE,
						DMA_FROM_DEVICE);
		if (dma_mapping_error(cldma->dev, slot->data_dma)) {
			dev_kfree_skb(slot->skb);
			slot->skb = NULL;
			slot->data_dma = 0;
			return -ENOMEM;
		}
	}

	/* Link circular RGPD chain with allow_len=3584 and gpd_flags=0x81 (IOC|HWO) */
	for (i = 0; i < CLDMA_RX_RING_SIZE; i++) {
		struct cldma_rx_slot *slot = &rxq->slots[i];
		dma_addr_t next_dma =
			rxq->slots[(i + 1U) & (CLDMA_RX_RING_SIZE - 1U)].rgpd_dma;

		slot->next_rgpd_dma = next_dma;
		slot->rgpd->reserved = 0;
		slot->rgpd->allow_len = cpu_to_le16(CLDMA_RX_BUF_SIZE);
		slot->rgpd->next_gpd_ptr = cpu_to_le32(lower_32_bits(next_dma));
		slot->rgpd->data_buff_ptr =
			cpu_to_le32(lower_32_bits(slot->data_dma));
		slot->rgpd->data_buff_len = 0;
		slot->rgpd->addr_4msb = cldma_pack_4msb(next_dma,
							slot->data_dma);
		slot->rgpd->debug_id = 0;
		dma_wmb();
		slot->rgpd->gpd_flags = CLDMA_RGPD_INIT_FLAGS;
	}

	dma_wmb();
	return 0;
}

static void cldma_free_rings(struct rmx3171_cldma *cldma)
{
	u8 q;
	u16 i;

	for (q = 0; q < CLDMA_TXQ_NUM; q++) {
		struct cldma_tx_queue *txq = &cldma->txq[q];

		if (!txq->slots)
			continue;

		for (i = 0; i < CLDMA_TX_RING_SIZE; i++) {
			struct cldma_tx_slot *slot = &txq->slots[i];

			if (slot->data_dma) {
				dma_unmap_single(cldma->dev, slot->data_dma,
						 slot->data_len, DMA_TO_DEVICE);
				slot->data_dma = 0;
				slot->data_len = 0;
			}
			if (slot->skb) {
				dev_kfree_skb_any(slot->skb);
				slot->skb = NULL;
			}
			if (slot->tbd && cldma->tbd_pool) {
				dma_pool_free(cldma->tbd_pool, slot->tbd,
					      slot->tbd_dma);
				slot->tbd = NULL;
			}
			if (slot->tgpd && cldma->tgpd_pool) {
				dma_pool_free(cldma->tgpd_pool, slot->tgpd,
					      slot->tgpd_dma);
				slot->tgpd = NULL;
			}
		}

		kfree(txq->slots);
		txq->slots = NULL;
	}

	if (cldma->rxq.slots) {
		for (i = 0; i < CLDMA_RX_RING_SIZE; i++) {
			struct cldma_rx_slot *slot = &cldma->rxq.slots[i];

			if (slot->data_dma) {
				dma_unmap_single(cldma->dev, slot->data_dma,
						 CLDMA_RX_BUF_SIZE,
						 DMA_FROM_DEVICE);
				slot->data_dma = 0;
			}
			if (slot->skb) {
				dev_kfree_skb_any(slot->skb);
				slot->skb = NULL;
			}
			if (slot->rgpd && cldma->rgpd_pool) {
				dma_pool_free(cldma->rgpd_pool, slot->rgpd,
					      slot->rgpd_dma);
				slot->rgpd = NULL;
			}
		}

		kfree(cldma->rxq.slots);
		cldma->rxq.slots = NULL;
	}

	dma_pool_destroy(cldma->rgpd_pool);
	cldma->rgpd_pool = NULL;
	dma_pool_destroy(cldma->tbd_pool);
	cldma->tbd_pool = NULL;
	dma_pool_destroy(cldma->tgpd_pool);
	cldma->tgpd_pool = NULL;
}

static void cldma_mask_and_clear_irqs(struct rmx3171_cldma *cldma)
{
	/* Mask all L2/L3 TX and RX interrupts */
	writel(CLDMA_L2_TX_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L2TIMSR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3TIMSR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3TIMSR1);

	writel(CLDMA_L2_RX_UNMASK_ALL, cldma->ap_ao + CLDMA_AP_L2RIMSR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3RIMSR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3RIMSR1);

	/* Clear any pending W1C L2/L3 status bits and ack IP_BUSY */
	writel(CLDMA_L2_TX_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L2TISAR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3TISAR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3TISAR1);

	writel(CLDMA_L2_RX_UNMASK_ALL, cldma->ap_pdn + CLDMA_AP_L2RISAR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3RISAR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3RISAR1);

	cldma_ack_ip_busy(cldma);
}

static void cldma_program_hw_rings(struct rmx3171_cldma *cldma)
{
	u32 ul_4msb = 0;
	u32 so_cfg_orig, so_cfg, so_mtu_orig;
	dma_addr_t rx_dma;
	u8 q;

	/* Program TXQ 0..3 start addresses + AO shadows + 4MSB nibbles */
	for (q = 0; q < CLDMA_TXQ_NUM; q++) {
		dma_addr_t tx_dma = cldma->txq[q].slots[0].tgpd_dma;

		writel(lower_32_bits(tx_dma),
		       cldma->ap_pdn + CLDMA_AP_UL_START_ADDR(q));
		writel(lower_32_bits(tx_dma),
		       cldma->ap_ao + CLDMA_AP_UL_START_ADDR_BK(q));
		ul_4msb |= ((u32)upper_32_bits(tx_dma) & 0x0fU) << (4U * q);
	}
	writel(ul_4msb, cldma->ap_pdn + CLDMA_AP_UL_START_ADDR_4MSB);
	writel(ul_4msb, cldma->ap_ao + CLDMA_AP_UL_START_ADDR_BK_4MSB);

	/* Enable AP OUTCLDMA RX (SO_CFG BIT(0) per stock cldma_reset()) & MTU */
	so_cfg_orig = readl(cldma->ap_ao + CLDMA_AP_SO_CFG);
	so_cfg = so_cfg_orig | CLDMA_SO_CFG_OUT_EN;
	writel(so_cfg, cldma->ap_ao + CLDMA_AP_SO_CFG);

	so_mtu_orig = readl(cldma->ap_ao + CLDMA_AP_SO_MTU_SIZE);
	writel(CLDMA_RX_BUF_SIZE, cldma->ap_ao + CLDMA_AP_SO_MTU_SIZE);

	/* Program RXQ 0 start RGPD address + 4MSB nibble */
	rx_dma = cldma->rxq.slots[0].rgpd_dma;
	writel(lower_32_bits(rx_dma),
	       cldma->ap_ao + CLDMA_AP_SO_START_ADDR(0));
	writel((u32)upper_32_bits(rx_dma) & 0x0fU,
	       cldma->ap_ao + CLDMA_AP_SO_START_ADDR_4MSB);

	dev_info(cldma->dev,
		 "cldma: HW rings programmed (UL_4MSB=0x%08x RX0=%pad SO_CFG=0x%08x->0x%08x SO_MTU=0x%x->0x%x)\n",
		 ul_4msb, &rx_dma, so_cfg_orig,
		 readl(cldma->ap_ao + CLDMA_AP_SO_CFG), so_mtu_orig,
		 readl(cldma->ap_ao + CLDMA_AP_SO_MTU_SIZE));
}

static void cldma_stop_hw(struct rmx3171_cldma *cldma)
{
	u32 ul_status = 0;
	int ret;

	if (cldma->hw_started) {
		writel(CLDMA_BM_ALL_QUEUE,
		       cldma->ap_pdn + CLDMA_AP_UL_STOP_CMD);
		writel(CLDMA_BM_ALL_QUEUE,
		       cldma->ap_pdn + CLDMA_AP_SO_STOP_CMD);

		ret = readl_poll_timeout_atomic(cldma->ap_pdn +
						CLDMA_AP_UL_STATUS,
						ul_status,
						!(ul_status &
						  CLDMA_BM_ALL_QUEUE),
						50, CLDMA_STOP_POLL_US);
		if (ret)
			dev_warn(cldma->dev,
				 "cldma: UL_STATUS still active after stop (0x%08x)\n",
				 ul_status);

		cldma->hw_started = false;
		cldma->tx_started = false;
	}

	if (cldma->irq_requested || cldma->ap_pdn)
		cldma_mask_and_clear_irqs(cldma);
}

struct rmx3171_cldma *rmx3171_cldma_init(struct platform_device *pdev,
					 void __iomem *ap_ao,
					 void __iomem *ap_pdn)
{
	struct device *dev = &pdev->dev;
	struct rmx3171_cldma *cldma;
	int ret;

	cldma = kzalloc_obj(*cldma);
	if (!cldma)
		return ERR_PTR(-ENOMEM);

	cldma->pdev = pdev;
	cldma->dev = dev;
	cldma->ap_ao = ap_ao;
	cldma->ap_pdn = ap_pdn;
	spin_lock_init(&cldma->kick_lock);
	INIT_WORK(&cldma->tx_work, rmx3171_cldma_tx_work);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(CLDMA_DMA_MASK_BITS));
	if (ret) {
		dev_err(dev, "cldma: dma_set_mask_and_coherent(36) failed: %d\n",
			ret);
		kfree(cldma);
		return ERR_PTR(ret);
	}

	cldma->irq = platform_get_irq_byname(pdev, "cldma");
	if (cldma->irq < 0) {
		ret = cldma->irq;
		dev_err(dev, "cldma: missing DT irq 'cldma': %d\n", ret);
		kfree(cldma);
		return ERR_PTR(ret);
	}

	cldma->napi_dev = alloc_netdev_dummy(0);
	if (!cldma->napi_dev) {
		kfree(cldma);
		return ERR_PTR(-ENOMEM);
	}

	netif_napi_add(cldma->napi_dev, &cldma->rx_napi, rmx3171_cldma_rx_poll);
	cldma->napi_added = true;

	cldma->tgpd_pool = dma_pool_create("rmx3171_cldma_tgpd", dev,
					   sizeof(struct cldma_tgpd), 16, 0);
	cldma->tbd_pool = dma_pool_create("rmx3171_cldma_tbd", dev,
					  sizeof(struct cldma_tbd), 16, 0);
	cldma->rgpd_pool = dma_pool_create("rmx3171_cldma_rgpd", dev,
					   sizeof(struct cldma_rgpd), 16, 0);
	if (!cldma->tgpd_pool || !cldma->tbd_pool || !cldma->rgpd_pool) {
		ret = -ENOMEM;
		goto err_teardown;
	}

	ret = cldma_alloc_tx_rings(cldma);
	if (ret) {
		dev_err(dev, "cldma: TX ring allocation failed: %d\n", ret);
		goto err_teardown;
	}

	ret = cldma_alloc_rx_ring(cldma);
	if (ret) {
		dev_err(dev, "cldma: RX ring allocation failed: %d\n", ret);
		goto err_teardown;
	}

	/* Ensure clean IRQ mask state and program descriptor ring bases */
	cldma_mask_and_clear_irqs(cldma);
	cldma_program_hw_rings(cldma);

	ret = request_irq(cldma->irq, rmx3171_cldma_isr, 0,
			  "rmx3171-md1-cldma", cldma);
	if (ret) {
		dev_err(dev, "cldma: request_irq(%d) failed: %d\n",
			cldma->irq, ret);
		goto err_teardown;
	}
	cldma->irq_requested = true;

	napi_enable(&cldma->rx_napi);
	cldma->napi_enabled = true;

	/* Unmask TX/RX L2 and L3 interrupts and start RX engine */
	writel(CLDMA_L2_TX_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L2TIMCR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3TIMCR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3TIMCR1);
	writel(CLDMA_L2_RX_UNMASK_ALL, cldma->ap_ao + CLDMA_AP_L2RIMCR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3RIMCR0);
	writel(CLDMA_L3_MASK_ALL, cldma->ap_pdn + CLDMA_AP_L3RIMCR1);

	dma_wmb();
	writel(CLDMA_BM_ALL_QUEUE, cldma->ap_pdn + CLDMA_AP_SO_START_CMD);
	cldma->hw_started = true;

	/* Attach WWAN netdev ops to the same parent device as /dev/wwan0at0 */
	ret = wwan_register_ops(dev, &rmx3171_cldma_wwan_ops, cldma, 0);
	if (ret) {
		dev_err(dev, "cldma: wwan_register_ops failed: %d\n", ret);
		goto err_teardown;
	}
	cldma->wwan_registered = true;

	dev_info(dev,
		 "cldma: HIF=0 ready (irq=%d, txq=%ux%u, rxq=1x%u/%uB, default link=ccmni0)\n",
		 cldma->irq, CLDMA_TXQ_NUM, CLDMA_TX_RING_SIZE,
		 CLDMA_RX_RING_SIZE, CLDMA_RX_BUF_SIZE);
	return cldma;

err_teardown:
	rmx3171_cldma_teardown(cldma);
	return ERR_PTR(ret);
}

void rmx3171_cldma_md_fault(struct rmx3171_cldma *cldma)
{
	unsigned int i;

	if (!cldma)
		return;

	WRITE_ONCE(cldma->stopping, true);
	rcu_read_lock();
	for (i = 0; i < CLDMA_MAX_LINKS; i++) {
		struct rmx3171_cldma_link *link;

		link = rcu_dereference(cldma->links[i]);
		if (link && link->ndev) {
			netif_carrier_off(link->ndev);
			netif_tx_stop_all_queues(link->ndev);
		}
	}
	rcu_read_unlock();
}

void rmx3171_cldma_teardown(struct rmx3171_cldma *cldma)
{
	unsigned int i;

	if (!cldma)
		return;

	WRITE_ONCE(cldma->stopping, true);

	/* 1. Stop all active netdevs before tearing down WWAN ops */
	rcu_read_lock();
	for (i = 0; i < CLDMA_MAX_LINKS; i++) {
		struct rmx3171_cldma_link *link;

		link = rcu_dereference(cldma->links[i]);
		if (link && link->ndev) {
			netif_carrier_off(link->ndev);
			netif_tx_stop_all_queues(link->ndev);
		}
	}
	rcu_read_unlock();

	/* 2. Unregister WWAN ops (synchronously unregisters all child netdevs) */
	if (cldma->wwan_registered) {
		wwan_unregister_ops(cldma->dev);
		cldma->wwan_registered = false;
	}

	/* 3. Stop CLDMA TX/RX engines and mask/clear all L2/L3 IRQs */
	cldma_stop_hw(cldma);

	/* 4. Free CLDMA IRQ (waits for any running hardirq) */
	if (cldma->irq_requested) {
		free_irq(cldma->irq, cldma);
		cldma->irq_requested = false;
	}

	/* 5. Synchronize and disable NAPI and TX reclaim work */
	if (cldma->napi_enabled) {
		napi_disable(&cldma->rx_napi);
		cldma->napi_enabled = false;
	}
	cancel_work_sync(&cldma->tx_work);

	if (cldma->napi_added) {
		netif_napi_del(&cldma->rx_napi);
		cldma->napi_added = false;
	}
	if (cldma->napi_dev) {
		free_netdev(cldma->napi_dev);
		cldma->napi_dev = NULL;
	}

	dev_info(cldma->dev,
		 "cldma: teardown stats irq=%lld(tx=%lld err=%lld rx=%lld empty=%lld err=%lld) rx_pkts=%lld rx_bytes=%lld drops(len=%lld proto=%lld nolink=%lld alloc=%lld dma=%lld) txq0=%llu/%llu txq1=%llu/%llu txq2=%llu/%llu\n",
		 atomic64_read(&cldma->irq_total),
		 atomic64_read(&cldma->tx_irqs),
		 atomic64_read(&cldma->tx_err_irqs),
		 atomic64_read(&cldma->rx_irqs),
		 atomic64_read(&cldma->rx_empty_irqs),
		 atomic64_read(&cldma->rx_err_irqs),
		 atomic64_read(&cldma->rx_packets),
		 atomic64_read(&cldma->rx_bytes),
		 atomic64_read(&cldma->rx_len_err),
		 atomic64_read(&cldma->rx_proto_err),
		 atomic64_read(&cldma->rx_nolink_drop),
		 atomic64_read(&cldma->rx_alloc_err),
		 atomic64_read(&cldma->rx_dma_err),
		 cldma->txq[0].tx_packets, cldma->txq[0].tx_reclaimed,
		 cldma->txq[1].tx_packets, cldma->txq[1].tx_reclaimed,
		 cldma->txq[2].tx_packets, cldma->txq[2].tx_reclaimed);

	/* 6. Unmap all in-flight DMA buffers, free skbs, and destroy DMA pools */
	cldma_free_rings(cldma);
	kfree(cldma);
}

#endif /* IS_ENABLED(CONFIG_WWAN) */
