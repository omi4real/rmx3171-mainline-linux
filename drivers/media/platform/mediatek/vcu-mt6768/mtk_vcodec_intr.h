/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_INTR_H_
#define _MTK_VCODEC_INTR_H_

#include <linux/interrupt.h>
#include <linux/platform_device.h>

#define MTK_INST_IRQ_RECEIVED			0x1

#define MTK_VDEC_HW_ACTIVE			0x10
#define MTK_VDEC_IRQ_CFG			0x11
#define MTK_VDEC_IRQ_CLR			0x10
#define MTK_VDEC_IRQ_CFG_REG			0xA4
#define MTK_VDEC_IRQ_STATUS_DEC_SUCCESS		0x10000

struct mtk_vcodec_ctx;
struct mtk_vcodec_dev;

int mtk_vcodec_wait_for_done_ctx(struct mtk_vcodec_ctx *ctx, int core_id,
				 int command, unsigned int timeout_ms);
irqreturn_t mtk_vcodec_dec_irq_handler(int irq, void *priv);
int mtk_vcodec_dec_irq_setup(struct platform_device *pdev,
			     struct mtk_vcodec_dev *dev);
void mtk_vdec_mmio_snapshot(struct mtk_vcodec_dev *dev, const char *tag);

#endif /* _MTK_VCODEC_INTR_H_ */
