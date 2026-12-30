/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6768 Gen93 CLDMA (HIF=0) data plane and mainline WWAN raw-IP netdev glue
 * for Realme Narzo 30A (RMX3171).
 */

#ifndef __RMX3171_MD1_CLDMA_H__
#define __RMX3171_MD1_CLDMA_H__

#include <linux/err.h>
#include <linux/types.h>

struct platform_device;
struct rmx3171_cldma;

#if IS_ENABLED(CONFIG_WWAN)
struct rmx3171_cldma *rmx3171_cldma_init(struct platform_device *pdev,
					 void __iomem *ap_ao,
					 void __iomem *ap_pdn);
void rmx3171_cldma_md_fault(struct rmx3171_cldma *cldma);
void rmx3171_cldma_teardown(struct rmx3171_cldma *cldma);
#else
static inline struct rmx3171_cldma *
rmx3171_cldma_init(struct platform_device *pdev, void __iomem *ap_ao,
		   void __iomem *ap_pdn)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static inline void rmx3171_cldma_md_fault(struct rmx3171_cldma *cldma)
{
}

static inline void rmx3171_cldma_teardown(struct rmx3171_cldma *cldma)
{
}
#endif

#endif /* __RMX3171_MD1_CLDMA_H__ */
