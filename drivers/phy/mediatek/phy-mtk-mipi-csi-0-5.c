// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MIPI CSI v0.5 driver
 *
 * Copyright (c) 2023, MediaTek Inc.
 * Copyright (c) 2023, BayLibre Inc.
 */

#include <dt-bindings/phy/phy.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-csi-0-5-rx-reg.h"

#define CSIXB_OFFSET		0x1000

struct mtk_mipi_csi_conf {
	bool set_csi_en;
};

static bool eq_os_cal;
module_param(eq_os_cal, bool, 0644);
MODULE_PARM_DESC(eq_os_cal, "run analog EQ offset calibration on power on (default: false)");
static bool byteck_inv = true;
module_param(byteck_inv, bool, 0644);
MODULE_PARM_DESC(byteck_inv, "invert MIPI RX byte clock in ANAA8 (default: true)");
static int hsrt_code = -1;
module_param(hsrt_code, int, 0644);
MODULE_PARM_DESC(hsrt_code, "program HSRT termination code 0..31 on all lanes (-1 = hw/efuse default)");

struct mtk_mipi_cdphy_port {
	struct device *dev;
	void __iomem *base;
	struct phy *phy;
	struct clk_bulk_data *clks;
	int num_clks;
	u32 type;
	u32 mode;
	u32 num_lanes;
	const struct mtk_mipi_csi_conf *conf;
	struct mutex lock;
	struct dentry *dbg;
	bool powered;
	bool eq_os_cal_done;
};

enum PHY_TYPE {
	DPHY = 0,
	CPHY,
	CDPHY,
};

static void mtk_phy_csi_cdphy_ana_eq_tune(void __iomem *base)
{
	mtk_phy_update_field(base + MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_IS, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_BW, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_IS, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_BW, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_IS, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_BW, 1);

	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_IS, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI0A_L0_T0AB_EQ_BW, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_IS, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI0A_L1_T1AB_EQ_BW, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_IS, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA20_CSI0A, RG_CSI0A_L2_T1BC_EQ_BW, 1);
}

static void mtk_phy_csi_dphy_ana_eq_tune(void __iomem *base)
{
	mtk_phy_update_field(base + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_IS, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_BW, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_IS, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_BW, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_IS, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_BW, 1);

	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_IS, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L0_EQ_BW, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_IS, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA18_CSIXA, RG_CSI1A_L1_EQ_BW, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_IS, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA1C_CSIXA, RG_CSI1A_L2_EQ_BW, 1);
}

static void mtk_phy_csi_ana_eq_os_cal(struct mtk_mipi_cdphy_port *port)
{
	void __iomem *base = port->base;
	unsigned int i;
	u32 mask, val;
	int ret;

	for (i = 0; i < 2; i++) {
		void __iomem *b = base + i * CSIXB_OFFSET;

		if (port->type == CDPHY) {
			mtk_phy_set_bits(b + MIPI_RX_ANA18_CSIXA,
					 RG_CSI0A_L0_T0AB_EQ_OS_CAL_EN);
			mtk_phy_set_bits(b + MIPI_RX_ANA1C_CSIXA,
					 RG_CSI0A_L1_T1AB_EQ_OS_CAL_EN);
			mtk_phy_set_bits(b + MIPI_RX_ANA20_CSI0A,
					 RG_CSI0A_L2_T1BC_EQ_OS_CAL_EN);
		} else {
			mtk_phy_set_bits(b + MIPI_RX_ANA18_CSIXA,
					 RG_CSI1A_L0_EQ_OS_CAL_EN |
					 RG_CSI1A_L1_EQ_OS_CAL_EN);
			mtk_phy_set_bits(b + MIPI_RX_ANA1C_CSIXA,
					 RG_CSI1A_L2_EQ_OS_CAL_EN);
		}
	}

	mask = port->type == CDPHY ? CSI0_OS_CAL_CPLT_MASK :
				     CSI1_OS_CAL_CPLT_MASK;
	usleep_range(1, 5);

	for (i = 0; i < 2; i++) {
		void __iomem *b = base + i * CSIXB_OFFSET;

		ret = readl_poll_timeout(b + MIPI_RX_ANA48_CSIXA, val,
					 (val & mask) == mask, 30, 3000);
		if (ret)
			dev_warn(port->dev,
				 "csi_%c EQ offset cal timeout: ana48=0x%08x (mask=0x%x)\n",
				 i ? 'b' : 'a', val, mask);
	}
}

static void mtk_phy_csi_ana_eq_os_cal_clear(struct mtk_mipi_cdphy_port *port)
{
	void __iomem *base = port->base;
	unsigned int i;

	for (i = 0; i < 2; i++) {
		void __iomem *b = base + i * CSIXB_OFFSET;

		if (port->type == CDPHY) {
			mtk_phy_clear_bits(b + MIPI_RX_ANA18_CSIXA,
					   RG_CSI0A_L0_T0AB_EQ_OS_CAL_EN);
			mtk_phy_clear_bits(b + MIPI_RX_ANA1C_CSIXA,
					   RG_CSI0A_L1_T1AB_EQ_OS_CAL_EN);
			mtk_phy_clear_bits(b + MIPI_RX_ANA20_CSI0A,
					   RG_CSI0A_L2_T1BC_EQ_OS_CAL_EN);
		} else {
			mtk_phy_clear_bits(b + MIPI_RX_ANA18_CSIXA,
					   RG_CSI1A_L0_EQ_OS_CAL_EN |
					   RG_CSI1A_L1_EQ_OS_CAL_EN);
			mtk_phy_clear_bits(b + MIPI_RX_ANA1C_CSIXA,
					   RG_CSI1A_L2_EQ_OS_CAL_EN);
		}
	}
}

static int mtk_mipi_phy_power_on(struct phy *phy)
{
	struct mtk_mipi_cdphy_port *port = phy_get_drvdata(phy);
	void __iomem *base = port->base;
	u32 ana00_a, ana00_b;
	int ret;

	mutex_lock(&port->lock);

	ret = clk_bulk_prepare_enable(port->num_clks, port->clks);
	if (ret) {
		mutex_unlock(&port->lock);
		return ret;
	}

	if (port->conf && port->conf->set_csi_en) {
		mtk_phy_set_bits(base + MIPI_RX_WRAPPER80_CSIXA, CSR_CSI_EN);
		mtk_phy_set_bits(base + CSIXB_OFFSET + MIPI_RX_WRAPPER80_CSIXA,
				 CSR_CSI_EN);
	}

	/*
	 * The driver currently supports DPHY and CD-PHY phys,
	 * but the only mode supported is DPHY,
	 * so CD-PHY capable phys must be configured in DPHY mode
	 */
	if (port->type == CDPHY) {
		mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSI0A_CPHY_EN, 0);
		mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA,
				     RG_CSI0A_CPHY_EN, 0);
	}

	/*
	 * Lane configuration:
	 *
	 * Only 4 data + 1 clock is supported for now with the following mapping:
	 *
	 * CSIXA_LNR0 --> D2
	 * CSIXA_LNR1 --> D0
	 * CSIXA_LNR2 --> C
	 * CSIXB_LNR0 --> D1
	 * CSIXB_LNR1 --> D3
	 */
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L0_CKMODE_EN, 0);
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L0_CKSEL, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L1_CKMODE_EN, 0);
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L1_CKSEL, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L2_CKMODE_EN, 1);
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L2_CKSEL, 1);

	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA,
			     RG_CSIXA_DPHY_L0_CKMODE_EN, 0);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L0_CKSEL, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA,
			     RG_CSIXA_DPHY_L1_CKMODE_EN, 0);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L1_CKSEL, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA,
			     RG_CSIXA_DPHY_L2_CKMODE_EN, 0);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_DPHY_L2_CKSEL, 1);

	/* Byte clock invert */
	mtk_phy_update_field(base + MIPI_RX_ANAA8_CSIXA,
			     RG_CSIXA_CDPHY_L0_T0_BYTECK_INVERT, byteck_inv ? 1 : 0);
	mtk_phy_update_field(base + MIPI_RX_ANAA8_CSIXA,
			     RG_CSIXA_DPHY_L1_BYTECK_INVERT, byteck_inv ? 1 : 0);
	mtk_phy_update_field(base + MIPI_RX_ANAA8_CSIXA,
			     RG_CSIXA_CDPHY_L2_T1_BYTECK_INVERT, byteck_inv ? 1 : 0);

	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANAA8_CSIXA,
			     RG_CSIXA_CDPHY_L0_T0_BYTECK_INVERT, byteck_inv ? 1 : 0);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANAA8_CSIXA,
			     RG_CSIXA_DPHY_L1_BYTECK_INVERT, byteck_inv ? 1 : 0);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANAA8_CSIXA,
			     RG_CSIXA_CDPHY_L2_T1_BYTECK_INVERT, byteck_inv ? 1 : 0);

	/* Start ANA EQ tuning */
	if (port->type == CDPHY)
		mtk_phy_csi_cdphy_ana_eq_tune(base);
	else
		mtk_phy_csi_dphy_ana_eq_tune(base);

	/* End ANA EQ tuning */
	if (port->type == CDPHY)
		mtk_phy_set_bits(base + MIPI_RX_ANA40_CSIXA, 0x90);

	mtk_phy_update_field(base + MIPI_RX_ANA24_CSIXA, RG_CSIXA_RESERVE, 0x40);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA24_CSIXA, RG_CSIXA_RESERVE, 0x40);
	mtk_phy_update_field(base + MIPI_RX_WRAPPER80_CSIXA, CSR_CSI_RST_MODE, 0);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_WRAPPER80_CSIXA, CSR_CSI_RST_MODE, 0);

	if (hsrt_code >= 0) {
		u32 c = clamp_t(u32, hsrt_code, 0, 0x1f);
		u32 ana08 = c | (c << 8) | (c << 16) | (c << 24);
		u32 ana0c = c | (c << 8);

		writel(ana08, base + MIPI_RX_ANA08_CSIXA);
		writel(ana0c, base + MIPI_RX_ANA0C_CSIXA);
		writel(ana08, base + CSIXB_OFFSET + MIPI_RX_ANA08_CSIXA);
		writel(ana0c, base + CSIXB_OFFSET + MIPI_RX_ANA0C_CSIXA);
	}

	/* ANA power on */
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_CORE_EN, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_CORE_EN, 1);
	usleep_range(20, 40);
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_LPF_EN, 1);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_LPF_EN, 1);
	usleep_range(1, 5);

	ana00_a = readl(base + MIPI_RX_ANA00_CSIXA);
	ana00_b = readl(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA);
	if ((ana00_a & (RG_CSIXA_BG_CORE_EN | RG_CSIXA_BG_LPF_EN)) !=
	    (RG_CSIXA_BG_CORE_EN | RG_CSIXA_BG_LPF_EN) ||
	    (ana00_b & (RG_CSIXA_BG_CORE_EN | RG_CSIXA_BG_LPF_EN)) !=
	    (RG_CSIXA_BG_CORE_EN | RG_CSIXA_BG_LPF_EN))
		dev_warn(port->dev,
			 "bandgap enable readback mismatch: ana00_a=0x%08x ana00_b=0x%08x\n",
			 ana00_a, ana00_b);

	if (eq_os_cal) {
		mtk_phy_csi_ana_eq_os_cal(port);
		port->eq_os_cal_done = true;
	} else {
		port->eq_os_cal_done = false;
	}

	for (unsigned int i = 0; i < 2; i++) {
		void __iomem *b = base + i * CSIXB_OFFSET;

		dev_info(port->dev,
			 "csi_%c: 00=%08x 04=%08x 08=%08x 0c=%08x 10=%08x 18=%08x 1c=%08x 24=%08x 48=%08x w80=%08x a4=%08x a8=%08x\n",
			 i ? 'b' : 'a',
			 readl(b + MIPI_RX_ANA00_CSIXA),
			 readl(b + MIPI_RX_ANA04_CSIXA),
			 readl(b + MIPI_RX_ANA08_CSIXA),
			 readl(b + MIPI_RX_ANA0C_CSIXA),
			 readl(b + MIPI_RX_ANA10_CSIXA),
			 readl(b + MIPI_RX_ANA18_CSIXA),
			 readl(b + MIPI_RX_ANA1C_CSIXA),
			 readl(b + MIPI_RX_ANA24_CSIXA),
			 readl(b + MIPI_RX_ANA48_CSIXA),
			 readl(b + MIPI_RX_WRAPPER80_CSIXA),
			 readl(b + MIPI_RX_ANAA4_CSIXA),
			 readl(b + MIPI_RX_ANAA8_CSIXA));
	}

	port->powered = true;
	mutex_unlock(&port->lock);

	return 0;
}

static int mtk_mipi_phy_power_off(struct phy *phy)
{
	struct mtk_mipi_cdphy_port *port = phy_get_drvdata(phy);
	void __iomem *base = port->base;

	mutex_lock(&port->lock);

	if (port->eq_os_cal_done) {
		mtk_phy_csi_ana_eq_os_cal_clear(port);
		port->eq_os_cal_done = false;
	}

	/* Disable MIPI BG. */
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_CORE_EN, 0);
	mtk_phy_update_field(base + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_LPF_EN, 0);

	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_CORE_EN, 0);
	mtk_phy_update_field(base + CSIXB_OFFSET + MIPI_RX_ANA00_CSIXA, RG_CSIXA_BG_LPF_EN, 0);

	if (port->conf && port->conf->set_csi_en) {
		mtk_phy_clear_bits(base + MIPI_RX_WRAPPER80_CSIXA, CSR_CSI_EN);
		mtk_phy_clear_bits(base + CSIXB_OFFSET + MIPI_RX_WRAPPER80_CSIXA,
				   CSR_CSI_EN);
	}

	clk_bulk_disable_unprepare(port->num_clks, port->clks);
	port->powered = false;
	mutex_unlock(&port->lock);

	return 0;
}

static struct phy *mtk_mipi_cdphy_xlate(struct device *dev,
					const struct of_phandle_args *args)
{
	struct mtk_mipi_cdphy_port *priv = dev_get_drvdata(dev);

	/*
	 * If PHY is CD-PHY then we need to get the operating mode
	 * For now only D-PHY mode is supported
	 */
	if (priv->type == CDPHY) {
		if (args->args_count != 1) {
			dev_err(dev, "invalid number of arguments\n");
			return ERR_PTR(-EINVAL);
		}
		switch (args->args[0]) {
		case PHY_TYPE_DPHY:
			priv->mode = DPHY;
			if (priv->num_lanes != 4) {
				dev_err(dev, "Only 4D1C mode is supported for now!\n");
				return ERR_PTR(-EINVAL);
			}
			break;
		default:
			dev_err(dev, "Unsupported PHY type: %i\n", args->args[0]);
			return ERR_PTR(-EINVAL);
		}
	} else {
		if (args->args_count) {
			dev_err(dev, "invalid number of arguments\n");
			return ERR_PTR(-EINVAL);
		}
		priv->mode = DPHY;
	}

	return priv->phy;
}

static const struct phy_ops mtk_cdphy_ops = {
	.power_on	= mtk_mipi_phy_power_on,
	.power_off	= mtk_mipi_phy_power_off,
	.owner		= THIS_MODULE,
};

static int mtk_mipi_phy_regs_show(struct seq_file *m, void *unused)
{
	struct mtk_mipi_cdphy_port *port = m->private;
	void __iomem *base = port->base;
	unsigned int i;

	mutex_lock(&port->lock);
	if (!port->powered) {
		seq_puts(m, "not powered (only readable while streaming)\n");
		mutex_unlock(&port->lock);
		return 0;
	}

	for (i = 0; i < 2; i++) {
		void __iomem *b = base + i * CSIXB_OFFSET;

		seq_printf(m, "csi_%c:\n", i ? 'b' : 'a');
		seq_printf(m, "  ANA00     = 0x%08x\n", readl(b + MIPI_RX_ANA00_CSIXA));
		seq_printf(m, "  ANA04     = 0x%08x\n", readl(b + MIPI_RX_ANA04_CSIXA));
		seq_printf(m, "  ANA08     = 0x%08x\n", readl(b + MIPI_RX_ANA08_CSIXA));
		seq_printf(m, "  ANA0C     = 0x%08x\n", readl(b + MIPI_RX_ANA0C_CSIXA));
		seq_printf(m, "  ANA10     = 0x%08x\n", readl(b + MIPI_RX_ANA10_CSIXA));
		seq_printf(m, "  ANA18     = 0x%08x\n", readl(b + MIPI_RX_ANA18_CSIXA));
		seq_printf(m, "  ANA1C     = 0x%08x\n", readl(b + MIPI_RX_ANA1C_CSIXA));
		if (port->type == CDPHY)
			seq_printf(m, "  ANA20     = 0x%08x\n",
				   readl(b + MIPI_RX_ANA20_CSI0A));
		seq_printf(m, "  ANA24     = 0x%08x\n", readl(b + MIPI_RX_ANA24_CSIXA));
		if (port->type == CDPHY)
			seq_printf(m, "  ANA40     = 0x%08x\n",
				   readl(b + MIPI_RX_ANA40_CSIXA));
		seq_printf(m, "  ANA48     = 0x%08x\n", readl(b + MIPI_RX_ANA48_CSIXA));
		seq_printf(m, "  WRAPPER80 = 0x%08x\n", readl(b + MIPI_RX_WRAPPER80_CSIXA));
		seq_printf(m, "  ANAA4     = 0x%08x\n", readl(b + MIPI_RX_ANAA4_CSIXA));
		seq_printf(m, "  ANAA8     = 0x%08x\n", readl(b + MIPI_RX_ANAA8_CSIXA));
	}

	mutex_unlock(&port->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_mipi_phy_regs);

static int mtk_mipi_cdphy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *phy_provider;
	struct mtk_mipi_cdphy_port *port;
	struct phy *phy;
	int ret;
	u32 phy_type;

	port = devm_kzalloc_obj(dev, *port);
	if (!port)
		return -ENOMEM;

	dev_set_drvdata(dev, port);

	port->dev = dev;
	port->conf = device_get_match_data(dev);
	mutex_init(&port->lock);

	port->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(port->base))
		return PTR_ERR(port->base);

	port->num_clks = devm_clk_bulk_get_all(dev, &port->clks);
	if (port->num_clks < 0)
		return port->num_clks;

	ret = of_property_read_u32(dev->of_node, "num-lanes", &port->num_lanes);
	if (ret) {
		dev_err(dev, "Failed to read num-lanes property: %i\n", ret);
		return ret;
	}

	/*
	 * phy-type is optional, if not present, PHY is considered to be CD-PHY
	 */
	if (device_property_present(dev, "phy-type")) {
		ret = of_property_read_u32(dev->of_node, "phy-type", &phy_type);
		if (ret) {
			dev_err(dev, "Failed to read phy-type property: %i\n", ret);
			return ret;
		}
		switch (phy_type) {
		case PHY_TYPE_DPHY:
			port->type = DPHY;
			break;
		default:
			dev_err(dev, "Unsupported PHY type: %i\n", phy_type);
			return -EINVAL;
		}
	} else {
		port->type = CDPHY;
	}

	phy = devm_phy_create(dev, NULL, &mtk_cdphy_ops);
	if (IS_ERR(phy)) {
		dev_err(dev, "Failed to create PHY: %ld\n", PTR_ERR(phy));
		return PTR_ERR(phy);
	}

	port->phy = phy;
	phy_set_drvdata(phy, port);

	phy_provider = devm_of_phy_provider_register(dev, mtk_mipi_cdphy_xlate);
	if (IS_ERR(phy_provider)) {
		dev_err(dev, "Failed to register PHY provider: %ld\n",
			PTR_ERR(phy_provider));
		return PTR_ERR(phy_provider);
	}

	port->dbg = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("regs", 0400, port->dbg, port,
			    &mtk_mipi_phy_regs_fops);

	return 0;
}

static void mtk_mipi_cdphy_remove(struct platform_device *pdev)
{
	struct mtk_mipi_cdphy_port *port = dev_get_drvdata(&pdev->dev);

	debugfs_remove_recursive(port->dbg);
}

static const struct mtk_mipi_csi_conf mt8365_csi_conf = {
	.set_csi_en = false,
};

static const struct mtk_mipi_csi_conf mt6768_csi_conf = {
	.set_csi_en = true,
};

static const struct of_device_id mtk_mipi_cdphy_of_match[] = {
	{ .compatible = "mediatek,mt8365-csi-rx", .data = &mt8365_csi_conf },
	{ .compatible = "mediatek,mt6768-csi-rx", .data = &mt6768_csi_conf },
	{ /* sentinel */},
};
MODULE_DEVICE_TABLE(of, mtk_mipi_cdphy_of_match);

static struct platform_driver mipi_cdphy_pdrv = {
	.probe = mtk_mipi_cdphy_probe,
	.remove = mtk_mipi_cdphy_remove,
	.driver	= {
		.name	= "mtk-mipi-csi-0-5",
		.of_match_table = mtk_mipi_cdphy_of_match,
	},
};
module_platform_driver(mipi_cdphy_pdrv);

MODULE_DESCRIPTION("MediaTek MIPI CSI CD-PHY v0.5 Driver");
MODULE_AUTHOR("Louis Kuo <louis.kuo@mediatek.com>");
MODULE_LICENSE("GPL");
