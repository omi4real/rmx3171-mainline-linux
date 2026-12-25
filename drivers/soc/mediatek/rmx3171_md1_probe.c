// SPDX-License-Identifier: GPL-2.0-only
/*
 * Opt-in read-only MD1 hardware probe for Realme Narzo 30A (RMX3171 / MT6769Z).
 *
 * Strictly diagnostic and manual-load only (no MODULE_DEVICE_TABLE). All test
 * stages default to disabled so a bare modprobe/insmod performs no memory map,
 * SMC call, or power-domain transition.
 */

#define pr_fmt(fmt) "rmx3171_md1_probe: " fmt

#include <linux/arm-smccc.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/ctype.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/printk.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/string.h>

#define CCCI_TAG_MEM_EXPECTED_ADDR	0x9fff0000ULL
#define CCCI_TAG_MEM_EXPECTED_SIZE	0x10000ULL
#define CCCI_TAG_NAME_LEN_V2		64
#define CCCI_TAG_MAX_WALK		64

/* Read-only MTK_SIP_KERNEL_CCCI_CONTROL (0x505) sub-opcodes */
#define CCCI_SIP_SMC64_CTRL		ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x505)
#define CCCI_SIP_SMC32_CTRL		ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_32, \
							   ARM_SMCCC_OWNER_SIP, 0x505)
#define CCCI_MD_CLOCK_REQUEST		5UL
#define CCCI_MD_POWER_CONFIG		6UL
#define CCCI_MD_HW_REMAP_LOCKED		8UL
#define CCCI_MD_CHECK_FLAG		2UL
#define CCCI_MD_BOOT_STATUS		4UL
#define CCCI_MD_GET_SLEEP_MODE		4UL

/* Legacy Android 10 4.14 read-only SiP SMCs */
#define MTK_SIP_SMC64_CCCI_GET_INFO	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x206)
#define MTK_SIP_SMC32_CCCI_GET_INFO	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_32, \
							   ARM_SMCCC_OWNER_SIP, 0x206)
#define MTK_SIP_SMC64_AMMS_FREE_ADDR	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x250)
#define MTK_SIP_SMC64_AMMS_FREE_LEN	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x251)
#define MTK_SIP_SMC64_AMMS_GET_PEND	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x252)
#define MTK_SIP_SMC64_AMMS_MD_POS_ADDR	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x256)
#define MTK_SIP_SMC64_AMMS_MD_POS_LEN	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x257)
#define MTK_SIP_SMC64_AMMS_GET_SEQ_ID	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x258)
#define MTK_SIP_SMC64_EMIMPU_READ	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x261)

struct ccci_tag_v2 {
	char tag_name[CCCI_TAG_NAME_LEN_V2];
	u32 data_offset;
	u32 data_size;
	u32 next_tag_offset;
} __packed;

static_assert(sizeof(struct ccci_tag_v2) == 76);

static bool test_tags;
module_param(test_tags, bool, 0444);
MODULE_PARM_DESC(test_tags, "Stage 1: read-only dump of ccci-tag-mem@9fff0000");

static bool test_smc;
module_param(test_smc, bool, 0444);
MODULE_PARM_DESC(test_smc, "Stage 2: read-only Android 10 TF-A SMC ABI probe");

static bool test_pd;
module_param(test_pd, bool, 0444);
MODULE_PARM_DESC(test_pd, "Stage 3: attach mdcldma, toggle MD1 PD, read AO regs");

static bool pd_drv_registered;

static bool contains_ci(const char *haystack, const char *needle)
{
	size_t nlen = strlen(needle);
	const char *p;

	if (!nlen)
		return true;

	for (p = haystack; *p; p++) {
		size_t i;

		for (i = 0; i < nlen && p[i]; i++) {
			if (tolower((unsigned char)p[i]) !=
			    tolower((unsigned char)needle[i]))
				break;
		}
		if (i == nlen)
			return true;
	}
	return false;
}

static bool is_sensitive_tag(const char *name)
{
	static const char *const deny[] = {
		"imei", "meid", "mac", "sn", "serial",
		"key", "sec", "seed", "hash", "cert",
	};
	size_t i;

	for (i = 0; i < ARRAY_SIZE(deny); i++) {
		if (contains_ci(name, deny[i]))
			return true;
	}
	return false;
}

static void format_tag_value(const char *name, const u8 *payload, u32 data_size,
			     char *out, size_t out_sz)
{
	u32 v32, i;
	u64 v64;

	if (is_sensitive_tag(name)) {
		scnprintf(out, out_sz, "<redacted>");
		return;
	}

	if (data_size == 0) {
		scnprintf(out, out_sz, "<empty>");
		return;
	}

	if (data_size == 4) {
		memcpy(&v32, payload, 4);
		v32 = le32_to_cpu(v32);
		scnprintf(out, out_sz, "0x%08x (%u)", v32, v32);
		return;
	}

	if (data_size == 8) {
		memcpy(&v64, payload, 8);
		v64 = le64_to_cpu(v64);
		scnprintf(out, out_sz, "0x%016llx", (unsigned long long)v64);
		return;
	}

	if (data_size == 16) {
		u32 w[4];

		for (i = 0; i < 4; i++) {
			memcpy(&w[i], payload + i * 4, 4);
			w[i] = le32_to_cpu(w[i]);
		}
		scnprintf(out, out_sz, "0x%08x 0x%08x 0x%08x 0x%08x",
			  w[0], w[1], w[2], w[3]);
		return;
	}

	if (data_size >= 16 && !memcmp(payload, "CHECK_HEADER", 12)) {
		scnprintf(out, out_sz, "CHECK_HEADER (%u B)", data_size);
		return;
	}

	if (data_size <= 64) {
		bool all_print = true;
		u32 len = data_size;

		while (len > 0 && payload[len - 1] == '\0')
			len--;
		if (len > 0) {
			for (i = 0; i < len; i++) {
				if (!isprint(payload[i])) {
					all_print = false;
					break;
				}
			}
			if (all_print) {
				scnprintf(out, out_sz, "\"%.*s\"", (int)len,
					  (const char *)payload);
				return;
			}
		}
		scnprintf(out, out_sz, "<bin %u B> %*ph", data_size,
			  (int)min_t(u32, data_size, 16U), payload);
		return;
	}

	scnprintf(out, out_sz, "<bin %u B>", data_size);
}

static int run_stage1_tags(void)
{
	struct device_node *np = NULL, *mem_np = NULL;
	struct resource res;
	void *base = NULL;
	resource_size_t size;
	u32 off = 0, idx, count = 0;
	int ret;

	pr_info("=== Stage 1: ccci-tag-mem read-only audit ===\n");

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-mdcldma");
	if (!np) {
		pr_err("stage1: mediatek,mt6768-mdcldma node not found\n");
		return -ENODEV;
	}

	mem_np = of_parse_phandle(np, "memory-region", 0);
	of_node_put(np);
	if (!mem_np) {
		pr_err("stage1: memory-region[0] phandle missing\n");
		return -EINVAL;
	}

	ret = of_address_to_resource(mem_np, 0, &res);
	of_node_put(mem_np);
	if (ret) {
		pr_err("stage1: of_address_to_resource failed: %d\n", ret);
		return ret;
	}

	size = resource_size(&res);
	pr_info("stage1: region start=%pa size=0x%llx\n",
		&res.start, (unsigned long long)size);

	if (res.start != CCCI_TAG_MEM_EXPECTED_ADDR ||
	    size != CCCI_TAG_MEM_EXPECTED_SIZE) {
		pr_err("stage1: unexpected region bounds (expect 0x%llx size 0x%llx)\n",
		       CCCI_TAG_MEM_EXPECTED_ADDR, CCCI_TAG_MEM_EXPECTED_SIZE);
		return -EINVAL;
	}

	base = memremap(res.start, (size_t)size, MEMREMAP_WC);
	if (!base) {
		pr_err("stage1: memremap(MEMREMAP_WC) failed\n");
		return -ENOMEM;
	}

	print_hex_dump(KERN_INFO, "rmx3171_md1_probe: tag_hdr: ",
		       DUMP_PREFIX_OFFSET, 16, 4, base, 96, true);

	for (idx = 0; idx < CCCI_TAG_MAX_WALK; idx++) {
		struct ccci_tag_v2 tag;
		char name[CCCI_TAG_NAME_LEN_V2 + 1];
		char valbuf[96];

		if ((u64)off + sizeof(tag) > size) {
			pr_warn("stage1: tag[%u] offset 0x%x out of bounds\n",
				idx, off);
			break;
		}

		memcpy(&tag, (const u8 *)base + off, sizeof(tag));
		memcpy(name, tag.tag_name, CCCI_TAG_NAME_LEN_V2);
		name[CCCI_TAG_NAME_LEN_V2] = '\0';

		if (name[0] == '\0' || !isprint((unsigned char)name[0])) {
			pr_info("stage1: end/invalid name at off=0x%x (byte=0x%02x)\n",
				off, (unsigned char)name[0]);
			break;
		}

		if (tag.data_offset > size ||
		    tag.data_size > (u32)(size - tag.data_offset)) {
			pr_warn("stage1: tag[%u] name=%s invalid payload off=0x%x sz=%u\n",
				idx, name, tag.data_offset, tag.data_size);
			break;
		}

		format_tag_value(name, (const u8 *)base + tag.data_offset,
				 tag.data_size, valbuf, sizeof(valbuf));
		pr_info("tag[%02u] off=0x%04x name=%-32s data_off=0x%04x data_sz=%-5u next=0x%04x val=%s\n",
			idx, off, name, tag.data_offset, tag.data_size,
			tag.next_tag_offset, valbuf);
		count++;

		if (tag.next_tag_offset == 0)
			break;
		if (tag.next_tag_offset <= off) {
			pr_warn("stage1: non-advancing next_tag_offset=0x%x at off=0x%x\n",
				tag.next_tag_offset, off);
			break;
		}
		if ((u64)tag.next_tag_offset + sizeof(tag) > size) {
			pr_warn("stage1: next_tag_offset=0x%x exceeds region size\n",
				tag.next_tag_offset);
			break;
		}
		off = tag.next_tag_offset;
	}

	pr_info("stage1: enumerated %u valid LK tag(s)\n", count);
	memunmap(base);
	return 0;
}

static void probe_smc_ro(const char *label, unsigned long fid,
			 unsigned long a1, unsigned long a2, unsigned long a3)
{
	struct arm_smccc_res res = {};

	arm_smccc_smc(fid, a1, a2, a3, 0, 0, 0, 0, &res);
	pr_info("smc %-34s fid=0x%08lx args=(0x%lx,0x%lx,0x%lx) -> a0=0x%016lx (%ld) a1=0x%016lx a2=0x%016lx a3=0x%016lx\n",
		label, fid, a1, a2, a3,
		res.a0, (long)res.a0, res.a1, res.a2, res.a3);
}

static void run_stage2_smc(void)
{
	pr_info("=== Stage 2: read-only TF-A SiP SMC ABI probe ===\n");

	/* MTK_SIP_KERNEL_CCCI_CONTROL (0x505) read-only queries */
	probe_smc_ro("ccci64_md_boot_status", CCCI_SIP_SMC64_CTRL,
		     CCCI_MD_POWER_CONFIG, CCCI_MD_BOOT_STATUS, 0);
	probe_smc_ro("ccci32_md_boot_status", CCCI_SIP_SMC32_CTRL,
		     CCCI_MD_POWER_CONFIG, CCCI_MD_BOOT_STATUS, 0);
	probe_smc_ro("ccci64_md_check_flag", CCCI_SIP_SMC64_CTRL,
		     CCCI_MD_POWER_CONFIG, CCCI_MD_CHECK_FLAG, 0);
	probe_smc_ro("ccci32_md_check_flag", CCCI_SIP_SMC32_CTRL,
		     CCCI_MD_POWER_CONFIG, CCCI_MD_CHECK_FLAG, 0);
	probe_smc_ro("ccci64_md_get_sleep_mode", CCCI_SIP_SMC64_CTRL,
		     CCCI_MD_CLOCK_REQUEST, CCCI_MD_GET_SLEEP_MODE, 0);
	probe_smc_ro("ccci32_md_get_sleep_mode", CCCI_SIP_SMC32_CTRL,
		     CCCI_MD_CLOCK_REQUEST, CCCI_MD_GET_SLEEP_MODE, 0);
	probe_smc_ro("ccci64_md_hw_remap_locked", CCCI_SIP_SMC64_CTRL,
		     CCCI_MD_HW_REMAP_LOCKED, 0, 0);
	probe_smc_ro("ccci32_md_hw_remap_locked", CCCI_SIP_SMC32_CTRL,
		     CCCI_MD_HW_REMAP_LOCKED, 0, 0);

	/* Legacy Android 10 4.14 read-only SiP SMCs */
	probe_smc_ro("ccci64_get_info(0)", MTK_SIP_SMC64_CCCI_GET_INFO, 0, 0, 0);
	probe_smc_ro("ccci64_get_info(1)", MTK_SIP_SMC64_CCCI_GET_INFO, 1, 0, 0);
	probe_smc_ro("ccci32_get_info(0)", MTK_SIP_SMC32_CCCI_GET_INFO, 0, 0, 0);
	probe_smc_ro("ccci32_get_info(1)", MTK_SIP_SMC32_CCCI_GET_INFO, 1, 0, 0);
	probe_smc_ro("amms64_get_free_addr", MTK_SIP_SMC64_AMMS_FREE_ADDR, 0, 0, 0);
	probe_smc_ro("amms64_get_free_length", MTK_SIP_SMC64_AMMS_FREE_LEN, 0, 0, 0);
	probe_smc_ro("amms64_get_pending", MTK_SIP_SMC64_AMMS_GET_PEND, 0, 0, 0);
	probe_smc_ro("amms64_get_md_pos_addr", MTK_SIP_SMC64_AMMS_MD_POS_ADDR, 0, 0, 0);
	probe_smc_ro("amms64_get_md_pos_len", MTK_SIP_SMC64_AMMS_MD_POS_LEN, 0, 0, 0);
	probe_smc_ro("amms64_get_seq_id", MTK_SIP_SMC64_AMMS_GET_SEQ_ID, 0, 0, 0);
	probe_smc_ro("emimpu64_read_r0", MTK_SIP_SMC64_EMIMPU_READ, 0, 0, 0);

	pr_info("stage2: completed read-only SMC probes\n");
}

static int rmx3171_md1_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *cldma_ao, *ap_ccif0;
	struct clk *clk_cldma, *clk_ccif_ap, *clk_ccif_md;
	int ret;

	dev_info(dev, "=== Stage 3: MD1 power-domain & AO clock probe ===\n");

	cldma_ao = devm_platform_ioremap_resource_byname(pdev, "cldma-ao");
	if (IS_ERR(cldma_ao))
		return PTR_ERR(cldma_ao);

	ap_ccif0 = devm_platform_ioremap_resource_byname(pdev, "ap-ccif0");
	if (IS_ERR(ap_ccif0))
		return PTR_ERR(ap_ccif0);

	clk_cldma = devm_clk_get(dev, "cldma-bclk");
	if (IS_ERR(clk_cldma))
		return PTR_ERR(clk_cldma);

	clk_ccif_ap = devm_clk_get(dev, "ccif-ap");
	if (IS_ERR(clk_ccif_ap))
		return PTR_ERR(clk_ccif_ap);

	clk_ccif_md = devm_clk_get(dev, "ccif-md");
	if (IS_ERR(clk_ccif_md))
		return PTR_ERR(clk_ccif_md);

	dev_info(dev, "stage3: pm_domain=%s\n",
		 dev->pm_domain ? "attached" : "NONE");

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	dev_info(dev, "stage3: pm_runtime_resume_and_get ret=%d active=%d\n",
		 ret, pm_runtime_active(dev));
	if (ret) {
		pm_runtime_disable(dev);
		return ret;
	}

	ret = clk_prepare_enable(clk_cldma);
	if (ret) {
		dev_err(dev, "stage3: enable cldma-bclk failed: %d\n", ret);
		goto err_pm_put;
	}
	ret = clk_prepare_enable(clk_ccif_ap);
	if (ret) {
		dev_err(dev, "stage3: enable ccif-ap failed: %d\n", ret);
		goto err_clk_cldma;
	}
	ret = clk_prepare_enable(clk_ccif_md);
	if (ret) {
		dev_err(dev, "stage3: enable ccif-md failed: %d\n", ret);
		goto err_clk_ccif_ap;
	}

	dev_info(dev, "stage3: rates cldma-bclk=%lu ccif-ap=%lu ccif-md=%lu\n",
		 clk_get_rate(clk_cldma), clk_get_rate(clk_ccif_ap),
		 clk_get_rate(clk_ccif_md));

	dev_info(dev, "stage3: ro regs cldma_ao[0x00]=0x%08x [0x84]=0x%08x ap_ccif0[0x00]=0x%08x [0x04]=0x%08x [0x10]=0x%08x\n",
		 readl(cldma_ao + 0x0000), readl(cldma_ao + 0x0084),
		 readl(ap_ccif0 + 0x0000), readl(ap_ccif0 + 0x0004),
		 readl(ap_ccif0 + 0x0010));

	clk_disable_unprepare(clk_ccif_md);
	clk_disable_unprepare(clk_ccif_ap);
	clk_disable_unprepare(clk_cldma);

	ret = pm_runtime_put_sync(dev);
	dev_info(dev, "stage3: pm_runtime_put_sync ret=%d suspended=%d\n",
		 ret, pm_runtime_status_suspended(dev));
	return 0;

err_clk_ccif_ap:
	clk_disable_unprepare(clk_ccif_ap);
err_clk_cldma:
	clk_disable_unprepare(clk_cldma);
err_pm_put:
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);
	return ret;
}

static void rmx3171_md1_pd_remove(struct platform_device *pdev)
{
	pm_runtime_disable(&pdev->dev);
	dev_info(&pdev->dev, "stage3: unbound cleanly\n");
}

static const struct of_device_id rmx3171_md1_pd_of_match[] = {
	{ .compatible = "mediatek,mt6768-mdcldma" },
	{ }
};

/* Intentionally omit MODULE_DEVICE_TABLE(of, ...) to prevent boot auto-load */
static struct platform_driver rmx3171_md1_pd_driver = {
	.probe = rmx3171_md1_pd_probe,
	.remove = rmx3171_md1_pd_remove,
	.driver = {
		.name = "rmx3171-md1-probe",
		.of_match_table = rmx3171_md1_pd_of_match,
	},
};

static int __init rmx3171_md1_probe_init(void)
{
	int ret;

	pr_info("loaded (test_tags=%d test_smc=%d test_pd=%d)\n",
		test_tags, test_smc, test_pd);

	if (!test_tags && !test_smc && !test_pd) {
		pr_info("idle load (all test_* params 0); nothing executed\n");
		return 0;
	}

	if (test_tags) {
		ret = run_stage1_tags();
		if (ret)
			pr_warn("stage1 finished with ret=%d\n", ret);
	}

	if (test_smc)
		run_stage2_smc();

	if (test_pd) {
		ret = platform_driver_register(&rmx3171_md1_pd_driver);
		if (ret) {
			pr_err("stage3: platform_driver_register failed: %d\n", ret);
			return ret;
		}
		pd_drv_registered = true;
	}

	return 0;
}

static void __exit rmx3171_md1_probe_exit(void)
{
	if (pd_drv_registered) {
		platform_driver_unregister(&rmx3171_md1_pd_driver);
		pd_drv_registered = false;
	}
	pr_info("unloaded\n");
}

module_init(rmx3171_md1_probe_init);
module_exit(rmx3171_md1_probe_exit);

MODULE_DESCRIPTION("RMX3171 MT6768 MD1 opt-in read-only hardware probe");
MODULE_LICENSE("GPL");
