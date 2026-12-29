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
#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/printk.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/string.h>

#define CCCI_TAG_MEM_EXPECTED_ADDR	0x9fff0000ULL
#define CCCI_TAG_MEM_EXPECTED_SIZE	0x10000ULL
#define CCCI_TAG_NAME_LEN_V2		64
#define CCCI_TAG_MAX_WALK		64

/* Verified Android 10 4.14 read-only MD1-OFF-safe SiP SMCs */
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
#define MTK_SIP_SMC64_SPM_AP_MDSRC_REQ	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, \
							   ARM_SMCCC_SMC_64, \
							   ARM_SMCCC_OWNER_SIP, 0x223)

/* Phase 1B Step 1 read-only / benign setup constants (verified Android 10 ABI) */
#define EMIMPU_MAX_OFFSET		0x93cU
#define EMIMPU_DRAM_OFFSET		0x40000000ULL
#define EMIMPU_REGION_COUNT		32U
#define EMIMPU_SA_OFF(r)		(0x100U + 4U * (r))
#define EMIMPU_EA_OFF(r)		(0x200U + 4U * (r))
#define EMIMPU_APC_OFF(r, d)		(0x300U + 4U * ((r) + 64U * (d)))

#define MD1_IMG_PHYS_ADDR		0xae000000ULL
#define MD1_CFG_BASE_PHYS		0x1020e000ULL
#define MD1_CFG_SIZE			0x1000UL
#define MD1_CFG_BOOT_STATS0		0x300
#define MD1_CFG_BOOT_STATS1		0x304

#define INFRA_AO_MD1_BANK0_MAP0		0x300
#define INFRA_AO_MD1_BANK4_MAP0		0x320
#define INFRA_AO_MD1_REMAP_LOCK		0xf80
#define INFRA_AO_MD1_REMAP_LOCK_BIT	BIT(16)

#define TOPCKGEN_CLK_MODE		0x0
#define SPM_PCM_REG13_DATA		0x134
#define SPM_PWR_STATUS			0x180
#define SPM_PWR_STATUS_2ND		0x184
#define SPM_MD1_PWR_CON			0x320
#define SPM_AP_MDSRC_REQ		0x430

#define MT6358_DCXO_CW23		0x07be
#define MT6358_BUCK_VMODEM_DBG0		0x159e
#define MT6358_BUCK_VMODEM_ELR0		0x15a6

/* Phase 1B Step 2 MD1 bring-up & AP_CCIF0 HS1 constants (verified stock 4.14) */
#define MD_SMEM_NCACHE_EXPECTED_ADDR	0x72000000ULL
#define MD_SMEM_NCACHE_MIN_SIZE		0x100000ULL
#define MD_SMEM_MDCCCI_DBG_OFF		0x0000U
#define MD_SMEM_MDSS_DBG_OFF		0x0800U
#define MD_SMEM_MDSS_DBG_SIZE		0x2800U
#define MD_SMEM_MDSS_DBG_MD_PA		0x40000800U
#define MD_SMEM_DBM_GUARD_SIZE		8U
#define MD_SMEM_DBM_DATA_SIZE		160U
#define MD_SMEM_DBM_TOTAL_SIZE		(MD_SMEM_DBM_DATA_SIZE + MD_SMEM_DBM_GUARD_SIZE * 2)
#define MD_SMEM_DBM_OFF			(SZ_64K - MD_SMEM_DBM_TOTAL_SIZE)
#define MD_SMEM_DBM_GUARD_MAGIC		0x44444444U

#define INFRA_PERI2MD_PROT_EN		0x220
#define INFRA_PERI2MD_PROT_RDY		0x228
#define INFRA_MD2PERI_PROT_EN		0x250
#define INFRA_MD2PERI_PROT_RDY		0x258
#define INFRA_PERI2MD_PROT_SET		0x2a0
#define INFRA_PERI2MD_PROT_CLR		0x2a4
#define INFRA_MD2PERI_PROT_SET		0x2a8
#define INFRA_MD2PERI_PROT_CLR		0x2ac
#define INFRA_PERI2MD_PROT_BIT		BIT(7)
#define INFRA_MD2PERI_PROT_BIT		BIT(6)
#define INFRA_AP2MD_DUMMY_REG		0x370
#define INFRA_AP2MD_DUMMY_BIT		BIT(0)
#define INFRA_CLDMA_CTRL_REG		0xc00
#define INFRA_CLDMA_IP_BUSY_MASK	BIT(1)
#define INFRA_AO_MD_SRCCLKENA		0xf0c

#define APMIXED_AP_PLL_CON0		0x000
#define MD_BOOT_VECTOR_PAGE_PHYS	0x20000000ULL
#define MD_BOOT_VECTOR_EN_OFF		0x024
#define MD_RGU_BASE_PHYS		0x200f0100ULL
#define MD_RGU_SIZE			0x100UL
#define WDT_MD_MODE_OFF			0x000
#define WDT_MD_MODE_KEY			0x55000030U
#define MDTOP_PLLMIXED_PHYS		0x20140000ULL
#define MDTOP_CLKSW_PHYS		0x20150000ULL
#define MDTOP_REG_SIZE			0x1000UL

#define CEN_EMI_BASE_PHYS		0x10219000ULL
#define CEN_EMI_SIZE			0x1000UL
#define CEN_EMI_MPUS			0x1f0
#define CEN_EMI_MPUT			0x1f8
#define CEN_EMI_MPUT_2ND		0x1fc

#define APCCIF_CON			0x000
#define APCCIF_BUSY			0x004
#define APCCIF_START			0x008
#define APCCIF_TCHNUM			0x00c
#define APCCIF_RCHNUM			0x010
#define APCCIF_ACK			0x014
#define APCCIF_CHDATA			0x100
#define APCCIF_SRAM_SIZE		512U
#define APCCIF_SRAM_WORDS		(APCCIF_SRAM_SIZE / sizeof(u32))
#define APCCIF_TRACE_MAGIC		0x7274626eU /* "nbtr" */

#define CCIF_D2H_SRAM_BIT		15U
#define CCIF_D2H_EX_INIT_BIT		16U
#define CCIF_IRQ_STORM_LIMIT		128
#define MD_INIT_START_BOOT		0x00000000U
#define MD_INIT_CHK_ID			0x5555ffffU
#define MD_FEATURE_QUERY_PATTERN	0x49434343U /* "ICCC" */
#define MD_FEATURE_COUNT		64U

#define P1B_S2_BUS_PROT_TIMEOUT_US	100000U
#define P1B_S2_PLL_POLL_LOOPS		100U
#define P1B_S2_HS1_DEFAULT_MS		10000U
#define P1B_S2_HS1_MIN_MS		500U
#define P1B_S2_HS1_MAX_MS		30000U

#define CCCI_LK_MPU_MAX_ENTRIES		16U

struct ccci_tag_v2 {
	char tag_name[CCCI_TAG_NAME_LEN_V2];
	u32 data_offset;
	u32 data_size;
	u32 next_tag_offset;
} __packed;

static_assert(sizeof(struct ccci_tag_v2) == 76);

struct ccci_lk_mpu_cfg {
	__le32 start;
	__le32 end;
	__le32 region;
	__le32 apc0;
	__le32 apc1;
	__le32 relate_region;
} __packed;

static_assert(sizeof(struct ccci_lk_mpu_cfg) == 24);

struct emimpu_live_region {
	u32 sa;
	u32 ea;
	u32 apc0;
	u32 apc1;
	u64 start_pa;
	u64 end_pa;
	bool valid;
	bool active;
};

static bool test_tags;
module_param(test_tags, bool, 0444);
MODULE_PARM_DESC(test_tags, "Stage 1: read-only dump of ccci-tag-mem@9fff0000");

static bool test_smc;
module_param(test_smc, bool, 0444);
MODULE_PARM_DESC(test_smc, "Stage 2: read-only Android 10 TF-A SMC ABI probe");

static bool test_pd;
module_param(test_pd, bool, 0444);
MODULE_PARM_DESC(test_pd, "Stage 3: attach mdcldma, toggle MD1 PD, read AO regs");

static bool test_p1b_ro;
module_param(test_p1b_ro, bool, 0444);
MODULE_PARM_DESC(test_p1b_ro, "Stage 4: Phase 1B Step 1 read-only & benign setup audit");

static bool test_p1b_s2;
module_param(test_p1b_s2, bool, 0444);
MODULE_PARM_DESC(test_p1b_s2, "Stage 5: Phase 1B Step 2 MD1 bring-up & AP_CCIF0 HS1 test (SIM-less)");

static unsigned int p1b_s2_timeout_ms = P1B_S2_HS1_DEFAULT_MS;
module_param(p1b_s2_timeout_ms, uint, 0444);
MODULE_PARM_DESC(p1b_s2_timeout_ms, "Stage 5 HS1 polling timeout in ms (500..30000, default 10000)");

static bool pd_drv_registered;

struct p1b_s2_ctx {
	struct device *dev;
	void __iomem *ap_ccif0;
	struct completion ev_comp;
	atomic_t ccif_rx_mask;
	atomic_t ccif_ex_mask;
	atomic_t ccif0_irq_cnt;
	atomic_t ccif0_ex_irq_cnt;
	atomic_t wdt_irq_cnt;
};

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

	pr_info("smc %-34s fid=0x%08lx args=(0x%lx,0x%lx,0x%lx) calling...\n",
		label, fid, a1, a2, a3);
	arm_smccc_smc(fid, a1, a2, a3, 0, 0, 0, 0, &res);
	pr_info("smc %-34s fid=0x%08lx args=(0x%lx,0x%lx,0x%lx) -> a0=0x%016lx (%ld) a1=0x%016lx a2=0x%016lx a3=0x%016lx\n",
		label, fid, a1, a2, a3,
		res.a0, (long)res.a0, res.a1, res.a2, res.a3);
}

static void run_stage2_smc(void)
{
	pr_info("=== Stage 2: read-only TF-A SiP SMC ABI probe ===\n");

	/* Verified MD1-OFF-safe AMMS & EMI_MPU read-only SiP SMCs (stock 4.14 order) */
	probe_smc_ro("amms64_get_md_pos_addr", MTK_SIP_SMC64_AMMS_MD_POS_ADDR, 0, 0, 0);
	probe_smc_ro("amms64_get_md_pos_len", MTK_SIP_SMC64_AMMS_MD_POS_LEN, 0, 0, 0);
	probe_smc_ro("amms64_get_seq_id", MTK_SIP_SMC64_AMMS_GET_SEQ_ID, 0, 0, 0);
	probe_smc_ro("amms64_get_pending", MTK_SIP_SMC64_AMMS_GET_PEND, 0, 0, 0);
	probe_smc_ro("amms64_get_free_addr", MTK_SIP_SMC64_AMMS_FREE_ADDR, 0, 0, 0);
	probe_smc_ro("amms64_get_free_length", MTK_SIP_SMC64_AMMS_FREE_LEN, 0, 0, 0);
	probe_smc_ro("emimpu64_read_r0", MTK_SIP_SMC64_EMIMPU_READ, 0x0, 0, 0);
	probe_smc_ro("emimpu64_read_sa0", MTK_SIP_SMC64_EMIMPU_READ, 0x100, 0, 0);
	probe_smc_ro("emimpu64_read_ea0", MTK_SIP_SMC64_EMIMPU_READ, 0x200, 0, 0);
	probe_smc_ro("emimpu64_read_apc0", MTK_SIP_SMC64_EMIMPU_READ, 0x300, 0, 0);

	pr_info("stage2: completed read-only SMC probes\n");
}

static int emimpu_read_ro(u32 off, u32 *val)
{
	struct arm_smccc_res res = {};

	if (off > EMIMPU_MAX_OFFSET)
		return -EINVAL;

	arm_smccc_smc(MTK_SIP_SMC64_EMIMPU_READ, off, 0, 0, 0, 0, 0, 0, &res);
	if ((long)res.a0 < 0)
		return (int)(long)res.a0;

	*val = (u32)res.a0;
	return 0;
}

static void p1b_ro_check_lk_mpu_tags(struct device_node *np,
				     const struct emimpu_live_region *live)
{
	struct device_node *mem_np;
	struct resource res;
	resource_size_t size;
	void *base;
	u32 off = 0, idx;
	u32 lk_mpu_num = 0;
	u32 mpu_off = 0, mpu_sz = 0;
	bool has_num = false, has_inf = false;
	u32 count, i;
	int ret;

	mem_np = of_parse_phandle(np, "memory-region", 0);
	if (!mem_np) {
		pr_warn("p1b_ro: memory-region[0] missing for md_mpu_inf cross-check\n");
		return;
	}

	ret = of_address_to_resource(mem_np, 0, &res);
	of_node_put(mem_np);
	if (ret) {
		pr_warn("p1b_ro: ccci-tag-mem address lookup failed: %d\n", ret);
		return;
	}

	size = resource_size(&res);
	if (res.start != CCCI_TAG_MEM_EXPECTED_ADDR ||
	    size != CCCI_TAG_MEM_EXPECTED_SIZE) {
		pr_warn("p1b_ro: unexpected ccci-tag-mem bounds %pa size=0x%llx\n",
			&res.start, (unsigned long long)size);
		return;
	}

	base = memremap(res.start, (size_t)size, MEMREMAP_WC);
	if (!base) {
		pr_warn("p1b_ro: memremap(ccci-tag-mem) failed\n");
		return;
	}

	for (idx = 0; idx < CCCI_TAG_MAX_WALK; idx++) {
		struct ccci_tag_v2 tag;
		char name[CCCI_TAG_NAME_LEN_V2 + 1];

		if ((u64)off + sizeof(tag) > size)
			break;

		memcpy(&tag, (const u8 *)base + off, sizeof(tag));
		memcpy(name, tag.tag_name, CCCI_TAG_NAME_LEN_V2);
		name[CCCI_TAG_NAME_LEN_V2] = '\0';

		if (name[0] == '\0' || !isprint((unsigned char)name[0]))
			break;
		if (tag.data_offset > size ||
		    tag.data_size > (u32)(size - tag.data_offset))
			break;

		if (!strcmp(name, "md_mpu_num") && tag.data_size == 4) {
			__le32 tmp;

			memcpy(&tmp, (const u8 *)base + tag.data_offset, 4);
			lk_mpu_num = le32_to_cpu(tmp);
			has_num = true;
		} else if (!strcmp(name, "md_mpu_inf")) {
			mpu_off = tag.data_offset;
			mpu_sz = tag.data_size;
			has_inf = true;
		}

		if (tag.next_tag_offset == 0 || tag.next_tag_offset <= off ||
		    (u64)tag.next_tag_offset + sizeof(tag) > size)
			break;
		off = tag.next_tag_offset;
	}

	if (!has_num || !has_inf || mpu_sz < sizeof(struct ccci_lk_mpu_cfg)) {
		pr_warn("p1b_ro: md_mpu_num/inf missing (has_num=%d num=%u has_inf=%d sz=%u)\n",
			has_num, lk_mpu_num, has_inf, mpu_sz);
		memunmap(base);
		return;
	}

	count = min_t(u32, lk_mpu_num, mpu_sz / sizeof(struct ccci_lk_mpu_cfg));
	count = min_t(u32, count, CCCI_LK_MPU_MAX_ENTRIES);
	pr_info("p1b_ro: md_mpu_inf cross-check: num=%u size=%u entries=%u\n",
		lk_mpu_num, mpu_sz, count);

	for (i = 0; i < count; i++) {
		struct ccci_lk_mpu_cfg cfg;
		u32 lk_start, lk_end, lk_reg, lk_apc0, lk_apc1, lk_rel;
		const struct emimpu_live_region *lr;
		bool range_ok, apc0_ok, apc1_ok;

		memcpy(&cfg, (const u8 *)base + mpu_off + i * sizeof(cfg),
		       sizeof(cfg));
		lk_start = le32_to_cpu(cfg.start);
		lk_end = le32_to_cpu(cfg.end);
		lk_reg = le32_to_cpu(cfg.region);
		lk_apc0 = le32_to_cpu(cfg.apc0);
		lk_apc1 = le32_to_cpu(cfg.apc1);
		lk_rel = le32_to_cpu(cfg.relate_region);

		if (lk_reg >= EMIMPU_REGION_COUNT || !live[lk_reg].valid) {
			pr_warn("p1b_ro: lk_mpu[%02u] r=%u invalid/unavailable\n",
				i, lk_reg);
			continue;
		}

		lr = &live[lk_reg];
		range_ok = ((u64)lk_start == lr->start_pa &&
			    (u64)lk_end == lr->end_pa);
		apc0_ok = ((lk_apc0 & 0x00ffffffU) == (lr->apc0 & 0x00ffffffU));
		apc1_ok = ((lk_apc1 & 0x00ffffffU) == (lr->apc1 & 0x00ffffffU));

		pr_info("p1b_ro: lk_mpu[%02u] r=%02u [0x%08x..0x%08x] apc=(0x%08x,0x%08x) rel=%u vs live [0x%09llx..0x%09llx] apc=(0x%08x,0x%08x) -> %s\n",
			i, lk_reg, lk_start, lk_end, lk_apc0, lk_apc1, lk_rel,
			(unsigned long long)lr->start_pa,
			(unsigned long long)lr->end_pa,
			lr->apc0, lr->apc1,
			(range_ok && apc0_ok && apc1_ok) ? "MATCH" : "MISMATCH");
	}

	memunmap(base);
}

/*
 * Run directly from module_init() without registering a platform_driver so
 * MT6768_POWER_DOMAIN_MD1 stays strictly off-0 (platform_probe() would attach
 * genpd with PD_FLAG_ATTACH_POWER_ON).
 */
static void run_stage4_p1b_ro(void)
{
	struct device_node *np, *pmic_np;
	struct platform_device *pdev, *pmic_pdev;
	struct regmap *infracfg, *topckgen, *scpsys, *pmic_rm;
	struct regulator *vmodem;
	struct emimpu_live_region *live;
	void __iomem *md1_cfg;
	void *md1_img;
	struct arm_smccc_res res = {};
	u32 val, r13, mdsrc_before, mdsrc_mid, mdsrc_after;
	u32 dcxo_cw23, vmodem_dbg0, vmodem_elr0;
	u32 stats0 = 0, stats1 = 0;
	u32 md1_cover_cnt = 0;
	bool md1_ap_ro_ok = true;
	bool scpsys_ok = false;
	unsigned long restore_arg;
	u32 r, i;
	int ret;

	pr_info("=== Stage 4: Phase 1B Step 1 read-only & benign setup audit ===\n");

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-mdcldma");
	if (!np) {
		pr_err("p1b_ro: mediatek,mt6768-mdcldma node not found\n");
		return;
	}

	/* Check 1: INFRA_AO MD1 memory remap registers & HW lock bit (RO) */
	infracfg = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	if (IS_ERR(infracfg)) {
		pr_warn("p1b_ro: infracfg syscon lookup failed: %ld\n",
			PTR_ERR(infracfg));
	} else {
		for (i = 0; i < 4; i++) {
			ret = regmap_read(infracfg,
					  INFRA_AO_MD1_BANK0_MAP0 + 4 * i, &val);
			if (ret)
				pr_warn("p1b_ro: MD1_BANK0_MAP%u read err %d\n", i, ret);
			else
				pr_info("p1b_ro: INFRA_AO[0x%03x] MD1_BANK0_MAP%u=0x%08x\n",
					INFRA_AO_MD1_BANK0_MAP0 + 4 * i, i, val);
		}
		for (i = 0; i < 4; i++) {
			ret = regmap_read(infracfg,
					  INFRA_AO_MD1_BANK4_MAP0 + 4 * i, &val);
			if (ret)
				pr_warn("p1b_ro: MD1_BANK4_MAP%u read err %d\n", i, ret);
			else
				pr_info("p1b_ro: INFRA_AO[0x%03x] MD1_BANK4_MAP%u=0x%08x\n",
					INFRA_AO_MD1_BANK4_MAP0 + 4 * i, i, val);
		}
		ret = regmap_read(infracfg, INFRA_AO_MD1_REMAP_LOCK, &val);
		if (ret)
			pr_warn("p1b_ro: INFRA_AO[0x%03x] lock read err %d\n",
				INFRA_AO_MD1_REMAP_LOCK, ret);
		else
			pr_info("p1b_ro: INFRA_AO[0x%03x] MD1_REMAP_LOCK=0x%08x lock_bit16=%u\n",
				INFRA_AO_MD1_REMAP_LOCK, val,
				!!(val & INFRA_AO_MD1_REMAP_LOCK_BIT));
	}

	/* Check 2: All 32 EMI_MPU regions via SMC 0xc2000261 + md_mpu_inf cross-check */
	live = kcalloc(EMIMPU_REGION_COUNT, sizeof(*live), GFP_KERNEL);
	if (!live) {
		pr_err("p1b_ro: failed to allocate EMI_MPU table\n");
		goto check4;
	}

	for (r = 0; r < EMIMPU_REGION_COUNT; r++) {
		u32 sa_off = EMIMPU_SA_OFF(r);
		u32 ea_off = EMIMPU_EA_OFF(r);
		u32 apc0_off = EMIMPU_APC_OFF(r, 0);
		u32 apc1_off = EMIMPU_APC_OFF(r, 1);
		u32 sa = 0, ea = 0, apc0 = 0, apc1 = 0;
		int e1, e2, e3, e4;

		pr_info("p1b_ro: smc emimpu64_read r=%02u (sa=0x%03x ea=0x%03x apc0=0x%03x apc1=0x%03x) calling...\n",
			r, sa_off, ea_off, apc0_off, apc1_off);

		e1 = emimpu_read_ro(sa_off, &sa);
		e2 = emimpu_read_ro(ea_off, &ea);
		e3 = emimpu_read_ro(apc0_off, &apc0);
		e4 = emimpu_read_ro(apc1_off, &apc1);
		if (e1 || e2 || e3 || e4) {
			pr_warn("p1b_ro: emimpu r=%02u err=(%d,%d,%d,%d)\n",
				r, e1, e2, e3, e4);
			continue;
		}

		live[r].sa = sa;
		live[r].ea = ea;
		live[r].apc0 = apc0;
		live[r].apc1 = apc1;
		live[r].start_pa = ((u64)sa << 16) + EMIMPU_DRAM_OFFSET;
		live[r].end_pa = (((u64)ea << 16) + EMIMPU_DRAM_OFFSET) | 0xffffULL;
		live[r].valid = true;
		live[r].active = (sa != 0 || ea != 0 || apc0 != 0 || apc1 != 0);

		if (live[r].active &&
		    live[r].start_pa <= MD1_IMG_PHYS_ADDR &&
		    live[r].end_pa >= (MD1_IMG_PHYS_ADDR + SZ_4K - 1)) {
			u32 ap_d0 = apc0 & 0x7;

			md1_cover_cnt++;
			if (ap_d0 != 0 && ap_d0 != 4)
				md1_ap_ro_ok = false;
		}

		if (live[r].active || (r >= 13 && r <= 24))
			pr_info("p1b_ro: emimpu r=%02u sa=0x%04x ea=0x%04x [0x%09llx..0x%09llx] apc0=0x%08x apc1=0x%08x D0=%u lock=%u\n",
				r, sa, ea,
				(unsigned long long)live[r].start_pa,
				(unsigned long long)live[r].end_pa,
				apc0, apc1, apc0 & 0x7, !!(apc0 & BIT(31)));
	}

	p1b_ro_check_lk_mpu_tags(np, live);

	/* Check 3: Gated strictly-RO memremap(0xae000000, SZ_4K, MEMREMAP_WB) */
	if (md1_cover_cnt > 0 && md1_ap_ro_ok) {
		pr_info("p1b_ro: 0x%llx AP(D0) RO verified (cover_cnt=%u); reading first 64 B\n",
			MD1_IMG_PHYS_ADDR, md1_cover_cnt);
		md1_img = memremap(MD1_IMG_PHYS_ADDR, SZ_4K, MEMREMAP_WB);
		if (!md1_img) {
			pr_warn("p1b_ro: memremap(0x%llx, SZ_4K) failed\n",
				MD1_IMG_PHYS_ADDR);
		} else {
			print_hex_dump(KERN_INFO, "rmx3171_md1_probe: md1img_hdr: ",
				       DUMP_PREFIX_OFFSET, 16, 4, md1_img, 64, true);
			memunmap(md1_img);
		}
	} else {
		pr_warn("p1b_ro: skipping 0x%llx memremap (cover_cnt=%u ap_ro_ok=%d)\n",
			MD1_IMG_PHYS_ADDR, md1_cover_cnt, md1_ap_ro_ok);
	}

	kfree(live);

check4:
	/* Check 4: RO dump of vmodem, DCXO_CW23, TOPCKGEN+0x0, SPM+0x134/0x430, BOOT_STATS0/1 */
	pdev = of_find_device_by_node(np);
	if (!pdev) {
		pr_warn("p1b_ro: mdcldma platform_device not found for vmodem check\n");
	} else {
		vmodem = regulator_get_optional(&pdev->dev, "vmodem");
		if (IS_ERR(vmodem)) {
			pr_warn("p1b_ro: vmodem regulator lookup failed: %ld\n",
				PTR_ERR(vmodem));
		} else {
			pr_info("p1b_ro: vmodem enabled=%d voltage_uv=%d\n",
				regulator_is_enabled(vmodem),
				regulator_get_voltage(vmodem));
			regulator_put(vmodem);
		}
		put_device(&pdev->dev);
	}

	pmic_np = of_parse_phandle(np, "mediatek,pmic", 0);
	if (!pmic_np) {
		pr_warn("p1b_ro: mediatek,pmic phandle missing\n");
	} else {
		pmic_pdev = of_find_device_by_node(pmic_np);
		of_node_put(pmic_np);
		if (!pmic_pdev) {
			pr_warn("p1b_ro: pmic platform_device not found\n");
		} else {
			pmic_rm = dev_get_regmap(&pmic_pdev->dev, NULL);
			if (!pmic_rm && pmic_pdev->dev.parent)
				pmic_rm = dev_get_regmap(pmic_pdev->dev.parent, NULL);
			if (!pmic_rm) {
				pr_warn("p1b_ro: pmic regmap unavailable\n");
			} else {
				if (!regmap_read(pmic_rm, MT6358_DCXO_CW23, &dcxo_cw23))
					pr_info("p1b_ro: MT6358 DCXO_CW23[0x%04x]=0x%04x bb_lpm_cel=%u\n",
						MT6358_DCXO_CW23, dcxo_cw23,
						!!(dcxo_cw23 & BIT(0)));
				else
					pr_warn("p1b_ro: DCXO_CW23 read failed\n");

				if (!regmap_read(pmic_rm, MT6358_BUCK_VMODEM_ELR0, &vmodem_elr0) &&
				    !regmap_read(pmic_rm, MT6358_BUCK_VMODEM_DBG0, &vmodem_dbg0))
					pr_info("p1b_ro: MT6358 VMODEM_ELR0[0x%04x]=0x%04x VMODEM_DBG0[0x%04x]=0x%04x\n",
						MT6358_BUCK_VMODEM_ELR0, vmodem_elr0,
						MT6358_BUCK_VMODEM_DBG0, vmodem_dbg0);
				else
					pr_warn("p1b_ro: VMODEM PMIC reg read failed\n");
			}
			put_device(&pmic_pdev->dev);
		}
	}

	topckgen = syscon_regmap_lookup_by_phandle(np, "mediatek,topckgen");
	if (IS_ERR(topckgen)) {
		pr_warn("p1b_ro: topckgen syscon lookup failed: %ld\n",
			PTR_ERR(topckgen));
	} else if (!regmap_read(topckgen, TOPCKGEN_CLK_MODE, &val)) {
		pr_info("p1b_ro: TOPCKGEN[0x%03x]=0x%08x bits[9:8]=0x%x\n",
			TOPCKGEN_CLK_MODE, val, (val >> 8) & 0x3);
	} else {
		pr_warn("p1b_ro: TOPCKGEN[0x0] read failed\n");
	}

	scpsys = syscon_regmap_lookup_by_phandle(np, "mediatek,scpsys");
	if (IS_ERR(scpsys)) {
		pr_warn("p1b_ro: scpsys syscon lookup failed: %ld\n",
			PTR_ERR(scpsys));
	} else {
		scpsys_ok = true;
		if (!regmap_read(scpsys, SPM_PCM_REG13_DATA, &r13))
			pr_info("p1b_ro: SPM[0x%03x] PCM_REG13=0x%08x md1_apsrc_req=%u md1_sleep_n=%u\n",
				SPM_PCM_REG13_DATA, r13,
				!!(r13 & BIT(3)), !!(r13 & BIT(14)));
		else
			pr_warn("p1b_ro: SPM[0x134] read failed\n");

		if (!regmap_read(scpsys, SPM_AP_MDSRC_REQ, &mdsrc_before))
			pr_info("p1b_ro: SPM[0x%03x] AP_MDSRC_REQ=0x%08x\n",
				SPM_AP_MDSRC_REQ, mdsrc_before);
		else
			scpsys_ok = false;
	}

	md1_cfg = ioremap(MD1_CFG_BASE_PHYS, MD1_CFG_SIZE);
	if (!md1_cfg) {
		pr_warn("p1b_ro: ioremap(0x%llx) failed\n", MD1_CFG_BASE_PHYS);
	} else {
		/* Match stock md_sys1_platform.c: 2 dummy reads + 3rd real read */
		for (i = 0; i < 3; i++) {
			stats0 = readl(md1_cfg + MD1_CFG_BOOT_STATS0);
			stats1 = readl(md1_cfg + MD1_CFG_BOOT_STATS1);
		}
		pr_info("p1b_ro: MD1_CFG BOOT_STATS0[0x%llx]=0x%08x BOOT_STATS1[0x%llx]=0x%08x\n",
			MD1_CFG_BASE_PHYS + MD1_CFG_BOOT_STATS0, stats0,
			MD1_CFG_BASE_PHYS + MD1_CFG_BOOT_STATS1, stats1);
		iounmap(md1_cfg);
	}

	/* Check 5: Benign SMC 0xc2000223 (SPM_AP_MDSRC_REQ) round-trip */
	if (!scpsys_ok) {
		pr_warn("p1b_ro: skipping SMC 0xc2000223 round-trip (SPM+0x430 unavailable)\n");
		goto out_put_np;
	}

	pr_info("p1b_ro: smc spm_ap_mdsrc_req(1) fid=0x%08x calling... (before SPM+0x430=0x%08x)\n",
		MTK_SIP_SMC64_SPM_AP_MDSRC_REQ, mdsrc_before);
	arm_smccc_smc(MTK_SIP_SMC64_SPM_AP_MDSRC_REQ, 1, 0, 0, 0, 0, 0, 0, &res);
	mdsrc_mid = 0;
	ret = regmap_read(scpsys, SPM_AP_MDSRC_REQ, &mdsrc_mid);
	pr_info("p1b_ro: smc spm_ap_mdsrc_req(1) -> a0=0x%016lx (%ld) mid SPM+0x430=0x%08x (err=%d)\n",
		res.a0, (long)res.a0, mdsrc_mid, ret);

	restore_arg = (mdsrc_before & BIT(0)) ? 1UL : 0UL;
	memset(&res, 0, sizeof(res));
	pr_info("p1b_ro: smc spm_ap_mdsrc_req(%lu) fid=0x%08x calling...\n",
		restore_arg, MTK_SIP_SMC64_SPM_AP_MDSRC_REQ);
	arm_smccc_smc(MTK_SIP_SMC64_SPM_AP_MDSRC_REQ, restore_arg, 0, 0, 0, 0, 0, 0, &res);
	mdsrc_after = 0;
	ret = regmap_read(scpsys, SPM_AP_MDSRC_REQ, &mdsrc_after);
	pr_info("p1b_ro: smc spm_ap_mdsrc_req(%lu) -> a0=0x%016lx (%ld) after SPM+0x430=0x%08x (err=%d) restored=%s\n",
		restore_arg, res.a0, (long)res.a0, mdsrc_after, ret,
		(!ret && ((mdsrc_after & BIT(0)) == (mdsrc_before & BIT(0)))) ? "OK" : "MISMATCH");

out_put_np:
	of_node_put(np);
	pr_info("stage4: completed Phase 1B Step 1 read-only audit\n");
}

static void p1b_s2_read_boot_stats(void __iomem *md1_cfg, u32 *s0, u32 *s1)
{
	u32 v0 = 0, v1 = 0;
	int i;

	if (!md1_cfg) {
		*s0 = 0;
		*s1 = 0;
		return;
	}

	/* Match stock md_sys1_platform.c: 2 dummy reads + 3rd real read */
	for (i = 0; i < 3; i++) {
		v0 = readl(md1_cfg + MD1_CFG_BOOT_STATS0);
		v1 = readl(md1_cfg + MD1_CFG_BOOT_STATS1);
	}
	*s0 = v0;
	*s1 = v1;
}

static void p1b_s2_dump_emi_mpu_status(struct device *dev, void __iomem *cen_emi,
				       const char *tag)
{
	u32 mpus, mput, mput_2nd;

	if (!cen_emi) {
		dev_warn(dev, "p1b_s2[%s]: CEN_EMI not mapped\n", tag);
		return;
	}

	mpus = readl(cen_emi + CEN_EMI_MPUS);
	mput = readl(cen_emi + CEN_EMI_MPUT);
	mput_2nd = readl(cen_emi + CEN_EMI_MPUT_2ND);

	if (mpus) {
		u64 vio_pa = (((u64)(mput_2nd & 0xfU)) << 32) + mput +
			     EMIMPU_DRAM_OFFSET;
		u32 master_id = mpus & 0xffffU;
		u32 domain = (mpus >> 21) & 0xfU;
		u32 region = (mpus >> 16) & 0x1fU;
		u32 wr_vio = (mpus >> 29) & 0x3U;
		u32 oo_vio = (mpus >> 27) & 0x3U;

		dev_warn(dev, "p1b_s2[%s]: EMI_MPU VIOLATION MPUS=0x%08x MPUT=0x%08x MPUT_2ND=0x%08x pa=0x%09llx dom=%u reg=%u mst=0x%04x wr=%u oo=%u\n",
			 tag, mpus, mput, mput_2nd,
			 (unsigned long long)vio_pa, domain, region,
			 master_id, wr_vio, oo_vio);
	} else {
		dev_info(dev, "p1b_s2[%s]: EMI_MPU clean MPUS=0x%08x MPUT=0x%08x MPUT_2ND=0x%08x\n",
			 tag, mpus, mput, mput_2nd);
	}
}

static void p1b_s2_reset_ccif0_hw(struct reset_control *rst_ccif,
				  void __iomem *ap_ccif0,
				  void __iomem *md_ccif0,
				  bool write_trace_tail)
{
	u32 i;

	if (rst_ccif) {
		reset_control_assert(rst_ccif);
		udelay(10);
		reset_control_deassert(rst_ccif);
		udelay(10);
	}

	for (i = 0; i < APCCIF_SRAM_WORDS; i++) {
		writel(0, ap_ccif0 + APCCIF_CHDATA + i * sizeof(u32));
		writel(0, md_ccif0 + APCCIF_CHDATA + i * sizeof(u32));
	}

	if (write_trace_tail) {
		writel(APCCIF_TRACE_MAGIC,
		       ap_ccif0 + APCCIF_CHDATA + APCCIF_SRAM_SIZE - 3 * sizeof(u32));
		writel(MD_SMEM_MDSS_DBG_MD_PA,
		       ap_ccif0 + APCCIF_CHDATA + APCCIF_SRAM_SIZE - 2 * sizeof(u32));
		writel(MD_SMEM_MDSS_DBG_SIZE,
		       ap_ccif0 + APCCIF_CHDATA + APCCIF_SRAM_SIZE - sizeof(u32));
		writel(0x1, ap_ccif0 + APCCIF_CON);
	}
}

static irqreturn_t p1b_s2_ccif0_isr(int irq, void *data)
{
	struct p1b_s2_ctx *ctx = data;
	u32 ch = readl(ctx->ap_ccif0 + APCCIF_RCHNUM);
	int cnt = atomic_inc_return(&ctx->ccif0_irq_cnt);

	if (ch) {
		atomic_or(ch, &ctx->ccif_rx_mask);
		writel(ch & 0xffffU, ctx->ap_ccif0 + APCCIF_ACK);
		complete(&ctx->ev_comp);
	}

	if (cnt >= CCIF_IRQ_STORM_LIMIT)
		disable_irq_nosync(irq);

	return IRQ_HANDLED;
}

static irqreturn_t p1b_s2_ccif0_ex_isr(int irq, void *data)
{
	struct p1b_s2_ctx *ctx = data;
	u32 ch = readl(ctx->ap_ccif0 + APCCIF_RCHNUM);
	int cnt = atomic_inc_return(&ctx->ccif0_ex_irq_cnt);

	if (ch) {
		atomic_or(ch, &ctx->ccif_ex_mask);
		atomic_or(ch, &ctx->ccif_rx_mask);
		writel(ch & (0xffffU << CCIF_D2H_SRAM_BIT),
		       ctx->ap_ccif0 + APCCIF_ACK);
		complete(&ctx->ev_comp);
	}

	if (cnt >= CCIF_IRQ_STORM_LIMIT)
		disable_irq_nosync(irq);

	return IRQ_HANDLED;
}

static irqreturn_t p1b_s2_md_wdt_isr(int irq, void *data)
{
	struct p1b_s2_ctx *ctx = data;

	atomic_inc(&ctx->wdt_irq_cnt);
	disable_irq_nosync(irq);
	complete(&ctx->ev_comp);

	return IRQ_HANDLED;
}

static int p1b_s2_pre_access_md_reg(struct device *dev, struct regmap *infracfg)
{
	u32 en = 0, rdy = 0, dummy = 0;
	int ret;

	regmap_clear_bits(infracfg, INFRA_AP2MD_DUMMY_REG, INFRA_AP2MD_DUMMY_BIT);
	regmap_read(infracfg, INFRA_AP2MD_DUMMY_REG, &dummy);

	regmap_write(infracfg, INFRA_MD2PERI_PROT_SET, INFRA_MD2PERI_PROT_BIT);
	ret = regmap_read_poll_timeout(infracfg, INFRA_MD2PERI_PROT_RDY, rdy,
				       (rdy & INFRA_MD2PERI_PROT_BIT),
				       100, P1B_S2_BUS_PROT_TIMEOUT_US);
	regmap_read(infracfg, INFRA_MD2PERI_PROT_EN, &en);
	dev_info(dev, "p1b_s2: pre_access dummy=0x%08x md2peri en=0x%08x rdy=0x%08x ret=%d\n",
		 dummy, en, rdy, ret);
	return ret;
}

static int p1b_s2_post_access_md_reg(struct device *dev, struct regmap *infracfg)
{
	u32 p2m_en = 0, p2m_rdy = 0, m2p_en = 0, m2p_rdy = 0, dummy = 0;
	int ret1, ret2;

	regmap_write(infracfg, INFRA_PERI2MD_PROT_SET, INFRA_PERI2MD_PROT_BIT);
	ret1 = regmap_read_poll_timeout(infracfg, INFRA_PERI2MD_PROT_RDY, p2m_rdy,
					(p2m_rdy & INFRA_PERI2MD_PROT_BIT),
					100, P1B_S2_BUS_PROT_TIMEOUT_US);
	regmap_read(infracfg, INFRA_PERI2MD_PROT_EN, &p2m_en);

	regmap_write(infracfg, INFRA_MD2PERI_PROT_CLR, INFRA_MD2PERI_PROT_BIT);
	ret2 = regmap_read_poll_timeout(infracfg, INFRA_MD2PERI_PROT_RDY, m2p_rdy,
					!(m2p_rdy & INFRA_MD2PERI_PROT_BIT),
					100, P1B_S2_BUS_PROT_TIMEOUT_US);
	regmap_read(infracfg, INFRA_MD2PERI_PROT_EN, &m2p_en);

	regmap_set_bits(infracfg, INFRA_AP2MD_DUMMY_REG, INFRA_AP2MD_DUMMY_BIT);
	regmap_read(infracfg, INFRA_AP2MD_DUMMY_REG, &dummy);

	dev_info(dev, "p1b_s2: post_access peri2md=(0x%08x,0x%08x,ret=%d) md2peri=(0x%08x,0x%08x,ret=%d) dummy=0x%08x\n",
		 p2m_en, p2m_rdy, ret1, m2p_en, m2p_rdy, ret2, dummy);
	return ret1 ? ret1 : ret2;
}

static int p1b_s2_md1_pll_init(struct device *dev, struct regmap *apmixed,
			       void __iomem *md_pll, void __iomem *md_clksw)
{
	u32 val = 0, cnt = 0;
	int ret;

	for (cnt = 0; cnt < P1B_S2_PLL_POLL_LOOPS; cnt++) {
		val = readl(md_pll + 0x0);
		if (val != 0)
			break;
		msleep(20);
	}
	dev_info(dev, "p1b_s2: pll_init ver=0x%08x (polls=%u)\n", val, cnt);
	if (val == 0) {
		dev_err(dev, "p1b_s2: pll_init timeout waiting for MDTOP_PLLMIXED[0x0] != 0\n");
		return -ETIMEDOUT;
	}

	/* Enable clock square1 low-pass filter for 26M quality */
	regmap_set_bits(apmixed, APMIXED_AP_PLL_CON0, BIT(1));
	udelay(100);

	/* Default md_srclkena_ack settle time = 147T 32K */
	writel(0x02020e93U, md_pll + 0x004);

	/* Stock 4.14 MT6768 MD1 PLL init values (binary-verified in stock_414.elf) */
	writel(0x801713b1U, md_pll + 0x060);
	writel(0x80171400U, md_pll + 0x058);
	writel(0x80229e00U, md_pll + 0x050);
	writel(0x80204e00U, md_pll + 0x048);
	writel(0x80213c00U, md_pll + 0x040);

	ret = readl_poll_timeout(md_pll + 0xc00, val, !(val & BIT(14)),
				 100, P1B_S2_BUS_PROT_TIMEOUT_US);
	if (ret) {
		dev_err(dev, "p1b_s2: pll_init timeout on MDTOP_PLLMIXED[0xc00]=0x%08x\n",
			val);
		return ret;
	}

	writel(readl(md_pll + 0x064) & ~BIT(7), md_pll + 0x064);
	writel(0x04c43100U, md_pll + 0x104);
	writel(0x00100010U, md_pll + 0x010);

	for (cnt = 1; cnt <= P1B_S2_PLL_POLL_LOOPS; cnt++) {
		val = readl(md_pll + 0x010);
		if (val == 0x00100010U)
			break;
		if ((cnt % 5) == 0)
			writel(0x00100010U, md_pll + 0x010);
		msleep(20);
	}
	dev_info(dev, "p1b_s2: pll_init reg0x10=0x%08x (cnt=%u)\n", val, cnt);
	if (val != 0x00100010U) {
		dev_err(dev, "p1b_s2: pll_init timeout waiting for 0x00100010\n");
		return -ETIMEDOUT;
	}

	for (cnt = 0; cnt < P1B_S2_PLL_POLL_LOOPS; cnt++) {
		val = readl(md_clksw + 0x084);
		if ((val & 0x8000U) == 0x8000U)
			break;
		msleep(20);
	}
	dev_info(dev, "p1b_s2: pll_init clksw[0x84]=0x%08x (cnt=%u)\n", val, cnt);
	if ((val & 0x8000U) != 0x8000U) {
		dev_err(dev, "p1b_s2: pll_init timeout waiting for MDTOP_CLKSW[0x84] bit15\n");
		return -ETIMEDOUT;
	}

	writel(readl(md_clksw + 0x024) | 0x3U, md_clksw + 0x024);
	writel(readl(md_clksw + 0x024) | 0x058103fcU, md_clksw + 0x024);
	writel(readl(md_clksw + 0x028) | 0x10U, md_clksw + 0x028);
	writel(0x1U, md_clksw + 0x020);

	writel(0xffffU, md_pll + 0x314);
	writel(0xffffU, md_pll + 0x318);
	writel(0x62930000U, md_pll + 0xf00);

	dev_info(dev, "p1b_s2: pll_init complete (magic[0xf00]=0x%08x)\n",
		 readl(md_pll + 0xf00));
	return 0;
}

static void p1b_s2_decode_hs1(struct device *dev, const u32 *sram)
{
	u32 d0 = sram[0];
	u32 d1 = sram[1];
	u32 w2 = sram[2];
	u32 rsv = sram[3];
	u16 ch = w2 & 0xffffU;
	u16 seq = (w2 >> 16) & 0x7fffU;
	u16 assert_bit = (w2 >> 31) & 0x1U;
	u32 head_pat = sram[4];
	u32 tail_pat = sram[21]; /* byte offset 16 + 4 + 64 = 84 */
	const u8 *fset = (const u8 *)&sram[5];
	char fbuf[160];
	int pos = 0;
	u32 i;

	dev_info(dev, "p1b_s2: HS1 ccci_hdr d0=0x%08x d1=0x%08x(%s) ch=%u seq=%u assert=%u rsv=0x%08x(%s)\n",
		 d0, d1, d1 == MD_INIT_START_BOOT ? "MD_INIT_START_BOOT" : "OTHER",
		 ch, seq, assert_bit, rsv,
		 rsv == MD_INIT_CHK_ID ? "MD_INIT_CHK_ID" : "MISMATCH");

	dev_info(dev, "p1b_s2: HS1 md_query_ap_feature head=0x%08x(%s) tail=0x%08x(%s)\n",
		 head_pat, head_pat == MD_FEATURE_QUERY_PATTERN ? "ICCC" : "BAD",
		 tail_pat, tail_pat == MD_FEATURE_QUERY_PATTERN ? "ICCC" : "BAD");

	fbuf[0] = '\0';
	for (i = 0; i < MD_FEATURE_COUNT; i++) {
		if (fset[i] && pos < (int)sizeof(fbuf) - 16)
			pos += scnprintf(fbuf + pos, sizeof(fbuf) - pos,
					 "%s%u:m%u/v%u", pos ? " " : "",
					 i, fset[i] & 0xfU, (fset[i] >> 4) & 0xfU);
	}
	dev_info(dev, "p1b_s2: HS1 features: %s\n", pos ? fbuf : "<none>");
}

static int run_stage5_p1b_s2(struct platform_device *pdev)
{
	static const char *const clk_names[] = {
		"cldma-bclk", "ccif-ap", "ccif-md",
		"ccif1-ap", "ccif1-md", "ccif2-ap", "ccif2-md",
	};
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *mem_np = NULL, *pmic_np = NULL;
	struct platform_device *pmic_pdev = NULL;
	struct clk_bulk_data clks[ARRAY_SIZE(clk_names)];
	struct reset_control *rst_cldma_ao, *rst_cldma_pd, *rst_ccif;
	struct regmap *infracfg, *topckgen, *apmixed, *scpsys, *pmic_rm = NULL;
	struct regulator *vmodem = NULL;
	void __iomem *cldma_ao, *cldma_pd, *ap_ccif0, *md_ccif0;
	void __iomem *md1_cfg = NULL, *cen_emi = NULL;
	void __iomem *md_pll = NULL, *md_clksw = NULL;
	void __iomem *md_rgu = NULL, *md_boot_page = NULL;
	void *smem_nc = NULL;
	struct resource smem_res;
	struct p1b_s2_ctx *ctx = NULL;
	u32 *sram_snap = NULL;
	int irq_ccif0, irq_ccif0_ex, irq_md_wdt;
	bool irq_ccif0_req = false, irq_ccif0_ex_req = false, irq_md_wdt_req = false;
	bool clks_enabled = false, vmodem_enabled = false;
	bool topckgen_cleared = false, md1_powered = false, md_let_go_done = false;
	bool hs1_received = false, early_fault = false;
	u32 val = 0, bank4_map0 = 0, lock_val = 0, topckgen_orig = 0, dcxo_cw23 = 0;
	u32 r24_sa = 0, r24_ea = 0, r24_apc0 = 0;
	u64 r24_start, r24_end;
	u32 stats0 = 0, stats1 = 0, prev_s0 = 0xffffffffU, prev_s1 = 0xffffffffU;
	u32 pwr_sta = 0, pwr_sta2 = 0, md1_pwr_con = 0, r13 = 0, mdsrc = 0;
	unsigned int timeout_ms = clamp(p1b_s2_timeout_ms, P1B_S2_HS1_MIN_MS,
					P1B_S2_HS1_MAX_MS);
	unsigned long start_jiffies = 0, deadline;
	u32 i;
	int ret = 0, put_ret;

	dev_info(dev, "=== Stage 5: Phase 1B Step 2 MD1 bring-up & AP_CCIF0 HS1 (SIM-less, timeout=%u ms) ===\n",
		 timeout_ms);

	/*
	 * platform_probe() calls dev_pm_domain_attach(..., PD_FLAG_ATTACH_POWER_ON).
	 * Enable runtime PM and cycle md1 cleanly off first so TOPCKGEN[0x0],
	 * SMEM, CCIF0, and CLDMA resets run with md1 OFF (exact stock order).
	 */
	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "p1b_s2: initial pm_runtime_resume_and_get failed: %d\n", ret);
		pm_runtime_disable(dev);
		return ret;
	}
	ret = pm_runtime_put_sync(dev);
	dev_info(dev, "p1b_s2: pre-flight MD1 PD cycled off (ret=%d suspended=%d)\n",
		 ret, pm_runtime_status_suspended(dev));
	if (ret) {
		pm_runtime_disable(dev);
		return ret;
	}

	/* Acquire MMIO regions from DT */
	cldma_ao = devm_platform_ioremap_resource_byname(pdev, "cldma-ao");
	if (IS_ERR(cldma_ao)) {
		ret = PTR_ERR(cldma_ao);
		goto err_pm_disable;
	}
	cldma_pd = devm_platform_ioremap_resource_byname(pdev, "cldma-pd");
	if (IS_ERR(cldma_pd)) {
		ret = PTR_ERR(cldma_pd);
		goto err_pm_disable;
	}
	ap_ccif0 = devm_platform_ioremap_resource_byname(pdev, "ap-ccif0");
	if (IS_ERR(ap_ccif0)) {
		ret = PTR_ERR(ap_ccif0);
		goto err_pm_disable;
	}
	md_ccif0 = devm_platform_ioremap_resource_byname(pdev, "md-ccif0");
	if (IS_ERR(md_ccif0)) {
		ret = PTR_ERR(md_ccif0);
		goto err_pm_disable;
	}

	/* Acquire syscons */
	infracfg = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	if (IS_ERR(infracfg)) {
		ret = PTR_ERR(infracfg);
		dev_err(dev, "p1b_s2: infracfg lookup failed: %d\n", ret);
		goto err_pm_disable;
	}
	topckgen = syscon_regmap_lookup_by_phandle(np, "mediatek,topckgen");
	if (IS_ERR(topckgen)) {
		ret = PTR_ERR(topckgen);
		dev_err(dev, "p1b_s2: topckgen lookup failed: %d\n", ret);
		goto err_pm_disable;
	}
	apmixed = syscon_regmap_lookup_by_phandle(np, "mediatek,apmixedsys");
	if (IS_ERR(apmixed)) {
		ret = PTR_ERR(apmixed);
		dev_err(dev, "p1b_s2: apmixedsys lookup failed: %d\n", ret);
		goto err_pm_disable;
	}
	scpsys = syscon_regmap_lookup_by_phandle(np, "mediatek,scpsys");
	if (IS_ERR(scpsys)) {
		ret = PTR_ERR(scpsys);
		dev_err(dev, "p1b_s2: scpsys lookup failed: %d\n", ret);
		goto err_pm_disable;
	}

	/* Optional PMIC regmap for DCXO_CW23 verification */
	pmic_np = of_parse_phandle(np, "mediatek,pmic", 0);
	if (pmic_np) {
		pmic_pdev = of_find_device_by_node(pmic_np);
		of_node_put(pmic_np);
		if (pmic_pdev) {
			pmic_rm = dev_get_regmap(&pmic_pdev->dev, NULL);
			if (!pmic_rm && pmic_pdev->dev.parent)
				pmic_rm = dev_get_regmap(pmic_pdev->dev.parent, NULL);
		}
	}

	/* Clocks, resets, regulator, IRQs */
	for (i = 0; i < ARRAY_SIZE(clk_names); i++)
		clks[i].id = clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(clk_names), clks);
	if (ret) {
		dev_err(dev, "p1b_s2: clk_bulk_get failed: %d\n", ret);
		goto cleanup;
	}

	rst_cldma_ao = devm_reset_control_get_exclusive(dev, "cldma-ao");
	if (IS_ERR(rst_cldma_ao)) {
		ret = PTR_ERR(rst_cldma_ao);
		dev_err(dev, "p1b_s2: reset cldma-ao failed: %d\n", ret);
		goto cleanup;
	}
	rst_cldma_pd = devm_reset_control_get_exclusive(dev, "cldma-pd");
	if (IS_ERR(rst_cldma_pd)) {
		ret = PTR_ERR(rst_cldma_pd);
		dev_err(dev, "p1b_s2: reset cldma-pd failed: %d\n", ret);
		goto cleanup;
	}
	rst_ccif = devm_reset_control_get_exclusive(dev, "ap-md-ccif");
	if (IS_ERR(rst_ccif)) {
		ret = PTR_ERR(rst_ccif);
		dev_err(dev, "p1b_s2: reset ap-md-ccif failed: %d\n", ret);
		goto cleanup;
	}

	vmodem = devm_regulator_get_optional(dev, "vmodem");
	if (IS_ERR(vmodem)) {
		dev_warn(dev, "p1b_s2: vmodem regulator optional err: %ld\n",
			 PTR_ERR(vmodem));
		vmodem = NULL;
	}

	irq_ccif0 = platform_get_irq_byname(pdev, "ap-ccif0");
	irq_ccif0_ex = platform_get_irq_byname(pdev, "ap-ccif0-ex");
	irq_md_wdt = platform_get_irq_byname(pdev, "md-wdt");
	if (irq_ccif0 < 0 || irq_ccif0_ex < 0 || irq_md_wdt < 0) {
		dev_err(dev, "p1b_s2: missing IRQs (ccif0=%d ccif0_ex=%d wdt=%d)\n",
			irq_ccif0, irq_ccif0_ex, irq_md_wdt);
		ret = -EINVAL;
		goto cleanup;
	}

	/* Verify md-smem-ncache@72000000 bounds from DT memory-region[1] */
	mem_np = of_parse_phandle(np, "memory-region", 1);
	if (!mem_np) {
		dev_err(dev, "p1b_s2: memory-region[1] (md-smem-ncache) missing\n");
		ret = -EINVAL;
		goto cleanup;
	}
	ret = of_address_to_resource(mem_np, 0, &smem_res);
	of_node_put(mem_np);
	if (ret || smem_res.start != MD_SMEM_NCACHE_EXPECTED_ADDR ||
	    resource_size(&smem_res) < MD_SMEM_NCACHE_MIN_SIZE) {
		dev_err(dev, "p1b_s2: unexpected md-smem-ncache %pa sz=0x%llx (ret=%d)\n",
			&smem_res.start, (unsigned long long)resource_size(&smem_res),
			ret);
		ret = ret ? ret : -EINVAL;
		goto cleanup;
	}

	/* Step 1: Pre-flight hardware ABI safety checks (strictly RO) */
	regmap_read(infracfg, INFRA_AO_MD1_REMAP_LOCK, &lock_val);
	regmap_read(infracfg, INFRA_AO_MD1_BANK4_MAP0, &bank4_map0);
	regmap_read(scpsys, SPM_PWR_STATUS, &pwr_sta);
	regmap_read(scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);
	dev_info(dev, "p1b_s2: pre-flight lock=0x%08x(bit16=%u) bank4_map0=0x%08x pwr_sta=(0x%08x,0x%08x)\n",
		 lock_val, !!(lock_val & INFRA_AO_MD1_REMAP_LOCK_BIT),
		 bank4_map0, pwr_sta, pwr_sta2);
	if (!(lock_val & INFRA_AO_MD1_REMAP_LOCK_BIT) ||
	    (bank4_map0 & 0xffffU) != 0x0073U) {
		dev_err(dev, "p1b_s2: ABORT pre-flight remap mismatch (expect lock_bit16=1 bank4_map0_lo=0x0073)\n");
		ret = -EIO;
		goto cleanup;
	}

	/* Verify EMI_MPU region 24 grants AP(D0) RW access to 0x72000000 */
	dev_info(dev, "p1b_s2: pre-flight smc emimpu64_read r=24 calling...\n");
	if (emimpu_read_ro(EMIMPU_SA_OFF(24), &r24_sa) ||
	    emimpu_read_ro(EMIMPU_EA_OFF(24), &r24_ea) ||
	    emimpu_read_ro(EMIMPU_APC_OFF(24, 0), &r24_apc0)) {
		dev_err(dev, "p1b_s2: ABORT failed to verify EMI_MPU region 24\n");
		ret = -EIO;
		goto cleanup;
	}
	r24_start = ((u64)r24_sa << 16) + EMIMPU_DRAM_OFFSET;
	r24_end = (((u64)r24_ea << 16) + EMIMPU_DRAM_OFFSET) | 0xffffULL;
	dev_info(dev, "p1b_s2: pre-flight emimpu r=24 [0x%09llx..0x%09llx] apc0=0x%08x D0=%u D1=%u\n",
		 (unsigned long long)r24_start, (unsigned long long)r24_end,
		 r24_apc0, r24_apc0 & 0x7U, (r24_apc0 >> 3) & 0x7U);
	if (r24_start > MD_SMEM_NCACHE_EXPECTED_ADDR ||
	    r24_end < (MD_SMEM_NCACHE_EXPECTED_ADDR + SZ_64K - 1) ||
	    (r24_apc0 & 0x7U) != 0) {
		dev_err(dev, "p1b_s2: ABORT EMI_MPU r=24 does not grant AP(D0) RW on 0x72000000\n");
		ret = -EACCES;
		goto cleanup;
	}

	md1_cfg = ioremap(MD1_CFG_BASE_PHYS, MD1_CFG_SIZE);
	cen_emi = ioremap(CEN_EMI_BASE_PHYS, CEN_EMI_SIZE);
	smem_nc = memremap(MD_SMEM_NCACHE_EXPECTED_ADDR, SZ_64K, MEMREMAP_WC);
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	sram_snap = kcalloc(APCCIF_SRAM_WORDS, sizeof(u32), GFP_KERNEL);
	if (!md1_cfg || !cen_emi || !smem_nc || !ctx || !sram_snap) {
		ret = -ENOMEM;
		goto cleanup;
	}

	ctx->dev = dev;
	ctx->ap_ccif0 = ap_ccif0;
	init_completion(&ctx->ev_comp);
	atomic_set(&ctx->ccif_rx_mask, 0);
	atomic_set(&ctx->ccif_ex_mask, 0);
	atomic_set(&ctx->ccif0_irq_cnt, 0);
	atomic_set(&ctx->ccif0_ex_irq_cnt, 0);
	atomic_set(&ctx->wdt_irq_cnt, 0);

	p1b_s2_dump_emi_mpu_status(dev, cen_emi, "pre");
	p1b_s2_read_boot_stats(md1_cfg, &stats0, &stats1);
	dev_info(dev, "p1b_s2: pre-flight BOOT_STATS0=0x%08x BOOT_STATS1=0x%08x\n",
		 stats0, stats1);

	/* Step 2: Prepare SMEM debug/DBM sub-regions, clocks, CCIF0, CLDMA, IRQs */
	memset(smem_nc, 0, SZ_64K);
	{
		u32 *dbm = (u32 *)((u8 *)smem_nc + MD_SMEM_DBM_OFF);

		dbm[0] = MD_SMEM_DBM_GUARD_MAGIC;
		dbm[1] = MD_SMEM_DBM_GUARD_MAGIC;
		dbm[2 + MD_SMEM_DBM_DATA_SIZE / sizeof(u32)] = MD_SMEM_DBM_GUARD_MAGIC;
		dbm[3 + MD_SMEM_DBM_DATA_SIZE / sizeof(u32)] = MD_SMEM_DBM_GUARD_MAGIC;
		wmb();
	}
	dev_info(dev, "p1b_s2: cleared md-smem-ncache[0..64K] + initialized DBM guards at +0x%x\n",
		 MD_SMEM_DBM_OFF);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(clk_names), clks);
	if (ret) {
		dev_err(dev, "p1b_s2: clk_bulk_prepare_enable failed: %d\n", ret);
		goto cleanup;
	}
	clks_enabled = true;

	p1b_s2_reset_ccif0_hw(rst_ccif, ap_ccif0, md_ccif0, true);

	reset_control_assert(rst_cldma_ao);
	udelay(10);
	reset_control_deassert(rst_cldma_ao);
	reset_control_assert(rst_cldma_pd);
	udelay(10);
	reset_control_deassert(rst_cldma_pd);
	regmap_set_bits(infracfg, INFRA_CLDMA_CTRL_REG, INFRA_CLDMA_IP_BUSY_MASK);
	dev_info(dev, "p1b_s2: CCIF0+CLDMA reset complete (cldma_ao[0x0]=0x%08x cldma_pd[0x860]=0x%08x ap_ccif0 CON=0x%x BUSY=0x%x RCHNUM=0x%x)\n",
		 readl(cldma_ao + 0x000), readl(cldma_pd + 0x860),
		 readl(ap_ccif0 + APCCIF_CON), readl(ap_ccif0 + APCCIF_BUSY),
		 readl(ap_ccif0 + APCCIF_RCHNUM));

	ret = request_irq(irq_ccif0, p1b_s2_ccif0_isr, 0, "p1b-s2-ccif0", ctx);
	if (ret) {
		dev_err(dev, "p1b_s2: request_irq(ap-ccif0=%d) failed: %d\n",
			irq_ccif0, ret);
		goto cleanup;
	}
	irq_ccif0_req = true;

	ret = request_irq(irq_ccif0_ex, p1b_s2_ccif0_ex_isr, 0,
			  "p1b-s2-ccif0-ex", ctx);
	if (ret) {
		dev_err(dev, "p1b_s2: request_irq(ap-ccif0-ex=%d) failed: %d\n",
			irq_ccif0_ex, ret);
		goto cleanup;
	}
	irq_ccif0_ex_req = true;

	ret = request_irq(irq_md_wdt, p1b_s2_md_wdt_isr, 0, "p1b-s2-md-wdt", ctx);
	if (ret) {
		dev_err(dev, "p1b_s2: request_irq(md-wdt=%d) failed: %d\n",
			irq_md_wdt, ret);
		goto cleanup;
	}
	irq_md_wdt_req = true;

	/* Step 3: Stock-verified md_cd_power_on() */
	regmap_read(topckgen, TOPCKGEN_CLK_MODE, &topckgen_orig);
	regmap_clear_bits(topckgen, TOPCKGEN_CLK_MODE, BIT(8) | BIT(9));
	topckgen_cleared = true;
	regmap_read(topckgen, TOPCKGEN_CLK_MODE, &val);
	dev_info(dev, "p1b_s2: TOPCKGEN[0x0] 0x%08x -> 0x%08x\n",
		 topckgen_orig, val);

	if (vmodem) {
		ret = regulator_enable(vmodem);
		if (ret) {
			dev_err(dev, "p1b_s2: vmodem enable failed: %d\n", ret);
			goto cleanup;
		}
		vmodem_enabled = true;
		dev_info(dev, "p1b_s2: vmodem enabled=%d voltage_uv=%d\n",
			 regulator_is_enabled(vmodem), regulator_get_voltage(vmodem));
	}

	if (pmic_rm) {
		regmap_update_bits(pmic_rm, MT6358_DCXO_CW23, BIT(0), 0);
		if (!regmap_read(pmic_rm, MT6358_DCXO_CW23, &dcxo_cw23))
			dev_info(dev, "p1b_s2: DCXO_CW23=0x%04x bb_lpm_cel=%u\n",
				 dcxo_cw23, !!(dcxo_cw23 & BIT(0)));
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "p1b_s2: MD1 PD power-on failed: %d\n", ret);
		goto cleanup;
	}
	md1_powered = true;
	regmap_read(scpsys, SPM_PWR_STATUS, &pwr_sta);
	regmap_read(scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);
	regmap_read(scpsys, SPM_MD1_PWR_CON, &md1_pwr_con);
	dev_info(dev, "p1b_s2: MD1 PD ON pwr_sta=(0x%08x,0x%08x) md1_pwr_con=0x%08x\n",
		 pwr_sta, pwr_sta2, md1_pwr_con);

	ret = p1b_s2_pre_access_md_reg(dev, infracfg);
	if (ret) {
		dev_err(dev, "p1b_s2: pre_access_md_reg failed: %d\n", ret);
		goto cleanup;
	}

	regmap_update_bits(infracfg, INFRA_AO_MD_SRCCLKENA, 0xffU, 0x21U);
	regmap_read(infracfg, INFRA_AO_MD_SRCCLKENA, &val);
	dev_info(dev, "p1b_s2: INFRA_AO[0xf0c] MD_SRCCLKENA=0x%08x\n", val);

	/* Map MD-side registers ONLY while MD1 is ON and PERI2MD_PROT is clear */
	md_pll = ioremap(MDTOP_PLLMIXED_PHYS, MDTOP_REG_SIZE);
	md_clksw = ioremap(MDTOP_CLKSW_PHYS, MDTOP_REG_SIZE);
	md_rgu = ioremap(MD_RGU_BASE_PHYS, MD_RGU_SIZE);
	md_boot_page = ioremap(MD_BOOT_VECTOR_PAGE_PHYS, SZ_4K);
	if (!md_pll || !md_clksw || !md_rgu || !md_boot_page) {
		ret = -ENOMEM;
		goto cleanup;
	}

	ret = p1b_s2_md1_pll_init(dev, apmixed, md_pll, md_clksw);
	if (ret)
		goto cleanup;

	writel(WDT_MD_MODE_KEY, md_rgu + WDT_MD_MODE_OFF);
	dev_info(dev, "p1b_s2: MD_RGU WDT disabled (reg=0x%08x)\n",
		 readl(md_rgu + WDT_MD_MODE_OFF));

	/* Step 4: Stock-verified md_cd_let_md_go() */
	start_jiffies = jiffies;
	writel(1, md_boot_page + MD_BOOT_VECTOR_EN_OFF);
	val = readl(md_boot_page + MD_BOOT_VECTOR_EN_OFF);
	md_let_go_done = true;
	dev_info(dev, "p1b_s2: MD_BOOT_VECTOR_EN[0x20000024]=0x%08x (MD1 released!)\n",
		 val);

	/* Immediately unmap all 0x20xxxxxx MD regs before setting PERI2MD_PROT */
	iounmap(md_boot_page);
	md_boot_page = NULL;
	iounmap(md_rgu);
	md_rgu = NULL;
	iounmap(md_clksw);
	md_clksw = NULL;
	iounmap(md_pll);
	md_pll = NULL;

	ret = p1b_s2_post_access_md_reg(dev, infracfg);
	if (ret) {
		dev_err(dev, "p1b_s2: post_access_md_reg failed: %d\n", ret);
		goto dump_and_cleanup;
	}

	/* Step 5: Bounded observation loop for BOOT_STATS0/1 & AP_CCIF0 HS1 */
	deadline = start_jiffies + msecs_to_jiffies(timeout_ms);

	while (time_before(jiffies, deadline)) {
		u32 rx_mask, ex_mask, wdt_cnt, live_rchnum;
		unsigned int elapsed_ms;

		wait_for_completion_timeout(&ctx->ev_comp, msecs_to_jiffies(50));
		elapsed_ms = jiffies_to_msecs(jiffies - start_jiffies);

		p1b_s2_read_boot_stats(md1_cfg, &stats0, &stats1);
		if (stats0 != prev_s0 || stats1 != prev_s1) {
			dev_info(dev, "p1b_s2: +%ums BOOT_STATS0=0x%08x BOOT_STATS1=0x%08x\n",
				 elapsed_ms, stats0, stats1);
			prev_s0 = stats0;
			prev_s1 = stats1;
		}

		/* Direct poll fallback in case an IRQ was masked or missed */
		live_rchnum = readl(ap_ccif0 + APCCIF_RCHNUM);
		if (live_rchnum) {
			atomic_or(live_rchnum, &ctx->ccif_rx_mask);
			writel(live_rchnum, ap_ccif0 + APCCIF_ACK);
		}

		rx_mask = atomic_read(&ctx->ccif_rx_mask);
		ex_mask = atomic_read(&ctx->ccif_ex_mask);
		wdt_cnt = atomic_read(&ctx->wdt_irq_cnt);

		if (rx_mask & BIT(CCIF_D2H_SRAM_BIT)) {
			hs1_received = true;
			dev_info(dev, "p1b_s2: +%ums AP_CCIF0 HS1 D2H_SRAM received! (rx_mask=0x%08x ex_mask=0x%08x)\n",
				 elapsed_ms, rx_mask, ex_mask);
			for (i = 0; i < APCCIF_SRAM_WORDS; i++)
				sram_snap[i] = readl(ap_ccif0 + APCCIF_CHDATA +
						     i * sizeof(u32));
			p1b_s2_decode_hs1(dev, sram_snap);
			print_hex_dump(KERN_INFO, "rmx3171_md1_probe: hs1_sram_head: ",
				       DUMP_PREFIX_OFFSET, 16, 4,
				       sram_snap, 128, true);
			break;
		}

		if (wdt_cnt || (rx_mask & BIT(CCIF_D2H_EX_INIT_BIT))) {
			early_fault = true;
			dev_warn(dev, "p1b_s2: +%ums early MD fault/WDT (wdt=%u rx_mask=0x%08x ex_mask=0x%08x)\n",
				 elapsed_ms, wdt_cnt, rx_mask, ex_mask);
			break;
		}
	}

dump_and_cleanup:
	/* Diagnostic snapshot on BOTH pass and timeout/exception */
	p1b_s2_read_boot_stats(md1_cfg, &stats0, &stats1);
	regmap_read(scpsys, SPM_PCM_REG13_DATA, &r13);
	regmap_read(scpsys, SPM_AP_MDSRC_REQ, &mdsrc);
	regmap_read(scpsys, SPM_PWR_STATUS, &pwr_sta);
	regmap_read(scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);

	dev_info(dev, "p1b_s2: final verdict=%s elapsed=%ums BOOT_STATS=(0x%08x,0x%08x)\n",
		 hs1_received ? "HS1_PASS" :
		 (early_fault ? "EARLY_MD_FAULT" : "TIMEOUT_NO_HS1"),
		 md_let_go_done ? jiffies_to_msecs(jiffies - start_jiffies) : 0,
		 stats0, stats1);
	dev_info(dev, "p1b_s2: SPM PCM_REG13=0x%08x(apsrc=%u sleep_n=%u) AP_MDSRC_REQ=0x%08x pwr_sta=(0x%08x,0x%08x)\n",
		 r13, !!(r13 & BIT(3)), !!(r13 & BIT(14)), mdsrc, pwr_sta, pwr_sta2);
	dev_info(dev, "p1b_s2: IRQs ccif0=%d ccif0_ex=%d wdt=%d rx_mask=0x%08x ex_mask=0x%08x\n",
		 atomic_read(&ctx->ccif0_irq_cnt),
		 atomic_read(&ctx->ccif0_ex_irq_cnt),
		 atomic_read(&ctx->wdt_irq_cnt),
		 atomic_read(&ctx->ccif_rx_mask),
		 atomic_read(&ctx->ccif_ex_mask));
	dev_info(dev, "p1b_s2: AP_CCIF0 CON=0x%x BUSY=0x%x START=0x%x RCHNUM=0x%x ACK=0x%x\n",
		 readl(ap_ccif0 + APCCIF_CON), readl(ap_ccif0 + APCCIF_BUSY),
		 readl(ap_ccif0 + APCCIF_START), readl(ap_ccif0 + APCCIF_RCHNUM),
		 readl(ap_ccif0 + APCCIF_ACK));
	dev_info(dev, "p1b_s2: MD_CCIF0 CON=0x%x BUSY=0x%x START=0x%x RCHNUM=0x%x ACK=0x%x\n",
		 readl(md_ccif0 + APCCIF_CON), readl(md_ccif0 + APCCIF_BUSY),
		 readl(md_ccif0 + APCCIF_START), readl(md_ccif0 + APCCIF_RCHNUM),
		 readl(md_ccif0 + APCCIF_ACK));
	p1b_s2_dump_emi_mpu_status(dev, cen_emi, "post");

	/* Snapshot CCIF0 SRAM head (if not dumped on HS1) + tail bootup trace */
	for (i = 0; i < APCCIF_SRAM_WORDS; i++)
		sram_snap[i] = readl(ap_ccif0 + APCCIF_CHDATA + i * sizeof(u32));
	if (!hs1_received)
		print_hex_dump(KERN_INFO, "rmx3171_md1_probe: ccif_sram_head: ",
			       DUMP_PREFIX_OFFSET, 16, 4, sram_snap, 64, true);
	print_hex_dump(KERN_INFO, "rmx3171_md1_probe: ccif_sram_tail: ",
		       DUMP_PREFIX_OFFSET, 16, 4,
		       (const u8 *)sram_snap + APCCIF_SRAM_SIZE - 80, 80, true);

	/* Snapshot non-cacheable SMEM debug headers (MDCCCI_DBG & MDSS_DBG) */
	print_hex_dump(KERN_INFO, "rmx3171_md1_probe: smem_mdccci_dbg: ",
		       DUMP_PREFIX_OFFSET, 16, 4,
		       (const u8 *)smem_nc + MD_SMEM_MDCCCI_DBG_OFF, 64, true);
	print_hex_dump(KERN_INFO, "rmx3171_md1_probe: smem_mdss_dbg: ",
		       DUMP_PREFIX_OFFSET, 16, 4,
		       (const u8 *)smem_nc + MD_SMEM_MDSS_DBG_OFF, 64, true);

cleanup:
	/* Step 6: Stock-matched teardown back to md1 off-0 */
	if (irq_md_wdt_req)
		free_irq(irq_md_wdt, ctx);
	if (irq_ccif0_ex_req)
		free_irq(irq_ccif0_ex, ctx);
	if (irq_ccif0_req)
		free_irq(irq_ccif0, ctx);

	if (md_boot_page)
		iounmap(md_boot_page);
	if (md_rgu)
		iounmap(md_rgu);
	if (md_clksw)
		iounmap(md_clksw);
	if (md_pll)
		iounmap(md_pll);

	if (md1_powered) {
		put_ret = pm_runtime_put_sync(dev);
		regmap_read(scpsys, SPM_PWR_STATUS, &pwr_sta);
		regmap_read(scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);
		dev_info(dev, "p1b_s2: teardown MD1 PD put_sync ret=%d suspended=%d pwr_sta=(0x%08x,0x%08x) md1_off=%u\n",
			 put_ret, pm_runtime_status_suspended(dev),
			 pwr_sta, pwr_sta2,
			 !((pwr_sta | pwr_sta2) & BIT(0)));
		if (put_ret || ((pwr_sta | pwr_sta2) & BIT(0)))
			dev_warn(dev, "p1b_s2: MD1 PD did not reach off-0 cleanly; cold reboot recommended\n");
		regmap_update_bits(infracfg, INFRA_AO_MD_SRCCLKENA, 0xffU, 0x0U);
		regmap_clear_bits(infracfg, INFRA_AP2MD_DUMMY_REG, INFRA_AP2MD_DUMMY_BIT);
	}

	if (clks_enabled) {
		p1b_s2_reset_ccif0_hw(rst_ccif, ap_ccif0, md_ccif0, false);
		clk_bulk_disable_unprepare(ARRAY_SIZE(clk_names), clks);
	}

	if (vmodem_enabled)
		regulator_disable(vmodem);

	if (topckgen_cleared) {
		regmap_update_bits(topckgen, TOPCKGEN_CLK_MODE,
				   BIT(8) | BIT(9), topckgen_orig);
		regmap_read(topckgen, TOPCKGEN_CLK_MODE, &val);
		dev_info(dev, "p1b_s2: restored TOPCKGEN[0x0]=0x%08x\n", val);
	}

	kfree(sram_snap);
	kfree(ctx);
	if (smem_nc)
		memunmap(smem_nc);
	if (cen_emi)
		iounmap(cen_emi);
	if (md1_cfg)
		iounmap(md1_cfg);
	if (pmic_pdev)
		put_device(&pmic_pdev->dev);

	/*
	 * On non-zero probe return the driver core skips .remove(), so balance
	 * pm_runtime_enable() here before returning.
	 */
	if (ret)
		pm_runtime_disable(dev);

	return ret;

err_pm_disable:
	pm_runtime_disable(dev);
	return ret;
}

static int rmx3171_md1_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *cldma_ao, *ap_ccif0;
	struct clk *clk_cldma, *clk_ccif_ap, *clk_ccif_md;
	int ret;

	if (test_p1b_s2)
		return run_stage5_p1b_s2(pdev);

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
	dev_info(&pdev->dev, "unbound cleanly\n");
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

	pr_info("loaded (test_tags=%d test_smc=%d test_pd=%d test_p1b_ro=%d test_p1b_s2=%d)\n",
		test_tags, test_smc, test_pd, test_p1b_ro, test_p1b_s2);

	if (!test_tags && !test_smc && !test_pd && !test_p1b_ro && !test_p1b_s2) {
		pr_info("idle load (all test_* params 0); nothing executed\n");
		return 0;
	}

	if (test_pd && test_p1b_s2) {
		pr_err("test_pd and test_p1b_s2 are mutually exclusive; run one stage at a time\n");
		return -EINVAL;
	}

	if (test_tags) {
		ret = run_stage1_tags();
		if (ret)
			pr_warn("stage1 finished with ret=%d\n", ret);
	}

	if (test_smc)
		run_stage2_smc();

	if (test_p1b_ro)
		run_stage4_p1b_ro();

	if (test_pd || test_p1b_s2) {
		ret = platform_driver_register(&rmx3171_md1_pd_driver);
		if (ret) {
			pr_err("stage%u: platform_driver_register failed: %d\n",
			       test_p1b_s2 ? 5U : 3U, ret);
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
