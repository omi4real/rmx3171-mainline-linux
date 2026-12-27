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
#define SPM_AP_MDSRC_REQ		0x430

#define MT6358_DCXO_CW23		0x07be
#define MT6358_BUCK_VMODEM_DBG0		0x159e
#define MT6358_BUCK_VMODEM_ELR0		0x15a6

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

	pr_info("loaded (test_tags=%d test_smc=%d test_pd=%d test_p1b_ro=%d)\n",
		test_tags, test_smc, test_pd, test_p1b_ro);

	if (!test_tags && !test_smc && !test_pd && !test_p1b_ro) {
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

	if (test_p1b_ro)
		run_stage4_p1b_ro();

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
