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
#include <linux/firmware.h>
#include <linux/freezer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/printk.h>
#include <linux/random.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/time.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/wwan.h>

#include "rmx3171_md1_aud.h"
#include "rmx3171_md1_cldma.h"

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
#define SPM_POWERON_CONFIG_EN		0x000
#define SPM_PROJECT_CODE		(0x0b16U << 16)
#define SPM_BCLK_CG_EN			BIT(0)
#define SPM_MD_BCLK_CG_EN		BIT(1)
#define SPM_PCM_REG13_DATA		0x134
#define SPM_PWR_STATUS			0x180
#define SPM_PWR_STATUS_2ND		0x184
#define SPM_MD1_PWR_CON			0x320
#define SPM_AP_MDSRC_REQ		0x430

#define SLEEP_REG_MD_BASE_PHYS		0x1000f000ULL
#define SLEEP_REG_MD_SIZE		0x1000UL
#define SLEEP_REG_MD_VMODEM_CMD(n)	((n) * 4U) /* MD_SPM_DVFS_CMD16..19 */

#define MT6358_RTC_SPAR0		0x05b8
#define MT6358_RTC_XTAL_EXIST_BIT	BIT(6)
#define MT6358_DCXO_CW23		0x07be
#define MT6358_BUCK_VMODEM_DBG0		0x159e
#define MT6358_BUCK_VMODEM_ELR0		0x15a6
#define MT6358_LDO_VSIM1_CON0		0x1d48
#define MT6358_LDO_VSIM2_CON0		0x1d5c
#define MT6358_VMODEM_BOOT_UV		750000
#define MT6358_VMODEM_MIN_SAFE_UV	700000
#define MT6358_VMODEM_BOOT_VOSEL	0x28U /* 500000 + 0x28 * 6250 = 750000 uV */

/* Phase 1B Step 2/3 MD1 bring-up, AP_CCIF0 HS1/HS2, RPC & FS constants (verified stock 4.14) */
#define MD_SMEM_NCACHE_EXPECTED_ADDR	0x72000000ULL
#define MD_SMEM_NCACHE_MIN_SIZE		0x100000ULL
#define MD_SMEM_NCACHE_EXPECTED_SIZE	0x00170000U
#define MD_SMEM_NCACHE_MD_BASE		0x40000000U
#define MD_SMEM_CACHE_EXPECTED_ADDR	0x78000000ULL
#define MD_SMEM_CACHE_EXPECTED_SIZE	0x01600000U
#define MD_SMEM_CACHE_MD_BASE		0x4e000000U

#define MD_SMEM_MDCCCI_DBG_OFF		0x0000U
#define MD_SMEM_MDCCCI_DBG_SIZE		0x01d0U
#define MD_SMEM_MDSS_DBG_OFF		0x0800U
#define MD_SMEM_MDSS_DBG_SIZE		0x2800U
#define MD_SMEM_MDSS_DBG_MD_PA		0x40000800U
#define MD_SMEM_EMM_C0_TRACE_OFF	0x2400U
#define MD_SMEM_EMM_C1_TRACE_OFF	0x2700U
#define MD_SMEM_EMM_TRACE_ENTRIES	96U /* 96 * 8B = 0x300 */
#define MD_SMEM_EX_LOG_OFF		0x3000U
#define MD_SMEM_EX_LOG_SIZE		0x8000U
#define MD_SMEM_EX_LOG_SENTINEL0	0x62939487U
#define MD_SMEM_EX_LOG_SENTINEL1	0xdead6293U
#define MD_SMEM_RUNTIME_DATA_OFF	0x0000e800U
#define MD_SMEM_AP_RUNTIME_SIZE		0x0800U
#define MD_SMEM_MD_RUNTIME_OFF		0x0000f000U
#define MD_SMEM_MD_RUNTIME_SIZE		0x0800U
#define MD_SMEM_DBM_GUARD_SIZE		8U
#define MD_SMEM_DBM_DATA_SIZE		160U
#define MD_SMEM_DBM_TOTAL_SIZE		(MD_SMEM_DBM_DATA_SIZE + MD_SMEM_DBM_GUARD_SIZE * 2)
#define MD_SMEM_DBM_OFF			(SZ_64K - MD_SMEM_DBM_TOTAL_SIZE)
#define MD_SMEM_DBM_GUARD_MAGIC		0x44444444U

#define MD_SMEM_USER16_OFF		0x00010000U
#define MD_SMEM_USER16_SIZE		0x00008000U
#define MD_SMEM_CCB_CTRL_OFF		0x00018000U
#define MD_SMEM_CCB_CTRL_SIZE		0x00001000U
#define MD_SMEM_NETD_OFF		0x00019000U
#define MD_SMEM_NETD_SIZE		0x00001000U
#define MD_SMEM_USB_OFF			0x0001a000U
#define MD_SMEM_USB_SIZE		0x00001000U
#define MD_SMEM_AUDIO_OFF		0x0001b000U
#define MD_SMEM_AUDIO_SIZE		0x0000d000U
#define MD_SMEM_CCISM_MCU_OFF		0x00028000U
#define MD_SMEM_CCISM_MCU_SPAN		0x000b0140U
#define MD_SMEM_CCISM_MCU_EXP_OFF	0x000dc400U
#define MD_SMEM_CCISM_MCU_EXP_SIZE	0x0001e400U
#define MD_SMEM_CCISM_MCU_EXP_SPAN	0x0001e140U
#define MD_SMEM_NCACHE_ACTIVE_END	SZ_1M /* 0x00100000: page-aligned, below RAW_DFD */

#define MD_IMG_RAW_SIZE_FALLBACK	0x0192ed00U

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
#define APCCIF_SRAM_TX_HDR_OFF		0x0f0U
#define APCCIF_SRAM_TX_DATA_OFF		0x100U
#define APCCIF_TRACE_MAGIC		0x7274626eU /* "nbtr" */

#define CCIF_RINGQ_COUNT		8U
#define CCIF_D2H_SRAM_BIT		15U
#define CCIF_H2D_SRAM_CH		15U
#define CCIF_D2H_EX_INIT_BIT		16U
#define CCIF_D2H_SEQ_ERR_BIT		21U
#define CCIF_IRQ_SPURIOUS_LIMIT		128
#define CCIF_IRQ_TOTAL_LIMIT		65536
#define CCIF_DOORBELL_TIMEOUT_US	50000U

#define CCIF_RB_HEAD_GUARD		0xee0000eeU
#define CCIF_RB_TAIL_GUARD		0xff0000ffU
#define CCIF_PKG_HEAD_MAGIC		0xaabbaabbU
#define CCIF_PKG_TAIL_MAGIC		0xccddeeffU

#define CCCI_CH_CONTROL_RX		0U
#define CCCI_CH_CONTROL_TX		1U
#define CCCI_CH_SYSTEM_RX		2U
#define CCCI_CH_SYSTEM_TX		3U
#define CCCI_CH_AUD_RX			4U
#define CCCI_CH_AUD_TX			5U
#define CCCI_CH_MD_LOG_RX		6U
#define CCCI_CH_AT_RX			10U
#define CCCI_CH_AT_TX			12U
#define CCCI_CH_FS_RX			14U
#define CCCI_CH_FS_TX			15U
#define CCCI_CH_RPC_RX			32U
#define CCCI_CH_RPC_TX			33U
#define CCCI_CH_IPC_RX			34U
#define CCCI_CH_MD_LOG_DATA_RX		42U
#define CCCI_CH_POLL_RX			67U
#define CCCI_CH_STATUS_TX		68U
#define CCCI_CH_MAX			198U

#define CCCI_SYS_MSG_GET_BATT		0x00000105U

#define CCCI_MAGIC_NUM			0xffffffffU
#define MD_INIT_START_BOOT		0x00000000U
#define MD_EX_MSG_ID			0x00000004U
#define MD_INIT_CHK_ID			0x5555ffffU
#define MD_FEATURE_QUERY_PATTERN	0x49434343U /* MD -> AP: LE "CCCI" */
#define AP_FEATURE_QUERY_PATTERN	0x43434349U /* AP -> MD: LE "ICCC" (byte-reversed) */
#define MD_FEATURE_COUNT		64U
#define MD_DL_MTU_STOCK			0x00000df0U
#define MD_UBIN_WMID_TYPE12		0x0000003fU

#define CCCI_RPC_MAX_PKT_SIZE		2048U
#define CCCI_RPC_MAX_PARAS		6U
#define CCCI_RPC_REPLY_MASK		0xffff0000U

#define CCCI_FS_MAX_PORTS		5U
#define CCCI_FS_MAX_CHUNK_DATA		3456U
#define CCCI_FS_CHUNK_HDR_LEN		20U
#define CCCI_FS_MAX_STREAM_LEN		16584U
#define CCCI_FS_MORE_CHUNKS_BIT		BIT(31)
#define CCCI_FS_REPLY_MASK		0xffff0000U

#define MD_FS_NO_ERROR			0
#define MD_FS_ERROR_RESERVED		(-1)
#define MD_FS_PARAM_ERROR		(-2)
#define MD_FS_INVALID_HANDLE		(-6)
#define MD_FS_FILE_NOT_FOUND		(-9)
#define MD_FS_NO_MORE_FILES		(-18)
#define MD_FS_PATH_NOT_FOUND		(-19)
#define MD_FS_FILE_EXISTS		(-36)
#define MD_FS_TOO_MANY_FILES		(-14)
#define MD_FS_DISK_FULL			(-13)
#define MD_FS_ATTR_DIR			0x10U
#define MD_FS_ATTR_ARCHIVE		0x20U

/* Verified from md1rom MIPS16e2 LUI/ADDIU FS_Open call sites */
#define MD_FS_OPEN_READ_ONLY		0x00000100U
#define MD_FS_OPEN_DIR			0x00000800U
#define MD_FS_OPEN_CREATE		0x00010000U
#define MD_FS_OPEN_CREATE_ALWAYS	0x00020000U
#define MD_FS_CMPT_OP_OPEN		BIT(0)
#define MD_FS_CMPT_OP_GETFILESIZE	BIT(1)
#define MD_FS_CMPT_OP_SEEK		BIT(2)
#define MD_FS_CMPT_OP_READ		BIT(3)
#define MD_FS_CMPT_OP_CLOSE		BIT(4)

#define MD_FS_FILE_TYPE			0x00000004U
#define MD_FS_DIR_TYPE			0x00000008U
#define MD_FS_RECURSIVE_TYPE		0x00000010U

#define SHADOW_FS_ROOT_DIR_COUNT	3U /* Z:\, X:\, Y:\ */
#define SHADOW_FS_MAX_DIRS		128U
#define SHADOW_FS_MAX_FILES		1024U
#define SHADOW_FS_MAX_FDS		64U
#define SHADOW_FS_MAX_FINDS		16U
#define SHADOW_FS_MAX_PATH		256U
#define SHADOW_FS_DOS_ENTRY_LEN		52U
#define SHADOW_FS_MAX_FILE_SIZE		(512U * 1024U)
#define SHADOW_FS_MAX_TOTAL_BYTES	(12U * 1024U * 1024U)
#define SHADOW_FS_VERBOSE_LOG_LIMIT	128U
#define CCIF_RB_TX_WAIT_MS		200U

#define RMXNVRAM_FW_NAME		"rmx3171-md1-nvram.bin"
#define RMXNVRAM_MAGIC			"RMXNVRAM"
#define RMXNVRAM_MAGIC_LEN		8U
#define RMXNVRAM_VERSION		1U
#define RMXNVRAM_HDR_LEN		16U
#define RMXNVRAM_ENTRY_HDR_LEN		8U
#define RMXNVRAM_MAX_ENTRIES		SHADOW_FS_MAX_FILES
#define RMXNVRAM_MAX_PATH_LEN		255U

#define P1B_S2_BUS_PROT_TIMEOUT_US	100000U
#define P1B_S2_PLL_POLL_LOOPS		100U
#define P1B_S2_HS1_DEFAULT_MS		10000U
#define P1B_S2_HS1_MIN_MS		500U
#define P1B_S2_HS1_MAX_MS		30000U
#define P1B_S3_HS2_DEFAULT_MS		30000U
#define P1B_S3_HS2_MIN_MS		2000U
#define P1B_S3_HS2_MAX_MS		60000U
#define P2_AT_SETTLE_MS			1500U
#define P2_AT_CMD_TIMEOUT_MS		2500U
#define P2_AT_POST_OK_DRAIN_MS		150U
#define P2_AT_FINAL_DRAIN_MS		300U
#define CCCI_STATUS_POLL_INTERVAL_MS	15000U
#define CCIF_WAKE_EVENT_MS		2000U
#define CCIF_AT_URC_WAKE_EVENT_MS	5000U
#define WWAN_AT_FRAG_LEN		3568U
#define WWAN_AT_EARLY_RXQ_MAX		64U
#define PERSIST_OTHER_LOG_LIMIT		32U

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

struct ccci_header {
	__le32 data[2];
	__le32 channel;
	__le32 reserved;
} __packed;

static_assert(sizeof(struct ccci_header) == 16);

struct ap_query_md_feature_v2 {
	__le32 head_pattern;
	u8 feature_set[MD_FEATURE_COUNT];
	__le32 share_memory_support;
	__le32 ap_runtime_data_addr;
	__le32 ap_runtime_data_size;
	__le32 md_runtime_data_addr;
	__le32 md_runtime_data_size;
	__le32 noncache_mpu_start;
	__le32 noncache_mpu_size;
	__le32 cache_mpu_start;
	__le32 cache_mpu_size;
	__le32 reserved_mpu[12];
	__le32 tail_pattern;
} __packed;

static_assert(offsetof(struct ap_query_md_feature_v2, tail_pattern) == 0x98);
static_assert(sizeof(struct ap_query_md_feature_v2) == 0x9c);

struct ccci_runtime_feature {
	u8 feature_id;
	u8 support_info;
	u8 reserved[2];
	__le32 data_len;
} __packed;

static_assert(sizeof(struct ccci_runtime_feature) == 8);

struct ccci_rb_ctrl {
	__le32 read;
	__le32 write;
	__le32 length;
} __packed;

struct ccci_ringbuf {
	struct ccci_rb_ctrl rx_control;
	struct ccci_rb_ctrl tx_control;
	u8 buffer[];
} __packed;

static_assert(sizeof(struct ccci_ringbuf) == 24);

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

static bool test_p1b_s3;
module_param(test_p1b_s3, bool, 0444);
MODULE_PARM_DESC(test_p1b_s3, "Stage 6: Phase 1B Step 3 AP Runtime Data, CCIF0 RPC/FS stub & HS2 test (SIM-less, zero eMMC)");

static bool test_p2_at;
module_param(test_p2_at, bool, 0444);
MODULE_PARM_DESC(test_p2_at, "Stage 7: Phase 2A post-HS2 read-only AT smoke test on Q5 ch 12/10 (SIM-less, zero eMMC)");

static bool persist_wwan_at;
module_param(persist_wwan_at, bool, 0444);
MODULE_PARM_DESC(persist_wwan_at, "Stage 8: Phase 2B persistent /dev/wwan0at0 (Q5 ch 12/10) with background CCIF0 loop (SIM-less, zero eMMC)");

static bool enable_cldma;
module_param(enable_cldma, bool, 0444);
MODULE_PARM_DESC(enable_cldma, "Phase 3: opt-in CLDMA HIF=0 data rings and WWAN raw-IP netdevs (active only with persist_wwan_at=1)");

static bool enable_aud;
module_param(enable_aud, bool, 0444);
MODULE_PARM_DESC(enable_aud, "Opt-in /dev/rmx3171_ccci_aud transport (Q0 TX ch 5 / RX ch 4 + bounded SMEM_USER_RAW_AUDIO mmap; active only with persist_wwan_at=1)");

static bool nvram_seed;
module_param(nvram_seed, bool, 0444);
MODULE_PARM_DESC(nvram_seed, "Pre-seed ephemeral RAM shadow CCCI_FS from firmware rmx3171-md1-nvram.bin before MD1 boot (fail-closed, zero eMMC writes)");

static unsigned int p1b_s2_timeout_ms = P1B_S2_HS1_DEFAULT_MS;
module_param(p1b_s2_timeout_ms, uint, 0444);
MODULE_PARM_DESC(p1b_s2_timeout_ms, "Stage 5/6/8 HS1 polling timeout in ms (500..30000, default 10000)");

static unsigned int p1b_s3_timeout_ms = P1B_S3_HS2_DEFAULT_MS;
module_param(p1b_s3_timeout_ms, uint, 0444);
MODULE_PARM_DESC(p1b_s3_timeout_ms, "Stage 6/8 HS2 event-loop timeout in ms (2000..60000, default 30000)");

static bool pd_drv_registered;

static const char *const md1_clk_names[] = {
	"cldma-bclk", "ccif-ap", "ccif-md",
	"ccif1-ap", "ccif1-md", "ccif2-ap", "ccif2-md",
};

struct p1b_s2_ctx {
	struct device *dev;
	void __iomem *ap_ccif0;
	struct completion ev_comp;
	atomic_t ccif_rx_mask;
	atomic_t ccif_ex_mask;
	atomic_t ccif0_irq_cnt;
	atomic_t ccif0_spurious_cnt;
	atomic_t ccif0_ex_irq_cnt;
	atomic_t ccif0_ex_spurious_cnt;
	atomic_t wdt_irq_cnt;
	atomic_t wakeup_armed;
	bool irq_unlimited;
};

struct shadow_fs_file {
	bool used;
	char path[SHADOW_FS_MAX_PATH];
	u8 *data;
	u32 size;
	u32 cap;
};

struct shadow_fs_fd {
	bool used;
	int file_idx;
	u32 pos;
	u32 flags;
};

struct shadow_fs_find {
	bool used;
	char dir[SHADOW_FS_MAX_PATH];
	char pattern[SHADOW_FS_MAX_PATH];
	u32 req_attr;
	u32 mask_attr;
	u32 next_idx;
};

struct shadow_fs_reasm {
	bool active;
	u32 fs_op_id;
	u32 len;
	u8 *buf;
};

struct shadow_fs_state {
	char dirs[SHADOW_FS_MAX_DIRS][SHADOW_FS_MAX_PATH];
	bool dir_used[SHADOW_FS_MAX_DIRS];
	struct shadow_fs_file files[SHADOW_FS_MAX_FILES];
	struct shadow_fs_fd fds[SHADOW_FS_MAX_FDS];
	struct shadow_fs_find finds[SHADOW_FS_MAX_FINDS];
	struct shadow_fs_reasm reasm[CCCI_FS_MAX_PORTS];
	u8 find_dos_buf[SHADOW_FS_DOS_ENTRY_LEN];
	u8 find_name_buf[SHADOW_FS_MAX_PATH * 2U];
	u8 *tx_stream;
	u8 *tx_chunk;
	u32 total_bytes;
	u32 req_cnt;
	u32 reply_cnt;
};

struct rmx3171_md1_session {
	struct platform_device *pdev;
	struct device *dev;
	const char *tag;
	phys_addr_t smem_phys;
	size_t smem_res_size;
	size_t smem_map_size;

	struct platform_device *pmic_pdev;
	struct regmap *infracfg;
	struct regmap *topckgen;
	struct regmap *apmixed;
	struct regmap *scpsys;
	struct regmap *pmic_rm;

	struct clk_bulk_data clks[ARRAY_SIZE(md1_clk_names)];
	bool clks_acquired;
	bool clks_enabled;

	struct reset_control *rst_cldma_ao;
	struct reset_control *rst_cldma_pd;
	struct reset_control *rst_ccif;
	struct regulator *vmodem;
	bool vmodem_enabled;

	void __iomem *cldma_ao;
	void __iomem *cldma_pd;
	void __iomem *ap_ccif0;
	void __iomem *md_ccif0;
	void __iomem *md1_cfg;
	void __iomem *cen_emi;
	void __iomem *sleep_reg_md;
	void *smem_nc;
	struct p1b_s2_ctx *ctx;
	u32 *sram_snap;

	int irq_ccif0;
	int irq_ccif0_ex;
	int irq_md_wdt;
	bool irq_ccif0_req;
	bool irq_ccif0_ex_req;
	bool irq_md_wdt_req;

	bool pm_enabled;
	bool topckgen_cleared;
	bool spm_md_bclk_set;
	bool md1_powered;
	bool md_let_go_done;
	bool hs1_received;
	bool hs2_received;
	bool early_fault;
	u32 topckgen_orig;
	u32 spm_cfg_orig;
	unsigned long start_jiffies;
	u32 prev_s0;
	u32 prev_s1;
	u8 md_hs1_features[MD_FEATURE_COUNT];
	u16 tx_seq[CCCI_CH_MAX];
	struct ccci_ringbuf *rb_norm[CCIF_RINGQ_COUNT];
	struct ccci_ringbuf *rb_exp[CCIF_RINGQ_COUNT];
	u32 rpc_req_cnt;
	u32 rpc_reply_cnt;
	u32 other_rx_cnt;
	unsigned int hs2_ms;
	u32 at_tx_cnt;
	u32 at_rx_cnt;
	bool at_cmd_active;
	bool at_cmd_done;
	unsigned long at_cmd_start_jiffies;
	unsigned long at_cmd_done_jiffies;
	struct shadow_fs_state *fs;

	/* Persistent WWAN AT (Stage 8) state & synchronization */
	struct mutex ccif_db_lock; /* Serializes AP_CCIF0 BUSY/TCHNUM writes */
	struct mutex ccif_q0_tx_lock; /* Serializes CCIF0 Q0 TX ringbuffer writes */
	struct mutex at_tx_lock; /* Serializes Q5 AT TX framing and tx_seq[12] */
	spinlock_t at_rx_lock; /* Protects at_port, at_open, at_closing, at_early_rxq */
	struct wwan_port *at_port;
	struct rmx3171_cldma *cldma;
	struct rmx3171_aud *aud;
	struct sk_buff_head at_early_rxq;
	struct task_struct *ccif_thread;
	u8 *rx_buf;
	u8 *at_tx_buf;
	atomic_t kthread_stopping;
	atomic_t reset_poll_timer;
	bool persist_wwan;
	bool wakeup_inited;
	bool irq_ccif0_wake_enabled;
	bool at_open;
	bool at_closing;
	bool status_poll_pending;
	unsigned long status_poll_sent_jiffies;
	u32 status_poll_tx_cnt;
	u32 status_poll_rx_cnt;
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
	u32 lo = ch & 0xffffU;
	int cnt = atomic_inc_return(&ctx->ccif0_irq_cnt);

	if (lo) {
		atomic_set(&ctx->ccif0_spurious_cnt, 0);
		atomic_or(lo, &ctx->ccif_rx_mask);
		writel(lo, ctx->ap_ccif0 + APCCIF_ACK);
		if (atomic_read(&ctx->wakeup_armed) && ctx->dev)
			pm_wakeup_event(ctx->dev, CCIF_WAKE_EVENT_MS);
		complete(&ctx->ev_comp);
	} else {
		if (atomic_inc_return(&ctx->ccif0_spurious_cnt) >=
		    CCIF_IRQ_SPURIOUS_LIMIT)
			disable_irq_nosync(irq);
	}

	if (!ctx->irq_unlimited && cnt >= CCIF_IRQ_TOTAL_LIMIT)
		disable_irq_nosync(irq);

	return IRQ_HANDLED;
}

static irqreturn_t p1b_s2_ccif0_ex_isr(int irq, void *data)
{
	struct p1b_s2_ctx *ctx = data;
	u32 ch = readl(ctx->ap_ccif0 + APCCIF_RCHNUM);
	u32 hi = ch & 0xffff0000U;
	int cnt = atomic_inc_return(&ctx->ccif0_ex_irq_cnt);

	if (hi) {
		atomic_set(&ctx->ccif0_ex_spurious_cnt, 0);
		atomic_or(hi, &ctx->ccif_ex_mask);
		atomic_or(hi, &ctx->ccif_rx_mask);
		writel(hi, ctx->ap_ccif0 + APCCIF_ACK);
		if (atomic_read(&ctx->wakeup_armed) && ctx->dev)
			pm_wakeup_event(ctx->dev, CCIF_WAKE_EVENT_MS);
		complete(&ctx->ev_comp);
	} else {
		if (atomic_inc_return(&ctx->ccif0_ex_spurious_cnt) >=
		    CCIF_IRQ_SPURIOUS_LIMIT)
			disable_irq_nosync(irq);
	}

	if (!ctx->irq_unlimited && cnt >= CCIF_IRQ_TOTAL_LIMIT)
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

static void p1b_s2_decode_hs1(struct device *dev, const char *tag,
			      const u32 *sram)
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
	char fbuf[384];
	int pos = 0;
	u32 i;

	dev_info(dev, "%s: HS1 ccci_hdr d0=0x%08x d1=0x%08x(%s) ch=%u seq=%u assert=%u rsv=0x%08x(%s)\n",
		 tag, d0, d1,
		 d1 == MD_INIT_START_BOOT ? "MD_INIT_START_BOOT" : "OTHER",
		 ch, seq, assert_bit, rsv,
		 rsv == MD_INIT_CHK_ID ? "MD_INIT_CHK_ID" : "MISMATCH");

	dev_info(dev, "%s: HS1 md_query_ap_feature head=0x%08x(%s) tail=0x%08x(%s)\n",
		 tag, head_pat,
		 head_pat == MD_FEATURE_QUERY_PATTERN ? "MD_CCCI" : "BAD",
		 tail_pat,
		 tail_pat == MD_FEATURE_QUERY_PATTERN ? "MD_CCCI" : "BAD");

	fbuf[0] = '\0';
	for (i = 0; i < MD_FEATURE_COUNT; i++) {
		if (fset[i] && pos < (int)sizeof(fbuf) - 16)
			pos += scnprintf(fbuf + pos, sizeof(fbuf) - pos,
					 "%s%u:m%u/v%u", pos ? " " : "",
					 i, fset[i] & 0xfU, (fset[i] >> 4) & 0xfU);
	}
	dev_info(dev, "%s: HS1 features: %s\n", tag, pos ? fbuf : "<none>");
}

/* =========================================================================
 * Phase 1B Step 3 helpers: LK tag lookup, CCIF0 ringbuffers, AP Runtime
 * Data (V2 Multi-MPU + F0..F63), in-kernel SIM-less RPC, and ephemeral
 * in-RAM shadow CCCI_FS stub (strictly ZERO eMMC writes, ZERO SMCs).
 * =========================================================================
 */

static bool md1_read_lk_u32_tag(struct device_node *np, const char *want_name,
				u32 *out_val)
{
	struct device_node *mem_np;
	struct resource res;
	resource_size_t size;
	void *base;
	u32 off = 0, idx;
	bool found = false;

	mem_np = of_parse_phandle(np, "memory-region", 0);
	if (!mem_np)
		return false;

	if (of_address_to_resource(mem_np, 0, &res)) {
		of_node_put(mem_np);
		return false;
	}
	of_node_put(mem_np);

	size = resource_size(&res);
	if (res.start != CCCI_TAG_MEM_EXPECTED_ADDR ||
	    size != CCCI_TAG_MEM_EXPECTED_SIZE)
		return false;

	base = memremap(res.start, (size_t)size, MEMREMAP_WC);
	if (!base)
		return false;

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

		if (!strcmp(name, want_name) && tag.data_size == sizeof(__le32)) {
			__le32 tmp;

			memcpy(&tmp, (const u8 *)base + tag.data_offset, 4);
			*out_val = le32_to_cpu(tmp);
			found = true;
			break;
		}

		if (tag.next_tag_offset == 0 || tag.next_tag_offset <= off ||
		    (u64)tag.next_tag_offset + sizeof(tag) > size)
			break;
		off = tag.next_tag_offset;
	}

	memunmap(base);
	return found;
}

static void ccif_sram_write_aligned32(void __iomem *ap_ccif0, u32 sram_off,
				      const void *src, size_t len)
{
	const u32 *words = src;
	size_t i, nwords = len / sizeof(u32);

	for (i = 0; i < nwords; i++)
		writel(words[i],
		       ap_ccif0 + APCCIF_CHDATA + sram_off + i * sizeof(u32));
}

static void ccif_sram_read_aligned32(void __iomem *ap_ccif0, u32 sram_off,
				     u32 *dst, size_t nwords)
{
	size_t i;

	for (i = 0; i < nwords; i++)
		dst[i] = readl(ap_ccif0 + APCCIF_CHDATA + sram_off +
			       i * sizeof(u32));
}

static int ccif_ring_doorbell(struct rmx3171_md1_session *s, u32 ch)
{
	u32 bit = BIT(ch);
	u32 busy = 0;
	int ret;

	mutex_lock(&s->ccif_db_lock);

	/* Match stock md_ccif_send(): ensure all SMEM/SRAM writes visible before doorbell */
	mb();
	ret = readl_poll_timeout(s->ap_ccif0 + APCCIF_BUSY, busy,
				 !(busy & bit), 10, CCIF_DOORBELL_TIMEOUT_US);
	if (ret) {
		mutex_unlock(&s->ccif_db_lock);
		dev_warn(s->dev, "%s: ccif_ring_doorbell(ch=%u) BUSY timeout (0x%08x)\n",
			 s->tag, ch, busy);
		return ret;
	}

	writel(bit, s->ap_ccif0 + APCCIF_BUSY);
	mb();
	writel(ch, s->ap_ccif0 + APCCIF_TCHNUM);
	mb();

	mutex_unlock(&s->ccif_db_lock);
	return 0;
}

static void ccif_rb_copy_to_ring(u8 *ring, u32 ring_len, u32 pos,
				 const void *src, u32 len)
{
	u32 first = min(len, ring_len - pos);

	memcpy(ring + pos, src, first);
	if (len > first)
		memcpy(ring, (const u8 *)src + first, len - first);
}

static void ccif_rb_copy_from_ring(const u8 *ring, u32 ring_len, u32 pos,
				   void *dst, u32 len)
{
	u32 first = min(len, ring_len - pos);

	memcpy(dst, ring + pos, first);
	if (len > first)
		memcpy((u8 *)dst + first, ring, len - first);
}

static struct ccci_ringbuf *ccif_init_one_ringbuf(u8 *slot, u32 rx_len,
						  u32 tx_len)
{
	__le32 guard_h = cpu_to_le32(CCIF_RB_HEAD_GUARD);
	__le32 guard_t = cpu_to_le32(CCIF_RB_TAIL_GUARD);
	struct ccci_ringbuf *rb = (struct ccci_ringbuf *)(slot + 8);
	u8 *tail = slot + 8 + sizeof(*rb) + rx_len + tx_len;

	memcpy(slot, &guard_h, 4);
	memcpy(slot + 4, &guard_h, 4);

	rb->rx_control.read = cpu_to_le32(0);
	rb->rx_control.write = cpu_to_le32(0);
	rb->rx_control.length = cpu_to_le32(rx_len);
	rb->tx_control.read = cpu_to_le32(0);
	rb->tx_control.write = cpu_to_le32(0);
	rb->tx_control.length = cpu_to_le32(tx_len);

	if (rx_len + tx_len > 0)
		memset(rb->buffer, 0, rx_len + tx_len);

	memcpy(tail, &guard_t, 4);
	memcpy(tail + 4, &guard_t, 4);
	return rb;
}

static void md1_init_ccif_ringbufs(struct rmx3171_md1_session *s)
{
	static const u32 norm_rx[CCIF_RINGQ_COUNT] = {
		0x14000, 0x14000, 0x0a000, 0x14000,
		0x05000, 0x05000, 0x10000, 0x00000,
	};
	static const u32 norm_tx[CCIF_RINGQ_COUNT] = {
		0x20000, 0x0a000, 0x02000, 0x0a000,
		0x05000, 0x05000, 0x10000, 0x00000,
	};
	static const u32 exp_sz[CCIF_RINGQ_COUNT] = {
		0x03000, 0x08000, 0x02000, 0x00000,
		0x00000, 0x00000, 0x02000, 0x00000,
	};
	u32 off_n = MD_SMEM_CCISM_MCU_OFF;
	u32 off_e = MD_SMEM_CCISM_MCU_EXP_OFF;
	u32 q;

	for (q = 0; q < CCIF_RINGQ_COUNT; q++) {
		s->rb_norm[q] = ccif_init_one_ringbuf((u8 *)s->smem_nc + off_n,
						      norm_rx[q], norm_tx[q]);
		off_n += norm_rx[q] + norm_tx[q] + 0x28U;

		s->rb_exp[q] = ccif_init_one_ringbuf((u8 *)s->smem_nc + off_e,
						     exp_sz[q], exp_sz[q]);
		off_e += exp_sz[q] * 2U + 0x28U;
	}
	wmb();

	dev_info(s->dev, "%s: initialized CCIF0 ringbufs norm=0x%x(span=0x%x) exp=0x%x(span=0x%x)\n",
		 s->tag, MD_SMEM_CCISM_MCU_OFF,
		 off_n - MD_SMEM_CCISM_MCU_OFF,
		 MD_SMEM_CCISM_MCU_EXP_OFF,
		 off_e - MD_SMEM_CCISM_MCU_EXP_OFF);
}

static int ccif_rb_readable(struct ccci_ringbuf *rb)
{
	u32 r, w, len, all_data, magic, data_len, pkg_len, f0, f1;
	__le32 hdr[2], ftr[2];
	const u8 *rx_buf;

	if (!rb)
		return -EINVAL;

	len = le32_to_cpu(READ_ONCE(rb->rx_control.length));
	if (!len)
		return 0;

	r = le32_to_cpu(READ_ONCE(rb->rx_control.read));
	w = le32_to_cpu(READ_ONCE(rb->rx_control.write));
	rmb();

	if (r >= len || w >= len)
		return -EIO;

	all_data = (w >= r) ? (w - r) : (len - r + w);
	if (all_data == 0)
		return 0;
	if (all_data < 0x20U)
		return -EPROTO;

	rx_buf = rb->buffer;
	ccif_rb_copy_from_ring(rx_buf, len, r, hdr, sizeof(hdr));
	magic = le32_to_cpu(hdr[0]);
	data_len = le32_to_cpu(hdr[1]);
	if (magic != CCIF_PKG_HEAD_MAGIC)
		return -EBADMSG;

	/* Bounds-check before ALIGN8+16 arithmetic to prevent u32 wraparound */
	if (len < 16U || data_len > len - 16U)
		return -EMSGSIZE;

	pkg_len = (data_len + 0x17U) & ~7U;
	if (pkg_len > all_data || pkg_len > len)
		return -EMSGSIZE;

	ccif_rb_copy_from_ring(rx_buf, len, (r + pkg_len - 8U) % len, ftr,
			       sizeof(ftr));
	f0 = le32_to_cpu(ftr[0]);
	f1 = le32_to_cpu(ftr[1]);
	if (f0 != CCIF_PKG_TAIL_MAGIC || f1 != CCIF_PKG_TAIL_MAGIC)
		return -EBADMSG;

	return (int)data_len;
}

static void ccif_rb_read_and_advance(struct ccci_ringbuf *rb, void *dst,
				     u32 data_len)
{
	u32 len = le32_to_cpu(READ_ONCE(rb->rx_control.length));
	u32 r = le32_to_cpu(READ_ONCE(rb->rx_control.read));
	u32 pkg_len = (data_len + 0x17U) & ~7U;

	ccif_rb_copy_from_ring(rb->buffer, len, (r + 8U) % len, dst, data_len);
	mb();
	WRITE_ONCE(rb->rx_control.read, cpu_to_le32((r + pkg_len) % len));
	mb();
}

static int ccif_rb_write_pkt_timeout(struct rmx3171_md1_session *s, u32 q,
				     const void *data, u32 data_len,
				     unsigned int wait_ms)
{
	struct ccci_ringbuf *rb;
	u32 rx_len, tx_len, r, w, free_sz = 0, pkg_len, pad_len;
	unsigned long deadline;
	__le32 hdr[2], ftr[2];
	static const u8 zeros[8] = {};
	u8 *tx_buf;
	int ret;

	if (q >= CCIF_RINGQ_COUNT || !s->rb_norm[q])
		return -EINVAL;

	if (q == 0U)
		mutex_lock(&s->ccif_q0_tx_lock);

	rb = s->rb_norm[q];
	rx_len = le32_to_cpu(READ_ONCE(rb->rx_control.length));
	tx_len = le32_to_cpu(READ_ONCE(rb->tx_control.length));
	if (tx_len < 32U || data_len > tx_len - 24U) {
		ret = -ENOSPC;
		goto out_unlock;
	}

	pkg_len = (data_len + 0x17U) & ~7U;

	/*
	 * Bounded wait for MD1 to drain prior TX packets (needed for multi-chunk
	 * CCCI_FS replies up to ~16.6 KiB into the 20 KiB Q4 TX ringbuffer).
	 * Stock ccci_ringbuf_writeable strictly requires free_sz > pkg_len.
	 */
	deadline = jiffies + msecs_to_jiffies(wait_ms);
	for (;;) {
		r = le32_to_cpu(READ_ONCE(rb->tx_control.read));
		w = le32_to_cpu(READ_ONCE(rb->tx_control.write));
		rmb();

		if (r >= tx_len || w >= tx_len) {
			ret = -EIO;
			goto out_unlock;
		}

		if (r == w)
			free_sz = tx_len - 1U;
		else if (r < w)
			free_sz = r - w - 1U + tx_len;
		else
			free_sz = r - w - 1U;

		if (free_sz > pkg_len)
			break;
		if (!wait_ms) {
			ret = -EAGAIN;
			goto out_unlock;
		}
		if (!time_before(jiffies, deadline)) {
			dev_warn(s->dev, "%s: ringbuf Q%u full after %ums (free=%u need>%u)\n",
				 s->tag, q, wait_ms, free_sz, pkg_len);
			ret = -ENOSPC;
			goto out_unlock;
		}
		usleep_range(100, 200);
	}

	tx_buf = rb->buffer + rx_len;
	hdr[0] = cpu_to_le32(CCIF_PKG_HEAD_MAGIC);
	hdr[1] = cpu_to_le32(data_len);
	ftr[0] = cpu_to_le32(CCIF_PKG_TAIL_MAGIC);
	ftr[1] = cpu_to_le32(CCIF_PKG_TAIL_MAGIC);

	ccif_rb_copy_to_ring(tx_buf, tx_len, w, hdr, sizeof(hdr));
	ccif_rb_copy_to_ring(tx_buf, tx_len, (w + 8U) % tx_len, data, data_len);
	pad_len = pkg_len - 16U - data_len;
	if (pad_len)
		ccif_rb_copy_to_ring(tx_buf, tx_len,
				     (w + 8U + data_len) % tx_len, zeros,
				     pad_len);
	ccif_rb_copy_to_ring(tx_buf, tx_len, (w + pkg_len - 8U) % tx_len, ftr,
			     sizeof(ftr));

	/* Stock ccci_ringbuf_write issues dsb sy before advancing tx.write */
	mb();
	WRITE_ONCE(rb->tx_control.write, cpu_to_le32((w + pkg_len) % tx_len));
	mb();

	ret = ccif_ring_doorbell(s, q);
out_unlock:
	if (q == 0U)
		mutex_unlock(&s->ccif_q0_tx_lock);
	return ret;
}

static int ccif_rb_write_pkt(struct rmx3171_md1_session *s, u32 q,
			     const void *data, u32 data_len)
{
	return ccif_rb_write_pkt_timeout(s, q, data, data_len,
					 CCIF_RB_TX_WAIT_MS);
}

static u32 md1_encode_tx_ch_seq(struct rmx3171_md1_session *s, u16 ch)
{
	u32 seq = 0;

	if (ch < CCCI_CH_MAX) {
		seq = s->tx_seq[ch] & 0x7fffU;
		s->tx_seq[ch] = (s->tx_seq[ch] + 1U) & 0x7fffU;
	}

	/*
	 * Stock md_ccif_op_send_skb sets BIT(31) (assert_bit=1) on all channels
	 * during BOOT_WAITING_FOR_HS2; monotonic tx_seq[ch] from 0 matches MD1's
	 * ccci_debug_check_seq expectation.
	 */
	return (u32)ch | (seq << 16) | BIT(31);
}

static void md1_init_dbm_and_thermal(struct rmx3171_md1_session *s)
{
	u8 *dbm = (u8 *)s->smem_nc + MD_SMEM_DBM_OFF;
	__le32 guard = cpu_to_le32(MD_SMEM_DBM_GUARD_MAGIC);
	__le32 cal[6] = {
		cpu_to_le32(0x00dae7bfU),
		cpu_to_le32(0x0097c676U),
		cpu_to_le32(0x0056c696U),
		cpu_to_le32(0x0056c696U),
		cpu_to_le32(0x00d84a75U),
		cpu_to_le32(0x0108d2d7U),
	};

	memset(dbm, 0, MD_SMEM_DBM_TOTAL_SIZE);
	memcpy(dbm + 0x00, &guard, 4);
	memcpy(dbm + 0x04, &guard, 4);
	memcpy(dbm + 0xa8, &guard, 4);
	memcpy(dbm + 0xac, &guard, 4);

	/* Stock init_md1_section_level() writes 6 calibration words at +0x50..5c, +0x8c..90 */
	memcpy(dbm + 0x50, &cal[0], 16);
	memcpy(dbm + 0x8c, &cal[4], 8);
	wmb();
}

static int md1_append_rt_feature(u8 *base, size_t max_len, size_t *pos,
				 u8 fid, u8 support_info, const void *payload,
				 u32 data_len)
{
	struct ccci_runtime_feature hdr;

	if (*pos + sizeof(hdr) + data_len > max_len)
		return -ENOSPC;

	hdr.feature_id = fid;
	hdr.support_info = support_info;
	hdr.reserved[0] = 0;
	hdr.reserved[1] = 0;
	hdr.data_len = cpu_to_le32(data_len);

	memcpy(base + *pos, &hdr, sizeof(hdr));
	*pos += sizeof(hdr);
	if (data_len && payload) {
		memcpy(base + *pos, payload, data_len);
		*pos += data_len;
	}
	return 0;
}

static int md1_prepare_and_send_runtime_data(struct rmx3171_md1_session *s)
{
	u8 ap_rt_fset[MD_FEATURE_COUNT];
	u8 *rt_buf;
	size_t pos = 0;
	u32 md1img_size = MD_IMG_RAW_SIZE_FALLBACK;
	u32 rtc_spar0 = 0;
	bool xtal_exist = false;
	struct timespec64 ts;
	struct ccci_header ccci_h;
	struct ap_query_md_feature_v2 query;
	u32 f;
	int ret;

	if (!md1_read_lk_u32_tag(s->dev->of_node, "md1img", &md1img_size))
		dev_warn(s->dev, "%s: LK tag 'md1img' unavailable, fallback=0x%08x\n",
			 s->tag, md1img_size);

	if (s->pmic_rm &&
	    !regmap_read(s->pmic_rm, MT6358_RTC_SPAR0, &rtc_spar0)) {
		xtal_exist = !!(rtc_spar0 & MT6358_RTC_XTAL_EXIST_BIT);
		dev_info(s->dev, "%s: MT6358 RTC_SPAR0[0x%04x]=0x%04x xtal_exist=%u\n",
			 s->tag, MT6358_RTC_SPAR0, rtc_spar0, xtal_exist);
	}

	/*
	 * Stock 4.14 AP runtime feature capability table (verified against
	 * stock_414_syms.elf ccci_md_prepare_runtime_data & RMX3171 LK tags).
	 */
	memset(ap_rt_fset, 0, sizeof(ap_rt_fset));
	ap_rt_fset[0] = 0x02;  /* BOOT_INFO */
	ap_rt_fset[1] = 0x02;  /* EXCEPTION_SHARE_MEMORY */
	ap_rt_fset[2] = 0x02;  /* CCIF_SHARE_MEMORY (SMEM_USER 19) */
	ap_rt_fset[3] = 0x01;  /* FS_SHARE_MEMORY (not supported) */
	ap_rt_fset[4] = 0x01;  /* MD1_MD3_SHARE_MEMORY (not supported) */
	ap_rt_fset[5] = 0x02;  /* MISC_INFO_HWRW */
	ap_rt_fset[6] = xtal_exist ? 0x01 : 0x02; /* MISC_INFO_32K_LESS */
	ap_rt_fset[7] = 0x02;  /* MISC_INFO_RANDOM_SEED */
	ap_rt_fset[8] = 0x02;  /* MISC_INFO_GPS_COCLOCK */
	ap_rt_fset[9] = 0x02;  /* MISC_INFO_SBP_ID */
	ap_rt_fset[10] = 0x02; /* MISC_INFO_CCCI */
	ap_rt_fset[11] = 0x02; /* MISC_INFO_CLIB_TIME */
	ap_rt_fset[12] = 0x02; /* MISC_INFO_C2K */
	ap_rt_fset[13] = 0x03; /* MD_IMAGE_START_MEMORY */
	ap_rt_fset[14] = 0x02; /* EE_AFTER_EPOF (SMEM_USER 16) */
	/*
	 * Disable optional F15 (CCB_SHARE_MEMORY) and F16 (DHL_RAW_SHARE_MEMORY)
	 * together: userspace CCB_CTRL initialization (port_ccb_ioctl) is absent
	 * in kernel-only probe, so F15=0x02 triggers ccci_shm_srv_init assert at
	 * ccci_shm_bm.c:571 (dl_page_size==0). Disabling both hits md1rom's
	 * built-in dhl_dynamic_ccb_buffer_setting reason=3 clean-skip path.
	 * F30 (POST_DUMP, SMEM_USER 22) has size=0 in stock RMX3171 SMEM table.
	 */
	ap_rt_fset[15] = 0x01; /* CCB_SHARE_MEMORY: disabled (no userspace CCB_CTRL init) */
	ap_rt_fset[16] = 0x01; /* DHL_RAW_SHARE_MEMORY: disabled together with F15 (dhl_ccb reason=3) */
	ap_rt_fset[17] = 0x02; /* LWA_NETD_SHARE_MEMORY */
	ap_rt_fset[18] = 0x02; /* USB_SHARE_MEMORY (SMEM_USER 8) */
	ap_rt_fset[19] = 0x02; /* MISC_19 */
	ap_rt_fset[20] = 0x02; /* DL_MTU */
	ap_rt_fset[21] = 0x01;
	ap_rt_fset[22] = 0x00;
	ap_rt_fset[23] = 0x00;
	ap_rt_fset[24] = 0x01;
	ap_rt_fset[25] = 0x02; /* LWA_SHARE_MEMORY (SMEM_USER 11) */
	ap_rt_fset[26] = 0x02; /* AUDIO_SHARE_MEMORY (SMEM_USER 9) */
	ap_rt_fset[27] = 0x02; /* MULTI_MPU (selects V2 SRAM reply) */
	ap_rt_fset[28] = 0x02; /* CCISM_MCU_EXP (SMEM_USER 20, mandatory!) */
	ap_rt_fset[29] = 0x01; /* PHY_CAP (absent on RMX3171) */
	ap_rt_fset[30] = 0x01; /* POST_DUMP (SMEM_USER 22 size=0 in stock layout) */
	ap_rt_fset[31] = 0x01; /* WIFI_PROXY (SMEM_USER 24) */
	ap_rt_fset[32] = 0x03; /* MTEE (0 -> disabled) */

	rt_buf = kzalloc(MD_SMEM_AP_RUNTIME_SIZE, GFP_KERNEL);
	if (!rt_buf)
		return -ENOMEM;

	ktime_get_real_ts64(&ts);

	for (f = 0; f < MD_FEATURE_COUNT; f++) {
		u8 md_b = s->md_hs1_features[f];
		u8 ap_b = ap_rt_fset[f];
		u8 md_mask = md_b & 0xfU;
		u8 md_ver = (md_b >> 4) & 0xfU;
		u8 ap_ver = (ap_b >> 4) & 0xfU;
		u8 si;
		__le32 pay[4] = {};
		u32 plen = 0;

		if (md_mask == 2 && !(ap_b & 0xeU)) {
			dev_err(s->dev, "%s: MD mandatory feature F%u unsupported\n",
				s->tag, f);
			kfree(rt_buf);
			return -EOPNOTSUPP;
		}

		if (md_mask == 0) {
			si = md_b;
		} else if (md_mask == 1) {
			si = 0;
		} else if (md_mask == 2) {
			si = md_b;
		} else if (md_mask == 3) {
			if (md_ver == ap_ver && (ap_b & 0xeU))
				si = (ap_b & 0xf0U) | 0x02U;
			else
				si = (ap_b & 0xf0U) | 0x01U;
		} else if (md_mask == 4) {
			if (md_ver >= ap_ver && (ap_b & 0xeU))
				si = (ap_b & 0xf0U) | 0x02U;
			else
				si = (ap_b & 0xf0U) | 0x01U;
		} else {
			si = 0x01U;
		}

		if ((si & 0xfU) == 0x02U) {
			switch (f) {
			case 0: /* BOOT_INFO: normal boot, ch=0, ready_id=0 */
				plen = 16;
				break;
			case 1: /* EXCEPTION_SHARE_MEMORY: base + hardcoded 64K */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE);
				pay[1] = cpu_to_le32(SZ_64K);
				plen = 8;
				break;
			case 2: /* CCISM_MCU normal ringbufs (shrunk to 0xb0140) */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_CCISM_MCU_OFF);
				pay[1] = cpu_to_le32(MD_SMEM_CCISM_MCU_SPAN);
				plen = 8;
				break;
			case 5: /* MISC_INFO_HWRW */
			case 6: /* MISC_INFO_32K_LESS */
			case 8: /* MISC_INFO_GPS_COCLOCK */
			case 12: /* MISC_INFO_C2K (0) */
			case 19: /* MISC_19 */
				plen = 16;
				break;
			case 7: /* MISC_INFO_RANDOM_SEED */
				pay[0] = cpu_to_le32(get_random_u32());
				plen = 16;
				break;
			case 9: /* MISC_INFO_SBP_ID: sbp=0, wmid=0x3f (md_type=12) */
				pay[0] = cpu_to_le32(0);
				pay[1] = cpu_to_le32(MD_UBIN_WMID_TYPE12);
				plen = 16;
				break;
			case 10: /* MISC_INFO_CCCI: SEQ_CHECK | POLL_MD_EN */
				pay[0] = cpu_to_le32(0x3U);
				plen = 16;
				break;
			case 11: /* MISC_INFO_CLIB_TIME: tv_sec, tv_usec, tz_g, tz_minw */
				pay[0] = cpu_to_le32((u32)ts.tv_sec);
				pay[1] = cpu_to_le32((u32)(ts.tv_nsec / 1000L));
				pay[2] = cpu_to_le32(0);
				pay[3] = cpu_to_le32((u32)sys_tz.tz_minuteswest);
				plen = 16;
				break;
			case 13: /* MD_IMAGE_START_MEMORY */
				pay[0] = cpu_to_le32((u32)MD1_IMG_PHYS_ADDR);
				pay[1] = cpu_to_le32(md1img_size);
				plen = 8;
				break;
			case 14: /* SMEM_USER 16 */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_USER16_OFF);
				pay[1] = cpu_to_le32(MD_SMEM_USER16_SIZE);
				plen = 8;
				break;
			case 15: /* CCB_SHARE_MEMORY */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_CCB_CTRL_OFF);
				pay[1] = cpu_to_le32(MD_SMEM_CCB_CTRL_SIZE);
				pay[2] = cpu_to_le32(MD_SMEM_CACHE_MD_BASE);
				pay[3] = cpu_to_le32(0x00600000U);
				plen = 16;
				break;
			case 16: /* DHL_RAW_SHARE_MEMORY */
				pay[0] = cpu_to_le32(MD_SMEM_CACHE_MD_BASE +
						     0x00200000U);
				pay[1] = cpu_to_le32(0x01400000U);
				plen = 8;
				break;
			case 17: /* LWA_NETD_SHARE_MEMORY */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_NETD_OFF);
				pay[1] = cpu_to_le32(MD_SMEM_NETD_SIZE);
				plen = 8;
				break;
			case 18: /* USB_SHARE_MEMORY */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_USB_OFF);
				pay[1] = cpu_to_le32(MD_SMEM_USB_SIZE);
				plen = 8;
				break;
			case 20: /* DL_MTU */
				pay[0] = cpu_to_le32(MD_DL_MTU_STOCK);
				plen = 4;
				break;
			case 25: /* LWA SMEM 11 (size 0 at end of ncache) */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_NCACHE_EXPECTED_SIZE);
				pay[1] = cpu_to_le32(0);
				plen = 8;
				break;
			case 26: /* AUDIO SMEM 9 */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_AUDIO_OFF);
				pay[1] = cpu_to_le32(MD_SMEM_AUDIO_SIZE);
				plen = 8;
				break;
			case 27: /* MULTI_MPU: flag-only, 0-byte payload */
				plen = 0;
				break;
			case 28: /* CCISM_MCU_EXP SMEM 20 (full 0x1e400 region size) */
				pay[0] = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						     MD_SMEM_CCISM_MCU_EXP_OFF);
				pay[1] = cpu_to_le32(MD_SMEM_CCISM_MCU_EXP_SIZE);
				plen = 8;
				break;
			case 30: /* POST_DUMP SMEM 22 */
				pay[0] = cpu_to_le32(MD_SMEM_CACHE_MD_BASE);
				pay[1] = cpu_to_le32(0x01400000U);
				plen = 8;
				break;
			case 32: /* MTEE: 0 = disabled */
				pay[0] = cpu_to_le32(0);
				plen = 4;
				break;
			default:
				si = (si & 0xf0U) | 0x01U;
				plen = 0;
				break;
			}
		}

		ret = md1_append_rt_feature(rt_buf, MD_SMEM_AP_RUNTIME_SIZE,
					    &pos, (u8)f, si, pay, plen);
		if (ret) {
			dev_err(s->dev, "%s: AP runtime data overflow at F%u\n",
				s->tag, f);
			kfree(rt_buf);
			return ret;
		}
	}

	/* Write AP runtime data at 0x7200e800 and clear MD runtime slot at 0x7200f000 */
	memcpy((u8 *)s->smem_nc + MD_SMEM_RUNTIME_DATA_OFF, rt_buf,
	       MD_SMEM_AP_RUNTIME_SIZE);
	memset((u8 *)s->smem_nc + MD_SMEM_MD_RUNTIME_OFF, 0,
	       MD_SMEM_MD_RUNTIME_SIZE);
	kfree(rt_buf);

	/* Stock md_cd_send_runtime_data_v2 initializes DBM + thermal calibration right before doorbell */
	md1_init_dbm_and_thermal(s);

	/* Prepare V2 Multi-MPU CCIF0 SRAM reply (16B hdr @ +0xf0, 156B query @ +0x100) */
	ccci_h.data[0] = cpu_to_le32(0);
	ccci_h.data[1] = cpu_to_le32(sizeof(ccci_h) + sizeof(query)); /* 0xac */
	ccci_h.channel = cpu_to_le32(CCCI_CH_CONTROL_TX);
	ccci_h.reserved = cpu_to_le32(MD_INIT_CHK_ID);

	memset(&query, 0, sizeof(query));
	query.head_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN);
	query.feature_set[1] = 0x10;
	query.share_memory_support = cpu_to_le32(2U);
	query.ap_runtime_data_addr = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						 MD_SMEM_RUNTIME_DATA_OFF);
	query.ap_runtime_data_size = cpu_to_le32(MD_SMEM_AP_RUNTIME_SIZE);
	query.md_runtime_data_addr = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE +
						 MD_SMEM_MD_RUNTIME_OFF);
	query.md_runtime_data_size = cpu_to_le32(MD_SMEM_MD_RUNTIME_SIZE);
	query.noncache_mpu_start = cpu_to_le32(MD_SMEM_NCACHE_MD_BASE);
	query.noncache_mpu_size = cpu_to_le32(MD_SMEM_NCACHE_EXPECTED_SIZE);
	query.cache_mpu_start = cpu_to_le32(MD_SMEM_CACHE_MD_BASE);
	query.cache_mpu_size = cpu_to_le32(MD_SMEM_CACHE_EXPECTED_SIZE);
	query.tail_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN);

	/* Strict 32-bit aligned MMIO writes; leaves SRAM tail (+0x19c..+0x1ff) untouched */
	ccif_sram_write_aligned32(s->ap_ccif0, APCCIF_SRAM_TX_HDR_OFF,
				  &ccci_h, sizeof(ccci_h));
	ccif_sram_write_aligned32(s->ap_ccif0, APCCIF_SRAM_TX_DATA_OFF,
				  &query, sizeof(query));

	ret = ccif_ring_doorbell(s, CCIF_H2D_SRAM_CH);
	dev_info(s->dev, "%s: sent AP Runtime Data V2 (rt_blob=%zu B, sram_pkt=0x%zx, md1img=0x%08x, xtal=%u, doorbell=%d)\n",
		 s->tag, pos, sizeof(ccci_h) + sizeof(query), md1img_size,
		 xtal_exist, ret);
	return ret;
}

/* --- Early In-Kernel SIM-less CCCI_RPC Handler (CCIF0 Q1, RX=32 -> TX=33) --- */

struct rpc_tlv_view {
	u32 len;
	const u8 *data;
};

static int rpc_send_reply(struct rmx3171_md1_session *s, u32 rpc_index,
			  u32 req_op_id, u32 para_num,
			  const struct rpc_tlv_view *pkts)
{
	u8 *buf;
	struct ccci_header hdr;
	__le32 w;
	u32 off = sizeof(hdr) + 8U;
	u32 i;
	int ret;

	buf = kzalloc(CCCI_RPC_MAX_PKT_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	for (i = 0; i < para_num; i++) {
		u32 aligned = ALIGN(pkts[i].len, 4U);

		if (off + 4U + aligned > CCCI_RPC_MAX_PKT_SIZE) {
			kfree(buf);
			return -EMSGSIZE;
		}
		w = cpu_to_le32(pkts[i].len);
		memcpy(buf + off, &w, 4);
		off += 4;
		if (pkts[i].len && pkts[i].data)
			memcpy(buf + off, pkts[i].data, pkts[i].len);
		off += aligned;
	}

	hdr.data[0] = cpu_to_le32(0);
	hdr.data[1] = cpu_to_le32(off);
	hdr.channel = cpu_to_le32(md1_encode_tx_ch_seq(s, CCCI_CH_RPC_TX));
	hdr.reserved = cpu_to_le32(rpc_index);
	memcpy(buf, &hdr, sizeof(hdr));

	w = cpu_to_le32(req_op_id | CCCI_RPC_REPLY_MASK);
	memcpy(buf + 16, &w, 4);
	w = cpu_to_le32(para_num);
	memcpy(buf + 20, &w, 4);

	ret = ccif_rb_write_pkt(s, 1U, buf, off);
	kfree(buf);
	if (!ret)
		s->rpc_reply_cnt++;
	return ret;
}

static s32 md1_lookup_rmx3171_eint_attr(const char *name, u32 attr_type,
					u32 *out_val)
{
	/* Stock RMX3171 dtbo values proven in re-transport report §3.4 */
	static const u32 sim1_attrs[7] = { 0, 1, 0, 0, 0, 0, 1 };
	static const u32 sim2_attrs[7] = { 1, 1, 0, 0, 0, 0, 2 };

	if (attr_type > 6U)
		return -12;

	if (!strcmp(name, "MD1_SIM1_HOT_PLUG_EINT")) {
		*out_val = sim1_attrs[attr_type];
		return 0;
	}
	if (!strcmp(name, "MD1_SIM2_HOT_PLUG_EINT")) {
		*out_val = sim2_attrs[attr_type];
		return 0;
	}
	return -11;
}

static s32 md1_lookup_rmx3171_drdi_gpio(const char *name)
{
	static const struct {
		const char *name;
		s32 pin;
	} map[] = {
		{ "GPIO_FDD_Band_Support_Detection_1", 40 },
		{ "GPIO_FDD_Band_Support_Detection_2", 92 },
		{ "GPIO_FDD_Band_Support_Detection_3", 42 },
		{ "GPIO_FDD_Band_Support_Detection_4", 179 },
		{ "GPIO_FDD_Band_Support_Detection_5", 33 },
	};
	size_t i;

	for (i = 0; i < ARRAY_SIZE(map); i++) {
		if (!strcmp(name, map[i].name))
			return map[i].pin;
	}
	return -1;
}

static void md1_handle_rpc_pkt(struct rmx3171_md1_session *s, const u8 *pkt,
			       u32 pkt_len)
{
	struct ccci_header hdr;
	struct rpc_tlv_view in[CCCI_RPC_MAX_PARAS] = {};
	struct rpc_tlv_view out[3] = {};
	u32 op_id, para_num, off, i;
	u32 rpc_index;
	__le32 r0 = 0, r1 = 0, r2 = 0;
	int ret;

	if (pkt_len < sizeof(hdr) + 8U) {
		dev_warn(s->dev, "%s: RPC short packet len=%u\n", s->tag, pkt_len);
		return;
	}

	memcpy(&hdr, pkt, sizeof(hdr));
	rpc_index = le32_to_cpu(hdr.reserved);
	op_id = get_unaligned_le32(pkt + 16);
	para_num = get_unaligned_le32(pkt + 20);
	s->rpc_req_cnt++;

	if (para_num > CCCI_RPC_MAX_PARAS) {
		dev_warn(s->dev, "%s: RPC op=0x%04x bad para_num=%u\n",
			 s->tag, op_id, para_num);
		r0 = cpu_to_le32((u32)-1);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		rpc_send_reply(s, rpc_index, op_id, 1, out);
		return;
	}

	off = 24U;
	for (i = 0; i < para_num; i++) {
		u32 plen, aligned;

		if (off + 4U > pkt_len)
			break;
		plen = get_unaligned_le32(pkt + off);
		off += 4U;
		aligned = ALIGN(plen, 4U);
		if (off + plen > pkt_len)
			break;
		in[i].len = plen;
		in[i].data = pkt + off;
		off += aligned;
	}

	switch (op_id) {
	case 0x4005: { /* IPC_RPC_GET_EINT_ATTR_OP */
		char ename[48] = {};
		u32 attr_type = 0, val = 0;
		s32 rc = -2;

		if (para_num >= 3 && in[0].data && in[2].data && in[2].len >= 4) {
			u32 clen = min_t(u32, in[0].len, sizeof(ename) - 1);

			memcpy(ename, in[0].data, clen);
			attr_type = get_unaligned_le32(in[2].data);
			rc = md1_lookup_rmx3171_eint_attr(ename, attr_type,
							  &val);
		}
		dev_info(s->dev, "%s: RPC 0x4005 EINT name='%s' attr=%u -> rc=%d val=%u\n",
			 s->tag, ename, attr_type, rc, val);
		r0 = cpu_to_le32((u32)rc);
		r1 = cpu_to_le32(rc == 0 ? val : (u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&r1 };
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	}
	case 0x4002: /* IPC_RPC_GET_GPIO_PIN_OP */
		r0 = cpu_to_le32((u32)-5);
		r1 = r0;
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&r1 };
		dev_info(s->dev, "%s: RPC 0x4002 GET_GPIO_PIN -> -5\n", s->tag);
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	case 0x4003: /* IPC_RPC_GET_ADC_NUM_OP */
		r0 = cpu_to_le32(2U);
		r1 = r0;
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&r1 };
		dev_info(s->dev, "%s: RPC 0x4003 GET_ADC_NUM -> 2\n", s->tag);
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	case 0x4004: /* Legacy RF clk buf */
		r0 = cpu_to_le32((u32)-5);
		r1 = r0;
		r2 = r0;
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&r1 };
		out[2] = (struct rpc_tlv_view){ 4, (const u8 *)&r2 };
		dev_info(s->dev, "%s: RPC 0x4004 -> -5\n", s->tag);
		ret = rpc_send_reply(s, rpc_index, op_id, 3, out);
		break;
	case 0x4006: /* IPC_RPC_GET_GPIO_VAL_OP */
	case 0x4007: /* IPC_RPC_GET_ADC_VAL_OP */
	case 0x400d: /* IPC_RPC_CCMNI_REMAP */
		r0 = cpu_to_le32(0);
		r1 = cpu_to_le32(0);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&r1 };
		dev_info(s->dev, "%s: RPC 0x%04x -> 0\n", s->tag, op_id);
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	case 0x4009: { /* IPC_RPC_GET_GPIO_ADC_OP (v1=157B->32B, v2=425B->88B) */
		u8 rsp[88];
		u32 rsp_len = 88U;

		memset(rsp, 0x0f, sizeof(rsp));
		if (para_num >= 1 && in[0].data && in[0].len == 0x1a9U) {
			u16 req_mask = get_unaligned_le16(in[0].data + 0);
			u16 valid_mask = get_unaligned_le16(in[0].data + 2);

			for (i = 0; i < 10; i++) {
				if (valid_mask & BIT(i)) {
					char gname[35] = {};
					s32 pin;

					memcpy(gname, in[0].data + 4 + i * 34, 34);
					pin = md1_lookup_rmx3171_drdi_gpio(gname);
					if (req_mask & BIT(0))
						put_unaligned_le32(pin >= 0 ? (u32)pin : 0U,
								   rsp + i * 4);
					/* Modem checks gpio_val[i] < 0xffff (must NOT leave 0x0f0f0f0f!) */
					if (req_mask & BIT(1))
						put_unaligned_le32(0U,
								   rsp + 0x28 + i * 4);
				}
			}
			if (req_mask & BIT(4))
				put_unaligned_le32(2U, rsp + 0x50);
			if (req_mask & BIT(5))
				put_unaligned_le32(0U, rsp + 0x54);
			dev_info(s->dev, "%s: RPC 0x4009 DRDI v2 req_mask=0x%04x valid=0x%04x -> 88B\n",
				 s->tag, req_mask, valid_mask);
		} else if (para_num >= 1 && in[0].data && in[0].len == 0x9dU) {
			u8 req_mask = in[0].data[0];
			u8 valid_mask = in[0].data[1];

			rsp_len = 32U;
			for (i = 0; i < 3; i++) {
				if (valid_mask & BIT(i)) {
					if (req_mask & BIT(0))
						put_unaligned_le32(0U, rsp + i * 4);
					if (req_mask & BIT(1))
						put_unaligned_le32(0U, rsp + 0x0c + i * 4);
				}
			}
			if (req_mask & BIT(4))
				put_unaligned_le32(2U, rsp + 0x18);
			if (req_mask & BIT(5))
				put_unaligned_le32(0U, rsp + 0x1c);
			dev_info(s->dev, "%s: RPC 0x4009 DRDI v1 req_mask=0x%02x valid=0x%02x -> 32B\n",
				 s->tag, req_mask, valid_mask);
		} else {
			dev_info(s->dev, "%s: RPC 0x4009 unexpected len=%u -> 88B\n",
				 s->tag, in[0].len);
		}
		r0 = cpu_to_le32(0);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ rsp_len, rsp };
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	}
	case 0x400e: { /* IPC_RPC_GET_DTSI_VAL_OP (stock fills 68B with 0x0f when absent) */
		u8 rsp[68];
		char pname[65] = {};

		memset(rsp, 0x0f, sizeof(rsp));
		if (para_num >= 1 && in[0].data && in[0].len > 2)
			memcpy(pname, in[0].data + 2,
			       min_t(u32, in[0].len - 2, sizeof(pname) - 1));
		dev_info(s->dev, "%s: RPC 0x400e GET_DTSI prop='%s' -> 68B(0x0f)\n",
			 s->tag, pname);
		r0 = cpu_to_le32(0);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ sizeof(rsp), rsp };
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	}
	case 0x400f: { /* CRITICAL PRE-HS2: IPC_RPC_QUERY_AP_SYS_PROPERTY (nvram_init) */
		char prop[64] = {};
		static const u8 empty_str[1] = { '\0' };

		if (para_num >= 1 && in[0].data)
			memcpy(prop, in[0].data,
			       min_t(u32, in[0].len, sizeof(prop) - 1));
		dev_info(s->dev, "%s: RPC 0x400f SYS_PROP '%s' -> \"\" (rc=0)\n",
			 s->tag, prop);
		r0 = cpu_to_le32(0);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ 1, empty_str };
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	}
	case 0x4321: /* IPC_RPC_IT_OP */
		r0 = cpu_to_le32(1U);
		r1 = cpu_to_le32(0xa5a5U);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&r1 };
		ret = rpc_send_reply(s, rpc_index, op_id, 2, out);
		break;
	default:
		dev_warn(s->dev, "%s: RPC unknown op=0x%04x para_num=%u -> -1\n",
			 s->tag, op_id, para_num);
		r0 = cpu_to_le32((u32)-1);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&r0 };
		ret = rpc_send_reply(s, rpc_index, op_id, 1, out);
		break;
	}

	if (ret)
		dev_warn(s->dev, "%s: RPC op=0x%04x reply tx failed: %d\n",
			 s->tag, op_id, ret);
}

/* --- Ephemeral In-RAM Shadow CCCI_FS Stub (CCIF0 Q4, RX=14 -> TX=15, ZERO eMMC) --- */

static const char *const shadow_fs_root_dirs[SHADOW_FS_ROOT_DIR_COUNT] = {
	"Z:\\",
	"X:\\",
	"Y:\\",
};

static struct shadow_fs_state *shadow_fs_alloc(void)
{
	struct shadow_fs_state *fs;
	u32 p, d;

	fs = kvzalloc(sizeof(*fs), GFP_KERNEL);
	if (!fs)
		return NULL;

	fs->tx_stream = kvmalloc(CCCI_FS_MAX_STREAM_LEN, GFP_KERNEL);
	fs->tx_chunk = kmalloc(CCCI_FS_CHUNK_HDR_LEN + CCCI_FS_MAX_CHUNK_DATA,
			       GFP_KERNEL);
	if (!fs->tx_stream || !fs->tx_chunk)
		goto err;

	for (p = 0; p < CCCI_FS_MAX_PORTS; p++) {
		fs->reasm[p].buf = kvmalloc(CCCI_FS_MAX_STREAM_LEN, GFP_KERNEL);
		if (!fs->reasm[p].buf)
			goto err;
	}

	/* Seed virtual Z:\, X:\, and Y:\ root directories in RAM only */
	for (d = 0; d < SHADOW_FS_ROOT_DIR_COUNT; d++) {
		strscpy(fs->dirs[d], shadow_fs_root_dirs[d],
			SHADOW_FS_MAX_PATH);
		fs->dir_used[d] = true;
	}
	return fs;

err:
	for (p = 0; p < CCCI_FS_MAX_PORTS; p++)
		kvfree(fs->reasm[p].buf);
	kfree(fs->tx_chunk);
	kvfree(fs->tx_stream);
	kvfree(fs);
	return NULL;
}

static void shadow_fs_free(struct shadow_fs_state *fs)
{
	u32 i;

	if (!fs)
		return;

	for (i = 0; i < SHADOW_FS_MAX_FILES; i++)
		kvfree(fs->files[i].data);
	for (i = 0; i < CCCI_FS_MAX_PORTS; i++)
		kvfree(fs->reasm[i].buf);
	kfree(fs->tx_chunk);
	kvfree(fs->tx_stream);
	kvfree(fs);
}

static void shadow_fs_normalize_path(char *path, size_t cap)
{
	size_t r = 0, w = 0;

	if (!path || !cap)
		return;

	for (r = 0; path[r] && w + 1 < cap; r++) {
		char c = path[r];

		if (c == '/')
			c = '\\';
		if (c == '\\' && w > 0 && path[w - 1] == '\\')
			continue;
		path[w++] = c;
	}

	if (w >= 2 && isalpha((unsigned char)path[0]) && path[1] == ':') {
		path[0] = (char)toupper((unsigned char)path[0]);
		if (w == 2 && w + 1 < cap)
			path[w++] = '\\';
	}

	/* Strip trailing backslash unless drive root like "Z:\" */
	while (w > 3 && path[w - 1] == '\\')
		w--;
	path[w] = '\0';
}

static void utf16le_to_ascii_path(const u8 *src, u32 src_bytes, char *dst,
				  size_t dst_sz)
{
	size_t out = 0;
	u32 i;

	if (!dst_sz)
		return;
	if (!src || src_bytes < 2) {
		dst[0] = '\0';
		return;
	}

	for (i = 0; i + 1 < src_bytes && out + 1 < dst_sz; i += 2) {
		u16 ch = (u16)src[i] | ((u16)src[i + 1] << 8);

		if (ch == 0)
			break;
		if (ch >= 0x20 && ch <= 0x7e)
			dst[out++] = (char)ch;
		else
			dst[out++] = '?';
	}
	dst[out] = '\0';
	shadow_fs_normalize_path(dst, dst_sz);
}

static u32 ascii_to_utf16le(const char *src, u8 *dst, u32 max_bytes)
{
	u32 pos = 0;
	size_t i;

	if (!dst || max_bytes < 2U)
		return 0;

	max_bytes &= ~1U;
	for (i = 0; src[i] && pos + 2U < max_bytes; i++) {
		dst[pos++] = (u8)src[i];
		dst[pos++] = 0;
	}
	dst[pos++] = 0;
	dst[pos++] = 0;
	return pos;
}

static bool shadow_fs_is_valid_drive(char c)
{
	c = (char)toupper((unsigned char)c);
	return c == 'Z' || c == 'X' || c == 'Y';
}

static bool shadow_fs_is_root_dir(const char *path)
{
	return path && strlen(path) == 3 && shadow_fs_is_valid_drive(path[0]) &&
	       path[1] == ':' && path[2] == '\\';
}

static int shadow_fs_find_dir(const struct shadow_fs_state *fs,
			      const char *path)
{
	u32 i;

	if (!path || !path[0])
		return -1;

	for (i = 0; i < SHADOW_FS_MAX_DIRS; i++) {
		if (fs->dir_used[i] && !strcasecmp(fs->dirs[i], path))
			return (int)i;
	}
	return -1;
}

static int shadow_fs_add_dir(struct shadow_fs_state *fs, const char *path)
{
	u32 i;

	if (!path || !path[0])
		return -EINVAL;
	if (shadow_fs_find_dir(fs, path) >= 0)
		return 0;

	for (i = 0; i < SHADOW_FS_MAX_DIRS; i++) {
		if (!fs->dir_used[i]) {
			strscpy(fs->dirs[i], path, SHADOW_FS_MAX_PATH);
			fs->dir_used[i] = true;
			return 0;
		}
	}
	return -ENOSPC;
}

static int shadow_fs_ensure_parent_dirs(struct shadow_fs_state *fs,
					const char *path)
{
	char tmp[SHADOW_FS_MAX_PATH];
	char *p;
	int ret;

	if (!path || strlen(path) <= 3 || path[1] != ':' || path[2] != '\\')
		return 0;

	strscpy(tmp, path, sizeof(tmp));
	for (p = tmp + 3; *p; p++) {
		if (*p == '\\') {
			*p = '\0';
			ret = shadow_fs_add_dir(fs, tmp);
			if (ret)
				return ret;
			*p = '\\';
		}
	}
	return 0;
}

static int shadow_fs_find_file(const struct shadow_fs_state *fs,
			       const char *path)
{
	u32 i;

	if (!path || !path[0])
		return -1;

	for (i = 0; i < SHADOW_FS_MAX_FILES; i++) {
		if (fs->files[i].used && !strcasecmp(fs->files[i].path, path))
			return (int)i;
	}
	return -1;
}

static int shadow_fs_create_file(struct shadow_fs_state *fs, const char *path)
{
	u32 i;

	if (!path || !path[0] || shadow_fs_is_root_dir(path))
		return -1;

	for (i = 0; i < SHADOW_FS_MAX_FILES; i++) {
		if (!fs->files[i].used) {
			fs->files[i].used = true;
			strscpy(fs->files[i].path, path, SHADOW_FS_MAX_PATH);
			fs->files[i].data = NULL;
			fs->files[i].size = 0;
			fs->files[i].cap = 0;
			return (int)i;
		}
	}
	return -1;
}

static void shadow_fs_delete_file_idx(struct shadow_fs_state *fs, int idx)
{
	u32 i;

	if (idx < 0 || idx >= (int)SHADOW_FS_MAX_FILES || !fs->files[idx].used)
		return;

	if (fs->total_bytes >= fs->files[idx].cap)
		fs->total_bytes -= fs->files[idx].cap;
	else
		fs->total_bytes = 0;
	kvfree(fs->files[idx].data);
	fs->files[idx].data = NULL;
	fs->files[idx].size = 0;
	fs->files[idx].cap = 0;
	fs->files[idx].path[0] = '\0';
	fs->files[idx].used = false;

	for (i = 0; i < SHADOW_FS_MAX_FDS; i++) {
		if (fs->fds[i].used && fs->fds[i].file_idx == idx)
			fs->fds[i].used = false;
	}
}

static bool shadow_fs_path_is_under(const char *dir, const char *candidate,
				    bool recursive)
{
	size_t dlen;
	const char *rest;

	if (!dir || !candidate)
		return false;

	dlen = strlen(dir);
	if (!dlen)
		return false;

	if (dir[dlen - 1] == '\\') {
		if (strncasecmp(candidate, dir, dlen) != 0 || !candidate[dlen])
			return false;
		rest = candidate + dlen;
	} else {
		if (strncasecmp(candidate, dir, dlen) != 0 ||
		    candidate[dlen] != '\\' || !candidate[dlen + 1])
			return false;
		rest = candidate + dlen + 1;
	}

	return recursive || !strchr(rest, '\\');
}

static bool shadow_fs_split_parent_name(const char *path, char *dir,
					size_t dir_sz, const char **name_out)
{
	const char *slash;
	size_t plen;

	if (!path || !dir || !dir_sz || !name_out)
		return false;

	slash = strrchr(path, '\\');
	if (!slash || !slash[1])
		return false;

	if (slash == path + 2 && path[1] == ':')
		plen = 3;
	else
		plen = (size_t)(slash - path);

	if (!plen || plen >= dir_sz)
		return false;

	memcpy(dir, path, plen);
	dir[plen] = '\0';
	*name_out = slash + 1;
	return true;
}

static bool shadow_fs_glob_match_raw(const char *pat, const char *str)
{
	const char *star_p = NULL, *star_s = NULL;

	while (*str) {
		if (*pat == '*') {
			star_p = pat++;
			star_s = str;
		} else if (*pat == '?' ||
			   tolower((unsigned char)*pat) ==
			   tolower((unsigned char)*str)) {
			pat++;
			str++;
		} else if (star_p) {
			pat = star_p + 1;
			str = ++star_s;
		} else {
			return false;
		}
	}
	while (*pat == '*')
		pat++;
	return *pat == '\0';
}

static bool shadow_fs_wildcard_match(const char *pat, const char *str)
{
	size_t plen;

	if (!strcmp(pat, "*.*"))
		return true;
	if (shadow_fs_glob_match_raw(pat, str))
		return true;

	/* DOS FAT semantics: trailing ".*" also matches names with no dot */
	plen = strlen(pat);
	if (plen >= 2 && pat[plen - 2] == '.' && pat[plen - 1] == '*' &&
	    !strchr(str, '.')) {
		char tmp[SHADOW_FS_MAX_PATH];
		size_t copy = min_t(size_t, plen - 2, sizeof(tmp) - 1);

		memcpy(tmp, pat, copy);
		tmp[copy] = '\0';
		return shadow_fs_glob_match_raw(tmp, str);
	}
	return false;
}

static void shadow_fs_fill_dos_entry(u8 *dos, const char *name, u8 attr,
				     u32 size)
{
	const char *dot = strrchr(name, '.');
	size_t stem_len = dot ? (size_t)(dot - name) : strlen(name);
	size_t i;

	memset(dos, 0, SHADOW_FS_DOS_ENTRY_LEN);
	memset(dos, ' ', 11);

	for (i = 0; i < stem_len && i < 8; i++)
		dos[i] = (u8)toupper((unsigned char)name[i]);
	if (dot) {
		const char *ext = dot + 1;

		for (i = 0; ext[i] && i < 3; i++)
			dos[8 + i] = (u8)toupper((unsigned char)ext[i]);
	}

	dos[0x0b] = attr;
	/* Valid nominal DOS timestamp (2020-01-01 00:00:00) */
	put_unaligned_le32(0x50210000U, dos + 0x10);
	put_unaligned_le32(0x50210000U, dos + 0x18);
	put_unaligned_le32(size, dos + 0x20);
}

static bool shadow_fs_find_advance(struct shadow_fs_state *fs,
				   struct shadow_fs_find *find,
				   u32 max_name_bytes, u32 *name_bytes_out)
{
	const u32 total_slots = SHADOW_FS_MAX_DIRS + SHADOW_FS_MAX_FILES;
	char parent[SHADOW_FS_MAX_PATH];
	const char *base;

	if (max_name_bytes == 0 || max_name_bytes > sizeof(fs->find_name_buf))
		max_name_bytes = sizeof(fs->find_name_buf);

	while (find->next_idx < total_slots) {
		u32 idx = find->next_idx++;
		const char *entry_path = NULL;
		u8 e_attr = 0;
		u32 e_size = 0;

		if (idx < SHADOW_FS_MAX_DIRS) {
			if (!fs->dir_used[idx])
				continue;
			entry_path = fs->dirs[idx];
			e_attr = (u8)MD_FS_ATTR_DIR;
		} else {
			u32 fidx = idx - SHADOW_FS_MAX_DIRS;

			if (!fs->files[fidx].used)
				continue;
			entry_path = fs->files[fidx].path;
			e_attr = (u8)MD_FS_ATTR_ARCHIVE;
			e_size = fs->files[fidx].size;
		}

		if (((u32)e_attr & find->req_attr) != find->req_attr)
			continue;
		if ((u32)e_attr & find->mask_attr)
			continue;

		if (!shadow_fs_split_parent_name(entry_path, parent,
						 sizeof(parent), &base))
			continue;
		if (strcasecmp(parent, find->dir) != 0)
			continue;
		if (!shadow_fs_wildcard_match(find->pattern, base))
			continue;

		shadow_fs_fill_dos_entry(fs->find_dos_buf, base, e_attr,
					 e_size);
		*name_bytes_out = ascii_to_utf16le(base, fs->find_name_buf,
						   max_name_bytes);
		return true;
	}
	return false;
}

static s32 shadow_fs_open_path(struct shadow_fs_state *fs, const char *path,
			       u32 flags)
{
	s32 fh = MD_FS_FILE_NOT_FOUND;
	int fidx = -1, fd_slot = -1;
	bool open_dir = false;
	u32 i;

	if (!path || !path[0])
		return MD_FS_FILE_NOT_FOUND;

	if (flags & MD_FS_OPEN_DIR) {
		if (shadow_fs_find_dir(fs, path) >= 0)
			open_dir = true;
	} else {
		fidx = shadow_fs_find_file(fs, path);
		if (fidx < 0 &&
		    (flags & (MD_FS_OPEN_CREATE | MD_FS_OPEN_CREATE_ALWAYS))) {
			if (shadow_fs_ensure_parent_dirs(fs, path))
				return MD_FS_DISK_FULL;
			fidx = shadow_fs_create_file(fs, path);
			if (fidx < 0)
				fh = MD_FS_TOO_MANY_FILES;
		}
	}

	if (!open_dir && fidx < 0)
		return fh;

	for (i = 0; i < SHADOW_FS_MAX_FDS; i++) {
		if (!fs->fds[i].used) {
			fd_slot = (int)i;
			break;
		}
	}
	if (fd_slot < 0)
		return MD_FS_TOO_MANY_FILES;

	if (fidx >= 0 && !(flags & MD_FS_OPEN_READ_ONLY) &&
	    (flags & MD_FS_OPEN_CREATE_ALWAYS)) {
		if (fs->files[fidx].data && fs->files[fidx].cap)
			memset(fs->files[fidx].data, 0, fs->files[fidx].cap);
		fs->files[fidx].size = 0;
	}

	fs->fds[fd_slot].used = true;
	fs->fds[fd_slot].file_idx = open_dir ? -1 : fidx;
	fs->fds[fd_slot].pos = 0;
	fs->fds[fd_slot].flags = flags;
	return (s32)(fd_slot + 1);
}

static bool shadow_fs_is_valid_seed_path(const char *path)
{
	const char *p, *seg;

	if (!path || strlen(path) <= 3 || !shadow_fs_is_valid_drive(path[0]) ||
	    path[1] != ':' || path[2] != '\\')
		return false;

	seg = path + 3;
	for (p = seg; ; p++) {
		if (*p == '\\' || *p == '\0') {
			size_t slen = (size_t)(p - seg);

			if (!slen)
				return false;
			if ((slen == 1 && seg[0] == '.') ||
			    (slen == 2 && seg[0] == '.' && seg[1] == '.'))
				return false;
			if (*p == '\0')
				break;
			seg = p + 1;
		}
	}
	return true;
}

static int shadow_fs_load_nvram_seed(struct device *dev, const char *tag,
				     struct shadow_fs_state *fs)
{
	const struct firmware *fw = NULL;
	u32 version, entry_count, i;
	u32 cnt_z = 0, cnt_x = 0, cnt_y = 0, dir_cnt = 0;
	size_t off = RMXNVRAM_HDR_LEN, payload_bytes = 0;
	int ret;

	ret = request_firmware(&fw, RMXNVRAM_FW_NAME, dev);
	if (ret) {
		dev_err(dev, "%s: nvram_seed=1 request_firmware('%s') failed: %d (fail-closed abort)\n",
			tag, RMXNVRAM_FW_NAME, ret);
		return ret;
	}

	if (!fw || !fw->data || fw->size < RMXNVRAM_HDR_LEN) {
		dev_err(dev, "%s: nvram_seed firmware truncated (size=%zu < %u)\n",
			tag, fw ? fw->size : 0, RMXNVRAM_HDR_LEN);
		ret = -EINVAL;
		goto out_release;
	}

	if (memcmp(fw->data, RMXNVRAM_MAGIC, RMXNVRAM_MAGIC_LEN) != 0) {
		dev_err(dev, "%s: nvram_seed bad magic (expect RMXNVRAM)\n",
			tag);
		ret = -EINVAL;
		goto out_release;
	}

	version = get_unaligned_le32(fw->data + 8);
	entry_count = get_unaligned_le32(fw->data + 12);
	if (version != RMXNVRAM_VERSION || entry_count > RMXNVRAM_MAX_ENTRIES) {
		dev_err(dev, "%s: nvram_seed unsupported version=%u or entry_count=%u (max=%u)\n",
			tag, version, entry_count, RMXNVRAM_MAX_ENTRIES);
		ret = -EINVAL;
		goto out_release;
	}

	for (i = 0; i < entry_count; i++) {
		char path[SHADOW_FS_MAX_PATH];
		u16 path_len;
		u32 data_len, j;
		const u8 *data_ptr;
		int fidx;

		if (fw->size - off < RMXNVRAM_ENTRY_HDR_LEN) {
			dev_err(dev, "%s: nvram_seed truncated entry[%u] header at off=%zu\n",
				tag, i, off);
			ret = -EINVAL;
			goto out_release;
		}

		/* Entry header: +0 u16 path_len, +2 u16 flags, +4 u32 data_len */
		path_len = get_unaligned_le16(fw->data + off);
		data_len = get_unaligned_le32(fw->data + off + 4);
		off += RMXNVRAM_ENTRY_HDR_LEN;

		if (path_len == 0 || path_len > RMXNVRAM_MAX_PATH_LEN) {
			dev_err(dev, "%s: nvram_seed entry[%u] bad path_len=%u\n",
				tag, i, path_len);
			ret = -EINVAL;
			goto out_release;
		}

		if (data_len > SHADOW_FS_MAX_FILE_SIZE) {
			dev_err(dev, "%s: nvram_seed entry[%u] data_len=%u exceeds max=%u\n",
				tag, i, data_len, SHADOW_FS_MAX_FILE_SIZE);
			ret = -EINVAL;
			goto out_release;
		}

		if (fw->size - off < path_len ||
		    fw->size - off - path_len < data_len) {
			dev_err(dev, "%s: nvram_seed entry[%u] exceeds firmware size (off=%zu path=%u data=%u total=%zu)\n",
				tag, i, off, path_len, data_len, fw->size);
			ret = -EINVAL;
			goto out_release;
		}

		for (j = 0; j < path_len; j++) {
			u8 ch = fw->data[off + j];

			if (ch < 0x20 || ch > 0x7e) {
				dev_err(dev, "%s: nvram_seed entry[%u] non-ASCII path byte 0x%02x\n",
					tag, i, ch);
				ret = -EINVAL;
				goto out_release;
			}
			path[j] = (char)ch;
		}
		path[path_len] = '\0';
		shadow_fs_normalize_path(path, sizeof(path));

		if (!shadow_fs_is_valid_seed_path(path)) {
			dev_err(dev, "%s: nvram_seed entry[%u] invalid path syntax/drive\n",
				tag, i);
			ret = -EINVAL;
			goto out_release;
		}

		off += path_len;
		data_ptr = fw->data + off;
		off += data_len;

		if (shadow_fs_find_dir(fs, path) >= 0 ||
		    shadow_fs_find_file(fs, path) >= 0) {
			dev_err(dev, "%s: nvram_seed entry[%u] duplicate or dir-colliding path\n",
				tag, i);
			ret = -EINVAL;
			goto out_release;
		}

		ret = shadow_fs_ensure_parent_dirs(fs, path);
		if (ret) {
			dev_err(dev, "%s: nvram_seed entry[%u] exceeded max dirs (%u)\n",
				tag, i, SHADOW_FS_MAX_DIRS);
			ret = -EINVAL;
			goto out_release;
		}

		fidx = shadow_fs_create_file(fs, path);
		if (fidx < 0) {
			dev_err(dev, "%s: nvram_seed entry[%u] exceeded max files (%u)\n",
				tag, i, SHADOW_FS_MAX_FILES);
			ret = -EINVAL;
			goto out_release;
		}

		if (data_len > 0) {
			u32 alloc_cap = ALIGN(data_len, 256U);
			u8 *buf;

			if (alloc_cap > SHADOW_FS_MAX_TOTAL_BYTES - fs->total_bytes) {
				dev_err(dev, "%s: nvram_seed entry[%u] exceeded RAM cap (%u B)\n",
					tag, i, SHADOW_FS_MAX_TOTAL_BYTES);
				ret = -EINVAL;
				goto out_release;
			}
			buf = kvzalloc(alloc_cap, GFP_KERNEL);
			if (!buf) {
				ret = -ENOMEM;
				goto out_release;
			}
			memcpy(buf, data_ptr, data_len);
			fs->files[fidx].data = buf;
			fs->files[fidx].size = data_len;
			fs->files[fidx].cap = alloc_cap;
			fs->total_bytes += alloc_cap;
		}

		if (path[0] == 'Z')
			cnt_z++;
		else if (path[0] == 'X')
			cnt_x++;
		else if (path[0] == 'Y')
			cnt_y++;
		payload_bytes += data_len;
	}

	if (off != fw->size) {
		dev_err(dev, "%s: nvram_seed trailing bytes (%zu != %zu); fail-closed abort\n",
			tag, off, fw->size);
		ret = -EINVAL;
		goto out_release;
	}

	for (i = 0; i < SHADOW_FS_MAX_DIRS; i++) {
		if (fs->dir_used[i])
			dir_cnt++;
	}

	/* Release firmware immediately; shadow_fs_state now owns volatile RAM copies */
	release_firmware(fw);
	dev_info(dev, "%s: nvram_seed loaded %u files into volatile RAM (Z=%u X=%u Y=%u dirs=%u payload=%zu B ram=%u B, zero eMMC writes)\n",
		 tag, entry_count, cnt_z, cnt_x, cnt_y, dir_cnt,
		 payload_bytes, fs->total_bytes);
	return 0;

out_release:
	release_firmware(fw);
	return ret;
}

static int shadow_fs_send_reply(struct rmx3171_md1_session *s, u32 port_idx,
				u32 req_op_id, u32 argc,
				const struct rpc_tlv_view *tlvs)
{
	struct shadow_fs_state *fs = s->fs;
	u32 stream_len = 0, sent = 0, i;
	__le32 w;
	int ret;

	/*
	 * Always write 4-byte argc (including argc=0 for 0x1017 ShutDown):
	 * md1rom ccci_fs_get_buff() unconditionally compares *(u32*)(slot+20)
	 * against expected_out_argc and asserts at ccci_fs.c:1260 on mismatch.
	 */
	w = cpu_to_le32(argc);
	memcpy(fs->tx_stream, &w, 4);
	stream_len = 4;

	for (i = 0; i < argc; i++) {
		u32 aligned = ALIGN(tlvs[i].len, 4U);

		if (stream_len + 4U + aligned > CCCI_FS_MAX_STREAM_LEN)
			return -EMSGSIZE;
		w = cpu_to_le32(tlvs[i].len);
		memcpy(fs->tx_stream + stream_len, &w, 4);
		stream_len += 4;
		if (tlvs[i].len && tlvs[i].data)
			memcpy(fs->tx_stream + stream_len, tlvs[i].data,
			       tlvs[i].len);
		if (aligned > tlvs[i].len)
			memset(fs->tx_stream + stream_len + tlvs[i].len, 0,
			       aligned - tlvs[i].len);
		stream_len += aligned;
	}

	/* Fragment into chunks of <= 3456 bytes, each prefixed with 20B hdr */
	do {
		u32 chunk_body = min(stream_len - sent, CCCI_FS_MAX_CHUNK_DATA);
		bool more = (sent + chunk_body) < stream_len;
		struct ccci_header hdr;
		__le32 reply_op = cpu_to_le32(req_op_id | CCCI_FS_REPLY_MASK);

		hdr.data[0] = cpu_to_le32(more ? CCCI_FS_MORE_CHUNKS_BIT : 0U);
		hdr.data[1] = cpu_to_le32(chunk_body + CCCI_FS_CHUNK_HDR_LEN);
		hdr.channel = cpu_to_le32(md1_encode_tx_ch_seq(s, CCCI_CH_FS_TX));
		hdr.reserved = cpu_to_le32(port_idx);

		memcpy(fs->tx_chunk, &hdr, sizeof(hdr));
		memcpy(fs->tx_chunk + 16, &reply_op, 4);
		if (chunk_body)
			memcpy(fs->tx_chunk + CCCI_FS_CHUNK_HDR_LEN,
			       fs->tx_stream + sent, chunk_body);

		ret = ccif_rb_write_pkt(s, 4U, fs->tx_chunk,
					chunk_body + CCCI_FS_CHUNK_HDR_LEN);
		if (ret)
			return ret;
		sent += chunk_body;
	} while (sent < stream_len);

	fs->reply_cnt++;
	return 0;
}

static s32 shadow_fs_rename_dir(struct shadow_fs_state *fs, int didx,
				const char *old_dir, const char *new_dir)
{
	size_t old_len = strlen(old_dir);
	size_t new_len = strlen(new_dir);
	char updated[SHADOW_FS_MAX_PATH];
	u32 i;

	if (didx < (int)SHADOW_FS_ROOT_DIR_COUNT || !new_len ||
	    shadow_fs_is_root_dir(new_dir) ||
	    shadow_fs_find_dir(fs, new_dir) >= 0 ||
	    shadow_fs_find_file(fs, new_dir) >= 0)
		return MD_FS_FILE_EXISTS;

	if (shadow_fs_ensure_parent_dirs(fs, new_dir))
		return MD_FS_DISK_FULL;

	/* Verify no descendant path would overflow SHADOW_FS_MAX_PATH */
	for (i = 0; i < SHADOW_FS_MAX_DIRS; i++) {
		if (!fs->dir_used[i] || (int)i == didx)
			continue;
		if (shadow_fs_path_is_under(old_dir, fs->dirs[i], true) &&
		    new_len + strlen(fs->dirs[i] + old_len) >= SHADOW_FS_MAX_PATH)
			return MD_FS_PARAM_ERROR;
	}
	for (i = 0; i < SHADOW_FS_MAX_FILES; i++) {
		if (!fs->files[i].used)
			continue;
		if (shadow_fs_path_is_under(old_dir, fs->files[i].path, true) &&
		    new_len + strlen(fs->files[i].path + old_len) >= SHADOW_FS_MAX_PATH)
			return MD_FS_PARAM_ERROR;
	}

	strscpy(fs->dirs[didx], new_dir, SHADOW_FS_MAX_PATH);

	for (i = 0; i < SHADOW_FS_MAX_DIRS; i++) {
		if (!fs->dir_used[i] || (int)i == didx)
			continue;
		if (shadow_fs_path_is_under(old_dir, fs->dirs[i], true)) {
			scnprintf(updated, sizeof(updated), "%s%s", new_dir,
				  fs->dirs[i] + old_len);
			strscpy(fs->dirs[i], updated, SHADOW_FS_MAX_PATH);
		}
	}
	for (i = 0; i < SHADOW_FS_MAX_FILES; i++) {
		if (!fs->files[i].used)
			continue;
		if (shadow_fs_path_is_under(old_dir, fs->files[i].path, true)) {
			scnprintf(updated, sizeof(updated), "%s%s", new_dir,
				  fs->files[i].path + old_len);
			strscpy(fs->files[i].path, updated, SHADOW_FS_MAX_PATH);
		}
	}
	return MD_FS_NO_ERROR;
}

static void shadow_fs_xdelete_dir(struct shadow_fs_state *fs, const char *dir,
				  u32 flags)
{
	bool del_files = (flags == 0) || !!(flags & MD_FS_FILE_TYPE);
	bool del_dirs = (flags == 0) || !!(flags & MD_FS_DIR_TYPE);
	bool recursive = (flags == 0) || !!(flags & MD_FS_RECURSIVE_TYPE);
	u32 i;

	if (del_files) {
		for (i = 0; i < SHADOW_FS_MAX_FILES; i++) {
			if (fs->files[i].used &&
			    shadow_fs_path_is_under(dir, fs->files[i].path,
						    recursive))
				shadow_fs_delete_file_idx(fs, (int)i);
		}
	}

	if (del_dirs) {
		for (i = SHADOW_FS_ROOT_DIR_COUNT; i < SHADOW_FS_MAX_DIRS; i++) {
			if (!fs->dir_used[i])
				continue;
			if (!strcasecmp(fs->dirs[i], dir) ||
			    shadow_fs_path_is_under(dir, fs->dirs[i],
						    recursive))
				fs->dir_used[i] = false;
		}
	}
}

static void shadow_fs_dispatch(struct rmx3171_md1_session *s, u32 port_idx,
			       u32 op_id, const u8 *stream, u32 stream_len)
{
	struct shadow_fs_state *fs = s->fs;
	struct rpc_tlv_view in[6] = {};
	struct rpc_tlv_view out[4] = {};
	u32 argc = 0, off = 4, i;
	char path1[SHADOW_FS_MAX_PATH] = {};
	char path2[SHADOW_FS_MAX_PATH] = {};
	__le32 w0 = 0, w1 = 0, w2 = 0;
	int ret = 0;
	bool verbose;

	fs->req_cnt++;
	verbose = (fs->req_cnt <= SHADOW_FS_VERBOSE_LOG_LIMIT);
	if (fs->req_cnt == SHADOW_FS_VERBOSE_LOG_LIMIT + 1U)
		dev_info(s->dev, "%s: FS routine logging capped after %u requests (errors/totals still logged)\n",
			 s->tag, SHADOW_FS_VERBOSE_LOG_LIMIT);
	if (stream_len >= 4)
		argc = get_unaligned_le32(stream);
	if (argc > ARRAY_SIZE(in))
		argc = ARRAY_SIZE(in);

	for (i = 0; i < argc; i++) {
		u32 tlen, aligned;

		if (off + 4U > stream_len)
			break;
		tlen = get_unaligned_le32(stream + off);
		off += 4;
		aligned = ALIGN(tlen, 4U);
		if (off + tlen > stream_len)
			break;
		in[i].len = tlen;
		in[i].data = stream + off;
		off += aligned;
	}

	switch (op_id) {
	case 0x1001: { /* MD_FS_Open: in=[path, flags], out=[fh_or_err] */
		u32 flags = (argc >= 2 && in[1].data && in[1].len >= 4) ?
			    get_unaligned_le32(in[1].data) : 0;
		s32 fh;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		fh = shadow_fs_open_path(fs, path1, flags);
		if (verbose || (fh < 0 && fh != MD_FS_FILE_NOT_FOUND))
			dev_info(s->dev, "%s: FS 0x1001 Open(p=%u '%s' flags=0x%x) -> %d\n",
				 s->tag, port_idx, path1, flags, fh);
		w0 = cpu_to_le32((u32)fh);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1002: { /* MD_FS_Seek: in=[fh, off, whence], out=[pos_or_err] */
		s32 fh = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			 (s32)get_unaligned_le32(in[0].data) : -1;
		s32 soff = (argc >= 2 && in[1].data && in[1].len >= 4) ?
			   (s32)get_unaligned_le32(in[1].data) : 0;
		s32 whence = (argc >= 3 && in[2].data && in[2].len >= 4) ?
			     (s32)get_unaligned_le32(in[2].data) : 0;
		s32 res = MD_FS_INVALID_HANDLE;

		if (fh >= 1 && fh <= (s32)SHADOW_FS_MAX_FDS &&
		    fs->fds[fh - 1].used && fs->fds[fh - 1].file_idx >= 0) {
			struct shadow_fs_fd *fd = &fs->fds[fh - 1];
			struct shadow_fs_file *f = &fs->files[fd->file_idx];
			s64 npos;

			if (whence == 0)
				npos = soff;
			else if (whence == 1)
				npos = (s64)fd->pos + soff;
			else if (whence == 2)
				npos = (s64)f->size + soff;
			else
				npos = -1;

			if (npos < 0 || npos > SHADOW_FS_MAX_FILE_SIZE) {
				res = MD_FS_PARAM_ERROR;
			} else {
				fd->pos = (u32)npos;
				res = (s32)fd->pos;
			}
		}
		w0 = cpu_to_le32((u32)res);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1003: { /* MD_FS_Read: in=[fh, len], out=[err, rlen, data] */
		s32 fh = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			 (s32)get_unaligned_le32(in[0].data) : -1;
		u32 rreq = (argc >= 2 && in[1].data && in[1].len >= 4) ?
			   get_unaligned_le32(in[1].data) : 0;
		s32 err = MD_FS_INVALID_HANDLE;
		u32 rlen = 0;
		const u8 *rdata = NULL;

		if (rreq > 16384U)
			rreq = 16384U;
		if (fh >= 1 && fh <= (s32)SHADOW_FS_MAX_FDS &&
		    fs->fds[fh - 1].used && fs->fds[fh - 1].file_idx >= 0) {
			struct shadow_fs_fd *fd = &fs->fds[fh - 1];
			struct shadow_fs_file *f = &fs->files[fd->file_idx];

			err = MD_FS_NO_ERROR;
			if (fd->pos < f->size && f->data) {
				rlen = min(rreq, f->size - fd->pos);
				rdata = f->data + fd->pos;
				fd->pos += rlen;
			}
		}
		w0 = cpu_to_le32((u32)err);
		w1 = cpu_to_le32(rlen);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&w1 };
		out[2] = (struct rpc_tlv_view){ rlen, rdata };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 3, out);
		break;
	}
	case 0x1004: { /* MD_FS_Write (RAM shadow ONLY, ZERO eMMC!): in=[fh, data, len], out=[err, written] */
		s32 fh = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			 (s32)get_unaligned_le32(in[0].data) : -1;
		u32 wlen = (argc >= 3 && in[2].data && in[2].len >= 4) ?
			   get_unaligned_le32(in[2].data) : in[1].len;
		s32 err = MD_FS_INVALID_HANDLE;
		u32 written = 0;

		if (wlen > in[1].len)
			wlen = in[1].len;
		if (fh >= 1 && fh <= (s32)SHADOW_FS_MAX_FDS &&
		    fs->fds[fh - 1].used && fs->fds[fh - 1].file_idx >= 0) {
			struct shadow_fs_fd *fd = &fs->fds[fh - 1];
			struct shadow_fs_file *f = &fs->files[fd->file_idx];
			u64 end_pos = (u64)fd->pos + wlen;

			if (end_pos > SHADOW_FS_MAX_FILE_SIZE) {
				err = MD_FS_DISK_FULL;
			} else {
				if (end_pos > f->cap) {
					u32 new_cap = ALIGN((u32)end_pos, 256U);
					u32 delta = new_cap - f->cap;
					u8 *nbuf;

					if (delta > SHADOW_FS_MAX_TOTAL_BYTES -
					    fs->total_bytes) {
						err = MD_FS_DISK_FULL;
						goto write_reply;
					}
					nbuf = kvzalloc(new_cap, GFP_KERNEL);
					if (!nbuf) {
						err = MD_FS_DISK_FULL;
						goto write_reply;
					}
					if (f->data && f->size)
						memcpy(nbuf, f->data, f->size);
					kvfree(f->data);
					f->data = nbuf;
					f->cap = new_cap;
					fs->total_bytes += delta;
				}
				if (fd->pos > f->size && f->data)
					memset(f->data + f->size, 0,
					       fd->pos - f->size);
				if (wlen && in[1].data)
					memcpy(f->data + fd->pos, in[1].data,
					       wlen);
				fd->pos = (u32)end_pos;
				if (fd->pos > f->size)
					f->size = fd->pos;
				written = wlen;
				err = MD_FS_NO_ERROR;
			}
		}
write_reply:
		if (err != MD_FS_NO_ERROR)
			dev_warn(s->dev, "%s: FS 0x1004 Write(fh=%d len=%u) -> err=%d\n",
				 s->tag, fh, wlen, err);
		w0 = cpu_to_le32((u32)err);
		w1 = cpu_to_le32(written);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&w1 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 2, out);
		break;
	}
	case 0x1005: { /* MD_FS_Close */
		s32 fh = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			 (s32)get_unaligned_le32(in[0].data) : -1;

		if (fh >= 1 && fh <= (s32)SHADOW_FS_MAX_FDS)
			fs->fds[fh - 1].used = false;
		w0 = cpu_to_le32(MD_FS_NO_ERROR);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1006: { /* MD_FS_CloseAll */
		for (i = 0; i < SHADOW_FS_MAX_FDS; i++)
			fs->fds[i].used = false;
		for (i = 0; i < SHADOW_FS_MAX_FINDS; i++)
			fs->finds[i].used = false;
		w0 = cpu_to_le32(MD_FS_NO_ERROR);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1007: { /* MD_FS_CreateDir */
		s32 rc = MD_FS_PARAM_ERROR;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		if (path1[0]) {
			if (shadow_fs_ensure_parent_dirs(fs, path1) ||
			    shadow_fs_add_dir(fs, path1))
				rc = MD_FS_DISK_FULL;
			else
				rc = MD_FS_NO_ERROR;
		}
		if (verbose || rc != MD_FS_NO_ERROR)
			dev_info(s->dev, "%s: FS 0x1007 CreateDir('%s') -> %d\n",
				 s->tag, path1, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1008: { /* MD_FS_RemoveDir (preserve Z:\, X:\, Y:\ roots) */
		int didx;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		didx = shadow_fs_find_dir(fs, path1);
		if (didx >= (int)SHADOW_FS_ROOT_DIR_COUNT)
			fs->dir_used[didx] = false;
		if (verbose)
			dev_info(s->dev, "%s: FS 0x1008 RemoveDir('%s') -> 0\n",
				 s->tag, path1);
		w0 = cpu_to_le32(MD_FS_NO_ERROR);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1009: { /* MD_FS_GetFileSize: in=[fh], out=[err, size] */
		s32 fh = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			 (s32)get_unaligned_le32(in[0].data) : -1;
		s32 err = MD_FS_INVALID_HANDLE;
		u32 fsz = 0;

		if (fh >= 1 && fh <= (s32)SHADOW_FS_MAX_FDS &&
		    fs->fds[fh - 1].used && fs->fds[fh - 1].file_idx >= 0) {
			err = MD_FS_NO_ERROR;
			fsz = fs->files[fs->fds[fh - 1].file_idx].size;
		}
		w0 = cpu_to_le32((u32)err);
		w1 = cpu_to_le32(fsz);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&w1 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 2, out);
		break;
	}
	case 0x100a: { /* MD_FS_GetFolderSize: in=[path, flags], out=[size_or_err] */
		s32 rc = MD_FS_PATH_NOT_FOUND;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		if (shadow_fs_find_dir(fs, path1) >= 0) {
			u64 total = 0;

			for (i = 0; i < SHADOW_FS_MAX_FILES; i++) {
				if (fs->files[i].used &&
				    shadow_fs_path_is_under(path1,
							    fs->files[i].path,
							    true))
					total += fs->files[i].size;
			}
			rc = (s32)min_t(u64, total, (u64)S32_MAX);
		}
		if (verbose)
			dev_info(s->dev, "%s: FS 0x100a GetFolderSize('%s') -> %d\n",
				 s->tag, path1, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x100b: /* MD_FS_Rename */
	case 0x100c: { /* MD_FS_Move */
		s32 rc = MD_FS_FILE_NOT_FOUND;
		int fidx, didx;

		if (argc >= 2) {
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
			utf16le_to_ascii_path(in[1].data, in[1].len, path2,
					      sizeof(path2));
		}
		fidx = shadow_fs_find_file(fs, path1);
		if (fidx >= 0 && path2[0]) {
			if (op_id == 0x100c && shadow_fs_find_dir(fs, path2) >= 0) {
				const char *base = strrchr(path1, '\\');
				char joined[SHADOW_FS_MAX_PATH];

				base = base ? base + 1 : path1;
				if (shadow_fs_is_root_dir(path2))
					scnprintf(joined, sizeof(joined),
						  "%s%s", path2, base);
				else
					scnprintf(joined, sizeof(joined),
						  "%s\\%s", path2, base);
				strscpy(path2, joined, sizeof(path2));
			}
			if (shadow_fs_ensure_parent_dirs(fs, path2)) {
				rc = MD_FS_DISK_FULL;
			} else {
				int dst_idx = shadow_fs_find_file(fs, path2);

				if (dst_idx >= 0 && dst_idx != fidx)
					shadow_fs_delete_file_idx(fs, dst_idx);
				strscpy(fs->files[fidx].path, path2,
					SHADOW_FS_MAX_PATH);
				rc = MD_FS_NO_ERROR;
			}
		} else if (path2[0]) {
			didx = shadow_fs_find_dir(fs, path1);
			if (didx >= 0)
				rc = shadow_fs_rename_dir(fs, didx, path1, path2);
		}
		if (verbose)
			dev_info(s->dev, "%s: FS 0x%04x '%s' -> '%s' rc=%d\n",
				 s->tag, op_id, path1, path2, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x100d: { /* MD_FS_Count: in=[path, flags], out=[count_or_err] */
		u32 flags = (argc >= 2 && in[1].data && in[1].len >= 4) ?
			    get_unaligned_le32(in[1].data) : 0;
		s32 rc = MD_FS_PATH_NOT_FOUND;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		if (shadow_fs_find_dir(fs, path1) >= 0) {
			bool cnt_files = (flags == 0) || !!(flags & MD_FS_FILE_TYPE);
			bool cnt_dirs = (flags == 0) || !!(flags & MD_FS_DIR_TYPE);
			bool recursive = !!(flags & MD_FS_RECURSIVE_TYPE);
			s32 cnt = 0;

			if (cnt_files) {
				for (i = 0; i < SHADOW_FS_MAX_FILES; i++) {
					if (fs->files[i].used &&
					    shadow_fs_path_is_under(path1,
								    fs->files[i].path,
								    recursive))
						cnt++;
				}
			}
			if (cnt_dirs) {
				for (i = SHADOW_FS_ROOT_DIR_COUNT;
				     i < SHADOW_FS_MAX_DIRS; i++) {
					if (fs->dir_used[i] &&
					    shadow_fs_path_is_under(path1,
								    fs->dirs[i],
								    recursive))
						cnt++;
				}
			}
			rc = cnt;
		}
		if (verbose)
			dev_info(s->dev, "%s: FS 0x100d Count('%s' flags=0x%x) -> %d\n",
				 s->tag, path1, flags, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x100e: { /* MD_FS_GetDiskInfo: out=[err(4B), FS_DiskInfo(84B)] */
		u8 dinfo[84] = {};
		u32 avail = (fs->total_bytes < SHADOW_FS_MAX_TOTAL_BYTES) ?
			    (SHADOW_FS_MAX_TOTAL_BYTES - fs->total_bytes) : 0;
		u32 free_clusters = avail / 4096U;
		char drv = 'Z';

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		if (path1[0] && shadow_fs_is_valid_drive(path1[0]))
			drv = path1[0];
		/*
		 * Exact FS_DiskInfo geometry offsets verified in md1rom
		 * (nvram_init + nvram_get_disk_file_info + MD_FS_GetDiskInfo):
		 *   +0x18 DriveLetter,
		 *   +0x30 BytesPerSector=512, +0x34 SectorsPerCluster=8 -> 4096 B
		 *   +0x38 TotalClusters=4096, +0x3c BadClusters=0,
		 *   +0x40 FreeClusters=avail/4096 (<= 3072 = 12 MiB).
		 */
		dinfo[0x18] = (u8)drv;
		put_unaligned_le32(512U, dinfo + 0x30);
		put_unaligned_le32(8U, dinfo + 0x34);
		put_unaligned_le32(4096U, dinfo + 0x38);
		put_unaligned_le32(0U, dinfo + 0x3c);
		put_unaligned_le32(free_clusters, dinfo + 0x40);
		if (verbose)
			dev_info(s->dev, "%s: FS 0x100e GetDiskInfo('%s' drv=%c) -> 0 (free=%u clusters)\n",
				 s->tag, path1, drv, free_clusters);
		w0 = cpu_to_le32(MD_FS_NO_ERROR);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		out[1] = (struct rpc_tlv_view){ sizeof(dinfo), dinfo };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 2, out);
		break;
	}
	case 0x100f: /* MD_FS_Delete */
	case 0x1018: { /* MD_FS_XDelete */
		u32 flags = (op_id == 0x1018 && argc >= 2 && in[1].data &&
			     in[1].len >= 4) ?
			    get_unaligned_le32(in[1].data) : 0;
		int fidx;
		s32 rc = MD_FS_FILE_NOT_FOUND;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		fidx = shadow_fs_find_file(fs, path1);
		if (fidx >= 0) {
			shadow_fs_delete_file_idx(fs, fidx);
			rc = MD_FS_NO_ERROR;
		} else if (op_id == 0x1018) {
			if (shadow_fs_find_dir(fs, path1) >= 0)
				shadow_fs_xdelete_dir(fs, path1, flags);
			rc = MD_FS_NO_ERROR;
		}
		if (verbose)
			dev_info(s->dev, "%s: FS 0x%04x Delete('%s' flags=0x%x) -> %d\n",
				 s->tag, op_id, path1, flags, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1010: { /* MD_FS_GetAttributes */
		s32 rc = MD_FS_FILE_NOT_FOUND;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		if (shadow_fs_find_dir(fs, path1) >= 0)
			rc = (s32)MD_FS_ATTR_DIR;
		else if (shadow_fs_find_file(fs, path1) >= 0)
			rc = (s32)MD_FS_ATTR_ARCHIVE;
		if (verbose)
			dev_info(s->dev, "%s: FS 0x1010 GetAttr('%s') -> %d\n",
				 s->tag, path1, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1011: { /* MD_FS_OpenHint: in=[path, flags, hint], out=[fh_or_err, hint(8B)] */
		u32 flags = (argc >= 2 && in[1].data && in[1].len >= 4) ?
			    get_unaligned_le32(in[1].data) : 0;
		u8 hint[8] = {};
		s32 fh;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		fh = shadow_fs_open_path(fs, path1, flags);
		if (verbose || (fh < 0 && fh != MD_FS_FILE_NOT_FOUND))
			dev_info(s->dev, "%s: FS 0x1011 OpenHint(p=%u '%s' flags=0x%x) -> %d\n",
				 s->tag, port_idx, path1, flags, fh);
		w0 = cpu_to_le32((u32)fh);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		out[1] = (struct rpc_tlv_view){ sizeof(hint), hint };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 2, out);
		break;
	}
	case 0x1012: { /* MD_FS_FindFirst: out=[fh_or_err(4B), dos(<=52B), name] */
		u32 req_attr = 0, mask_attr = 0, max_len = 0, name_bytes = 0;
		const char *pat = NULL;
		s32 rc = MD_FS_NO_MORE_FILES;
		int slot = -1;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		if (argc >= 2 && in[1].data && in[1].len >= 1)
			req_attr = (in[1].len >= 4) ?
				   get_unaligned_le32(in[1].data) :
				   in[1].data[0];
		if (argc >= 3 && in[2].data && in[2].len >= 1)
			mask_attr = (in[2].len >= 4) ?
				    get_unaligned_le32(in[2].data) :
				    in[2].data[0];
		if (argc >= 4 && in[3].data && in[3].len >= 4)
			max_len = get_unaligned_le32(in[3].data);

		if (shadow_fs_split_parent_name(path1, path2, sizeof(path2),
						&pat) &&
		    shadow_fs_find_dir(fs, path2) >= 0) {
			for (i = 0; i < SHADOW_FS_MAX_FINDS; i++) {
				if (!fs->finds[i].used) {
					slot = (int)i;
					break;
				}
			}
			if (slot < 0) {
				rc = MD_FS_TOO_MANY_FILES;
			} else {
				struct shadow_fs_find *f = &fs->finds[slot];

				f->used = true;
				strscpy(f->dir, path2, sizeof(f->dir));
				strscpy(f->pattern, pat, sizeof(f->pattern));
				f->req_attr = req_attr;
				f->mask_attr = mask_attr;
				f->next_idx = 0;
				if (shadow_fs_find_advance(fs, f, max_len,
							   &name_bytes)) {
					rc = (s32)(slot + 1);
				} else {
					f->used = false;
					rc = MD_FS_NO_MORE_FILES;
				}
			}
		}
		if (verbose)
			dev_info(s->dev, "%s: FS 0x1012 FindFirst('%s' attr=0x%x mask=0x%x) -> %d\n",
				 s->tag, path1, req_attr, mask_attr, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		if (rc > 0) {
			out[1] = (struct rpc_tlv_view){
				SHADOW_FS_DOS_ENTRY_LEN, fs->find_dos_buf
			};
			out[2] = (struct rpc_tlv_view){
				name_bytes, fs->find_name_buf
			};
		} else {
			out[1] = (struct rpc_tlv_view){ 0, NULL };
			out[2] = (struct rpc_tlv_view){ 0, NULL };
		}
		ret = shadow_fs_send_reply(s, port_idx, op_id, 3, out);
		break;
	}
	case 0x1013: { /* MD_FS_FindNext: in=[fh, max_len], out=[err(4B), dos(<=52B), name] */
		s32 fh = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			 (s32)get_unaligned_le32(in[0].data) : -1;
		u32 max_len = (argc >= 2 && in[1].data && in[1].len >= 4) ?
			      get_unaligned_le32(in[1].data) : 0;
		u32 name_bytes = 0;
		s32 rc = MD_FS_INVALID_HANDLE;

		if (fh >= 1 && fh <= (s32)SHADOW_FS_MAX_FINDS &&
		    fs->finds[fh - 1].used) {
			if (shadow_fs_find_advance(fs, &fs->finds[fh - 1],
						   max_len, &name_bytes))
				rc = MD_FS_NO_ERROR;
			else
				rc = MD_FS_NO_MORE_FILES;
		}
		if (verbose)
			dev_info(s->dev, "%s: FS 0x1013 FindNext(fh=%d) -> %d\n",
				 s->tag, fh, rc);
		w0 = cpu_to_le32((u32)rc);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		if (rc == MD_FS_NO_ERROR) {
			out[1] = (struct rpc_tlv_view){
				SHADOW_FS_DOS_ENTRY_LEN, fs->find_dos_buf
			};
			out[2] = (struct rpc_tlv_view){
				name_bytes, fs->find_name_buf
			};
		} else {
			out[1] = (struct rpc_tlv_view){ 0, NULL };
			out[2] = (struct rpc_tlv_view){ 0, NULL };
		}
		ret = shadow_fs_send_reply(s, port_idx, op_id, 3, out);
		break;
	}
	case 0x1014: { /* MD_FS_FindClose */
		s32 fh = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			 (s32)get_unaligned_le32(in[0].data) : -1;

		if (fh >= 1 && fh <= (s32)SHADOW_FS_MAX_FINDS)
			fs->finds[fh - 1].used = false;
		w0 = cpu_to_le32(MD_FS_NO_ERROR);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x1015: /* MD_FS_LockFAT */
	case 0x1016: /* MD_FS_UnlockAll */
	case 0x1019: /* MD_FS_ClearDiskFlag */
	case 0x101c: /* MD_FS_SetDiskFlag */
	case 0x1021: /* MD_FS_Restore */
		if (verbose && op_id == 0x1021)
			dev_info(s->dev, "%s: FS 0x1021 Restore -> 0\n", s->tag);
		w0 = cpu_to_le32(MD_FS_NO_ERROR);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	case 0x1017: /* MD_FS_ShutDown: argc=0 word, 0 TLVs */
		dev_info(s->dev, "%s: FS 0x1017 ShutDown\n", s->tag);
		ret = shadow_fs_send_reply(s, port_idx, op_id, 0, NULL);
		break;
	case 0x101a: { /* MD_FS_GetDrive -> 'Z' (0x5a) */
		u32 dtype = (argc >= 1 && in[0].data && in[0].len >= 4) ?
			    get_unaligned_le32(in[0].data) : 0;
		u32 serial = (argc >= 2 && in[1].data && in[1].len >= 4) ?
			     get_unaligned_le32(in[1].data) : 0;
		u32 alt = (argc >= 3 && in[2].data && in[2].len >= 4) ?
			  get_unaligned_le32(in[2].data) : 0;

		w0 = cpu_to_le32((u32)'Z');
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		if (verbose)
			dev_info(s->dev, "%s: FS 0x101a GetDrive(type=0x%x serial=%u alt=0x%x) -> 'Z'\n",
				 s->tag, dtype, serial, alt);
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}
	case 0x101b: /* MD_FS_GetClusterSize -> 4096 */
		w0 = cpu_to_le32(4096U);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		if (verbose)
			dev_info(s->dev, "%s: FS 0x101b GetClusterSize -> 4096\n", s->tag);
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	case 0x101d: /* MD_FS_OTPWrite (blocked: strictly volatile RAM, zero eMMC/OTP writes) */
	case 0x1020: /* MD_FS_OTPLock (blocked) */
		if (verbose)
			dev_info(s->dev, "%s: FS 0x%04x OTP write/lock blocked -> -1\n",
				 s->tag, op_id);
		w0 = cpu_to_le32((u32)MD_FS_ERROR_RESERVED);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	case 0x101e: /* MD_FS_OTPRead: out=[err(4B), data] */
		if (verbose)
			dev_info(s->dev, "%s: FS 0x101e OTPRead -> -1\n", s->tag);
		w0 = cpu_to_le32((u32)MD_FS_ERROR_RESERVED);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		out[1] = (struct rpc_tlv_view){ 0, NULL };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 2, out);
		break;
	case 0x101f: /* MD_FS_OTPQueryLength: out=[err(4B), len(4B)] */
		if (verbose)
			dev_info(s->dev, "%s: FS 0x101f OTPQueryLength -> -1 (len=0)\n",
				 s->tag);
		w0 = cpu_to_le32((u32)MD_FS_ERROR_RESERVED);
		w1 = cpu_to_le32(0U);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		out[1] = (struct rpc_tlv_view){ 4, (const u8 *)&w1 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 2, out);
		break;
	case 0x1022: { /* MD_FS_CMPT_Read: strictly argc=4, tlv[0]=8B {op_flag, fs_ret} */
		__le32 t0[2];
		u32 op_flag = 0, done_flag = 0, fsize = 0, rbytes = 0;
		s32 fs_ret = MD_FS_FILE_NOT_FOUND;
		const u8 *rdata = NULL;
		int fidx;

		if (argc >= 1)
			utf16le_to_ascii_path(in[0].data, in[0].len, path1,
					      sizeof(path1));
		if (argc >= 2 && in[1].data && in[1].len >= 40)
			op_flag = get_unaligned_le32(in[1].data + 0);

		fidx = shadow_fs_find_file(fs, path1);
		if (fidx >= 0 && argc >= 2 && in[1].data && in[1].len >= 40) {
			struct shadow_fs_file *f = &fs->files[fidx];
			s32 seek_off = (s32)get_unaligned_le32(in[1].data + 20);
			s32 seek_wh = (s32)get_unaligned_le32(in[1].data + 24);
			u32 req_len = get_unaligned_le32(in[1].data + 32);
			u32 cur_pos = 0;

			if (req_len > 16384U)
				req_len = 16384U;

			fs_ret = MD_FS_NO_ERROR;
			if (op_flag & MD_FS_CMPT_OP_OPEN)
				done_flag |= MD_FS_CMPT_OP_OPEN;
			if (op_flag & MD_FS_CMPT_OP_GETFILESIZE) {
				fsize = f->size;
				done_flag |= MD_FS_CMPT_OP_GETFILESIZE;
			}
			if (op_flag & MD_FS_CMPT_OP_SEEK) {
				s64 np = (seek_wh == 2) ? (s64)f->size + seek_off :
					 (s64)seek_off;
				if (np < 0)
					np = 0;
				cur_pos = (u32)min_t(s64, np, f->size);
				done_flag |= MD_FS_CMPT_OP_SEEK;
			}
			if (op_flag & MD_FS_CMPT_OP_READ) {
				if (cur_pos < f->size && f->data) {
					rbytes = min(req_len, f->size - cur_pos);
					rdata = f->data + cur_pos;
				}
				done_flag |= MD_FS_CMPT_OP_READ;
			}
			if (op_flag & MD_FS_CMPT_OP_CLOSE)
				done_flag |= MD_FS_CMPT_OP_CLOSE;
		}
		if (verbose)
			dev_info(s->dev, "%s: FS 0x1022 CMPT_Read('%s' op=0x%x) -> done=0x%x rc=%d fsz=%u rbytes=%u\n",
				 s->tag, path1, op_flag, done_flag, fs_ret,
				 fsize, rbytes);
		t0[0] = cpu_to_le32(done_flag);
		t0[1] = cpu_to_le32((u32)fs_ret);
		w1 = cpu_to_le32(fsize);
		w2 = cpu_to_le32(rbytes);
		out[0] = (struct rpc_tlv_view){ 8, (const u8 *)t0 };
		out[1] = (struct rpc_tlv_view){
			(done_flag & MD_FS_CMPT_OP_GETFILESIZE) ? 4U : 0U,
			(const u8 *)&w1
		};
		out[2] = (struct rpc_tlv_view){
			(done_flag & MD_FS_CMPT_OP_READ) ? 4U : 0U,
			(const u8 *)&w2
		};
		out[3] = (struct rpc_tlv_view){
			(done_flag & MD_FS_CMPT_OP_READ) ? rbytes : 0U,
			rdata
		};
		ret = shadow_fs_send_reply(s, port_idx, op_id, 4, out);
		break;
	}
	default:
		dev_warn(s->dev, "%s: FS unknown op=0x%04x argc=%u -> -1\n",
			 s->tag, op_id, argc);
		w0 = cpu_to_le32((u32)MD_FS_ERROR_RESERVED);
		out[0] = (struct rpc_tlv_view){ 4, (const u8 *)&w0 };
		ret = shadow_fs_send_reply(s, port_idx, op_id, 1, out);
		break;
	}

	if (ret)
		dev_warn(s->dev, "%s: FS op=0x%04x reply tx failed: %d\n",
			 s->tag, op_id, ret);
}

static void md1_handle_fs_chunk(struct rmx3171_md1_session *s, const u8 *pkt,
				u32 pkt_len)
{
	struct ccci_header hdr;
	struct shadow_fs_reasm *ra;
	u32 d0, d1, port_idx, op_id, body_len;

	if (!s->fs || pkt_len < CCCI_FS_CHUNK_HDR_LEN) {
		dev_warn(s->dev, "%s: FS short chunk len=%u\n", s->tag, pkt_len);
		return;
	}

	memcpy(&hdr, pkt, sizeof(hdr));
	d0 = le32_to_cpu(hdr.data[0]);
	d1 = le32_to_cpu(hdr.data[1]);
	port_idx = le32_to_cpu(hdr.reserved);
	op_id = get_unaligned_le32(pkt + 16);

	if (port_idx >= CCCI_FS_MAX_PORTS) {
		dev_warn(s->dev, "%s: FS bad port_idx=%u op=0x%04x\n",
			 s->tag, port_idx, op_id);
		return;
	}

	body_len = (d1 >= CCCI_FS_CHUNK_HDR_LEN && d1 <= pkt_len) ?
		   (d1 - CCCI_FS_CHUNK_HDR_LEN) :
		   (pkt_len - CCCI_FS_CHUNK_HDR_LEN);
	ra = &s->fs->reasm[port_idx];

	if (!ra->active) {
		ra->active = true;
		ra->fs_op_id = op_id;
		ra->len = 0;
	}

	if (ra->len + body_len > CCCI_FS_MAX_STREAM_LEN) {
		dev_warn(s->dev, "%s: FS port=%u stream overflow (%u + %u)\n",
			 s->tag, port_idx, ra->len, body_len);
		ra->active = false;
		ra->len = 0;
		return;
	}

	if (body_len)
		memcpy(ra->buf + ra->len, pkt + CCCI_FS_CHUNK_HDR_LEN, body_len);
	ra->len += body_len;

	if (!(d0 & CCCI_FS_MORE_CHUNKS_BIT)) {
		u32 total = ra->len;
		u32 final_op = ra->fs_op_id;

		ra->active = false;
		ra->len = 0;
		shadow_fs_dispatch(s, port_idx, final_op, ra->buf, total);
	}
}

static const char *md1_ch_name(u16 ch)
{
	switch (ch) {
	case CCCI_CH_CONTROL_RX:
		return "ccci_ctrl";
	case CCCI_CH_SYSTEM_RX:
		return "ccci_sys";
	case CCCI_CH_AUD_RX:
		return "ccci_aud";
	case CCCI_CH_MD_LOG_RX:
		return "ccci_md_log_ctrl";
	case CCCI_CH_AT_RX:
		return "ttyC0_at";
	case CCCI_CH_FS_RX:
		return "ccci_fs";
	case CCCI_CH_RPC_RX:
		return "ccci_rpc";
	case CCCI_CH_IPC_RX:
		return "ccci_ipc";
	case CCCI_CH_MD_LOG_DATA_RX:
		return "ccci_md_log_data";
	case 57:
		return "ccci_imsa";
	case 59:
		return "ccci_imsdc";
	case CCCI_CH_POLL_RX:
		return "ccci_poll";
	case 167:
		return "ccci_c2k_agps";
	case 169:
		return "ccci_imsm";
	case 171:
		return "ccci_woa";
	default:
		return "other";
	}
}

static void md1_format_ascii_preview(const u8 *buf, u32 len, char *out,
				     size_t out_sz)
{
	size_t pos = 0;
	u32 i;

	if (!out_sz)
		return;
	for (i = 0; i < len && pos + 1 < out_sz; i++) {
		u8 c = buf[i];

		if (c == '\r') {
			if (pos + 2 >= out_sz)
				break;
			out[pos++] = '\\';
			out[pos++] = 'r';
		} else if (c == '\n') {
			if (pos + 2 >= out_sz)
				break;
			out[pos++] = '\\';
			out[pos++] = 'n';
		} else if (c >= 0x20 && c <= 0x7e) {
			out[pos++] = (char)c;
		} else {
			out[pos++] = '.';
		}
	}
	out[pos] = '\0';
}

static int md1_send_sys_msg(struct rmx3171_md1_session *s, u32 msg_id, u32 rsv)
{
	struct ccci_header hdr;

	hdr.data[0] = cpu_to_le32(CCCI_MAGIC_NUM);
	hdr.data[1] = cpu_to_le32(msg_id);
	hdr.channel = cpu_to_le32(md1_encode_tx_ch_seq(s, CCCI_CH_SYSTEM_TX));
	hdr.reserved = cpu_to_le32(rsv);

	return ccif_rb_write_pkt(s, 0U, &hdr, sizeof(hdr));
}

#if IS_ENABLED(CONFIG_WWAN)
static int md1_send_status_poll(struct rmx3171_md1_session *s)
{
	struct ccci_header hdr;

	hdr.data[0] = cpu_to_le32(CCCI_MAGIC_NUM);
	hdr.data[1] = cpu_to_le32(0);
	hdr.channel = cpu_to_le32(md1_encode_tx_ch_seq(s, CCCI_CH_STATUS_TX));
	hdr.reserved = cpu_to_le32(0);

	return ccif_rb_write_pkt(s, 0U, &hdr, sizeof(hdr));
}
#endif

static int md1_send_at_cmd(struct rmx3171_md1_session *s, const char *cmd)
{
	u8 pkt[sizeof(struct ccci_header) + 256];
	struct ccci_header hdr;
	size_t cmd_len = strlen(cmd);
	int ret;

	if (!cmd_len || cmd_len > 256)
		return -EINVAL;

	hdr.data[0] = cpu_to_le32(0);
	hdr.data[1] = cpu_to_le32(sizeof(hdr) + (u32)cmd_len);
	hdr.channel = cpu_to_le32(md1_encode_tx_ch_seq(s, CCCI_CH_AT_TX));
	hdr.reserved = cpu_to_le32(0);

	memcpy(pkt, &hdr, sizeof(hdr));
	memcpy(pkt + sizeof(hdr), cmd, cmd_len);

	ret = ccif_rb_write_pkt(s, 5U, pkt, sizeof(hdr) + (u32)cmd_len);
	if (!ret)
		s->at_tx_cnt++;
	return ret;
}

#if IS_ENABLED(CONFIG_WWAN)
static void md1_wwan_deliver_at_rx(struct rmx3171_md1_session *s,
				   const u8 *payload, u32 plen)
{
	struct sk_buff *skb;

	if (!plen)
		return;

	skb = alloc_skb(plen, GFP_KERNEL);
	if (!skb)
		return;
	skb_put_data(skb, payload, plen);

	spin_lock(&s->at_rx_lock);
	if (s->at_closing) {
		spin_unlock(&s->at_rx_lock);
		kfree_skb(skb);
		return;
	}

	if (s->at_open && s->at_port) {
		wwan_port_rx(s->at_port, skb);
	} else {
		if (skb_queue_len(&s->at_early_rxq) >= WWAN_AT_EARLY_RXQ_MAX)
			kfree_skb(__skb_dequeue(&s->at_early_rxq));
		__skb_queue_tail(&s->at_early_rxq, skb);
	}
	spin_unlock(&s->at_rx_lock);
}
#else
static void md1_wwan_deliver_at_rx(struct rmx3171_md1_session *s,
				   const u8 *payload, u32 plen)
{
}
#endif

static bool md1_is_wake_at_urc(const u8 *payload, u32 plen)
{
	char buf[257];
	u32 copy_len = min_t(u32, plen, sizeof(buf) - 1U);

	if (!copy_len)
		return false;

	memcpy(buf, payload, copy_len);
	buf[copy_len] = '\0';

	return strnstr(buf, "RING", copy_len) ||
	       strnstr(buf, "+CLIP:", copy_len) ||
	       strnstr(buf, "+CRING:", copy_len) ||
	       strnstr(buf, "+ECPI:", copy_len) ||
	       strnstr(buf, "+CMTI:", copy_len) ||
	       strnstr(buf, "+CMT:", copy_len) ||
	       strnstr(buf, "+CBM:", copy_len) ||
	       strnstr(buf, "+CDS:", copy_len);
}

static void md1_handle_at_rx(struct rmx3171_md1_session *s, const u8 *pkt,
			     u32 pkt_len, u16 seq,
			     const struct ccci_header *hdr)
{
	u32 d1 = le32_to_cpu(hdr->data[1]);
	u32 total = (d1 >= sizeof(*hdr) && d1 <= pkt_len) ? d1 : pkt_len;
	u32 plen = total - sizeof(*hdr);
	const u8 *payload = pkt + sizeof(*hdr);
	u32 elapsed_ms = jiffies_to_msecs(jiffies - s->start_jiffies);
	char ascii[256];
	char raw[257];
	char lat[32] = "";
	u32 copy_len = min_t(u32, plen, sizeof(raw) - 1U);

	s->at_rx_cnt++;
	if (s->persist_wwan) {
		if (s->wakeup_inited && md1_is_wake_at_urc(payload, plen)) {
			pm_wakeup_event(s->dev, CCIF_AT_URC_WAKE_EVENT_MS);
			dev_info_ratelimited(s->dev,
					     "%s: wake-worthy AT URC received (len=%u); holding wakeup %ums\n",
					     s->tag, plen,
					     CCIF_AT_URC_WAKE_EVENT_MS);
		}
		dev_dbg(s->dev, "%s: +%ums AT RX[%u] seq=%u len=%u\n",
			s->tag, elapsed_ms, s->at_rx_cnt, seq, plen);
		md1_wwan_deliver_at_rx(s, payload, plen);
		return;
	}

	md1_format_ascii_preview(payload, plen, ascii, sizeof(ascii));
	if (s->at_cmd_active)
		scnprintf(lat, sizeof(lat), " (dt=%ums)",
			  jiffies_to_msecs(jiffies - s->at_cmd_start_jiffies));

	dev_info(s->dev, "%s: +%ums AT RX[%u] seq=%u len=%u%s: \"%s\"\n",
		 s->tag, elapsed_ms, s->at_rx_cnt, seq, plen, lat, ascii);

	if (s->at_cmd_active && !s->at_cmd_done && copy_len > 0) {
		memcpy(raw, payload, copy_len);
		raw[copy_len] = '\0';
		if (strnstr(raw, "OK\r\n", copy_len) ||
		    strnstr(raw, "\r\nOK", copy_len) ||
		    strnstr(raw, "ERROR\r\n", copy_len) ||
		    strnstr(raw, "\r\nERROR", copy_len) ||
		    strnstr(raw, "+CME ERROR", copy_len) ||
		    strnstr(raw, "+CMS ERROR", copy_len)) {
			s->at_cmd_done = true;
			s->at_cmd_done_jiffies = jiffies;
		}
	}
}

static void md1_drain_ringq(struct rmx3171_md1_session *s, u32 q, u8 *pkt_buf,
			    size_t pkt_buf_sz)
{
	int dlen;
	u32 budget = 64;

	if (q >= CCIF_RINGQ_COUNT || !s->rb_norm[q])
		return;

	while (budget--) {
		dlen = ccif_rb_readable(s->rb_norm[q]);
		if (dlen == 0)
			break;
		if (dlen < 0) {
			dev_warn(s->dev, "%s: ringbuf Q%u readable err=%d\n",
				 s->tag, q, dlen);
			break;
		}
		if ((size_t)dlen > pkt_buf_sz) {
			struct ccci_ringbuf *rb = s->rb_norm[q];
			u32 len = le32_to_cpu(READ_ONCE(rb->rx_control.length));
			u32 r = le32_to_cpu(READ_ONCE(rb->rx_control.read));
			u32 pkg_len = ((u32)dlen + 0x17U) & ~7U;

			dev_warn(s->dev, "%s: ringbuf Q%u pkt too large (%d > %zu); skipping\n",
				 s->tag, q, dlen, pkt_buf_sz);
			WRITE_ONCE(rb->rx_control.read,
				   cpu_to_le32((r + pkg_len) % len));
			mb();
			continue;
		}

		ccif_rb_read_and_advance(s->rb_norm[q], pkt_buf, (u32)dlen);

		if (dlen >= (int)sizeof(struct ccci_header)) {
			struct ccci_header hdr;
			u32 w2, d0, d1, rsv;
			u16 ch, seq;

			memcpy(&hdr, pkt_buf, sizeof(hdr));
			w2 = le32_to_cpu(hdr.channel);
			d0 = le32_to_cpu(hdr.data[0]);
			d1 = le32_to_cpu(hdr.data[1]);
			rsv = le32_to_cpu(hdr.reserved);
			ch = w2 & 0xffffU;
			seq = (w2 >> 16) & 0x7fffU;

			if (ch == CCCI_CH_RPC_RX) {
				md1_handle_rpc_pkt(s, pkt_buf, (u32)dlen);
			} else if (ch == CCCI_CH_FS_RX) {
				md1_handle_fs_chunk(s, pkt_buf, (u32)dlen);
			} else if (ch == CCCI_CH_CONTROL_RX) {
				unsigned int elapsed_ms =
					jiffies_to_msecs(jiffies -
							 s->start_jiffies);

				dev_info(s->dev, "%s: +%ums Q%u CTRL seq=%u len=%d d0=0x%08x d1=0x%08x rsv=0x%08x\n",
					 s->tag, elapsed_ms, q, seq, dlen,
					 d0, d1, rsv);
				if (d0 == CCCI_MAGIC_NUM &&
				    d1 == MD_INIT_START_BOOT &&
				    rsv != MD_INIT_CHK_ID &&
				    !s->hs2_received) {
					s->hs2_received = true;
					s->hs2_ms = elapsed_ms;
					dev_info(s->dev, "%s: +%ums Q0 HS2 (MD_INIT_BOOT_READY) RECEIVED! (ch=%u seq=%u d0=0x%08x d1=0x%08x rsv=0x%08x)\n",
						 s->tag, elapsed_ms, ch, seq,
						 d0, d1, rsv);
				} else if (d0 == CCCI_MAGIC_NUM &&
					   d1 == MD_EX_MSG_ID) {
					WRITE_ONCE(s->early_fault, true);
					dev_warn(s->dev, "%s: +%ums Q0 MD_EX received (rsv=0x%08x)\n",
						 s->tag, elapsed_ms, rsv);
				}
			} else if (ch == CCCI_CH_SYSTEM_RX) {
				unsigned int elapsed_ms =
					jiffies_to_msecs(jiffies -
							 s->start_jiffies);

				dev_info(s->dev, "%s: +%ums Q%u SYS_MSG seq=%u len=%d d0=0x%08x d1=0x%08x rsv=0x%08x\n",
					 s->tag, elapsed_ms, q, seq, dlen,
					 d0, d1, rsv);
				if (d1 == CCCI_SYS_MSG_GET_BATT) {
					int sret = md1_send_sys_msg(s,
							CCCI_SYS_MSG_GET_BATT,
							4000U);
					dev_info(s->dev, "%s: SYS_MSG 0x105 reply VBAT=4000mV ret=%d\n",
						 s->tag, sret);
				}
			} else if (ch == CCCI_CH_POLL_RX) {
				unsigned int rtt_ms = s->status_poll_pending ?
					jiffies_to_msecs(jiffies -
							 s->status_poll_sent_jiffies) :
					0U;

				s->status_poll_rx_cnt++;
				s->status_poll_pending = false;
				if (s->status_poll_rx_cnt == 1U)
					dev_info(s->dev, "%s: Q%u STATUS_RX keepalive echo #%u rtt=%ums (seq=%u)\n",
						 s->tag, q,
						 s->status_poll_rx_cnt,
						 rtt_ms, seq);
				else
					dev_dbg(s->dev, "%s: Q%u STATUS_RX keepalive echo #%u rtt=%ums (seq=%u)\n",
						s->tag, q,
						s->status_poll_rx_cnt,
						rtt_ms, seq);
			} else if (ch == CCCI_CH_AT_RX) {
				md1_handle_at_rx(s, pkt_buf, (u32)dlen, seq,
						 &hdr);
			} else if (s->aud && q == 0U && ch == CCCI_CH_AUD_RX) {
				rmx3171_aud_rx(s->aud, pkt_buf, (u32)dlen);
			} else {
				u32 plen = (u32)dlen - sizeof(hdr);

				s->other_rx_cnt++;
				if (s->persist_wwan &&
				    s->other_rx_cnt > PERSIST_OTHER_LOG_LIMIT) {
					dev_dbg(s->dev, "%s: Q%u drain ch=%u(%s) seq=%u len=%d\n",
						s->tag, q, ch, md1_ch_name(ch),
						seq, dlen);
				} else if (plen > 0) {
					char ascii[64];

					md1_format_ascii_preview(
						pkt_buf + sizeof(hdr),
						min_t(u32, plen, 48U),
						ascii, sizeof(ascii));
					dev_info(s->dev, "%s: Q%u RX ch=%u(%s) seq=%u len=%d d0=0x%08x d1=0x%08x rsv=0x%08x hex=%*ph ascii=\"%s\"\n",
						 s->tag, q, ch, md1_ch_name(ch),
						 seq, dlen, d0, d1, rsv,
						 (int)min_t(u32, plen, 24U),
						 pkt_buf + sizeof(hdr), ascii);
				} else {
					dev_info(s->dev, "%s: Q%u RX ch=%u(%s) seq=%u len=%d d0=0x%08x d1=0x%08x rsv=0x%08x\n",
						 s->tag, q, ch, md1_ch_name(ch),
						 seq, dlen, d0, d1, rsv);
				}
				if (s->persist_wwan &&
				    s->other_rx_cnt == PERSIST_OTHER_LOG_LIMIT)
					dev_info(s->dev, "%s: unhandled-channel RX logging capped after %u packets (still draining)\n",
						 s->tag,
						 PERSIST_OTHER_LOG_LIMIT);
			}
		}
	}
}

/* =========================================================================
 * Shared MD1 Bring-Up & Teardown Session Helpers (Stages 5 & 6)
 * Uses explicit non-devm clk_bulk_get/put inside heap-allocated session to
 * eliminate the Step 2 devm_clk_bulk_release() stack-UAF Oops on rmmod.
 * =========================================================================
 */

static void md1_session_teardown(struct rmx3171_md1_session *s,
				 bool disable_pm_runtime)
{
	u32 pwr_sta = 0, pwr_sta2 = 0, val = 0;
	int put_ret;

	if (!s)
		return;

	if (s->ctx)
		atomic_set(&s->ctx->wakeup_armed, 0);
	if (s->irq_ccif0_wake_enabled) {
		disable_irq_wake(s->irq_ccif0);
		s->irq_ccif0_wake_enabled = false;
	}

	if (s->irq_md_wdt_req) {
		free_irq(s->irq_md_wdt, s->ctx);
		s->irq_md_wdt_req = false;
	}
	if (s->irq_ccif0_ex_req) {
		free_irq(s->irq_ccif0_ex, s->ctx);
		s->irq_ccif0_ex_req = false;
	}
	if (s->irq_ccif0_req) {
		free_irq(s->irq_ccif0, s->ctx);
		s->irq_ccif0_req = false;
	}

	if (s->md1_powered) {
		put_ret = pm_runtime_put_sync(s->dev);
		regmap_read(s->scpsys, SPM_PWR_STATUS, &pwr_sta);
		regmap_read(s->scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);
		dev_info(s->dev, "%s: teardown MD1 PD put_sync ret=%d suspended=%d pwr_sta=(0x%08x,0x%08x) md1_off=%u\n",
			 s->tag, put_ret, pm_runtime_status_suspended(s->dev),
			 pwr_sta, pwr_sta2,
			 !((pwr_sta | pwr_sta2) & BIT(0)));
		if (put_ret || ((pwr_sta | pwr_sta2) & BIT(0)))
			dev_warn(s->dev, "%s: MD1 PD did not reach off-0 cleanly; cold reboot recommended\n",
				 s->tag);
		regmap_update_bits(s->infracfg, INFRA_AO_MD_SRCCLKENA, 0xffU, 0x0U);
		regmap_clear_bits(s->infracfg, INFRA_AP2MD_DUMMY_REG,
				  INFRA_AP2MD_DUMMY_BIT);
		s->md1_powered = false;
	}

	if (s->clks_enabled) {
		p1b_s2_reset_ccif0_hw(s->rst_ccif, s->ap_ccif0, s->md_ccif0,
				      false);
		clk_bulk_disable_unprepare(ARRAY_SIZE(md1_clk_names), s->clks);
		s->clks_enabled = false;
	}

	if (s->clks_acquired) {
		clk_bulk_put(ARRAY_SIZE(md1_clk_names), s->clks);
		s->clks_acquired = false;
	}

	if (s->vmodem_enabled) {
		if (s->vmodem &&
		    regulator_get_voltage(s->vmodem) < MT6358_VMODEM_BOOT_UV) {
			int vret = regulator_set_voltage(s->vmodem,
							 MT6358_VMODEM_BOOT_UV,
							 800000);
			dev_info(s->dev, "%s: teardown: restored vmodem to %d uV (ret=%d)\n",
				 s->tag, regulator_get_voltage(s->vmodem), vret);
		}
		regulator_disable(s->vmodem);
		s->vmodem_enabled = false;
	}

	if (s->pmic_rm) {
		unsigned int vsim1_c0 = 0, vsim2_c0 = 0;

		regmap_update_bits(s->pmic_rm, MT6358_LDO_VSIM1_CON0, BIT(0), 0);
		regmap_update_bits(s->pmic_rm, MT6358_LDO_VSIM2_CON0, BIT(0), 0);
		regmap_read(s->pmic_rm, MT6358_LDO_VSIM1_CON0, &vsim1_c0);
		regmap_read(s->pmic_rm, MT6358_LDO_VSIM2_CON0, &vsim2_c0);
		dev_info(s->dev, "%s: teardown: cleared VSIM1/VSIM2 EN (con0=0x%04x,0x%04x)\n",
			 s->tag, vsim1_c0, vsim2_c0);
	}

	if (s->spm_md_bclk_set) {
		regmap_write(s->scpsys, SPM_POWERON_CONFIG_EN,
			     SPM_PROJECT_CODE | (s->spm_cfg_orig & 0xffffU));
		regmap_read(s->scpsys, SPM_POWERON_CONFIG_EN, &val);
		dev_info(s->dev, "%s: restored SPM[0x000]=0x%08x\n",
			 s->tag, val);
		s->spm_md_bclk_set = false;
	}

	if (s->topckgen_cleared) {
		regmap_update_bits(s->topckgen, TOPCKGEN_CLK_MODE,
				   BIT(8) | BIT(9), s->topckgen_orig);
		regmap_read(s->topckgen, TOPCKGEN_CLK_MODE, &val);
		dev_info(s->dev, "%s: restored TOPCKGEN[0x0]=0x%08x\n",
			 s->tag, val);
		s->topckgen_cleared = false;
	}

	shadow_fs_free(s->fs);
	s->fs = NULL;

	kfree(s->sram_snap);
	s->sram_snap = NULL;
	kfree(s->ctx);
	s->ctx = NULL;

	if (s->smem_nc) {
		memunmap(s->smem_nc);
		s->smem_nc = NULL;
	}
	if (s->sleep_reg_md) {
		iounmap(s->sleep_reg_md);
		s->sleep_reg_md = NULL;
	}
	if (s->cen_emi) {
		iounmap(s->cen_emi);
		s->cen_emi = NULL;
	}
	if (s->md1_cfg) {
		iounmap(s->md1_cfg);
		s->md1_cfg = NULL;
	}
	if (s->pmic_pdev) {
		put_device(&s->pmic_pdev->dev);
		s->pmic_pdev = NULL;
	}

	if (disable_pm_runtime && s->pm_enabled) {
		pm_runtime_disable(s->dev);
		s->pm_enabled = false;
	}
}

static int md1_session_prepare_and_preflight(struct rmx3171_md1_session *s,
					     bool init_ringbufs)
{
	struct device *dev = s->dev;
	struct device_node *np = dev->of_node;
	struct device_node *mem_np = NULL, *pmic_np = NULL;
	struct resource smem_res;
	u32 lock_val = 0, bank4_map0 = 0, pwr_sta = 0, pwr_sta2 = 0;
	u32 r24_sa = 0, r24_ea = 0, r24_apc0 = 0;
	u64 r24_start, r24_end;
	u32 stats0 = 0, stats1 = 0;
	u32 i;
	int ret;

	mutex_init(&s->ccif_db_lock);
	mutex_init(&s->ccif_q0_tx_lock);
	mutex_init(&s->at_tx_lock);
	spin_lock_init(&s->at_rx_lock);
	skb_queue_head_init(&s->at_early_rxq);
	atomic_set(&s->kthread_stopping, 0);

	/*
	 * platform_probe() calls dev_pm_domain_attach(..., PD_FLAG_ATTACH_POWER_ON).
	 * Enable runtime PM and cycle md1 cleanly off first so TOPCKGEN[0x0],
	 * SMEM, CCIF0, and CLDMA resets run with md1 OFF (exact stock order).
	 */
	pm_runtime_enable(dev);
	s->pm_enabled = true;

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "%s: initial pm_runtime_resume_and_get failed: %d\n",
			s->tag, ret);
		return ret;
	}
	ret = pm_runtime_put_sync(dev);
	dev_info(dev, "%s: pre-flight MD1 PD cycled off (ret=%d suspended=%d)\n",
		 s->tag, ret, pm_runtime_status_suspended(dev));
	if (ret)
		return ret;

	/* Acquire MMIO regions from DT */
	s->cldma_ao = devm_platform_ioremap_resource_byname(s->pdev, "cldma-ao");
	if (IS_ERR(s->cldma_ao))
		return PTR_ERR(s->cldma_ao);
	s->cldma_pd = devm_platform_ioremap_resource_byname(s->pdev, "cldma-pd");
	if (IS_ERR(s->cldma_pd))
		return PTR_ERR(s->cldma_pd);
	s->ap_ccif0 = devm_platform_ioremap_resource_byname(s->pdev, "ap-ccif0");
	if (IS_ERR(s->ap_ccif0))
		return PTR_ERR(s->ap_ccif0);
	s->md_ccif0 = devm_platform_ioremap_resource_byname(s->pdev, "md-ccif0");
	if (IS_ERR(s->md_ccif0))
		return PTR_ERR(s->md_ccif0);

	/* Acquire syscons */
	s->infracfg = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	if (IS_ERR(s->infracfg)) {
		ret = PTR_ERR(s->infracfg);
		dev_err(dev, "%s: infracfg lookup failed: %d\n", s->tag, ret);
		return ret;
	}
	s->topckgen = syscon_regmap_lookup_by_phandle(np, "mediatek,topckgen");
	if (IS_ERR(s->topckgen)) {
		ret = PTR_ERR(s->topckgen);
		dev_err(dev, "%s: topckgen lookup failed: %d\n", s->tag, ret);
		return ret;
	}
	s->apmixed = syscon_regmap_lookup_by_phandle(np, "mediatek,apmixedsys");
	if (IS_ERR(s->apmixed)) {
		ret = PTR_ERR(s->apmixed);
		dev_err(dev, "%s: apmixedsys lookup failed: %d\n", s->tag, ret);
		return ret;
	}
	s->scpsys = syscon_regmap_lookup_by_phandle(np, "mediatek,scpsys");
	if (IS_ERR(s->scpsys)) {
		ret = PTR_ERR(s->scpsys);
		dev_err(dev, "%s: scpsys lookup failed: %d\n", s->tag, ret);
		return ret;
	}

	/* Optional PMIC regmap for DCXO_CW23 and RTC_SPAR0 (32K crystal) */
	pmic_np = of_parse_phandle(np, "mediatek,pmic", 0);
	if (pmic_np) {
		s->pmic_pdev = of_find_device_by_node(pmic_np);
		of_node_put(pmic_np);
		if (s->pmic_pdev) {
			s->pmic_rm = dev_get_regmap(&s->pmic_pdev->dev, NULL);
			if (!s->pmic_rm && s->pmic_pdev->dev.parent)
				s->pmic_rm = dev_get_regmap(s->pmic_pdev->dev.parent,
							    NULL);
		}
	}

	/* Non-devm clk_bulk_get/put: avoids devm_clk_bulk_release() UAF on rmmod */
	for (i = 0; i < ARRAY_SIZE(md1_clk_names); i++)
		s->clks[i].id = md1_clk_names[i];
	ret = clk_bulk_get(dev, ARRAY_SIZE(md1_clk_names), s->clks);
	if (ret) {
		dev_err(dev, "%s: clk_bulk_get failed: %d\n", s->tag, ret);
		return ret;
	}
	s->clks_acquired = true;

	s->rst_cldma_ao = devm_reset_control_get_exclusive(dev, "cldma-ao");
	if (IS_ERR(s->rst_cldma_ao)) {
		ret = PTR_ERR(s->rst_cldma_ao);
		dev_err(dev, "%s: reset cldma-ao failed: %d\n", s->tag, ret);
		return ret;
	}
	s->rst_cldma_pd = devm_reset_control_get_exclusive(dev, "cldma-pd");
	if (IS_ERR(s->rst_cldma_pd)) {
		ret = PTR_ERR(s->rst_cldma_pd);
		dev_err(dev, "%s: reset cldma-pd failed: %d\n", s->tag, ret);
		return ret;
	}
	s->rst_ccif = devm_reset_control_get_exclusive(dev, "ap-md-ccif");
	if (IS_ERR(s->rst_ccif)) {
		ret = PTR_ERR(s->rst_ccif);
		dev_err(dev, "%s: reset ap-md-ccif failed: %d\n", s->tag, ret);
		return ret;
	}

	s->vmodem = devm_regulator_get_optional(dev, "vmodem");
	if (IS_ERR(s->vmodem)) {
		dev_warn(dev, "%s: vmodem regulator optional err: %ld\n",
			 s->tag, PTR_ERR(s->vmodem));
		s->vmodem = NULL;
	}

	s->irq_ccif0 = platform_get_irq_byname(s->pdev, "ap-ccif0");
	s->irq_ccif0_ex = platform_get_irq_byname(s->pdev, "ap-ccif0-ex");
	s->irq_md_wdt = platform_get_irq_byname(s->pdev, "md-wdt");
	if (s->irq_ccif0 < 0 || s->irq_ccif0_ex < 0 || s->irq_md_wdt < 0) {
		dev_err(dev, "%s: missing IRQs (ccif0=%d ccif0_ex=%d wdt=%d)\n",
			s->tag, s->irq_ccif0, s->irq_ccif0_ex, s->irq_md_wdt);
		return -EINVAL;
	}

	/* Verify md-smem-ncache@72000000 bounds from DT memory-region[1] */
	mem_np = of_parse_phandle(np, "memory-region", 1);
	if (!mem_np) {
		dev_err(dev, "%s: memory-region[1] (md-smem-ncache) missing\n",
			s->tag);
		return -EINVAL;
	}
	ret = of_address_to_resource(mem_np, 0, &smem_res);
	of_node_put(mem_np);
	if (ret || smem_res.start != MD_SMEM_NCACHE_EXPECTED_ADDR ||
	    resource_size(&smem_res) < s->smem_map_size) {
		dev_err(dev, "%s: unexpected md-smem-ncache %pa sz=0x%llx (need>=0x%zx ret=%d)\n",
			s->tag, &smem_res.start,
			(unsigned long long)resource_size(&smem_res),
			s->smem_map_size, ret);
		return ret ? ret : -EINVAL;
	}
	s->smem_phys = smem_res.start;
	s->smem_res_size = (size_t)resource_size(&smem_res);

	/* Pre-flight hardware ABI safety checks (strictly RO) */
	regmap_read(s->infracfg, INFRA_AO_MD1_REMAP_LOCK, &lock_val);
	regmap_read(s->infracfg, INFRA_AO_MD1_BANK4_MAP0, &bank4_map0);
	regmap_read(s->scpsys, SPM_PWR_STATUS, &pwr_sta);
	regmap_read(s->scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);
	dev_info(dev, "%s: pre-flight lock=0x%08x(bit16=%u) bank4_map0=0x%08x pwr_sta=(0x%08x,0x%08x)\n",
		 s->tag, lock_val, !!(lock_val & INFRA_AO_MD1_REMAP_LOCK_BIT),
		 bank4_map0, pwr_sta, pwr_sta2);
	if (!(lock_val & INFRA_AO_MD1_REMAP_LOCK_BIT) ||
	    (bank4_map0 & 0xffffU) != 0x0073U) {
		dev_err(dev, "%s: ABORT pre-flight remap mismatch (expect lock_bit16=1 bank4_map0_lo=0x0073)\n",
			s->tag);
		return -EIO;
	}

	/* Verify EMI_MPU region 24 grants AP(D0) RW across FULL mapped SMEM range */
	dev_info(dev, "%s: pre-flight smc emimpu64_read r=24 calling...\n", s->tag);
	if (emimpu_read_ro(EMIMPU_SA_OFF(24), &r24_sa) ||
	    emimpu_read_ro(EMIMPU_EA_OFF(24), &r24_ea) ||
	    emimpu_read_ro(EMIMPU_APC_OFF(24, 0), &r24_apc0)) {
		dev_err(dev, "%s: ABORT failed to verify EMI_MPU region 24\n",
			s->tag);
		return -EIO;
	}
	r24_start = ((u64)r24_sa << 16) + EMIMPU_DRAM_OFFSET;
	r24_end = (((u64)r24_ea << 16) + EMIMPU_DRAM_OFFSET) | 0xffffULL;
	dev_info(dev, "%s: pre-flight emimpu r=24 [0x%09llx..0x%09llx] apc0=0x%08x D0=%u D1=%u (need 0x%zx)\n",
		 s->tag, (unsigned long long)r24_start,
		 (unsigned long long)r24_end, r24_apc0,
		 r24_apc0 & 0x7U, (r24_apc0 >> 3) & 0x7U, s->smem_map_size);
	if (r24_start > MD_SMEM_NCACHE_EXPECTED_ADDR ||
	    r24_end < (MD_SMEM_NCACHE_EXPECTED_ADDR + s->smem_map_size - 1) ||
	    (r24_apc0 & 0x7U) != 0) {
		dev_err(dev, "%s: ABORT EMI_MPU r=24 does not grant AP(D0) RW across 0x72000000+0x%zx\n",
			s->tag, s->smem_map_size);
		return -EACCES;
	}

	s->md1_cfg = ioremap(MD1_CFG_BASE_PHYS, MD1_CFG_SIZE);
	s->cen_emi = ioremap(CEN_EMI_BASE_PHYS, CEN_EMI_SIZE);
	s->sleep_reg_md = ioremap(SLEEP_REG_MD_BASE_PHYS, SLEEP_REG_MD_SIZE);
	s->smem_nc = memremap(MD_SMEM_NCACHE_EXPECTED_ADDR, s->smem_map_size,
			      MEMREMAP_WC);
	s->ctx = kzalloc(sizeof(*s->ctx), GFP_KERNEL);
	s->sram_snap = kcalloc(APCCIF_SRAM_WORDS, sizeof(u32), GFP_KERNEL);
	if (!s->md1_cfg || !s->cen_emi || !s->sleep_reg_md || !s->smem_nc ||
	    !s->ctx || !s->sram_snap)
		return -ENOMEM;

	s->ctx->dev = dev;
	s->ctx->ap_ccif0 = s->ap_ccif0;
	init_completion(&s->ctx->ev_comp);
	atomic_set(&s->ctx->ccif_rx_mask, 0);
	atomic_set(&s->ctx->ccif_ex_mask, 0);
	atomic_set(&s->ctx->ccif0_irq_cnt, 0);
	atomic_set(&s->ctx->ccif0_spurious_cnt, 0);
	atomic_set(&s->ctx->ccif0_ex_irq_cnt, 0);
	atomic_set(&s->ctx->ccif0_ex_spurious_cnt, 0);
	atomic_set(&s->ctx->wdt_irq_cnt, 0);
	s->prev_s0 = 0xffffffffU;
	s->prev_s1 = 0xffffffffU;

	p1b_s2_dump_emi_mpu_status(dev, s->cen_emi, "pre");
	p1b_s2_read_boot_stats(s->md1_cfg, &stats0, &stats1);
	dev_info(dev, "%s: pre-flight BOOT_STATS0=0x%08x BOOT_STATS1=0x%08x\n",
		 s->tag, stats0, stats1);

	/* Prepare non-cacheable SMEM debug/DBM sub-regions (and CCIF0 ringbufs for Step 3) */
	memset(s->smem_nc, 0, s->smem_map_size);
	md1_init_dbm_and_thermal(s);
	dev_info(dev, "%s: cleared md-smem-ncache[0..0x%zx] + initialized DBM guards at +0x%x\n",
		 s->tag, s->smem_map_size, MD_SMEM_DBM_OFF);

	if (init_ringbufs)
		md1_init_ccif_ringbufs(s);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(md1_clk_names), s->clks);
	if (ret) {
		dev_err(dev, "%s: clk_bulk_prepare_enable failed: %d\n",
			s->tag, ret);
		return ret;
	}
	s->clks_enabled = true;

	p1b_s2_reset_ccif0_hw(s->rst_ccif, s->ap_ccif0, s->md_ccif0, true);

	reset_control_assert(s->rst_cldma_ao);
	udelay(10);
	reset_control_deassert(s->rst_cldma_ao);
	reset_control_assert(s->rst_cldma_pd);
	udelay(10);
	reset_control_deassert(s->rst_cldma_pd);
	regmap_set_bits(s->infracfg, INFRA_CLDMA_CTRL_REG,
			INFRA_CLDMA_IP_BUSY_MASK);
	dev_info(dev, "%s: CCIF0+CLDMA reset complete (cldma_ao[0x0]=0x%08x cldma_pd[0x860]=0x%08x ap_ccif0 CON=0x%x BUSY=0x%x RCHNUM=0x%x)\n",
		 s->tag, readl(s->cldma_ao + 0x000), readl(s->cldma_pd + 0x860),
		 readl(s->ap_ccif0 + APCCIF_CON),
		 readl(s->ap_ccif0 + APCCIF_BUSY),
		 readl(s->ap_ccif0 + APCCIF_RCHNUM));

	ret = request_irq(s->irq_ccif0, p1b_s2_ccif0_isr, 0,
			  "rmx3171-md1-ccif0", s->ctx);
	if (ret) {
		dev_err(dev, "%s: request_irq(ap-ccif0=%d) failed: %d\n",
			s->tag, s->irq_ccif0, ret);
		return ret;
	}
	s->irq_ccif0_req = true;

	ret = request_irq(s->irq_ccif0_ex, p1b_s2_ccif0_ex_isr, 0,
			  "rmx3171-md1-ccif0-ex", s->ctx);
	if (ret) {
		dev_err(dev, "%s: request_irq(ap-ccif0-ex=%d) failed: %d\n",
			s->tag, s->irq_ccif0_ex, ret);
		return ret;
	}
	s->irq_ccif0_ex_req = true;

	ret = request_irq(s->irq_md_wdt, p1b_s2_md_wdt_isr, 0,
			  "rmx3171-md1-wdt", s->ctx);
	if (ret) {
		dev_err(dev, "%s: request_irq(md-wdt=%d) failed: %d\n",
			s->tag, s->irq_md_wdt, ret);
		return ret;
	}
	s->irq_md_wdt_req = true;

	return 0;
}

static int md1_session_power_on_and_let_go(struct rmx3171_md1_session *s)
{
	struct device *dev = s->dev;
	void __iomem *md_pll = NULL, *md_clksw = NULL;
	void __iomem *md_rgu = NULL, *md_boot_page = NULL;
	u32 val = 0, dcxo_cw23 = 0, pwr_sta = 0, pwr_sta2 = 0, md1_pwr_con = 0;
	u32 vmodem_elr0 = 0, vmodem_dbg0 = 0;
	u32 sleep_cmd[4], sleep_cmd_after[4];
	int vuv = 0, i;
	int ret;

	/* Stock-verified md_cd_power_on() */
	regmap_read(s->topckgen, TOPCKGEN_CLK_MODE, &s->topckgen_orig);
	regmap_clear_bits(s->topckgen, TOPCKGEN_CLK_MODE, BIT(8) | BIT(9));
	s->topckgen_cleared = true;
	regmap_read(s->topckgen, TOPCKGEN_CLK_MODE, &val);
	dev_info(dev, "%s: TOPCKGEN[0x0] 0x%08x -> 0x%08x\n",
		 s->tag, s->topckgen_orig, val);

	/*
	 * VMODEM guard (stock vmd1_pmic_setting_on() equivalent): ensure BUCK_VMODEM
	 * (VMD1) is >= 700 mV before releasing MD1 so DSP_Init() cannot brown out.
	 */
	if (s->vmodem) {
		ret = regulator_enable(s->vmodem);
		if (ret) {
			dev_err(dev, "%s: vmodem enable failed: %d\n",
				s->tag, ret);
			return ret;
		}
		s->vmodem_enabled = true;
		vuv = regulator_get_voltage(s->vmodem);
		if (s->pmic_rm) {
			regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_ELR0,
				    &vmodem_elr0);
			regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_DBG0,
				    &vmodem_dbg0);
		}
		if (vuv < MT6358_VMODEM_MIN_SAFE_UV) {
			ret = regulator_set_voltage(s->vmodem,
						    MT6358_VMODEM_BOOT_UV,
						    800000);
			if (ret)
				dev_warn(dev, "%s: vmodem boost from %d uV failed: %d\n",
					 s->tag, vuv, ret);
			usleep_range(500, 1000);
			vuv = regulator_get_voltage(s->vmodem);
			if (s->pmic_rm) {
				regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_ELR0,
					    &vmodem_elr0);
				regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_DBG0,
					    &vmodem_dbg0);
			}
		}
		dev_info(dev, "%s: vmodem enabled=%d voltage_uv=%d ELR0=0x%04x DBG0=0x%04x\n",
			 s->tag, regulator_is_enabled(s->vmodem), vuv,
			 vmodem_elr0, vmodem_dbg0);
	} else if (s->pmic_rm) {
		regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_ELR0, &vmodem_elr0);
		regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_DBG0, &vmodem_dbg0);
		vuv = 500000 + (int)(vmodem_elr0 & 0x7fU) * 6250;
		if (vuv < MT6358_VMODEM_MIN_SAFE_UV) {
			regmap_update_bits(s->pmic_rm, MT6358_BUCK_VMODEM_ELR0,
					   0x7fU, MT6358_VMODEM_BOOT_VOSEL);
			usleep_range(500, 1000);
			regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_ELR0,
				    &vmodem_elr0);
			regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_DBG0,
				    &vmodem_dbg0);
			vuv = 500000 + (int)(vmodem_elr0 & 0x7fU) * 6250;
		}
		dev_info(dev, "%s: vmodem(pmic_rm) voltage_uv=%d ELR0=0x%04x DBG0=0x%04x\n",
			 s->tag, vuv, vmodem_elr0, vmodem_dbg0);
	}

	/*
	 * Enable SPM_POWERON_CONFIG_EN BIT(1) (MD_BCLK_CG_EN), matching BL31
	 * spm_register_init (0x0b160003). BL31 spmc_init later clears BIT(1) to
	 * 0x0b160001; stock 4.14 restores it via helio_dvfsrc_probe() ->
	 * spm_dvfs_pwrap_cmd(). Without BIT(1), MD1 ptp_update_SPM_table() bails
	 * out and ptp_application_flow() writes 0x00 (500 mV) to VMODEM_ELR0.
	 */
	regmap_read(s->scpsys, SPM_POWERON_CONFIG_EN, &s->spm_cfg_orig);
	regmap_write(s->scpsys, SPM_POWERON_CONFIG_EN,
		     SPM_PROJECT_CODE | (s->spm_cfg_orig & 0xffffU) |
		     SPM_BCLK_CG_EN | SPM_MD_BCLK_CG_EN);
	s->spm_md_bclk_set = true;
	regmap_read(s->scpsys, SPM_POWERON_CONFIG_EN, &val);
	dev_info(dev, "%s: SPM[0x000] POWERON_CONFIG_EN 0x%08x -> 0x%08x (md_bclk_en=%u)\n",
		 s->tag, s->spm_cfg_orig, val, !!(val & SPM_MD_BCLK_CG_EN));

	/*
	 * Defensively pre-seed sleep_reg_md MD_SPM_DVFS_CMD16..19 (+0x00..+0x0c)
	 * with 0x15a60028 (750 mV) if slot 2 low byte is 0. When SPM[0x000]
	 * MD_BCLK_CG_EN=1, MD1 ptp_update_SPM_table() overwrites these with its
	 * efuse-tightened gears (0x16, 0x18, 0x24, 0x24); if BIT(1) were ever
	 * blocked, this seed prevents ptp_application_flow() slamming VMODEM to 500 mV.
	 */
	for (i = 0; i < 4; i++)
		sleep_cmd[i] = readl(s->sleep_reg_md +
				     SLEEP_REG_MD_VMODEM_CMD(i));
	if ((sleep_cmd[2] & 0xffU) == 0) {
		u32 seed = (MT6358_BUCK_VMODEM_ELR0 << 16) |
			   MT6358_VMODEM_BOOT_VOSEL;

		for (i = 0; i < 4; i++)
			writel(seed, s->sleep_reg_md +
			       SLEEP_REG_MD_VMODEM_CMD(i));
		for (i = 0; i < 4; i++)
			sleep_cmd_after[i] = readl(s->sleep_reg_md +
						   SLEEP_REG_MD_VMODEM_CMD(i));
		dev_info(dev, "%s: sleep_reg_md[0x00..0x0c] pre=(0x%08x 0x%08x 0x%08x 0x%08x) seeded -> 0x%08x 0x%08x 0x%08x 0x%08x\n",
			 s->tag, sleep_cmd[0], sleep_cmd[1], sleep_cmd[2],
			 sleep_cmd[3], sleep_cmd_after[0], sleep_cmd_after[1],
			 sleep_cmd_after[2], sleep_cmd_after[3]);
	} else {
		dev_info(dev, "%s: sleep_reg_md[0x00..0x0c] already set: 0x%08x 0x%08x 0x%08x 0x%08x\n",
			 s->tag, sleep_cmd[0], sleep_cmd[1], sleep_cmd[2],
			 sleep_cmd[3]);
	}

	if (s->pmic_rm) {
		regmap_update_bits(s->pmic_rm, MT6358_DCXO_CW23, BIT(0), 0);
		if (!regmap_read(s->pmic_rm, MT6358_DCXO_CW23, &dcxo_cw23))
			dev_info(dev, "%s: DCXO_CW23=0x%04x bb_lpm_cel=%u\n",
				 s->tag, dcxo_cw23, !!(dcxo_cw23 & BIT(0)));
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "%s: MD1 PD power-on failed: %d\n", s->tag, ret);
		return ret;
	}
	s->md1_powered = true;
	regmap_read(s->scpsys, SPM_PWR_STATUS, &pwr_sta);
	regmap_read(s->scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);
	regmap_read(s->scpsys, SPM_MD1_PWR_CON, &md1_pwr_con);
	dev_info(dev, "%s: MD1 PD ON pwr_sta=(0x%08x,0x%08x) md1_pwr_con=0x%08x\n",
		 s->tag, pwr_sta, pwr_sta2, md1_pwr_con);

	ret = p1b_s2_pre_access_md_reg(dev, s->infracfg);
	if (ret) {
		dev_err(dev, "%s: pre_access_md_reg failed: %d\n", s->tag, ret);
		return ret;
	}

	regmap_update_bits(s->infracfg, INFRA_AO_MD_SRCCLKENA, 0xffU, 0x21U);
	regmap_read(s->infracfg, INFRA_AO_MD_SRCCLKENA, &val);
	dev_info(dev, "%s: INFRA_AO[0xf0c] MD_SRCCLKENA=0x%08x\n", s->tag, val);

	/* Map MD-side registers ONLY while MD1 is ON and PERI2MD_PROT is clear */
	md_pll = ioremap(MDTOP_PLLMIXED_PHYS, MDTOP_REG_SIZE);
	md_clksw = ioremap(MDTOP_CLKSW_PHYS, MDTOP_REG_SIZE);
	md_rgu = ioremap(MD_RGU_BASE_PHYS, MD_RGU_SIZE);
	md_boot_page = ioremap(MD_BOOT_VECTOR_PAGE_PHYS, SZ_4K);
	if (!md_pll || !md_clksw || !md_rgu || !md_boot_page) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	ret = p1b_s2_md1_pll_init(dev, s->apmixed, md_pll, md_clksw);
	if (ret)
		goto err_unmap;

	writel(WDT_MD_MODE_KEY, md_rgu + WDT_MD_MODE_OFF);
	dev_info(dev, "%s: MD_RGU WDT disabled (reg=0x%08x)\n",
		 s->tag, readl(md_rgu + WDT_MD_MODE_OFF));

	/* Stock-verified md_cd_let_md_go() */
	s->start_jiffies = jiffies;
	writel(1, md_boot_page + MD_BOOT_VECTOR_EN_OFF);
	val = readl(md_boot_page + MD_BOOT_VECTOR_EN_OFF);
	s->md_let_go_done = true;
	dev_info(dev, "%s: MD_BOOT_VECTOR_EN[0x20000024]=0x%08x (MD1 released!)\n",
		 s->tag, val);

	/* Immediately unmap all 0x20xxxxxx MD regs before setting PERI2MD_PROT */
	iounmap(md_boot_page);
	iounmap(md_rgu);
	iounmap(md_clksw);
	iounmap(md_pll);

	ret = p1b_s2_post_access_md_reg(dev, s->infracfg);
	if (ret)
		dev_err(dev, "%s: post_access_md_reg failed: %d\n", s->tag, ret);
	return ret;

err_unmap:
	if (md_boot_page)
		iounmap(md_boot_page);
	if (md_rgu)
		iounmap(md_rgu);
	if (md_clksw)
		iounmap(md_clksw);
	if (md_pll)
		iounmap(md_pll);
	return ret;
}

static void md1_session_poll_boot_stats(struct rmx3171_md1_session *s)
{
	u32 stats0 = 0, stats1 = 0;

	p1b_s2_read_boot_stats(s->md1_cfg, &stats0, &stats1);
	if (stats0 != s->prev_s0 || stats1 != s->prev_s1) {
		dev_info(s->dev, "%s: +%ums BOOT_STATS0=0x%08x BOOT_STATS1=0x%08x\n",
			 s->tag,
			 jiffies_to_msecs(jiffies - s->start_jiffies),
			 stats0, stats1);
		s->prev_s0 = stats0;
		s->prev_s1 = stats1;
	}
}

static void md1_session_wait_hs1(struct rmx3171_md1_session *s,
				 unsigned int timeout_ms)
{
	unsigned long deadline = s->start_jiffies + msecs_to_jiffies(timeout_ms);

	while (time_before(jiffies, deadline)) {
		u32 rx_mask, ex_mask, wdt_cnt, live_rchnum;
		unsigned int elapsed_ms;

		wait_for_completion_timeout(&s->ctx->ev_comp,
					    msecs_to_jiffies(50));
		elapsed_ms = jiffies_to_msecs(jiffies - s->start_jiffies);

		md1_session_poll_boot_stats(s);

		/* Direct poll fallback in case an IRQ was masked or missed */
		live_rchnum = readl(s->ap_ccif0 + APCCIF_RCHNUM);
		if (live_rchnum) {
			atomic_or(live_rchnum, &s->ctx->ccif_rx_mask);
			if (live_rchnum & 0xffff0000U)
				atomic_or(live_rchnum & 0xffff0000U,
					  &s->ctx->ccif_ex_mask);
			writel(live_rchnum, s->ap_ccif0 + APCCIF_ACK);
		}

		rx_mask = atomic_read(&s->ctx->ccif_rx_mask);
		ex_mask = atomic_read(&s->ctx->ccif_ex_mask);
		wdt_cnt = atomic_read(&s->ctx->wdt_irq_cnt);

		if (rx_mask & BIT(CCIF_D2H_SRAM_BIT)) {
			atomic_fetch_andnot(BIT(CCIF_D2H_SRAM_BIT),
					    &s->ctx->ccif_rx_mask);
			ccif_sram_read_aligned32(s->ap_ccif0, 0, s->sram_snap,
						 APCCIF_SRAM_WORDS);
			s->hs1_received = true;
			memcpy(s->md_hs1_features, &s->sram_snap[5],
			       MD_FEATURE_COUNT);
			dev_info(s->dev, "%s: +%ums AP_CCIF0 HS1 D2H_SRAM received! (rx_mask=0x%08x ex_mask=0x%08x)\n",
				 s->tag, elapsed_ms, rx_mask, ex_mask);
			p1b_s2_decode_hs1(s->dev, s->tag, s->sram_snap);
			print_hex_dump(KERN_INFO,
				       "rmx3171_md1_probe: hs1_sram_head: ",
				       DUMP_PREFIX_OFFSET, 16, 4,
				       s->sram_snap, 128, true);
			break;
		}

		if (wdt_cnt || (rx_mask & BIT(CCIF_D2H_EX_INIT_BIT))) {
			s->early_fault = true;
			dev_warn(s->dev, "%s: +%ums early MD fault/WDT (wdt=%u rx_mask=0x%08x ex_mask=0x%08x)\n",
				 s->tag, elapsed_ms, wdt_cnt, rx_mask, ex_mask);
			break;
		}
	}
}

static void md1_dump_emm_trace(struct rmx3171_md1_session *s, u32 off,
			       const char *name)
{
	struct {
		u32 idx;
		u32 step;
		u32 ts;
	} last[8];
	const u8 *base = s->smem_nc;
	u32 i, total = 0, pos = 0, count, start;
	char line[160];
	int len = 0;

	for (i = 0; i < MD_SMEM_EMM_TRACE_ENTRIES; i++) {
		u32 step = get_unaligned_le32(base + off + i * 8U);
		u32 ts = get_unaligned_le32(base + off + i * 8U + 4U);

		if (step || ts) {
			last[pos].idx = i;
			last[pos].step = step;
			last[pos].ts = ts;
			pos = (pos + 1U) & 7U;
			total++;
		}
	}

	if (!total) {
		dev_info(s->dev, "%s: %s entries=0\n", s->tag, name);
		return;
	}

	count = min(total, 8U);
	start = (total >= 8U) ? pos : 0U;
	for (i = 0; i < count; i++) {
		u32 slot = (start + i) & 7U;

		len += scnprintf(line + len, sizeof(line) - len,
				 "%s[%u]=0x%x@0x%x", i ? " " : "",
				 last[slot].idx, last[slot].step,
				 last[slot].ts);
	}
	dev_info(s->dev, "%s: %s entries=%u last%u: %s\n",
		 s->tag, name, total, count, line);
}

static void md1_dump_smem_diag_summary(struct rmx3171_md1_session *s,
				       bool dump_emm_ex)
{
	const u8 *base = s->smem_nc;
	u32 vmodem_elr0 = 0, vmodem_dbg0 = 0, spm_cfg = 0;
	u32 sleep_cmd[4] = {};
	int vuv = -1;
	u32 i, nz = 0;
	char line[140];
	int len = 0;

	if (s->vmodem)
		vuv = regulator_get_voltage(s->vmodem);
	if (s->pmic_rm) {
		regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_ELR0, &vmodem_elr0);
		regmap_read(s->pmic_rm, MT6358_BUCK_VMODEM_DBG0, &vmodem_dbg0);
		if (vuv < 0)
			vuv = 500000 + (int)(vmodem_elr0 & 0x7fU) * 6250;
	}
	if (s->scpsys)
		regmap_read(s->scpsys, SPM_POWERON_CONFIG_EN, &spm_cfg);
	if (s->sleep_reg_md) {
		for (i = 0; i < 4; i++)
			sleep_cmd[i] = readl(s->sleep_reg_md +
					     SLEEP_REG_MD_VMODEM_CMD(i));
	}
	dev_info(s->dev, "%s: post power VMODEM=%d uV ELR0=0x%04x DBG0=0x%04x SPM[0x000]=0x%08x sleep_reg_md=(0x%08x 0x%08x 0x%08x 0x%08x)\n",
		 s->tag, vuv, vmodem_elr0, vmodem_dbg0, spm_cfg,
		 sleep_cmd[0], sleep_cmd[1], sleep_cmd[2], sleep_cmd[3]);

	if (!base || s->smem_map_size < MD_SMEM_MDCCCI_DBG_OFF + MD_SMEM_MDCCCI_DBG_SIZE)
		return;

	/* Compact summary of non-zero 32-bit words in smem_mdccci_dbg (capped at 24 words) */
	for (i = 0; i < MD_SMEM_MDCCCI_DBG_SIZE && nz < 24U; i += 4U) {
		u32 w = get_unaligned_le32(base + MD_SMEM_MDCCCI_DBG_OFF + i);

		if (!w)
			continue;
		len += scnprintf(line + len, sizeof(line) - len,
				 "%s+0x%03x=0x%08x", (nz % 6U) ? " " : "", i, w);
		nz++;
		if ((nz % 6U) == 0U) {
			dev_info(s->dev, "%s: mdccci_dbg: %s\n", s->tag, line);
			len = 0;
		}
	}
	if (len)
		dev_info(s->dev, "%s: mdccci_dbg: %s\n", s->tag, line);
	else if (!nz)
		dev_info(s->dev, "%s: mdccci_dbg: all zero\n", s->tag);

	if (!dump_emm_ex || s->smem_map_size < MD_SMEM_EX_LOG_OFF + MD_SMEM_EX_LOG_SIZE)
		return;

	md1_dump_emm_trace(s, MD_SMEM_EMM_C0_TRACE_OFF, "EMM_C0");
	md1_dump_emm_trace(s, MD_SMEM_EMM_C1_TRACE_OFF, "EMM_C1");

	{
		const u8 *mdss = base + MD_SMEM_MDSS_DBG_OFF;
		char file[97] = {};
		char task[13] = {};
		u32 line = get_unaligned_le32(mdss + 0x170U);
		u32 p1 = get_unaligned_le32(mdss + 0x174U);
		u32 p2 = get_unaligned_le32(mdss + 0x178U);
		u32 p3 = get_unaligned_le32(mdss + 0x17cU);
		u32 pc = get_unaligned_le32(mdss + 0x180U);
		u32 j;

		for (j = 0; j < sizeof(file) - 1U; j++) {
			u8 c = mdss[0x070U + j];

			if (!c)
				break;
			file[j] = (c >= 0x20 && c <= 0x7e) ? (char)c : '?';
		}
		for (j = 0; j < sizeof(task) - 1U; j++) {
			u8 c = mdss[0x284U + j];

			if (!c)
				break;
			task[j] = (c >= 0x20 && c <= 0x7e) ? (char)c : '?';
		}
		if (line || pc || file[0])
			dev_info(s->dev, "%s: MDSS_DBG assert file='%s' line=%u(0x%x) pc=0x%08x task='%s' p=(0x%x,0x%x,0x%x)\n",
				 s->tag, file, line, line, pc, task, p1, p2, p3);
	}

	{
		u32 w0 = get_unaligned_le32(base + MD_SMEM_EX_LOG_OFF);
		u32 w1 = get_unaligned_le32(base + MD_SMEM_EX_LOG_OFF + 4U);
		u32 w2 = get_unaligned_le32(base + MD_SMEM_EX_LOG_OFF + 8U);
		u32 w3 = get_unaligned_le32(base + MD_SMEM_EX_LOG_OFF + 12U);
		bool sentinel = (w0 == MD_SMEM_EX_LOG_SENTINEL0 &&
				 w1 == MD_SMEM_EX_LOG_SENTINEL1);

		dev_info(s->dev, "%s: EX_LOG head=(0x%08x 0x%08x 0x%08x 0x%08x) sentinel=%s\n",
			 s->tag, w0, w1, w2, w3,
			 sentinel ? "UNTOUCHED" : "MODIFIED");
		if (!sentinel) {
			u32 runs = 0, run_start = 0, run_len = 0;
			char sbuf[97];

			for (i = 0; i <= MD_SMEM_EX_LOG_SIZE && runs < 2U; i++) {
				u8 c = (i < MD_SMEM_EX_LOG_SIZE) ?
				       base[MD_SMEM_EX_LOG_OFF + i] : 0;

				if (c >= 0x20 && c <= 0x7e) {
					if (!run_len)
						run_start = i;
					if (run_len < sizeof(sbuf) - 1U)
						sbuf[run_len] = (char)c;
					run_len++;
				} else {
					if (run_len >= 6U) {
						u32 copy_len = min(run_len,
								   (u32)(sizeof(sbuf) - 1U));
						sbuf[copy_len] = '\0';
						dev_info(s->dev, "%s: EX_LOG str@+0x%04x: '%s'\n",
							 s->tag, run_start, sbuf);
						runs++;
					}
					run_len = 0;
				}
			}
		}
	}
}

static void md1_session_dump_diag(struct rmx3171_md1_session *s,
				  bool include_s3_diag)
{
	struct device *dev = s->dev;
	u32 stats0 = 0, stats1 = 0, r13 = 0, mdsrc = 0;
	u32 pwr_sta = 0, pwr_sta2 = 0;
	const char *verdict;

	p1b_s2_read_boot_stats(s->md1_cfg, &stats0, &stats1);
	regmap_read(s->scpsys, SPM_PCM_REG13_DATA, &r13);
	regmap_read(s->scpsys, SPM_AP_MDSRC_REQ, &mdsrc);
	regmap_read(s->scpsys, SPM_PWR_STATUS, &pwr_sta);
	regmap_read(s->scpsys, SPM_PWR_STATUS_2ND, &pwr_sta2);

	if (include_s3_diag) {
		bool is_p2_at = !strcmp(s->tag, "p2_at");
		bool fault = READ_ONCE(s->early_fault);

		if (fault)
			verdict = s->hs2_received ? "MD_FAULT" : "EARLY_MD_FAULT";
		else if (!s->hs1_received)
			verdict = "TIMEOUT_NO_HS1";
		else if (!s->hs2_received)
			verdict = "TIMEOUT_NO_HS2";
		else if (s->persist_wwan)
			verdict = "WWAN_AT_STOPPED";
		else if (is_p2_at)
			verdict = (s->at_tx_cnt == 5 && s->at_rx_cnt > 0) ?
				  "AT_PASS" : "HS2_PASS_AT_NO_RX";
		else
			verdict = "HS2_PASS";
	} else {
		verdict = s->hs1_received ? "HS1_PASS" :
			  (READ_ONCE(s->early_fault) ? "EARLY_MD_FAULT" :
			   "TIMEOUT_NO_HS1");
	}

	dev_info(dev, "%s: final verdict=%s elapsed=%ums hs2_ms=%u BOOT_STATS=(0x%08x,0x%08x)\n",
		 s->tag, verdict,
		 s->md_let_go_done ?
		 jiffies_to_msecs(jiffies - s->start_jiffies) : 0,
		 s->hs2_ms, stats0, stats1);
	if (include_s3_diag) {
		dev_info(dev, "%s: traffic rpc_req=%u rpc_rep=%u fs_req=%u fs_rep=%u at_tx=%u at_rx=%u poll_tx=%u poll_rx=%u other_rx=%u\n",
			 s->tag, s->rpc_req_cnt, s->rpc_reply_cnt,
			 s->fs ? s->fs->req_cnt : 0U,
			 s->fs ? s->fs->reply_cnt : 0U,
			 s->at_tx_cnt, s->at_rx_cnt,
			 s->status_poll_tx_cnt, s->status_poll_rx_cnt,
			 s->other_rx_cnt);
		if (s->aud) {
			struct rmx3171_aud_stats aud_stats = {};

			rmx3171_aud_get_stats(s->aud, &aud_stats);
			dev_info(dev, "%s: aud traffic aud_tx=%u aud_rx=%u aud_drop=%u\n",
				 s->tag, aud_stats.tx, aud_stats.rx,
				 aud_stats.drop);
		}
	}
	dev_info(dev, "%s: SPM PCM_REG13=0x%08x(apsrc=%u sleep_n=%u) AP_MDSRC_REQ=0x%08x pwr_sta=(0x%08x,0x%08x)\n",
		 s->tag, r13, !!(r13 & BIT(3)), !!(r13 & BIT(14)), mdsrc,
		 pwr_sta, pwr_sta2);
	dev_info(dev, "%s: IRQs ccif0=%d(sp=%d) ccif0_ex=%d(sp=%d) wdt=%d rx_mask=0x%08x ex_mask=0x%08x\n",
		 s->tag,
		 atomic_read(&s->ctx->ccif0_irq_cnt),
		 atomic_read(&s->ctx->ccif0_spurious_cnt),
		 atomic_read(&s->ctx->ccif0_ex_irq_cnt),
		 atomic_read(&s->ctx->ccif0_ex_spurious_cnt),
		 atomic_read(&s->ctx->wdt_irq_cnt),
		 atomic_read(&s->ctx->ccif_rx_mask),
		 atomic_read(&s->ctx->ccif_ex_mask));
	dev_info(dev, "%s: AP_CCIF0 CON=0x%x BUSY=0x%x START=0x%x RCHNUM=0x%x ACK=0x%x\n",
		 s->tag,
		 readl(s->ap_ccif0 + APCCIF_CON),
		 readl(s->ap_ccif0 + APCCIF_BUSY),
		 readl(s->ap_ccif0 + APCCIF_START),
		 readl(s->ap_ccif0 + APCCIF_RCHNUM),
		 readl(s->ap_ccif0 + APCCIF_ACK));
	dev_info(dev, "%s: MD_CCIF0 CON=0x%x BUSY=0x%x START=0x%x RCHNUM=0x%x ACK=0x%x\n",
		 s->tag,
		 readl(s->md_ccif0 + APCCIF_CON),
		 readl(s->md_ccif0 + APCCIF_BUSY),
		 readl(s->md_ccif0 + APCCIF_START),
		 readl(s->md_ccif0 + APCCIF_RCHNUM),
		 readl(s->md_ccif0 + APCCIF_ACK));
	p1b_s2_dump_emi_mpu_status(dev, s->cen_emi, "post");

	/* Snapshot CCIF0 SRAM head + tail bootup trace */
	ccif_sram_read_aligned32(s->ap_ccif0, 0, s->sram_snap,
				 APCCIF_SRAM_WORDS);
	if (!s->hs1_received || include_s3_diag)
		print_hex_dump(KERN_INFO, "rmx3171_md1_probe: ccif_sram_head: ",
			       DUMP_PREFIX_OFFSET, 16, 4, s->sram_snap, 64,
			       true);
	print_hex_dump(KERN_INFO, "rmx3171_md1_probe: ccif_sram_tail: ",
		       DUMP_PREFIX_OFFSET, 16, 4,
		       (const u8 *)s->sram_snap + APCCIF_SRAM_SIZE - 80, 80,
		       true);

	/* Snapshot non-cacheable SMEM debug headers (MDCCCI_DBG & MDSS_DBG) */
	print_hex_dump(KERN_INFO, "rmx3171_md1_probe: smem_mdccci_dbg: ",
		       DUMP_PREFIX_OFFSET, 16, 4,
		       (const u8 *)s->smem_nc + MD_SMEM_MDCCCI_DBG_OFF, 64,
		       true);
	print_hex_dump(KERN_INFO, "rmx3171_md1_probe: smem_mdss_dbg: ",
		       DUMP_PREFIX_OFFSET, 16, 4,
		       (const u8 *)s->smem_nc + MD_SMEM_MDSS_DBG_OFF, 64,
		       true);
	if (include_s3_diag)
		print_hex_dump(KERN_INFO, "rmx3171_md1_probe: smem_md_rt: ",
			       DUMP_PREFIX_OFFSET, 16, 4,
			       (const u8 *)s->smem_nc + MD_SMEM_MD_RUNTIME_OFF,
			       128, true);

	md1_dump_smem_diag_summary(s, include_s3_diag &&
				   (!s->hs2_received ||
				    READ_ONCE(s->early_fault)));
}

static int run_stage5_p1b_s2(struct platform_device *pdev)
{
	struct rmx3171_md1_session *s;
	unsigned int timeout_ms = clamp(p1b_s2_timeout_ms, P1B_S2_HS1_MIN_MS,
					P1B_S2_HS1_MAX_MS);
	int ret;

	dev_info(&pdev->dev,
		 "=== Stage 5: Phase 1B Step 2 MD1 bring-up & AP_CCIF0 HS1 (SIM-less, timeout=%u ms) ===\n",
		 timeout_ms);

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->pdev = pdev;
	s->dev = &pdev->dev;
	s->tag = "p1b_s2";
	s->smem_map_size = SZ_64K;

	ret = md1_session_prepare_and_preflight(s, false);
	if (ret)
		goto out;

	ret = md1_session_power_on_and_let_go(s);
	if (!ret)
		md1_session_wait_hs1(s, timeout_ms);

	md1_session_dump_diag(s, false);

out:
	/*
	 * On non-zero probe return the driver core skips .remove(), so balance
	 * pm_runtime_enable() here before returning.
	 */
	md1_session_teardown(s, ret != 0);
	kfree(s);
	return ret;
}

static void md1_service_ccif_tick(struct rmx3171_md1_session *s, u8 *rx_buf,
				  size_t rx_buf_sz, bool freezable)
{
	u32 pending, ex_mask, wdt_cnt, live_rchnum, q;
	unsigned int elapsed_ms;

	if (freezable) {
		wait_for_completion_interruptible_timeout(&s->ctx->ev_comp,
							   msecs_to_jiffies(20));
		try_to_freeze();
	} else {
		wait_for_completion_timeout(&s->ctx->ev_comp,
					    msecs_to_jiffies(20));
	}
	elapsed_ms = jiffies_to_msecs(jiffies - s->start_jiffies);
	md1_session_poll_boot_stats(s);

	/* Direct poll fallback for any un-ACKed hardware bits */
	live_rchnum = readl(s->ap_ccif0 + APCCIF_RCHNUM);
	if (live_rchnum) {
		atomic_or(live_rchnum, &s->ctx->ccif_rx_mask);
		if (live_rchnum & 0xffff0000U)
			atomic_or(live_rchnum & 0xffff0000U,
				  &s->ctx->ccif_ex_mask);
		writel(live_rchnum, s->ap_ccif0 + APCCIF_ACK);
	}

	/* Atomically consume all lower-16 pending bits (Q0..Q7 + D2H_SRAM) */
	pending = (u32)atomic_fetch_andnot(0x0000ffffU, &s->ctx->ccif_rx_mask);
	ex_mask = atomic_read(&s->ctx->ccif_ex_mask);
	wdt_cnt = atomic_read(&s->ctx->wdt_irq_cnt);

	/* Drain all active CCIF0 normal ringqueues (Q0..Q6) so no channel stalls */
	for (q = 0; q < 7; q++)
		md1_drain_ringq(s, q, rx_buf, rx_buf_sz);

	/* Fallback check on D2H_SRAM (bit 15) for HS2 (rsv != 0x5555ffff) */
	if (pending & BIT(CCIF_D2H_SRAM_BIT)) {
		u32 d0, d1, w2, rsv;

		ccif_sram_read_aligned32(s->ap_ccif0, 0, s->sram_snap,
					 APCCIF_SRAM_WORDS);
		d0 = s->sram_snap[0];
		d1 = s->sram_snap[1];
		w2 = s->sram_snap[2];
		rsv = s->sram_snap[3];

		dev_info(s->dev, "%s: +%ums D2H_SRAM d0=0x%08x d1=0x%08x ch=%u seq=%u rsv=0x%08x\n",
			 s->tag, elapsed_ms, d0, d1, w2 & 0xffffU,
			 (w2 >> 16) & 0x7fffU, rsv);
		if (d1 == MD_INIT_START_BOOT && rsv != MD_INIT_CHK_ID &&
		    !s->hs2_received) {
			s->hs2_received = true;
			s->hs2_ms = elapsed_ms;
			dev_info(s->dev, "%s: +%ums AP_CCIF0 SRAM HS2 (MD_INIT_BOOT_READY) RECEIVED!\n",
				 s->tag, elapsed_ms);
		}
	}

	if (wdt_cnt || (ex_mask & BIT(CCIF_D2H_EX_INIT_BIT)) ||
	    (ex_mask & BIT(CCIF_D2H_SEQ_ERR_BIT))) {
		if (!READ_ONCE(s->early_fault)) {
			WRITE_ONCE(s->early_fault, true);
			dev_warn(s->dev, "%s: +%ums MD exception/WDT/seq_err (wdt=%u ex_mask=0x%08x)\n",
				 s->tag, elapsed_ms, wdt_cnt, ex_mask);
		}
	}
}

static int run_stage6_p1b_s3(struct platform_device *pdev, bool run_at_probe)
{
	static const char *const at_cmds[] = {
		"AT\r",
		"ATI\r",
		"AT+CGMR\r",
		"AT+CPIN?\r",
		"AT+CFUN?\r",
	};
	struct rmx3171_md1_session *s;
	unsigned int hs1_ms = clamp(p1b_s2_timeout_ms, P1B_S2_HS1_MIN_MS,
				    P1B_S2_HS1_MAX_MS);
	unsigned int hs2_ms = clamp(p1b_s3_timeout_ms, P1B_S3_HS2_MIN_MS,
				    P1B_S3_HS2_MAX_MS);
	u8 *rx_buf = NULL;
	unsigned long deadline;
	int ret;

	dev_info(&pdev->dev,
		 "=== Stage %u: %s (SIM-less, zero eMMC, hs1=%u ms, hs2=%u ms) ===\n",
		 run_at_probe ? 7U : 6U,
		 run_at_probe ?
		 "Phase 2A Post-HS2 Read-Only AT Smoke Test (Q5 ch 12/10)" :
		 "Phase 1B Step 3 AP Runtime Data V2, CCIF0 RPC/FS Stub & HS2",
		 hs1_ms, hs2_ms);

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->pdev = pdev;
	s->dev = &pdev->dev;
	s->tag = run_at_probe ? "p2_at" : "p1b_s3";
	s->smem_map_size = MD_SMEM_NCACHE_ACTIVE_END;

	s->fs = shadow_fs_alloc();
	rx_buf = kvmalloc(4096, GFP_KERNEL);
	if (!s->fs || !rx_buf) {
		ret = -ENOMEM;
		goto out;
	}

	if (nvram_seed) {
		ret = shadow_fs_load_nvram_seed(s->dev, s->tag, s->fs);
		if (ret)
			goto out;
	}

	ret = md1_session_prepare_and_preflight(s, true);
	if (ret)
		goto out;

	ret = md1_session_power_on_and_let_go(s);
	if (ret)
		goto dump;

	md1_session_wait_hs1(s, hs1_ms);
	if (!s->hs1_received || s->early_fault)
		goto dump;

	/* Verify HS1 magic before answering */
	if (s->sram_snap[4] != MD_FEATURE_QUERY_PATTERN ||
	    s->sram_snap[21] != MD_FEATURE_QUERY_PATTERN) {
		dev_err(s->dev, "%s: HS1 pattern mismatch (head=0x%08x tail=0x%08x); aborting RT reply\n",
			s->tag, s->sram_snap[4], s->sram_snap[21]);
		ret = -EBADMSG;
		goto dump;
	}

	ret = md1_prepare_and_send_runtime_data(s);
	if (ret)
		goto dump;

	/* Phase 1: Wait for HS2 on Q0 ch=0 (or D2H_SRAM fallback) */
	deadline = jiffies + msecs_to_jiffies(hs2_ms);
	while (time_before(jiffies, deadline)) {
		md1_service_ccif_tick(s, rx_buf, 4096, false);
		if (s->hs2_received || s->early_fault)
			break;
	}

	/* Phase 2 (opt-in test_p2_at=1): settle, capture URCs, send read-only AT probes */
	if (run_at_probe && s->hs2_received && !s->early_fault) {
		unsigned long settle_end =
			jiffies + msecs_to_jiffies(P2_AT_SETTLE_MS);
		unsigned long drain_end;
		size_t i;

		dev_info(s->dev, "%s: settling %ums to capture initial post-HS2 URCs...\n",
			 s->tag, P2_AT_SETTLE_MS);
		while (time_before(jiffies, settle_end) && !s->early_fault)
			md1_service_ccif_tick(s, rx_buf, 4096, false);

		for (i = 0; i < ARRAY_SIZE(at_cmds) && !s->early_fault; i++) {
			char cmd_disp[64];
			unsigned long cmd_deadline;
			int tx_ret;

			md1_format_ascii_preview((const u8 *)at_cmds[i],
						 (u32)strlen(at_cmds[i]),
						 cmd_disp, sizeof(cmd_disp));
			s->at_cmd_active = true;
			s->at_cmd_done = false;
			s->at_cmd_start_jiffies = jiffies;
			dev_info(s->dev, "%s: +%ums AT TX[%zu/%zu]: \"%s\"\n",
				 s->tag,
				 jiffies_to_msecs(jiffies - s->start_jiffies),
				 i + 1, ARRAY_SIZE(at_cmds), cmd_disp);

			tx_ret = md1_send_at_cmd(s, at_cmds[i]);
			if (tx_ret) {
				dev_warn(s->dev, "%s: AT TX[%zu/%zu] failed: %d\n",
					 s->tag, i + 1, ARRAY_SIZE(at_cmds),
					 tx_ret);
				s->at_cmd_active = false;
				break;
			}

			cmd_deadline = jiffies +
				       msecs_to_jiffies(P2_AT_CMD_TIMEOUT_MS);
			while (time_before(jiffies, cmd_deadline) &&
			       !s->early_fault) {
				md1_service_ccif_tick(s, rx_buf, 4096, false);
				if (s->at_cmd_done &&
				    !time_before(jiffies,
						 s->at_cmd_done_jiffies +
						 msecs_to_jiffies(P2_AT_POST_OK_DRAIN_MS)))
					break;
			}
			if (!s->at_cmd_done && !s->early_fault)
				dev_warn(s->dev, "%s: AT TX[%zu/%zu] timed out after %ums\n",
					 s->tag, i + 1, ARRAY_SIZE(at_cmds),
					 P2_AT_CMD_TIMEOUT_MS);
			s->at_cmd_active = false;
		}

		drain_end = jiffies + msecs_to_jiffies(P2_AT_FINAL_DRAIN_MS);
		while (time_before(jiffies, drain_end) && !s->early_fault)
			md1_service_ccif_tick(s, rx_buf, 4096, false);
	}

dump:
	md1_session_dump_diag(s, true);

out:
	kvfree(rx_buf);
	md1_session_teardown(s, ret != 0);
	kfree(s);
	return ret;
}

#if IS_ENABLED(CONFIG_WWAN)
/* =========================================================================
 * Stage 8: Opt-in Persistent WWAN AT Port (/dev/wwan0at0) over CCIF0 Q5
 * (RX ch 10 / TX ch 12) with continuous Q0-Q6 service kthread & ephemeral
 * in-RAM shadow CCCI_FS (strictly zero eMMC/VFS writes).
 * =========================================================================
 */

static int rmx3171_wwan_at_start(struct wwan_port *port)
{
	struct rmx3171_md1_session *s = wwan_port_get_drvdata(port);
	struct sk_buff *skb;

	if (!s)
		return -ENODEV;

	spin_lock(&s->at_rx_lock);
	if (s->at_closing || READ_ONCE(s->early_fault)) {
		spin_unlock(&s->at_rx_lock);
		return -ENODEV;
	}

	s->at_port = port;
	s->at_open = true;

	while ((skb = __skb_dequeue(&s->at_early_rxq)))
		wwan_port_rx(port, skb);
	spin_unlock(&s->at_rx_lock);

	dev_info(s->dev, "%s: /dev/wwan0at0 opened\n", s->tag);
	return 0;
}

static void rmx3171_wwan_at_stop(struct wwan_port *port)
{
	struct rmx3171_md1_session *s = wwan_port_get_drvdata(port);

	if (!s)
		return;

	spin_lock(&s->at_rx_lock);
	s->at_open = false;
	spin_unlock(&s->at_rx_lock);

	dev_info(s->dev, "%s: /dev/wwan0at0 closed\n", s->tag);
}

static int rmx3171_wwan_at_tx_common(struct wwan_port *port,
				     struct sk_buff *skb,
				     unsigned int wait_ms)
{
	struct rmx3171_md1_session *s = wwan_port_get_drvdata(port);
	struct sk_buff *cur;
	int ret = 0;

	if (!s || READ_ONCE(s->at_closing) || READ_ONCE(s->early_fault))
		return -ENODEV;

	mutex_lock(&s->at_tx_lock);
	if (READ_ONCE(s->at_closing) || READ_ONCE(s->early_fault)) {
		mutex_unlock(&s->at_tx_lock);
		return -ENODEV;
	}

	for (cur = skb; cur;
	     cur = (cur == skb) ? skb_shinfo(skb)->frag_list : cur->next) {
		struct ccci_header hdr;
		u32 flen = skb_headlen(cur);
		u32 seq;

		if (!flen)
			continue;
		if (flen > WWAN_AT_FRAG_LEN) {
			ret = -EMSGSIZE;
			break;
		}

		/* Peek sequence number; only advance after ringbuffer enqueue succeeds */
		seq = s->tx_seq[CCCI_CH_AT_TX] & 0x7fffU;
		hdr.data[0] = cpu_to_le32(0);
		hdr.data[1] = cpu_to_le32(sizeof(hdr) + flen);
		hdr.channel = cpu_to_le32((u32)CCCI_CH_AT_TX | (seq << 16) |
					  BIT(31));
		hdr.reserved = cpu_to_le32(0);

		memcpy(s->at_tx_buf, &hdr, sizeof(hdr));
		memcpy(s->at_tx_buf + sizeof(hdr), cur->data, flen);

		ret = ccif_rb_write_pkt_timeout(s, 5U, s->at_tx_buf,
						sizeof(hdr) + flen, wait_ms);
		if (ret)
			break;

		s->tx_seq[CCCI_CH_AT_TX] = (seq + 1U) & 0x7fffU;
		s->at_tx_cnt++;
		dev_dbg(s->dev, "%s: AT TX[%u] seq=%u len=%u\n",
			s->tag, s->at_tx_cnt, seq, flen);
	}
	mutex_unlock(&s->at_tx_lock);

	if (!ret)
		consume_skb(skb);
	return ret;
}

static int rmx3171_wwan_at_tx(struct wwan_port *port, struct sk_buff *skb)
{
	return rmx3171_wwan_at_tx_common(port, skb, 0U);
}

static int rmx3171_wwan_at_tx_blocking(struct wwan_port *port,
				       struct sk_buff *skb)
{
	return rmx3171_wwan_at_tx_common(port, skb, CCIF_RB_TX_WAIT_MS);
}

static const struct wwan_port_ops rmx3171_wwan_at_ops = {
	.start = rmx3171_wwan_at_start,
	.stop = rmx3171_wwan_at_stop,
	.tx = rmx3171_wwan_at_tx,
	.tx_blocking = rmx3171_wwan_at_tx_blocking,
};

static int md1_aud_q0_tx(void *priv, const void *pkt, u32 len,
			 unsigned int wait_ms)
{
	struct rmx3171_md1_session *s = priv;

	if (!s || READ_ONCE(s->early_fault))
		return -ENODEV;

	return ccif_rb_write_pkt_timeout(s, 0U, pkt, len, wait_ms);
}

static int md1_ccif_kthread_fn(void *data)
{
	struct rmx3171_md1_session *s = data;
	unsigned long next_poll =
		jiffies + msecs_to_jiffies(CCCI_STATUS_POLL_INTERVAL_MS);
	bool fault_handled = false;

	dev_info(s->dev, "%s: background CCIF0 service kthread started (Q0-Q6 + 15s keepalive)\n",
		 s->tag);
	set_freezable();

	while (!kthread_should_stop() && !atomic_read(&s->kthread_stopping)) {
		if (READ_ONCE(s->early_fault)) {
			if (!fault_handled) {
				fault_handled = true;
				rmx3171_cldma_md_fault(s->cldma);
				rmx3171_aud_md_fault(s->aud);
				dev_warn(s->dev, "%s: MD1 fault detected; rejecting AT TX and dumping SMEM diagnostics\n",
					 s->tag);
				md1_dump_smem_diag_summary(s, true);
			}
			wait_for_completion_interruptible_timeout(&s->ctx->ev_comp,
								   msecs_to_jiffies(100));
			try_to_freeze();
			continue;
		}

		md1_service_ccif_tick(s, s->rx_buf, 4096, true);
		if (atomic_xchg(&s->reset_poll_timer, 0)) {
			s->status_poll_pending = false;
			next_poll = jiffies +
				    msecs_to_jiffies(CCCI_STATUS_POLL_INTERVAL_MS);
		}

		if (!READ_ONCE(s->early_fault) &&
		    !time_before(jiffies, next_poll)) {
			int pret;

			if (s->status_poll_pending)
				dev_warn(s->dev, "%s: Q0 STATUS_TX keepalive #%u unanswered after %ums (MD1 may be stalled)\n",
					 s->tag, s->status_poll_tx_cnt,
					 CCCI_STATUS_POLL_INTERVAL_MS);

			pret = md1_send_status_poll(s);
			if (!pret) {
				s->status_poll_tx_cnt++;
				s->status_poll_pending = true;
				s->status_poll_sent_jiffies = jiffies;
				dev_dbg(s->dev, "%s: Q0 STATUS_TX keepalive #%u sent\n",
					s->tag, s->status_poll_tx_cnt);
			} else {
				dev_warn(s->dev, "%s: Q0 STATUS_TX keepalive send failed: %d\n",
					 s->tag, pret);
			}
			next_poll = jiffies +
				    msecs_to_jiffies(CCCI_STATUS_POLL_INTERVAL_MS);
		}
	}

	dev_info(s->dev, "%s: background CCIF0 service kthread exiting\n",
		 s->tag);
	return 0;
}

static void md1_persist_wwan_teardown(struct rmx3171_md1_session *s)
{
	struct wwan_port *port;

	if (!s)
		return;

	/*
	 * 0. Tear down CLDMA data plane and WWAN raw-IP netdevs first while
	 *    cldma-bclk and MD1 are still live.
	 */
	if (s->cldma) {
		rmx3171_cldma_teardown(s->cldma);
		s->cldma = NULL;
	}

	/*
	 * 1. Detach RX delivery first so the CCIF0 kthread can never call
	 *    wwan_port_rx() once wwan_remove_port() starts freeing port state.
	 */
	spin_lock(&s->at_rx_lock);
	WRITE_ONCE(s->at_closing, true);
	port = s->at_port;
	s->at_port = NULL;
	s->at_open = false;
	skb_queue_purge(&s->at_early_rxq);
	spin_unlock(&s->at_rx_lock);

	/*
	 * 2. Unregister WWAN port: acquires port->ops_lock, waits for any
	 *    in-flight .start/.stop/.tx, clears port->ops, and wakes open fds.
	 */
	if (port)
		wwan_remove_port(port);

	/* 2b. Wake blocked ccci_aud readers, deregister miscdev, detach TX. */
	if (s->aud)
		rmx3171_aud_prepare_teardown(s->aud);

	/* 3. Stop background CCIF0 service kthread cleanly. */
	if (s->ccif_thread) {
		atomic_set(&s->kthread_stopping, 1);
		if (s->ctx)
			complete(&s->ctx->ev_comp);
		kthread_stop(s->ccif_thread);
		s->ccif_thread = NULL;
	}

	/* 4. Dump final session telemetry while MMIO/SMEM/clocks are still live. */
	if (s->md_let_go_done)
		md1_session_dump_diag(s, true);

	if (s->aud) {
		rmx3171_aud_teardown(s->aud);
		s->aud = NULL;
	}

	/*
	 * 5. Power MD1 down to md1 off-0, free IRQs, reset CCIF0, disable clocks,
	 *    restore VMODEM & SPM[0x000] & TOPCKGEN[0x0], free RAM shadow FS,
	 *    and disable pm_runtime.
	 */
	md1_session_teardown(s, true);

	if (s->wakeup_inited) {
		device_init_wakeup(s->dev, false);
		s->wakeup_inited = false;
	}

	kfree(s->at_tx_buf);
	s->at_tx_buf = NULL;
	kvfree(s->rx_buf);
	s->rx_buf = NULL;
	kfree(s);
}

static int run_stage8_persist_wwan_at(struct platform_device *pdev)
{
	struct wwan_port_caps caps = {
		.frag_len = WWAN_AT_FRAG_LEN,
		.headroom_len = sizeof(struct ccci_header),
	};
	struct rmx3171_md1_session *s;
	struct wwan_port *port;
	struct task_struct *th;
	unsigned int hs1_ms = clamp(p1b_s2_timeout_ms, P1B_S2_HS1_MIN_MS,
				    P1B_S2_HS1_MAX_MS);
	unsigned int hs2_ms = clamp(p1b_s3_timeout_ms, P1B_S3_HS2_MIN_MS,
				    P1B_S3_HS2_MAX_MS);
	unsigned long deadline;
	int ret;

	dev_info(&pdev->dev,
		 "=== Stage 8: Phase 2B Persistent /dev/wwan0at0 (Q5 ch 12/10, SIM-less, zero eMMC, hs1=%u ms, hs2=%u ms) ===\n",
		 hs1_ms, hs2_ms);

	s = kzalloc_obj(*s);
	if (!s)
		return -ENOMEM;

	s->pdev = pdev;
	s->dev = &pdev->dev;
	s->tag = "wwan_at";
	s->smem_map_size = MD_SMEM_NCACHE_ACTIVE_END;
	s->persist_wwan = true;
	mutex_init(&s->ccif_db_lock);
	mutex_init(&s->ccif_q0_tx_lock);
	mutex_init(&s->at_tx_lock);
	spin_lock_init(&s->at_rx_lock);
	skb_queue_head_init(&s->at_early_rxq);
	atomic_set(&s->kthread_stopping, 0);

	s->fs = shadow_fs_alloc();
	s->rx_buf = kvmalloc(4096, GFP_KERNEL);
	s->at_tx_buf = kmalloc(sizeof(struct ccci_header) + WWAN_AT_FRAG_LEN,
			       GFP_KERNEL);
	if (!s->fs || !s->rx_buf || !s->at_tx_buf) {
		ret = -ENOMEM;
		goto err_teardown;
	}

	if (nvram_seed) {
		ret = shadow_fs_load_nvram_seed(s->dev, s->tag, s->fs);
		if (ret)
			goto err_teardown;
	}

	ret = md1_session_prepare_and_preflight(s, true);
	if (ret)
		goto err_teardown;

	if (enable_aud) {
		struct rmx3171_aud_config aud_cfg = {
			.dev = s->dev,
			.tag = s->tag,
			.smem_base = s->smem_phys,
			.smem_size = min_t(size_t, s->smem_res_size,
					   s->smem_map_size),
			.q0_tx = md1_aud_q0_tx,
			.tx_priv = s,
		};

		s->aud = rmx3171_aud_alloc(&aud_cfg);
		if (IS_ERR(s->aud)) {
			ret = PTR_ERR(s->aud);
			s->aud = NULL;
			dev_err(s->dev, "%s: ccci_aud alloc failed: %d\n",
				s->tag, ret);
			goto err_teardown;
		}
	}

	s->ctx->irq_unlimited = true;

	ret = md1_session_power_on_and_let_go(s);
	if (ret)
		goto err_teardown;

	md1_session_wait_hs1(s, hs1_ms);
	if (READ_ONCE(s->early_fault)) {
		ret = -EIO;
		goto err_teardown;
	}
	if (!s->hs1_received) {
		ret = -ETIMEDOUT;
		goto err_teardown;
	}

	if (s->sram_snap[4] != MD_FEATURE_QUERY_PATTERN ||
	    s->sram_snap[21] != MD_FEATURE_QUERY_PATTERN) {
		dev_err(s->dev, "%s: HS1 pattern mismatch (head=0x%08x tail=0x%08x); aborting RT reply\n",
			s->tag, s->sram_snap[4], s->sram_snap[21]);
		ret = -EBADMSG;
		goto err_teardown;
	}

	ret = md1_prepare_and_send_runtime_data(s);
	if (ret)
		goto err_teardown;

	deadline = jiffies + msecs_to_jiffies(hs2_ms);
	while (time_before(jiffies, deadline)) {
		md1_service_ccif_tick(s, s->rx_buf, 4096, false);
		if (s->hs2_received || READ_ONCE(s->early_fault))
			break;
	}

	if (READ_ONCE(s->early_fault)) {
		ret = -EIO;
		goto err_teardown;
	}
	if (!s->hs2_received) {
		ret = -ETIMEDOUT;
		goto err_teardown;
	}

	/* Start continuous Q0-Q6 kthread immediately after HS2 so MD1 never stalls */
	th = kthread_run(md1_ccif_kthread_fn, s, "rmx3171-md1-ccif0");
	if (IS_ERR(th)) {
		ret = PTR_ERR(th);
		dev_err(s->dev, "%s: failed to start CCIF0 kthread: %d\n",
			s->tag, ret);
		goto err_teardown;
	}
	s->ccif_thread = th;

	port = wwan_create_port(s->dev, WWAN_PORT_AT, &rmx3171_wwan_at_ops,
				&caps, s);
	if (IS_ERR(port)) {
		ret = PTR_ERR(port);
		dev_err(s->dev, "%s: wwan_create_port(WWAN_PORT_AT) failed: %d\n",
			s->tag, ret);
		goto err_teardown;
	}

	spin_lock(&s->at_rx_lock);
	s->at_port = port;
	spin_unlock(&s->at_rx_lock);

	if (enable_cldma) {
		struct rmx3171_cldma *cldma;

		cldma = rmx3171_cldma_init(s->pdev, s->cldma_ao, s->cldma_pd);
		if (IS_ERR(cldma)) {
			ret = PTR_ERR(cldma);
			dev_err(s->dev, "%s: CLDMA init failed: %d\n",
				s->tag, ret);
			goto err_teardown;
		}
		s->cldma = cldma;
	}

	if (s->aud) {
		ret = rmx3171_aud_register(s->aud);
		if (ret)
			goto err_teardown;
	}

	device_init_wakeup(s->dev, true);
	s->wakeup_inited = true;
	atomic_set(&s->ctx->wakeup_armed, 1);

	platform_set_drvdata(pdev, s);
	dev_info(s->dev, "%s: persistent WWAN AT port ready (Q5 TX=%u RX=%u, hs2=%ums, cldma=%u, aud=%u, ephemeral RAM shadow FS)\n",
		 s->tag, CCCI_CH_AT_TX, CCCI_CH_AT_RX, s->hs2_ms,
		 !!s->cldma, !!s->aud);
	return 0;

err_teardown:
	md1_persist_wwan_teardown(s);
	return ret;
}
#else
static void md1_persist_wwan_teardown(struct rmx3171_md1_session *s)
{
}

static int run_stage8_persist_wwan_at(struct platform_device *pdev)
{
	dev_err(&pdev->dev, "persist_wwan_at=1 requires CONFIG_WWAN\n");
	return -EOPNOTSUPP;
}
#endif

static int rmx3171_md1_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *cldma_ao, *ap_ccif0;
	struct clk *clk_cldma, *clk_ccif_ap, *clk_ccif_md;
	int ret;

	if (persist_wwan_at)
		return run_stage8_persist_wwan_at(pdev);

	if (test_p2_at)
		return run_stage6_p1b_s3(pdev, true);

	if (test_p1b_s3)
		return run_stage6_p1b_s3(pdev, false);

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
	struct rmx3171_md1_session *s = platform_get_drvdata(pdev);

	if (s) {
		platform_set_drvdata(pdev, NULL);
		md1_persist_wwan_teardown(s);
	} else {
		pm_runtime_disable(&pdev->dev);
	}
	dev_info(&pdev->dev, "unbound cleanly\n");
}

static int rmx3171_md1_pd_suspend(struct device *dev)
{
	struct rmx3171_md1_session *s = dev_get_drvdata(dev);
	int ret;

	if (!s || !s->persist_wwan || !s->irq_ccif0_req ||
	    READ_ONCE(s->early_fault))
		return 0;

	if (device_may_wakeup(dev) && !s->irq_ccif0_wake_enabled) {
		ret = enable_irq_wake(s->irq_ccif0);
		if (ret)
			dev_warn(dev, "%s: enable_irq_wake(ap-ccif0=%d) failed: %d\n",
				 s->tag, s->irq_ccif0, ret);
		else
			s->irq_ccif0_wake_enabled = true;
	}

	return 0;
}

static int rmx3171_md1_pd_resume(struct device *dev)
{
	struct rmx3171_md1_session *s = dev_get_drvdata(dev);

	if (!s || !s->persist_wwan)
		return 0;

	if (s->irq_ccif0_wake_enabled) {
		disable_irq_wake(s->irq_ccif0);
		s->irq_ccif0_wake_enabled = false;
	}

	atomic_set(&s->reset_poll_timer, 1);
	if (s->ctx)
		complete(&s->ctx->ev_comp);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(rmx3171_md1_pm_ops,
				rmx3171_md1_pd_suspend,
				rmx3171_md1_pd_resume);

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
		.pm = pm_sleep_ptr(&rmx3171_md1_pm_ops),
	},
};

static int __init rmx3171_md1_probe_init(void)
{
	int pd_stages = (test_pd ? 1 : 0) + (test_p1b_s2 ? 1 : 0) +
			(test_p1b_s3 ? 1 : 0) + (test_p2_at ? 1 : 0) +
			(persist_wwan_at ? 1 : 0);
	int ret;

	pr_info("loaded (test_tags=%d test_smc=%d test_pd=%d test_p1b_ro=%d test_p1b_s2=%d test_p1b_s3=%d test_p2_at=%d persist_wwan_at=%d enable_cldma=%d enable_aud=%d nvram_seed=%d)\n",
		test_tags, test_smc, test_pd, test_p1b_ro, test_p1b_s2,
		test_p1b_s3, test_p2_at, persist_wwan_at, enable_cldma,
		enable_aud, nvram_seed);

	if (!test_tags && !test_smc && !test_pd && !test_p1b_ro &&
	    !test_p1b_s2 && !test_p1b_s3 && !test_p2_at && !persist_wwan_at &&
	    !enable_cldma && !enable_aud) {
		pr_info("idle load (all opt-in params 0); nothing executed\n");
		return 0;
	}

	if (enable_cldma && !persist_wwan_at) {
		pr_err("enable_cldma=1 requires persist_wwan_at=1\n");
		return -EINVAL;
	}

	if (enable_aud && !persist_wwan_at) {
		pr_err("enable_aud=1 requires persist_wwan_at=1\n");
		return -EINVAL;
	}

	if (pd_stages > 1) {
		pr_err("test_pd, test_p1b_s2, test_p1b_s3, test_p2_at, and persist_wwan_at are mutually exclusive; run one stage at a time\n");
		return -EINVAL;
	}

	if (persist_wwan_at && !IS_ENABLED(CONFIG_WWAN)) {
		pr_err("persist_wwan_at=1 requires CONFIG_WWAN\n");
		return -EOPNOTSUPP;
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

	if (pd_stages == 1) {
		ret = platform_driver_register(&rmx3171_md1_pd_driver);
		if (ret) {
			pr_err("stage%u: platform_driver_register failed: %d\n",
			       persist_wwan_at ? 8U :
			       (test_p2_at ? 7U :
				(test_p1b_s3 ? 6U : (test_p1b_s2 ? 5U : 3U))),
			       ret);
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

MODULE_DESCRIPTION("RMX3171 MT6768 MD1 opt-in hardware probe and persistent WWAN AT bridge");
MODULE_LICENSE("GPL");
