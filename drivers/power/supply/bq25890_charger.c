// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * TI BQ25890 charger driver
 *
 * Copyright (C) 2015 Intel Corporation
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/limits.h>
#include <linux/power_supply.h>
#include <linux/power/bq25890_charger.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/usb/phy.h>

#include <linux/acpi.h>
#include <linux/of.h>

#define BQ25890_MANUFACTURER		"Texas Instruments"
#define BQ25890_IRQ_PIN			"bq25890_irq"

#define BQ25890_ID			3
#define BQ25895_ID			7
#define BQ25896_ID			0

#define PUMP_EXPRESS_START_DELAY	(5 * HZ)
#define PUMP_EXPRESS_MAX_TRIES		6
#define PUMP_EXPRESS_VBUS_MARGIN_uV	1000000

#define BQ25890_JEITA_POLL_INTERVAL	(5 * HZ)
#define BQ25890_ADC_RETRY_INTERVAL	(1 * HZ)
#define BQ25890_EXT_POWER_DEBOUNCE	msecs_to_jiffies(200)
#define BQ25890_PD_RETRY_INTERVAL	(5 * HZ)
#define BQ25890_HV_REENTRY_COOLDOWN	(30 * HZ)
#define BQ25890_SUSPEND_STEPDOWN_MS	1000
#define BQ25890_VINDPM_5V_UV		4400000
#define BQ25890_VINDPM_9V_UV		8200000
#define BQ25890_HV_DROP_VBAT_UV		4380000
#define BQ25890_HV_ALLOW_VBAT_UV	4150000
#define BQ25890_HV_ALLOW_TEMP_MC	40000
#define BQ25890_SAFE_INIT_ICHG_UA	2048000
#define BQ25890_SUSPEND_SAFE_ICHG_UA	1536000
#define BQ25890_TEMP_UNKNOWN_ICHG_UA	1536000
#define BQ25890_COLD_HALT_TRIP_MC	0
#define BQ25890_COLD_HALT_CLEAR_MC	2000
#define BQ25890_WARM_THROTTLE_TRIP_MC	42000
#define BQ25890_WARM_THROTTLE_CLEAR_MC	40000
#define BQ25890_JEITA_WARM_TRIP_MC	45000
#define BQ25890_JEITA_WARM_CLEAR_MC	43000
#define BQ25890_USB_OVERHEAT_TRIP_MC	57000
#define BQ25890_USB_OVERHEAT_CLEAR_MC	52000
#define BQ25890_HOT_HALT_TRIP_MC	53000
#define BQ25890_HOT_HALT_CLEAR_MC	50000

static const u32 bq25890_cooling_ichg_tbl[] = {
	UINT_MAX, 2048000, 1536000, 1024000, 512000
};

#define BQ25890_MAX_COOLING_STATE	(ARRAY_SIZE(bq25890_cooling_ichg_tbl) - 1)

enum bq25890_chip_version {
	BQ25890,
	BQ25892,
	BQ25895,
	BQ25896,
};

static const char *const bq25890_chip_name[] = {
	"BQ25890",
	"BQ25892",
	"BQ25895",
	"BQ25896",
};

enum bq25890_fields {
	F_EN_HIZ, F_EN_ILIM, F_IINLIM,				     /* Reg00 */
	F_BHOT, F_BCOLD, F_VINDPM_OFS,				     /* Reg01 */
	F_CONV_START, F_CONV_RATE, F_BOOSTF, F_ICO_EN,
	F_HVDCP_EN, F_MAXC_EN, F_FORCE_DPM, F_AUTO_DPDM_EN,	     /* Reg02 */
	F_BAT_LOAD_EN, F_WD_RST, F_OTG_CFG, F_CHG_CFG, F_SYSVMIN,
	F_MIN_VBAT_SEL,						     /* Reg03 */
	F_PUMPX_EN, F_ICHG,					     /* Reg04 */
	F_IPRECHG, F_ITERM,					     /* Reg05 */
	F_VREG, F_BATLOWV, F_VRECHG,				     /* Reg06 */
	F_TERM_EN, F_STAT_DIS, F_WD, F_TMR_EN, F_CHG_TMR,
	F_JEITA_ISET,						     /* Reg07 */
	F_BATCMP, F_VCLAMP, F_TREG,				     /* Reg08 */
	F_FORCE_ICO, F_TMR2X_EN, F_BATFET_DIS, F_JEITA_VSET,
	F_BATFET_DLY, F_BATFET_RST_EN, F_PUMPX_UP, F_PUMPX_DN,	     /* Reg09 */
	F_BOOSTV, F_PFM_OTG_DIS, F_BOOSTI,			     /* Reg0A */
	F_VBUS_STAT, F_CHG_STAT, F_PG_STAT, F_SDP_STAT, F_0B_RSVD,
	F_VSYS_STAT,						     /* Reg0B */
	F_WD_FAULT, F_BOOST_FAULT, F_CHG_FAULT, F_BAT_FAULT,
	F_NTC_FAULT,						     /* Reg0C */
	F_FORCE_VINDPM, F_VINDPM,				     /* Reg0D */
	F_THERM_STAT, F_BATV,					     /* Reg0E */
	F_SYSV,							     /* Reg0F */
	F_TSPCT,						     /* Reg10 */
	F_VBUS_GD, F_VBUSV,					     /* Reg11 */
	F_ICHGR,						     /* Reg12 */
	F_VDPM_STAT, F_IDPM_STAT, F_IDPM_LIM,			     /* Reg13 */
	F_REG_RST, F_ICO_OPTIMIZED, F_PN, F_TS_PROFILE, F_DEV_REV,   /* Reg14 */

	F_MAX_FIELDS
};

/* initial field values, converted to register values */
struct bq25890_init_data {
	u8 ichg;	/* charge current		*/
	u8 vreg;	/* regulation voltage		*/
	u8 iterm;	/* termination current		*/
	u8 iprechg;	/* precharge current		*/
	u8 sysvmin;	/* minimum system voltage limit */
	u8 boostv;	/* boost regulation voltage	*/
	u8 boosti;	/* boost current limit		*/
	u8 boostf;	/* boost frequency		*/
	u8 ilim_en;	/* enable ILIM pin		*/
	u8 treg;	/* thermal regulation threshold */
	u8 rbatcomp;	/* IBAT sense resistor value    */
	u8 vclamp;	/* IBAT compensation voltage limit */
};

struct bq25890_state {
	u8 online;
	u8 hiz;
	u8 chrg_status;
	u8 chrg_fault;
	u8 vsys_status;
	u8 boost_fault;
	u8 bat_fault;
	u8 ntc_fault;
};

struct bq25890_device {
	struct i2c_client *client;
	struct device *dev;
	struct power_supply *charger;
	struct power_supply *secondary_chrg;
	struct power_supply *supplier_psy;
	struct power_supply_desc desc;
	char name[28]; /* "bq25890-charger-%d" */
	int id;

	struct usb_phy *usb_phy;
	struct notifier_block usb_nb;
	struct notifier_block pm_nb;
	struct notifier_block reboot_nb;
	struct work_struct usb_work;
	struct delayed_work pump_express_work;
	struct delayed_work jeita_work;
	unsigned long usb_event;
	bool pm_nb_registered;

	struct thermal_cooling_device *cdev;
	struct thermal_zone_device *bat_tz;
	struct thermal_zone_device *usb_l_tz;
	struct thermal_zone_device *usb_r_tz;

	struct regmap *rmap;
	struct regmap_field *rmap_fields[F_MAX_FIELDS];

	bool skip_reset;
	bool read_back_init_data;
	bool force_hiz;
	bool has_monitored_battery;
	bool pd_online;
	int pd_usb_type;
	u32 pd_voltage_uv;
	u32 pd_current_ua;
	u32 user_ichg_ua;
	u32 user_vreg_uv;
	u32 user_iinlim_ua;
	unsigned int cooling_state;
	bool hv_allowed;
	bool hv_cooldown_active;
	bool usb_overheat;
	bool cold_halted;
	bool hot_halted;
	bool warm_jeita;
	bool warm_throttled;
	bool chg_halted;
	bool suspending;
	bool pd_retry_needed;
	bool pd_req_sent;
	bool pd_hv_synced;
	bool jeita_initialized;
	const char *jeita_zone_name;
	unsigned long last_pd_req_jiffies;
	unsigned long hv_cooldown_until;
	u32 pump_express_vbus_max;
	u32 iinlim_percentage;
	enum bq25890_chip_version chip_version;
	struct bq25890_init_data init_data;
	struct bq25890_state state;

	struct mutex lock; /* protect state data */
};

static DEFINE_IDR(bq25890_id);
static DEFINE_MUTEX(bq25890_id_mutex);

static const struct regmap_range bq25890_readonly_reg_ranges[] = {
	regmap_reg_range(0x0b, 0x0c),
	regmap_reg_range(0x0e, 0x13),
};

static const struct regmap_access_table bq25890_writeable_regs = {
	.no_ranges = bq25890_readonly_reg_ranges,
	.n_no_ranges = ARRAY_SIZE(bq25890_readonly_reg_ranges),
};

static const struct regmap_range bq25890_volatile_reg_ranges[] = {
	regmap_reg_range(0x00, 0x00),
	regmap_reg_range(0x02, 0x02),
	regmap_reg_range(0x09, 0x09),
	regmap_reg_range(0x0b, 0x14),
};

static const struct regmap_access_table bq25890_volatile_regs = {
	.yes_ranges = bq25890_volatile_reg_ranges,
	.n_yes_ranges = ARRAY_SIZE(bq25890_volatile_reg_ranges),
};

static const struct regmap_config bq25890_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,

	.max_register = 0x14,
	.cache_type = REGCACHE_MAPLE,

	.wr_table = &bq25890_writeable_regs,
	.volatile_table = &bq25890_volatile_regs,
};

static const struct reg_field bq25890_reg_fields[] = {
	/* REG00 */
	[F_EN_HIZ]		= REG_FIELD(0x00, 7, 7),
	[F_EN_ILIM]		= REG_FIELD(0x00, 6, 6),
	[F_IINLIM]		= REG_FIELD(0x00, 0, 5),
	/* REG01 */
	[F_BHOT]		= REG_FIELD(0x01, 6, 7),
	[F_BCOLD]		= REG_FIELD(0x01, 5, 5),
	[F_VINDPM_OFS]		= REG_FIELD(0x01, 0, 4),
	/* REG02 */
	[F_CONV_START]		= REG_FIELD(0x02, 7, 7),
	[F_CONV_RATE]		= REG_FIELD(0x02, 6, 6),
	[F_BOOSTF]		= REG_FIELD(0x02, 5, 5),
	[F_ICO_EN]		= REG_FIELD(0x02, 4, 4),
	[F_HVDCP_EN]		= REG_FIELD(0x02, 3, 3),  // reserved on BQ25896
	[F_MAXC_EN]		= REG_FIELD(0x02, 2, 2),  // reserved on BQ25896
	[F_FORCE_DPM]		= REG_FIELD(0x02, 1, 1),
	[F_AUTO_DPDM_EN]	= REG_FIELD(0x02, 0, 0),
	/* REG03 */
	[F_BAT_LOAD_EN]		= REG_FIELD(0x03, 7, 7),
	[F_WD_RST]		= REG_FIELD(0x03, 6, 6),
	[F_OTG_CFG]		= REG_FIELD(0x03, 5, 5),
	[F_CHG_CFG]		= REG_FIELD(0x03, 4, 4),
	[F_SYSVMIN]		= REG_FIELD(0x03, 1, 3),
	[F_MIN_VBAT_SEL]	= REG_FIELD(0x03, 0, 0), // BQ25896 only
	/* REG04 */
	[F_PUMPX_EN]		= REG_FIELD(0x04, 7, 7),
	[F_ICHG]		= REG_FIELD(0x04, 0, 6),
	/* REG05 */
	[F_IPRECHG]		= REG_FIELD(0x05, 4, 7),
	[F_ITERM]		= REG_FIELD(0x05, 0, 3),
	/* REG06 */
	[F_VREG]		= REG_FIELD(0x06, 2, 7),
	[F_BATLOWV]		= REG_FIELD(0x06, 1, 1),
	[F_VRECHG]		= REG_FIELD(0x06, 0, 0),
	/* REG07 */
	[F_TERM_EN]		= REG_FIELD(0x07, 7, 7),
	[F_STAT_DIS]		= REG_FIELD(0x07, 6, 6),
	[F_WD]			= REG_FIELD(0x07, 4, 5),
	[F_TMR_EN]		= REG_FIELD(0x07, 3, 3),
	[F_CHG_TMR]		= REG_FIELD(0x07, 1, 2),
	[F_JEITA_ISET]		= REG_FIELD(0x07, 0, 0), // reserved on BQ25895
	/* REG08 */
	[F_BATCMP]		= REG_FIELD(0x08, 5, 7),
	[F_VCLAMP]		= REG_FIELD(0x08, 2, 4),
	[F_TREG]		= REG_FIELD(0x08, 0, 1),
	/* REG09 */
	[F_FORCE_ICO]		= REG_FIELD(0x09, 7, 7),
	[F_TMR2X_EN]		= REG_FIELD(0x09, 6, 6),
	[F_BATFET_DIS]		= REG_FIELD(0x09, 5, 5),
	[F_JEITA_VSET]		= REG_FIELD(0x09, 4, 4), // reserved on BQ25895
	[F_BATFET_DLY]		= REG_FIELD(0x09, 3, 3),
	[F_BATFET_RST_EN]	= REG_FIELD(0x09, 2, 2),
	[F_PUMPX_UP]		= REG_FIELD(0x09, 1, 1),
	[F_PUMPX_DN]		= REG_FIELD(0x09, 0, 0),
	/* REG0A */
	[F_BOOSTV]		= REG_FIELD(0x0A, 4, 7),
	[F_BOOSTI]		= REG_FIELD(0x0A, 0, 2), // reserved on BQ25895
	[F_PFM_OTG_DIS]		= REG_FIELD(0x0A, 3, 3), // BQ25896 only
	/* REG0B */
	[F_VBUS_STAT]		= REG_FIELD(0x0B, 5, 7),
	[F_CHG_STAT]		= REG_FIELD(0x0B, 3, 4),
	[F_PG_STAT]		= REG_FIELD(0x0B, 2, 2),
	[F_SDP_STAT]		= REG_FIELD(0x0B, 1, 1), // reserved on BQ25896
	[F_VSYS_STAT]		= REG_FIELD(0x0B, 0, 0),
	/* REG0C */
	[F_WD_FAULT]		= REG_FIELD(0x0C, 7, 7),
	[F_BOOST_FAULT]		= REG_FIELD(0x0C, 6, 6),
	[F_CHG_FAULT]		= REG_FIELD(0x0C, 4, 5),
	[F_BAT_FAULT]		= REG_FIELD(0x0C, 3, 3),
	[F_NTC_FAULT]		= REG_FIELD(0x0C, 0, 2),
	/* REG0D */
	[F_FORCE_VINDPM]	= REG_FIELD(0x0D, 7, 7),
	[F_VINDPM]		= REG_FIELD(0x0D, 0, 6),
	/* REG0E */
	[F_THERM_STAT]		= REG_FIELD(0x0E, 7, 7),
	[F_BATV]		= REG_FIELD(0x0E, 0, 6),
	/* REG0F */
	[F_SYSV]		= REG_FIELD(0x0F, 0, 6),
	/* REG10 */
	[F_TSPCT]		= REG_FIELD(0x10, 0, 6),
	/* REG11 */
	[F_VBUS_GD]		= REG_FIELD(0x11, 7, 7),
	[F_VBUSV]		= REG_FIELD(0x11, 0, 6),
	/* REG12 */
	[F_ICHGR]		= REG_FIELD(0x12, 0, 6),
	/* REG13 */
	[F_VDPM_STAT]		= REG_FIELD(0x13, 7, 7),
	[F_IDPM_STAT]		= REG_FIELD(0x13, 6, 6),
	[F_IDPM_LIM]		= REG_FIELD(0x13, 0, 5),
	/* REG14 */
	[F_REG_RST]		= REG_FIELD(0x14, 7, 7),
	[F_ICO_OPTIMIZED]	= REG_FIELD(0x14, 6, 6),
	[F_PN]			= REG_FIELD(0x14, 3, 5),
	[F_TS_PROFILE]		= REG_FIELD(0x14, 2, 2),
	[F_DEV_REV]		= REG_FIELD(0x14, 0, 1)
};

/*
 * Most of the val -> idx conversions can be computed, given the minimum,
 * maximum and the step between values. For the rest of conversions, we use
 * lookup tables.
 */
enum bq25890_table_ids {
	/* range tables */
	TBL_ICHG,
	TBL_ITERM,
	TBL_IINLIM,
	TBL_VREG,
	TBL_BOOSTV,
	TBL_SYSVMIN,
	TBL_VBUSV,
	TBL_VBATCOMP,
	TBL_RBATCOMP,

	/* lookup tables */
	TBL_TREG,
	TBL_BOOSTI,
	TBL_TSPCT,
};

/* Thermal Regulation Threshold lookup table, in degrees Celsius */
static const u32 bq25890_treg_tbl[] = { 60, 80, 100, 120 };

#define BQ25890_TREG_TBL_SIZE		ARRAY_SIZE(bq25890_treg_tbl)

/* Boost mode current limit lookup table, in uA */
static const u32 bq25890_boosti_tbl[] = {
	500000, 700000, 1100000, 1300000, 1600000, 1800000, 2100000, 2400000
};

#define BQ25890_BOOSTI_TBL_SIZE		ARRAY_SIZE(bq25890_boosti_tbl)

/* NTC 10K temperature lookup table in tenths of a degree */
static const u32 bq25890_tspct_tbl[] = {
	850, 840, 830, 820, 810, 800, 790, 780,
	770, 760, 750, 740, 730, 720, 710, 700,
	690, 685, 680, 675, 670, 660, 650, 645,
	640, 630, 620, 615, 610, 600, 590, 585,
	580, 570, 565, 560, 550, 540, 535, 530,
	520, 515, 510, 500, 495, 490, 480, 475,
	470, 460, 455, 450, 440, 435, 430, 425,
	420, 410, 405, 400, 390, 385, 380, 370,
	365, 360, 355, 350, 340, 335, 330, 320,
	310, 305, 300, 290, 285, 280, 275, 270,
	260, 250, 245, 240, 230, 225, 220, 210,
	205, 200, 190, 180, 175, 170, 160, 150,
	145, 140, 130, 120, 115, 110, 100, 90,
	80, 70, 60, 50, 40, 30, 20, 10,
	0, -10, -20, -30, -40, -60, -70, -80,
	-90, -100, -120, -140, -150, -170, -190, -210,
};

#define BQ25890_TSPCT_TBL_SIZE		ARRAY_SIZE(bq25890_tspct_tbl)

struct bq25890_range {
	u32 min;
	u32 max;
	u32 step;
};

struct bq25890_lookup {
	const u32 *tbl;
	u32 size;
};

static const union {
	struct bq25890_range  rt;
	struct bq25890_lookup lt;
} bq25890_tables[] = {
	/* range tables */
	/* TODO: BQ25896 has max ICHG 3008 mA */
	[TBL_ICHG] =	 { .rt = {0,        5056000, 64000} },	 /* uA */
	[TBL_ITERM] =	 { .rt = {64000,    1024000, 64000} },	 /* uA */
	[TBL_IINLIM] =   { .rt = {100000,   3250000, 50000} },	 /* uA */
	[TBL_VREG] =	 { .rt = {3840000,  4608000, 16000} },	 /* uV */
	[TBL_BOOSTV] =	 { .rt = {4550000,  5510000, 64000} },	 /* uV */
	[TBL_SYSVMIN] =  { .rt = {3000000,  3700000, 100000} },	 /* uV */
	[TBL_VBUSV] =	 { .rt = {2600000, 15300000, 100000} },	 /* uV */
	[TBL_VBATCOMP] = { .rt = {0,         224000, 32000} },	 /* uV */
	[TBL_RBATCOMP] = { .rt = {0,         140000, 20000} },	 /* uOhm */

	/* lookup tables */
	[TBL_TREG] =	{ .lt = {bq25890_treg_tbl, BQ25890_TREG_TBL_SIZE} },
	[TBL_BOOSTI] =	{ .lt = {bq25890_boosti_tbl, BQ25890_BOOSTI_TBL_SIZE} },
	[TBL_TSPCT] =	{ .lt = {bq25890_tspct_tbl, BQ25890_TSPCT_TBL_SIZE} }
};

static int bq25890_field_read(struct bq25890_device *bq,
			      enum bq25890_fields field_id)
{
	int ret;
	int val;

	ret = regmap_field_read(bq->rmap_fields[field_id], &val);
	if (ret < 0)
		return ret;

	return val;
}

static int bq25890_field_write(struct bq25890_device *bq,
			       enum bq25890_fields field_id, u8 val)
{
	return regmap_field_write(bq->rmap_fields[field_id], val);
}

static u8 bq25890_find_idx(u32 value, enum bq25890_table_ids id)
{
	u8 idx;

	if (id >= TBL_TREG) {
		const u32 *tbl = bq25890_tables[id].lt.tbl;
		u32 tbl_size = bq25890_tables[id].lt.size;

		for (idx = 1; idx < tbl_size && tbl[idx] <= value; idx++)
			;
	} else {
		const struct bq25890_range *rtbl = &bq25890_tables[id].rt;
		u8 rtbl_size;

		rtbl_size = (rtbl->max - rtbl->min) / rtbl->step + 1;

		for (idx = 1;
		     idx < rtbl_size && (idx * rtbl->step + rtbl->min <= value);
		     idx++)
			;
	}

	return idx - 1;
}

static u32 bq25890_find_val(u8 idx, enum bq25890_table_ids id)
{
	const struct bq25890_range *rtbl;

	/* lookup table? */
	if (id >= TBL_TREG)
		return bq25890_tables[id].lt.tbl[idx];

	/* range table */
	rtbl = &bq25890_tables[id].rt;

	return (rtbl->min + idx * rtbl->step);
}

enum bq25890_status {
	STATUS_NOT_CHARGING,
	STATUS_PRE_CHARGING,
	STATUS_FAST_CHARGING,
	STATUS_TERMINATION_DONE,
};

enum bq25890_chrg_fault {
	CHRG_FAULT_NORMAL,
	CHRG_FAULT_INPUT,
	CHRG_FAULT_THERMAL_SHUTDOWN,
	CHRG_FAULT_TIMER_EXPIRED,
};

enum bq25890_ntc_fault {
	NTC_FAULT_NORMAL = 0,
	NTC_FAULT_WARM = 2,
	NTC_FAULT_COOL = 3,
	NTC_FAULT_COLD = 5,
	NTC_FAULT_HOT = 6,
};

static bool bq25890_is_adc_property(enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
	case POWER_SUPPLY_PROP_TEMP:
		return true;

	default:
		return false;
	}
}

static irqreturn_t __bq25890_handle_irq(struct bq25890_device *bq);

static int bq25890_get_vbus_voltage(struct bq25890_device *bq)
{
	int ret;

	ret = bq25890_field_read(bq, F_VBUSV);
	if (ret < 0)
		return ret;

	return bq25890_find_val(ret, TBL_VBUSV);
}

static void bq25890_update_state(struct bq25890_device *bq,
				 enum power_supply_property psp,
				 struct bq25890_state *state)
{
	bool do_adc_conv;
	int ret;

	mutex_lock(&bq->lock);
	/* update state in case we lost an interrupt */
	__bq25890_handle_irq(bq);
	*state = bq->state;
	do_adc_conv = (!state->online || state->hiz) && bq25890_is_adc_property(psp);
	if (do_adc_conv)
		bq25890_field_write(bq, F_CONV_START, 1);
	mutex_unlock(&bq->lock);

	if (do_adc_conv)
		regmap_field_read_poll_timeout(bq->rmap_fields[F_CONV_START],
			ret, !ret, 25000, 1000000);
}

static int bq25890_power_supply_get_property(struct power_supply *psy,
					     enum power_supply_property psp,
					     union power_supply_propval *val)
{
	struct bq25890_device *bq = power_supply_get_drvdata(psy);
	struct bq25890_state state;
	int ret;

	bq25890_update_state(bq, psp, &state);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (!state.online || state.hiz)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (state.chrg_status == STATUS_NOT_CHARGING)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else if (state.chrg_status == STATUS_PRE_CHARGING ||
			 state.chrg_status == STATUS_FAST_CHARGING)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (state.chrg_status == STATUS_TERMINATION_DONE)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;

		break;

	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		if (!state.online || state.hiz ||
		    state.chrg_status == STATUS_NOT_CHARGING ||
		    state.chrg_status == STATUS_TERMINATION_DONE)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
		else if (state.chrg_status == STATUS_PRE_CHARGING)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		else if (state.chrg_status == STATUS_FAST_CHARGING)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
		else /* unreachable */
			val->intval = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
		break;

	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = BQ25890_MANUFACTURER;
		break;

	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = bq25890_chip_name[bq->chip_version];
		break;

	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = state.online && !state.hiz;
		break;

	case POWER_SUPPLY_PROP_HEALTH:
		if (!state.chrg_fault && !state.bat_fault && !state.boost_fault)
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		else if (state.bat_fault)
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else if (state.chrg_fault == CHRG_FAULT_TIMER_EXPIRED)
			val->intval = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
		else if (state.chrg_fault == CHRG_FAULT_THERMAL_SHUTDOWN)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else
			val->intval = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		break;

	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		val->intval = bq25890_find_val(bq->init_data.iprechg, TBL_ITERM);
		break;

	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		val->intval = bq25890_find_val(bq->init_data.iterm, TBL_ITERM);
		break;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = bq25890_field_read(bq, F_IINLIM);
		if (ret < 0)
			return ret;

		val->intval = bq25890_find_val(ret, TBL_IINLIM);
		break;

	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = bq25890_field_read(bq, F_VINDPM);
		if (ret < 0)
			return ret;

		val->intval = bq25890_find_val(ret, TBL_VBUSV);
		break;

	case POWER_SUPPLY_PROP_USB_TYPE: {
		bool pd_on;
		int pd_type;

		mutex_lock(&bq->lock);
		pd_on = bq->pd_online;
		pd_type = bq->pd_usb_type;
		mutex_unlock(&bq->lock);
		if (pd_on) {
			val->intval = pd_type;
			break;
		}
		ret = bq25890_field_read(bq, F_VBUS_STAT);
		if (ret < 0)
			return ret;
		switch (ret) {
		case 1:
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
			break;
		case 2:
			val->intval = POWER_SUPPLY_USB_TYPE_CDP;
			break;
		case 3:
		case 4:
		case 6:
			val->intval = POWER_SUPPLY_USB_TYPE_DCP;
			break;
		default:
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			break;
		}
		break;
	}

	case POWER_SUPPLY_PROP_CURRENT_NOW:	/* I_BAT now */
		/*
		 * This is ADC-sampled immediate charge current supplied
		 * from charger to battery. The property name is confusing,
		 * for clarification refer to:
		 * Documentation/ABI/testing/sysfs-class-power
		 * /sys/class/power_supply/<supply_name>/current_now
		 */
		ret = bq25890_field_read(bq, F_ICHGR); /* read measured value */
		if (ret < 0)
			return ret;

		/* converted_val = ADC_val * 50mA (table 10.3.19) */
		val->intval = ret * -50000;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:	/* I_BAT user limit */
		/*
		 * This is user-configured constant charge current supplied
		 * from charger to battery in first phase of charging, when
		 * battery voltage is below constant charge voltage.
		 *
		 * This value reflects the current hardware setting.
		 *
		 * The POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX is the
		 * maximum value of this property.
		 */
		ret = bq25890_field_read(bq, F_ICHG);
		if (ret < 0)
			return ret;
		val->intval = bq25890_find_val(ret, TBL_ICHG);

		/* When temperature is too low, charge current is decreased */
		if (bq->state.ntc_fault == NTC_FAULT_COOL) {
			ret = bq25890_field_read(bq, F_JEITA_ISET);
			if (ret < 0)
				return ret;

			if (ret)
				val->intval /= 5;
			else
				val->intval /= 2;
		}
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:	/* I_BAT max */
		/*
		 * This is maximum allowed constant charge current supplied
		 * from charger to battery in first phase of charging, when
		 * battery voltage is below constant charge voltage.
		 *
		 * This value is constant for each battery and set from DT.
		 */
		val->intval = bq25890_find_val(bq->init_data.ichg, TBL_ICHG);
		break;

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:	/* V_BAT now */
		/*
		 * This is ADC-sampled immediate charge voltage supplied
		 * from charger to battery. The property name is confusing,
		 * for clarification refer to:
		 * Documentation/ABI/testing/sysfs-class-power
		 * /sys/class/power_supply/<supply_name>/voltage_now
		 */
		ret = bq25890_field_read(bq, F_BATV); /* read measured value */
		if (ret < 0)
			return ret;

		/* converted_val = 2.304V + ADC_val * 20mV (table 10.3.15) */
		val->intval = 2304000 + ret * 20000;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:	/* V_BAT user limit */
		/*
		 * This is user-configured constant charge voltage supplied
		 * from charger to battery in second phase of charging, when
		 * battery voltage reached constant charge voltage.
		 *
		 * This value reflects the current hardware setting.
		 *
		 * The POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX is the
		 * maximum value of this property.
		 */
		ret = bq25890_field_read(bq, F_VREG);
		if (ret < 0)
			return ret;

		val->intval = bq25890_find_val(ret, TBL_VREG);
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:	/* V_BAT max */
		/*
		 * This is maximum allowed constant charge voltage supplied
		 * from charger to battery in second phase of charging, when
		 * battery voltage reached constant charge voltage.
		 *
		 * This value is constant for each battery and set from DT.
		 */
		val->intval = bq25890_find_val(bq->init_data.vreg, TBL_VREG);
		break;

	case POWER_SUPPLY_PROP_TEMP:
		ret = bq25890_field_read(bq, F_TSPCT);
		if (ret < 0)
			return ret;

		/* convert TS percentage into rough temperature */
		val->intval = bq25890_find_val(ret, TBL_TSPCT);
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

/*
 * If there are multiple chargers the maximum current the external power-supply
 * can deliver needs to be divided over the chargers. This is done according
 * to the bq->iinlim_percentage setting.
 */
static int bq25890_charger_get_scaled_iinlim_regval(struct bq25890_device *bq,
						    int iinlim_ua)
{
	iinlim_ua = iinlim_ua * bq->iinlim_percentage / 100;
	return bq25890_find_idx(iinlim_ua, TBL_IINLIM);
}

static int bq25890_set_vindpm(struct bq25890_device *bq, u32 vindpm_uv)
{
	u8 idx;
	int ret;

	/*
	 * Control VINDPM strictly via absolute REG0D (F_FORCE_VINDPM=1 +
	 * F_VINDPM); never touch REG01 because BQ25890H repurposes REG01[7:1]
	 * for DP/DM DAC and EN_12V.
	 */
	vindpm_uv = clamp_t(u32, vindpm_uv, 3900000, 15300000);
	idx = bq25890_find_idx(vindpm_uv, TBL_VBUSV);

	ret = bq25890_field_write(bq, F_FORCE_VINDPM, 1);
	if (ret < 0)
		return ret;

	return bq25890_field_write(bq, F_VINDPM, idx);
}

static bool bq25890_is_pd_usb_type(int usb_type)
{
	return usb_type == POWER_SUPPLY_USB_TYPE_PD ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_SPR_AVS ||
	       usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS;
}

static int bq25890_apply_pd_iinlim_locked(struct bq25890_device *bq)
{
	u32 cap_ua, target_ua;
	int regval;

	if (!bq->pd_online || bq->pd_current_ua == 0)
		return 0;

	cap_ua = clamp_t(u32, bq->pd_current_ua, 500000, 3000000);
	target_ua = min(cap_ua, bq->user_iinlim_ua);
	regval = bq25890_charger_get_scaled_iinlim_regval(bq, target_ua);

	bq25890_field_write(bq, F_ICO_EN, 0);
	return bq25890_field_write(bq, F_IINLIM, regval);
}

static int bq25890_power_supply_set_property(struct power_supply *psy,
					     enum power_supply_property psp,
					     const union power_supply_propval *val)
{
	struct bq25890_device *bq = power_supply_get_drvdata(psy);
	struct bq25890_state state;
	int maxval, ret;
	u8 lval;

	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		maxval = bq25890_find_val(bq->init_data.ichg, TBL_ICHG);
		if (bq->has_monitored_battery) {
			mutex_lock(&bq->lock);
			bq->user_ichg_ua = clamp_t(int, val->intval, 0, maxval);
			mutex_unlock(&bq->lock);
			mod_delayed_work(system_power_efficient_wq, &bq->jeita_work, 0);
			return 0;
		}
		lval = bq25890_find_idx(min(val->intval, maxval), TBL_ICHG);
		return bq25890_field_write(bq, F_ICHG, lval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		maxval = bq25890_find_val(bq->init_data.vreg, TBL_VREG);
		if (bq->has_monitored_battery) {
			mutex_lock(&bq->lock);
			bq->user_vreg_uv = clamp_t(int, val->intval, 3840000, maxval);
			mutex_unlock(&bq->lock);
			mod_delayed_work(system_power_efficient_wq, &bq->jeita_work, 0);
			return 0;
		}
		lval = bq25890_find_idx(min(val->intval, maxval), TBL_VREG);
		return bq25890_field_write(bq, F_VREG, lval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		mutex_lock(&bq->lock);
		bq->user_iinlim_ua = clamp_t(int, val->intval, 100000, 3250000);
		if (bq->pd_online && bq->pd_current_ua > 0) {
			ret = bq25890_apply_pd_iinlim_locked(bq);
		} else {
			lval = bq25890_find_idx(bq->user_iinlim_ua, TBL_IINLIM);
			ret = bq25890_field_write(bq, F_IINLIM, lval);
		}
		mutex_unlock(&bq->lock);
		return ret;
	case POWER_SUPPLY_PROP_ONLINE:
		ret = bq25890_field_write(bq, F_EN_HIZ, !val->intval);
		if (!ret)
			bq->force_hiz = !val->intval;
		bq25890_update_state(bq, psp, &state);
		return ret;
	default:
		return -EINVAL;
	}
}

static int bq25890_power_supply_property_is_writeable(struct power_supply *psy,
						      enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_ONLINE:
		return true;
	default:
		return false;
	}
}

static void bq25890_update_pd_supplier(struct bq25890_device *bq)
{
	union power_supply_propval online_val = {0}, type_val = {0};
	union power_supply_propval curr_val = {0}, volt_val = {0};
	int ret, vbus_stat;
	bool pd_on = false, typec_high_curr = false;
	bool curr_ok = false, volt_ok = false;
	int pd_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	u32 pd_uv = 0, pd_ua = 0, typec_ua = 0;

	if (!bq->supplier_psy)
		return;

	ret = power_supply_get_property(bq->supplier_psy,
					POWER_SUPPLY_PROP_ONLINE, &online_val);
	if (ret || online_val.intval <= 0)
		goto update_fields;

	ret = power_supply_get_property(bq->supplier_psy,
					POWER_SUPPLY_PROP_USB_TYPE, &type_val);
	if (ret)
		return;

	curr_ok = (power_supply_get_property(bq->supplier_psy,
					     POWER_SUPPLY_PROP_CURRENT_MAX,
					     &curr_val) == 0);
	volt_ok = (power_supply_get_property(bq->supplier_psy,
					     POWER_SUPPLY_PROP_VOLTAGE_NOW,
					     &volt_val) == 0);

	if (bq25890_is_pd_usb_type(type_val.intval)) {
		pd_on = true;
		pd_type = type_val.intval;
		pd_uv = (volt_ok && volt_val.intval > 0) ? volt_val.intval : 0;
		pd_ua = (curr_ok && curr_val.intval > 0) ? curr_val.intval : 0;
	} else if (type_val.intval == POWER_SUPPLY_USB_TYPE_C &&
		   curr_ok && curr_val.intval >= 1500000) {
		vbus_stat = bq25890_field_read(bq, F_VBUS_STAT);
		if (vbus_stat == 0 || vbus_stat == 5) {
			typec_high_curr = true;
			typec_ua = min_t(u32, curr_val.intval, 3000000);
		}
	}
	/* Otherwise preserve BQ25890H hardware BC1.2/Non-Standard 2.4A detection on USB-A bricks */

update_fields:
	mutex_lock(&bq->lock);
	if (!pd_on || (bq->pd_voltage_uv > 5500000 && pd_uv <= 5500000))
		bq->pd_hv_synced = false;
	bq->pd_online = pd_on;
	bq->pd_usb_type = pd_type;
	bq->pd_voltage_uv = pd_uv;
	bq->pd_current_ua = pd_ua;
	if (bq->has_monitored_battery) {
		if (pd_on && pd_uv >= 8500000 && bq->hv_allowed &&
		    !bq->suspending && bq->state.online && !bq->state.hiz)
			bq25890_set_vindpm(bq, BQ25890_VINDPM_9V_UV);
		else
			bq25890_set_vindpm(bq, BQ25890_VINDPM_5V_UV);
	}
	if (pd_on) {
		bq25890_apply_pd_iinlim_locked(bq);
	} else if (typec_high_curr) {
		u32 target_ua = min(typec_ua, bq->user_iinlim_ua);
		int regval = bq25890_charger_get_scaled_iinlim_regval(bq, target_ua);

		bq25890_field_write(bq, F_IINLIM, regval);
	}
	mutex_unlock(&bq->lock);
}

/* On the BQ25892 try to get charger-type info from our supplier */
static void bq25890_charger_external_power_changed(struct power_supply *psy)
{
	struct bq25890_device *bq = power_supply_get_drvdata(psy);
	union power_supply_propval val;
	int input_current_limit, ret;

	if (bq->chip_version == BQ25890) {
		bq25890_update_pd_supplier(bq);
		mutex_lock(&bq->lock);
		if (bq->has_monitored_battery && !bq->suspending)
			mod_delayed_work(system_power_efficient_wq, &bq->jeita_work,
					 BQ25890_EXT_POWER_DEBOUNCE);
		mutex_unlock(&bq->lock);
		power_supply_changed(psy);
		return;
	}

	if (bq->chip_version != BQ25892)
		return;

	ret = power_supply_get_property_from_supplier(psy,
						      POWER_SUPPLY_PROP_USB_TYPE,
						      &val);
	if (ret)
		return;

	switch (val.intval) {
	case POWER_SUPPLY_USB_TYPE_DCP:
		input_current_limit = bq25890_charger_get_scaled_iinlim_regval(bq, 2000000);
		if (bq->pump_express_vbus_max) {
			queue_delayed_work(system_power_efficient_wq,
					   &bq->pump_express_work,
					   PUMP_EXPRESS_START_DELAY);
		}
		break;
	case POWER_SUPPLY_USB_TYPE_CDP:
	case POWER_SUPPLY_USB_TYPE_ACA:
		input_current_limit = bq25890_charger_get_scaled_iinlim_regval(bq, 1500000);
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		input_current_limit = bq25890_charger_get_scaled_iinlim_regval(bq, 500000);
	}

	bq25890_field_write(bq, F_IINLIM, input_current_limit);
	power_supply_changed(psy);
}

static int bq25890_get_chip_state(struct bq25890_device *bq,
				  struct bq25890_state *state)
{
	int i, ret;

	struct {
		enum bq25890_fields id;
		u8 *data;
	} state_fields[] = {
		{F_CHG_STAT,	&state->chrg_status},
		{F_PG_STAT,	&state->online},
		{F_EN_HIZ,	&state->hiz},
		{F_VSYS_STAT,	&state->vsys_status},
		{F_BOOST_FAULT, &state->boost_fault},
		{F_BAT_FAULT,	&state->bat_fault},
		{F_CHG_FAULT,	&state->chrg_fault},
		{F_NTC_FAULT,	&state->ntc_fault}
	};

	for (i = 0; i < ARRAY_SIZE(state_fields); i++) {
		ret = bq25890_field_read(bq, state_fields[i].id);
		if (ret < 0)
			return ret;

		*state_fields[i].data = ret;
	}

	dev_dbg(bq->dev, "S:CHG/PG/HIZ/VSYS=%d/%d/%d/%d, F:CHG/BOOST/BAT/NTC=%d/%d/%d/%d\n",
		state->chrg_status, state->online,
		state->hiz, state->vsys_status,
		state->chrg_fault, state->boost_fault,
		state->bat_fault, state->ntc_fault);

	return 0;
}

static irqreturn_t __bq25890_handle_irq(struct bq25890_device *bq)
{
	bool adc_conv_rate, new_adc_conv_rate;
	struct bq25890_state new_state;
	int ret;

	ret = bq25890_get_chip_state(bq, &new_state);
	if (ret < 0)
		return IRQ_NONE;

	if (!memcmp(&bq->state, &new_state, sizeof(new_state)))
		return IRQ_NONE;

	/*
	 * Restore HiZ bit in case it was set by user. The chip does not retain
	 * this bit on cable replug, hence the bit must be reset manually here.
	 */
	if (new_state.online && !bq->state.online && bq->force_hiz) {
		ret = bq25890_field_write(bq, F_EN_HIZ, bq->force_hiz);
		if (ret < 0)
			goto error;
		new_state.hiz = 1;
	}

	/* Should period ADC sampling be enabled? */
	adc_conv_rate = bq->state.online && !bq->state.hiz;
	new_adc_conv_rate = new_state.online && !new_state.hiz;

	if (new_adc_conv_rate != adc_conv_rate) {
		if (bq->has_monitored_battery && !new_adc_conv_rate)
			bq25890_set_vindpm(bq, BQ25890_VINDPM_5V_UV);
		ret = bq25890_field_write(bq, F_CONV_RATE, new_adc_conv_rate);
		if (ret < 0)
			goto error;
	}

	bq->state = new_state;
	if (bq->has_monitored_battery && !bq->suspending)
		mod_delayed_work(system_power_efficient_wq, &bq->jeita_work, 0);
	power_supply_changed(bq->charger);

	return IRQ_HANDLED;
error:
	dev_err(bq->dev, "Error communicating with the chip: %pe\n",
		ERR_PTR(ret));
	return IRQ_HANDLED;
}

static irqreturn_t bq25890_irq_handler_thread(int irq, void *private)
{
	struct bq25890_device *bq = private;
	irqreturn_t ret;

	mutex_lock(&bq->lock);
	ret = __bq25890_handle_irq(bq);
	mutex_unlock(&bq->lock);

	return ret;
}

static int bq25890_chip_reset(struct bq25890_device *bq)
{
	int ret;
	int rst_check_counter = 10;

	ret = bq25890_field_write(bq, F_REG_RST, 1);
	if (ret < 0)
		return ret;

	do {
		ret = bq25890_field_read(bq, F_REG_RST);
		if (ret < 0)
			return ret;

		usleep_range(5, 10);
	} while (ret == 1 && --rst_check_counter);

	if (!rst_check_counter)
		return -ETIMEDOUT;

	return 0;
}

static int bq25890_rw_init_data(struct bq25890_device *bq)
{
	bool write = !bq->read_back_init_data;
	int ret;
	int i;

	const struct {
		enum bq25890_fields id;
		u8 *value;
	} init_data[] = {
		{F_ICHG,	 &bq->init_data.ichg},
		{F_VREG,	 &bq->init_data.vreg},
		{F_ITERM,	 &bq->init_data.iterm},
		{F_IPRECHG,	 &bq->init_data.iprechg},
		{F_SYSVMIN,	 &bq->init_data.sysvmin},
		{F_BOOSTV,	 &bq->init_data.boostv},
		{F_BOOSTI,	 &bq->init_data.boosti},
		{F_BOOSTF,	 &bq->init_data.boostf},
		{F_EN_ILIM,	 &bq->init_data.ilim_en},
		{F_TREG,	 &bq->init_data.treg},
		{F_BATCMP,	 &bq->init_data.rbatcomp},
		{F_VCLAMP,	 &bq->init_data.vclamp},
	};

	for (i = 0; i < ARRAY_SIZE(init_data); i++) {
		if (write) {
			ret = bq25890_field_write(bq, init_data[i].id,
						  *init_data[i].value);
		} else {
			ret = bq25890_field_read(bq, init_data[i].id);
			if (ret >= 0)
				*init_data[i].value = ret;
		}
		if (ret < 0) {
			dev_dbg(bq->dev, "Accessing init data failed %d\n", ret);
			return ret;
		}
	}

	return 0;
}

static int bq25890_hw_init(struct bq25890_device *bq)
{
	int ret;

	if (!bq->skip_reset) {
		ret = bq25890_chip_reset(bq);
		if (ret < 0) {
			dev_dbg(bq->dev, "Reset failed %d\n", ret);
			return ret;
		}
	} else {
		/*
		 * Ensure charging is enabled, on some boards where the fw
		 * takes care of initalizition F_CHG_CFG is set to 0 before
		 * handing control over to the OS.
		 */
		ret = bq25890_field_write(bq, F_CHG_CFG, 1);
		if (ret < 0) {
			dev_dbg(bq->dev, "Enabling charging failed %d\n", ret);
			return ret;
		}
	}

	/* disable watchdog */
	ret = bq25890_field_write(bq, F_WD, 0);
	if (ret < 0) {
		dev_dbg(bq->dev, "Disabling watchdog failed %d\n", ret);
		return ret;
	}

	/* initialize currents/voltages and other parameters */
	ret = bq25890_rw_init_data(bq);
	if (ret)
		return ret;

	/*
	 * Start with HV negotiation disabled and a conservative charge current
	 * until software JEITA confirms valid real battery/USB thermistor readings.
	 */
	if (bq->has_monitored_battery) {
		u32 init_ichg = bq25890_find_val(bq->init_data.ichg, TBL_ICHG);
		u8 safe_idx = bq25890_find_idx(min_t(u32, init_ichg, BQ25890_SAFE_INIT_ICHG_UA),
					       TBL_ICHG);

		bq25890_field_write(bq, F_ICO_EN, 0);
		bq25890_field_write(bq, F_HVDCP_EN, 0);
		bq25890_field_write(bq, F_MAXC_EN, 0);
		bq25890_field_write(bq, F_ICHG, safe_idx);
		bq25890_set_vindpm(bq, BQ25890_VINDPM_5V_UV);
	}

	ret = bq25890_get_chip_state(bq, &bq->state);
	if (ret < 0) {
		dev_dbg(bq->dev, "Get state failed %d\n", ret);
		return ret;
	}

	/* Configure ADC for continuous conversions when charging */
	ret = bq25890_field_write(bq, F_CONV_RATE, bq->state.online && !bq->state.hiz);
	if (ret < 0) {
		dev_dbg(bq->dev, "Config ADC failed %d\n", ret);
		return ret;
	}

	return 0;
}

static const enum power_supply_property bq25890_power_supply_props[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
};

static char *bq25890_charger_supplied_to[] = {
	"main-battery",
};

static const struct power_supply_desc bq25890_power_supply_desc = {
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_SPR_AVS) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS),
	.properties = bq25890_power_supply_props,
	.num_properties = ARRAY_SIZE(bq25890_power_supply_props),
	.get_property = bq25890_power_supply_get_property,
	.set_property = bq25890_power_supply_set_property,
	.property_is_writeable = bq25890_power_supply_property_is_writeable,
	.external_power_changed	= bq25890_charger_external_power_changed,
};

static ssize_t vbus_voltage_uv_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct bq25890_device *bq = power_supply_get_drvdata(to_power_supply(dev));
	bool do_adc_conv;
	int ret, vbus_gd, vbusv_raw;

	mutex_lock(&bq->lock);
	__bq25890_handle_irq(bq);
	do_adc_conv = !bq->state.online || bq->state.hiz;
	if (do_adc_conv)
		bq25890_field_write(bq, F_CONV_START, 1);
	mutex_unlock(&bq->lock);

	if (do_adc_conv)
		regmap_field_read_poll_timeout(bq->rmap_fields[F_CONV_START],
					       ret, !ret, 25000, 1000000);

	vbus_gd = bq25890_field_read(bq, F_VBUS_GD);
	if (vbus_gd < 0)
		return vbus_gd;

	vbusv_raw = bq25890_field_read(bq, F_VBUSV);
	if (vbusv_raw < 0)
		return vbusv_raw;

	if (!vbus_gd && !vbusv_raw)
		return sysfs_emit(buf, "0\n");

	return sysfs_emit(buf, "%u\n", bq25890_find_val(vbusv_raw, TBL_VBUSV));
}

static ssize_t jeita_state_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct bq25890_device *bq = power_supply_get_drvdata(to_power_supply(dev));
	const char *zone;
	bool hv, halted;
	unsigned int cstate;

	mutex_lock(&bq->lock);
	zone = bq->jeita_zone_name ? bq->jeita_zone_name : "DISABLED";
	hv = bq->hv_allowed;
	halted = bq->chg_halted;
	cstate = bq->cooling_state;
	mutex_unlock(&bq->lock);

	return sysfs_emit(buf, "zone=%s hv_allowed=%d cooling_state=%u halted=%d\n",
			  zone, hv, cstate, halted);
}

static DEVICE_ATTR_RO(vbus_voltage_uv);
static DEVICE_ATTR_RO(jeita_state);

static struct attribute *bq25890_sysfs_attrs[] = {
	&dev_attr_vbus_voltage_uv.attr,
	&dev_attr_jeita_state.attr,
	NULL
};

ATTRIBUTE_GROUPS(bq25890_sysfs);

static int bq25890_power_supply_init(struct bq25890_device *bq)
{
	struct power_supply_config psy_cfg = {
		.drv_data = bq,
		.fwnode = dev_fwnode(bq->dev),
		.attr_grp = bq25890_sysfs_groups,
	};

	/* Get ID for the device */
	mutex_lock(&bq25890_id_mutex);
	bq->id = idr_alloc(&bq25890_id, bq, 0, 0, GFP_KERNEL);
	mutex_unlock(&bq25890_id_mutex);
	if (bq->id < 0)
		return bq->id;

	snprintf(bq->name, sizeof(bq->name), "bq25890-charger-%d", bq->id);
	bq->desc = bq25890_power_supply_desc;
	bq->desc.name = bq->name;

	psy_cfg.supplied_to = bq25890_charger_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(bq25890_charger_supplied_to);

	bq->charger = devm_power_supply_register(bq->dev, &bq->desc, &psy_cfg);

	return PTR_ERR_OR_ZERO(bq->charger);
}

static int bq25890_set_otg_cfg(struct bq25890_device *bq, u8 val)
{
	int ret;

	ret = bq25890_field_write(bq, F_OTG_CFG, val);
	if (ret < 0)
		dev_err(bq->dev, "Error switching to boost/charger mode: %d\n", ret);

	return ret;
}

static void bq25890_pump_express_work(struct work_struct *data)
{
	struct bq25890_device *bq =
		container_of(data, struct bq25890_device, pump_express_work.work);
	union power_supply_propval value;
	int voltage, i, ret;

	dev_dbg(bq->dev, "Start to request input voltage increasing\n");

	/* If there is a second charger put in Hi-Z mode */
	if (bq->secondary_chrg) {
		value.intval = 0;
		power_supply_set_property(bq->secondary_chrg, POWER_SUPPLY_PROP_ONLINE, &value);
	}

	/* Enable current pulse voltage control protocol */
	ret = bq25890_field_write(bq, F_PUMPX_EN, 1);
	if (ret < 0)
		goto error_print;

	for (i = 0; i < PUMP_EXPRESS_MAX_TRIES; i++) {
		voltage = bq25890_get_vbus_voltage(bq);
		if (voltage < 0)
			goto error_print;
		dev_dbg(bq->dev, "input voltage = %d uV\n", voltage);

		if ((voltage + PUMP_EXPRESS_VBUS_MARGIN_uV) >
					bq->pump_express_vbus_max)
			break;

		ret = bq25890_field_write(bq, F_PUMPX_UP, 1);
		if (ret < 0)
			goto error_print;

		/* Note a single PUMPX up pulse-sequence takes 2.1s */
		ret = regmap_field_read_poll_timeout(bq->rmap_fields[F_PUMPX_UP],
						     ret, !ret, 100000, 3000000);
		if (ret < 0)
			goto error_print;

		/* Make sure ADC has sampled Vbus before checking again */
		msleep(1000);
	}

	bq25890_field_write(bq, F_PUMPX_EN, 0);

	if (bq->secondary_chrg) {
		value.intval = 1;
		power_supply_set_property(bq->secondary_chrg, POWER_SUPPLY_PROP_ONLINE, &value);
	}

	dev_info(bq->dev, "Hi-voltage charging requested, input voltage is %d mV\n",
		 voltage);

	power_supply_changed(bq->charger);

	return;
error_print:
	bq25890_field_write(bq, F_PUMPX_EN, 0);
	dev_err(bq->dev, "Failed to request hi-voltage charging\n");
}

static void bq25890_usb_work(struct work_struct *data)
{
	int ret;
	struct bq25890_device *bq =
			container_of(data, struct bq25890_device, usb_work);

	switch (bq->usb_event) {
	case USB_EVENT_ID:
		/* Enable boost mode */
		bq25890_set_otg_cfg(bq, 1);
		break;

	case USB_EVENT_NONE:
		/* Disable boost mode */
		ret = bq25890_set_otg_cfg(bq, 0);
		if (ret == 0)
			power_supply_changed(bq->charger);
		break;
	}
}

static int bq25890_usb_notifier(struct notifier_block *nb, unsigned long val,
				void *priv)
{
	struct bq25890_device *bq =
			container_of(nb, struct bq25890_device, usb_nb);

	bq->usb_event = val;
	queue_work(system_power_efficient_wq, &bq->usb_work);

	return NOTIFY_OK;
}

#ifdef CONFIG_REGULATOR
static int bq25890_vbus_enable(struct regulator_dev *rdev)
{
	struct bq25890_device *bq = rdev_get_drvdata(rdev);
	union power_supply_propval val = {
		.intval = 0,
	};

	/*
	 * When enabling 5V boost / Vbus output, we need to put the secondary
	 * charger in Hi-Z mode to avoid it trying to charge the secondary
	 * battery from the 5V boost output.
	 */
	if (bq->secondary_chrg)
		power_supply_set_property(bq->secondary_chrg, POWER_SUPPLY_PROP_ONLINE, &val);

	return bq25890_set_otg_cfg(bq, 1);
}

static int bq25890_vbus_disable(struct regulator_dev *rdev)
{
	struct bq25890_device *bq = rdev_get_drvdata(rdev);
	union power_supply_propval val = {
		.intval = 1,
	};
	int ret;

	ret = bq25890_set_otg_cfg(bq, 0);
	if (ret)
		return ret;

	if (bq->secondary_chrg)
		power_supply_set_property(bq->secondary_chrg, POWER_SUPPLY_PROP_ONLINE, &val);

	return 0;
}

static int bq25890_vbus_is_enabled(struct regulator_dev *rdev)
{
	struct bq25890_device *bq = rdev_get_drvdata(rdev);

	return bq25890_field_read(bq, F_OTG_CFG);
}

static int bq25890_vbus_get_voltage(struct regulator_dev *rdev)
{
	struct bq25890_device *bq = rdev_get_drvdata(rdev);

	return bq25890_get_vbus_voltage(bq);
}

static int bq25890_vsys_get_voltage(struct regulator_dev *rdev)
{
	struct bq25890_device *bq = rdev_get_drvdata(rdev);
	int ret;

	/* Should be some output voltage ? */
	ret = bq25890_field_read(bq, F_SYSV); /* read measured value */
	if (ret < 0)
		return ret;

	/* converted_val = 2.304V + ADC_val * 20mV (table 10.3.15) */
	return 2304000 + ret * 20000;
}

static const struct regulator_ops bq25890_vbus_ops = {
	.enable = bq25890_vbus_enable,
	.disable = bq25890_vbus_disable,
	.is_enabled = bq25890_vbus_is_enabled,
	.get_voltage = bq25890_vbus_get_voltage,
};

static const struct regulator_desc bq25890_vbus_desc = {
	.name = "usb_otg_vbus",
	.of_match = "usb-otg-vbus",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &bq25890_vbus_ops,
};

static const struct regulator_ops bq25890_vsys_ops = {
	.get_voltage = bq25890_vsys_get_voltage,
};

static const struct regulator_desc bq25890_vsys_desc = {
	.name = "vsys",
	.of_match = "vsys",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &bq25890_vsys_ops,
};

static int bq25890_register_regulator(struct bq25890_device *bq)
{
	struct bq25890_platform_data *pdata = dev_get_platdata(bq->dev);
	struct regulator_config cfg = {
		.dev = bq->dev,
		.driver_data = bq,
	};
	struct regulator_dev *reg;

	if (pdata)
		cfg.init_data = pdata->regulator_init_data;

	reg = devm_regulator_register(bq->dev, &bq25890_vbus_desc, &cfg);
	if (IS_ERR(reg)) {
		return dev_err_probe(bq->dev, PTR_ERR(reg),
				     "registering vbus regulator");
	}

	/* pdata->regulator_init_data is for vbus only */
	cfg.init_data = NULL;
	reg = devm_regulator_register(bq->dev, &bq25890_vsys_desc, &cfg);
	if (IS_ERR(reg)) {
		return dev_err_probe(bq->dev, PTR_ERR(reg),
				     "registering vsys regulator");
	}

	return 0;
}
#else
static inline int
bq25890_register_regulator(struct bq25890_device *bq)
{
	return 0;
}
#endif

static int bq25890_get_chip_version(struct bq25890_device *bq)
{
	int id, rev;

	id = bq25890_field_read(bq, F_PN);
	if (id < 0) {
		dev_err(bq->dev, "Cannot read chip ID: %d\n", id);
		return id;
	}

	rev = bq25890_field_read(bq, F_DEV_REV);
	if (rev < 0) {
		dev_err(bq->dev, "Cannot read chip revision: %d\n", rev);
		return rev;
	}

	switch (id) {
	case BQ25890_ID:
		bq->chip_version = BQ25890;
		break;

	/* BQ25892 and BQ25896 share same ID 0 */
	case BQ25896_ID:
		switch (rev) {
		case 2:
			bq->chip_version = BQ25896;
			break;
		case 1:
			bq->chip_version = BQ25892;
			break;
		default:
			dev_err(bq->dev,
				"Unknown device revision %d, assume BQ25892\n",
				rev);
			bq->chip_version = BQ25892;
		}
		break;

	case BQ25895_ID:
		bq->chip_version = BQ25895;
		break;

	default:
		dev_err(bq->dev, "Unknown chip ID %d\n", id);
		return -ENODEV;
	}

	return 0;
}

static int bq25890_irq_probe(struct bq25890_device *bq)
{
	struct gpio_desc *irq;

	irq = devm_gpiod_get(bq->dev, BQ25890_IRQ_PIN, GPIOD_IN);
	if (IS_ERR(irq))
		return dev_err_probe(bq->dev, PTR_ERR(irq),
				     "Could not probe irq pin.\n");

	return gpiod_to_irq(irq);
}

static int bq25890_fw_read_u32_props(struct bq25890_device *bq)
{
	int ret;
	u32 property;
	int i;
	struct bq25890_init_data *init = &bq->init_data;
	struct {
		char *name;
		bool optional;
		enum bq25890_table_ids tbl_id;
		u8 *conv_data; /* holds converted value from given property */
	} props[] = {
		/* required properties */
		{"ti,charge-current", false, TBL_ICHG, &init->ichg},
		{"ti,battery-regulation-voltage", false, TBL_VREG, &init->vreg},
		{"ti,termination-current", false, TBL_ITERM, &init->iterm},
		{"ti,precharge-current", false, TBL_ITERM, &init->iprechg},
		{"ti,minimum-sys-voltage", false, TBL_SYSVMIN, &init->sysvmin},
		{"ti,boost-voltage", false, TBL_BOOSTV, &init->boostv},
		{"ti,boost-max-current", false, TBL_BOOSTI, &init->boosti},

		/* optional properties */
		{"ti,thermal-regulation-threshold", true, TBL_TREG, &init->treg},
		{"ti,ibatcomp-micro-ohms", true, TBL_RBATCOMP, &init->rbatcomp},
		{"ti,ibatcomp-clamp-microvolt", true, TBL_VBATCOMP, &init->vclamp},
	};

	/* initialize data for optional properties */
	init->treg = 3; /* 120 degrees Celsius */
	init->rbatcomp = init->vclamp = 0; /* IBAT compensation disabled */

	for (i = 0; i < ARRAY_SIZE(props); i++) {
		ret = device_property_read_u32(bq->dev, props[i].name,
					       &property);
		if (ret < 0) {
			if (props[i].optional)
				continue;

			dev_err(bq->dev, "Unable to read property %d %s\n", ret,
				props[i].name);

			return ret;
		}

		*props[i].conv_data = bq25890_find_idx(property,
						       props[i].tbl_id);
	}

	return 0;
}

static void bq25890_release_secondary_chrg(void *data)
{
	struct bq25890_device *bq = data;

	power_supply_put(bq->secondary_chrg);
	bq->secondary_chrg = NULL;
}

static int bq25890_fw_probe(struct bq25890_device *bq)
{
	int ret;
	struct bq25890_init_data *init = &bq->init_data;
	const char *str;
	u32 val;

	ret = device_property_read_string(bq->dev, "linux,secondary-charger-name", &str);
	if (ret == 0) {
		bq->secondary_chrg = power_supply_get_by_name(str);
		if (!bq->secondary_chrg)
			return -EPROBE_DEFER;

		ret = devm_add_action_or_reset(bq->dev, bq25890_release_secondary_chrg, bq);
		if (ret)
			return ret;
	}

	/* Optional, left at 0 if property is not present */
	device_property_read_u32(bq->dev, "linux,pump-express-vbus-max",
				 &bq->pump_express_vbus_max);

	ret = device_property_read_u32(bq->dev, "linux,iinlim-percentage", &val);
	if (ret == 0) {
		if (val > 100) {
			dev_err(bq->dev, "Error linux,iinlim-percentage %u > 100\n", val);
			return -EINVAL;
		}
		bq->iinlim_percentage = val;
	} else {
		bq->iinlim_percentage = 100;
	}

	bq->skip_reset = device_property_read_bool(bq->dev, "linux,skip-reset");
	bq->read_back_init_data = device_property_read_bool(bq->dev,
						"linux,read-back-settings");
	if (bq->read_back_init_data)
		return 0;

	ret = bq25890_fw_read_u32_props(bq);
	if (ret < 0)
		return ret;

	init->ilim_en = device_property_read_bool(bq->dev, "ti,use-ilim-pin");
	init->boostf = device_property_read_bool(bq->dev, "ti,boost-low-freq");

	return 0;
}

static void bq25890_non_devm_cleanup(void *data)
{
	struct bq25890_device *bq = data;

	cancel_delayed_work_sync(&bq->pump_express_work);

	if (bq->id >= 0) {
		mutex_lock(&bq25890_id_mutex);
		idr_remove(&bq25890_id, bq->id);
		mutex_unlock(&bq25890_id_mutex);
	}
}

static int bq25890_read_tz_temp(struct thermal_zone_device **tz_slot,
				const char *name, int *temp_mc)
{
	struct thermal_zone_device *tz = *tz_slot;

	if (!tz) {
		tz = thermal_zone_get_zone_by_name(name);
		if (IS_ERR(tz))
			return PTR_ERR(tz);
		*tz_slot = tz;
	}

	return thermal_zone_get_temp(tz, temp_mc);
}

static void bq25890_jeita_work(struct work_struct *work)
{
	struct bq25890_device *bq =
		container_of(work, struct bq25890_device, jeita_work.work);
	struct bq25890_state chip_state;
	int bat_temp = 0, usb_l_temp = 0, usb_r_temp = 0;
	bool bat_ok, usb_l_ok, usb_r_ok;
	int batv_raw, vbat_uv = 0;
	u32 jeita_ichg_ua, jeita_vreg_uv, target_ichg_ua, target_vreg_uv;
	bool hv_ok = false, halt = false, new_hv = false;
	bool online, prev_hv, prev_halt, state_changed = false;
	bool pd_online, need_pd_update = false, suspending;
	bool pd_need_stepdown, pd_need_hv_sync;
	unsigned long pd_retry_delay;
	unsigned int cstate;
	u32 pd_voltage_uv, target_vindpm_uv;
	const char *zone, *prev_zone;
	u8 ichg_idx, vreg_idx;
	union power_supply_propval pval;

	if (!bq->has_monitored_battery)
		return;

	bq25890_update_pd_supplier(bq);

	bat_ok = (bq25890_read_tz_temp(&bq->bat_tz, "battery-thermal", &bat_temp) == 0);
	usb_l_ok = (bq25890_read_tz_temp(&bq->usb_l_tz, "usb-l-thermal", &usb_l_temp) == 0);
	usb_r_ok = (bq25890_read_tz_temp(&bq->usb_r_tz, "usb-r-thermal", &usb_r_temp) == 0);

	mutex_lock(&bq->lock);
	if (bq25890_get_chip_state(bq, &chip_state) == 0 &&
	    memcmp(&bq->state, &chip_state, sizeof(chip_state)) != 0) {
		bool old_conv = bq->state.online && !bq->state.hiz;
		bool new_conv = chip_state.online && !chip_state.hiz;

		if (new_conv != old_conv)
			bq25890_field_write(bq, F_CONV_RATE, new_conv);
		bq->state = chip_state;
		state_changed = true;
	}

	online = bq->state.online && !bq->state.hiz;
	if (online)
		bq25890_field_write(bq, F_CONV_RATE, 1);

	/*
	 * Read F_BATV only after F_CONV_RATE=1 is active. Raw 0 (2304 mV)
	 * indicates an unconverted ADC register after unplug/suspend and must
	 * remain invalid (vbat_uv = 0) so it cannot bypass the 4.15 V HV gate.
	 */
	batv_raw = bq25890_field_read(bq, F_BATV);
	if (batv_raw > 0)
		vbat_uv = 2304000 + batv_raw * 20000;

	prev_hv = bq->hv_allowed;
	prev_halt = bq->chg_halted;
	prev_zone = bq->jeita_zone_name;

	/* USB connector thermistor overheat hysteresis (require both NTCs valid to clear) */
	if ((usb_l_ok && usb_l_temp >= BQ25890_USB_OVERHEAT_TRIP_MC) ||
	    (usb_r_ok && usb_r_temp >= BQ25890_USB_OVERHEAT_TRIP_MC))
		bq->usb_overheat = true;
	else if (bq->usb_overheat && usb_l_ok && usb_r_ok &&
		 usb_l_temp <= BQ25890_USB_OVERHEAT_CLEAR_MC &&
		 usb_r_temp <= BQ25890_USB_OVERHEAT_CLEAR_MC)
		bq->usb_overheat = false;

	/* Battery cold-halt, hot-halt, warm-zone, and warm-throttle hysteresis */
	if (bat_ok) {
		if (bat_temp <= BQ25890_COLD_HALT_TRIP_MC)
			bq->cold_halted = true;
		else if (bq->cold_halted && bat_temp >= BQ25890_COLD_HALT_CLEAR_MC)
			bq->cold_halted = false;

		if (bat_temp >= BQ25890_HOT_HALT_TRIP_MC)
			bq->hot_halted = true;
		else if (bq->hot_halted && bat_temp <= BQ25890_HOT_HALT_CLEAR_MC)
			bq->hot_halted = false;

		if (bat_temp >= BQ25890_JEITA_WARM_TRIP_MC)
			bq->warm_jeita = true;
		else if (bq->warm_jeita && bat_temp <= BQ25890_JEITA_WARM_CLEAR_MC)
			bq->warm_jeita = false;

		if (bat_temp >= BQ25890_WARM_THROTTLE_TRIP_MC)
			bq->warm_throttled = true;
		else if (bq->warm_throttled && bat_temp <= BQ25890_WARM_THROTTLE_CLEAR_MC)
			bq->warm_throttled = false;
	}

	jeita_ichg_ua = bq->user_ichg_ua;
	jeita_vreg_uv = bq->user_vreg_uv;

	if (!bat_ok) {
		jeita_ichg_ua = BQ25890_TEMP_UNKNOWN_ICHG_UA;
		jeita_vreg_uv = 4432000;
		hv_ok = false;
		halt = bq->usb_overheat || bq->hot_halted || bq->cold_halted;
		if (bq->usb_overheat)
			zone = "USB_OVERHEAT";
		else if (bq->hot_halted)
			zone = "HOT_HALT";
		else if (bq->cold_halted)
			zone = "COLD_HALT";
		else
			zone = "TEMP_UNKNOWN_SAFE";
	} else if (bq->usb_overheat) {
		jeita_ichg_ua = 0;
		jeita_vreg_uv = 4432000;
		hv_ok = false;
		halt = true;
		zone = "USB_OVERHEAT";
	} else if (bq->cold_halted) {
		jeita_ichg_ua = 0;
		jeita_vreg_uv = 4432000;
		hv_ok = false;
		halt = true;
		zone = "COLD_HALT";
	} else if (bq->hot_halted) {
		jeita_ichg_ua = 0;
		jeita_vreg_uv = 4128000;
		hv_ok = false;
		halt = true;
		zone = "HOT_HALT";
	} else if (bq->warm_jeita) {
		jeita_ichg_ua = 1600000;
		jeita_vreg_uv = 4128000;
		hv_ok = false;
		zone = "JEITA_WARM";
	} else if (bat_temp < 5000) {
		jeita_ichg_ua = 640000;
		jeita_vreg_uv = 4432000;
		hv_ok = false;
		zone = "LITTLE_COLD";
	} else if (bat_temp < 12000) {
		jeita_ichg_ua = 1344000;
		jeita_vreg_uv = 4432000;
		hv_ok = false;
		zone = "COOL";
	} else if (bq->warm_throttled) {
		jeita_ichg_ua = 2048000;
		jeita_vreg_uv = 4432000;
		hv_ok = false;
		zone = "WARM_THROTTLE";
	} else {
		jeita_ichg_ua = 3008000;
		jeita_vreg_uv = 4432000;
		hv_ok = true;
		zone = "NORMAL_FAST";
	}

	if (!usb_l_ok || !usb_r_ok)
		jeita_ichg_ua = min_t(u32, jeita_ichg_ua, BQ25890_SAFE_INIT_ICHG_UA);

	cstate = bq->cooling_state;
	suspending = bq->suspending;
	target_ichg_ua = min3(bq->user_ichg_ua, jeita_ichg_ua,
			      bq25890_cooling_ichg_tbl[cstate]);
	if (suspending)
		target_ichg_ua = min_t(u32, target_ichg_ua, BQ25890_SUSPEND_SAFE_ICHG_UA);
	target_vreg_uv = min(bq->user_vreg_uv, jeita_vreg_uv);

	if (!online)
		bq->hv_cooldown_active = false;
	else if (bq->hv_cooldown_active && time_after_eq(jiffies, bq->hv_cooldown_until))
		bq->hv_cooldown_active = false;

	if (online && !suspending && hv_ok && !halt && cstate == 0 &&
	    bat_ok && usb_l_ok && usb_r_ok && vbat_uv > 0) {
		if (prev_hv)
			new_hv = (vbat_uv < BQ25890_HV_DROP_VBAT_UV);
		else
			new_hv = (!bq->hv_cooldown_active &&
				  vbat_uv <= BQ25890_HV_ALLOW_VBAT_UV &&
				  bat_temp < BQ25890_HV_ALLOW_TEMP_MC);
	} else {
		new_hv = false;
	}

	if (online && prev_hv && !new_hv) {
		bq->hv_cooldown_active = true;
		bq->hv_cooldown_until = jiffies + BQ25890_HV_REENTRY_COOLDOWN;
	}

	if (!online || !new_hv)
		bq->pd_hv_synced = false;

	ichg_idx = bq25890_find_idx(target_ichg_ua, TBL_ICHG);
	vreg_idx = bq25890_find_idx(target_vreg_uv, TBL_VREG);

	/*
	 * Program explicit REG0D VINDPM BEFORE any 9V->5V PD request so 8.2 V
	 * VINDPM can never stay latched when VBUS steps down to 5 V. Only
	 * raise to 8.2 V once PD confirms 9 V while HV remains allowed.
	 */
	if (online && !suspending && new_hv &&
	    bq->pd_online && bq->pd_voltage_uv >= 8500000)
		target_vindpm_uv = BQ25890_VINDPM_9V_UV;
	else
		target_vindpm_uv = BQ25890_VINDPM_5V_UV;

	bq25890_set_vindpm(bq, target_vindpm_uv);
	bq25890_field_write(bq, F_CHG_CFG, halt ? 0 : 1);
	bq25890_field_write(bq, F_ICHG, ichg_idx);
	bq25890_field_write(bq, F_VREG, vreg_idx);
	bq25890_field_write(bq, F_ICO_EN, 0);
	bq25890_field_write(bq, F_HVDCP_EN, 0);
	bq25890_field_write(bq, F_MAXC_EN, 0);
	if (bq->pd_online && bq->pd_current_ua > 0)
		bq25890_apply_pd_iinlim_locked(bq);

	bq->hv_allowed = new_hv;
	bq->chg_halted = halt;
	bq->jeita_zone_name = zone;
	pd_online = bq->pd_online;
	pd_voltage_uv = bq->pd_voltage_uv;

	if (!bq->jeita_initialized || prev_hv != new_hv || prev_halt != halt ||
	    !prev_zone || strcmp(prev_zone, zone) != 0) {
		bq->jeita_initialized = true;
		state_changed = true;
	}

	pd_need_stepdown = pd_online && !new_hv && pd_voltage_uv > 5500000;
	pd_need_hv_sync = pd_online && new_hv && pd_voltage_uv <= 5500000;
	pd_retry_delay = BQ25890_PD_RETRY_INTERVAL;
	if (pd_need_hv_sync && !pd_need_stepdown && !bq->pd_retry_needed &&
	    bq->pd_hv_synced)
		pd_retry_delay = BQ25890_HV_REENTRY_COOLDOWN;

	if (prev_hv != new_hv ||
	    ((bq->pd_retry_needed || pd_need_stepdown || pd_need_hv_sync) &&
	     (!bq->pd_req_sent ||
	      time_after_eq(jiffies, bq->last_pd_req_jiffies + pd_retry_delay))))
		need_pd_update = true;
	mutex_unlock(&bq->lock);

	if (state_changed) {
		dev_info(bq->dev,
			 "JEITA zone=%s Tbat=%d mC Vbat=%d mV ichg=%u mA vreg=%u mV hv=%d cstate=%u halt=%d\n",
			 zone, bat_temp, vbat_uv / 1000,
			 bq25890_find_val(ichg_idx, TBL_ICHG) / 1000,
			 bq25890_find_val(vreg_idx, TBL_VREG) / 1000,
			 new_hv, cstate, halt);
	}

	if (need_pd_update && bq->supplier_psy) {
		int pd_ret;

		pval.intval = new_hv ? 9000000 : 5000000;
		pd_ret = power_supply_set_property(bq->supplier_psy,
						   POWER_SUPPLY_PROP_VOLTAGE_MAX, &pval);
		mutex_lock(&bq->lock);
		bq->last_pd_req_jiffies = jiffies;
		bq->pd_req_sent = true;
		bq->pd_retry_needed = (pd_ret == -EAGAIN);
		if (!new_hv)
			bq->pd_hv_synced = false;
		else if (pd_ret == 0 && bq->pd_online)
			bq->pd_hv_synced = true;
		mutex_unlock(&bq->lock);
	}

	if (state_changed)
		power_supply_changed(bq->charger);

	if (online && !suspending)
		mod_delayed_work(system_power_efficient_wq, &bq->jeita_work,
				 vbat_uv == 0 ? BQ25890_ADC_RETRY_INTERVAL :
						BQ25890_JEITA_POLL_INTERVAL);
}

static int bq25890_stepdown_for_sleep(struct bq25890_device *bq,
				      const char *reason, bool abort_on_hv)
{
	struct bq25890_state chip_state;
	union power_supply_propval pval = { .intval = 5000000 };
	u32 safe_ichg_ua;
	int pd_ret = 0, vbus_uv = 0, elapsed;
	bool online, chip_ok;

	mutex_lock(&bq->lock);
	bq->suspending = true;
	mutex_unlock(&bq->lock);

	cancel_delayed_work_sync(&bq->jeita_work);

	bq25890_update_pd_supplier(bq);
	chip_ok = (bq25890_get_chip_state(bq, &chip_state) == 0);

	mutex_lock(&bq->lock);
	if (chip_ok)
		bq->state = chip_state;
	if (bq->hv_allowed && bq->state.online && !bq->state.hiz) {
		bq->hv_cooldown_active = true;
		bq->hv_cooldown_until = jiffies + BQ25890_HV_REENTRY_COOLDOWN;
	}
	bq->hv_allowed = false;
	bq->pd_retry_needed = false;
	bq->pd_hv_synced = false;
	safe_ichg_ua = min3(bq->user_ichg_ua, (u32)BQ25890_SUSPEND_SAFE_ICHG_UA,
			    bq25890_cooling_ichg_tbl[bq->cooling_state]);
	bq25890_set_vindpm(bq, BQ25890_VINDPM_5V_UV);
	bq25890_field_write(bq, F_ICHG, bq25890_find_idx(safe_ichg_ua, TBL_ICHG));
	bq25890_field_write(bq, F_ICO_EN, 0);
	bq25890_field_write(bq, F_HVDCP_EN, 0);
	bq25890_field_write(bq, F_MAXC_EN, 0);
	online = bq->state.online && !bq->state.hiz;
	mutex_unlock(&bq->lock);

	if (bq->supplier_psy) {
		pd_ret = power_supply_set_property(bq->supplier_psy,
						   POWER_SUPPLY_PROP_VOLTAGE_MAX, &pval);
		mutex_lock(&bq->lock);
		bq->last_pd_req_jiffies = jiffies;
		bq->pd_req_sent = true;
		bq->pd_retry_needed = (pd_ret == -EAGAIN);
		mutex_unlock(&bq->lock);
	}

	if (online) {
		for (elapsed = 0; elapsed <= BQ25890_SUSPEND_STEPDOWN_MS; elapsed += 50) {
			if (pd_ret == -EAGAIN && bq->supplier_psy) {
				pd_ret = power_supply_set_property(bq->supplier_psy,
								   POWER_SUPPLY_PROP_VOLTAGE_MAX,
								   &pval);
				mutex_lock(&bq->lock);
				bq->last_pd_req_jiffies = jiffies;
				bq->pd_req_sent = true;
				bq->pd_retry_needed = (pd_ret == -EAGAIN);
				mutex_unlock(&bq->lock);
			}

			bq25890_update_pd_supplier(bq);
			if (bq25890_get_chip_state(bq, &chip_state) == 0 &&
			    (!chip_state.online || chip_state.hiz)) {
				mutex_lock(&bq->lock);
				bq->state = chip_state;
				mutex_unlock(&bq->lock);
				online = false;
				break;
			}

			vbus_uv = bq25890_get_vbus_voltage(bq);
			if (vbus_uv > 0 && vbus_uv <= 5500000)
				break;

			if (elapsed < BQ25890_SUSPEND_STEPDOWN_MS)
				msleep(50);
		}
	}

	if (online && vbus_uv > 5500000) {
		dev_warn(bq->dev, "%s: VBUS still %d mV after 5V step-down\n",
			 reason, vbus_uv / 1000);
		if (abort_on_hv)
			return -EBUSY;
	}

	return 0;
}

static int bq25890_pm_notifier(struct notifier_block *nb,
			       unsigned long event, void *unused)
{
	struct bq25890_device *bq = container_of(nb, struct bq25890_device, pm_nb);
	int ret;

	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		ret = bq25890_stepdown_for_sleep(bq, "suspend", true);
		if (ret < 0) {
			/* Aborting notifier does not receive PM_POST_SUSPEND */
			mutex_lock(&bq->lock);
			bq->suspending = false;
			mutex_unlock(&bq->lock);
			mod_delayed_work(system_power_efficient_wq, &bq->jeita_work, 0);
			return notifier_from_errno(ret);
		}
		return NOTIFY_OK;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		mutex_lock(&bq->lock);
		bq->suspending = false;
		mutex_unlock(&bq->lock);
		mod_delayed_work(system_power_efficient_wq, &bq->jeita_work, 0);
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

static int bq25890_reboot_notifier(struct notifier_block *nb,
				   unsigned long action, void *unused)
{
	struct bq25890_device *bq = container_of(nb, struct bq25890_device, reboot_nb);

	switch (action) {
	case SYS_DOWN:
	case SYS_HALT:
	case SYS_POWER_OFF:
		bq25890_stepdown_for_sleep(bq, "reboot", false);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

static void bq25890_disable_jeita_work(void *data)
{
	struct bq25890_device *bq = data;

	disable_delayed_work_sync(&bq->jeita_work);
}

static void bq25890_unregister_pm_nb(void *data)
{
	struct bq25890_device *bq = data;

	if (bq->pm_nb_registered) {
		unregister_pm_notifier(&bq->pm_nb);
		bq->pm_nb_registered = false;
	}
}

static int bq25890_cooling_get_max_state(struct thermal_cooling_device *cdev,
					 unsigned long *state)
{
	*state = BQ25890_MAX_COOLING_STATE;
	return 0;
}

static int bq25890_cooling_get_cur_state(struct thermal_cooling_device *cdev,
					 unsigned long *state)
{
	struct bq25890_device *bq = cdev->devdata;

	mutex_lock(&bq->lock);
	*state = bq->cooling_state;
	mutex_unlock(&bq->lock);
	return 0;
}

static int bq25890_cooling_set_cur_state(struct thermal_cooling_device *cdev,
					 unsigned long state)
{
	struct bq25890_device *bq = cdev->devdata;

	if (state > BQ25890_MAX_COOLING_STATE)
		return -EINVAL;

	mutex_lock(&bq->lock);
	if (bq->cooling_state != state) {
		bool kick = bq->has_monitored_battery && !bq->suspending;

		bq->cooling_state = state;
		mutex_unlock(&bq->lock);
		if (kick)
			mod_delayed_work(system_power_efficient_wq, &bq->jeita_work, 0);
		return 0;
	}
	mutex_unlock(&bq->lock);
	return 0;
}

static const struct thermal_cooling_device_ops bq25890_cooling_ops = {
	.get_max_state = bq25890_cooling_get_max_state,
	.get_cur_state = bq25890_cooling_get_cur_state,
	.set_cur_state = bq25890_cooling_set_cur_state,
};

static int bq25890_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bq25890_device *bq;
	int ret;

	bq = devm_kzalloc_obj(dev, *bq);
	if (!bq)
		return -ENOMEM;

	bq->client = client;
	bq->dev = dev;
	bq->id = -1;
	bq->has_monitored_battery = device_property_present(dev, "monitored-battery");
	bq->jeita_zone_name = bq->has_monitored_battery ? "INIT" : "DISABLED";
	bq->pd_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;

	mutex_init(&bq->lock);
	INIT_DELAYED_WORK(&bq->pump_express_work, bq25890_pump_express_work);
	INIT_DELAYED_WORK(&bq->jeita_work, bq25890_jeita_work);
	bq->user_iinlim_ua = 3250000;

	if (device_property_present(dev, "power-supplies")) {
		bq->supplier_psy = devm_power_supply_get_by_reference(dev, "power-supplies");
		if (IS_ERR(bq->supplier_psy))
			return dev_err_probe(dev, PTR_ERR(bq->supplier_psy),
					     "getting supplier power supply\n");
		if (!bq->supplier_psy)
			return -EPROBE_DEFER;
	}

	bq->rmap = devm_regmap_init_i2c(client, &bq25890_regmap_config);
	if (IS_ERR(bq->rmap))
		return dev_err_probe(dev, PTR_ERR(bq->rmap),
				     "failed to allocate register map\n");

	ret = devm_regmap_field_bulk_alloc(dev, bq->rmap, bq->rmap_fields,
					   bq25890_reg_fields, F_MAX_FIELDS);
	if (ret)
		return ret;

	i2c_set_clientdata(client, bq);

	ret = bq25890_get_chip_version(bq);
	if (ret) {
		dev_err(dev, "Cannot read chip ID or unknown chip: %d\n", ret);
		return ret;
	}

	ret = bq25890_fw_probe(bq);
	if (ret < 0)
		return dev_err_probe(dev, ret, "reading device properties\n");

	bq->user_ichg_ua = bq25890_find_val(bq->init_data.ichg, TBL_ICHG);
	bq->user_vreg_uv = bq25890_find_val(bq->init_data.vreg, TBL_VREG);

	ret = bq25890_hw_init(bq);
	if (ret < 0) {
		dev_err(dev, "Cannot initialize the chip: %d\n", ret);
		return ret;
	}

	if (client->irq <= 0)
		client->irq = bq25890_irq_probe(bq);

	if (client->irq < 0) {
		dev_err(dev, "No irq resource found.\n");
		return client->irq;
	}

	/* OTG reporting */
	bq->usb_phy = devm_usb_get_phy(dev, USB_PHY_TYPE_USB2);

	/*
	 * This must be before bq25890_power_supply_init(), so that it runs
	 * after devm unregisters the power_supply.
	 */
	ret = devm_add_action_or_reset(dev, bq25890_non_devm_cleanup, bq);
	if (ret)
		return ret;

	ret = bq25890_register_regulator(bq);
	if (ret)
		return ret;

	ret = bq25890_power_supply_init(bq);
	if (ret < 0)
		return dev_err_probe(dev, ret, "registering power supply\n");

	if (IS_ENABLED(CONFIG_THERMAL) && bq->has_monitored_battery) {
		bq->cdev = devm_thermal_of_cooling_device_register(dev, 0,
								   "bq25890-charger",
								   bq,
								   &bq25890_cooling_ops);
		if (IS_ERR(bq->cdev)) {
			dev_warn(dev, "failed to register thermal cooling device: %pe\n",
				 bq->cdev);
			bq->cdev = NULL;
		}
	}

	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					bq25890_irq_handler_thread,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					BQ25890_IRQ_PIN, bq);
	if (ret)
		return ret;

	/*
	 * Register after power_supply and IRQ setup so devm LIFO disables
	 * jeita_work before tearing down bq->charger.
	 */
	ret = devm_add_action_or_reset(dev, bq25890_disable_jeita_work, bq);
	if (ret)
		return ret;

	if (bq->has_monitored_battery) {
		bq->pm_nb.notifier_call = bq25890_pm_notifier;
		ret = register_pm_notifier(&bq->pm_nb);
		if (ret)
			return ret;
		bq->pm_nb_registered = true;
		ret = devm_add_action_or_reset(dev, bq25890_unregister_pm_nb, bq);
		if (ret)
			return ret;

		bq->reboot_nb.notifier_call = bq25890_reboot_notifier;
		ret = devm_register_reboot_notifier(dev, &bq->reboot_nb);
		if (ret)
			return ret;
	}

	if (!IS_ERR_OR_NULL(bq->usb_phy)) {
		INIT_WORK(&bq->usb_work, bq25890_usb_work);
		bq->usb_nb.notifier_call = bq25890_usb_notifier;
		usb_register_notifier(bq->usb_phy, &bq->usb_nb);
	}

	if (bq->has_monitored_battery && bq->state.online && !bq->state.hiz) {
		bq25890_update_pd_supplier(bq);
		mod_delayed_work(system_power_efficient_wq, &bq->jeita_work,
				 msecs_to_jiffies(2000));
	}

	return 0;
}

static void bq25890_remove(struct i2c_client *client)
{
	struct bq25890_device *bq = i2c_get_clientdata(client);

	if (bq->pm_nb_registered) {
		unregister_pm_notifier(&bq->pm_nb);
		bq->pm_nb_registered = false;
	}

	disable_delayed_work_sync(&bq->jeita_work);

	if (!IS_ERR_OR_NULL(bq->usb_phy)) {
		usb_unregister_notifier(bq->usb_phy, &bq->usb_nb);
		cancel_work_sync(&bq->usb_work);
	}

	if (!bq->skip_reset) {
		/* reset all registers to default values */
		bq25890_chip_reset(bq);
	}
}

static void bq25890_shutdown(struct i2c_client *client)
{
	struct bq25890_device *bq = i2c_get_clientdata(client);

	disable_delayed_work_sync(&bq->jeita_work);

	/*
	 * TODO this if + return should probably be removed, but that would
	 * introduce a function change for boards using the usb-phy framework.
	 * This needs to be tested on such a board before making this change.
	 */
	if (!IS_ERR_OR_NULL(bq->usb_phy))
		return;

	/*
	 * Turn off the 5v Boost regulator which outputs Vbus to the device's
	 * Micro-USB or Type-C USB port. Leaving this on drains power and
	 * this avoids the PMIC on some device-models seeing this as Vbus
	 * getting inserted after shutdown, causing the device to immediately
	 * power-up again.
	 */
	bq25890_set_otg_cfg(bq, 0);
}

#ifdef CONFIG_PM_SLEEP
static int bq25890_suspend(struct device *dev)
{
	struct bq25890_device *bq = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&bq->jeita_work);

	if (bq->has_monitored_battery)
		bq25890_set_vindpm(bq, BQ25890_VINDPM_5V_UV);

	/*
	 * If charger is removed, while in suspend, make sure ADC is disabled
	 * since it consumes slightly more power.
	 */
	return bq25890_field_write(bq, F_CONV_RATE, 0);
}

static int bq25890_resume(struct device *dev)
{
	int ret;
	struct bq25890_device *bq = dev_get_drvdata(dev);

	mutex_lock(&bq->lock);

	ret = bq25890_get_chip_state(bq, &bq->state);
	if (ret < 0)
		goto unlock;

	/* Re-enable ADC only if charger is plugged in. */
	if (bq->state.online && !bq->state.hiz) {
		ret = bq25890_field_write(bq, F_CONV_RATE, 1);
		if (ret < 0)
			goto unlock;
	}

	if (bq->has_monitored_battery && !bq->suspending)
		mod_delayed_work(system_power_efficient_wq, &bq->jeita_work, 0);

	/* signal userspace, maybe state changed while suspended */
	power_supply_changed(bq->charger);

unlock:
	mutex_unlock(&bq->lock);

	return ret;
}
#endif

static const struct dev_pm_ops bq25890_pm = {
	SET_SYSTEM_SLEEP_PM_OPS(bq25890_suspend, bq25890_resume)
};

static const struct i2c_device_id bq25890_i2c_ids[] = {
	{ .name = "bq25890" },
	{ .name = "bq25892" },
	{ .name = "bq25895" },
	{ .name = "bq25896" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bq25890_i2c_ids);

static const struct of_device_id bq25890_of_match[] __maybe_unused = {
	{ .compatible = "ti,bq25890", },
	{ .compatible = "ti,bq25892", },
	{ .compatible = "ti,bq25895", },
	{ .compatible = "ti,bq25896", },
	{ },
};
MODULE_DEVICE_TABLE(of, bq25890_of_match);

#ifdef CONFIG_ACPI
static const struct acpi_device_id bq25890_acpi_match[] = {
	{"BQ258900", 0},
	{},
};
MODULE_DEVICE_TABLE(acpi, bq25890_acpi_match);
#endif

static struct i2c_driver bq25890_driver = {
	.driver = {
		.name = "bq25890-charger",
		.of_match_table = of_match_ptr(bq25890_of_match),
		.acpi_match_table = ACPI_PTR(bq25890_acpi_match),
		.pm = &bq25890_pm,
	},
	.probe = bq25890_probe,
	.remove = bq25890_remove,
	.shutdown = bq25890_shutdown,
	.id_table = bq25890_i2c_ids,
};
module_i2c_driver(bq25890_driver);

MODULE_AUTHOR("Laurentiu Palcu <laurentiu.palcu@intel.com>");
MODULE_DESCRIPTION("bq25890 charger driver");
MODULE_LICENSE("GPL");
