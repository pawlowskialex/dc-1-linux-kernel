// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6375 switching battery charger
 *
 * The bootloader configures and enables the charger. This driver sets the
 * charge current and voltage from the monitored battery and the input limits
 * from the power source: the USB Type-C/PD contract when the port controller
 * reports one, otherwise the BC1.2 port type, otherwise the USB default.
 * BC1.2 detection runs once for each attachment. It also reports the charger
 * state and lets userspace restrict the limits further: the charge current
 * and voltage within the battery's, the input current and voltage within
 * those of the present source (until the source changes). The converter's
 * boost mode (USB OTG) is a separate regulator device.
 *
 * The charger has no battery temperature input of its own. If the monitored
 * battery has an operating temperature range, charging stops while the
 * temperature of the battery this charger supplies is outside of it, and
 * resumes once it is back inside by a margin.
 *
 * A secondary charger can charge the battery in parallel. The MT6375 then
 * charges at half the battery's maximum current and enables the secondary
 * for the other half while a strong source is attached, the battery charges
 * at full current and its temperature is moderate. The secondary is fed from
 * behind the MT6375's input current sense, so the MT6375's input current
 * limit (the source's) covers both chargers; the secondary is limited to half
 * of it and regulates its input voltage a little higher, so it backs off
 * first when the source sags. It charges to a slightly lower voltage,
 * leaving the end of the charge to the MT6375.
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/linear_range.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define MT6375_REG_CHG_TOP1	0x120
#define MT6375_REG_CHG_AICR	0x122
#define MT6375_REG_CHG_MIVR	0x123
#define MT6375_REG_CHG_VCHG	0x125
#define MT6375_REG_CHG_ICHG	0x126
#define MT6375_REG_CHG_TMR	0x127
#define MT6375_REG_CHG_EOC	0x128
#define MT6375_REG_CHG_STAT	0x134
#define MT6375_REG_BC12_FUNC	0x150
#define MT6375_REG_BC12_STAT	0x151
#define MT6375_REG_CHG_STAT0	0x1e0

enum mt6375_chg_field {
	F_CHG_EN,
	F_HZ,
	F_IAICR,
	F_VMIVR,
	F_CV,
	F_ICHG,
	F_TE,
	F_IEOC,
	F_TMR_EN,
	F_IC_STAT,
	F_BC12_EN,
	F_PORT_STAT,
	F_PWR_RDY,
	F_MAX,
};

enum mt6375_chg_range {
	R_IAICR,
	R_VMIVR,
	R_CV,
	R_ICHG,
	R_IEOC,
	R_MAX,
};

static const struct linear_range mt6375_chg_ranges[R_MAX] = {
	[R_IAICR] = LINEAR_RANGE(100000, 2, 127, 25000),
	[R_VMIVR] = LINEAR_RANGE(3900000, 0, 95, 100000),
	[R_CV] = LINEAR_RANGE(3900000, 0, 81, 10000),
	[R_ICHG] = LINEAR_RANGE(300000, 6, 63, 50000),
	[R_IEOC] = LINEAR_RANGE(100000, 1, 15, 50000),
};

static const struct reg_field mt6375_chg_fields[F_MAX] = {
	[F_CHG_EN] = REG_FIELD(MT6375_REG_CHG_TOP1, 0, 0),
	[F_HZ] = REG_FIELD(MT6375_REG_CHG_TOP1, 3, 3),
	[F_IAICR] = REG_FIELD(MT6375_REG_CHG_AICR, 0, 6),
	[F_VMIVR] = REG_FIELD(MT6375_REG_CHG_MIVR, 0, 6),
	[F_CV] = REG_FIELD(MT6375_REG_CHG_VCHG, 0, 6),
	[F_ICHG] = REG_FIELD(MT6375_REG_CHG_ICHG, 0, 5),
	[F_TE] = REG_FIELD(MT6375_REG_CHG_EOC, 1, 1),
	[F_IEOC] = REG_FIELD(MT6375_REG_CHG_EOC, 4, 7),
	[F_TMR_EN] = REG_FIELD(MT6375_REG_CHG_TMR, 7, 7),
	[F_IC_STAT] = REG_FIELD(MT6375_REG_CHG_STAT, 0, 3),
	[F_BC12_EN] = REG_FIELD(MT6375_REG_BC12_FUNC, 7, 7),
	[F_PORT_STAT] = REG_FIELD(MT6375_REG_BC12_STAT, 0, 3),
	[F_PWR_RDY] = REG_FIELD(MT6375_REG_CHG_STAT0, 0, 0),
};

enum mt6375_ic_stat {
	IC_STAT_SLEEP,
	IC_STAT_VBUS_RDY,
	IC_STAT_TRICKLE,
	IC_STAT_PRE,
	IC_STAT_FAST,
	IC_STAT_EOC,
	IC_STAT_BKGND,
	IC_STAT_DONE,
	IC_STAT_FAULT,
	IC_STAT_OTG = 15,
};

enum mt6375_port_stat {
	PORT_STAT_NOINFO,
	PORT_STAT_APPLE_10W = 8,
	PORT_STAT_SAMSUNG,
	PORT_STAT_APPLE_5W,
	PORT_STAT_APPLE_12W,
	PORT_STAT_UNKNOWN_TA,
	PORT_STAT_SDP,
	PORT_STAT_CDP,
	PORT_STAT_DCP,
};

enum mt6375_bc12_state {
	BC12_IDLE,
	BC12_RUNNING,
	BC12_DONE,
};

struct mt6375_chg {
	struct device *dev;
	struct regmap_field *fields[F_MAX];
	struct power_supply *psy;
	/* Limits from the monitored battery, or the chip's own maxima */
	unsigned int cv_max;
	unsigned int ichg_max;
	struct work_struct input_work;
	/* Serialises the input limits and the parallel charger */
	struct mutex lock;
	/* Input limits for the present source; userspace can only restrict them */
	unsigned int src_aicr;
	unsigned int src_mivr;
	/* Contract voltage of the present source, 0 if none */
	unsigned int src_uv;
	/* Faults reported until the input power is good again */
	bool vbus_ov;
	bool tmr_expired;
	/* Battery temperature range for charging, tenths of a degree C */
	int temp_min;
	int temp_max;
	bool temp_limited;
	struct delayed_work temp_work;
	/* Charging stopped for the temperature: POWER_SUPPLY_HEALTH_COLD/HOT */
	int temp_health;
	/* Parallel (secondary) charger, if any, and its share of the battery */
	bool has_par;
	struct power_supply *par;
	unsigned int par_ichg;
	/* Battery temperature range for the secondary, tenths of a degree C */
	int par_temp_min;
	int par_temp_max;
	struct delayed_work par_work;
	bool par_on;
	bool par_tapered;
	unsigned long par_since;
	/* BC1.2 detection for the present attachment */
	enum mt6375_bc12_state bc12_state;
	bool bc12_released;
};

/* Input limits without a Type-C/PD contract */
#define MT6375_AICR_DEFAULT	500000
#define MT6375_AICR_BC12_CDP	1500000
#define MT6375_AICR_BC12_DCP	1500000
#define MT6375_AICR_MAX		3200000
#define MT6375_MIVR_DEFAULT	4500000
/* Input voltage regulation this far below the contract voltage */
#define MT6375_MIVR_MARGIN	800000

/*
 * Parallel charging. The secondary needs a source of at least 9 V: at 5 V,
 * the 17 W that two chargers at 2 A put into a 4.2 V battery would take more
 * than the 3 A of a USB Type-C source. Below 18 W the source can't feed both
 * (19.9 W measured on the Daylight DC-1 at 4 A into the battery).
 */
#define MT6375_PAR_MIN_UV	9000000
#define MT6375_PAR_MIN_UW	18000000
/* Without an alert range of the battery: 15 to 45 degrees C (0.1 degree C) */
#define MT6375_PAR_TEMP_MIN	150
#define MT6375_PAR_TEMP_MAX	450
/*
 * The secondary stops for good when the battery current, which both chargers
 * share, has tapered below twice MediaTek's dual_polling_ieoc (450 mA). The
 * taper is only checked once the secondary has been on for a while, well
 * past its soft start.
 */
#define MT6375_PAR_TAPER_UA	900000
#define MT6375_PAR_SETTLE	(180 * HZ)
#define MT6375_PAR_INTERVAL	(10 * HZ)
/*
 * The secondary's charge voltage is a little below the MT6375's, so that the
 * constant-voltage phase and the end of the charge are the MT6375's, whatever
 * the offset between the two chargers' references. Its input voltage
 * regulation is MediaTek's slave_mivr_diff above the MT6375's, so it backs off
 * first when the source sags.
 */
#define MT6375_PAR_CV_MARGIN	50000
#define MT6375_PAR_MIVR_DIFF	100000

/* Charging resumes this far inside the temperature range (0.1 degree C) */
#define MT6375_TEMP_HYST	30
#define MT6375_TEMP_INTERVAL	(30 * HZ)

static int mt6375_chg_get_uv(struct mt6375_chg *chg, enum mt6375_chg_field f,
			     enum mt6375_chg_range r, int *val)
{
	unsigned int sel, v;
	int ret;

	ret = regmap_field_read(chg->fields[f], &sel);
	if (ret)
		return ret;

	ret = linear_range_get_value(&mt6375_chg_ranges[r], sel, &v);
	if (ret)
		return ret;

	*val = v;
	return 0;
}

static int mt6375_chg_set_uv(struct mt6375_chg *chg, enum mt6375_chg_field f,
			     enum mt6375_chg_range r, unsigned int val)
{
	const struct linear_range *range = &mt6375_chg_ranges[r];
	unsigned int sel;
	bool found;

	/* Round down, and clamp to the range */
	if (val < range->min)
		val = range->min;
	linear_range_get_selector_low(range, val, &sel, &found);

	return regmap_field_write(chg->fields[f], sel);
}

static int mt6375_chg_get_status(struct mt6375_chg *chg, int *val)
{
	unsigned int pwr_rdy, stat, chg_en;
	int ret;

	ret = regmap_field_read(chg->fields[F_PWR_RDY], &pwr_rdy);
	if (ret)
		return ret;

	if (!pwr_rdy) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	ret = regmap_field_read(chg->fields[F_IC_STAT], &stat);
	if (ret)
		return ret;

	ret = regmap_field_read(chg->fields[F_CHG_EN], &chg_en);
	if (ret)
		return ret;

	switch (stat) {
	case IC_STAT_DONE:
		*val = POWER_SUPPLY_STATUS_FULL;
		break;
	case IC_STAT_OTG:
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	case IC_STAT_TRICKLE:
	case IC_STAT_PRE:
	case IC_STAT_FAST:
	case IC_STAT_EOC:
	case IC_STAT_BKGND:
		*val = chg_en ? POWER_SUPPLY_STATUS_CHARGING :
				POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	}

	return 0;
}

static int mt6375_chg_get_health(struct mt6375_chg *chg)
{
	if (READ_ONCE(chg->vbus_ov))
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	if (READ_ONCE(chg->tmr_expired))
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;

	/* Good, or charging stopped for the battery's temperature */
	return READ_ONCE(chg->temp_health);
}

static int mt6375_chg_get_charge_type(struct mt6375_chg *chg, int *val)
{
	unsigned int stat;
	int ret;

	ret = regmap_field_read(chg->fields[F_IC_STAT], &stat);
	if (ret)
		return ret;

	switch (stat) {
	case IC_STAT_TRICKLE:
	case IC_STAT_PRE:
		*val = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case IC_STAT_FAST:
	case IC_STAT_EOC:
	case IC_STAT_BKGND:
		*val = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	default:
		*val = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	return 0;
}

static int mt6375_chg_get_usb_type(struct mt6375_chg *chg, int *val)
{
	unsigned int stat;
	int ret;

	/* Only a detection for the present attachment counts */
	if (READ_ONCE(chg->bc12_state) != BC12_DONE) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return 0;
	}

	ret = regmap_field_read(chg->fields[F_PORT_STAT], &stat);
	if (ret)
		return ret;

	switch (stat) {
	case PORT_STAT_SDP:
		*val = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case PORT_STAT_CDP:
		*val = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case PORT_STAT_DCP:
	case PORT_STAT_APPLE_10W:
	case PORT_STAT_SAMSUNG:
	case PORT_STAT_APPLE_5W:
	case PORT_STAT_APPLE_12W:
		*val = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	default:
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	}

	return 0;
}

static int mt6375_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct mt6375_chg *chg = power_supply_get_drvdata(psy);
	unsigned int v;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = regmap_field_read(chg->fields[F_PWR_RDY], &v);
		val->intval = v;
		return ret;
	case POWER_SUPPLY_PROP_STATUS:
		return mt6375_chg_get_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = mt6375_chg_get_health(chg);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return mt6375_chg_get_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		return mt6375_chg_get_usb_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6375_chg_get_uv(chg, F_IAICR, R_IAICR, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6375_chg_get_uv(chg, F_VMIVR, R_VMIVR, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6375_chg_get_uv(chg, F_ICHG, R_ICHG, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chg->ichg_max;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mt6375_chg_get_uv(chg, F_CV, R_CV, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chg->cv_max;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return mt6375_chg_get_uv(chg, F_IEOC, R_IEOC, &val->intval);
	default:
		return -EINVAL;
	}
}

/*
 * Userspace can lower the input current and raise the input voltage
 * regulation set for the present source, not go beyond them.
 */
static int mt6375_chg_set_input_limit(struct mt6375_chg *chg,
				      enum power_supply_property psp,
				      unsigned int val)
{
	guard(mutex)(&chg->lock);

	if (psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)
		return mt6375_chg_set_uv(chg, F_IAICR, R_IAICR,
					 min(val, chg->src_aicr));

	return mt6375_chg_set_uv(chg, F_VMIVR, R_VMIVR, max(val, chg->src_mivr));
}

static int mt6375_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct mt6375_chg *chg = power_supply_get_drvdata(psy);

	if (val->intval < 0)
		return -EINVAL;

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6375_chg_set_input_limit(chg, psp, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6375_chg_set_uv(chg, F_ICHG, R_ICHG,
					 min_t(unsigned int, val->intval, chg->ichg_max));
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mt6375_chg_set_uv(chg, F_CV, R_CV,
					 min_t(unsigned int, val->intval, chg->cv_max));
	default:
		return -EINVAL;
	}
}

static int mt6375_chg_property_is_writeable(struct power_supply *psy,
					    enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return 1;
	default:
		return 0;
	}
}

/*
 * Take the limits of the monitored battery: lower the charge voltage if it is
 * set above them, and charge at the battery's maximum current.
 */
static int mt6375_chg_apply_battery_limits(struct mt6375_chg *chg)
{
	struct power_supply_battery_info *info;
	int ret, cur;

	chg->cv_max = linear_range_get_max_value(&mt6375_chg_ranges[R_CV]);
	chg->ichg_max = linear_range_get_max_value(&mt6375_chg_ranges[R_ICHG]);
	chg->par_temp_min = MT6375_PAR_TEMP_MIN;
	chg->par_temp_max = MT6375_PAR_TEMP_MAX;

	ret = power_supply_get_battery_info(chg->psy, &info);
	if (ret) {
		dev_warn(chg->dev, "No monitored battery, using chip limits\n");
		return 0;
	}

	if (info->constant_charge_voltage_max_uv > 0)
		chg->cv_max = min_t(unsigned int, chg->cv_max,
				    info->constant_charge_voltage_max_uv);
	if (info->constant_charge_current_max_ua > 0) {
		unsigned int ichg = info->constant_charge_current_max_ua;

		/* With a parallel charger, each charges at half the current */
		if (chg->has_par) {
			chg->par_ichg = ichg - ichg / 2;
			ichg /= 2;
		}
		chg->ichg_max = min_t(unsigned int, chg->ichg_max, ichg);
	}

	if (info->temp_min > INT_MIN && info->temp_max < INT_MAX &&
	    info->temp_min + 2 * MT6375_TEMP_HYST / 10 < info->temp_max) {
		chg->temp_min = info->temp_min * 10;
		chg->temp_max = info->temp_max * 10;
		chg->temp_limited = true;
	}

	/*
	 * The secondary only helps inside the battery's alert range: outside
	 * it, the battery should charge at a reduced current.
	 */
	if (info->temp_alert_min > INT_MIN)
		chg->par_temp_min = info->temp_alert_min * 10;
	if (info->temp_alert_max < INT_MAX)
		chg->par_temp_max = info->temp_alert_max * 10;

	ret = mt6375_chg_get_uv(chg, F_CV, R_CV, &cur);
	if (ret)
		return ret;
	if (cur > chg->cv_max) {
		ret = mt6375_chg_set_uv(chg, F_CV, R_CV, chg->cv_max);
		if (ret)
			return ret;
	}

	/* The input limit decides how much of this the source can give */
	return mt6375_chg_set_uv(chg, F_ICHG, R_ICHG, chg->ichg_max);
}

static bool mt6375_chg_bc12_is_dcp(struct mt6375_chg *chg)
{
	int type;

	return !mt6375_chg_get_usb_type(chg, &type) &&
	       type == POWER_SUPPLY_USB_TYPE_DCP;
}

/*
 * BC1.2 detection runs once per attachment. A dedicated charger keeps the
 * detection enabled (and D+/D- shorted); any other port gets D+/D- back.
 */
static int mt6375_chg_bc12_update(struct mt6375_chg *chg, bool pwr_rdy)
{
	int ret;

	if (!pwr_rdy) {
		WRITE_ONCE(chg->bc12_state, BC12_IDLE);
		chg->bc12_released = false;
		return regmap_field_write(chg->fields[F_BC12_EN], 0);
	}

	switch (READ_ONCE(chg->bc12_state)) {
	case BC12_IDLE:
		chg->bc12_released = false;
		ret = regmap_field_write(chg->fields[F_BC12_EN], 0);
		if (ret)
			return ret;

		WRITE_ONCE(chg->bc12_state, BC12_RUNNING);
		return regmap_field_write(chg->fields[F_BC12_EN], 1);
	case BC12_DONE:
		if (chg->bc12_released || mt6375_chg_bc12_is_dcp(chg))
			return 0;

		chg->bc12_released = true;
		return regmap_field_write(chg->fields[F_BC12_EN], 0);
	default:
		return 0;
	}
}

static unsigned int mt6375_chg_bc12_aicr(struct mt6375_chg *chg)
{
	int type;

	if (mt6375_chg_get_usb_type(chg, &type))
		return MT6375_AICR_DEFAULT;

	switch (type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		return MT6375_AICR_BC12_CDP;
	case POWER_SUPPLY_USB_TYPE_DCP:
		return MT6375_AICR_BC12_DCP;
	default:
		return MT6375_AICR_DEFAULT;
	}
}

struct mt6375_chg_battery {
	int temp;
	int current_ua;
	bool found;
	bool has_current;
};

/* For each supply this charger supplies: battery temperature and current */
static int mt6375_chg_read_battery(struct power_supply *psy, void *data)
{
	struct mt6375_chg_battery *batt = data;
	union power_supply_propval val;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;

	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val))
		return 0;
	batt->temp = val.intval;
	batt->found = true;

	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_NOW, &val)) {
		batt->current_ua = val.intval;
		batt->has_current = true;
	}

	return 1;
}

/*
 * Stop charging while the battery is too cold or too hot, and resume once its
 * temperature is back inside the range by a margin. Runs while a source is
 * attached. Without a temperature, the charger keeps its present state.
 */
static void mt6375_chg_temp_work(struct work_struct *work)
{
	struct mt6375_chg *chg = container_of(to_delayed_work(work),
					      struct mt6375_chg, temp_work);
	struct mt6375_chg_battery batt = { };
	int health = chg->temp_health;
	unsigned int pwr_rdy, chg_en;
	bool enable;
	int ret;

	ret = regmap_field_read(chg->fields[F_PWR_RDY], &pwr_rdy);
	if (ret || !pwr_rdy)
		return;

	power_supply_for_each_supplicant(chg->psy, &batt, mt6375_chg_read_battery);
	if (!batt.found) {
		dev_warn_once(chg->dev, "No battery temperature to check\n");
	} else if (batt.temp < chg->temp_min) {
		health = POWER_SUPPLY_HEALTH_COLD;
	} else if (batt.temp > chg->temp_max) {
		health = POWER_SUPPLY_HEALTH_HOT;
	} else if (batt.temp >= chg->temp_min + MT6375_TEMP_HYST &&
		   batt.temp <= chg->temp_max - MT6375_TEMP_HYST) {
		health = POWER_SUPPLY_HEALTH_GOOD;
	}

	enable = health == POWER_SUPPLY_HEALTH_GOOD;
	ret = regmap_field_read(chg->fields[F_CHG_EN], &chg_en);
	if (!ret && chg_en != enable)
		ret = regmap_field_write(chg->fields[F_CHG_EN], enable);
	if (ret) {
		dev_err(chg->dev, "Failed to switch charging: %d\n", ret);
	} else if (health != chg->temp_health) {
		dev_info(chg->dev, "Battery at %s%d.%d C: charging %s\n",
			 batt.temp < 0 ? "-" : "", abs(batt.temp) / 10,
			 abs(batt.temp) % 10, enable ? "resumed" : "stopped");
		WRITE_ONCE(chg->temp_health, health);
		power_supply_changed(chg->psy);
	}

	queue_delayed_work(system_freezable_wq, &chg->temp_work,
			   MT6375_TEMP_INTERVAL);
}

static int mt6375_chg_par_set(struct mt6375_chg *chg,
			      enum power_supply_property psp, int intval)
{
	union power_supply_propval val = { .intval = intval };

	return power_supply_set_property(chg->par, psp, &val);
}

/*
 * The secondary is looked up when it is needed, so that the MT6375 charges
 * on its own while the secondary's driver is not (or no longer) bound.
 */
static bool mt6375_chg_par_get(struct mt6375_chg *chg)
{
	struct power_supply *par;

	if (chg->par)
		return true;

	par = power_supply_get_by_reference(dev_fwnode(chg->dev),
					    "mediatek,parallel-charger");
	if (IS_ERR_OR_NULL(par))
		return false;

	chg->par = par;
	return true;
}

static void mt6375_chg_par_put(struct mt6375_chg *chg)
{
	power_supply_put(chg->par);
	chg->par = NULL;
}

/*
 * Stop the secondary: charging off and its input off, each on its own, as
 * either one stops it. Until both have worked it counts as on, so that
 * par_work tries again.
 */
static void mt6375_chg_par_disable(struct mt6375_chg *chg)
{
	int ret, ret2;

	if (!chg->par_on)
		return;

	ret = mt6375_chg_par_set(chg, POWER_SUPPLY_PROP_STATUS, 0);
	ret2 = mt6375_chg_par_set(chg, POWER_SUPPLY_PROP_ONLINE, 0);
	if (ret == -ENODEV && ret2 == -ENODEV) {
		/* Its driver went away and turned it off */
		mt6375_chg_par_put(chg);
	} else if (ret || ret2) {
		dev_err(chg->dev, "Failed to disable the parallel charger: %d\n",
			ret ?: ret2);
		return;
	}

	chg->par_on = false;
	dev_dbg(chg->dev, "Parallel charger off\n");
}

static int mt6375_chg_par_enable(struct mt6375_chg *chg)
{
	unsigned int share = chg->src_aicr / 2;
	int cv, ret;

	ret = mt6375_chg_get_uv(chg, F_CV, R_CV, &cv);
	if (ret)
		return ret;

	ret = mt6375_chg_par_set(chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
				 cv - MT6375_PAR_CV_MARGIN);
	if (!ret)
		ret = mt6375_chg_par_set(chg,
					 POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
					 chg->par_ichg);
	if (!ret)
		ret = mt6375_chg_par_set(chg, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					 share);
	if (!ret)
		ret = mt6375_chg_par_set(chg, POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
					 chg->src_mivr + MT6375_PAR_MIVR_DIFF);
	if (!ret)
		ret = mt6375_chg_par_set(chg, POWER_SUPPLY_PROP_ONLINE, 1);
	if (!ret)
		ret = mt6375_chg_par_set(chg, POWER_SUPPLY_PROP_STATUS, 1);

	chg->par_on = true;
	chg->par_since = jiffies;
	if (ret) {
		mt6375_chg_par_disable(chg);
		return ret;
	}

	dev_dbg(chg->dev, "Parallel charger on: %u uA in, %u uA charge\n",
		share, chg->par_ichg);
	return 0;
}

/* Whether the parallel charger should charge now; called with the lock held */
static bool mt6375_chg_par_wanted(struct mt6375_chg *chg)
{
	struct mt6375_chg_battery batt = { };
	unsigned int stat;

	if (chg->par_tapered || chg->src_uv < MT6375_PAR_MIN_UV ||
	    div_u64((u64)chg->src_uv * chg->src_aicr, 1000000) <
	    MT6375_PAR_MIN_UW)
		return false;

	if (regmap_field_read(chg->fields[F_IC_STAT], &stat) ||
	    stat != IC_STAT_FAST)
		return false;

	power_supply_for_each_supplicant(chg->psy, &batt, mt6375_chg_read_battery);
	if (!batt.found || !batt.has_current ||
	    batt.temp < chg->par_temp_min || batt.temp > chg->par_temp_max)
		return false;

	if (!mt6375_chg_par_get(chg)) {
		dev_info_once(chg->dev, "Parallel charger not available, charging alone\n");
		return false;
	}

	/* Near the end of the charge, the MT6375 finishes alone */
	if (chg->par_on &&
	    time_after(jiffies, chg->par_since + MT6375_PAR_SETTLE) &&
	    batt.current_ua < MT6375_PAR_TAPER_UA) {
		chg->par_tapered = true;
		return false;
	}

	return true;
}

static void mt6375_chg_par_work(struct work_struct *work)
{
	struct mt6375_chg *chg = container_of(to_delayed_work(work),
					      struct mt6375_chg, par_work);
	unsigned int pwr_rdy;
	bool again;
	int ret;

	mutex_lock(&chg->lock);

	ret = regmap_field_read(chg->fields[F_PWR_RDY], &pwr_rdy);
	if (ret || !pwr_rdy) {
		mt6375_chg_par_disable(chg);
	} else if (mt6375_chg_par_wanted(chg)) {
		if (!chg->par_on) {
			ret = mt6375_chg_par_enable(chg);
			if (ret)
				dev_err(chg->dev,
					"Failed to enable the parallel charger: %d\n",
					ret);
		}
	} else {
		mt6375_chg_par_disable(chg);
	}

	/* Without a source, only until the secondary is off */
	again = (!ret && pwr_rdy) || chg->par_on;
	mutex_unlock(&chg->lock);

	if (again)
		queue_delayed_work(system_freezable_wq, &chg->par_work,
				   MT6375_PAR_INTERVAL);
}

/* Set the input current and voltage limits for the present power source. */
static void mt6375_chg_input_work(struct work_struct *work)
{
	struct mt6375_chg *chg = container_of(work, struct mt6375_chg, input_work);
	const enum power_supply_property cur_max = POWER_SUPPLY_PROP_CURRENT_MAX;
	const enum power_supply_property volt_now = POWER_SUPPLY_PROP_VOLTAGE_NOW;
	struct power_supply *psy = chg->psy;
	union power_supply_propval cur, volt = { };
	unsigned int pwr_rdy, aicr, mivr;
	int ret;

	ret = regmap_field_read(chg->fields[F_PWR_RDY], &pwr_rdy);
	if (ret)
		return;

	ret = mt6375_chg_bc12_update(chg, pwr_rdy);
	if (ret)
		dev_err(chg->dev, "Failed to control BC1.2 detection: %d\n", ret);

	aicr = MT6375_AICR_DEFAULT;
	mivr = MT6375_MIVR_DEFAULT;

	if (pwr_rdy) {
		ret = power_supply_get_property_from_supplier(psy, cur_max, &cur);
		if (!ret && cur.intval > 0) {
			aicr = cur.intval;

			ret = power_supply_get_property_from_supplier(psy, volt_now,
								      &volt);
			if (!ret &&
			    volt.intval > MT6375_MIVR_DEFAULT + MT6375_MIVR_MARGIN)
				mivr = volt.intval - MT6375_MIVR_MARGIN;
		} else {
			aicr = mt6375_chg_bc12_aicr(chg);
		}
	}

	aicr = min(aicr, MT6375_AICR_MAX);

	mutex_lock(&chg->lock);

	/* A new source: start over without the parallel charger */
	mt6375_chg_par_disable(chg);
	chg->par_tapered = false;

	chg->src_aicr = aicr;
	chg->src_mivr = mivr;
	chg->src_uv = (pwr_rdy && mivr != MT6375_MIVR_DEFAULT) ? volt.intval : 0;

	/* Lower the current first, so the source is never asked for too much */
	ret = mt6375_chg_set_uv(chg, F_IAICR, R_IAICR, aicr);
	if (!ret)
		ret = mt6375_chg_set_uv(chg, F_VMIVR, R_VMIVR, mivr);
	if (ret)
		dev_err(chg->dev, "Failed to set input limits: %d\n", ret);
	else
		dev_dbg(chg->dev, "Input limits %u uA, %u uV\n", aicr, mivr);

	mutex_unlock(&chg->lock);

	if (chg->has_par && pwr_rdy)
		mod_delayed_work(system_freezable_wq, &chg->par_work, 0);

	if (chg->temp_limited && pwr_rdy)
		mod_delayed_work(system_freezable_wq, &chg->temp_work, 0);

	power_supply_changed(chg->psy);
}

static void mt6375_chg_external_power_changed(struct power_supply *psy)
{
	struct mt6375_chg *chg = power_supply_get_drvdata(psy);

	schedule_work(&chg->input_work);
}

static irqreturn_t mt6375_chg_attach_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;

	/* A new attachment or a removal: detect again */
	WRITE_ONCE(chg->bc12_state, BC12_IDLE);
	schedule_work(&chg->input_work);
	return IRQ_HANDLED;
}

static irqreturn_t mt6375_chg_pwr_rdy_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;
	unsigned int pwr_rdy;

	/* Good input power again: the faults are history */
	if (!regmap_field_read(chg->fields[F_PWR_RDY], &pwr_rdy) && pwr_rdy) {
		WRITE_ONCE(chg->vbus_ov, false);
		WRITE_ONCE(chg->tmr_expired, false);
	}

	return mt6375_chg_attach_irq(irq, data);
}

static irqreturn_t mt6375_chg_bc12_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;

	if (READ_ONCE(chg->bc12_state) == BC12_RUNNING)
		WRITE_ONCE(chg->bc12_state, BC12_DONE);
	schedule_work(&chg->input_work);
	return IRQ_HANDLED;
}

static irqreturn_t mt6375_chg_vbus_ov_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;

	dev_warn(chg->dev, "VBUS over-voltage\n");
	WRITE_ONCE(chg->vbus_ov, true);
	power_supply_changed(chg->psy);
	return IRQ_HANDLED;
}

static irqreturn_t mt6375_chg_tout_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;
	unsigned int stat;
	int ret;

	/*
	 * The timer keeps running after the end of charge while the source
	 * stays attached. Once the battery is charged, re-arm it for the next
	 * recharge; a charge that did not finish in time stays stopped.
	 */
	ret = regmap_field_read(chg->fields[F_IC_STAT], &stat);
	if (!ret && (stat == IC_STAT_EOC || stat == IC_STAT_BKGND ||
		     stat == IC_STAT_DONE)) {
		ret = regmap_field_write(chg->fields[F_TMR_EN], 0);
		if (!ret)
			ret = regmap_field_write(chg->fields[F_TMR_EN], 1);
		if (!ret) {
			dev_dbg(chg->dev, "Safety timer re-armed after the end of charge\n");
			return IRQ_HANDLED;
		}
	}

	dev_warn(chg->dev, "Charge safety timer expired\n");
	WRITE_ONCE(chg->tmr_expired, true);
	power_supply_changed(chg->psy);
	return IRQ_HANDLED;
}

static const enum power_supply_property mt6375_chg_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
};

static const struct power_supply_desc mt6375_chg_desc = {
	.name = "mt6375-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = mt6375_chg_properties,
	.num_properties = ARRAY_SIZE(mt6375_chg_properties),
	.get_property = mt6375_chg_get_property,
	.set_property = mt6375_chg_set_property,
	.property_is_writeable = mt6375_chg_property_is_writeable,
	.external_power_changed = mt6375_chg_external_power_changed,
};

static int mt6375_chg_request_irqs(struct mt6375_chg *chg,
				   struct platform_device *pdev)
{
	static const struct {
		const char *name;
		irq_handler_t handler;
	} irqs[] = {
		{ "pwr_rdy", mt6375_chg_pwr_rdy_irq },
		{ "detach", mt6375_chg_attach_irq },
		{ "bc12_dn", mt6375_chg_bc12_irq },
		{ "vbus_ov", mt6375_chg_vbus_ov_irq },
		{ "chg_tout", mt6375_chg_tout_irq },
	};
	int i, irq, ret;

	for (i = 0; i < ARRAY_SIZE(irqs); i++) {
		irq = platform_get_irq_byname(pdev, irqs[i].name);
		if (irq < 0)
			return irq;

		ret = devm_request_threaded_irq(chg->dev, irq, NULL,
						irqs[i].handler, IRQF_ONESHOT,
						irqs[i].name, chg);
		if (ret)
			return dev_err_probe(chg->dev, ret,
					     "Failed to request IRQ %s\n",
					     irqs[i].name);
	}

	return 0;
}

/*
 * Leave the charger charging when the driver goes away, as the MT6375 keeps
 * CHG_EN across a warm reboot, unless charging was stopped for the battery's
 * temperature. Runs after the works are stopped.
 */
static void mt6375_chg_restore_charging(void *data)
{
	struct mt6375_chg *chg = data;

	if (chg->temp_health == POWER_SUPPLY_HEALTH_GOOD)
		regmap_field_write(chg->fields[F_CHG_EN], 1);
}

static void mt6375_chg_stop_work(void *data)
{
	struct mt6375_chg *chg = data;

	/* Also keeps them from being queued again; input_work queues the others */
	disable_work_sync(&chg->input_work);
	disable_delayed_work_sync(&chg->temp_work);
	disable_delayed_work_sync(&chg->par_work);

	/* Don't leave the secondary charging without supervision */
	mutex_lock(&chg->lock);
	mt6375_chg_par_disable(chg);
	if (chg->par)
		mt6375_chg_par_put(chg);
	mutex_unlock(&chg->lock);
}

static int mt6375_chg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = { };
	struct mt6375_chg *chg;
	struct regmap *regmap;
	int i, ret;

	chg = devm_kzalloc_obj(dev, *chg);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->src_aicr = MT6375_AICR_DEFAULT;
	chg->src_mivr = MT6375_MIVR_DEFAULT;
	chg->temp_health = POWER_SUPPLY_HEALTH_GOOD;

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	chg->has_par = device_property_present(dev, "mediatek,parallel-charger");

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get regmap\n");

	for (i = 0; i < F_MAX; i++) {
		chg->fields[i] = devm_regmap_field_alloc(dev, regmap,
							 mt6375_chg_fields[i]);
		if (IS_ERR(chg->fields[i]))
			return dev_err_probe(dev, PTR_ERR(chg->fields[i]),
					     "Failed to allocate field %d\n", i);
	}

	INIT_WORK(&chg->input_work, mt6375_chg_input_work);
	INIT_DELAYED_WORK(&chg->temp_work, mt6375_chg_temp_work);
	INIT_DELAYED_WORK(&chg->par_work, mt6375_chg_par_work);

	ret = devm_add_action_or_reset(dev, mt6375_chg_restore_charging, chg);
	if (ret)
		return ret;

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &mt6375_chg_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "Failed to register power supply\n");

	/* Before the power supply goes away, as the works use it */
	ret = devm_add_action_or_reset(dev, mt6375_chg_stop_work, chg);
	if (ret)
		return ret;

	ret = mt6375_chg_apply_battery_limits(chg);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to apply battery limits\n");

	ret = mt6375_chg_request_irqs(chg, pdev);
	if (ret)
		return ret;

	schedule_work(&chg->input_work);
	return 0;
}

static const struct of_device_id mt6375_chg_of_match[] = {
	{ .compatible = "mediatek,mt6375-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6375_chg_of_match);

static struct platform_driver mt6375_chg_driver = {
	.driver = {
		.name = "mt6375-charger",
		.of_match_table = mt6375_chg_of_match,
	},
	.probe = mt6375_chg_probe,
};
module_platform_driver(mt6375_chg_driver);

MODULE_DESCRIPTION("MediaTek MT6375 charger driver");
MODULE_LICENSE("GPL");
