// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5714 fuel gauge
 *
 * Copyright (c) 2024, map220v <map220v300@gmail.com>
 *
 * Register scaling follows the Samsung downstream sm5714_fuelgauge driver
 * (GPL-2.0, Samsung SM7125 kernel sources).
 */

#include <linux/i2c.h>
#include <linux/hwmon.h>
#include <linux/iio/consumer.h>
#include <linux/property.h>

#include "sm5714-fg-temp.h"
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>

#define SM5714_FG_REG_SYSTEM_STATUS	0x10
#define SM5714_FG_REG_AUX_STAT		0x22
#define SM5714_FG_REG_SRAM_RADDR	0x8C
#define SM5714_FG_REG_SRAM_RDATA	0x8D

#define SM5714_FG_ADDR_SRAM_SOC		0x00
#define SM5714_FG_ADDR_SRAM_OCV		0x01
#define SM5714_FG_ADDR_SRAM_VBAT	0x03
#define SM5714_FG_ADDR_SRAM_CURRENT	0x05
#define SM5714_FG_ADDR_SRAM_TEMPERATURE	0x07
#define SM5714_FG_ADDR_SRAM_VBAT_AVG	0x08
#define SM5714_FG_ADDR_SRAM_CURRENT_AVG	0x09

#define SM5714_FG_SIGN			BIT(15)
#define SM5714_FG_STATUS_JIG		BIT(15)	/* SYSTEM_STATUS: nENQ4 high */
#define SM5714_FG_AUX_CURR_X2_5		BIT(10)	/* AUX_STAT: current range x2.5 */

/* Galaxy Tab S6 Lite: 7040 mAh, 3.86 V nominal */
#define SM5714_FG_DEFAULT_CHARGE_FULL_UAH	7040000

struct sm5714_fg {
	struct power_supply *psy;
	struct i2c_client *i2c;
	struct mutex lock;		/* SRAM address/data register pair */
	int charge_full_design_uah;
	int energy_full_design_uwh;
	int voltage_min_design_uv;
	int voltage_max_design_uv;
	struct iio_channel *battery_temp;
	struct sm5714_temp_point *temp_table;
	unsigned int temp_points;
};

static enum power_supply_property sm5714_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
};

static int sm5714_fg_read_sram(struct sm5714_fg *drv, u8 addr)
{
	int ret;

	mutex_lock(&drv->lock);
	ret = i2c_smbus_write_word_data(drv->i2c, SM5714_FG_REG_SRAM_RADDR, addr);
	if (!ret)
		ret = i2c_smbus_read_word_data(drv->i2c, SM5714_FG_REG_SRAM_RDATA);
	mutex_unlock(&drv->lock);

	return ret;
}

/* Battery voltage in uV: 2700 mV +/- raw * 10 / 109 mV */
static int sm5714_fg_vbat(struct sm5714_fg *drv, u8 addr, int *uv)
{
	int raw = sm5714_fg_read_sram(drv, addr);
	int mv;

	if (raw < 0)
		return raw;

	if (raw & SM5714_FG_SIGN)
		mv = 2700 - ((raw & 0x7fff) * 10) / 109;
	else
		mv = 2700 + (raw * 10) / 109;

	*uv = mv * 1000;
	return 0;
}

/* OCV in uV: unsigned 5.11 fixed point volts */
static int sm5714_fg_ocv(struct sm5714_fg *drv, int *uv)
{
	int raw = sm5714_fg_read_sram(drv, SM5714_FG_ADDR_SRAM_OCV);

	if (raw < 0)
		return raw;

	*uv = (int)(((u64)raw * 1000000) >> 11);
	return 0;
}

/*
 * Current in uA: sign + magnitude, 1 A = 2044 LSB, x2.5 in high range.
 * Positive while charging, negative while discharging (power_supply ABI).
 */
static int sm5714_fg_current(struct sm5714_fg *drv, u8 addr, int *ua)
{
	int raw, aux, sys;
	s64 val;

	raw = sm5714_fg_read_sram(drv, addr);
	if (raw < 0)
		return raw;

	aux = i2c_smbus_read_word_data(drv->i2c, SM5714_FG_REG_AUX_STAT);
	if (aux < 0)
		return aux;

	sys = i2c_smbus_read_word_data(drv->i2c, SM5714_FG_REG_SYSTEM_STATUS);
	if (sys < 0)
		return sys;

	val = div_s64((s64)(raw & 0x7fff) * 1000000, 2044);
	if (aux & SM5714_FG_AUX_CURR_X2_5)
		val = div_s64(val * 25, 10);
	if (raw & SM5714_FG_SIGN)
		val = -val;
	/* Factory jig attached: current measurement is not valid */
	if (sys & SM5714_FG_STATUS_JIG)
		val = 0;

	*ua = (int)val;
	return 0;
}

/* State of charge in 0.1 %: unsigned 8.8 fixed point percent */
static int sm5714_fg_soc_permille(struct sm5714_fg *drv, int *permille)
{
	int raw = sm5714_fg_read_sram(drv, SM5714_FG_ADDR_SRAM_SOC);

	if (raw < 0)
		return raw;

	*permille = clamp((raw * 10) >> 8, 0, 1000);
	return 0;
}

static int sm5714_fg_get_status(int *status)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name("sm5714_charger");
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val);
	power_supply_put(psy);
	if (ret)
		return ret;

	*status = val.intval;
	return 0;
}

static int sm5714_fg_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct sm5714_fg *drv = power_supply_get_drvdata(psy);
	int ret = 0, raw, tmp;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = sm5714_fg_get_status(&tmp);
		if (ret) {
			/* Charger not (yet) registered: derive from current */
			ret = sm5714_fg_current(drv, SM5714_FG_ADDR_SRAM_CURRENT_AVG, &tmp);
			if (ret)
				return ret;
			tmp = tmp > 0 ? POWER_SUPPLY_STATUS_CHARGING :
					POWER_SUPPLY_STATUS_DISCHARGING;
		}
		if (tmp == POWER_SUPPLY_STATUS_CHARGING &&
		    !sm5714_fg_soc_permille(drv, &raw) && raw >= 1000)
			tmp = POWER_SUPPLY_STATUS_FULL;
		val->intval = tmp;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		/* The SRAM sensor is not this board's battery thermistor. */
		if (!drv->battery_temp)
			return -ENODATA;
		ret = iio_read_channel_raw(drv->battery_temp, &raw);
		if (ret < 0)
			return ret;
		if (ret != IIO_VAL_INT)
			return -EIO;
		return sm5714_battery_temp_from_adc(drv->temp_table,
				drv->temp_points, raw, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = sm5714_fg_soc_permille(drv, &tmp);
		if (ret)
			return ret;
		val->intval = DIV_ROUND_CLOSEST(tmp, 10);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sm5714_fg_vbat(drv, SM5714_FG_ADDR_SRAM_VBAT, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		ret = sm5714_fg_vbat(drv, SM5714_FG_ADDR_SRAM_VBAT_AVG, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		ret = sm5714_fg_ocv(drv, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sm5714_fg_current(drv, SM5714_FG_ADDR_SRAM_CURRENT, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		ret = sm5714_fg_current(drv, SM5714_FG_ADDR_SRAM_CURRENT_AVG, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		/* No learned capacity is exposed by the gauge */
		val->intval = drv->charge_full_design_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		ret = sm5714_fg_soc_permille(drv, &tmp);
		if (ret)
			return ret;
		val->intval = (int)div_u64((u64)drv->charge_full_design_uah * tmp, 1000);
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		val->intval = drv->energy_full_design_uwh;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		ret = sm5714_fg_soc_permille(drv, &tmp);
		if (ret)
			return ret;
		val->intval = (int)div_u64((u64)drv->energy_full_design_uwh * tmp, 1000);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = drv->voltage_min_design_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = drv->voltage_max_design_uv;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static const struct power_supply_desc sm5714_fg_desc = {
	.name			= "sm5714_fg",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.properties		= sm5714_fg_props,
	.num_properties		= ARRAY_SIZE(sm5714_fg_props),
	.get_property		= sm5714_fg_get_property,
};

static void sm5714_fg_get_battery_info(struct sm5714_fg *drv)
{
	struct power_supply_battery_info *info;

	drv->charge_full_design_uah = SM5714_FG_DEFAULT_CHARGE_FULL_UAH;
	drv->voltage_min_design_uv = 3400000;
	drv->voltage_max_design_uv = 4400000;
	drv->energy_full_design_uwh = 0;

	if (!power_supply_get_battery_info(drv->psy, &info)) {
		if (info->charge_full_design_uah > 0)
			drv->charge_full_design_uah = info->charge_full_design_uah;
		if (info->energy_full_design_uwh > 0)
			drv->energy_full_design_uwh = info->energy_full_design_uwh;
		if (info->voltage_min_design_uv > 0)
			drv->voltage_min_design_uv = info->voltage_min_design_uv;
		if (info->voltage_max_design_uv > 0)
			drv->voltage_max_design_uv = info->voltage_max_design_uv;
		power_supply_put_battery_info(drv->psy, info);
	}

	/* Fall back to 3.86 V nominal */
	if (!drv->energy_full_design_uwh)
		drv->energy_full_design_uwh =
			(int)div_u64((u64)drv->charge_full_design_uah * 386, 100);
}

static umode_t sm5714_hwmon_visible(const void *data,
		enum hwmon_sensor_types type, u32 attr, int channel)
{
	if (type == hwmon_temp &&
	    (attr == hwmon_temp_input || attr == hwmon_temp_label))
		return 0444;
	return 0;
}

static int sm5714_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
		u32 attr, int channel, long *val)
{
	struct sm5714_fg *drv = dev_get_drvdata(dev);
	int raw;

	if (type != hwmon_temp || attr != hwmon_temp_input)
		return -EOPNOTSUPP;
	raw = sm5714_fg_read_sram(drv, SM5714_FG_ADDR_SRAM_TEMPERATURE);
	return sm5714_sram_temp_from_raw(raw, val);
}

static int sm5714_hwmon_label(struct device *dev, enum hwmon_sensor_types type,
		u32 attr, int channel, const char **label)
{
	if (type != hwmon_temp || attr != hwmon_temp_label)
		return -EOPNOTSUPP;
	*label = "SM5714 SRAM sensor (not battery thermistor)";
	return 0;
}

static const struct hwmon_ops sm5714_hwmon_ops = {
	.is_visible = sm5714_hwmon_visible,
	.read = sm5714_hwmon_read,
	.read_string = sm5714_hwmon_label,
};

static const struct hwmon_channel_info * const sm5714_hwmon_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_chip_info sm5714_hwmon_chip = {
	.ops = &sm5714_hwmon_ops,
	.info = sm5714_hwmon_info,
};

static int sm5714_fg_get_temperature_channel(struct sm5714_fg *drv)
{
	struct device *dev = &drv->i2c->dev;
	const char *property = "siliconmitus,battery-temperature-table";
	int cells, ret;

	if (!device_property_present(dev, "io-channels")) {
		if (device_property_present(dev, property))
			return -EINVAL;
		return 0; /* No battery temperature, never substitute the SRAM sensor. */
	}
	cells = device_property_count_u32(dev, property);
	if (cells < 4 || cells > 128 || cells % 2)
		return dev_err_probe(dev, -EINVAL, "invalid battery temperature table\n");
	drv->temp_points = cells / 2;
	drv->temp_table = devm_kcalloc(dev, drv->temp_points,
				     sizeof(*drv->temp_table), GFP_KERNEL);
	if (!drv->temp_table)
		return -ENOMEM;
	ret = device_property_read_u32_array(dev, property,
					   (u32 *)drv->temp_table, cells);
	if (ret || !sm5714_temp_table_valid(drv->temp_table, drv->temp_points))
		return dev_err_probe(dev, -EINVAL, "invalid battery temperature points\n");
	drv->battery_temp = devm_iio_channel_get(dev, "battery-temperature");
	if (IS_ERR(drv->battery_temp))
		return dev_err_probe(dev, PTR_ERR(drv->battery_temp),
				     "battery thermistor channel unavailable\n");
	return 0;
}

static int sm5714_fg_probe(struct i2c_client *i2c)
{
	struct power_supply_config fg_cfg = { };
	struct sm5714_fg *drv;
	struct device *hwmon;
	int uv, ua, soc, ret;

	drv = devm_kzalloc(&i2c->dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;
	drv->i2c = i2c;
	mutex_init(&drv->lock);
	i2c_set_clientdata(i2c, drv);

	ret = sm5714_fg_get_temperature_channel(drv);
	if (ret)
		return ret;

	fg_cfg.drv_data = drv;
	fg_cfg.fwnode = dev_fwnode(&i2c->dev);

	sm5714_fg_get_battery_info(drv);

	drv->psy = devm_power_supply_register(&i2c->dev, &sm5714_fg_desc, &fg_cfg);
	if (IS_ERR(drv->psy))
		return dev_err_probe(&i2c->dev, PTR_ERR(drv->psy),
				     "failed to register power supply\n");

	hwmon = devm_hwmon_device_register_with_info(&i2c->dev,
							     "sm5714_gauge_sensor",
							     drv, &sm5714_hwmon_chip,
							     NULL);
	if (IS_ERR(hwmon))
		return dev_err_probe(&i2c->dev, PTR_ERR(hwmon),
				     "failed to register gauge sensor\n");

	if (!sm5714_fg_vbat(drv, SM5714_FG_ADDR_SRAM_VBAT, &uv) &&
	    !sm5714_fg_current(drv, SM5714_FG_ADDR_SRAM_CURRENT, &ua) &&
	    !sm5714_fg_soc_permille(drv, &soc))
		dev_info(&i2c->dev, "%d uV, %d uA, %d.%d %%, design %d uAh\n",
			 uv, ua, soc / 10, soc % 10, drv->charge_full_design_uah);

	return 0;
}

static const struct i2c_device_id sm5714_i2c_ids[] = {
	{ "sm5714-fg" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5714_i2c_ids);

static const struct of_device_id sm5714_of_match_table[] = {
	{ .compatible = "siliconmitus,sm5714-fg", },
	{ },
};
MODULE_DEVICE_TABLE(of, sm5714_of_match_table);

static struct i2c_driver sm5714_fg_driver = {
	.driver = {
		.name = "sm5714-fg",
		.of_match_table = sm5714_of_match_table,
	},
	.probe	= sm5714_fg_probe,
	.id_table = sm5714_i2c_ids,
};
module_i2c_driver(sm5714_fg_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5714 fuel gauge");
MODULE_AUTHOR("map220v <map220v300@gmail.com>");
MODULE_LICENSE("GPL");
