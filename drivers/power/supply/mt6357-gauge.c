// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fuel gauge of the MediaTek MT6357 PMIC
 *
 * The PMIC measures the current of the battery and adds it up in a coulomb
 * counter. The first estimate of the charge comes from the voltage of the
 * battery, and the counter follows it from there. While the current is low the
 * voltage is a good estimate again, and slowly corrects the charge.
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define FGADC_CON1_READ_PRE		BIT(0)
#define FGADC_CON1_CLEAR		BIT(3)
#define FGADC_CON1_LATCHED		BIT(15)

/* These values are for a sense resistor of 10 mOhm */
#define GAUGE_CURRENT_NA		314331
#define GAUGE_CHARGE_NAH		11176
#define GAUGE_CHARGE_SHIFT		11
#define GAUGE_CHARGE_SIGN_BIT		20

#define GAUGE_VBAT_FULL_MV		5400
#define GAUGE_VBAT_BITS			15

#define GAUGE_PERIOD_MS			10000
#define GAUGE_FIRST_SAMPLES		8
#define GAUGE_LOW_CURRENT_UA		300000
#define GAUGE_CORRECTION_STEPS		360	/* one hour */

struct mt6357_gauge {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *vbat;
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct delayed_work work;
	struct mutex lock;	/* protects the latch and the fields below */
	int voltage_uv;
	int current_ua;
	int counter;
	int charge_uah;
	int empty_uah;
	int full_uah;
	int capacity;
	int status;
	bool ready;
};

/* The registers only change while they are not latched */
static int mt6357_gauge_latch(struct mt6357_gauge *gauge)
{
	unsigned int val;
	int ret;

	ret = regmap_set_bits(gauge->regmap, MT6357_FGADC_CON1, FGADC_CON1_READ_PRE);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(gauge->regmap, MT6357_FGADC_CON1, val,
					val & FGADC_CON1_LATCHED, 100, 100000);
}

static int mt6357_gauge_unlatch(struct mt6357_gauge *gauge)
{
	unsigned int val;
	int ret;

	regmap_set_bits(gauge->regmap, MT6357_FGADC_CON1, FGADC_CON1_CLEAR);
	regmap_clear_bits(gauge->regmap, MT6357_FGADC_CON1, FGADC_CON1_READ_PRE);
	ret = regmap_read_poll_timeout(gauge->regmap, MT6357_FGADC_CON1, val,
				       !(val & FGADC_CON1_LATCHED), 100, 100000);
	regmap_clear_bits(gauge->regmap, MT6357_FGADC_CON1, FGADC_CON1_CLEAR);

	return ret;
}

static int mt6357_gauge_read(struct mt6357_gauge *gauge, int *current_ua, int *counter)
{
	unsigned int cur, lo, hi;
	int ret, err;

	ret = mt6357_gauge_latch(gauge);
	if (!ret)
		ret = regmap_read(gauge->regmap, MT6357_FGADC_CUR_CON0, &cur);
	if (!ret)
		ret = regmap_read(gauge->regmap, MT6357_FGADC_CAR_CON0, &lo);
	if (!ret)
		ret = regmap_read(gauge->regmap, MT6357_FGADC_CAR_CON1, &hi);
	err = mt6357_gauge_unlatch(gauge);
	if (ret)
		return ret;
	if (err)
		return err;

	/* Both are positive while the battery charges */
	*current_ua = div_s64((s64)(s16)cur * GAUGE_CURRENT_NA, 1000);
	*counter = sign_extend32((hi << 16 | lo) >> GAUGE_CHARGE_SHIFT,
				 GAUGE_CHARGE_SIGN_BIT);
	return 0;
}

static int mt6357_gauge_read_voltage(struct mt6357_gauge *gauge, int *voltage_uv)
{
	int raw, ret;

	ret = iio_read_channel_raw(gauge->vbat, &raw);
	if (ret < 0)
		return ret;

	*voltage_uv = ((s64)raw * GAUGE_VBAT_FULL_MV * 1000) >> GAUGE_VBAT_BITS;
	return 0;
}

static int mt6357_gauge_ocv_to_charge(struct mt6357_gauge *gauge, int ocv_uv)
{
	int percent = power_supply_ocv2cap_simple(gauge->info->ocv_table[0],
						  gauge->info->ocv_table_size[0], ocv_uv);

	return gauge->info->charge_full_design_uah / 100 * percent;
}

/* The charge that the voltage shows, without the drop in the battery */
static int mt6357_gauge_estimate(struct mt6357_gauge *gauge, int voltage_uv, int current_ua)
{
	int drop = div_s64((s64)current_ua * gauge->info->factory_internal_resistance_uohm,
			   1000000);

	return mt6357_gauge_ocv_to_charge(gauge, voltage_uv - drop);
}

static int mt6357_gauge_first_estimate(struct mt6357_gauge *gauge)
{
	int i, ret, voltage, current_ua;
	s64 voltage_sum = 0, current_sum = 0;

	for (i = 0; i < GAUGE_FIRST_SAMPLES; i++) {
		ret = mt6357_gauge_read_voltage(gauge, &voltage);
		if (ret)
			return ret;
		ret = mt6357_gauge_read(gauge, &current_ua, &gauge->counter);
		if (ret)
			return ret;
		voltage_sum += voltage;
		current_sum += current_ua;
		msleep(50);
	}

	gauge->voltage_uv = div_s64(voltage_sum, GAUGE_FIRST_SAMPLES);
	gauge->current_ua = div_s64(current_sum, GAUGE_FIRST_SAMPLES);
	gauge->charge_uah = mt6357_gauge_estimate(gauge, gauge->voltage_uv, gauge->current_ua);

	return 0;
}

static int mt6357_gauge_charger_status(struct mt6357_gauge *gauge)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property_from_supplier(gauge->psy, POWER_SUPPLY_PROP_STATUS, &val);
	if (ret)
		return gauge->current_ua > 0 ? POWER_SUPPLY_STATUS_CHARGING :
					       POWER_SUPPLY_STATUS_DISCHARGING;

	return val.intval;
}

static void mt6357_gauge_set_capacity(struct mt6357_gauge *gauge)
{
	int range = gauge->full_uah - gauge->empty_uah;

	gauge->charge_uah = clamp(gauge->charge_uah, gauge->empty_uah, gauge->full_uah);
	gauge->capacity = DIV_ROUND_CLOSEST_ULL((u64)(gauge->charge_uah - gauge->empty_uah) * 100,
						range);
	/* Only the charger knows when the battery is full */
	if (gauge->status == POWER_SUPPLY_STATUS_CHARGING)
		gauge->capacity = min(gauge->capacity, 99);
}

static void mt6357_gauge_work(struct work_struct *work)
{
	struct mt6357_gauge *gauge = container_of(to_delayed_work(work),
						  struct mt6357_gauge, work);
	int status, counter, voltage, current_ua, estimate, old_status, old_capacity, ret;
	bool changed = false;

	scoped_guard(mutex, &gauge->lock) {
		/* The charger may call before the end of the probe */
		if (!gauge->ready)
			return;

		status = mt6357_gauge_charger_status(gauge);
		ret = mt6357_gauge_read_voltage(gauge, &voltage);
		if (!ret)
			ret = mt6357_gauge_read(gauge, &current_ua, &counter);
		if (ret) {
			dev_warn_ratelimited(gauge->dev, "Failed to read the battery: %d\n", ret);
			break;
		}

		old_status = gauge->status;
		old_capacity = gauge->capacity;

		gauge->charge_uah += div_s64((s64)sign_extend32(counter - gauge->counter,
								GAUGE_CHARGE_SIGN_BIT) *
					     GAUGE_CHARGE_NAH, 1000);
		gauge->counter = counter;
		gauge->voltage_uv = voltage;
		gauge->current_ua = current_ua;
		gauge->status = status;

		estimate = mt6357_gauge_estimate(gauge, voltage, current_ua);
		if (status == POWER_SUPPLY_STATUS_FULL)
			gauge->charge_uah = gauge->full_uah;
		else if (estimate <= gauge->empty_uah)
			gauge->charge_uah = gauge->empty_uah;
		else if (abs(current_ua) < GAUGE_LOW_CURRENT_UA)
			gauge->charge_uah += (estimate - gauge->charge_uah) /
					     GAUGE_CORRECTION_STEPS;

		mt6357_gauge_set_capacity(gauge);
		changed = gauge->status != old_status || gauge->capacity != old_capacity;
	}

	if (changed)
		power_supply_changed(gauge->psy);

	schedule_delayed_work(&gauge->work, msecs_to_jiffies(GAUGE_PERIOD_MS));
}

static void mt6357_gauge_external_power_changed(struct power_supply *psy)
{
	struct mt6357_gauge *gauge = power_supply_get_drvdata(psy);

	mod_delayed_work(system_wq, &gauge->work, 0);
}

static int mt6357_gauge_get_property(struct power_supply *psy, enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct mt6357_gauge *gauge = power_supply_get_drvdata(psy);
	int counter;

	guard(mutex)(&gauge->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = gauge->status;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = gauge->capacity;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = gauge->charge_uah - gauge->empty_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = gauge->full_uah - gauge->empty_uah;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6357_gauge_read_voltage(gauge, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6357_gauge_read(gauge, &val->intval, &counter);
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property mt6357_gauge_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static const struct power_supply_desc mt6357_gauge_desc = {
	.name = "mt6357-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6357_gauge_props,
	.num_properties = ARRAY_SIZE(mt6357_gauge_props),
	.get_property = mt6357_gauge_get_property,
	.external_power_changed = mt6357_gauge_external_power_changed,
	.no_thermal = true,
};

static void mt6357_gauge_stop_work(void *data)
{
	struct mt6357_gauge *gauge = data;

	disable_delayed_work_sync(&gauge->work);
}

static int mt6357_gauge_probe(struct platform_device *pdev)
{
	struct mt6397_chip *pmic = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config cfg = {};
	struct device *dev = &pdev->dev;
	struct power_supply_battery_info *info;
	struct mt6357_gauge *gauge;
	int ret;

	gauge = devm_kzalloc(dev, sizeof(*gauge), GFP_KERNEL);
	if (!gauge)
		return -ENOMEM;

	gauge->dev = dev;
	gauge->regmap = pmic->regmap;
	gauge->status = POWER_SUPPLY_STATUS_UNKNOWN;

	ret = devm_mutex_init(dev, &gauge->lock);
	if (ret)
		return ret;

	gauge->vbat = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(gauge->vbat))
		return dev_err_probe(dev, PTR_ERR(gauge->vbat), "Failed to get the ADC channel\n");

	INIT_DELAYED_WORK(&gauge->work, mt6357_gauge_work);

	mutex_lock(&gauge->lock);
	cfg.drv_data = gauge;
	cfg.fwnode = dev_fwnode(dev);
	gauge->psy = devm_power_supply_register(dev, &mt6357_gauge_desc, &cfg);
	if (IS_ERR(gauge->psy)) {
		ret = dev_err_probe(dev, PTR_ERR(gauge->psy), "Failed to register the battery\n");
		goto unlock;
	}

	/* The work uses the battery, so it must stop first */
	ret = devm_add_action(dev, mt6357_gauge_stop_work, gauge);
	if (ret) {
		mutex_unlock(&gauge->lock);
		disable_delayed_work_sync(&gauge->work);
		return ret;
	}

	info = gauge->psy->battery_info;
	gauge->info = info;

	if (!info || !info->ocv_table[0] || info->charge_full_design_uah <= 0 ||
	    info->voltage_min_design_uv <= 0 || info->constant_charge_voltage_max_uv <= 0 ||
	    info->factory_internal_resistance_uohm < 0) {
		ret = dev_err_probe(dev, -EINVAL, "The battery info is not complete\n");
		goto unlock;
	}

	/* The charger may stop below the maximum voltage of the battery */
	gauge->empty_uah = mt6357_gauge_ocv_to_charge(gauge, info->voltage_min_design_uv);
	gauge->full_uah = mt6357_gauge_ocv_to_charge(gauge, info->constant_charge_voltage_max_uv);
	if (gauge->full_uah <= gauge->empty_uah) {
		ret = dev_err_probe(dev, -EINVAL, "The battery voltages are not valid\n");
		goto unlock;
	}

	ret = mt6357_gauge_first_estimate(gauge);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to read the battery\n");
		goto unlock;
	}
	mt6357_gauge_set_capacity(gauge);
	dev_info(dev, "Battery at %d%%, %d uV, %d uA\n", gauge->capacity, gauge->voltage_uv,
		 gauge->current_ua);
	gauge->ready = true;

unlock:
	mutex_unlock(&gauge->lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, gauge);
	mod_delayed_work(system_wq, &gauge->work, 0);

	return 0;
}

static int mt6357_gauge_resume(struct device *dev)
{
	struct mt6357_gauge *gauge = dev_get_drvdata(dev);

	mod_delayed_work(system_wq, &gauge->work, 0);
	return 0;
}

static int mt6357_gauge_suspend(struct device *dev)
{
	struct mt6357_gauge *gauge = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&gauge->work);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6357_gauge_pm_ops, mt6357_gauge_suspend, mt6357_gauge_resume);

static const struct of_device_id mt6357_gauge_of_match[] = {
	{ .compatible = "mediatek,mt6357-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_gauge_of_match);

static struct platform_driver mt6357_gauge_driver = {
	.probe = mt6357_gauge_probe,
	.driver = {
		.name = "mt6357-gauge",
		.of_match_table = mt6357_gauge_of_match,
		.pm = pm_sleep_ptr(&mt6357_gauge_pm_ops),
	},
};
module_platform_driver(mt6357_gauge_driver);

MODULE_DESCRIPTION("Fuel gauge of the MediaTek MT6357 PMIC");
MODULE_LICENSE("GPL");
