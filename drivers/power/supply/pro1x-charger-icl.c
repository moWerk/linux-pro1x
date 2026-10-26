// SPDX-License-Identifier: GPL-2.0-only
/*
 * USB input current limit for the PMI632 "smb5" charger (F(x)tec Pro1X).
 *
 * There is no mainline PMI632 charger driver. The hardware charges the
 * battery on its own, but its input current limit comes from battery-charger
 * detection (APSD) and stays at the USB default of 500 mA unless software
 * raises it, which Android's smb5 driver does for dedicated chargers and for
 * Type-C sources that advertise 1.5/3 A. This driver does the same, and only
 * that: it never lowers anything and never touches the charge current or
 * voltage settings.
 *
 * Register names and layout follow the vendor smb5 headers.
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define ICL_MAX_STATUS		0x106	/* DCDC base + 0x06 (relative to 0x1000) */
#define CHGR_STATUS_1		0x006
#define  CHGR_STATE_MASK	GENMASK(2, 0)
#define  CHGR_STATE_TERMINATED	5
#define  CHGR_STATE_DISABLED	7
#define CHGR_ENABLE_CMD		0x042
#define  CHGR_ENABLE		BIT(0)
#define WDOG_PET		0x643	/* MISC base 0x600 + 0x43 */
#define  WDOG_PET_BIT		BIT(0)
#define WD_CFG			0x651
#define SNARL_BARK_BITE_CFG	0x653
#define DCDC_ICL_STATUS		0x107
#define POWER_PATH_STATUS	0x10b
#define  USE_USBIN		BIT(4)
#define APSD_RESULT_STATUS	0x308
#define CMD_APSD		0x341
#define  APSD_RERUN		BIT(0)
#define  APSD_DCP		BIT(3)
#define  APSD_CDP		BIT(2)
#define  APSD_QC2		BIT(5)
#define  APSD_QC3		BIT(6)
#define CMD_ICL_OVERRIDE	0x342
#define  ICL_OVERRIDE		BIT(0)
#define USBIN_ICL_OPTIONS	0x366
#define  USB51_MODE		BIT(1)
#define  USBIN_MODE_CHG		BIT(0)
#define USBIN_CURRENT_LIMIT_CFG	0x370
#define TYPE_C_SNK_STATUS	0x506
#define  SNK_RP_1P5		(BIT(2) | BIT(5))
#define  SNK_RP_3P0		(BIT(1) | BIT(4))

#define ICL_STEP_UA		50000
#define POLL_MS			2000

static unsigned int max_icl_ma = 1500;
module_param(max_icl_ma, uint, 0644);
MODULE_PARM_DESC(max_icl_ma, "Highest USB input current limit to set in mA (0 = do nothing)");

static unsigned int min_icl_ma;
module_param(min_icl_ma, uint, 0644);
MODULE_PARM_DESC(min_icl_ma, "Raise the input limit to at least this (mA) on any source, even one detected as plain USB (0 = off). The chip's AICL still backs off if the source sags. Never exceeds max_icl_ma.");

static bool pet_wdog = true;
module_param(pet_wdog, bool, 0644);
MODULE_PARM_DESC(pet_wdog, "Pet the charger watchdog while USB is present, and re-enable charging if it already bit");

static bool awake_on_host = true;
module_param(awake_on_host, bool, 0644);

/*
 * Whether charging keeps the system awake (below); off, the phone may sleep
 * while it charges, and a charge limit is checked at the next wake.  Set
 * from config.scm (charging-awake?) by the pro1x-charge-limit service.
 */
static bool awake_charging = true;
module_param(awake_charging, bool, 0644);
MODULE_PARM_DESC(awake_charging, "Stay awake while charging (default on)");
MODULE_PARM_DESC(awake_on_host, "Stay awake while plugged into anything but a dedicated charger, so the USB gadget (developer mode, MTP) stays reachable");

struct pro1x_chg {
	struct device *dev;
	struct regmap *map;
	u32 base;
	struct delayed_work work;
	unsigned int applied_ma;	/* what this plug-in already got */
	bool present;
	bool recovered;
	unsigned int polls_in;	/* polls since this plug-in */
	bool apsd_rerun;	/* charger detection re-run once for this plug-in */
	bool user_disabled;	/* charging switched off through charging_enabled */
	bool awake;		/* holding the system awake while charging */
	struct power_supply *psy;	/* "usb": cable state for usb-moded and mce */
	struct power_supply_desc psy_desc;
	int last_state;
	unsigned int last_apsd, last_snk, last_icl;
};

static int rd(struct pro1x_chg *c, unsigned int off, unsigned int *val)
{
	return regmap_read(c->map, c->base + off, val);
}

static unsigned int icl_ma(struct pro1x_chg *c)
{
	unsigned int v = 0;

	if (rd(c, DCDC_ICL_STATUS, &v))
		return 0;

	return v * ICL_STEP_UA / 1000;
}

static unsigned int wanted_ma(unsigned int apsd, unsigned int snk)
{
	unsigned int ma = 0;

	if (apsd & (APSD_DCP | APSD_CDP | APSD_QC2 | APSD_QC3))
		ma = 1500;
	if (snk & (SNK_RP_1P5 | SNK_RP_3P0))
		ma = 1500;

	if (min_icl_ma)
		ma = max(ma, min_icl_ma);

	return min(ma, max_icl_ma);
}

static void pro1x_chg_apply(struct pro1x_chg *c, unsigned int ma)
{
	unsigned int before = icl_ma(c), after;

	regmap_write(c->map, c->base + USBIN_CURRENT_LIMIT_CFG,
		     ma * 1000 / ICL_STEP_UA);
	/* Take the limit from the register above, not the USB 100/500 mA logic. */
	regmap_update_bits(c->map, c->base + USBIN_ICL_OPTIONS,
			   USB51_MODE | USBIN_MODE_CHG, USBIN_MODE_CHG);
	regmap_update_bits(c->map, c->base + CMD_ICL_OVERRIDE,
			   ICL_OVERRIDE, ICL_OVERRIDE);
	msleep(200);
	after = icl_ma(c);

	dev_info(c->dev, "input current limit %u mA -> requested %u mA, now %u mA\n",
		 before, ma, after);
}

/*
 * The charger keeps charging while the system sleeps, but the battery driver only polls
 * while awake, so mce would see the charge limit only after the next wake-up, well past
 * it. Stay awake while charging; once mce stops charging at the limit (or the charge
 * terminates, or the cable goes) the system may sleep again. This also keeps the
 * watchdog petted.
 */
static void pro1x_chg_set_awake(struct pro1x_chg *c, bool awake)
{
	if (awake == c->awake)
		return;
	c->awake = awake;
	if (awake)
		pm_stay_awake(c->dev);
	else
		pm_relax(c->dev);
	dev_dbg(c->dev, "%s\n", awake ? "staying awake" : "may sleep");
}

/*
 * A sleeping phone does not answer its USB host: the gadget cannot wake the system on
 * host traffic. Like the downstream dwc3-msm driver, stay awake while plugged into a
 * host or hub port; on a wall charger (DCP, QC) only while charging.
 */
static bool pro1x_chg_want_awake(struct pro1x_chg *c)
{
	if (!c->present)
		return false;
	if (awake_on_host && c->psy_desc.type != POWER_SUPPLY_TYPE_USB_DCP)
		return true;
	return awake_charging && !c->user_disabled &&
	       c->last_state != CHGR_STATE_TERMINATED;
}

static const enum power_supply_property pro1x_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static int pro1x_usb_get_property(struct power_supply *psy, enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct pro1x_chg *c = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	val->intval = c->present;
	return 0;
}

/*
 * usb-moded tells a PC from a wall charger by the supply type (USB, USB_DCP, USB_CDP), so
 * the type follows the charger detection (APSD) of the current plug-in.
 */
static void pro1x_usb_update(struct pro1x_chg *c, bool was_present, unsigned int apsd)
{
	enum power_supply_type t = POWER_SUPPLY_TYPE_USB;

	if (!c->psy)
		return;
	if (c->present && (apsd & (APSD_DCP | APSD_QC2 | APSD_QC3)))
		t = POWER_SUPPLY_TYPE_USB_DCP;
	else if (c->present && (apsd & APSD_CDP))
		t = POWER_SUPPLY_TYPE_USB_CDP;
	if (was_present != c->present || t != c->psy_desc.type) {
		c->psy_desc.type = t;
		/*
		 * On an unplug the battery reports Discharging first: mce counts the
		 * charger as connected while the battery still says Charging, and
		 * usb-moded reacts to this supply at once, so with the battery's event
		 * second lipstick briefly saw "charging, no USB mode" and announced
		 * charging on the unplug. Both events go out from work items, so give
		 * the battery's a head start (this runs in the poll work anyway).
		 */
		if (was_present && !c->present) {
			struct power_supply *bat = power_supply_get_by_name("battery");

			if (bat) {
				power_supply_external_power_changed(bat);
				power_supply_put(bat);
				msleep(30);
			}
		}
		power_supply_changed(c->psy);
	}
}

static void pro1x_chg_work(struct work_struct *w)
{
	struct pro1x_chg *c = container_of(to_delayed_work(w), struct pro1x_chg, work);
	unsigned int pp = 0, apsd = 0, snk = 0, want, icl;
	bool was_present = c->present;

	if (rd(c, POWER_PATH_STATUS, &pp))
		goto out;

	if (!(pp & USE_USBIN)) {
		if (c->present)
			dev_dbg(c->dev, "input removed\n");
		c->present = false;
		pro1x_usb_update(c, was_present, 0);
		c->applied_ma = 0;
		c->recovered = false;
		c->polls_in = 0;
		c->apsd_rerun = false;
		c->last_state = -1;
		pro1x_chg_set_awake(c, false);
		goto out;
	}

	rd(c, APSD_RESULT_STATUS, &apsd);
	rd(c, TYPE_C_SNK_STATUS, &snk);
	icl = icl_ma(c);
	apsd &= 0x7f;

	if (!c->present || apsd != c->last_apsd || snk != c->last_snk || icl != c->last_icl)
		dev_info(c->dev, "input in: apsd 0x%02x, typec-snk 0x%02x, limit %u mA\n",
			 apsd, snk, icl);
	c->present = true;
	/*
	 * Some hub ports present a charger at power-on and only become a data port a
	 * moment later; detection then reads DCP or QC, usb-moded stays in charging mode
	 * and the gadget never comes up. Re-run the detection once, a few seconds after
	 * the plug-in (as downstream smb5 does when required): a wall charger reads the
	 * same again.
	 */
	if (c->polls_in < 2)
		c->polls_in++;
	else if (!c->apsd_rerun && (apsd & (APSD_DCP | APSD_QC2 | APSD_QC3))) {
		c->apsd_rerun = true;
		regmap_write(c->map, c->base + CMD_APSD, APSD_RERUN);
		dev_info(c->dev, "detection read 0x%02x, re-running it once\n", apsd);
	}
	pro1x_usb_update(c, was_present, apsd);
	c->last_apsd = apsd;
	c->last_snk = snk;
	c->last_icl = icl;

	if (pet_wdog) {
		unsigned int st = 0, en = 0;

		/* Without this the charger watchdog shuts charging off a few minutes after plug-in. */
		regmap_write(c->map, c->base + WDOG_PET, WDOG_PET_BIT);

		if (!rd(c, CHGR_STATUS_1, &st)) {
			st &= CHGR_STATE_MASK;
			if (st != c->last_state)
				dev_info(c->dev, "charger state %u\n", st);
			c->last_state = st;
			rd(c, CHGR_ENABLE_CMD, &en);
			if (st == CHGR_STATE_DISABLED && (en & CHGR_ENABLE) && !c->recovered &&
			    !c->user_disabled) {
				c->recovered = true;
				regmap_update_bits(c->map, c->base + CHGR_ENABLE_CMD, CHGR_ENABLE, 0);
				msleep(50);
				regmap_update_bits(c->map, c->base + CHGR_ENABLE_CMD, CHGR_ENABLE, CHGR_ENABLE);
				dev_info(c->dev, "charging was disabled, toggled enable\n");
			}
		}
	}
	pro1x_chg_set_awake(c, pro1x_chg_want_awake(c));

	want = wanted_ma(apsd, snk);
	if (want > icl && want > c->applied_ma) {
		c->applied_ma = want;
		pro1x_chg_apply(c, want);
	}
out:
	schedule_delayed_work(&c->work, msecs_to_jiffies(POLL_MS));
}

/*
 * charging_enabled: 1 charges, 0 stops charging while the phone keeps running from USB.
 * mce writes it to hold a charge limit ([Charging] ControlPath in its config).
 */
static ssize_t charging_enabled_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	struct pro1x_chg *c = dev_get_drvdata(dev);
	unsigned int en = 0;
	int ret;

	ret = rd(c, CHGR_ENABLE_CMD, &en);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", !!(en & CHGR_ENABLE));
}

static ssize_t charging_enabled_store(struct device *dev, struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct pro1x_chg *c = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	c->user_disabled = !on;
	ret = regmap_update_bits(c->map, c->base + CHGR_ENABLE_CMD, CHGR_ENABLE,
				 on ? CHGR_ENABLE : 0);
	if (ret)
		return ret;
	dev_info(dev, "charging %s\n", on ? "enabled" : "disabled");
	if (!on)
		pro1x_chg_set_awake(c, pro1x_chg_want_awake(c));
	return count;
}
static DEVICE_ATTR_RW(charging_enabled);

static struct attribute *pro1x_chg_attrs[] = {
	&dev_attr_charging_enabled.attr,
	NULL
};
ATTRIBUTE_GROUPS(pro1x_chg);

static int pro1x_chg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pro1x_chg *c;
	unsigned int wd = 0, wd2 = 0;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;

	c->dev = dev;
	ret = of_property_read_u32(dev->of_node, "reg", &c->base);
	if (ret)
		return dev_err_probe(dev, ret, "no base address\n");

	c->map = dev_get_regmap(dev->parent, NULL);
	if (!c->map)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	rd(c, WD_CFG, &wd);
	rd(c, SNARL_BARK_BITE_CFG, &wd2);
	dev_info(dev, "watchdog cfg 0x%02x, snarl/bark/bite 0x%02x\n", wd, wd2);

	c->last_state = -1;
	c->psy_desc.name = "usb";
	c->psy_desc.type = POWER_SUPPLY_TYPE_USB;
	c->psy_desc.properties = pro1x_usb_props;
	c->psy_desc.num_properties = ARRAY_SIZE(pro1x_usb_props);
	c->psy_desc.get_property = pro1x_usb_get_property;
	{
		static char *supplied_to[] = { "battery" };
		struct power_supply_config cfg = {
			.drv_data = c,
			.supplied_to = supplied_to,
			.num_supplicants = ARRAY_SIZE(supplied_to),
		};

		c->psy = devm_power_supply_register(dev, &c->psy_desc, &cfg);
		if (IS_ERR(c->psy))
			return dev_err_probe(dev, PTR_ERR(c->psy), "usb power supply\n");
	}
	device_init_wakeup(dev, true);
	INIT_DELAYED_WORK(&c->work, pro1x_chg_work);
	platform_set_drvdata(pdev, c);
	schedule_delayed_work(&c->work, msecs_to_jiffies(POLL_MS));

	return 0;
}

static void pro1x_chg_remove(struct platform_device *pdev)
{
	struct pro1x_chg *c = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&c->work);
	pro1x_chg_set_awake(c, false);
	device_init_wakeup(&pdev->dev, false);
	if (c->user_disabled)
		regmap_update_bits(c->map, c->base + CHGR_ENABLE_CMD, CHGR_ENABLE, CHGR_ENABLE);
}

static const struct of_device_id pro1x_chg_of_match[] = {
	{ .compatible = "fxtec,pro1x-charger-icl" },
	{ }
};
MODULE_DEVICE_TABLE(of, pro1x_chg_of_match);

static struct platform_driver pro1x_chg_driver = {
	.driver = {
		.name = "pro1x-charger-icl",
		.of_match_table = pro1x_chg_of_match,
		.dev_groups = pro1x_chg_groups,
	},
	.probe = pro1x_chg_probe,
	.remove = pro1x_chg_remove,
};
module_platform_driver(pro1x_chg_driver);

MODULE_DESCRIPTION("PMI632 USB input current limit (F(x)tec Pro1X)");
MODULE_LICENSE("GPL");
