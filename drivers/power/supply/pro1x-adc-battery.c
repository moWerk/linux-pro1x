// SPDX-License-Identifier: GPL-2.0
/*
 * Battery state of charge for the F(x)tec Pro1X (PMI632).
 *
 * There is no mainline driver for the PMI632 "QG" fuel gauge. The gauge hardware
 * still measures: this driver reads the battery CURRENT from it (burst-averaged,
 * same registers and scale factors as the downstream qpnp-qg driver) and the
 * battery voltage through the PMIC ADC (IIO), and derives the open-circuit voltage
 *
 *	OCV = V + I * ESR		(I positive while discharging)
 *
 * which is looked up in the ocv-capacity table of the monitored simple-battery
 * node. Without the current compensation the voltage sag under load (about 0.1 V
 * at 0.5 A on a worn cell) reads as lost capacity that comes back when the load
 * goes away. The ESR is learned at run time from how the voltage follows the
 * current (esr_learn) and can be set by hand (esr_mohm).
 *
 * The OCV estimate is only trusted at low current. The percentage itself is
 * charge counting: the current is integrated over time, so it moves with the
 * energy flow only (down while discharging, up while charging; while charging the
 * voltage carries polarisation on top of the IR drop and reads far too high). The
 * OCV estimate pulls the count towards it slowly whenever the current is small,
 * and sets it outright after a long gap (suspend). Full is detected from the
 * charger voltage.
 */
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

#define POLL_MS			5000
#define ANCHOR_POLLS		24	/* OCV pulls the charge count with a 2 minute time constant */
#define ANCHOR_MAX_UA_DISCH	400000	/* ... when the discharge current is below this */
#define ANCHOR_MAX_UA_CHG	200000	/* ... or the charge current is below this */
#define ANCHOR_POLLS_LOAD	96	/* above that, up to ANCHOR_LOAD_MAX_UA: a slower pull (8 minutes) */
#define ANCHOR_LOAD_MAX_UA	1500000	/* (the idle current with the screen on is already 400-500 mA) */
#define REANCHOR_RETRY_POLLS	36	/* after a long sleep keep trying to re-anchor for this long */
#define GAP_MS			(3 * POLL_MS)	/* longer than this between polls: suspended */
#define LONG_GAP_MS		120000	/* only a sleep this long resets the filters / re-anchors */
#define GAP_REANCHOR_MAX_UA	600000	/* hard re-anchor after a gap if the current is below this */
#define CHG_EFFICIENCY_PCT	97
#define GAP_MAX_CHARGE_MS	(12 * 3600 * 1000LL)	/* longest suspend credited with charge */
#define RATCHET_RELEASE		3	/* % the estimate may be off before the reading follows it back */
#define NOTIFY_MIN_MS		30000	/* every power_supply_changed() is a wake-up event */
#define PLUG_FOLLOW_MS		2000	/* re-read this soon after a plug change: the charge current ramps up */
#define RELAX_MS		(20 * 60 * 1000)	/* after charging: the voltage still carries polarisation */
#define DEFAULT_FULL_UAH	3150000
#define LEARN_POLLS		6
#define WIN			24	/* regression window: 2 minutes of samples */

/* Gauge registers, offsets from the node's reg (0x4800 on PMI632) */
#define QG_PERPH_SUBTYPE	0x05
#define QG_SUBTYPE_IBAT_5A	0x03
#define QG_DATA_CTL2		0x42
#define BURST_AVG_HOLD_FOR_READ	BIT(0)
#define QG_LAST_BURST_AVG_I	0xc6
#define QG_I_RESET		0x8000
#define QG_STATUS2		0x09
#define  QG_GOOD_OCV		BIT(1)
#define QG_S3_GOOD_OCV_V	0x74	/* rest voltage the gauge measured in sleep */
#define QG_V_NV_PER_LSB		194637
#define SLEEP_OCV_MIN_UV	3000000
#define SLEEP_OCV_MAX_UV	4500000

#define IRAW_NA_5A		152588	/* nA per LSB, 5 A current ADC */
#define IRAW_NA_10A		305176

#define USB_PRESENT_UV		4000000
#define CHARGING_MIN_UA		30000	/* net current into the battery to count as charging */
#define ESR_MIN_MOHM		50
#define ESR_MAX_MOHM		400

/* Internal resistance in milliohm. Starts here, updated by the learning unless disabled. */
static unsigned int esr_mohm = 150;
module_param(esr_mohm, uint, 0644);
MODULE_PARM_DESC(esr_mohm, "Battery internal resistance used for the load compensation (mOhm)");

static bool esr_learn = true;
module_param(esr_learn, bool, 0644);
MODULE_PARM_DESC(esr_learn, "Learn esr_mohm from voltage vs current (set 0 to keep a hand-set value)");

static bool use_sleep_ocv = true;
module_param(use_sleep_ocv, bool, 0644);
MODULE_PARM_DESC(use_sleep_ocv, "Set the charge count from the gauge's sleep OCV when it has a new one");

static bool debug;
module_param(debug, bool, 0644);
MODULE_PARM_DESC(debug, "Log every poll: voltage, current, ESR, OCV, estimate");

struct adc_battery {
	struct device *dev;
	bool ready;		/* work initialised: external_power_changed may queue it */
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct iio_channel *vbat;
	struct iio_channel *usbin;
	struct regmap *map;
	u32 base;
	s64 i_scale_na;
	struct delayed_work work;
	struct mutex lock;
	u32 full_uv;

	/* filtered values, positive current = discharging */
	bool filt_valid;
	int v_f, i_f;
	int ocv_uv;
	int win_v[WIN], win_i[WIN];	/* mV, mA */
	int win_n, win_pos;

	s64 q_uah;		/* charge count */
	s64 q_full_uah;
	bool have_q;
	ktime_t last_t;
	bool have_t;
	bool notify_pending;
	bool status_changed;	/* the last update changed the status: notify at once */
	unsigned int plug_follow;	/* after a plug change: 1 poll now, 2 the follow-up; raw current decides */
	unsigned int reanchor_left;	/* polls left to re-anchor after a long sleep */
	ktime_t last_chg_t;	/* last poll with the battery charging */
	bool had_chg;
	unsigned long last_notify;
	u16 sleep_ocv_raw;	/* last S3 good OCV seen, to use each one once */

	int cap;		/* reported (%), -1 until the first sample */
	int status;
	unsigned int ticks;
};

/* IIO "processed" values of the SPMI ADC are in micro-units for voltages. */
static int adc_read_uv(struct iio_channel *chan, int *uv)
{
	int ret = iio_read_channel_processed_scale(chan, uv, 1);

	return ret < 0 ? ret : 0;
}

#define BURST		8
#define BURST_PICK	5	/* of 8, ascending: ignores the lowest (sagging) samples */

static int adc_battery_read_vbat(struct adc_battery *b, int *vbat)
{
	int v[BURST], ret, i, j, t;

	for (i = 0; i < BURST; i++) {
		ret = adc_read_uv(b->vbat, &v[i]);
		if (ret)
			return ret;
		if (i < BURST - 1)
			usleep_range(5000, 8000);
	}
	/* insertion sort, ascending */
	for (i = 1; i < BURST; i++)
		for (j = i; j > 0 && v[j - 1] > v[j]; j--) {
			t = v[j]; v[j] = v[j - 1]; v[j - 1] = t;
		}
	*vbat = v[BURST_PICK];
	return 0;
}

/* Battery current in uA from the gauge, positive while discharging. */
static int adc_battery_read_ibat(struct adc_battery *b, int *ibat_ua)
{
	u8 raw[2];
	int ret, ret2;
	u16 u;

	/* Freeze the burst average while both bytes are read (as downstream does). */
	ret = regmap_update_bits(b->map, b->base + QG_DATA_CTL2,
				 BURST_AVG_HOLD_FOR_READ, BURST_AVG_HOLD_FOR_READ);
	if (ret)
		return ret;
	ret = regmap_bulk_read(b->map, b->base + QG_LAST_BURST_AVG_I, raw, sizeof(raw));
	ret2 = regmap_update_bits(b->map, b->base + QG_DATA_CTL2, BURST_AVG_HOLD_FOR_READ, 0);
	if (ret)
		return ret;
	if (ret2)
		return ret2;

	u = get_unaligned_le16(raw);
	if (u == QG_I_RESET)	/* FIFO reset value: no valid sample yet */
		return -EAGAIN;
	*ibat_ua = div_s64((s64)(s16)u * b->i_scale_na, 1000);
	return 0;
}

/*
 * The gauge measures the open-circuit voltage itself while the system sleeps at low
 * current (its S3 state) and flags a good one in STATUS2, as downstream qpnp-qg reads it
 * from the good-OCV interrupt. A new value is a rest voltage without load or
 * polarisation, better than anything measured awake. Returns 0 and the voltage only for
 * a value not seen before.
 */
static int adc_battery_read_sleep_ocv(struct adc_battery *b, int *ocv_uv)
{
	unsigned int status;
	u8 raw[2];
	u16 u;
	int ret;

	ret = regmap_read(b->map, b->base + QG_STATUS2, &status);
	if (ret)
		return ret;
	if (!(status & QG_GOOD_OCV))
		return -ENODATA;
	ret = regmap_bulk_read(b->map, b->base + QG_S3_GOOD_OCV_V, raw, sizeof(raw));
	if (ret)
		return ret;
	u = get_unaligned_le16(raw);
	if (u == b->sleep_ocv_raw)
		return -ENODATA;
	b->sleep_ocv_raw = u;
	*ocv_uv = div_u64((u64)u * QG_V_NV_PER_LSB, 1000);
	if (*ocv_uv < SLEEP_OCV_MIN_UV || *ocv_uv > SLEEP_OCV_MAX_UV)
		return -ERANGE;
	return 0;
}

static int adc_battery_read_usb(struct adc_battery *b, bool *usb)
{
	int usbin, ret;

	/*
	 * The charger's "usb" supply knows at once; the USBIN voltage decays for a few
	 * seconds after an unplug and still read as present then.
	 */
	ret = b->psy ? power_supply_am_i_supplied(b->psy) : -ENODEV;
	if (ret >= 0) {
		*usb = ret > 0;
		return 0;
	}

	ret = adc_read_uv(b->usbin, &usbin);
	if (ret)
		return ret;
	*usb = usbin > USB_PRESENT_UV;
	return 0;
}

/* Learn the internal resistance: the voltage falls by ESR per ampere of extra current. */
static void adc_battery_learn_esr(struct adc_battery *b)
{
	s64 vm = 0, im = 0, cov = 0, var = 0, r;
	int i;

	if (!esr_learn || b->win_n < WIN)
		return;

	for (i = 0; i < WIN; i++) {
		vm += b->win_v[i];
		im += b->win_i[i];
	}
	vm = div_s64(vm, WIN);
	im = div_s64(im, WIN);
	for (i = 0; i < WIN; i++) {
		s64 dv = b->win_v[i] - vm, di = b->win_i[i] - im;

		cov += dv * di;
		var += di * di;
	}
	/* Needs a real spread of the current (std deviation >= 150 mA), else it is noise. */
	if (var < (s64)WIN * 150 * 150 || cov >= 0)
		return;

	r = div64_s64(-cov * 1000, var);	/* mV/mA = ohm, *1000 = mOhm */
	if (r < ESR_MIN_MOHM || r > ESR_MAX_MOHM)
		return;

	esr_mohm = (esr_mohm * 3 + (unsigned int)r) / 4;
	if (debug)
		dev_info(b->dev, "esr sample %lld mOhm -> %u mOhm\n", r, esr_mohm);
}

static int adc_battery_status(struct adc_battery *b, int vbat, bool usb, bool charging)
{
	if (!usb)
		return POWER_SUPPLY_STATUS_DISCHARGING;
	if (vbat >= b->full_uv)
		return POWER_SUPPLY_STATUS_FULL;
	/* USB in but no current into the battery: a charge limit holds, or input too weak */
	if (!charging)
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	return POWER_SUPPLY_STATUS_CHARGING;
}

static int adc_battery_cap_from_q(struct adc_battery *b)
{
	return clamp_t(int, div64_s64(b->q_uah * 100 + b->q_full_uah / 2, b->q_full_uah), 0, 100);
}

/* Returns true when the reported capacity or status changed. */
static bool adc_battery_update(struct adc_battery *b)
{
	int vbat, ibat, est, ocv, old_cap, old_status, max_anchor_ua, sleep_ocv = 0;
	bool have_sleep_ocv, sleep_anchored = false;
	s64 dq, est_q, dt_ms = 0, gap_ms = 0;
	int new_cap;
	ktime_t now;
	bool usb, charging, full, gap = false, long_gap = false, changed, relaxing;

	if (adc_battery_read_vbat(b, &vbat) || adc_battery_read_usb(b, &usb))
		return false;
	if (adc_battery_read_ibat(b, &ibat))
		return false;
	have_sleep_ocv = use_sleep_ocv && !adc_battery_read_sleep_ocv(b, &sleep_ocv);

	mutex_lock(&b->lock);
	old_cap = b->cap;
	old_status = b->status;

	/*
	 * Time since the last good poll; a gap means we were suspended. Short sleeps
	 * (the phone can wake every few seconds) only credit the charge current; only a
	 * long one resets the filters and lets the OCV set the count.
	 */
	now = ktime_get_boottime();	/* counts suspended time too */
	if (b->have_t) {
		dt_ms = ktime_to_ms(ktime_sub(now, b->last_t));
		if (dt_ms > GAP_MS) {
			gap = true;
			gap_ms = min_t(s64, dt_ms, GAP_MAX_CHARGE_MS);
			dt_ms = 0;
			if (gap_ms >= LONG_GAP_MS) {
				long_gap = true;
				b->reanchor_left = REANCHOR_RETRY_POLLS;
				b->filt_valid = false;
				b->win_n = 0;
				b->win_pos = 0;
			}
		}
	}
	b->last_t = now;
	b->have_t = true;

	if (!b->filt_valid) {
		b->v_f = vbat;
		b->i_f = ibat;
		b->filt_valid = true;
	} else {
		b->v_f += (vbat - b->v_f) / 3;
		b->i_f += (ibat - b->i_f) / 3;
	}

	b->win_v[b->win_pos] = vbat / 1000;
	b->win_i[b->win_pos] = ibat / 1000;
	b->win_pos = (b->win_pos + 1) % WIN;
	if (b->win_n < WIN)
		b->win_n++;
	b->ticks++;
	if (!usb && b->ticks % LEARN_POLLS == 0)
		adc_battery_learn_esr(b);

	ocv = b->v_f + (int)div_s64((s64)b->i_f * esr_mohm, 1000);
	b->ocv_uv = ocv;
	est = power_supply_batinfo_ocv2cap(b->info, ocv, 25);
	if (est < 0) {
		mutex_unlock(&b->lock);
		return false;
	}
	est = clamp(est, 0, 100);
	est_q = div_s64((s64)est * b->q_full_uah, 100);
	/* Right after a plug change the filter lags: the raw current decides as well. */
	charging = usb && (b->i_f < -CHARGING_MIN_UA ||
			   (b->plug_follow && ibat < -CHARGING_MIN_UA));
	full = usb && b->v_f >= (int)b->full_uv;

	/*
	 * For a while after charging, even briefly, the battery voltage stays raised by
	 * charge polarisation and the OCV estimate reads high: a 30 s charge before a
	 * sleep lifted it by about 12 %. That holds with the charger still in, too, when
	 * a charge limit stops charging: near zero current the OCV anchor ran each poll
	 * and took the reading from 84 to 98 % in five minutes. Until the battery has
	 * relaxed the count runs on current alone; a re-anchor that came due meanwhile
	 * waits for the end.
	 */
	if (charging) {
		b->last_chg_t = now;
		b->had_chg = true;
	}
	relaxing = !charging && b->had_chg && ktime_ms_delta(now, b->last_chg_t) < RELAX_MS;

	if (!b->have_q) {
		b->q_uah = est_q;
		b->have_q = true;
	} else {
		/* charge counting; ibat is positive while discharging. After a suspend with
		 * a charger in, the present charge current stands in for the missed time. */
		dq = div_s64((s64)ibat * (charging && gap ? gap_ms : dt_ms), 3600000);
		if (dq < 0)
			dq = dq * CHG_EFFICIENCY_PCT / 100;
		b->q_uah = clamp_t(s64, b->q_uah - dq, 0, b->q_full_uah);

		/* a fresh rest voltage from the gauge sets the count outright */
		if (have_sleep_ocv && !usb && !relaxing) {
			int s_est = power_supply_batinfo_ocv2cap(b->info, sleep_ocv, 25);

			if (s_est >= 0) {
				s_est = clamp(s_est, 0, 100);
				dev_info(b->dev, "sleep OCV %d uV: %d%% (count was %lld uAh, now %lld)\n",
					 sleep_ocv, s_est, b->q_uah,
					 div_s64((s64)s_est * b->q_full_uah, 100));
				b->q_uah = div_s64((s64)s_est * b->q_full_uah, 100);
				b->reanchor_left = 0;
				sleep_anchored = true;
			}
		}

		/* the OCV estimate corrects the count, but only where it is reliable */
		max_anchor_ua = charging ? ANCHOR_MAX_UA_CHG : ANCHOR_MAX_UA_DISCH;
		if (charging)
			b->reanchor_left = 0;
		if (relaxing || sleep_anchored) {
			/* count only, see above; or just set from the sleep OCV */
		} else if (b->reanchor_left) {
			/*
			 * After a long sleep the count missed everything drawn meanwhile.
			 * The first polls after the wake-up run under its load, so keep
			 * trying until the current is low enough to trust the OCV.
			 */
			b->reanchor_left--;
			if (b->win_n >= 3 && abs(b->i_f) < GAP_REANCHOR_MAX_UA) {
				b->q_uah = est_q;
				b->reanchor_left = 0;
			}
		} else if (abs(b->i_f) < max_anchor_ua && est > 0) {
			b->q_uah += div_s64(est_q - b->q_uah, ANCHOR_POLLS);
		} else if (!charging && abs(b->i_f) < ANCHOR_LOAD_MAX_UA && est > 0) {
			b->q_uah += div_s64(est_q - b->q_uah, ANCHOR_POLLS_LOAD);
		}
	}

	if (full)
		b->q_uah = b->q_full_uah;
	else if (est == 0)
		b->q_uah = 0;

	new_cap = adc_battery_cap_from_q(b);
	/* with a charger in, 100 % is only reported once the charger says full */
	if (usb && !full && new_cap > 99)
		new_cap = 99;
	/*
	 * The reading only moves with the energy flow, so noise around a rounding
	 * boundary cannot flip it back and forth (each change is a wake-up event).
	 * A larger error is followed.
	 */
	if (b->cap >= 0 && (!long_gap || relaxing) && !sleep_anchored && !full && new_cap != 0) {
		if (charging && new_cap < b->cap && b->cap - new_cap < RATCHET_RELEASE)
			new_cap = b->cap;
		else if (!charging && new_cap > b->cap && new_cap - b->cap < RATCHET_RELEASE)
			new_cap = b->cap;
	}
	b->cap = new_cap;
	b->status = adc_battery_status(b, b->v_f, usb, charging);

	if (debug)
		dev_info(b->dev, "v=%d uV i=%d uA esr=%u mOhm ocv=%d uV est=%d%% q=%lld uAh cap=%d%% usb=%d gap=%lldms\n",
			 vbat, ibat, esr_mohm, ocv, est, b->q_uah, b->cap, usb, gap ? gap_ms : 0LL);

	b->status_changed = b->status != old_status;
	changed = (b->cap != old_cap) || b->status_changed;
	mutex_unlock(&b->lock);
	return changed;
}

static int adc_battery_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct adc_battery *b = power_supply_get_drvdata(psy);
	int vbat, cap, status, ocv, ibat;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (power_supply_battery_info_has_prop(b->info, psp))
			return power_supply_battery_info_get_prop(b->info, psp, val);
		return -EINVAL;
	default:
		break;
	}

	mutex_lock(&b->lock);
	cap = b->cap;
	status = b->status;
	ocv = b->ocv_uv;
	ibat = b->i_f;
	vbat = b->v_f;
	mutex_unlock(&b->lock);
	if (cap < 0)
		return -ENODATA;

	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		/*
		 * The filtered value of the last poll: no ADC read here, so a uevent
		 * (which reads every property) goes out at once, also while a poll
		 * holds the ADC.
		 */
		val->intval = vbat;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = ocv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* power_supply convention: positive while charging */
		val->intval = -ibat;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = status;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = cap;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		if (cap >= 100)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
		else if (cap > 15)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
		else if (cap > 5)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
		else
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const enum power_supply_property adc_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
};

/* The charger's "usb" supply changed (plug or unplug): read now instead of at the next poll. */
static void adc_battery_external_power_changed(struct power_supply *psy)
{
	struct adc_battery *b = power_supply_get_drvdata(psy);
	bool unplugged = false;

	if (!b || !READ_ONCE(b->ready))
		return;

	/*
	 * An unplug is known now, without the ADC: report Discharging in the same
	 * moment as the charger's own event. Userspace that combines the two (mce,
	 * lipstick's charging notification after a 100 ms settle) otherwise sees
	 * "charger gone, still charging" and announces charging on the unplug.
	 */
	if (power_supply_am_i_supplied(psy) == 0) {
		mutex_lock(&b->lock);
		if (b->status != POWER_SUPPLY_STATUS_DISCHARGING &&
		    b->status != POWER_SUPPLY_STATUS_UNKNOWN) {
			b->status = POWER_SUPPLY_STATUS_DISCHARGING;
			unplugged = true;
		}
		mutex_unlock(&b->lock);
		if (unplugged) {
			b->last_notify = jiffies;
			power_supply_changed(psy);
		}
	}

	WRITE_ONCE(b->plug_follow, 1);
	/* let the uevents of the plug change go out before the ADC gets busy */
	mod_delayed_work(system_wq, &b->work, msecs_to_jiffies(200));
}

static const struct power_supply_desc adc_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = adc_battery_props,
	.num_properties = ARRAY_SIZE(adc_battery_props),
	.get_property = adc_battery_get_property,
	.external_power_changed = adc_battery_external_power_changed,
};

static void adc_battery_poll(struct work_struct *work)
{
	struct adc_battery *b = container_of(work, struct adc_battery, work.work);

	unsigned int next = POLL_MS;

	if (adc_battery_update(b))
		b->notify_pending = true;
	/*
	 * power_supply_changed() is a wake-up event: keep capacity updates rare, but a
	 * status change (plug, unplug, charging, full) goes out at once.
	 */
	if (b->notify_pending &&
	    (b->status_changed ||
	     time_after(jiffies, b->last_notify + msecs_to_jiffies(NOTIFY_MIN_MS)))) {
		b->notify_pending = false;
		b->last_notify = jiffies;
		power_supply_changed(b->psy);
	}
	if (b->plug_follow) {
		/* first poll after the plug change: one more soon; after that, normal */
		if (b->plug_follow == 1)
			next = PLUG_FOLLOW_MS;
		b->plug_follow = b->plug_follow == 1 ? 2 : 0;
	}
	schedule_delayed_work(&b->work, msecs_to_jiffies(next));
}

/* No polling while the system sleeps; the first poll after resume re-anchors the count. */
static int adc_battery_suspend(struct device *dev)
{
	struct adc_battery *b = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&b->work);
	return 0;
}

static int adc_battery_resume(struct device *dev)
{
	struct adc_battery *b = dev_get_drvdata(dev);

	mod_delayed_work(system_wq, &b->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(adc_battery_pm, adc_battery_suspend, adc_battery_resume);

static int adc_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = { };
	struct adc_battery *b;
	unsigned int subtype;
	int ret;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->dev = dev;
	platform_set_drvdata(pdev, b);
	b->cap = -1;
	b->status = POWER_SUPPLY_STATUS_UNKNOWN;
	mutex_init(&b->lock);

	ret = of_property_read_u32(dev->of_node, "reg", &b->base);
	if (ret)
		return dev_err_probe(dev, ret, "no gauge base address\n");
	b->map = dev_get_regmap(dev->parent, NULL);
	if (!b->map)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = regmap_read(b->map, b->base + QG_PERPH_SUBTYPE, &subtype);
	if (ret)
		return dev_err_probe(dev, ret, "gauge subtype\n");
	b->i_scale_na = subtype == QG_SUBTYPE_IBAT_5A ? IRAW_NA_5A : IRAW_NA_10A;

	b->vbat = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(b->vbat))
		return dev_err_probe(dev, PTR_ERR(b->vbat), "vbat channel\n");
	b->usbin = devm_iio_channel_get(dev, "usbin");
	if (IS_ERR(b->usbin))
		return dev_err_probe(dev, PTR_ERR(b->usbin), "usbin channel\n");

	b->q_full_uah = DEFAULT_FULL_UAH;
	b->full_uv = 4380000;
	device_property_read_u32(dev, "fxtec,full-voltage-microvolt", &b->full_uv);

	cfg.drv_data = b;
	cfg.fwnode = dev_fwnode(dev);
	b->psy = devm_power_supply_register(dev, &adc_battery_desc, &cfg);
	if (IS_ERR(b->psy))
		return PTR_ERR(b->psy);

	ret = power_supply_get_battery_info(b->psy, &b->info);
	if (ret)
		return dev_err_probe(dev, ret, "monitored-battery info\n");
	if (!b->info->ocv_table[0])
		return dev_err_probe(dev, -EINVAL, "battery has no ocv-capacity-table\n");

	if (power_supply_battery_info_has_prop(b->info, POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN)) {
		union power_supply_propval v;

		if (!power_supply_battery_info_get_prop(b->info, POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN, &v) &&
		    v.intval > 0)
			b->q_full_uah = v.intval;
	}

	ret = devm_delayed_work_autocancel(dev, &b->work, adc_battery_poll);
	if (ret)
		return ret;
	adc_battery_update(b);
	schedule_delayed_work(&b->work, msecs_to_jiffies(POLL_MS));
	WRITE_ONCE(b->ready, true);
	dev_info(dev, "fuel gauge subtype 0x%02x, initial ESR %u mOhm\n", subtype, esr_mohm);
	return 0;
}

static const struct of_device_id adc_battery_of_match[] = {
	{ .compatible = "fxtec,pro1x-adc-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, adc_battery_of_match);

static struct platform_driver adc_battery_driver = {
	.probe = adc_battery_probe,
	.driver = {
		.name = "pro1x-adc-battery",
		.of_match_table = adc_battery_of_match,
		.pm = pm_sleep_ptr(&adc_battery_pm),
	},
};
module_platform_driver(adc_battery_driver);

MODULE_DESCRIPTION("Battery estimate from PMIC ADC voltage and gauge current (Pro1X)");
MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_LICENSE("GPL");
