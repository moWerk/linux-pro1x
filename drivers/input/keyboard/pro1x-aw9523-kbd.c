// SPDX-License-Identifier: GPL-2.0
/*
 * F(x)tec Pro1X keyboard: 8x8 matrix behind an Awinic AW9523B I2C expander
 *
 * The expander drives the matrix (P1 = columns, P0 = rows).  This driver
 * scans it the way the stock (Android/Droidian) "aw9523b" driver does, which
 * the generic gpio-matrix-keypad cannot reproduce over a slow I2C expander:
 *
 *  - only ONE column is driven (low) at a time and the others float, so a
 *    pressed key never connects two driven lines and the rows read a clean
 *    level whatever the contact resistance;
 *  - a whole row port is read with one transfer;
 *  - the matrix is scanned twice and a scan is repeated when the two differ;
 *  - while a key is held the matrix is polled (a held key hides keys on the
 *    same line when the columns are not scanned);
 *  - ambiguous ("ghost") key combinations are suppressed.
 *
 * Unselected columns are pre-charged high so no stale low from the previous
 * column can be read as a key press on the next one.
 *
 * Device tree:
 *	compatible = "fxtec,pro1x-aw9523-keypad";
 *	reg, interrupts (INT, active low), reset-gpios (active high flag,
 *	pulsed low), keypad,num-rows/columns = <8>, linux,keymap,
 *	optional: wakeup-source, linux,no-autorepeat,
 *	optional: fxtec,settle-us (default 20), fxtec,stock-scan (flag)
 *
 * The keymap uses MATRIX_KEY(row, col, ...) with row = P0 bit and
 * col = P1 line.
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/matrix_keypad.h>
#include <linux/interrupt.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#define AW_INPUT_P0	0x00
#define AW_INPUT_P1	0x01
#define AW_OUTPUT_P0	0x02
#define AW_OUTPUT_P1	0x03
#define AW_CONFIG_P0	0x04	/* 1 = input */
#define AW_CONFIG_P1	0x05
#define AW_INT_P0	0x06	/* 0 = interrupt enabled */
#define AW_INT_P1	0x07
#define AW_ID		0x10
#define AW_ID_VALUE	0x23
#define AW_SOFT_RESET	0x7f

#define NUM_LINES	8
#define SCAN_RETRIES	10

static unsigned int poll_ms = 5;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "Delay between scans while a key is held (ms)");

static unsigned int settle_us = 20;
module_param(settle_us, uint, 0644);
MODULE_PARM_DESC(settle_us, "Delay between driving a column and reading the rows (us)");

static bool stock_scan;
module_param(stock_scan, bool, 0644);
MODULE_PARM_DESC(stock_scan, "Scan exactly like the stock driver (no column pre-charge)");

static bool debug_keys;
module_param(debug_keys, bool, 0644);
MODULE_PARM_DESC(debug_keys, "Log raw matrix scans (dev_info)");

struct pro1x_kbd {
	struct i2c_client *client;
	struct input_dev *input;
	struct delayed_work work;
	unsigned short *keycodes;
	unsigned int row_shift;
	unsigned int settle;
	bool stock;
	bool irq_wake;
	bool suspended;		/* no scan work: the I2C bus may be suspended */
	bool masked;		/* IRQ masked by the handler, a scan owes the enable */
	u8 down[NUM_LINES];	/* per column: rows with a sent key-down */
};

static int kbd_write(struct pro1x_kbd *kb, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(kb->client, reg, val);
}

static int kbd_read(struct pro1x_kbd *kb, u8 reg)
{
	return i2c_smbus_read_byte_data(kb->client, reg);
}

/* All columns driven low: any key pulls its row low and raises INT. */
static int kbd_idle_config(struct pro1x_kbd *kb)
{
	int ret;

	ret = kbd_write(kb, AW_OUTPUT_P1, 0x00);
	if (!ret)
		ret = kbd_write(kb, AW_CONFIG_P1, 0x00);
	return ret;
}

/*
 * Scan once. state[col] gets a bitmask of the rows that read low with that
 * column selected.
 */
static int kbd_scan_once(struct pro1x_kbd *kb, u8 state[NUM_LINES])
{
	int col, val, ret;

	if (!kb->stock) {
		/* Start with every column driven high. */
		ret = kbd_write(kb, AW_OUTPUT_P1, 0xff);
		if (!ret)
			ret = kbd_write(kb, AW_CONFIG_P1, 0x00);
		if (ret)
			return ret;
	}

	for (col = 0; col < NUM_LINES; col++) {
		if (kb->stock) {
			/* Latch is low (idle config); only the direction changes. */
			ret = kbd_write(kb, AW_CONFIG_P1, (u8)~BIT(col));
		} else {
			/*
			 * Previous column back to high (it is the only output),
			 * the next column becomes an output (still high), then
			 * goes low. The others float at their pre-charged level.
			 */
			ret = kbd_write(kb, AW_OUTPUT_P1, 0xff);
			if (!ret)
				ret = kbd_write(kb, AW_CONFIG_P1, (u8)~BIT(col));
			if (!ret)
				ret = kbd_write(kb, AW_OUTPUT_P1, (u8)~BIT(col));
		}
		if (ret)
			return ret;

		if (kb->settle)
			usleep_range(kb->settle, kb->settle + 20);

		val = kbd_read(kb, AW_INPUT_P0);
		if (val < 0)
			return val;

		state[col] = (u8)~val;
	}

	return 0;
}

/* Scan twice and repeat if the matrix changed in between. */
static int kbd_scan(struct pro1x_kbd *kb, u8 state[NUM_LINES])
{
	u8 again[NUM_LINES];
	int i, ret;

	if (kb->stock) {
		ret = kbd_write(kb, AW_OUTPUT_P1, 0x00);
		if (ret)
			return ret;
	}

	for (i = 0; i < SCAN_RETRIES; i++) {
		ret = kbd_scan_once(kb, state);
		if (ret)
			return ret;
		ret = kbd_scan_once(kb, again);
		if (ret)
			return ret;
		if (!memcmp(state, again, NUM_LINES))
			break;
		usleep_range(500, 1000);
	}

	memcpy(state, again, NUM_LINES);
	return 0;
}

static bool kbd_is_ghost(const u8 state[NUM_LINES], int col, int row)
{
	int k;

	/*
	 * A key at (col,row) is ambiguous when another column also has this
	 * row pressed and that column shares a second row with this column
	 * (the four corners of a rectangle are down).
	 */
	for (k = 0; k < NUM_LINES; k++)
		if (k != col && (state[k] & BIT(row)) &&
		    ((state[col] & state[k]) & ~BIT(row)))
			return true;
	return false;
}

static void kbd_report(struct pro1x_kbd *kb, const u8 state[NUM_LINES])
{
	int col, row;
	bool changed = false;

	for (col = 0; col < NUM_LINES; col++) {
		for (row = 0; row < NUM_LINES; row++) {
			unsigned int code = MATRIX_SCAN_CODE(row, col, kb->row_shift);
			bool pressed = state[col] & BIT(row);
			bool is_down = kb->down[col] & BIT(row);

			if (pressed && !is_down) {
				if (kbd_is_ghost(state, col, row))
					continue;
				kb->down[col] |= BIT(row);
			} else if (!pressed && is_down) {
				kb->down[col] &= ~BIT(row);
			} else {
				continue;
			}

			changed = true;
			input_event(kb->input, EV_MSC, MSC_SCAN, code);
			input_report_key(kb->input, kb->keycodes[code], pressed);
		}
	}

	if (changed)
		input_sync(kb->input);
}

static void pro1x_kbd_work(struct work_struct *work)
{
	struct pro1x_kbd *kb = container_of(work, struct pro1x_kbd, work.work);
	struct device *dev = &kb->client->dev;
	u8 state[NUM_LINES];
	u8 keymask = 0;
	int i, ret, rows;

	ret = kbd_scan(kb, state);
	if (ret) {
		dev_err_ratelimited(dev, "matrix scan failed: %d\n", ret);
		memset(state, 0, sizeof(state));
	} else {
		for (i = 0; i < NUM_LINES; i++)
			keymask |= state[i];

		if (debug_keys && keymask)
			dev_info(dev, "scan %*phN\n", NUM_LINES, state);

		kbd_report(kb, state);
	}

	/* Back to the idle configuration and clear the pending INT. */
	if (kbd_idle_config(kb))
		dev_err_ratelimited(dev, "failed to restore idle config\n");
	rows = kbd_read(kb, AW_INPUT_P0);
	kbd_read(kb, AW_INPUT_P1);

	/*
	 * A key pressed after its column was scanned pulled a row low before
	 * the read above cleared INT, so no interrupt will announce it.  With
	 * every column driven low, any held key shows on the rows.
	 */
	if (keymask || (rows >= 0 && (u8)rows != 0xff)) {
		/* Poll while a key is held, the IRQ stays masked. */
		schedule_delayed_work(&kb->work, msecs_to_jiffies(poll_ms));
		return;
	}

	/* The level triggered INT re-fires if anything changed since the read. */
	kb->masked = false;
	enable_irq(kb->client->irq);
}

static irqreturn_t pro1x_kbd_irq(int irq, void *data)
{
	struct pro1x_kbd *kb = data;

	disable_irq_nosync(irq);
	kb->masked = true;
	/* While suspended the I2C bus may be down: resume runs the scan. */
	if (kb->suspended)
		pm_wakeup_event(&kb->client->dev, 0);
	else
		schedule_delayed_work(&kb->work, 0);

	return IRQ_HANDLED;
}

static int pro1x_kbd_hw_init(struct pro1x_kbd *kb)
{
	int id, ret;

	id = kbd_read(kb, AW_ID);
	if (id < 0)
		return id;
	if (id != AW_ID_VALUE) {
		dev_err(&kb->client->dev, "unexpected chip id 0x%02x\n", id);
		return -ENODEV;
	}

	ret = kbd_write(kb, AW_SOFT_RESET, 0x00);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	/* P0: inputs (rows) with interrupts, P1: outputs (columns), no INT. */
	ret = kbd_write(kb, AW_CONFIG_P0, 0xff);
	if (!ret)
		ret = kbd_write(kb, AW_INT_P0, 0x00);
	if (!ret)
		ret = kbd_write(kb, AW_INT_P1, 0xff);
	if (!ret)
		ret = kbd_idle_config(kb);
	if (ret)
		return ret;

	kbd_read(kb, AW_INPUT_P0);
	kbd_read(kb, AW_INPUT_P1);

	return 0;
}

static int pro1x_kbd_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *reset;
	struct pro1x_kbd *kb;
	struct input_dev *input;
	unsigned int rows, cols;
	u32 val;
	int ret;

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	kb = devm_kzalloc(dev, sizeof(*kb), GFP_KERNEL);
	if (!kb)
		return -ENOMEM;

	kb->client = client;
	kb->settle = settle_us;
	if (!device_property_read_u32(dev, "fxtec,settle-us", &val))
		kb->settle = val;
	kb->stock = stock_scan || device_property_read_bool(dev, "fxtec,stock-scan");

	ret = matrix_keypad_parse_properties(dev, &rows, &cols);
	if (ret)
		return ret;
	if (rows != NUM_LINES || cols != NUM_LINES)
		return dev_err_probe(dev, -EINVAL, "need an 8x8 matrix\n");

	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset gpio\n");
	if (reset) {
		/* The flag in DT is active-high: 0 is the reset level (pin low). */
		gpiod_set_value_cansleep(reset, 0);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(reset, 1);
		usleep_range(5000, 10000);
	}

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "Pro1X keyboard";
	input->phys = "pro1x-aw9523/input0";
	input->id.bustype = BUS_I2C;
	input->id.vendor = 0x0001;
	input->id.product = 0x0001;
	input->id.version = 0x0100;

	ret = matrix_keypad_build_keymap(NULL, NULL, rows, cols, NULL, input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to build keymap\n");

	if (!device_property_read_bool(dev, "linux,no-autorepeat"))
		__set_bit(EV_REP, input->evbit);
	input_set_capability(input, EV_MSC, MSC_SCAN);

	kb->input = input;
	kb->keycodes = input->keycode;
	kb->row_shift = get_count_order(cols);
	i2c_set_clientdata(client, kb);

	ret = devm_delayed_work_autocancel(dev, &kb->work, pro1x_kbd_work);
	if (ret)
		return ret;

	ret = pro1x_kbd_hw_init(kb);
	if (ret)
		return dev_err_probe(dev, ret, "expander init failed\n");

	ret = input_register_device(input);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, client->irq, pro1x_kbd_irq,
			       IRQF_NO_AUTOEN, "pro1x-kbd", kb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));

	enable_irq(client->irq);

	dev_info(dev, "Pro1X keyboard ready (%s scan, settle %u us)\n",
		 kb->stock ? "stock" : "pre-charged", kb->settle);
	return 0;
}

/*
 * The scan work is not freezable and talks I2C. Run after the bus controller
 * had suspended (it suspends after this child), it failed with "Unbalanced
 * enable for IRQ" and the keyboard stayed dead until the driver was rebound
 * (seen on a Pro1-X, 2026-11-23). So no scan may run between suspend and
 * resume: suspend is refused while one is pending (a key held or just
 * pressed; the PM core retries), and a key that wakes the system only masks
 * the IRQ, its scan runs on resume. disable_irq() fences the hardirq handler
 * while the flags change.
 */
static int pro1x_kbd_suspend(struct device *dev)
{
	struct pro1x_kbd *kb = dev_get_drvdata(dev);
	int irq = kb->client->irq;

	disable_irq(irq);
	if (kb->masked) {
		enable_irq(irq);
		return -EBUSY;
	}
	kb->suspended = true;
	enable_irq(irq);

	if (device_may_wakeup(dev) && !enable_irq_wake(irq))
		kb->irq_wake = true;

	return 0;
}

static int pro1x_kbd_resume(struct device *dev)
{
	struct pro1x_kbd *kb = dev_get_drvdata(dev);
	int irq = kb->client->irq;

	if (kb->irq_wake) {
		disable_irq_wake(irq);
		kb->irq_wake = false;
	}

	disable_irq(irq);
	kb->suspended = false;
	/* A key pressed while suspended (the wakeup key) masked the IRQ. */
	if (kb->masked)
		schedule_delayed_work(&kb->work, 0);
	enable_irq(irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pro1x_kbd_pm, pro1x_kbd_suspend, pro1x_kbd_resume);

static const struct of_device_id pro1x_kbd_of_match[] = {
	{ .compatible = "fxtec,pro1x-aw9523-keypad" },
	{ }
};
MODULE_DEVICE_TABLE(of, pro1x_kbd_of_match);

static struct i2c_driver pro1x_kbd_driver = {
	.driver = {
		.name = "pro1x-aw9523-kbd",
		.of_match_table = pro1x_kbd_of_match,
		.pm = pm_sleep_ptr(&pro1x_kbd_pm),
	},
	.probe = pro1x_kbd_probe,
};
module_i2c_driver(pro1x_kbd_driver);

MODULE_DESCRIPTION("F(x)tec Pro1X AW9523B matrix keyboard driver");
MODULE_LICENSE("GPL");
