// SPDX-License-Identifier: GPL-2.0
/*
 * Awinic AXS15260 touchscreen driver (Coolpad CPDAY3, MT6768)
 *
 * Protocol reconstructed from the stock CPDAY3 kernel image (4.14.186):
 * I2C address 0x3b, 32-byte touch reports, and firmware version at 0x0c.
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/mutex.h>
#include <linux/string.h>

#include "tpd.h"

#define AXS_DRIVER_NAME		"axs_ts"
#define AXS_I2C_ADDR		0x3b
#define AXS_REPORT_LEN		32
#define AXS_MAX_TOUCH		5
#define AXS_FW_VERSION_REG	0x0c

struct axs_ts_data {
	struct i2c_client *client;
	struct input_dev *input_dev;
	/* Serializes report and firmware-version I2C transfers. */
	struct mutex io_lock;
	int irq;
	int max_touch;
	u32 max_x;
	u32 max_y;
	u8 report[AXS_REPORT_LEN];
};

static struct axs_ts_data *axs_ts;

static int tpd_axs_debug = 1;
module_param_named(axs_debug, tpd_axs_debug, int, 0644);

/* Dump every interrupt report (debug only, e.g. to decode a new panel). */
static int tpd_axs_dump;
module_param_named(axs_dump, tpd_axs_dump, int, 0644);

#define AXS_LOG(fmt, args...) do { \
	if (tpd_axs_debug) \
		pr_info("[AXS] " fmt, ##args); \
} while (0)

/* --------------------------- I2C bus helpers --------------------------- */

static int axs_read_bytes(struct axs_ts_data *ts, u8 *buf, u16 len)
{
	struct i2c_msg msg;
	int ret;

	msg.addr = ts->client->addr;
	msg.flags = I2C_M_RD;
	msg.len = len;
	msg.buf = buf;

	ret = i2c_transfer(ts->client->adapter, &msg, 1);
	if (ret == 1)
		return 0;

	return ret < 0 ? ret : -EIO;
}

static int axs_write_read(struct axs_ts_data *ts, const u8 *wbuf, u16 wlen,
			  u8 *rbuf, u16 rlen)
{
	struct i2c_msg msg[2];
	int ret;

	msg[0].addr = ts->client->addr;
	msg[0].flags = 0;
	msg[0].len = wlen;
	msg[0].buf = (u8 *)wbuf;

	msg[1].addr = ts->client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].len = rlen;
	msg[1].buf = rbuf;

	ret = i2c_transfer(ts->client->adapter, msg, 2);
	if (ret == 2)
		return 0;

	return ret < 0 ? ret : -EIO;
}

/* ---------------------------- power sequence --------------------------- */

static void axs_reset_proc(int ms)
{
	/* Match the stock AXS reset sequence. */
	tpd_gpio_output(0, 1);
	usleep_range(10000, 11000);
	tpd_gpio_output(0, 0);
	usleep_range(10000, 11000);
	tpd_gpio_output(0, 1);
	msleep(ms);
}

static int axs_read_fw_version(struct axs_ts_data *ts, u16 *version)
{
	u8 reg = AXS_FW_VERSION_REG;
	u8 buf[2];
	int ret;

	ret = axs_write_read(ts, &reg, 1, buf, 2);
	if (ret < 0)
		return ret;

	*version = (buf[0] << 8) | buf[1];

	return 0;
}

/* ----------------------------- touch input ----------------------------- */

static void axs_report_touch(struct axs_ts_data *ts)
{
	struct input_dev *dev = ts->input_dev;
	u8 *buf = ts->report;
	int count, i, active = 0;

	/* The stock firmware uses 0xff as its idle/ESD report. */
	if (buf[1] == 0xff)
		return;
	if (buf[0] != 0 || (buf[1] & 0xf0)) {
		AXS_LOG("report with unknown type %d\n", buf[0]);
		goto release_all;
	}

	count = buf[1] & 0x0f;
	if (count > ts->max_touch)
		goto release_all;

	for (i = 0; i < count; i++) {
		u8 *p = &buf[3] + i * 6;
		int status = (p[-1] >> 6) & 0x03;
		int x, y, id;

		if (p[1] > 0x4f)
			break;
		if (status != 0 && status != 1 && status != 2)
			continue;

		x = p[0] | ((p[-1] & 0x0f) << 8);
		y = p[2] | ((p[1] & 0x0f) << 8);
		id = (p[1] >> 4) & 0x0f;
		if (id >= AXS_MAX_TOUCH)
			continue;

		if (status == 1) {
			input_event(dev, EV_KEY, BTN_TOUCH, 0);
			input_event(dev, EV_SYN, SYN_MT_REPORT, 0);
			continue;
		}

		active++;
		input_event(dev, EV_KEY, BTN_TOUCH, 1);
		input_event(dev, EV_ABS, ABS_MT_TRACKING_ID, id);
		input_event(dev, EV_ABS, ABS_MT_POSITION_X, x);
		input_event(dev, EV_ABS, ABS_MT_POSITION_Y, y);
		input_event(dev, EV_ABS, ABS_MT_TOUCH_MAJOR, p[3]);
		input_event(dev, EV_ABS, ABS_MT_WIDTH_MAJOR, p[4] >> 4);
		input_event(dev, EV_SYN, SYN_MT_REPORT, 0);
	}

	if (!active)
		input_event(dev, EV_ABS, ABS_MT_TRACKING_ID, -1);
	input_event(dev, EV_SYN, SYN_REPORT, 0);
	return;

release_all:
	input_event(dev, EV_KEY, BTN_TOUCH, 0);
	input_event(dev, EV_ABS, ABS_MT_TRACKING_ID, -1);
	input_event(dev, EV_SYN, SYN_REPORT, 0);
}

static int axs_ts_read_report(struct axs_ts_data *ts)
{
	int ret;

	mutex_lock(&ts->io_lock);
	memset(ts->report, 0xff, sizeof(ts->report));
	ret = axs_read_bytes(ts, ts->report, sizeof(ts->report));
	mutex_unlock(&ts->io_lock);

	return ret;
}

static irqreturn_t axs_ts_interrupt(int irq, void *dev_id)
{
	struct axs_ts_data *ts = dev_id;
	int ret;

	ret = axs_ts_read_report(ts);

	if (ret < 0) {
		AXS_LOG("i2c read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	{
		static int dbg;

		if (tpd_axs_dump) {
			AXS_LOG("irq pkt: %02x %02x %02x %02x %02x %02x %02x %02x\n",
				ts->report[0], ts->report[1], ts->report[2], ts->report[3],
				ts->report[4], ts->report[5], ts->report[6], ts->report[7]);
		} else if (ts->report[1] != 0xff && dbg < 24) {
			dbg++;
			AXS_LOG("irq pkt: %02x %02x %02x %02x %02x %02x %02x %02x\n",
				ts->report[0], ts->report[1], ts->report[2], ts->report[3],
				ts->report[4], ts->report[5], ts->report[6], ts->report[7]);
		}
	}
	axs_report_touch(ts);

	return IRQ_HANDLED;
}

/* ------------------------------ input setup ---------------------------- */

static int axs_input_init(struct axs_ts_data *ts)
{
	struct input_dev *dev;
	int ret;

	dev = input_allocate_device();
	if (!dev)
		return -ENOMEM;

	dev->name = AXS_DRIVER_NAME;
	dev->id.bustype = BUS_I2C;
	dev->dev.parent = &ts->client->dev;
	__set_bit(INPUT_PROP_DIRECT, dev->propbit);

	set_bit(EV_SYN, dev->evbit);
	set_bit(EV_KEY, dev->evbit);
	set_bit(EV_ABS, dev->evbit);
	set_bit(BTN_TOUCH, dev->keybit);

	input_set_abs_params(dev, ABS_MT_TRACKING_ID, 0, AXS_MAX_TOUCH - 1, 0, 0);
	input_set_abs_params(dev, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(dev, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	input_set_abs_params(dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(dev, ABS_MT_WIDTH_MAJOR, 0, 15, 0, 0);

	ret = input_register_device(dev);
	if (ret) {
		AXS_LOG("input_register_device failed: %d\n", ret);
		input_free_device(dev);
		return ret;
	}

	ts->input_dev = dev;

	return 0;
}

/* -------------------------------- probe -------------------------------- */

static int axs_ts_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct axs_ts_data *ts;
	u16 version = 0;
	int ret;

	if (client->addr != AXS_I2C_ADDR) {
		dev_err(&client->dev, "unexpected i2c address 0x%02x\n",
			client->addr);
		return -ENODEV;
	}

	ts = devm_kzalloc(&client->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	mutex_init(&ts->io_lock);
	axs_ts = ts;
	i2c_set_clientdata(client, ts);

	ts->max_x = tpd_dts_data.tpd_resolution[0];
	ts->max_y = tpd_dts_data.tpd_resolution[1];
	if (!ts->max_x || !ts->max_y) {
		dev_err(&client->dev, "invalid touchscreen resolution %ux%u\n",
			ts->max_x, ts->max_y);
		return -EINVAL;
	}
	ts->max_touch = min_t(u32, tpd_dts_data.touch_max_num,
			      AXS_MAX_TOUCH);
	if (!ts->max_touch)
		ts->max_touch = AXS_MAX_TOUCH;

	AXS_LOG("probe: resolution %ux%u, max touch %d\n",
		ts->max_x, ts->max_y, ts->max_touch);

	tpd_gpio_as_int(1);
	usleep_range(10000, 11000);
	axs_reset_proc(110);

	ret = axs_read_fw_version(ts, &version);
	if (ret < 0) {
		dev_err(&client->dev, "failed to read fw version: %d\n", ret);
		goto err_reset_irq_pin;
	}
	AXS_LOG("firmware version 0x%04x\n", version);

	ts->irq = client->irq;
	if (ts->irq <= 0) {
		struct device_node *node;

		node = of_find_matching_node(NULL, touch_of_match);
		if (!node) {
			dev_err(&client->dev, "no touch interrupt node\n");
			ret = -ENODEV;
			goto err_reset_irq_pin;
		}

		ts->irq = irq_of_parse_and_map(node, 0);
		of_node_put(node);
	}
	if (ts->irq <= 0) {
		dev_err(&client->dev, "failed to map irq\n");
		ret = -ENODEV;
		goto err_reset_irq_pin;
	}

	ret = axs_input_init(ts);
	if (ret)
		goto err_reset_irq_pin;

	ret = request_threaded_irq(ts->irq, NULL, axs_ts_interrupt,
				   IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				   AXS_DRIVER_NAME, ts);
	if (ret) {
		dev_err(&client->dev, "request_threaded_irq(%d) failed: %d\n",
			ts->irq, ret);
		goto err_unregister_input;
	}

	ret = device_init_wakeup(&client->dev, true);
	if (ret)
		goto err_free_irq;
	tpd_load_status = 1;
	AXS_LOG("probe done, irq %d\n", ts->irq);

	return 0;

err_free_irq:
	free_irq(ts->irq, ts);
err_unregister_input:
	input_unregister_device(ts->input_dev);
	ts->input_dev = NULL;
err_reset_irq_pin:
	tpd_gpio_as_int(1);
	return ret;
}

static int axs_ts_remove(struct i2c_client *client)
{
	struct axs_ts_data *ts = i2c_get_clientdata(client);

	free_irq(ts->irq, ts);
	if (ts->input_dev)
		input_unregister_device(ts->input_dev);
	device_init_wakeup(&client->dev, false);
	tpd_gpio_as_int(1);

	return 0;
}

static const struct of_device_id axs_match_table[] = {
	{ .compatible = "mediatek,cap_touch" },
	{ }
};
MODULE_DEVICE_TABLE(of, axs_match_table);

static const struct i2c_device_id axs_i2c_id[] = {
	{ AXS_DRIVER_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, axs_i2c_id);

static struct i2c_driver axs_i2c_driver = {
	.driver = {
		.name = AXS_DRIVER_NAME,
		.of_match_table = axs_match_table,
	},
	.probe = axs_ts_probe,
	.remove = axs_ts_remove,
	.id_table = axs_i2c_id,
};

static void axs_tpd_suspend(struct device *dev)
{
	/*
	 * Keep the interrupt enabled: the controller holds INT asserted
	 * until the pending report is read, and a disabled falling-edge
	 * IRQ never sees a new edge afterwards (observed on this panel:
	 * touch stayed dead until reboot). The idle report rate is ~2 Hz,
	 * so leaving the IRQ armed is harmless.
	 */
	AXS_LOG("%s\n", __func__);
}

static void axs_tpd_resume(struct device *dev)
{
	struct axs_ts_data *ts = axs_ts;
	u16 version;
	int ret;

	AXS_LOG("%s\n", __func__);

	if (!ts)
		return;

	/* The panel rail drops in powerdown, so the controller comes back
	 * uninitialised: repeat the probe power-up sequence.
	 */
	tpd_gpio_as_int(1);
	usleep_range(10000, 11000);
	axs_reset_proc(110);

	ret = axs_read_fw_version(ts, &version);
	if (ret < 0)
		AXS_LOG("resume: fw read failed: %d\n", ret);
	else
		AXS_LOG("resume: fw version 0x%04x\n", version);
}

static int axs_tpd_local_init(void)
{
	AXS_LOG("tpd local init\n");

	if (i2c_add_driver(&axs_i2c_driver)) {
		AXS_LOG("unable to add i2c driver\n");
		return -ENODEV;
	}

	tpd_type_cap = 1;

	return 0;
}

static struct tpd_driver_t axs_tpd_driver = {
	.tpd_device_name = AXS_DRIVER_NAME,
	.tpd_local_init = axs_tpd_local_init,
	.suspend = axs_tpd_suspend,
	.resume = axs_tpd_resume,
	.tpd_have_button = 0,
};

static int __init axs_ts_init(void)
{
	AXS_LOG("driver init\n");

	tpd_get_dts_info();
	if (tpd_driver_add(&axs_tpd_driver) < 0) {
		AXS_LOG("failed to add tpd driver\n");
		return -ENODEV;
	}

	return 0;
}

static void __exit axs_ts_exit(void)
{
	i2c_del_driver(&axs_i2c_driver);
}

module_init(axs_ts_init);
module_exit(axs_ts_exit);

MODULE_AUTHOR("CPDAY3 bring-up");
MODULE_DESCRIPTION("Awinic AXS15260 touchscreen driver");
MODULE_LICENSE("GPL v2");
