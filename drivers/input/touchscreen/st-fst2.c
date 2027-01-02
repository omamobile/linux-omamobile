// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics FingerTip FST2 SPI touchscreen, the Google Pixel
 * Fold's inner touch controller.
 *
 * The protocol is the one of Google's GPL driver
 * (kernel/google-modules/touch/fts_touch, fst2/), Copyright (C) 2016
 * STMicroelectronics. This driver runs the firmware the controller already
 * holds: it never writes flash, never sends a panel init and never runs a
 * production test.
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define FST2_CMD_HW_W		0xfa
#define FST2_CMD_HW_R		0xfb
#define FST2_CMD_FW_W		0xb2
#define FST2_CMD_FW_R		0xb1

#define FST2_HW_CHIP_ID		0x20000000
#define FST2_HW_SPI4_CFG	0x2000002d
#define FST2_HW_GPIO_PU		0x20000034
#define FST2_HW_MISO_CFG	0x2000003e

#define FST2_FW_SCAN_MODE	0x0010
#define FST2_FW_IRQ_EN		0x001c
#define FST2_FW_FIFO		0x0060

#define FST2_SCAN_HIBERNATE	0x00
#define FST2_SCAN_ACTIVE	0x01

#define FST2_CHIP_FAMILY	0x36
#define FST2_EVT_SIZE		8
#define FST2_EVT_MAX		32
#define FST2_EVT_READY		0x03
#define FST2_EVT_GROUP_READY	0x0
#define FST2_EVT_GROUP_ENTER	0x1
#define FST2_EVT_GROUP_MOTION	0x2
#define FST2_EVT_GROUP_LEAVE	0x3
#define FST2_EVT_GROUP_ERROR	0xf
#define FST2_TOUCH_HOVER	0x00
#define FST2_TOUCH_LARGE	0x03
#define FST2_MAX_SLOTS		10

#define FST2_CS_DELAY_US	10
#define FST2_VDD_DELAY_US	1000
#define FST2_RESET_HOLD_MS	20
#define FST2_ID_TIMEOUT_MS	500
#define FST2_ID_INTERVAL_MS	20
#define FST2_READY_TIMEOUT_MS	1000
#define FST2_READY_INTERVAL_MS	10
#define FST2_PANEL_SETTLE_MS	1000

static unsigned int stage = 1;
module_param(stage, uint, 0444);
MODULE_PARM_DESC(stage, "0: identify the controller and stop; 1: report touches (default)");

struct fst2 {
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct input_dev *input;
	struct touchscreen_properties prop;
	u32 max_x;
	u32 max_y;
	struct drm_panel_follower follower;
	struct delayed_work start_work;
	/* serialises the start and system sleep; guards irq_on */
	struct mutex lock;
	bool irq_on;
	bool started;
	u8 tx[8] __aligned(ARCH_DMA_MINALIGN);
	u8 rx[FST2_EVT_SIZE + 1] __aligned(ARCH_DMA_MINALIGN);
	/* the controller shifts only while it is sent something */
	u8 zero[FST2_EVT_SIZE + 1] __aligned(ARCH_DMA_MINALIGN);
};

static int fst2_write(struct fst2 *ts, size_t len)
{
	return spi_write(ts->spi, ts->tx, len);
}

/* Command and address in ts->tx, then a dummy byte before the reply. */
static int fst2_read(struct fst2 *ts, size_t cmd_len, u8 *buf, size_t len)
{
	struct spi_transfer xfer[] = {
		{
			.tx_buf = ts->tx,
			.len = cmd_len,
		},
		{
			.tx_buf = ts->zero,
			.rx_buf = ts->rx,
			.len = len + 1,
			.delay = {
				.value = FST2_CS_DELAY_US,
				.unit = SPI_DELAY_UNIT_USECS,
			},
		},
	};
	int ret;

	if (len + 1 > sizeof(ts->rx))
		return -EINVAL;

	ret = spi_sync_transfer(ts->spi, xfer, ARRAY_SIZE(xfer));
	if (ret)
		return ret;

	memcpy(buf, &ts->rx[1], len);
	return 0;
}

static void fst2_put_hw_addr(struct fst2 *ts, u8 cmd, u32 addr)
{
	ts->tx[0] = cmd;
	put_unaligned_be32(addr, &ts->tx[1]);
}

static int fst2_hw_write(struct fst2 *ts, u32 addr, u8 val)
{
	fst2_put_hw_addr(ts, FST2_CMD_HW_W, addr);
	ts->tx[5] = val;
	return fst2_write(ts, 6);
}

static int fst2_hw_read(struct fst2 *ts, u32 addr, u8 *buf, size_t len)
{
	fst2_put_hw_addr(ts, FST2_CMD_HW_R, addr);
	return fst2_read(ts, 5, buf, len);
}

static int fst2_fw_write(struct fst2 *ts, u16 reg, u8 val)
{
	ts->tx[0] = FST2_CMD_FW_W;
	put_unaligned_be16(reg, &ts->tx[1]);
	ts->tx[3] = val;
	return fst2_write(ts, 4);
}

static int fst2_read_event(struct fst2 *ts, u8 event[FST2_EVT_SIZE])
{
	ts->tx[0] = FST2_CMD_FW_R;
	put_unaligned_be16(FST2_FW_FIFO, &ts->tx[1]);
	return fst2_read(ts, 3, event, FST2_EVT_SIZE);
}

/* The controller comes out of reset on three-wire SPI. */
static int fst2_spi4(struct fst2 *ts)
{
	int ret;

	ret = fst2_hw_write(ts, FST2_HW_GPIO_PU, 0x02);
	if (!ret)
		ret = fst2_hw_write(ts, FST2_HW_MISO_CFG, 0x07);
	if (!ret)
		ret = fst2_hw_write(ts, FST2_HW_SPI4_CFG, 0x02);
	return ret;
}

static void fst2_assert_reset(void *data)
{
	struct fst2 *ts = data;

	gpiod_set_value_cansleep(ts->reset, 1);
}

static int fst2_identify(struct fst2 *ts)
{
	struct device *dev = &ts->spi->dev;
	ktime_t deadline = ktime_add_ms(ktime_get(), FST2_ID_TIMEOUT_MS);
	u8 id[2] = {};
	int ret;

	do {
		ret = fst2_spi4(ts);
		if (!ret)
			ret = fst2_hw_read(ts, FST2_HW_CHIP_ID, id, sizeof(id));
		if (!ret && id[0] == FST2_CHIP_FAMILY) {
			dev_info(dev, "chip id %02x %02x\n", id[0], id[1]);
			return 0;
		}
		msleep(FST2_ID_INTERVAL_MS);
	} while (ktime_before(ktime_get(), deadline));

	if (ret)
		return dev_err_probe(dev, ret, "reading chip id\n");
	return dev_err_probe(dev, -ENODEV, "chip id %02x %02x\n", id[0], id[1]);
}

/* A reset by the GPIO, then the firmware's controller-ready event. */
static int fst2_system_reset(struct fst2 *ts)
{
	struct device *dev = &ts->spi->dev;
	ktime_t deadline;
	u8 event[FST2_EVT_SIZE];
	int ret;

	gpiod_set_value_cansleep(ts->reset, 1);
	msleep(FST2_RESET_HOLD_MS);
	gpiod_set_value_cansleep(ts->reset, 0);

	deadline = ktime_add_ms(ktime_get(), FST2_READY_TIMEOUT_MS);
	do {
		msleep(FST2_READY_INTERVAL_MS);
		ret = fst2_read_event(ts, event);
		if (ret)
			continue;
		if (event[0] == FST2_EVT_READY)
			return fst2_fw_write(ts, FST2_FW_IRQ_EN, 0x01);
		if (event[0])
			dev_info(dev, "event %8ph before controller ready\n", event);
	} while (ktime_before(ktime_get(), deadline));

	if (ret)
		return dev_err_probe(dev, ret, "reading events\n");
	return dev_err_probe(dev, -ETIMEDOUT, "no controller ready\n");
}

static void fst2_release_all(struct fst2 *ts)
{
	int i;

	for (i = 0; i < FST2_MAX_SLOTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
}

static void fst2_report_pointer(struct fst2 *ts, const u8 *event, bool down)
{
	u8 slot = event[1] >> 4;
	u8 type = event[1] & 0x0f;
	unsigned int x, y;

	if (slot >= FST2_MAX_SLOTS || type > FST2_TOUCH_LARGE)
		return;

	input_mt_slot(ts->input, slot);
	if (!down || type == FST2_TOUCH_HOVER) {
		input_mt_report_slot_inactive(ts->input);
		return;
	}

	x = ((event[3] & 0x0f) << 8) | event[2];
	y = (event[4] << 4) | (event[3] >> 4);
	input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
	touchscreen_report_pos(ts->input, &ts->prop, min(x, ts->max_x),
			       min(y, ts->max_y), true);
	input_report_abs(ts->input, ABS_MT_PRESSURE, event[5] ?: 1);
	input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, event[6]);
	input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, event[7]);
}

static irqreturn_t fst2_irq(int irq, void *data)
{
	struct fst2 *ts = data;
	struct device *dev = &ts->spi->dev;
	u8 event[FST2_EVT_SIZE];
	int i;

	for (i = 0; i < FST2_EVT_MAX; i++) {
		if (fst2_read_event(ts, event) || !event[0])
			break;

		switch (event[0] >> 4) {
		case FST2_EVT_GROUP_ENTER:
		case FST2_EVT_GROUP_MOTION:
			fst2_report_pointer(ts, event, true);
			break;
		case FST2_EVT_GROUP_LEAVE:
			fst2_report_pointer(ts, event, false);
			break;
		case FST2_EVT_GROUP_READY:
			/* an unexpected reset: sensing is off again */
			dev_warn_ratelimited(dev, "controller reset: %8ph\n", event);
			fst2_release_all(ts);
			fst2_fw_write(ts, FST2_FW_SCAN_MODE, FST2_SCAN_ACTIVE);
			break;
		case FST2_EVT_GROUP_ERROR:
			dev_warn_ratelimited(dev, "error event %8ph\n", event);
			break;
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static void fst2_irq_set(struct fst2 *ts, bool on)
{
	if (ts->irq_on == on)
		return;
	if (on)
		enable_irq(ts->spi->irq);
	else
		disable_irq(ts->spi->irq);
	ts->irq_on = on;
}

static void fst2_release_sync(struct fst2 *ts)
{
	fst2_release_all(ts);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

/* A reset recalibrates the controller, then sensing goes on. */
static int fst2_start(struct fst2 *ts)
{
	int ret;

	guard(mutex)(&ts->lock);
	fst2_irq_set(ts, false);
	fst2_release_sync(ts);
	ret = fst2_system_reset(ts);
	if (!ret)
		ret = fst2_fw_write(ts, FST2_FW_SCAN_MODE, FST2_SCAN_ACTIVE);
	fst2_irq_set(ts, !ret);

	return ret;
}

static void fst2_start_work(struct work_struct *work)
{
	struct fst2 *ts = container_of(to_delayed_work(work), struct fst2,
				       start_work);
	int ret;

	ret = fst2_start(ts);
	if (ret)
		dev_err(&ts->spi->dev, "starting sensing: %d\n", ret);
	else
		WRITE_ONCE(ts->started, true);
}

/*
 * A reset while the panel took DSI traffic broke one side on a Pixel Fold:
 * during the boot takeover the controller stayed silent, and at a panel
 * wake the panel stayed dark until a reboot. So start once, with the panel
 * settled, and never reset at a wake as Google's driver does. Sensing stays
 * on while the panel is off, so a touch can wake it.
 */
static int fst2_panel_enabled(struct drm_panel_follower *follower)
{
	struct fst2 *ts = container_of(follower, struct fst2, follower);

	if (!READ_ONCE(ts->started))
		schedule_delayed_work(&ts->start_work,
				      msecs_to_jiffies(FST2_PANEL_SETTLE_MS));
	return 0;
}

static const struct drm_panel_follower_funcs fst2_follower_funcs = {
	.panel_enabled = fst2_panel_enabled,
};

static int fst2_register_input(struct fst2 *ts)
{
	struct device *dev = &ts->spi->dev;
	struct input_dev *input;
	u32 size_x, size_y;
	int ret;

	if (device_property_read_u32(dev, "touchscreen-size-x", &size_x) ||
	    device_property_read_u32(dev, "touchscreen-size-y", &size_y) ||
	    size_x < 2 || size_y < 2)
		return dev_err_probe(dev, -EINVAL, "missing touchscreen size\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "FST2 Touchscreen";
	input->id.bustype = BUS_SPI;

	ts->max_x = size_x - 1;
	ts->max_y = size_y - 1;
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	ret = input_mt_init_slots(input, FST2_MAX_SLOTS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ts->input = input;
	return input_register_device(input);
}

static int fst2_suspend(struct device *dev)
{
	struct fst2 *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->lock);
	fst2_irq_set(ts, false);
	fst2_release_sync(ts);

	return fst2_fw_write(ts, FST2_FW_SCAN_MODE, FST2_SCAN_HIBERNATE);
}

static int fst2_resume(struct device *dev)
{
	struct fst2 *ts = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&ts->lock);
	ret = fst2_fw_write(ts, FST2_FW_SCAN_MODE, FST2_SCAN_ACTIVE);
	fst2_irq_set(ts, !ret);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fst2_pm_ops, fst2_suspend, fst2_resume);

static int fst2_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fst2 *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	spi_set_drvdata(spi, ts);

	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "getting reset gpio\n");

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "enabling vdd\n");

	fsleep(FST2_VDD_DELAY_US);

	ret = devm_regulator_get_enable(dev, "avdd");
	if (ret)
		return dev_err_probe(dev, ret, "enabling avdd\n");

	/* registered after the rails, so reset is held before they go off */
	ret = devm_add_action_or_reset(dev, fst2_assert_reset, ts);
	if (ret)
		return ret;

	msleep(FST2_RESET_HOLD_MS);
	gpiod_set_value_cansleep(ts->reset, 0);

	ret = fst2_identify(ts);
	if (ret)
		return ret;

	if (!stage)
		return dev_err_probe(dev, -ENODEV, "stage 0: identified only\n");

	ret = devm_mutex_init(dev, &ts->lock);
	if (ret)
		return ret;

	ret = fst2_register_input(ts);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, fst2_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "requesting irq\n");

	/* after the irq, so a pending start is cancelled before it is freed */
	ret = devm_delayed_work_autocancel(dev, &ts->start_work,
					   fst2_start_work);
	if (ret)
		return ret;

	if (drm_is_panel_follower(dev)) {
		ts->follower.funcs = &fst2_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->follower);
		if (ret)
			return dev_err_probe(dev, ret, "following the panel\n");
		return 0;
	}

	ret = fst2_start(ts);
	if (ret)
		return dev_err_probe(dev, ret, "starting sensing\n");

	return 0;
}

static const struct of_device_id fst2_of_match[] = {
	{ .compatible = "st,fst2" },
	{ }
};
MODULE_DEVICE_TABLE(of, fst2_of_match);

static const struct spi_device_id fst2_id[] = {
	{ "fst2" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fst2_id);

static struct spi_driver fst2_driver = {
	.driver = {
		.name = "st-fst2",
		.of_match_table = fst2_of_match,
		.pm = pm_sleep_ptr(&fst2_pm_ops),
	},
	.id_table = fst2_id,
	.probe = fst2_probe,
};
module_spi_driver(fst2_driver);

MODULE_DESCRIPTION("STMicroelectronics FST2 SPI touchscreen driver");
MODULE_LICENSE("GPL");
