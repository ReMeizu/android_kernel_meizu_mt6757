/*
 * Meizu PRO 7 Standard (pro7s / M1792L, MT6757CD) main touchscreen driver.
 *
 * STMicroelectronics FingerTipS controller on i2c bus 4 (11017000.i2c),
 * slave address 0x49, chip id 0x3980.
 *
 * Reverse engineered from the live Flyme stock kernel:
 *   - DT node  i2c@11017000/fts_touch@49, compatible "st,fts"
 *   - dmesg    "Main_Touch STM[fts_get_fw_version:1719] (read 0x3980, ...)"
 *              "fw_version = 0893", "[ FTS ] config_id = 011F"
 *   - kallsyms fts_probe           ffffffffc0008ae378
 *              fts_get_fw_version   ffffffffc0008abc84 (approx)
 *              fts_event_handler    ffffffffc0008aa1c8
 *              fts_interrupt_handler ffffffffc0008a9350
 *              fts_command          ffffffffc0008aa3d0
 *              fts_enter_pointer_event_handler ffffffffc0008a91fc
 *              fts_leave_pointer_event_handler ffffffffc0008a913c
 *
 * Firmware upgrade from this driver is NOT implemented and is disabled at
 * compile time. The stock kernel re-flashed the FW with fts_fw_upgrade()
 * (dmesg: "no need to update"), which is unsafe for a bring-up tree.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/delay.h>
#include <linux/regulator/consumer.h>
#include <linux/pinctrl/consumer.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/err.h>
#include <linux/string.h>
#include <linux/fb.h>

/* Read back from the live chip, see dmesg lines 37..39. */
#define FTS_CHIP_ID			0x3980
#define FTS_FW_VERSION			0x0893
#define FTS_CONFIG_ID			0x011f

/*
 * HW register read command 0xB6 and register index 0x0007 are taken
 * from the fts_get_fw_version()/ft_rw_iic_drv path in the stock image:
 * wbuf = {0xB6, 0x00, 0x07}, then an 8-byte read, chip id in payload[1..2].
 */
#define FTS_CMD_HW_REG_R		0xb6
#define FTS_HWREG_CHIP_ID		0x0007
#define FTS_HWREG_FW_VER		0x0000
#define FTS_HWREG_CONFIG_ID		0x0002

/* Issued by the stock driver (verified from flyme-dmesg.txt 6.22s-6.89s). */
#define FTS_CMD_SLEEPIN			0x90
#define FTS_CMD_SLEEPOUT		0x91
#define FTS_CMD_SENSEOFF		0x92
#define FTS_CMD_SENSEON			0x93
#define FTS_CMD_FLUSHBUFFER		0xa1

/*
 * Disassembled from stock fts_event_handler @ 0xffffffc0008aa1c8:
 *   0x85 = READ_ONE_EVENT (2-msg repeated-START, 8 bytes; data[7] & 0x1F = remaining count)
 *   0x86 = READ_ALL_EVENT (2-msg repeated-START, left * 8 bytes)
 */
#define FTS_CMD_READ_ONE_EVENT		0x85
#define FTS_CMD_READ_ALL_EVENT		0x86
#define FTS_EVENT_SIZE			8
#define FTS_FIFO_MAX			32

/* Disassembled from stock fts_enter/leave_pointer_event_handler. */
#define FTS_EVT_NO_EVENT		0x00
#define FTS_EVT_ENTER_POINTER		0x03
#define FTS_EVT_LEAVE_POINTER		0x04
#define FTS_EVT_MOTION_POINTER		0x05
#define FTS_EVT_CONTROLLER_READY	0x10
#define FTS_EVT_SLEEPOUT_READY		0x11
#define FTS_EVT_STATUS			0x16

/*
 * Exact coordinate layout from stock fts_enter_pointer_event_handler
 * @ 0xffffffc0008a91fc:
 *   [0] event_id (0x03 enter, 0x04 leave, 0x05 motion)
 *   [1] touch_id = e[1] & 0x0f; touch_count = e[1] >> 4
 *   [2] x[11:4]
 *   [3] y[11:4]
 *   [4] x[3:0] in upper nibble (e[4] >> 4), y[3:0] in lower nibble (e[4] & 0x0f)
 *   [5] z (touch major/minor) = e[5] & 0x3f
 *   [7] left_event_count = e[7] & 0x1f
 */
#define FTS_COORD_ID(e)			((e)[1] & 0x0f)
#define FTS_COORD_COUNT(e)		(((e)[1] >> 4) & 0x0f)
#define FTS_COORD_X(e)			(((int)(e)[2] << 4) | (((e)[4] >> 4) & 0x0f))
#define FTS_COORD_Y(e)			(((int)(e)[3] << 4) | ((e)[4] & 0x0f))
#define FTS_COORD_Z(e)			((e)[5] & 0x3f)

/* 1080x1920 panel, lcm name d53g_fhd_dsi_cmd_sec in the stock DTB. */
#define FTS_MAX_X			1080
#define FTS_MAX_Y			1920
#define FTS_MAX_FINGERS			10

/*
 * Gesture mode of this controller, decoded from the stock driver in
 * stock-boot-Image (fts_set_gesture @0xffffffc0008a9954). The ST part does not
 * use the FocalTech 0xD0/0xD1 doze block of the rear panel; stock writes two
 * 6-byte pages and then the 0xAD command:
 *
 *   0xC2 06 FF FF FF FF      (then usleep_range(5000, 6000))
 *   0xC1 06 v1 v2 v3 00      (then usleep_range(5000, 6000))
 *   command 0xAD
 *
 * v1 bit1 is the single (double) tap enable, so double-tap-only programming is
 * "C1 06 02 00 00 00". Disabling writes the same pages with a zero mask.
 */
#define FTS_CMD_GESTURE_PAGE_MASK	0xc2
#define FTS_CMD_GESTURE_PAGE_EN		0xc1
#define FTS_CMD_GESTURE_ARM		0xad
#define FTS_GESTURE_TAP_EN		0x02

/*
 * Stock fts_gesture_event_handler @0xffffffc0008a8c3c dispatches on
 * event[1] and reports the keycode 624 for event[1] == 0x01; the event itself
 * arrives with event[0] == 0x20.
 */
#define FTS_EVT_GESTURE			0x20
#define FTS_GESTURE_DOUBLE_TAP		0x01
/* Keylayout/main_touch.kl maps scancode 624 to WAKEUP. */
#define KEY_DOUBLE_TAP			624

struct fts_ts_info {
	struct i2c_client *client;
	struct input_dev *input_dev;
	struct regulator *avdd;
	struct regulator *dvdd;
	int irq_gpio;
	int reset_gpio;
	int irq;
	u32 irq_flags;
	u32 reset_delay_ms;
	u32 reset_active_ms;
	struct mutex mutex;
	struct work_struct event_work;
	bool suspended;
	bool irq_off;
	/* off-screen double tap */
	bool gesture_enabled;
	bool gesture_armed;
	bool wake_armed;
	u32 gesture_key;
	u32 gesture_events;
	struct notifier_block fb_notif;
	/* sysfs one-shot transfer buffers, mirrors /sys/class/main_touch/fts_i2c */
	u8 xfer_buf[64];
	int xfer_len;
	int xfer_ret;
	struct class *cls;
	struct device *dev;
};

static int fts_read_buf(struct fts_ts_info *info, u8 *buf, int len)
{
	struct i2c_msg msg;
	int ret;

	msg.addr = info->client->addr;
	msg.flags = I2C_M_RD;
	msg.len = len;
	msg.buf = buf;

	ret = i2c_transfer(info->client->adapter, &msg, 1);
	if (ret < 0)
		return ret;

	return ret == 1 ? 0 : -EIO;
}

static int fts_write_buf(struct fts_ts_info *info, const u8 *buf, int len)
{
	struct i2c_msg msg;
	int ret;

	msg.addr = info->client->addr;
	msg.flags = 0;
	msg.len = len;
	msg.buf = (u8 *)buf;

	ret = i2c_transfer(info->client->adapter, &msg, 1);
	if (ret < 0)
		return ret;

	return ret == 1 ? 0 : -EIO;
}

static int fts_read_hw_reg(struct fts_ts_info *info, u16 reg, u8 *buf, int len)
{
	u8 wbuf[3] = { FTS_CMD_HW_REG_R, reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{
			.addr = info->client->addr,
			.flags = 0,
			.len = sizeof(wbuf),
			.buf = wbuf,
		},
		{
			.addr = info->client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(info->client->adapter, msgs, 2);
	if (ret != 2) {
		dev_err(&info->client->dev, "fts hw reg 0x%04x read err %d\n",
			reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int fts_command(struct fts_ts_info *info, u8 cmd)
{
	struct i2c_msg msg;
	u8 buf = cmd;
	int ret;

	msg.addr = info->client->addr;
	msg.flags = 0;
	msg.len = 1;
	msg.buf = &buf;

	ret = i2c_transfer(info->client->adapter, &msg, 1);

	dev_dbg(&info->client->dev, "fts: issued command 0x%02x, ret %d\n",
		cmd, ret);

	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

static void fts_reset(struct fts_ts_info *info, bool active)
{
	/* DT says reset-on-state = 0 (active low), reset-active-ms = 20. */
	if (gpio_is_valid(info->reset_gpio))
		gpio_set_value_cansleep(info->reset_gpio, active ? 0 : 1);
	if (active)
		msleep(info->reset_active_ms);
}

static int fts_hw_reset(struct fts_ts_info *info)
{
	fts_reset(info, true);
	fts_reset(info, false);
	/* DT touch,reset-delay-ms = 100. */
	msleep(info->reset_delay_ms);
	return 0;
}

static int fts_get_fw_version(struct fts_ts_info *info)
{
	struct device *dev = &info->client->dev;
	u8 buf[FTS_EVENT_SIZE];
	u16 chip_id;
	int ret;

	memset(buf, 0, sizeof(buf));
	ret = fts_read_hw_reg(info, FTS_HWREG_CHIP_ID, buf, sizeof(buf));
	if (ret) {
		dev_err(dev, "cannot read chip id: %d\n", ret);
		return ret;
	}

	chip_id = (buf[1] << 8) | buf[2];
	dev_info(dev, "(read 0x%04x, expected 0x%04x, raw=%*ph)\n",
		 chip_id, FTS_CHIP_ID, (int)sizeof(buf), buf);
	if (chip_id != FTS_CHIP_ID) {
		dev_err(dev, "unexpected controller, aborting\n");
		return -ENODEV;
	}

	memset(buf, 0, sizeof(buf));
	if (fts_read_hw_reg(info, FTS_HWREG_FW_VER, buf, sizeof(buf)) == 0)
		dev_info(dev, "fw_version = %02x%02x\n", buf[4], buf[5]);

	memset(buf, 0, sizeof(buf));
	if (fts_read_hw_reg(info, FTS_HWREG_CONFIG_ID, buf, sizeof(buf)) == 0)
		dev_info(dev, "[ FTS ] config_id = %02x%02x\n", buf[4], buf[5]);

	return 0;
}

static int fts_read_reg(struct fts_ts_info *info, const u8 *cmd, int cmd_len,
			u8 *data, int data_len)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = info->client->addr,
			.flags = 0,
			.len = cmd_len,
			.buf = (u8 *)cmd,
		},
		{
			.addr = info->client->addr,
			.flags = I2C_M_RD,
			.len = data_len,
			.buf = data,
		},
	};
	int ret;

	ret = i2c_transfer(info->client->adapter, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int fts_systemreset(struct fts_ts_info *info)
{
	u8 cmd[4] = { FTS_CMD_HW_REG_R, 0x00, 0x23, 0x01 };
	int ret;

	ret = fts_write_buf(info, cmd, sizeof(cmd));
	msleep(20);
	return ret;
}

static int fts_interrupt_set(struct fts_ts_info *info, bool enable)
{
	u8 cmd[4] = { FTS_CMD_HW_REG_R, 0x00, 0x1c, enable ? 0x41 : 0x00 };

	return fts_write_buf(info, cmd, sizeof(cmd));
}

/*
 * Off-screen double tap.
 *
 * The stock main-touch driver has no dev_pm_ops and no i2c_driver
 * suspend/resume at all; gesture mode is armed only from its fb notifier on
 * FB_BLANK_POWERDOWN, the controller stays powered (vgp2/vcamd2 are never
 * disabled on that path) and the level-low EINT is left enabled, armed as a
 * wake source.
 */
static void fts_release_slots(struct fts_ts_info *info)
{
	struct input_dev *input = info->input_dev;
	int id;

	for (id = 0; id < FTS_MAX_FINGERS; id++) {
		input_mt_slot(input, id);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
	}
	input_report_key(input, BTN_TOUCH, 0);
	input_report_key(input, BTN_TOOL_FINGER, 0);
	input_sync(input);
}

static int fts_gesture_write_page(struct fts_ts_info *info, const u8 *page)
{
	int ret;

	ret = fts_write_buf(info, page, 6);
	/* Stock sleeps 5-6 ms between the two transfers. */
	usleep_range(5000, 6000);

	return ret;
}

/* Stock sequence of fts_set_gesture(), see the defines above. */
static int fts_gesture_set(struct fts_ts_info *info)
{
	static const u8 mask_page[6] = {
		FTS_CMD_GESTURE_PAGE_MASK, 0x06, 0xff, 0xff, 0xff, 0xff
	};
	u8 en_page[6] = { FTS_CMD_GESTURE_PAGE_EN, 0x06, FTS_GESTURE_TAP_EN,
			  0x00, 0x00, 0x00 };
	int ret;

	ret = fts_gesture_write_page(info, mask_page);
	if (ret)
		return ret;
	ret = fts_gesture_write_page(info, en_page);
	if (ret)
		return ret;

	return fts_command(info, FTS_CMD_GESTURE_ARM);
}

static void fts_gesture_report(struct fts_ts_info *info, const u8 *evt)
{
	struct device *dev = &info->client->dev;
	struct input_dev *input = info->input_dev;

	if (evt[1] != FTS_GESTURE_DOUBLE_TAP) {
		dev_info_ratelimited(dev, "gesture 0x%02x is not mapped\n",
				     evt[1]);
		return;
	}

	if (!info->gesture_enabled) {
		dev_info_ratelimited(dev, "double tap ignored, gesture off\n");
		return;
	}

	info->gesture_key = KEY_DOUBLE_TAP;
	info->gesture_events++;
	dev_info(dev, "double tap -> key %u\n", KEY_DOUBLE_TAP);

	/* Stock presses and releases the key in the same report. */
	input_report_key(input, KEY_DOUBLE_TAP, 1);
	input_report_key(input, KEY_DOUBLE_TAP, 0);

	pm_wakeup_event(dev, 1000);
	if (info->dev)
		sysfs_notify(&info->dev->kobj, NULL, "gesture_data");
}

static void fts_arm_gesture(struct fts_ts_info *info)
{
	struct device *dev = &info->client->dev;

	mutex_lock(&info->mutex);
	if (info->gesture_armed) {
		mutex_unlock(&info->mutex);
		return;
	}

	fts_release_slots(info);

	if (!info->gesture_enabled) {
		mutex_unlock(&info->mutex);
		return;
	}

	if (fts_gesture_set(info)) {
		dev_warn(dev, "controller refused gesture mode\n");
		mutex_unlock(&info->mutex);
		return;
	}

	info->wake_armed = enable_irq_wake(info->irq) == 0;
	if (!info->wake_armed)
		dev_warn(dev, "cannot arm irq %d as wake source\n", info->irq);

	info->gesture_armed = true;
	dev_info(dev, "blank: gesture mode armed\n");
	mutex_unlock(&info->mutex);
}

/*
 * Stock leaves gesture mode with SLEEPIN, msleep(20), irq_set_irq_wake
 * off, a system reset ({B6,00,23,01}, msleep(10)), SLEEPOUT, the wait for the
 * SLEEPOUT_READY event and SENSEON. No regulator or reset-gpio cycling.
 */
static void fts_disarm_gesture(struct fts_ts_info *info)
{
	struct device *dev = &info->client->dev;

	mutex_lock(&info->mutex);
	if (!info->gesture_armed) {
		mutex_unlock(&info->mutex);
		return;
	}

	fts_release_slots(info);

	fts_command(info, FTS_CMD_SLEEPIN);
	msleep(20);

	if (info->wake_armed) {
		disable_irq_wake(info->irq);
		info->wake_armed = false;
	}
	info->gesture_armed = false;

	fts_systemreset(info);
	msleep(50);
	fts_command(info, FTS_CMD_SLEEPOUT);
	msleep(50);
	fts_command(info, FTS_CMD_FLUSHBUFFER);
	fts_command(info, FTS_CMD_SENSEON);
	fts_interrupt_set(info, true);

	dev_info(dev, "unblank: gesture mode off\n");
	mutex_unlock(&info->mutex);
}

static int fts_fb_notifier_callback(struct notifier_block *nb,
				    unsigned long val, void *data)
{
	struct fts_ts_info *info = container_of(nb, struct fts_ts_info,
						fb_notif);
	struct fb_event *evdata = data;
	int blank;

	if (val != FB_EVENT_BLANK || !evdata || !evdata->data)
		return NOTIFY_DONE;
	if (!evdata->info || evdata->info->node != 0)
		return NOTIFY_DONE;

	blank = *(int *)evdata->data;
	if (blank == FB_BLANK_POWERDOWN)
		fts_arm_gesture(info);
	else if (blank == FB_BLANK_UNBLANK)
		fts_disarm_gesture(info);

	return NOTIFY_OK;
}

static void fts_report_point(struct fts_ts_info *info, const u8 *evt, bool active)
{
	struct input_dev *input = info->input_dev;
	int id = FTS_COORD_ID(evt);
	int count = FTS_COORD_COUNT(evt);
	int x, y, z;

	if (id >= FTS_MAX_FINGERS)
		return;

	input_mt_slot(input, id);
	input_mt_report_slot_state(input, MT_TOOL_FINGER, active);

	if (!active) {
		if (count == 0) {
			input_report_key(input, BTN_TOUCH, 0);
			input_report_key(input, BTN_TOOL_FINGER, 0);
		}
		return;
	}

	x = FTS_COORD_X(evt);
	y = FTS_COORD_Y(evt);
	z = FTS_COORD_Z(evt);
	if (x >= FTS_MAX_X)
		x = FTS_MAX_X - 1;
	if (y >= FTS_MAX_Y)
		y = FTS_MAX_Y - 1;
	if (z == 0)
		z = 1;

	if (count == 1) {
		input_report_key(input, BTN_TOUCH, 1);
		input_report_key(input, BTN_TOOL_FINGER, 1);
	}
	input_report_abs(input, ABS_MT_POSITION_X, x);
	input_report_abs(input, ABS_MT_POSITION_Y, y);
	input_report_abs(input, ABS_MT_TOUCH_MAJOR, z);
	input_report_abs(input, ABS_MT_TOUCH_MINOR, z);
	input_report_abs(input, ABS_MT_PRESSURE, z);
}

static bool fts_handle_event(struct fts_ts_info *info, const u8 *evt)
{
	switch (evt[0]) {
	case FTS_EVT_NO_EVENT:
		return false;
	case FTS_EVT_ENTER_POINTER:
	case FTS_EVT_MOTION_POINTER:
		fts_report_point(info, evt, true);
		return true;
	case FTS_EVT_LEAVE_POINTER:
		fts_report_point(info, evt, false);
		return true;
	case FTS_EVT_CONTROLLER_READY:
	case FTS_EVT_SLEEPOUT_READY:
	case FTS_EVT_STATUS:
		dev_dbg(&info->client->dev, "status event 0x%02x %*ph\n",
			evt[0], FTS_EVENT_SIZE, evt);
		return false;
	case FTS_EVT_GESTURE:
		fts_gesture_report(info, evt);
		return true;
	default:
		dev_dbg(&info->client->dev, "event 0x%02x ignored\n", evt[0]);
		return false;
	}
}

static void fts_drain_events(struct fts_ts_info *info)
{
	struct device *dev = &info->client->dev;
	u8 data[FTS_EVENT_SIZE * FTS_FIFO_MAX];
	u8 cmd;
	int left, total, i, ret;
	bool dirty = false;

	mutex_lock(&info->mutex);
	if (info->suspended && !info->gesture_armed) {
		mutex_unlock(&info->mutex);
		return;
	}

	memset(data, 0, FTS_EVENT_SIZE);
	cmd = FTS_CMD_READ_ONE_EVENT;
	ret = fts_read_reg(info, &cmd, 1, data, FTS_EVENT_SIZE);
	if (ret) {
		dev_err_ratelimited(dev, "event read(0x85) failed: %d\n", ret);
		mutex_unlock(&info->mutex);
		return;
	}

	left = data[7] & 0x1f;
	if (left > FTS_FIFO_MAX - 1)
		left = FTS_FIFO_MAX - 1;

	if (left > 0) {
		cmd = FTS_CMD_READ_ALL_EVENT;
		ret = fts_read_reg(info, &cmd, 1, data + FTS_EVENT_SIZE,
				   left * FTS_EVENT_SIZE);
		if (ret) {
			dev_err_ratelimited(dev, "event read(0x86,%d) failed: %d\n",
					    left, ret);
			left = 0;
		}
	}

	total = 1 + left;
	for (i = 0; i < total; i++) {
		const u8 *evt = data + i * FTS_EVENT_SIZE;

		if (evt[0] == FTS_EVT_NO_EVENT)
			break;
		if (fts_handle_event(info, evt))
			dirty = true;
	}

	if (dirty)
		input_sync(info->input_dev);
	mutex_unlock(&info->mutex);
}

static void fts_event_work(struct work_struct *work)
{
	struct fts_ts_info *info =
		container_of(work, struct fts_ts_info, event_work);

	fts_drain_events(info);
}

/*
 * Threaded IRQ handler with IRQF_ONESHOT: IRQ stays masked by genirq until
 * fts_drain_events() finishes draining the chip FIFO and deasserting INT,
 * preventing any level-triggered IRQ storm on mt-eint 6 Level.
 */
static irqreturn_t fts_interrupt_handler(int irq, void *handle)
{
	struct fts_ts_info *info = handle;

	fts_drain_events(info);
	return IRQ_HANDLED;
}

static int fts_power_on(struct fts_ts_info *info)
{
	int ret;

	if (!IS_ERR_OR_NULL(info->avdd)) {
		regulator_set_voltage(info->avdd, 3300000, 3300000);
		ret = regulator_enable(info->avdd);
		if (ret)
			return ret;
	}
	if (!IS_ERR_OR_NULL(info->dvdd)) {
		/*
		 * Do not clamp dvdd (vcamd2) voltage to [1.8V, 1.8V]: vcamd2
		 * is shared with front camera vcamd_sub-supply (1.2V). Keep
		 * it enabled so camera power-off cannot cut touch power while
		 * still permitting SUB_DVDD voltage requests.
		 */
		ret = regulator_enable(info->dvdd);
		if (ret) {
			regulator_disable(info->avdd);
			return ret;
		}
	}
	msleep(10);
	return 0;
}

static void fts_power_off(struct fts_ts_info *info)
{
	if (!IS_ERR_OR_NULL(info->dvdd))
		regulator_disable(info->dvdd);
	if (!IS_ERR_OR_NULL(info->avdd))
		regulator_disable(info->avdd);
}

static ssize_t fts_show_xfer(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);
	int i, n = 0;

	n += scnprintf(buf + n, PAGE_SIZE - n, "ret=%d len=%d\n",
		       info->xfer_ret, info->xfer_len);
	for (i = 0; i < info->xfer_len && n < PAGE_SIZE - 4; i++)
		n += scnprintf(buf + n, PAGE_SIZE - n, "%02x ", info->xfer_buf[i]);
	if (info->xfer_len)
		n += scnprintf(buf + n, PAGE_SIZE - n, "\n");

	return n;
}

static int fts_parse_hex(const char *str, u8 *out, int max)
{
	int i = 0;
	unsigned int v;

	while (i < max && *str) {
		while (*str == ' ' || *str == '\n' || *str == '\t')
			str++;
		if (!*str)
			break;
		if (sscanf(str, "%2x", &v) != 1)
			break;
		out[i++] = (u8)v;
		str += 2;
	}
	return i;
}

static ssize_t fts_store_write(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);
	int len = fts_parse_hex(buf, info->xfer_buf, sizeof(info->xfer_buf));

	if (len <= 0)
		return -EINVAL;

	info->xfer_len = len;
	info->xfer_ret = fts_write_buf(info, info->xfer_buf, len);

	return count;
}

static ssize_t fts_store_read(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);
	int len = fts_parse_hex(buf, info->xfer_buf, sizeof(info->xfer_buf));

	if (len <= 0)
		return -EINVAL;

	info->xfer_ret = fts_write_buf(info, info->xfer_buf, len);
	if (info->xfer_ret)
		return count;

	info->xfer_len = len;
	info->xfer_ret = fts_read_buf(info, info->xfer_buf, len);
	if (info->xfer_ret)
		info->xfer_len = 0;

	return count;
}

static DEVICE_ATTR(iread, S_IWUSR, NULL, fts_store_read);
static DEVICE_ATTR(iread_result, S_IRUGO, fts_show_xfer, NULL);
static DEVICE_ATTR(iwr, S_IWUSR, NULL, fts_store_read);
static DEVICE_ATTR(iwr_result, S_IRUGO, fts_show_xfer, NULL);
static DEVICE_ATTR(iwrite, S_IWUSR, NULL, fts_store_write);
static DEVICE_ATTR(iwrite_result, S_IRUGO, fts_show_xfer, NULL);

/*
 * Stock exposes gesture_control (0664) and gesture_data (0444) in the
 * same class/device; ours takes 0/1 instead of the vendor mask bytes.
 */
static ssize_t fts_show_gesture_control(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 info->gesture_enabled ? 1 : 0);
}

static ssize_t fts_store_gesture_control(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	mutex_lock(&info->mutex);
	info->gesture_enabled = val ? true : false;
	mutex_unlock(&info->mutex);

	dev_info(dev, "gesture control %d\n", info->gesture_enabled);

	return count;
}

static ssize_t fts_show_gesture_data(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);
	u32 key = info->gesture_key;

	info->gesture_key = 0;

	return scnprintf(buf, PAGE_SIZE, "%u\n", key);
}

static DEVICE_ATTR(gesture_control, S_IRUGO | S_IWUSR,
		   fts_show_gesture_control, fts_store_gesture_control);
static DEVICE_ATTR(gesture_data, S_IRUGO, fts_show_gesture_data, NULL);

static struct attribute *fts_sysfs_attrs[] = {
	&dev_attr_iread.attr,
	&dev_attr_iread_result.attr,
	&dev_attr_iwr.attr,
	&dev_attr_iwr_result.attr,
	&dev_attr_iwrite.attr,
	&dev_attr_iwrite_result.attr,
	&dev_attr_gesture_control.attr,
	&dev_attr_gesture_data.attr,
	NULL,
};

static struct attribute_group fts_sysfs_group = {
	.attrs = fts_sysfs_attrs,
};

static int fts_create_sysfs(struct fts_ts_info *info)
{
	/* /sys/class/main_touch/fts_i2c exists on the live device. */
	info->cls = class_create(THIS_MODULE, "main_touch");
	if (IS_ERR(info->cls)) {
		int ret = PTR_ERR(info->cls);

		info->cls = NULL;
		dev_warn(&info->client->dev, "no main_touch class: %d\n", ret);
		return 0;
	}

	info->dev = device_create(info->cls, &info->client->dev, 0, info,
				  "fts_i2c");
	if (IS_ERR(info->dev)) {
		int ret = PTR_ERR(info->dev);

		info->dev = NULL;
		class_destroy(info->cls);
		info->cls = NULL;
		dev_warn(&info->client->dev, "no fts_i2c device: %d\n", ret);
		return 0;
	}

	if (sysfs_create_group(&info->dev->kobj, &fts_sysfs_group))
		dev_warn(&info->client->dev, "no fts_i2c attributes\n");

	return 0;
}

static void fts_remove_sysfs(struct fts_ts_info *info)
{
	if (info->dev) {
		sysfs_remove_group(&info->dev->kobj, &fts_sysfs_group);
		device_destroy(info->cls, 0);
		info->dev = NULL;
	}
	if (info->cls) {
		class_destroy(info->cls);
		info->cls = NULL;
	}
}

static int fts_parse_dt(struct fts_ts_info *info, struct device *dev)
{
	struct device_node *np = dev->of_node;
	const char *name;

	info->irq_gpio = of_get_named_gpio(np, "touch,irq-gpio", 0);
	if (!gpio_is_valid(info->irq_gpio)) {
		dev_err(dev, "no touch,irq-gpio\n");
		return -EINVAL;
	}

	info->reset_gpio = of_get_named_gpio(np, "touch,reset-gpio", 0);
	if (!gpio_is_valid(info->reset_gpio)) {
		dev_err(dev, "no touch,reset-gpio\n");
		return -EINVAL;
	}

	info->reset_delay_ms = 100;
	info->reset_active_ms = 20;
	info->irq_flags = IRQF_TRIGGER_FALLING;
	of_property_read_u32(np, "touch,reset-delay-ms", &info->reset_delay_ms);
	of_property_read_u32(np, "touch,reset-active-ms", &info->reset_active_ms);
	of_property_read_u32(np, "touch,irq-flags", &info->irq_flags);

	/* Touch,pwr-avdd-name = "vgp2", touch,pwr-dvdd-name = "vcamd2". */
	info->avdd = NULL;
	info->dvdd = NULL;
	if (!of_property_read_string(np, "touch,pwr-avdd-name", &name)) {
		info->avdd = regulator_get(dev, name);
		if (IS_ERR(info->avdd)) {
			dev_warn(dev, "no regulator %s: %ld\n", name,
				 PTR_ERR(info->avdd));
			info->avdd = NULL;
		}
	}
	if (!of_property_read_string(np, "touch,pwr-dvdd-name", &name)) {
		info->dvdd = regulator_get(dev, name);
		if (IS_ERR(info->dvdd)) {
			dev_warn(dev, "no regulator %s: %ld\n", name,
				 PTR_ERR(info->dvdd));
			info->dvdd = NULL;
		}
	}

	info->irq = info->client->irq;
	if (info->irq <= 0)
		info->irq = gpio_to_irq(info->irq_gpio);
	if (info->irq <= 0) {
		dev_err(dev, "no irq\n");
		return -EINVAL;
	}

	return 0;
}

static void fts_free_regulators(struct fts_ts_info *info)
{
	if (!IS_ERR_OR_NULL(info->dvdd))
		regulator_put(info->dvdd);
	if (!IS_ERR_OR_NULL(info->avdd))
		regulator_put(info->avdd);
	info->dvdd = NULL;
	info->avdd = NULL;
}

static int fts_input_setup(struct fts_ts_info *info)
{
	struct input_dev *input;
	int ret;

	input = devm_input_allocate_device(&info->client->dev);
	if (!input)
		return -ENOMEM;

	input->name = "main_touch";	/* From the stock input device */
	input->id.bustype = BUS_I2C;
	input->dev.parent = &info->client->dev;

	set_bit(EV_SYN, input->evbit);
	set_bit(EV_KEY, input->evbit);
	set_bit(EV_ABS, input->evbit);
	set_bit(BTN_TOUCH, input->keybit);
	set_bit(BTN_TOOL_FINGER, input->keybit);
	set_bit(INPUT_PROP_DIRECT, input->propbit);
	/* Stock also reports the double-tap scancode from this device. */
	input_set_capability(input, EV_KEY, KEY_DOUBLE_TAP);

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, FTS_MAX_X - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, FTS_MAX_Y - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 0x3f, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 0x3f, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 0x3f, 0, 0);

	ret = input_mt_init_slots(input, FTS_MAX_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ret = input_register_device(input);
	if (ret)
		return ret;

	info->input_dev = input;
	return 0;
}

static int fts_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct fts_ts_info *info;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(dev, "i2c adapter lacks plain transfers\n");
		return -EIO;
	}

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->client = client;
	mutex_init(&info->mutex);
	INIT_WORK(&info->event_work, fts_event_work);
	i2c_set_clientdata(client, info);

	/* double tap is enabled by default; the EINT is its only wake source */
	info->gesture_enabled = true;
	device_init_wakeup(dev, true);

	dev_info(dev, "Main_Touch STM fts tp driver probe begin\n");

	ret = fts_parse_dt(info, dev);
	if (ret)
		return ret;

	ret = devm_gpio_request(dev, info->reset_gpio, "fts_reset");
	if (ret) {
		dev_err(dev, "cannot request reset gpio %d\n", info->reset_gpio);
		return ret;
	}
	ret = devm_gpio_request(dev, info->irq_gpio, "fts_irq");
	if (ret) {
		dev_err(dev, "cannot request irq gpio %d\n", info->irq_gpio);
		return ret;
	}
	gpio_direction_output(info->reset_gpio, 1);
	gpio_direction_input(info->irq_gpio);

	{
		struct pinctrl *pctl = devm_pinctrl_get(dev);
		if (!IS_ERR_OR_NULL(pctl)) {
			struct pinctrl_state *st;
			st = pinctrl_lookup_state(pctl, "state_tp_v18_output1");
			if (!IS_ERR_OR_NULL(st))
				pinctrl_select_state(pctl, st);
			st = pinctrl_lookup_state(pctl, "state_tp_eint_as_int");
			if (!IS_ERR_OR_NULL(st))
				pinctrl_select_state(pctl, st);
			st = pinctrl_lookup_state(pctl, "state_tp_rst_output1");
			if (!IS_ERR_OR_NULL(st))
				pinctrl_select_state(pctl, st);
		}
	}

	ret = fts_power_on(info);
	if (ret) {
		dev_err(dev, "cannot power on: %d\n", ret);
		goto err_reg;
	}

	fts_hw_reset(info);

	ret = fts_get_fw_version(info);
	if (ret)
		goto err_power;

	ret = fts_input_setup(info);
	if (ret)
		goto err_power;

	fts_systemreset(info);
	msleep(70);
	ret = fts_command(info, FTS_CMD_SLEEPOUT);
	if (ret)
		dev_warn(dev, "sleepout failed: %d\n", ret);
	msleep(50);
	ret = fts_command(info, FTS_CMD_FLUSHBUFFER);
	if (ret)
		dev_warn(dev, "flushbuffer failed: %d\n", ret);
	ret = fts_command(info, FTS_CMD_SENSEON);
	if (ret)
		dev_warn(dev, "senseon failed: %d\n", ret);
	ret = fts_interrupt_set(info, true);
	if (ret)
		dev_warn(dev, "interrupt_set failed: %d\n", ret);

	ret = devm_request_threaded_irq(dev, info->irq, NULL,
					fts_interrupt_handler,
					info->irq_flags | IRQF_ONESHOT,
					"fts_ts", info);
	if (ret) {
		dev_err(dev, "cannot request irq %d: %d\n", info->irq, ret);
		goto err_input;
	}

	fts_create_sysfs(info);

	info->fb_notif.notifier_call = fts_fb_notifier_callback;
	if (fb_register_client(&info->fb_notif))
		dev_warn(dev, "cannot register fb notifier\n");

	dev_info(dev, "Main_Touch STM fts tp driver probe done\n");
	return 0;

err_input:
	input_unregister_device(info->input_dev);
	info->input_dev = NULL;
err_power:
	fts_power_off(info);
err_reg:
	fts_free_regulators(info);
	return ret;
}

static int fts_remove(struct i2c_client *client)
{
	struct fts_ts_info *info = i2c_get_clientdata(client);

	fb_unregister_client(&info->fb_notif);
	fts_remove_sysfs(info);
	disable_irq(info->irq);
	cancel_work_sync(&info->event_work);
	input_unregister_device(info->input_dev);
	fts_power_off(info);
	fts_free_regulators(info);

	return 0;
}

static int fts_suspend(struct device *dev)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);

	/*
	 * fts_drain_events() takes info->mutex, so the work has to be drained
	 * before the mutex is taken here.
	 */
	cancel_work_sync(&info->event_work);

	mutex_lock(&info->mutex);
	info->suspended = true;

	/*
	 * Stock keeps the controller powered and its EINT armed while
	 * gesture mode is active - the fb notifier owns that state, so there
	 * is nothing to tear down here.
	 */
	if (info->gesture_armed) {
		mutex_unlock(&info->mutex);
		return 0;
	}

	disable_irq(info->irq);
	info->irq_off = true;
	fts_reset(info, true);
	fts_power_off(info);
	mutex_unlock(&info->mutex);

	return 0;
}

static int fts_resume(struct device *dev)
{
	struct fts_ts_info *info = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&info->mutex);
	/* an armed controller stays in doze mode; the fb notifier owns it */
	if (!info->gesture_armed && info->irq_off) {
		ret = fts_power_on(info);
		if (!ret) {
			fts_hw_reset(info);
			fts_systemreset(info);
			msleep(70);
			fts_command(info, FTS_CMD_SLEEPOUT);
			msleep(50);
			fts_command(info, FTS_CMD_FLUSHBUFFER);
			fts_command(info, FTS_CMD_SENSEON);
			fts_interrupt_set(info, true);
		}
		enable_irq(info->irq);
		info->irq_off = false;
	}
	info->suspended = false;
	mutex_unlock(&info->mutex);

	return ret;
}

static const struct dev_pm_ops fts_pm_ops = {
	.suspend = fts_suspend,
	.resume = fts_resume,
};

static const struct i2c_device_id fts_id_table[] = {
	{ "fts_ts", 0 },
	{ "st,fts", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, fts_id_table);

static const struct of_device_id fts_of_match[] = {
	{ .compatible = "st,fts" },
	{ }
};
MODULE_DEVICE_TABLE(of, fts_of_match);

static struct i2c_driver fts_driver = {
	.driver = {
		.name = "fts_ts",
		.owner = THIS_MODULE,
		.of_match_table = fts_of_match,
		.pm = &fts_pm_ops,
	},
	.probe = fts_probe,
	.remove = fts_remove,
	.id_table = fts_id_table,
};

module_i2c_driver(fts_driver);

MODULE_DESCRIPTION("Meizu PRO 7 main touchscreen (ST FingerTipS) driver");
MODULE_AUTHOR("Mistral Vibe");
MODULE_LICENSE("GPL");
