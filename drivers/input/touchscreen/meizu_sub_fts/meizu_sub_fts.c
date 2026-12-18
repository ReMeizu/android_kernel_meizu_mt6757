/*
 * Meizu PRO 7 Standard (pro7s / M1792L, MT6757CD) rear touchscreen driver.
 *
 * FocalTech "sub_fts" controller on i2c bus 4 (11017000.i2c), slave address
 * 0x38. It drives the small capacitive area on the back of the phone, exposed
 * as input device "sub_touch" and as /sys/class/meizu/sub_tp.
 *
 * Reverse engineered facts from the live Flyme stock kernel:
 *   - DT node i2c@11017000/sub_touch@38, compatible "focaltech,sub_fts"
 *     regulator "vmch", irq <&pio 9 0>, reset <&pio 107 0>,
 *     display/panel coords 0..240 x 0..536, num-max-touches 10,
 *     hard/soft reset delay 200 ms, "focaltech,no-force-update".
 *   - dmesg:  "sub_touch 4-0038: lcd_id 0x31 , fw_ver 0x15"
 *   - kallsyms: fts_ts_probe         0xffffffc000895fe0
 *               fts_read_Touchdata   0xffffffc000895658
 *               fts_write_reg        0xffffffc000895bf8
 *               fts_read_reg         0xffffffc000895c9c
 *               fts_touch_irq_work   0xffffffc0008957f0
 *   - fts_read_Touchdata() divides the payload length by 6 (0x88888889 magic),
 *     so one touch record is exactly 6 bytes and the region read is 0x3f bytes.
 *
 * Firmware update is compiled out by default: the stock driver had
 * focaltech,fw-name "FT_Upgrade_App.i" but this tree must never reflash the
 * controller during bring-up.
 *
 * Off-screen gestures: the stock driver carries Flyme's rear gesture engine
 * (focal_fts_gesture_control_*, fts_gesture_event_handler). We reproduce the
 * part that is a documented FocalTech doze/gesture block: the controller is
 * kept powered in gesture mode across suspend, the EINT stays armed as a wake
 * source, register 0xD3 is decoded in the irq work and the stock scancodes
 * 624 (double tap) / 640..643 (swipes) are reported as EV_KEY. The
 * gesture_control attribute below is the userspace knob.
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
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/err.h>
#include <linux/fb.h>

/* FocalTech register map (stock fts_write_reg/fts_read_reg helpers). */
#define FTS_REG_FW_VERSION		0xa6
#define FTS_REG_CHIP_ID			0xa3
#define FTS_REG_POWER_MODE		0xa5
#define FTS_REG_LCD_ID			0xa8

/*
 * Off-screen gestures. The register block below is the FocalTech doze/gesture
 * block exactly as this tree's main-panel driver drives it
 * (drivers/input/touchscreen/mediatek/FT8716: FT_GESTRUE_MODE_SWITCH_REG,
 * FTS_GESTURE_OUTPUT_ADRESS 0xD3, focaltech_gesture.c reading an 8-byte
 * header where byte 0 is the gesture id and byte 1 the point count):
 *   0xA5 power mode        (0x00 = active)
 *   0xD0 gesture mode      (write 0x01, poll until it reads back 0x01)
 *   0xD1/0xD2/0xD6         gesture enable masks
 *   0xD3 gesture report    id, points, then 4-byte x/y records
 */
#define FTS_REG_GESTURE_MODE		0xd0
#define FTS_REG_GESTURE_EN1		0xd1
#define FTS_REG_GESTURE_EN2		0xd2
#define FTS_REG_GESTURE_DATA		0xd3
#define FTS_REG_GESTURE_EN6		0xd6
#define FTS_GESTURE_HEADER_LEN		8

/* Gesture ids, same numbering as FT8716 focaltech_core.h. */
#define FTS_GEST_LEFT			0x20
#define FTS_GEST_RIGHT			0x21
#define FTS_GEST_UP			0x22
#define FTS_GEST_DOWN			0x23
#define FTS_GEST_DOUBLECLICK		0x24

/*
 * (stock /system/usr/keylayout/sub_touch.kl): the rear panel's gesture
 * scancodes. The VICE* names live only in Flyme's libinput; Android 13 maps
 * 624 to WAKEUP in our sub_touch.kl instead.
 */
#define KEY_VICEDOUBLETAP		624
#define KEY_VICEONECETAP		625
#define KEY_VICELONGPRESS		626
#define KEY_VICESWIPEXLEFT		640
#define KEY_VICESWIPEXRIGHT		641
#define KEY_VICESWIPEYUP		642
#define KEY_VICESWIPEYDOWN		643

/* gesture_control bits, in scancode order 624,625,626,640..643 */
#define SUB_FTS_GESTURE_MASK_ALL	0x7f
#define SUB_FTS_GESTURE_MASK_DEFAULT	0x01	/* double tap */

/* INFERENCE: standard FocalTech touch data framing. */
#define FTS_REG_TD_STATUS		0x02
#define FTS_POINT_SIZE			6
#define FTS_MAX_TOUCHES			10
#define FTS_TD_READ_LEN			(1 + FTS_POINT_SIZE * FTS_MAX_TOUCHES + 2)
#define FTS_MAX_EVENTS			20

/* DT display-coords <0 0 0xf0 0x218> = 240 x 536. */
#define SUB_MAX_X			240
#define SUB_MAX_Y			536

#define FTS_EVENT_DOWN			0x00
#define FTS_EVENT_UP			0x01
#define FTS_EVENT_CONTACT		0x02
#define FTS_EVENT_NONE			0x03

struct sub_fts_data {
	struct i2c_client *client;
	struct input_dev *input_dev;
	struct regulator *vdd;
	int irq_gpio;
	int reset_gpio;
	int irq;
	u32 irq_flags;
	u32 reset_delay_ms;
	u32 max_touches;
	unsigned long down_ids;
	struct mutex mutex;
	struct work_struct report_work;
	struct notifier_block fb_notif;
	bool suspended;
	bool irq_off;
	bool gesture_armed;
	bool wake_armed;
	bool fb_blanked;
	u32 gesture_mask;
	u8 last_gesture;
	u32 gesture_events;
	u8 xfer_buf[FTS_TD_READ_LEN];
	int xfer_len;
	int xfer_ret;
	struct class *cls;
	struct device *dev;
};

static int sub_fts_read_reg(struct sub_fts_data *ts, u8 reg, u8 *val)
{
	struct i2c_client *client = ts->client;
	struct i2c_msg msgs[2];
	int ret;

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 1;
	msgs[0].buf = &reg;

	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = 1;
	msgs[1].buf = val;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret < 0)
		return ret;

	return ret == 2 ? 0 : -EIO;
}

static int sub_fts_write_reg(struct sub_fts_data *ts, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_client *client = ts->client;
	struct i2c_msg msg;
	int ret;

	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = 2;
	msg.buf = buf;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;

	return ret == 1 ? 0 : -EIO;
}

static int sub_fts_read_buf(struct sub_fts_data *ts, u8 reg, u8 *buf, int len)
{
	struct i2c_client *client = ts->client;
	struct i2c_msg msgs[2];
	int ret;

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 1;
	msgs[0].buf = &reg;

	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = buf;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret < 0)
		return ret;

	return ret == 2 ? 0 : -EIO;
}

static void sub_fts_reset(struct sub_fts_data *ts, bool asserted)
{
	/* Reset-gpio is <&pio 107 0>, active low. */
	if (gpio_is_valid(ts->reset_gpio))
		gpio_set_value_cansleep(ts->reset_gpio, asserted ? 0 : 1);
}

static void sub_fts_hw_reset(struct sub_fts_data *ts)
{
	sub_fts_reset(ts, true);
	msleep(5);
	sub_fts_reset(ts, false);
	/* DT hard-reset-delay-ms = 200. */
	msleep(ts->reset_delay_ms);
}

static void sub_fts_report_touch(struct input_dev *input, int slot,
				 bool down, int x, int y)
{
	input_mt_slot(input, slot);
	input_mt_report_slot_state(input, MT_TOOL_FINGER, down);
	if (!down)
		return;

	input_report_abs(input, ABS_MT_POSITION_X, x);
	input_report_abs(input, ABS_MT_POSITION_Y, y);
	input_report_abs(input, ABS_MT_TOUCH_MAJOR, 1);
	input_report_abs(input, ABS_MT_PRESSURE, 1);
}

static void sub_fts_report(struct sub_fts_data *ts, const u8 *buf)
{
	struct input_dev *input = ts->input_dev;
	u8 touches = buf[0] & 0x0f;
	unsigned long now_ids = 0, released;
	int i, id;

	if (touches > FTS_MAX_TOUCHES)
		touches = FTS_MAX_TOUCHES;

	for (i = 0; i < FTS_MAX_TOUCHES; i++) {
		const u8 *p = buf + 1 + i * FTS_POINT_SIZE;
		int event, x, y;
		bool down;

		if (i >= touches)
			break;

		/*
		 * (live sysfs reg dump, FT6336U): 6-byte record.
		 * XH bits 7:6 carry the event code and bits 3:0 the X high
		 * nibble; the finger id lives in the high nibble of the
		 * third byte (YH), not of XH.
		 */
		id = p[2] >> 4;
		event = (p[0] >> 6) & 0x03;
		x = ((p[0] & 0x0f) << 8) | p[1];
		y = ((p[2] & 0x0f) << 8) | p[3];

		if (id >= FTS_MAX_TOUCHES)
			continue;

		down = (event == FTS_EVENT_DOWN || event == FTS_EVENT_CONTACT);
		sub_fts_report_touch(input, id, down, x, y);
		if (down)
			now_ids |= BIT(id);
	}

	/*
	 * FT6336 reports TD_STATUS=0 on finger lift without an up event, so
	 * every id that was down in the previous frame but is absent (or
	 * reported as a non-down event) now has to be released explicitly.
	 */
	released = ts->down_ids & ~now_ids;
	for_each_set_bit(id, &released, FTS_MAX_TOUCHES)
		sub_fts_report_touch(input, id, false, 0, 0);
	ts->down_ids = now_ids;

	input_mt_report_pointer_emulation(input, true);
	input_sync(input);
}

/* ---------------------------------------------------------------------------
 * off-screen gestures (controller doze mode)
 * ------------------------------------------------------------------------- */

struct sub_fts_gesture {
	u8 id;
	u16 key;
	const char *name;
};

/*
 * INFERENCE: these are the FocalTech gesture ids this tree's FT8716 driver
 * decodes (focaltech_core.h GESTURE_DOUBLECLICK/LEFT/RIGHT/UP/DOWN). The rear
 * panel is a different part of the same firmware family (FT6336,
 * ro.meizu.subappid "M1792L_FT6336_V13-0x31"), so an id we do not know is
 * logged through gesture_data rather than guessed at.
 *
 * 625 (single tap) and 626 (long press) are still registered as input
 * capabilities - stock sub_touch.kl lists them - but nothing synthesises them
 * yet: no FocalTech id in either driver maps to those two events, and reusing
 * an unrelated one would fire spurious keys on every other stroke.
 */
static const struct sub_fts_gesture sub_fts_gestures[] = {
	{ FTS_GEST_DOUBLECLICK,	KEY_VICEDOUBLETAP,	"double tap" },
	{ FTS_GEST_LEFT,	KEY_VICESWIPEXLEFT,	"swipe left" },
	{ FTS_GEST_RIGHT,	KEY_VICESWIPEXRIGHT,	"swipe right" },
	{ FTS_GEST_UP,		KEY_VICESWIPEYUP,	"swipe up" },
	{ FTS_GEST_DOWN,	KEY_VICESWIPEYDOWN,	"swipe down" },
};

static const u16 sub_fts_keys[] = {
	KEY_VICEDOUBLETAP, KEY_VICEONECETAP, KEY_VICELONGPRESS,
	KEY_VICESWIPEXLEFT, KEY_VICESWIPEXRIGHT,
	KEY_VICESWIPEYUP, KEY_VICESWIPEYDOWN,
};

/* gesture_control bit of a scancode: 624..626, then 640..643 */
static u32 sub_fts_key_bit(u16 key)
{
	if (key >= KEY_VICEDOUBLETAP && key <= KEY_VICELONGPRESS)
		return 1 << (key - KEY_VICEDOUBLETAP);
	if (key >= KEY_VICESWIPEXLEFT && key <= KEY_VICESWIPEYDOWN)
		return 1 << (3 + key - KEY_VICESWIPEXLEFT);

	return 0;
}

static void sub_fts_gesture_report(struct sub_fts_data *ts)
{
	struct device *dev = &ts->client->dev;
	struct input_dev *input = ts->input_dev;
	u8 buf[FTS_GESTURE_HEADER_LEN];
	unsigned int i;
	u8 id;

	memset(buf, 0, sizeof(buf));
	if (sub_fts_read_buf(ts, FTS_REG_GESTURE_DATA, buf, sizeof(buf))) {
		dev_err_ratelimited(dev, "gesture data read failed\n");
		return;
	}

	/* byte 0 is the gesture id, byte 1 the point count (unused here) */
	id = buf[0];
	ts->last_gesture = id;

	for (i = 0; i < ARRAY_SIZE(sub_fts_gestures); i++) {
		u32 bit = sub_fts_key_bit(sub_fts_gestures[i].key);

		if (sub_fts_gestures[i].id != id)
			continue;

		if (!(ts->gesture_mask & bit)) {
			dev_info(dev, "gesture 0x%02x %s disabled (mask 0x%02x)\n",
				 id, sub_fts_gestures[i].name,
				 ts->gesture_mask);
			return;
		}

		ts->gesture_events++;
		dev_info(dev, "gesture 0x%02x %s -> key %u\n", id,
			 sub_fts_gestures[i].name, sub_fts_gestures[i].key);
		input_report_key(input, sub_fts_gestures[i].key, 1);
		input_sync(input);
		input_report_key(input, sub_fts_gestures[i].key, 0);
		input_sync(input);
		pm_wakeup_event(dev, 1000);
		if (ts->dev)
			sysfs_notify(&ts->dev->kobj, NULL, "gesture_data");
		return;
	}

	dev_info_ratelimited(dev, "gesture id 0x%02x is not mapped\n", id);
}

/* Doze entry sequence, mirroring FT8716 fts_enter_doze(). */
static int sub_fts_gesture_enable(struct sub_fts_data *ts)
{
	struct device *dev = &ts->client->dev;
	u8 mode = 0;
	int i;

	sub_fts_write_reg(ts, FTS_REG_POWER_MODE, 0x00);
	sub_fts_write_reg(ts, FTS_REG_GESTURE_MODE, 0x01);
	sub_fts_write_reg(ts, FTS_REG_GESTURE_EN1, 0xff);
	sub_fts_write_reg(ts, FTS_REG_GESTURE_EN2, 0xff);
	sub_fts_write_reg(ts, FTS_REG_GESTURE_EN6, 0xff);

	for (i = 0; i < 10; i++) {
		msleep(20);
		if (!sub_fts_read_reg(ts, FTS_REG_GESTURE_MODE, &mode) &&
		    mode == 0x01) {
			dev_info(dev, "suspend enter gesture mode, mask 0x%02x\n",
				 ts->gesture_mask);
			return 0;
		}
		sub_fts_write_reg(ts, FTS_REG_GESTURE_MODE, 0x01);
	}

	dev_warn(dev, "controller refused gesture mode (0xD0=0x%02x)\n", mode);

	return -EIO;
}

static void sub_fts_gesture_disable(struct sub_fts_data *ts)
{
	sub_fts_write_reg(ts, FTS_REG_GESTURE_MODE, 0x00);
	sub_fts_write_reg(ts, FTS_REG_POWER_MODE, 0x00);
}

static void sub_fts_work(struct work_struct *work)
{
	struct sub_fts_data *ts = container_of(work, struct sub_fts_data,
					       report_work);
	struct device *dev = &ts->client->dev;
	u8 buf[FTS_TD_READ_LEN];
	int ret;

	mutex_lock(&ts->mutex);
	if (ts->gesture_armed) {
		sub_fts_gesture_report(ts);
	} else if (!ts->suspended) {
		memset(buf, 0, sizeof(buf));
		ret = sub_fts_read_buf(ts, FTS_REG_TD_STATUS, buf, sizeof(buf));
		if (ret)
			dev_err_ratelimited(dev, "touch data read failed: %d\n",
					    ret);
		else
			sub_fts_report(ts, buf);
	}
	mutex_unlock(&ts->mutex);
}

static irqreturn_t sub_fts_irq(int irq, void *handle)
{
	struct sub_fts_data *ts = handle;

	schedule_work(&ts->report_work);
	return IRQ_HANDLED;
}

static ssize_t sub_tp_show_xfer(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);
	int i, n = 0;

	n += scnprintf(buf + n, PAGE_SIZE - n, "ret=%d\n", ts->xfer_ret);
	for (i = 0; i < ts->xfer_len && n < PAGE_SIZE - 4; i++)
		n += scnprintf(buf + n, PAGE_SIZE - n, "%02x ", ts->xfer_buf[i]);
	if (ts->xfer_len)
		n += scnprintf(buf + n, PAGE_SIZE - n, "\n");

	return n;
}

static ssize_t sub_tp_store_reg(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);
	unsigned int reg, val = 0;
	int n = sscanf(buf, "%x %x", &reg, &val);

	if (n < 1)
		return -EINVAL;

	ts->xfer_len = 0;
	if (n == 1) {
		u8 v = 0;

		ts->xfer_ret = sub_fts_read_reg(ts, reg & 0xff, &v);
		if (!ts->xfer_ret) {
			ts->xfer_buf[0] = v;
			ts->xfer_len = 1;
		}
	} else {
		ts->xfer_ret = sub_fts_write_reg(ts, reg & 0xff, val & 0xff);
	}

	return count;
}

static ssize_t sub_tp_show_fw(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);
	u8 fw = 0, chip = 0;
	int ret;

	ret = sub_fts_read_reg(ts, FTS_REG_FW_VERSION, &fw);
	if (ret)
		return ret;

	sub_fts_read_reg(ts, FTS_REG_CHIP_ID, &chip);

	return scnprintf(buf, PAGE_SIZE, "fw_ver 0x%02x chip 0x%02x\n",
			 fw, chip);
}

static ssize_t sub_tp_show_gesture_control(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "0x%02x\n", ts->gesture_mask);
}

/*
 * Hex bitmask, one bit per stock scancode:
 *   bit0 624 double tap   bit1 625 single tap  bit2 626 long press
 *   bit3 640 swipe left   bit4 641 swipe right
 *   bit5 642 swipe up     bit6 643 swipe down
 * 0 turns the doze/gesture mode off entirely; the default is 0x01.
 */
static ssize_t sub_tp_store_gesture_control(struct device *dev,
					    struct device_attribute *attr,
					    const char *buf, size_t count)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);
	unsigned int mask;

	if (sscanf(buf, "%x", &mask) != 1)
		return -EINVAL;

	ts->gesture_mask = mask & SUB_FTS_GESTURE_MASK_ALL;
	dev_info(dev, "gesture control 0x%02x (%s)\n", ts->gesture_mask,
		 ts->gesture_mask ? "enabled" : "disabled");

	return count;
}

static ssize_t sub_tp_show_gesture_data(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "gesture 0x%02x events %u\n",
			 ts->last_gesture, ts->gesture_events);
}

static DEVICE_ATTR(reg, S_IRUSR | S_IWUSR, sub_tp_show_xfer, sub_tp_store_reg);
static DEVICE_ATTR(fw, S_IRUSR, sub_tp_show_fw, NULL);
static DEVICE_ATTR(gesture_control, S_IRUSR | S_IWUSR,
		   sub_tp_show_gesture_control, sub_tp_store_gesture_control);
static DEVICE_ATTR(gesture_data, S_IRUSR, sub_tp_show_gesture_data, NULL);

static struct attribute *sub_tp_attrs[] = {
	&dev_attr_reg.attr,
	&dev_attr_fw.attr,
	&dev_attr_gesture_control.attr,
	&dev_attr_gesture_data.attr,
	NULL,
};

static struct attribute_group sub_tp_group = {
	.attrs = sub_tp_attrs,
};

#if IS_ENABLED(CONFIG_MTK_BH1745)
extern struct class *meizu_sensor_class_get(void);
#endif

static void sub_fts_create_sysfs(struct sub_fts_data *ts)
{
	/* /sys/class/meizu/sub_tp -> i2c-4/4-0038 on the live device. */
#if IS_ENABLED(CONFIG_MTK_BH1745)
	ts->cls = meizu_sensor_class_get();
	if (!ts->cls) {
		dev_warn(&ts->client->dev, "no shared meizu class\n");
		return;
	}
#else
	ts->cls = class_create(THIS_MODULE, "meizu");
	if (IS_ERR(ts->cls)) {
		int ret = PTR_ERR(ts->cls);

		ts->cls = NULL;
		dev_warn(&ts->client->dev, "no meizu class: %d\n", ret);
		return;
	}
#endif

	ts->dev = device_create(ts->cls, &ts->client->dev, 0, ts, "sub_tp");
	if (IS_ERR(ts->dev)) {
		int ret = PTR_ERR(ts->dev);

		ts->dev = NULL;
#if !IS_ENABLED(CONFIG_MTK_BH1745)
		class_destroy(ts->cls);
#endif
		ts->cls = NULL;
		dev_warn(&ts->client->dev, "no sub_tp device: %d\n", ret);
		return;
	}

	if (sysfs_create_group(&ts->dev->kobj, &sub_tp_group))
		dev_warn(&ts->client->dev, "no sub_tp attributes\n");
}

static void sub_fts_remove_sysfs(struct sub_fts_data *ts)
{
	if (ts->dev) {
		sysfs_remove_group(&ts->dev->kobj, &sub_tp_group);
		device_destroy(ts->cls, 0);
		ts->dev = NULL;
	}
	if (ts->cls) {
#if !IS_ENABLED(CONFIG_MTK_BH1745)
		class_destroy(ts->cls);
#endif
		ts->cls = NULL;
	}
}

static int sub_fts_parse_dt(struct sub_fts_data *ts, struct device *dev)
{
	struct device_node *np = dev->of_node;
	const char *name;
	u32 coords[4];
	int ret;

	ts->irq_gpio = of_get_named_gpio(np, "sub_touch,irq-gpio", 0);
	if (!gpio_is_valid(ts->irq_gpio)) {
		dev_err(dev, "no sub_touch,irq-gpio\n");
		return -EINVAL;
	}

	ts->reset_gpio = of_get_named_gpio(np, "sub_touch,reset-gpio", 0);
	if (!gpio_is_valid(ts->reset_gpio)) {
		dev_err(dev, "no sub_touch,reset-gpio\n");
		return -EINVAL;
	}

	ts->reset_delay_ms = 200;	/* Hard-reset-delay-ms = 200 */
	ts->max_touches = FTS_MAX_TOUCHES;
	ts->irq_flags = IRQF_TRIGGER_FALLING;
	of_property_read_u32(np, "focaltech,hard-reset-delay-ms",
			     &ts->reset_delay_ms);
	of_property_read_u32(np, "focaltech,num-max-touches", &ts->max_touches);
	if (ts->max_touches > FTS_MAX_TOUCHES)
		ts->max_touches = FTS_MAX_TOUCHES;

	ret = of_property_read_u32_array(np, "focaltech,display-coords",
					 coords, 4);
	if (!ret)
		dev_dbg(dev, "display coords %u %u %u %u\n",
			coords[0], coords[1], coords[2], coords[3]);

	/* sub_touch,regulator_vdd = "vmch". */
	ts->vdd = NULL;
	if (!of_property_read_string(np, "sub_touch,regulator_vdd", &name)) {
		ts->vdd = regulator_get(dev, name);
		if (IS_ERR(ts->vdd)) {
			dev_warn(dev, "no regulator %s: %ld\n", name,
				 PTR_ERR(ts->vdd));
			ts->vdd = NULL;
		}
	}

	ts->irq = ts->client->irq;
	if (ts->irq <= 0)
		ts->irq = gpio_to_irq(ts->irq_gpio);
	if (ts->irq <= 0) {
		dev_err(dev, "no irq\n");
		return -EINVAL;
	}

	return 0;
}

static int sub_fts_input_setup(struct sub_fts_data *ts)
{
	struct input_dev *input;
	unsigned int i;
	int ret;

	input = devm_input_allocate_device(&ts->client->dev);
	if (!input)
		return -ENOMEM;

	input->name = "sub_touch";	/* Stock input device name */
	input->id.bustype = BUS_I2C;
	input->dev.parent = &ts->client->dev;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, SUB_MAX_X - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, SUB_MAX_Y - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 0xff, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 0xff, 0, 0);
	input_set_abs_params(input, ABS_MT_TOOL_TYPE, 0, MT_TOOL_MAX, 0, 0);

	/* The seven stock gesture scancodes (sub_touch.kl). */
	for (i = 0; i < ARRAY_SIZE(sub_fts_keys); i++)
		input_set_capability(input, EV_KEY, sub_fts_keys[i]);

	ret = input_mt_init_slots(input, ts->max_touches,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(input);
	if (ret)
		return ret;

	ts->input_dev = input;
	return 0;
}

/*
 * Stock arms the gesture (doze) mode from the fb notifier, not only
 * from system suspend. With the USB/audio partial wakelocks on this build the
 * kernel never enters suspend while the main screen is off (mWakefulness
 * Asleep, no "PM: suspend entry" in dmesg), so without this the rear double
 * tap is dead exactly when it is needed. forge_hwc blank(0) does FBIOBLANK
 * on fb0, so FB_EVENT_BLANK fires on main screen off/on.
 */
static void sub_fts_release_slots(struct sub_fts_data *ts)
{
	unsigned long down = ts->down_ids;
	int id;

	for_each_set_bit(id, &down, BITS_PER_LONG) {
		input_mt_slot(ts->input_dev, id);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
	}
	if (down) {
		input_report_key(ts->input_dev, BTN_TOUCH, 0);
		input_sync(ts->input_dev);
	}
	ts->down_ids = 0;
}

static void sub_fts_arm_gesture(struct sub_fts_data *ts)
{
	struct device *dev = &ts->client->dev;

	cancel_work_sync(&ts->report_work);
	mutex_lock(&ts->mutex);
	if (ts->gesture_armed) {
		mutex_unlock(&ts->mutex);
		return;
	}
	sub_fts_release_slots(ts);
	if (!ts->gesture_mask) {
		mutex_unlock(&ts->mutex);
		return;
	}
	if (!sub_fts_gesture_enable(ts)) {
		ts->wake_armed = enable_irq_wake(ts->irq) == 0;
		if (!ts->wake_armed)
			dev_warn(dev, "cannot arm irq %d as wake source\n",
				 ts->irq);
		ts->gesture_armed = true;
		dev_info(dev, "blank: gesture mode armed\n");
	}
	mutex_unlock(&ts->mutex);
}

static void sub_fts_disarm_gesture(struct sub_fts_data *ts)
{
	mutex_lock(&ts->mutex);
	if (!ts->gesture_armed) {
		mutex_unlock(&ts->mutex);
		return;
	}
	sub_fts_gesture_disable(ts);
	if (ts->wake_armed) {
		disable_irq_wake(ts->irq);
		ts->wake_armed = false;
	}
	ts->gesture_armed = false;
	ts->down_ids = 0;
	msleep(10);
	sub_fts_hw_reset(ts);
	dev_info(&ts->client->dev, "unblank: gesture mode off\n");
	mutex_unlock(&ts->mutex);
}

static int sub_fts_fb_notifier_callback(struct notifier_block *nb,
					unsigned long val, void *data)
{
	struct sub_fts_data *ts = container_of(nb, struct sub_fts_data,
					       fb_notif);
	struct fb_event *evdata = data;
	int blank;

	if (val != FB_EVENT_BLANK || !evdata || !evdata->data)
		return NOTIFY_DONE;
	if (!evdata->info || evdata->info->node != 0)
		return NOTIFY_DONE;

	blank = *(int *)evdata->data;
	if (blank == FB_BLANK_POWERDOWN) {
		ts->fb_blanked = true;
		sub_fts_arm_gesture(ts);
	} else if (blank == FB_BLANK_UNBLANK) {
		ts->fb_blanked = false;
		sub_fts_disarm_gesture(ts);
	}

	return NOTIFY_OK;
}

static int sub_fts_probe(struct i2c_client *client,
			 const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct sub_fts_data *ts;
	u8 fw = 0, lcd = 0;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(dev, "i2c adapter lacks plain transfers\n");
		return -EIO;
	}

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	ts->gesture_mask = SUB_FTS_GESTURE_MASK_DEFAULT;
	mutex_init(&ts->mutex);
	INIT_WORK(&ts->report_work, sub_fts_work);
	i2c_set_clientdata(client, ts);

	/* the EINT is the only wake source for rear-panel double tap */
	device_init_wakeup(dev, true);

	dev_info(dev, "Sub_Touch FocalTech sub tp driver probe begin\n");

	ret = sub_fts_parse_dt(ts, dev);
	if (ret)
		return ret;

	ret = devm_gpio_request(dev, ts->reset_gpio, "sub_fts_reset");
	if (ret) {
		dev_err(dev, "cannot request reset gpio %d\n", ts->reset_gpio);
		return ret;
	}
	ret = devm_gpio_request(dev, ts->irq_gpio, "sub_fts_irq");
	if (ret) {
		dev_err(dev, "cannot request irq gpio %d\n", ts->irq_gpio);
		return ret;
	}
	gpio_direction_output(ts->reset_gpio, 1);
	gpio_direction_input(ts->irq_gpio);

	if (!IS_ERR_OR_NULL(ts->vdd)) {
		ret = regulator_enable(ts->vdd);
		if (ret) {
			dev_err(dev, "cannot enable vdd: %d\n", ret);
			goto err_reg;
		}
	}
	msleep(10);

	sub_fts_hw_reset(ts);

	if (sub_fts_read_reg(ts, FTS_REG_FW_VERSION, &fw) == 0) {
		sub_fts_read_reg(ts, FTS_REG_LCD_ID, &lcd);
		dev_info(dev, "lcd_id 0x%02x , fw_ver 0x%02x\n", lcd, fw);
	} else {
		dev_warn(dev, "controller does not answer on 0x%02x\n",
			 client->addr);
	}

	ret = sub_fts_input_setup(ts);
	if (ret)
		goto err_power;

	ret = devm_request_threaded_irq(dev, ts->irq, NULL, sub_fts_irq,
					ts->irq_flags | IRQF_ONESHOT,
					"sub_fts_ts", ts);
	if (ret) {
		dev_err(dev, "cannot request irq %d: %d\n", ts->irq, ret);
		goto err_input;
	}

	sub_fts_create_sysfs(ts);

	ts->fb_notif.notifier_call = sub_fts_fb_notifier_callback;
	if (fb_register_client(&ts->fb_notif))
		dev_warn(dev, "cannot register fb notifier\n");

	dev_info(dev, "Sub_Touch FocalTech sub tp driver probe done\n");
	return 0;

err_input:
	input_unregister_device(ts->input_dev);
	ts->input_dev = NULL;
err_power:
	if (!IS_ERR_OR_NULL(ts->vdd))
		regulator_disable(ts->vdd);
err_reg:
	if (!IS_ERR_OR_NULL(ts->vdd))
		regulator_put(ts->vdd);
	return ret;
}

static int sub_fts_remove(struct i2c_client *client)
{
	struct sub_fts_data *ts = i2c_get_clientdata(client);

	sub_fts_remove_sysfs(ts);
	fb_unregister_client(&ts->fb_notif);
	disable_irq(ts->irq);
	cancel_work_sync(&ts->report_work);
	input_unregister_device(ts->input_dev);
	if (!IS_ERR_OR_NULL(ts->vdd)) {
		regulator_disable(ts->vdd);
		regulator_put(ts->vdd);
	}

	return 0;
}

static int sub_fts_suspend(struct device *dev)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);

	/*
	 * report_work takes ts->mutex, so it has to be drained before the mutex
	 * is taken here; otherwise cancel_work_sync() waits for a work item
	 * that is itself waiting for this function's lock.
	 */
	cancel_work_sync(&ts->report_work);

	mutex_lock(&ts->mutex);
	ts->suspended = true;
	ts->gesture_armed = false;
	ts->down_ids = 0;

	/*
	 * Stock keeps the controller powered and its EINT armed through
	 * suspend, puts it in gesture (doze) mode from the fb notifier and
	 * wakes on the gesture report - see dmesg "suspend enter gesture mode".
	 */
	if (ts->gesture_mask && !sub_fts_gesture_enable(ts)) {
		if (!ts->wake_armed) {
			ts->wake_armed = enable_irq_wake(ts->irq) == 0;
			if (!ts->wake_armed)
				dev_warn(dev, "cannot arm irq %d as wake source\n",
					 ts->irq);
		}
		ts->gesture_armed = true;
		mutex_unlock(&ts->mutex);
		return 0;
	}
	/* already in gesture mode from the fb notifier: keep the wake source */
	if (ts->gesture_armed) {
		mutex_unlock(&ts->mutex);
		return 0;
	}

	disable_irq(ts->irq);
	ts->irq_off = true;
	if (!IS_ERR_OR_NULL(ts->vdd))
		regulator_disable(ts->vdd);
	mutex_unlock(&ts->mutex);

	return 0;
}

static int sub_fts_resume(struct device *dev)
{
	struct sub_fts_data *ts = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&ts->mutex);
	if (ts->gesture_armed && ts->fb_blanked) {
		/* screen is still off: the fb notifier owns the doze mode */
	} else if (ts->gesture_armed) {
		/* vdd was never dropped, only doze mode has to be left */
		sub_fts_gesture_disable(ts);
		if (ts->wake_armed) {
			disable_irq_wake(ts->irq);
			ts->wake_armed = false;
		}
		ts->gesture_armed = false;
	} else if (!IS_ERR_OR_NULL(ts->vdd)) {
		ret = regulator_enable(ts->vdd);
	}
	if (!ret && !ts->gesture_armed) {
		msleep(10);
		sub_fts_hw_reset(ts);
	}
	ts->down_ids = 0;
	ts->suspended = false;
	if (ts->irq_off) {
		enable_irq(ts->irq);
		ts->irq_off = false;
	}
	mutex_unlock(&ts->mutex);

	return ret;
}

static const struct dev_pm_ops sub_fts_pm_ops = {
	.suspend = sub_fts_suspend,
	.resume = sub_fts_resume,
};

static const struct i2c_device_id sub_fts_id_table[] = {
	{ "sub_fts_ts", 0 },
	{ "focaltech,sub_fts", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sub_fts_id_table);

static const struct of_device_id sub_fts_of_match[] = {
	{ .compatible = "focaltech,sub_fts" },
	{ }
};
MODULE_DEVICE_TABLE(of, sub_fts_of_match);

static struct i2c_driver sub_fts_driver = {
	.driver = {
		.name = "sub_fts_ts",
		.owner = THIS_MODULE,
		.of_match_table = sub_fts_of_match,
		.pm = &sub_fts_pm_ops,
	},
	.probe = sub_fts_probe,
	.remove = sub_fts_remove,
	.id_table = sub_fts_id_table,
};

module_i2c_driver(sub_fts_driver);

MODULE_DESCRIPTION("Meizu PRO 7 rear touchscreen (FocalTech sub_fts) driver");
MODULE_AUTHOR("Mistral Vibe");
MODULE_LICENSE("GPL");
