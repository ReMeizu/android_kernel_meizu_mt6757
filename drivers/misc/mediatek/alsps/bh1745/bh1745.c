/*
 * BH1745NUC ambient light sensor - Meizu PRO 7 Standard (M1792L / MT6757CD)
 *
 * Ported from the stock Flyme 4.4.15 kernel image. The stock driver is a plain
 * i2c driver (it does *not* use the MTK alsps hub: bh1745_init() only calls
 * i2c_register_driver() and the device is created by bh1745_board_init() ->
 * i2c_register_board_info(1, {"bh1745", 0x38}, 1)).  Proximity is handled by
 * stk3x1x, so this driver only exposes an ambient light channel.
 *
 * Copyright (C) 2016 MediaTek Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/sysfs.h>
#include <linux/pm.h>
#include <linux/kobject.h>
#include <linux/atomic.h>
#include <linux/string.h>
#include <linux/of.h>

#include "bh1745.h"

#define BH1745_TAG	"[ALS/PS] "
#define BH1745_LOG(fmt, args...) pr_debug(BH1745_TAG fmt, ##args)
#define BH1745_ERR(fmt, args...) pr_err(BH1745_TAG "%s: " fmt, __func__, ##args)

#define BH1745_DEFAULT_DELAY_MS	200

/* caps for the one-off RGBC read used by the rgbc/cct attributes */
#define BH1745_SNAPSHOT_MAX_WAIT_MS	640
#define BH1745_SNAPSHOT_MARGIN_MS	20
#define BH1745_SNAPSHOT_RETRY		3

/* cct is only meaningful with some light on the sensor */
#define BH1745_CCT_MIN_CLEAR		10
#define BH1745_CCT_MIN_GREEN		10
#define BH1745_CCT_MIN			1500
#define BH1745_CCT_MAX			15000

/* The stock HAL keys the ALS off /sys/class/meizu/als/name == "bh1745" */
#define BH1745_MEIZU_CLASS_NAME	"meizu"
#define BH1745_MEIZU_DEV_NAME	"als"

/* measurement time table, indexed by (PRESET & 0x07) - FACT */
static const u16 bh1745_mt_table[8] = { 160, 320, 640, 1280, 2560, 5120, 0, 0 };
/* gain divider, indexed by (MT & 0x03) - FACT */
static const u8 bh1745_gain_table[4] = { 1, 2, 16, 0 };

struct bh1745_data {
	struct i2c_client *client;
	struct mutex io_lock;
	struct mutex op_lock;
	struct work_struct polling_work;
	struct delayed_work delay_work;
	atomic_t enable;
	int poll_delay_ms;
	int lux;
	u16 rgbc[4];
	struct class *meizu_class;
	struct device *meizu_dev;
};

static struct bh1745_data *bh1745_obj;

/*
 * Meizu sensor sysfs compatibility class.
 *
 * The stock Flyme userspace reads and writes
 * /sys/class/meizu/{als,ps,compass}/... (sensors.alsps.so, sensors.mpu.so),
 * see the stock kernel and 3.4. On stock a
 * single "meizu_sensors" framework owned the class; here this driver owns
 * it and exports meizu_sensor_class_get() so that mmc3530x.c can register
 * its compass node into the same class instead of calling
 * class_create("meizu") a second time.
 *
 * NOTE: drivers/input/touchscreen/meizu_sub_fts/meizu_sub_fts.c:325 still
 * creates a private "meizu" class for its sub_tp node. Whichever driver
 * probes first wins the class name; the other one logs a warning and keeps
 * working without its sysfs attributes. drivers/misc is linked before
 * drivers/input, so the sensor class is the one that survives.
 */
static DEFINE_MUTEX(meizu_class_lock);
static struct class *meizu_class;
static bool meizu_class_checked;

struct class *meizu_sensor_class_get(void)
{
	struct class *cls;

	mutex_lock(&meizu_class_lock);

	if (!meizu_class_checked) {
		meizu_class_checked = true;

		cls = class_create(THIS_MODULE, BH1745_MEIZU_CLASS_NAME);
		if (IS_ERR(cls))
			pr_warn(BH1745_TAG
				"meizu class unavailable (%ld), sensor sysfs compat disabled\n",
				PTR_ERR(cls));
		else
			meizu_class = cls;
	}

	cls = meizu_class;
	mutex_unlock(&meizu_class_lock);

	return cls;
}
EXPORT_SYMBOL_GPL(meizu_sensor_class_get);

static int bh1745_i2c_read(struct i2c_client *client, u8 reg, u8 *buf, int len)
{
	int ret;
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret != 2) {
		BH1745_ERR("i2c read reg 0x%02x failed: %d\n", reg, ret);
		return -EIO;
	}

	return 0;
}

static int bh1745_i2c_write(struct i2c_client *client, u8 reg, u8 value)
{
	u8 buf[2] = { reg, value };
	int ret;

	ret = i2c_master_send(client, buf, 2);
	if (ret != 2) {
		BH1745_ERR("i2c write reg 0x%02x/0x%02x failed: %d\n",
			   reg, value, ret);
		return -EIO;
	}

	return 0;
}

static int bh1745_i2c_read_byte(struct i2c_client *client, u8 reg, u8 *value)
{
	return bh1745_i2c_read(client, reg, value, 1);
}

/*
 * Exact register/value sequence of the stock bh1745_init_client().
 * INTERRUPT = 0x40, PRESET = 0x00, MEASUREMENT_TIME = 0x02, MODE1 = 0x02.
 */
int bh1745_init_client(struct i2c_client *client)
{
	int err;

	err = bh1745_i2c_write(client, BH1745_REG_INTERRUPT,
			       BH1745_INIT_INTERRUPT);
	if (err)
		return err;

	err = bh1745_i2c_write(client, BH1745_REG_PRESET, BH1745_INIT_PRESET);
	if (err)
		return err;

	err = bh1745_i2c_write(client, BH1745_REG_MT, BH1745_INIT_MT);
	if (err)
		return err;

	err = bh1745_i2c_write(client, BH1745_REG_MODE1, BH1745_INIT_MODE1);
	if (err)
		return err;

	return 0;
}
EXPORT_SYMBOL_GPL(bh1745_init_client);

static int bh1745_read_rgbc(struct i2c_client *client, u16 *rgbc)
{
	u8 buf[BH1745_DATA_LEN];
	int i, err;

	err = bh1745_i2c_read(client, BH1745_REG_RED_LSB, buf, BH1745_DATA_LEN);
	if (err)
		return err;

	for (i = 0; i < 4; i++)
		rgbc[i] = (u16)((buf[2 * i + 1] << 8) | buf[2 * i]);

	if (bh1745_obj)
		memcpy(bh1745_obj->rgbc, rgbc, sizeof(bh1745_obj->rgbc));

	return 0;
}

/*
 * Arithmetic of the stock bh1745_get_als_data():
 *   v = G*559 + R*115                     (clear*1000 >= green*198)
 *   v = G*641 + R*176                     (otherwise, IR dominated)
 *   lux = ((((v * 2560) / gain) / mt) >> 3) / 125
 * The stock code re-ranges MEASUREMENT_TIME when the result is 0 or > 15999
 * (mult == 2) / > 21000 (mult == 16).
 */
int bh1745_get_als_data(struct i2c_client *client, int *value)
{
	u16 rgbc[4] = { 0 };
	u32 gain, mt, v;
	u64 lux;
	u8 reg;
	int err;

	if (!client || !value)
		return -EINVAL;

	err = bh1745_i2c_read_byte(client, BH1745_REG_MT, &reg);
	if (err)
		return err;

	if (!(reg & BH1745_MT_VALID))
		return -EAGAIN;

	err = bh1745_read_rgbc(client, rgbc);
	if (err)
		return err;

	gain = bh1745_gain_table[reg & 0x03];

	err = bh1745_i2c_read_byte(client, BH1745_REG_PRESET, &reg);
	if (err)
		return err;

	mt = bh1745_mt_table[reg & 0x07];

	if ((mt == 0) || (gain == 0)) {
		*value = 0;
		return 0;
	}

	if ((u32)rgbc[3] * 1000 >= (u32)rgbc[1] * BH1745_CLEAR_THRESHOLD)
		v = (u32)rgbc[1] * BH1745_COEF_G + (u32)rgbc[0] * BH1745_COEF_R;
	else
		v = (u32)rgbc[1] * BH1745_COEF_G_IR +
		    (u32)rgbc[0] * BH1745_COEF_R_IR;

	lux = (u64)v * BH1745_SCALE;
	do_div(lux, gain);
	do_div(lux, mt);
	lux >>= 3;
	do_div(lux, BH1745_LUX_DIV);

	if (lux > 2147483647ULL)
		lux = 2147483647ULL;

	*value = (int)lux;

	/* auto range, stock updates bits[1:0] of MEASUREMENT_TIME */
	if (gain == 16) {
		if (*value > 21000) {
			err = bh1745_i2c_read_byte(client, BH1745_REG_MT, &reg);
			if (err)
				return err;
			reg = (reg & ~0x03) | 0x01;
			bh1745_i2c_write(client, BH1745_REG_MT, reg);
		}
	} else if (*value <= 15999) {
		if (gain == 2) {
			err = bh1745_i2c_read_byte(client, BH1745_REG_MT, &reg);
			if (err)
				return err;
			reg = (reg & ~0x03) | 0x02;
			bh1745_i2c_write(client, BH1745_REG_MT, reg);
		}
	}

	return 0;
}
EXPORT_SYMBOL_GPL(bh1745_get_als_data);

static void bh1745_polling_work(struct work_struct *work)
{
	struct bh1745_data *obj = container_of(work, struct bh1745_data,
					       polling_work);
	int value = 0;

	if (!atomic_read(&obj->enable))
		return;

	mutex_lock(&obj->op_lock);
	if (bh1745_get_als_data(obj->client, &value) == 0)
		obj->lux = value;
	mutex_unlock(&obj->op_lock);

	if (atomic_read(&obj->enable))
		schedule_delayed_work(&obj->delay_work,
				      msecs_to_jiffies(obj->poll_delay_ms));
}

static void bh1745_delay_work(struct work_struct *work)
{
	struct bh1745_data *obj = container_of(to_delayed_work(work),
					       struct bh1745_data, delay_work);

	schedule_work(&obj->polling_work);
}

/*
 * One-off RGBC read for the rgbc/cct attributes.
 *
 * The polling work may be disabled (no ALS client), so re-arm continuous
 * measurement with the stock MODE1 value first, then wait for one full
 * conversion (PRESET) plus margin until MODE1[7] (VALID) is set.
 * Must be called with op_lock held.
 */
static int bh1745_rgbc_snapshot(struct bh1745_data *obj, u16 *rgbc)
{
	struct i2c_client *client = obj->client;
	u32 wait_ms;
	u8 reg = 0, preset = 0, mt_orig = 0;
	int err, retry, ret;

	err = bh1745_i2c_read_byte(client, BH1745_REG_PRESET, &preset);
	if (err)
		return err;

	err = bh1745_i2c_read_byte(client, BH1745_REG_MT, &mt_orig);
	if (err)
		return err;

	/* the ADC only converts while MODE_CONTROL2 bit4 (RGBC_EN) is set */
	if (!(mt_orig & BH1745_MT_RGBC_EN)) {
		err = bh1745_i2c_write(client, BH1745_REG_MT,
				       mt_orig | BH1745_MT_RGBC_EN);
		if (err)
			return err;
	}

	wait_ms = bh1745_mt_table[preset & 0x07];
	if (!wait_ms || wait_ms > BH1745_SNAPSHOT_MAX_WAIT_MS)
		wait_ms = BH1745_SNAPSHOT_MAX_WAIT_MS;

	err = bh1745_i2c_write(client, BH1745_REG_MODE1, BH1745_INIT_MODE1);
	if (err)
		goto out_restore;

	for (retry = 0; retry < BH1745_SNAPSHOT_RETRY; retry++) {
		msleep(wait_ms + BH1745_SNAPSHOT_MARGIN_MS);
		err = bh1745_i2c_read_byte(client, BH1745_REG_MT, &reg);
		if (err)
			goto out_restore;
		if (reg & BH1745_MT_VALID)
			break;
	}

	if (!(reg & BH1745_MT_VALID)) {
		err = -EAGAIN;
		goto out_restore;
	}

	err = bh1745_read_rgbc(client, rgbc);

out_restore:
	/* restore idle power state if we enabled RGBC only for this snapshot */
	if (!(mt_orig & BH1745_MT_RGBC_EN) && !atomic_read(&obj->enable)) {
		ret = bh1745_i2c_write(client, BH1745_REG_MT, mt_orig);
		if (ret && !err)
			err = ret;
	}
	return err;
}

/*
 * McCamy's approximation of the correlated colour temperature, integer only.
 *
 *   X = 0.4124R + 0.3576G + 0.1805B     (weights in 1e-4 units)
 *   Y = 0.2126R + 0.7152G + 0.0722B
 *   Z = 0.0193R + 0.1192G + 0.9505B
 *   x = X / (X + Y + Z),  y = Y / (X + Y + Z)
 *   n = (x - 0.3320) / (0.1858 - y)
 *   CCT = 437n^3 + 3601n^2 + 6861n + 5517
 *
 * The raw channels are gain/time independent ratios here, so the values are
 * used unscaled. Requires at least 10 counts of clear and green.
 */
static s32 bh1745_rgbc_to_cct(const u16 *rgbc)
{
	s64 x_m, y_m, num, den, n_m, cct;
	s64 sum, xv, yv;

	if (rgbc[3] < BH1745_CCT_MIN_CLEAR || rgbc[1] < BH1745_CCT_MIN_GREEN)
		return 0;

	xv = (s64)4124 * rgbc[0] + (s64)3576 * rgbc[1] + (s64)1805 * rgbc[2];
	yv = (s64)2126 * rgbc[0] + (s64)7152 * rgbc[1] + (s64)722 * rgbc[2];
	sum = xv + yv + (s64)193 * rgbc[0] + (s64)1192 * rgbc[1] +
	      (s64)9505 * rgbc[2];
	if (sum <= 0)
		return 0;

	x_m = (xv * 1000000 + sum / 2) / sum;
	y_m = (yv * 1000000 + sum / 2) / sum;

	den = 185800 - y_m;
	if (den == 0)
		return 0;

	/* n in 1e-3 units, keeps n^3 inside 64 bit */
	num = (x_m - 332000) * 1000;
	n_m = num / den;

	cct = ((s64)437 * n_m * n_m * n_m +
	       (s64)3601 * 1000 * n_m * n_m +
	       (s64)6861 * 1000000 * n_m +
	       (s64)5517 * 1000000000LL) / 1000000000LL;

	if (cct < BH1745_CCT_MIN)
		cct = BH1745_CCT_MIN;
	if (cct > BH1745_CCT_MAX)
		cct = BH1745_CCT_MAX;

	return (s32)cct;
}

/* sysfs */
static ssize_t bh1745_show_type(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%s\n", BH1745_DEV_NAME);
}

static ssize_t bh1745_show_als_data(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);
	int value = 0;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->op_lock);
	if (bh1745_get_als_data(obj->client, &value) == 0)
		obj->lux = value;
	mutex_unlock(&obj->op_lock);

	return snprintf(buf, PAGE_SIZE, "%d\n", obj->lux);
}

static ssize_t bh1745_show_enable_als_sensor(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);

	if (!obj)
		return -ENODEV;

	return snprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&obj->enable));
}

static ssize_t bh1745_store_enable_als_sensor(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);
	unsigned long enable = 0;

	if (!obj)
		return -ENODEV;

	if (kstrtoul(buf, 10, &enable))
		return -EINVAL;

	BH1745_LOG("bh1745 enable ALS sensor en:%lu\n", enable);

	if (enable) {
		u8 mt = 0;

		mutex_lock(&obj->op_lock);
		if (!bh1745_i2c_read_byte(obj->client, BH1745_REG_MT, &mt)) {
			bh1745_i2c_write(obj->client, BH1745_REG_MT,
					 mt | BH1745_MT_RGBC_EN);
			bh1745_i2c_write(obj->client, BH1745_REG_MODE1,
					 BH1745_INIT_MODE1);
		}
		atomic_set(&obj->enable, 1);
		mutex_unlock(&obj->op_lock);
		schedule_delayed_work(&obj->delay_work, 0);
	} else {
		u8 mt = 0;

		atomic_set(&obj->enable, 0);
		cancel_delayed_work_sync(&obj->delay_work);
		cancel_work_sync(&obj->polling_work);

		/* after the workers are quiescent, drop RGBC_EN to idle power */
		mutex_lock(&obj->op_lock);
		if (!bh1745_i2c_read_byte(obj->client, BH1745_REG_MT, &mt))
			bh1745_i2c_write(obj->client, BH1745_REG_MT,
					 mt & ~BH1745_MT_RGBC_EN);
		mutex_unlock(&obj->op_lock);
	}

	return count;
}

static ssize_t bh1745_show_als_poll_delay(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);

	if (!obj)
		return -ENODEV;

	return snprintf(buf, PAGE_SIZE, "%d\n", obj->poll_delay_ms);
}

static ssize_t bh1745_store_als_poll_delay(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);
	unsigned long delay = 0;

	if (!obj)
		return -ENODEV;

	if (kstrtoul(buf, 10, &delay))
		return -EINVAL;

	if (delay < 1)
		delay = 1;

	obj->poll_delay_ms = (int)delay;

	return count;
}

/*
 * Raw 4 channel RGBC snapshot: "R G B Clear".
 * Works even with polling disabled (the chip is re-armed for the read).
 */
static ssize_t bh1745_show_rgbc(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);
	u16 rgbc[4] = { 0 };
	int err;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->op_lock);
	err = bh1745_rgbc_snapshot(obj, rgbc);
	mutex_unlock(&obj->op_lock);

	if (err)
		return err;

	return snprintf(buf, PAGE_SIZE, "%u %u %u %u\n",
			rgbc[0], rgbc[1], rgbc[2], rgbc[3]);
}

/* Ambient correlated colour temperature in Kelvin, 0 when too dark. */
static ssize_t bh1745_show_cct(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);
	u16 rgbc[4] = { 0 };
	int err;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->op_lock);
	err = bh1745_rgbc_snapshot(obj, rgbc);
	mutex_unlock(&obj->op_lock);

	if (err)
		return err;

	return snprintf(buf, PAGE_SIZE, "%d\n", bh1745_rgbc_to_cct(rgbc));
}

static DEVICE_ATTR(type, S_IRUGO, bh1745_show_type, NULL);
static DEVICE_ATTR(als_data, S_IRUGO, bh1745_show_als_data, NULL);
static DEVICE_ATTR(rgbc, S_IRUGO, bh1745_show_rgbc, NULL);
static DEVICE_ATTR(cct, S_IRUGO, bh1745_show_cct, NULL);
static DEVICE_ATTR(enable_als_sensor, S_IRUGO | S_IWUSR,
		   bh1745_show_enable_als_sensor,
		   bh1745_store_enable_als_sensor);
static DEVICE_ATTR(als_poll_delay, S_IRUGO | S_IWUSR,
		   bh1745_show_als_poll_delay,
		   bh1745_store_als_poll_delay);

static struct attribute *bh1745_attributes[] = {
	&dev_attr_type.attr,
	&dev_attr_als_data.attr,
	&dev_attr_rgbc.attr,
	&dev_attr_cct.attr,
	&dev_attr_enable_als_sensor.attr,
	&dev_attr_als_poll_delay.attr,
	NULL
};

static struct attribute_group bh1745_attr_group = {
	.attrs = bh1745_attributes,
};

/* /sys/class/meizu/als/{name,als_enable,als_batch} - stock HAL ABI, FACT */
static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%s\n", BH1745_DEV_NAME);
}

static DEVICE_ATTR_RO(name);
static DEVICE_ATTR(als_enable, S_IRUGO | S_IWUSR,
		   bh1745_show_enable_als_sensor,
		   bh1745_store_enable_als_sensor);
static DEVICE_ATTR(als_batch, S_IRUGO | S_IWUSR,
		   bh1745_show_als_poll_delay,
		   bh1745_store_als_poll_delay);

static struct attribute *bh1745_meizu_attributes[] = {
	&dev_attr_name.attr,
	&dev_attr_als_enable.attr,
	&dev_attr_als_batch.attr,
	&dev_attr_rgbc.attr,
	&dev_attr_cct.attr,
	NULL
};

static struct attribute_group bh1745_meizu_attr_group = {
	.attrs = bh1745_meizu_attributes,
};

static void bh1745_meizu_sysfs_register(struct bh1745_data *obj)
{
	obj->meizu_class = meizu_sensor_class_get();
	if (!obj->meizu_class)
		return;

	obj->meizu_dev = device_create(obj->meizu_class, &obj->client->dev, 0,
				       obj, BH1745_MEIZU_DEV_NAME);
	if (IS_ERR(obj->meizu_dev)) {
		BH1745_ERR("create meizu/%s device failed: %ld\n",
			   BH1745_MEIZU_DEV_NAME, PTR_ERR(obj->meizu_dev));
		obj->meizu_dev = NULL;
		return;
	}

	if (sysfs_create_group(&obj->meizu_dev->kobj,
			       &bh1745_meizu_attr_group)) {
		BH1745_ERR("create meizu/%s attributes failed\n",
			   BH1745_MEIZU_DEV_NAME);
		device_destroy(obj->meizu_class, 0);
		obj->meizu_dev = NULL;
	}
}

static void bh1745_meizu_sysfs_unregister(struct bh1745_data *obj)
{
	if (!obj->meizu_dev)
		return;

	sysfs_remove_group(&obj->meizu_dev->kobj, &bh1745_meizu_attr_group);
	device_destroy(obj->meizu_class, 0);
	obj->meizu_dev = NULL;
}

#ifdef CONFIG_PM_SLEEP
static int bh1745_suspend(struct device *dev)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);

	if (!obj)
		return 0;

	mutex_lock(&obj->op_lock);
	bh1745_i2c_write(obj->client, BH1745_REG_MODE1, 0x00);
	mutex_unlock(&obj->op_lock);

	return 0;
}

static int bh1745_resume(struct device *dev)
{
	struct bh1745_data *obj = dev_get_drvdata(dev);
	int err;

	if (!obj)
		return 0;

	mutex_lock(&obj->op_lock);
	err = bh1745_init_client(obj->client);
	mutex_unlock(&obj->op_lock);

	return err;
}

static const struct dev_pm_ops bh1745_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(bh1745_suspend, bh1745_resume)
};

#define BH1745_PM_OPS	(&bh1745_pm_ops)
#else
#define BH1745_PM_OPS	NULL
#endif

static int bh1745_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct bh1745_data *obj;
	int err;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		BH1745_ERR("i2c functionality not supported\n");
		return -EIO;
	}

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return -ENOMEM;

	obj->client = client;
	obj->poll_delay_ms = BH1745_DEFAULT_DELAY_MS;
	atomic_set(&obj->enable, 0);
	mutex_init(&obj->io_lock);
	mutex_init(&obj->op_lock);
	INIT_WORK(&obj->polling_work, bh1745_polling_work);
	INIT_DELAYED_WORK(&obj->delay_work, bh1745_delay_work);

	i2c_set_clientdata(client, obj);
	dev_set_drvdata(&client->dev, obj);
	bh1745_obj = obj;

	err = bh1745_init_client(client);
	if (err) {
		BH1745_ERR("init client failed: %d\n", err);
		goto err_free;
	}

	err = sysfs_create_group(&client->dev.kobj, &bh1745_attr_group);
	if (err) {
		BH1745_ERR("create attr group failed: %d\n", err);
		goto err_free;
	}

	bh1745_meizu_sysfs_register(obj);

	BH1745_LOG("bh1745 probed at 0x%02x on bus %d\n", client->addr,
		   client->adapter->nr);

	return 0;

err_free:
	dev_set_drvdata(&client->dev, NULL);
	bh1745_obj = NULL;
	kfree(obj);
	return err;
}

static int bh1745_remove(struct i2c_client *client)
{
	struct bh1745_data *obj = i2c_get_clientdata(client);

	if (!obj)
		return 0;

	atomic_set(&obj->enable, 0);
	cancel_delayed_work_sync(&obj->delay_work);
	cancel_work_sync(&obj->polling_work);

	bh1745_meizu_sysfs_unregister(obj);
	sysfs_remove_group(&client->dev.kobj, &bh1745_attr_group);

	dev_set_drvdata(&client->dev, NULL);
	bh1745_obj = NULL;
	kfree(obj);

	return 0;
}

static const struct i2c_device_id bh1745_id[] = {
	{ BH1745_DEV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bh1745_id);

#ifdef CONFIG_OF
static const struct of_device_id bh1745_of_match[] = {
	{ .compatible = "mediatek,bh1745" },
	{ .compatible = "rohm,bh1745" },
	{ }
};
MODULE_DEVICE_TABLE(of, bh1745_of_match);
#endif

static struct i2c_driver bh1745_driver = {
	.probe		= bh1745_probe,
	.remove		= bh1745_remove,
	.id_table	= bh1745_id,
	.driver = {
		.name	= BH1745_DEV_NAME,
		.owner	= THIS_MODULE,
		.pm	= BH1745_PM_OPS,
#ifdef CONFIG_OF
		.of_match_table = bh1745_of_match,
#endif
	},
};

/* Stock bh1745_board_init(): i2c_register_board_info(1, {bh1745,0x38}, 1) */
static struct i2c_board_info bh1745_i2c_info __initdata = {
	I2C_BOARD_INFO(BH1745_DEV_NAME, BH1745_I2C_ADDR),
};

int __init bh1745_board_init(void)
{
	int err;

#ifdef CONFIG_OF
	if (of_find_compatible_node(NULL, NULL, "mediatek,bh1745") ||
	    of_find_compatible_node(NULL, NULL, "rohm,bh1745"))
		return 0;
#endif

	err = i2c_register_board_info(BH1745_I2C_BUS, &bh1745_i2c_info, 1);
	if (err)
		BH1745_ERR("register board info failed: %d\n", err);

	return err;
}

static int __init bh1745_init(void)
{
	int err;

	err = bh1745_board_init();
	if (err)
		return err;

	err = i2c_add_driver(&bh1745_driver);
	if (err)
		BH1745_ERR("i2c_add_driver failed: %d\n", err);

	return err;
}

static void __exit bh1745_exit(void)
{
	i2c_del_driver(&bh1745_driver);
}

module_init(bh1745_init);
module_exit(bh1745_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("BH1745NUC ambient light sensor driver");
