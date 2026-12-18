/*
 * Memsic MMC3530X magnetometer driver (MTK 4.4.15 sensor framework)
 *
 * Meizu PRO 7 Standard (M1792L / MT6757CD): i2c bus 1, address 0x30
 * (stock-boot-dtb.dts, i2c@11014000/mmc3530@30, compatible
 * "mediatek,mmc3530").
 *
 * Register level data is taken from the stock Meizu driver mz_mag_probe()
 * (an input-device driver, no MTK mag framework).  This port keeps the same
 * i2c protocol / trim maths but plugs into the MTK magnetometer framework.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>

#include <cust_mag.h>
#include <hwmsensor.h>
#include <mag.h>

#include "mmc3530x.h"

#define MSE_TAG		"<MAGNETIC> "
#define MSE_LOG(fmt, args...) pr_debug(MSE_TAG fmt, ##args)
#define MSE_ERR(fmt, args...) pr_err(MSE_TAG "%s: " fmt, __func__, ##args)

#define MMC3530X_CONVERT	16	/* 1/16 uT per LSB (TODO: validate) */

#define MMC3530X_MEIZU_DEV_NAME	"compass"

/*
 * Shared "meizu" sysfs class. the stock HAL reaches the magnetometer
 * through /sys/class/meizu/compass/{compass_enable,pollrate,flag}
 * (the stock kernel). The class is created
 * once by the bh1745 ALS driver, which is also the only other user, so this
 * driver never calls class_create("meizu") itself.
 */
#if IS_ENABLED(CONFIG_MTK_BH1745)
extern struct class *meizu_sensor_class_get(void);
#else
static inline struct class *meizu_sensor_class_get(void)
{
	return NULL;
}
#endif

struct mmc3530x_data {
	struct i2c_client *client;
	struct mutex lock;
	atomic_t suspend;
	u32 gain[3];
	int last[3];
	u8 raw[6];
	int enabled;
	int pollrate;
	int flag;
	struct class *meizu_class;
	struct device *meizu_dev;
};

static struct mmc3530x_data *mmc3530x_obj;
static int mmc3530x_init_flag = -1;

struct mag_hw mag_cust;
static struct mag_hw *hw = &mag_cust;

static int mmc3530x_i2c_read(struct i2c_client *client, u8 reg, u8 *buf,
			     int len)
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
		MSE_ERR("read reg 0x%02x failed: %d\n", reg, ret);
		return -EIO;
	}

	return 0;
}

static int mmc3530x_i2c_write(struct i2c_client *client, u8 reg, u8 value)
{
	u8 buf[2] = { reg, value };
	int ret;

	ret = i2c_master_send(client, buf, 2);
	if (ret != 2) {
		MSE_ERR("write reg 0x%02x/0x%02x failed: %d\n", reg, value, ret);
		return -EIO;
	}

	return 0;
}

/*
 * Exact sequence of the stock mz_mag_probe(), together with the delay
 * that the stock code inserts between the writes (usleep_range values).
 */
static const struct {
	u8 reg;
	u8 val;
	u16 delay_ms;
} mmc3530x_init_seq[] = {
	{ MMC3530X_REG_CTRL, 0x80, 50 },
	{ MMC3530X_REG_CTRL, 0x40, 1 },
	{ MMC3530X_REG_CTRL, 0x00, 50 },
	{ MMC3530X_REG_CTRL, 0x80, 50 },
	{ MMC3530X_REG_CTRL, 0x20, 1 },
	{ MMC3530X_REG_CTRL, 0x00, 1 },
	{ MMC3530X_REG_CTRL2, 0x00, 10 },
	{ MMC3530X_REG_CTRL, 0x01, 10 },
	{ MMC3530X_REG_CTRL, 0x01, 0 },
};

/*
 * Gain trim of the stock mz_mag_probe(), computed from the four bytes
 * read at register 0x1b:
 *   t1 = ((b1 & 0x03) << 4) | (b2 >> 4);  if (t1 > 0x1f) t1 = 0x20 - t1;
 *   gain_y = t1 * 6 + 1000;
 *   t2 = b3 & 0x3f;                       if (t2 > 0x1f) t2 = 0x20 - t2;
 *   gain_z = (13 * t2) / 10 + (((30 * t2) % 100) + 5 * t2) / 100;
 * TODO: the stock gain_z expression has no "+1000" base unlike gain_x/gain_y,
 * which yields a very small z scale (0..41).  Ported verbatim so that the
 * behaviour matches the stock binary; needs validation on hardware.
 */
static int mmc3530x_read_trim(struct i2c_client *client, u32 *gain)
{
	u8 trim[4] = { 0 };
	u32 t, v;
	int err;

	err = mmc3530x_i2c_read(client, MMC3530X_REG_TRIM, trim, 4);
	if (err)
		return err;

	t = (((u32)trim[1] & 0x03) << 4) | ((u32)trim[2] >> 4);
	if (t > 0x1f)
		t = 0x20 - t;
	gain[0] = 1000;
	gain[1] = t * 6 + 1000;

	v = (u32)trim[3] & 0x3f;
	if (v > 0x1f)
		v = 0x20 - v;
	gain[2] = (13 * v) / 10 + ((((30 * v) % 100) + 5 * v) / 100);

	MSE_LOG("trim 0x1b: %02x %02x %02x %02x -> gain %u/%u/%u\n",
		trim[0], trim[1], trim[2], trim[3], gain[0], gain[1], gain[2]);

	return 0;
}

static int mmc3530x_init_client(struct i2c_client *client)
{
	u8 id = 0;
	int i, err;

	/* The stock driver refuses anything that is not @0x30 */
	if (client->addr != MMC3530X_I2C_ADDR)
		MSE_ERR("unexpected i2c address 0x%02x\n", client->addr);

	err = mmc3530x_i2c_read(client, MMC3530X_REG_ID, &id, 1);
	if (err)
		return err;

	if (id != MMC3530X_ID_VAL) {
		MSE_ERR("not a mmc3530, id = 0x%02x\n", id);
		return -ENODEV;
	}

	for (i = 0; i < ARRAY_SIZE(mmc3530x_init_seq); i++) {
		err = mmc3530x_i2c_write(client, mmc3530x_init_seq[i].reg,
					 mmc3530x_init_seq[i].val);
		if (err)
			return err;
		if (mmc3530x_init_seq[i].delay_ms)
			msleep(mmc3530x_init_seq[i].delay_ms);
	}

	return 0;
}

/*
 * Data path of the stock mmc3530_get_mag_data().
 *   status  = reg 0x06, bit0 = data ready
 *   words   = regs 0x00..0x05, little endian
 *   x = (w0 - 0x8000) * gain_x / 1000
 *   y = (w1 - w2)     * gain_y / 1000
 *   z = -((w1 + w2) - 0x10000) * gain_z / 1000
 * The (y - z, -(y + z)) pair is the 45 degree bridge arrangement of the
 * MMC3530X and is reproduced verbatim from the stock driver.
 */
static int mmc3530x_read_mag(struct i2c_client *client, int *x, int *y, int *z)
{
	struct mmc3530x_data *obj = mmc3530x_obj;
	u32 w0, w1, w2;
	u8 status = 0;
	int err;

	err = mmc3530x_i2c_read(client, MMC3530X_REG_STATUS, &status, 1);
	if (err)
		return err;

	if (!(status & 0x01))
		return -EAGAIN;

	err = mmc3530x_i2c_read(client, MMC3530X_REG_DATA, obj->raw, 6);
	if (err)
		return err;

	w0 = ((u32)obj->raw[1] << 8) | obj->raw[0];
	w1 = ((u32)obj->raw[3] << 8) | obj->raw[2];
	w2 = ((u32)obj->raw[5] << 8) | obj->raw[4];

	*x = (int)(((s32)(w0 - 0x8000) * (s32)obj->gain[0]) / 1000);
	*y = (int)(((s32)(w1 - w2) * (s32)obj->gain[1]) / 1000);
	*z = (int)(-(((s32)(w1 + w2 - 0x10000)) * (s32)obj->gain[2]) / 1000);

	/* -> 1/MMC3530X_CONVERT uT units, see MMC3530X_CONVERT */
	*x = *x * 1000 / MMC3530X_CONVERT;
	*y = *y * 1000 / MMC3530X_CONVERT;
	*z = *z * 1000 / MMC3530X_CONVERT;

	obj->last[0] = *x;
	obj->last[1] = *y;
	obj->last[2] = *z;

	return 0;
}

static int mmc3530x_get_data_m(int *x, int *y, int *z, int *status)
{
	struct mmc3530x_data *obj = mmc3530x_obj;
	int err;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->lock);
	err = mmc3530x_read_mag(obj->client, x, y, z);
	if (err) {
		*x = obj->last[0];
		*y = obj->last[1];
		*z = obj->last[2];
	}
	mutex_unlock(&obj->lock);

	*status = SENSOR_STATUS_ACCURACY_HIGH;

	return 0;
}

/*
 * TODO: the MTK framework expects orientation angles here.  Meizu computed the
 * orientation sensor in the HAL ("Orientation Sensor | Memsic Inc" in
 * dumpsys), so the kernel path returns the field vector unchanged.
 */
static int mmc3530x_get_data_o(int *x, int *y, int *z, int *status)
{
	return mmc3530x_get_data_m(x, y, z, status);
}

static int mmc3530x_m_open_report_data(int open)
{
	return 0;
}

static int mmc3530x_m_enable(int en)
{
	struct mmc3530x_data *obj = mmc3530x_obj;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->lock);
	mmc3530x_i2c_write(obj->client, MMC3530X_REG_CTRL, en ? 0x01 : 0x00);
	mutex_unlock(&obj->lock);

	MSE_LOG("m_enable %d\n", en);

	return 0;
}

static int mmc3530x_m_set_delay(u64 ns)
{
	return 0;
}

static int mmc3530x_o_open_report_data(int open)
{
	return 0;
}

static int mmc3530x_o_enable(int en)
{
	return mmc3530x_m_enable(en);
}

static int mmc3530x_o_set_delay(u64 ns)
{
	return 0;
}

/* /sys/class/meizu/compass - stock HAL ABI, (VENDOR_CAMERA_SENSORS_RE 3.4) */
static ssize_t compass_enable_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%d\n", obj ? obj->enabled : 0);
}

static ssize_t compass_enable_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);
	long enable = 0;

	if (!obj)
		return -ENODEV;

	if (kstrtol(buf, 10, &enable))
		return -EINVAL;

	if (mmc3530x_m_enable(enable ? 1 : 0))
		return -EIO;

	obj->enabled = enable ? 1 : 0;

	return count;
}

static ssize_t pollrate_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%d\n", obj ? obj->pollrate : 0);
}

static ssize_t pollrate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);
	long rate = 0;

	if (!obj)
		return -ENODEV;

	if (kstrtol(buf, 10, &rate))
		return -EINVAL;

	obj->pollrate = rate < 0 ? 0 : (int)rate;

	return count;
}

static ssize_t flag_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%d\n", obj ? obj->flag : 0);
}

static ssize_t flag_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);
	long flag = 0;

	if (!obj)
		return -ENODEV;

	if (kstrtol(buf, 10, &flag))
		return -EINVAL;

	obj->flag = (int)flag;

	return count;
}

static DEVICE_ATTR_RW(compass_enable);
static DEVICE_ATTR_RW(pollrate);
static DEVICE_ATTR_RW(flag);

static struct attribute *mmc3530x_meizu_attributes[] = {
	&dev_attr_compass_enable.attr,
	&dev_attr_pollrate.attr,
	&dev_attr_flag.attr,
	NULL
};

static struct attribute_group mmc3530x_meizu_attr_group = {
	.attrs = mmc3530x_meizu_attributes,
};

static void mmc3530x_meizu_sysfs_register(struct mmc3530x_data *obj)
{
	obj->meizu_class = meizu_sensor_class_get();
	if (!obj->meizu_class)
		return;

	obj->meizu_dev = device_create(obj->meizu_class, &obj->client->dev, 0,
				       obj, MMC3530X_MEIZU_DEV_NAME);
	if (IS_ERR(obj->meizu_dev)) {
		MSE_ERR("create meizu/%s device failed: %ld\n",
			MMC3530X_MEIZU_DEV_NAME, PTR_ERR(obj->meizu_dev));
		obj->meizu_dev = NULL;
		return;
	}

	if (sysfs_create_group(&obj->meizu_dev->kobj,
			       &mmc3530x_meizu_attr_group)) {
		MSE_ERR("create meizu/%s attributes failed\n",
			MMC3530X_MEIZU_DEV_NAME);
		device_destroy(obj->meizu_class, 0);
		obj->meizu_dev = NULL;
	}
}

static void mmc3530x_meizu_sysfs_unregister(struct mmc3530x_data *obj)
{
	if (!obj->meizu_dev)
		return;

	sysfs_remove_group(&obj->meizu_dev->kobj, &mmc3530x_meizu_attr_group);
	device_destroy(obj->meizu_class, 0);
	obj->meizu_dev = NULL;
}

#ifdef CONFIG_PM_SLEEP
static int mmc3530x_suspend(struct device *dev)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);

	if (!obj)
		return 0;

	atomic_set(&obj->suspend, 1);
	mmc3530x_i2c_write(obj->client, MMC3530X_REG_CTRL, 0x00);

	return 0;
}

static int mmc3530x_resume(struct device *dev)
{
	struct mmc3530x_data *obj = dev_get_drvdata(dev);

	if (!obj)
		return 0;

	mmc3530x_init_client(obj->client);
	mmc3530x_read_trim(obj->client, obj->gain);
	atomic_set(&obj->suspend, 0);

	return 0;
}

static const struct dev_pm_ops mmc3530x_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(mmc3530x_suspend, mmc3530x_resume)
};

#define MMC3530X_PM_OPS	(&mmc3530x_pm_ops)
#else
#define MMC3530X_PM_OPS	NULL
#endif

static int mmc3530x_i2c_probe(struct i2c_client *client,
			      const struct i2c_device_id *id)
{
	struct mmc3530x_data *obj;
	struct mag_control_path ctl = { 0 };
	struct mag_data_path mag_data = { 0 };
	int err;

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return -ENOMEM;

	obj->client = client;
	mutex_init(&obj->lock);
	atomic_set(&obj->suspend, 0);

	i2c_set_clientdata(client, obj);
	dev_set_drvdata(&client->dev, obj);
	mmc3530x_obj = obj;

	err = mmc3530x_init_client(client);
	if (err) {
		MSE_ERR("init client failed: %d\n", err);
		goto err_free;
	}

	err = mmc3530x_read_trim(client, obj->gain);
	if (err)
		goto err_free;

	ctl.is_use_common_factory = true;
	ctl.m_open_report_data = mmc3530x_m_open_report_data;
	ctl.m_set_delay = mmc3530x_m_set_delay;
	ctl.m_enable = mmc3530x_m_enable;
	ctl.o_open_report_data = mmc3530x_o_open_report_data;
	ctl.o_set_delay = mmc3530x_o_set_delay;
	ctl.o_enable = mmc3530x_o_enable;
	ctl.is_report_input_direct = false;
	ctl.is_support_batch = hw->is_batch_supported;

	err = mag_register_control_path(&ctl);
	if (err) {
		MSE_ERR("register control path failed: %d\n", err);
		goto err_free;
	}

	mag_data.div_m = 1000;
	mag_data.div_o = 1000;
	mag_data.get_data_m = mmc3530x_get_data_m;
	mag_data.get_data_o = mmc3530x_get_data_o;

	err = mag_register_data_path(&mag_data);
	if (err) {
		MSE_ERR("register data path failed: %d\n", err);
		goto err_free;
	}

	mmc3530x_meizu_sysfs_register(obj);

	mmc3530x_init_flag = 0;
	MSE_LOG("%s: OK\n", __func__);

	return 0;

err_free:
	dev_set_drvdata(&client->dev, NULL);
	mmc3530x_obj = NULL;
	mmc3530x_init_flag = -1;
	kfree(obj);
	return err;
}

static int mmc3530x_i2c_remove(struct i2c_client *client)
{
	struct mmc3530x_data *obj = i2c_get_clientdata(client);

	if (!obj)
		return 0;

	mmc3530x_i2c_write(client, MMC3530X_REG_CTRL, 0x00);

	mmc3530x_meizu_sysfs_unregister(obj);

	dev_set_drvdata(&client->dev, NULL);
	mmc3530x_obj = NULL;
	mmc3530x_init_flag = -1;
	kfree(obj);

	return 0;
}

static const struct i2c_device_id mmc3530x_id[] = {
	{ MMC3530X_DEV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mmc3530x_id);

#ifdef CONFIG_OF
static const struct of_device_id mmc3530x_of_match[] = {
	{ .compatible = MMC3530X_COMPATIBLE },
	{ }
};
MODULE_DEVICE_TABLE(of, mmc3530x_of_match);
#endif

static struct i2c_driver mmc3530x_i2c_driver = {
	.probe		= mmc3530x_i2c_probe,
	.remove		= mmc3530x_i2c_remove,
	.id_table	= mmc3530x_id,
	.driver = {
		.name	= MMC3530X_DEV_NAME,
		.owner	= THIS_MODULE,
		.pm	= MMC3530X_PM_OPS,
#ifdef CONFIG_OF
		.of_match_table = mmc3530x_of_match,
#endif
	},
};

static int mmc3530x_local_init(void)
{
	if (i2c_add_driver(&mmc3530x_i2c_driver)) {
		MSE_ERR("add i2c driver failed\n");
		return -1;
	}

	if (mmc3530x_init_flag == -1) {
		MSE_ERR("%s init failed\n", __func__);
		i2c_del_driver(&mmc3530x_i2c_driver);
		return -1;
	}

	return 0;
}

static int mmc3530x_local_uninit(void)
{
	i2c_del_driver(&mmc3530x_i2c_driver);
	return 0;
}

static struct mag_init_info mmc3530x_init_info = {
	.name	= MMC3530X_DEV_NAME,
	.init	= mmc3530x_local_init,
	.uninit	= mmc3530x_local_uninit,
};

static int __init mmc3530x_init(void)
{
	hw->i2c_num = 1;
	hw->i2c_addr[0] = MMC3530X_I2C_ADDR;
	hw->direction = 0;
	hw->is_batch_supported = false;

	mag_driver_add(&mmc3530x_init_info);

	return 0;
}

static void __exit mmc3530x_exit(void)
{
}

module_init(mmc3530x_init);
module_exit(mmc3530x_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Memsic MMC3530X magnetometer driver");
