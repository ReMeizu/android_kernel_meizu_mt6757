/*
 * InvenSense ICM20608D gyroscope driver (MTK 4.4.15 sensor framework)
 *
 * Meizu PRO 7 Standard (M1792L / MT6757CD).  The ICM20608D is a single i2c
 * device (bus 2, address 0x68) shared with the accelerometer, so this driver
 * does not claim the DT i2c node again: it talks to the same slave address
 * through its own i2c dummy client and only registers the gyro data path.
 *
 * The stock kernel exposed accel and gyro from one InvenSense driver
 * (inv_mpu_probe); the MTK framework needs two independent drivers, hence the
 * split.  Register level behaviour is identical to the accelerometer port.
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
#include <linux/platform_device.h>

#include <cust_gyro.h>
#include <hwmsensor.h>
#include <gyroscope.h>

#include "icm20608d.h"

#undef GYRO_TAG
#undef GYRO_LOG
#undef GYRO_ERR
#define GYRO_TAG	"[GYRO/ICM20608D] "
#define GYRO_LOG(fmt, args...) pr_debug(GYRO_TAG fmt, ##args)
#define GYRO_ERR(fmt, args...) pr_err(GYRO_TAG "%s: " fmt, __func__, ##args)

#define ICM_GYRO_BUFSIZE	6
#define ICM_AXES_NUM		3

struct icm20608d_gyro_data {
	struct i2c_client *client;
	struct i2c_client dummy_client;
	struct i2c_adapter *adapter;
	struct mutex lock;
	atomic_t delay;
	atomic_t suspend;
	u8 axis_map[ICM_AXES_NUM];
	u8 negate[ICM_AXES_NUM];
	u8 raw[ICM_GYRO_BUFSIZE];
};

static struct icm20608d_gyro_data *icm_gyro_obj;
static int icm_gyro_init_flag = -1;

static int icm_gyro_i2c_read(struct i2c_client *client, u8 reg, u8 *buf,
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
		GYRO_ERR("read reg 0x%02x failed: %d\n", reg, ret);
		return -EIO;
	}

	return 0;
}

static int icm_gyro_i2c_write(struct i2c_client *client, u8 reg, u8 value)
{
	u8 buf[2] = { reg, value };
	struct i2c_msg msg = {
		.addr = client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret != 1) {
		GYRO_ERR("write reg 0x%02x/0x%02x failed: %d\n", reg, value, ret);
		return -EIO;
	}

	return 0;
}

static int icm_gyro_init_client(struct i2c_client *client)
{
	int err;

	err = icm_gyro_i2c_write(client, ICM20608D_REG_GYRO_CONFIG,
				 ICM20608D_GYRO_FS_2000);
	if (err)
		return err;

	/* keep both accel and gyro axes enabled */
	return icm_gyro_i2c_write(client, ICM20608D_REG_PWR_MGMT_2, 0x00);
}

static int icm_gyro_read_xyz(struct i2c_client *client, int *x, int *y, int *z)
{
	struct icm20608d_gyro_data *obj = icm_gyro_obj;
	s16 raw[ICM_AXES_NUM];
	int out[ICM_AXES_NUM];
	int i, err;

	err = icm_gyro_i2c_read(client, ICM20608D_REG_GYRO_XOUT_H, obj->raw,
				ICM_GYRO_BUFSIZE);
	if (err)
		return err;

	for (i = 0; i < ICM_AXES_NUM; i++)
		raw[i] = (s16)((obj->raw[2 * i + 1] << 8) | obj->raw[2 * i]);

	for (i = 0; i < ICM_AXES_NUM; i++) {
		int axis = obj->axis_map[i];

		if (axis >= ICM_AXES_NUM)
			axis = i;

		out[i] = (int)raw[axis];
		if (obj->negate[i])
			out[i] = -out[i];

		/* mdps: +-2000 dps range -> 16.4 LSB/dps */
		out[i] = out[i] * 1000 / ICM20608D_GYRO_LSB_PER_DPS;
	}

	*x = out[0];
	*y = out[1];
	*z = out[2];

	return 0;
}

static int icm_gyro_get_data(int *x, int *y, int *z, int *status)
{
	struct icm20608d_gyro_data *obj = icm_gyro_obj;
	int err;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->lock);
	err = icm_gyro_read_xyz(obj->client, x, y, z);
	mutex_unlock(&obj->lock);

	if (err)
		return err;

	*status = SENSOR_STATUS_ACCURACY_MEDIUM;

	return 0;
}

static int icm_gyro_open_report_data(int open)
{
	return 0;
}

static int icm_gyro_enable_nodata(int en)
{
	struct icm20608d_gyro_data *obj = icm_gyro_obj;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->lock);
	icm_gyro_i2c_write(obj->client, ICM20608D_REG_PWR_MGMT_2, 0x00);
	mutex_unlock(&obj->lock);

	GYRO_LOG("enable_nodata %d\n", en);

	return 0;
}

static int icm_gyro_set_delay(u64 ns)
{
	struct icm20608d_gyro_data *obj = icm_gyro_obj;
	int ms;

	if (!obj)
		return -ENODEV;

	ms = (int)(ns / 1000000ULL);
	if (ms < 5)
		ms = 5;

	atomic_set(&obj->delay, ms);

	return 0;
}

static void icm_gyro_parse_dt(struct icm20608d_gyro_data *obj)
{
	struct device_node *np;
	u32 val = 0;
	int i;

	for (i = 0; i < ICM_AXES_NUM; i++) {
		obj->axis_map[i] = i;
		obj->negate[i] = 0;
	}

	np = of_find_compatible_node(NULL, NULL, ICM20608D_COMPATIBLE);
	if (!np)
		return;

	if (!of_property_read_u32(np, "axis_map_x", &val))
		obj->axis_map[0] = (u8)val;
	if (!of_property_read_u32(np, "axis_map_y", &val))
		obj->axis_map[1] = (u8)val;
	if (!of_property_read_u32(np, "axis_map_z", &val))
		obj->axis_map[2] = (u8)val;

	if (!of_property_read_u32(np, "negate_x", &val))
		obj->negate[0] = (u8)val;
	if (!of_property_read_u32(np, "negate_y", &val))
		obj->negate[1] = (u8)val;
	if (!of_property_read_u32(np, "negate_z", &val))
		obj->negate[2] = (u8)val;
}

static int icm_gyro_local_init(struct platform_device *pdev)
{
	struct icm20608d_gyro_data *obj;
	struct gyro_control_path ctl_path = { 0 };
	struct gyro_data_path data_path = { 0 };
	int err;

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return -ENOMEM;

	mutex_init(&obj->lock);
	atomic_set(&obj->delay, 20);
	atomic_set(&obj->suspend, 0);
	icm_gyro_parse_dt(obj);

	obj->adapter = i2c_get_adapter(2);
	if (!obj->adapter) {
		GYRO_ERR("i2c adapter 2 not available\n");
		err = -ENODEV;
		goto err_free;
	}

	obj->dummy_client.adapter = obj->adapter;
	obj->dummy_client.addr = 0x68;
	obj->client = &obj->dummy_client;

	icm_gyro_obj = obj;

	err = icm_gyro_init_client(obj->client);
	if (err)
		goto err_put_adapter;

	ctl_path.is_use_common_factory = true;
	ctl_path.open_report_data = icm_gyro_open_report_data;
	ctl_path.enable_nodata = icm_gyro_enable_nodata;
	ctl_path.set_delay = icm_gyro_set_delay;
	ctl_path.is_report_input_direct = false;
	ctl_path.is_support_batch = false;

	err = gyro_register_control_path(&ctl_path);
	if (err) {
		GYRO_ERR("register control path failed: %d\n", err);
		goto err_put_adapter;
	}

	data_path.get_data = icm_gyro_get_data;
	data_path.vender_div = 1000;

	err = gyro_register_data_path(&data_path);
	if (err) {
		GYRO_ERR("register data path failed: %d\n", err);
		goto err_put_adapter;
	}

	icm_gyro_init_flag = 0;
	GYRO_LOG("%s: OK\n", __func__);

	return 0;

err_put_adapter:
	obj->client = NULL;
	icm_gyro_obj = NULL;
	i2c_put_adapter(obj->adapter);
err_free:
	kfree(obj);
	icm_gyro_init_flag = -1;
	return err;
}

static int icm_gyro_local_uninit(void)
{
	struct icm20608d_gyro_data *obj = icm_gyro_obj;

	if (!obj)
		return 0;

	obj->client = NULL;
	if (obj->adapter)
		i2c_put_adapter(obj->adapter);

	icm_gyro_obj = NULL;
	icm_gyro_init_flag = -1;
	kfree(obj);

	return 0;
}

static struct gyro_init_info icm20608d_gyro_init_info = {
	.name	= ICM20608D_GYRO_DEV_NAME,
	.init	= icm_gyro_local_init,
	.uninit	= icm_gyro_local_uninit,
};

static int __init icm20608d_gyro_init(void)
{
	gyro_driver_add(&icm20608d_gyro_init_info);

	return 0;
}

static void __exit icm20608d_gyro_exit(void)
{
}

module_init(icm20608d_gyro_init);
module_exit(icm20608d_gyro_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("InvenSense ICM20608D gyroscope driver");
