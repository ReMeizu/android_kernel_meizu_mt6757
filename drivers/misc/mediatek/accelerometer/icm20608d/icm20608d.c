/*
 * InvenSense ICM20608D accelerometer driver (MTK 4.4.15 sensor framework)
 *
 * Meizu PRO 7 Standard (M1792L / MT6757CD): i2c bus 2, address 0x68, DT node
 * "inven,icm20608d" with axis_map_x/y/z + negate_x/y/z (
 * stock-boot-dtb.dts).  The stock kernel used the full InvenSense DMP driver
 * (inv_mpu_probe/inv_mpu_initialize, pedometer, flip, raise-to-wake); this is
 * a register level port of the same hardware without the DMP engine.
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

#include <cust_acc.h>
#include <hwmsensor.h>
#include <accel.h>

#include "icm20608d.h"

#define ICM_TAG		"[ACC/ICM20608D] "
#define ICM_LOG(fmt, args...) pr_debug(ICM_TAG fmt, ##args)
#define ICM_ERR(fmt, args...) pr_err(ICM_TAG "%s: " fmt, __func__, ##args)

#define ICM_BUFSIZE	6
#define ICM_AXES_NUM	3

struct icm20608d_data {
	struct i2c_client *client;
	struct mutex lock;
	atomic_t delay;
	atomic_t suspend;
	u8 axis_map[ICM_AXES_NUM];
	u8 negate[ICM_AXES_NUM];
	int cali[ICM_AXES_NUM];
	u8 raw[ICM_BUFSIZE];
};

static struct icm20608d_data *icm20608d_obj;
static int icm20608d_init_flag = -1;

static struct acc_hw acc_cust;
static struct acc_hw *hw = &acc_cust;

static int icm20608d_i2c_read(struct i2c_client *client, u8 reg, u8 *buf,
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
		ICM_ERR("read reg 0x%02x failed: %d\n", reg, ret);
		return -EIO;
	}

	return 0;
}

static int icm20608d_i2c_write(struct i2c_client *client, u8 reg, u8 value)
{
	u8 buf[2] = { reg, value };
	int ret;

	ret = i2c_master_send(client, buf, 2);
	if (ret != 2) {
		ICM_ERR("write reg 0x%02x/0x%02x failed: %d\n", reg, value, ret);
		return -EIO;
	}

	return 0;
}

/*
 * (stock inv_mpu_initialize): WHO_AM_I is read from 0x75 and the stock
 * code only rejects values outside 0x01..0xFE, then PWR_MGMT_1 is written with
 * 0x80 (device reset) before the clock source is selected.
 */
static int icm20608d_init_client(struct i2c_client *client)
{
	u8 whoami = 0;
	int err;

	err = icm20608d_i2c_read(client, ICM20608D_REG_WHO_AM_I, &whoami, 1);
	if (err)
		return err;

	ICM_LOG("icm20608d whoami = 0x%02x (expected 0x%02x)\n", whoami,
		ICM20608D_WHO_AM_I_VAL);

	err = icm20608d_i2c_write(client, ICM20608D_REG_PWR_MGMT_1,
				  ICM20608D_PWR_RESET);
	if (err)
		return err;
	msleep(100);

	err = icm20608d_i2c_write(client, ICM20608D_REG_PWR_MGMT_1,
				  ICM20608D_PWR_CLK_PLL);
	if (err)
		return err;

	err = icm20608d_i2c_write(client, ICM20608D_REG_PWR_MGMT_2, 0x00);
	if (err)
		return err;

	err = icm20608d_i2c_write(client, ICM20608D_REG_CONFIG,
				  ICM20608D_CFG_DLPF);
	if (err)
		return err;

	err = icm20608d_i2c_write(client, ICM20608D_REG_SMPLRT_DIV, 0x00);
	if (err)
		return err;

	err = icm20608d_i2c_write(client, ICM20608D_REG_ACCEL_CONFIG,
				  ICM20608D_ACCEL_FS_2G);
	if (err)
		return err;

	err = icm20608d_i2c_write(client, ICM20608D_REG_ACCEL_CONFIG2,
				  ICM20608D_ACCEL_DLPF);
	if (err)
		return err;

	return 0;
}

static int icm20608d_set_enable(struct i2c_client *client, int enable)
{
	return icm20608d_i2c_write(client, ICM20608D_REG_PWR_MGMT_2,
				   enable ? 0x00 : 0x3F);
}

/*
 * Output unit is mg; acc_data_path.vender_div == 1000, i.e. the HAL divides by
 * 1000 to obtain g.  +-2 g range -> 16384 LSB/g.
 */
static int icm20608d_read_xyz(struct i2c_client *client, int *x, int *y, int *z)
{
	struct icm20608d_data *obj = i2c_get_clientdata(client);
	s16 raw[ICM_AXES_NUM];
	int out[ICM_AXES_NUM];
	int i, err;

	err = icm20608d_i2c_read(client, ICM20608D_REG_ACCEL_XOUT_H, obj->raw,
				 ICM_BUFSIZE);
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

		out[i] = out[i] * 1000 / ICM20608D_ACCEL_LSB_PER_G;
		out[i] += obj->cali[i];
	}

	*x = out[0];
	*y = out[1];
	*z = out[2];

	return 0;
}

static int icm20608d_get_data(int *x, int *y, int *z, int *status)
{
	struct icm20608d_data *obj = icm20608d_obj;
	int err;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->lock);
	err = icm20608d_read_xyz(obj->client, x, y, z);
	mutex_unlock(&obj->lock);

	if (err)
		return err;

	*status = SENSOR_STATUS_ACCURACY_MEDIUM;

	return 0;
}

static int icm20608d_open_report_data(int open)
{
	return 0;
}

static int icm20608d_enable_nodata(int en)
{
	struct icm20608d_data *obj = icm20608d_obj;

	if (!obj)
		return -ENODEV;

	mutex_lock(&obj->lock);
	icm20608d_set_enable(obj->client, en ? 1 : 0);
	mutex_unlock(&obj->lock);

	ICM_LOG("enable_nodata %d\n", en);

	return 0;
}

static int icm20608d_set_delay(u64 ns)
{
	struct icm20608d_data *obj = icm20608d_obj;
	int ms;

	if (!obj)
		return -ENODEV;

	ms = (int)(ns / 1000000ULL);
	if (ms < 5)
		ms = 5;

	atomic_set(&obj->delay, ms);

	return 0;
}

static void icm20608d_parse_dt(struct device *dev,
			       struct icm20608d_data *obj)
{
	struct device_node *np = dev->of_node;
	u32 val = 0;
	int i;

	for (i = 0; i < ICM_AXES_NUM; i++) {
		obj->axis_map[i] = i;
		obj->negate[i] = 0;
	}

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

	ICM_LOG("axis map %d/%d/%d negate %d/%d/%d\n", obj->axis_map[0],
		obj->axis_map[1], obj->axis_map[2], obj->negate[0],
		obj->negate[1], obj->negate[2]);
}

static int icm20608d_i2c_probe(struct i2c_client *client,
			       const struct i2c_device_id *id)
{
	struct icm20608d_data *obj;
	struct acc_control_path ctl_path = { 0 };
	struct acc_data_path data_path = { 0 };
	int err;

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return -ENOMEM;

	obj->client = client;
	mutex_init(&obj->lock);
	atomic_set(&obj->delay, 20);
	atomic_set(&obj->suspend, 0);

	icm20608d_parse_dt(&client->dev, obj);

	i2c_set_clientdata(client, obj);
	icm20608d_obj = obj;

	err = icm20608d_init_client(client);
	if (err) {
		ICM_ERR("init client failed: %d\n", err);
		goto err_free;
	}

	err = icm20608d_set_enable(client, 1);
	if (err)
		goto err_free;

	ctl_path.is_use_common_factory = true;
	ctl_path.open_report_data = icm20608d_open_report_data;
	ctl_path.enable_nodata = icm20608d_enable_nodata;
	ctl_path.set_delay = icm20608d_set_delay;
	ctl_path.is_report_input_direct = false;
	ctl_path.is_support_batch = hw->is_batch_supported;

	err = acc_register_control_path(&ctl_path);
	if (err) {
		ICM_ERR("register control path failed: %d\n", err);
		goto err_free;
	}

	data_path.get_data = icm20608d_get_data;
	data_path.vender_div = 1000;

	err = acc_register_data_path(&data_path);
	if (err) {
		ICM_ERR("register data path failed: %d\n", err);
		goto err_free;
	}

	icm20608d_init_flag = 0;
	ICM_LOG("%s: OK\n", __func__);

	return 0;

err_free:
	icm20608d_obj = NULL;
	icm20608d_init_flag = -1;
	kfree(obj);
	return err;
}

static int icm20608d_i2c_remove(struct i2c_client *client)
{
	struct icm20608d_data *obj = i2c_get_clientdata(client);

	if (!obj)
		return 0;

	icm20608d_set_enable(client, 0);

	icm20608d_obj = NULL;
	icm20608d_init_flag = -1;
	kfree(obj);

	return 0;
}

#ifdef CONFIG_PM_SLEEP
static int icm20608d_suspend(struct device *dev)
{
	struct icm20608d_data *obj = dev_get_drvdata(dev);

	if (!obj)
		return 0;

	atomic_set(&obj->suspend, 1);
	icm20608d_set_enable(obj->client, 0);

	return 0;
}

static int icm20608d_resume(struct device *dev)
{
	struct icm20608d_data *obj = dev_get_drvdata(dev);

	if (!obj)
		return 0;

	icm20608d_init_client(obj->client);
	icm20608d_set_enable(obj->client, 1);
	atomic_set(&obj->suspend, 0);

	return 0;
}

static const struct dev_pm_ops icm20608d_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(icm20608d_suspend, icm20608d_resume)
};

#define ICM_PM_OPS	(&icm20608d_pm_ops)
#else
#define ICM_PM_OPS	NULL
#endif

static const struct i2c_device_id icm20608d_id[] = {
	{ ICM20608D_DEV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, icm20608d_id);

#ifdef CONFIG_OF
static const struct of_device_id icm20608d_of_match[] = {
	{ .compatible = ICM20608D_COMPATIBLE },
	{ }
};
MODULE_DEVICE_TABLE(of, icm20608d_of_match);
#endif

static struct i2c_driver icm20608d_i2c_driver = {
	.probe		= icm20608d_i2c_probe,
	.remove		= icm20608d_i2c_remove,
	.id_table	= icm20608d_id,
	.driver = {
		.name	= ICM20608D_DEV_NAME,
		.owner	= THIS_MODULE,
		.pm	= ICM_PM_OPS,
#ifdef CONFIG_OF
		.of_match_table = icm20608d_of_match,
#endif
	},
};

static int icm20608d_local_init(void)
{
	if (i2c_add_driver(&icm20608d_i2c_driver)) {
		ICM_ERR("add i2c driver failed\n");
		return -1;
	}

	if (icm20608d_init_flag == -1) {
		ICM_ERR("%s init failed\n", __func__);
		i2c_del_driver(&icm20608d_i2c_driver);
		return -1;
	}

	return 0;
}

static int icm20608d_local_uninit(void)
{
	i2c_del_driver(&icm20608d_i2c_driver);
	return 0;
}

static struct acc_init_info icm20608d_init_info = {
	.name	= ICM20608D_DEV_NAME,
	.init	= icm20608d_local_init,
	.uninit	= icm20608d_local_uninit,
};

static int __init icm20608d_init(void)
{
	struct device_node *node;

	hw->i2c_num = 2;
	hw->direction = 0;
	hw->is_batch_supported = false;
	hw->firlen = 0;

	node = of_find_compatible_node(NULL, NULL, ICM20608D_COMPATIBLE);
	if (!node)
		ICM_ERR("no DT node \"%s\"\n", ICM20608D_COMPATIBLE);

	acc_driver_add(&icm20608d_init_info);

	return 0;
}

static void __exit icm20608d_exit(void)
{
}

module_init(icm20608d_init);
module_exit(icm20608d_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("InvenSense ICM20608D accelerometer driver");
