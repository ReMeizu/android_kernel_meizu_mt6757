/*
 * Copyright (C) 2017 MediaTek Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

/*
 * TWL80125 camera LDO driver, Meizu PRO 7 Standard (pro7s / M1792L).
 *
 * The stock kernel registers this chip from an arch initcall with
 * i2c_register_board_info(3, ...) and never gives it a DT node, so the DTB
 * and the stock boot image only differ in how the i2c client is created.
 * This driver supports both: an OF match for "mediatek,twl80125" /
 * "ti,twl80125" when a node exists, and the board_info fallback otherwise.
 *
 * Register map, per-rail bits and the AF helper semantics are
 * disassembly-verified from the stock boot image; see
 * the stock kernel
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/mutex.h>
#include <linux/string.h>

#include "twl80125.h"

#define PFX "TWL80125: "

#define TWL80125_REG_VOLTAGE_CTRL	0x0a
#define TWL80125_REG_LDO_CTRL		0x0b

/*
 * The chip keeps no state we can rely on across power-off, so -ENODEV from an
 * unprobed client is propagated to the caller instead of being swallowed: the
 * camera power sequence is still valid without the LDO block, it just runs on
 * whatever the rails power up with.
 */
static struct i2c_client *twl80125_client;

/* Serialises the read-modify-write of the LDO enable register. */
static DEFINE_MUTEX(twl80125_ldo_lock);

static int twl80125_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	int ret;

	if (client == NULL)
		return -ENODEV;

	ret = i2c_smbus_write_byte_data(client, reg, val);
	if (ret < 0)
		pr_err(PFX "write 0x%02x = 0x%02x failed (%d)\n", reg, val, ret);
	return ret;
}

static int twl80125_read_reg(struct i2c_client *client, u8 reg)
{
	if (client == NULL)
		return -ENODEV;

	return i2c_smbus_read_byte_data(client, reg);
}

int TWL80125_set_voltage(int mode)
{
	struct i2c_client *client = twl80125_client;
	int ret;

	if (client == NULL) {
		pr_err(PFX "set_voltage(%d): no i2c client\n", mode);
		return -ENODEV;
	}

	mutex_lock(&twl80125_ldo_lock);

	ret = twl80125_write_reg(client, TWL80125_REG_VOLTAGE_CTRL, 0x00);

	switch (mode) {
	case 0:	/* rear colour IMX386 */
		ret = twl80125_write_reg(client, 0x08, 0x5c);
		ret |= twl80125_write_reg(client, 0x09, 0x5c);
		ret |= twl80125_write_reg(client, 0x03, 0x28);
		break;
	case 1:	/* front S5K3P8SP */
		ret = twl80125_write_reg(client, 0x07, 0x34);
		break;
	case 2:	/* rear mono IMX386 */
		ret = twl80125_write_reg(client, 0x05, 0x5c);
		ret |= twl80125_write_reg(client, 0x06, 0x58);
		ret |= twl80125_write_reg(client, 0x07, 0x34);
		ret |= twl80125_write_reg(client, 0x02, 0x28);
		break;
	default:
		pr_err(PFX "set_voltage: unknown mode %d\n", mode);
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&twl80125_ldo_lock);

	return ret;
}
EXPORT_SYMBOL(TWL80125_set_voltage);

/*
 * DIAGNOSTIC (k38 camera SUB probe): dump regs 0x00..0x0b into buf.
 * Returns the number of bytes written, or a negative errno.
 */
int TWL80125_dump(char *buf, size_t len)
{
	struct i2c_client *client = twl80125_client;
	int i, val, n = 0;

	if (client == NULL)
		return scnprintf(buf, len, "TWL80125: no i2c client\n");

	mutex_lock(&twl80125_ldo_lock);
	for (i = 0; i <= 0x0b; i++) {
		val = twl80125_read_reg(client, i);
		if (val < 0)
			n += scnprintf(buf + n, len - n, "TWL80125[0x%02x] = err %d\n", i, val);
		else
			n += scnprintf(buf + n, len - n, "TWL80125[0x%02x] = 0x%02x\n", i, val);
	}
	mutex_unlock(&twl80125_ldo_lock);

	return n;
}
EXPORT_SYMBOL(TWL80125_dump);

int TWL80125_Enable_LDO(u8 bits)
{
	struct i2c_client *client = twl80125_client;
	int val, ret;

	if (client == NULL) {
		pr_err(PFX "Enable_LDO(0x%02x): no i2c client\n", bits);
		return -ENODEV;
	}

	mutex_lock(&twl80125_ldo_lock);

	val = twl80125_read_reg(client, TWL80125_REG_LDO_CTRL);
	if (val < 0) {
		mutex_unlock(&twl80125_ldo_lock);
		pr_err(PFX "Enable_LDO(0x%02x): read failed (%d)\n", bits, val);
		return val;
	}

	ret = twl80125_write_reg(client, TWL80125_REG_LDO_CTRL, (u8)val | bits);
	mutex_unlock(&twl80125_ldo_lock);

	return ret;
}
EXPORT_SYMBOL(TWL80125_Enable_LDO);

int TWL80125_Disable_LDO(u8 bits)
{
	struct i2c_client *client = twl80125_client;
	int val, ret;

	if (client == NULL) {
		pr_err(PFX "Disable_LDO(0x%02x): no i2c client\n", bits);
		return -ENODEV;
	}

	mutex_lock(&twl80125_ldo_lock);

	val = twl80125_read_reg(client, TWL80125_REG_LDO_CTRL);
	if (val < 0) {
		mutex_unlock(&twl80125_ldo_lock);
		pr_err(PFX "Disable_LDO(0x%02x): read failed (%d)\n", bits, val);
		return val;
	}

	ret = twl80125_write_reg(client, TWL80125_REG_LDO_CTRL, (u8)val & ~bits);
	mutex_unlock(&twl80125_ldo_lock);

	return ret;
}
EXPORT_SYMBOL(TWL80125_Disable_LDO);

/*
 * AFVDD power hooks.
 *
 * The stock kernel additionally reprogrammed the per-mode voltage DAC
 * (set_voltage(0) / set_voltage(2)) here. That rewrites the shared DVDD codes
 * of the *other* rear sensor, so we only touch the AF bit and keep the block
 * enabled: a lens release must never take the imaging rails down.
 */
int camera_main_af_power(int on)
{
	int ret;

	kd_twl80125_en_pin_assert();

	if (on) {
		mdelay(5);
		ret = TWL80125_Enable_LDO(TWL80125_BIT_MAIN_AF);
		mdelay(1);
	} else {
		ret = TWL80125_Disable_LDO(TWL80125_BIT_MAIN_AF);
		mdelay(1);
	}

	return ret;
}
EXPORT_SYMBOL(camera_main_af_power);

int camera_main2_af_power(int on)
{
	int ret;

	kd_twl80125_en_pin_assert();

	if (on) {
		mdelay(5);
		ret = TWL80125_Enable_LDO(TWL80125_BIT_MAIN2_AF);
		mdelay(1);
	} else {
		ret = TWL80125_Disable_LDO(TWL80125_BIT_MAIN2_AF);
		mdelay(1);
	}

	return ret;
}
EXPORT_SYMBOL(camera_main2_af_power);

static int TWL80125_probe(struct i2c_client *client,
			  const struct i2c_device_id *id)
{
	int ldo;

	pr_err(PFX "probe start--->\n");

	twl80125_client = client;

	ldo = twl80125_read_reg(client, TWL80125_REG_LDO_CTRL);
	if (ldo < 0)
		pr_err(PFX "register 0x%02x unreadable (%d), check i2c-%d 0x%02x\n",
		       TWL80125_REG_LDO_CTRL, ldo, client->adapter->nr,
		       client->addr);
	else
		pr_err(PFX "i2c-%d 0x%02x register 0x%02x = 0x%02x\n",
		       client->adapter->nr, client->addr,
		       TWL80125_REG_LDO_CTRL, ldo);

	pr_err(PFX "probe done -\n");

	return 0;
}

static int TWL80125_remove(struct i2c_client *client)
{
	if (twl80125_client == client)
		twl80125_client = NULL;

	return 0;
}

static const struct i2c_device_id TWL80125_id[] = {
	{TWL80125_DRVNAME, 0},
	{}
};
MODULE_DEVICE_TABLE(i2c, TWL80125_id);

static const struct of_device_id TWL80125_of_match[] = {
	{.compatible = "mediatek,twl80125"},
	{.compatible = "ti,twl80125"},
	{}
};
MODULE_DEVICE_TABLE(of, TWL80125_of_match);

static struct i2c_driver TWL80125_driver = {
	.probe = TWL80125_probe,
	.remove = TWL80125_remove,
	.driver = {
		.name = TWL80125_DRVNAME,
		.of_match_table = TWL80125_of_match,
	},
	.id_table = TWL80125_id,
};

static struct i2c_board_info twl80125_board_info = {
	I2C_BOARD_INFO(TWL80125_DRVNAME, TWL80125_I2C_ADDR),
};

/*
 * A DTB node means the i2c core instantiates the client from DT; registering
 * board_info as well would create a second client on the same address.
 */
static bool twl80125_node_present(void)
{
	static const char * const compatible[] = {
		"mediatek,twl80125",
		"ti,twl80125",
	};
	struct device_node *np;
	int i;

	for (i = 0; i < ARRAY_SIZE(compatible); i++) {
		np = of_find_compatible_node(NULL, NULL, compatible[i]);
		if (np) {
			of_node_put(np);
			return true;
		}
	}

	np = of_find_node_by_name(NULL, "twl80125");
	if (np) {
		of_node_put(np);
		return true;
	}

	return false;
}

static int __init TWL80125_init(void)
{
	int ret;

	if (twl80125_node_present()) {
		pr_err(PFX "using device tree node\n");
	} else {
		ret = i2c_register_board_info(TWL80125_I2C_BUSNUM,
					      &twl80125_board_info, 1);
		if (ret)
			pr_err(PFX "i2c_register_board_info(%d) failed (%d)\n",
			       TWL80125_I2C_BUSNUM, ret);
	}

	ret = i2c_add_driver(&TWL80125_driver);
	if (ret)
		pr_err(PFX "i2c_add_driver failed (%d)\n", ret);

	return ret;
}
arch_initcall(TWL80125_init);
