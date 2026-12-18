/*
 * BH1745NUC ambient light sensor - Meizu PRO 7 Standard (M1792L / MT6757CD)
 *
 * Copyright (C) 2016 MediaTek Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#ifndef __BH1745_H__
#define __BH1745_H__

#include <linux/i2c.h>
#include <linux/types.h>

/* Register map (stock-boot-Image, bh1745_init_client / get_als_data) */
#define BH1745_REG_INTERRUPT	0x40
#define BH1745_REG_PRESET	0x41
#define BH1745_REG_MT		0x42	/* measurement time, bit7 = VALID */
#define BH1745_REG_MODE1	0x44
#define BH1745_REG_RED_LSB	0x50	/* 0x50..0x57 = R/G/B/C, 16 bit LE */

#define BH1745_MT_VALID		0x80
#define BH1745_MT_RGBC_EN	0x10	/* MODE_CONTROL2 bit4: active RGBC measurement */
#define BH1745_DATA_LEN		8

#define BH1745_DEV_NAME		"bh1745"
#define BH1745_I2C_BUS		1
#define BH1745_I2C_ADDR		0x38

/* init values (bh1745_init_client) */
#define BH1745_INIT_INTERRUPT	0x40
#define BH1745_INIT_PRESET	0x00
#define BH1745_INIT_MT		0x02
#define BH1745_INIT_MODE1	0x02

/* lux coefficients and tables (rodata @0xffffffc0012cf2c0) */
#define BH1745_CLEAR_THRESHOLD	198
#define BH1745_COEF_R_IR	176
#define BH1745_COEF_G_IR	641
#define BH1745_COEF_R		115
#define BH1745_COEF_G		559
#define BH1745_SCALE		2560
#define BH1745_LUX_DIV		125

int bh1745_init_client(struct i2c_client *client);
int bh1745_get_als_data(struct i2c_client *client, int *value);

#endif /* __BH1745_H__ */
