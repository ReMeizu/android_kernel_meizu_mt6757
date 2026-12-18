/*
 * Memsic MMC3530X magnetometer - register map
 *
 * Meizu PRO 7 Standard (M1792L / MT6757CD), i2c bus 1, address 0x30.
 * All addresses/values below are taken from the stock Flyme kernel
 * (mz_mag_probe / mmc3530_get_mag_data / mmc3530_self_test).
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation.
 */

#ifndef __MMC3530X_H__
#define __MMC3530X_H__

/* mmc3530_get_mag_data() reads 6 bytes at 0x00, status at 0x06 */
#define MMC3530X_REG_DATA	0x00
#define MMC3530X_REG_STATUS	0x06
#define MMC3530X_REG_CTRL	0x07
#define MMC3530X_REG_CTRL2	0x08
/* mmc3530_i2c_read(0x1b, 4) in mz_mag_probe(): sensitivity trim */
#define MMC3530X_REG_TRIM	0x1b
/* mz_mag_probe() reads 0x20 and requires 0x09 */
#define MMC3530X_REG_ID		0x20
#define MMC3530X_ID_VAL		0x09

#define MMC3530X_DEV_NAME	"mmc3530x"
#define MMC3530X_COMPATIBLE	"mediatek,mmc3530"
#define MMC3530X_I2C_ADDR	0x30

#endif /* __MMC3530X_H__ */
