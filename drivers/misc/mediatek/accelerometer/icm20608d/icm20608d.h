/*
 * InvenSense ICM20608D 6-axis device - register map
 *
 * Used by the Meizu PRO 7 Standard (M1792L / MT6757CD) accelerometer and
 * gyroscope drivers. The device sits on i2c bus 2 at address 0x68 (
 * stock-boot-dtb.dts, i2c@11015000/icm20608d@68, compatible "inven,icm20608d").
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation.
 */

#ifndef __ICM20608D_H__
#define __ICM20608D_H__

/* Register map (FACT for 0x75/0x6A/0x6B/0x1A/0x1B/0x1C: stock inv_mpu_initialize) */
#define ICM20608D_REG_SMPLRT_DIV	0x19
#define ICM20608D_REG_CONFIG		0x1A
#define ICM20608D_REG_GYRO_CONFIG	0x1B
#define ICM20608D_REG_ACCEL_CONFIG	0x1C
#define ICM20608D_REG_ACCEL_CONFIG2	0x1D
#define ICM20608D_REG_ACCEL_XOUT_H	0x3B
#define ICM20608D_REG_ACCEL_XOUT_L	0x3C
#define ICM20608D_REG_ACCEL_YOUT_H	0x3D
#define ICM20608D_REG_ACCEL_ZOUT_H	0x3F
#define ICM20608D_REG_TEMP_OUT_H	0x41
#define ICM20608D_REG_GYRO_XOUT_H	0x43
#define ICM20608D_REG_GYRO_XOUT_L	0x44
#define ICM20608D_REG_GYRO_YOUT_H	0x45
#define ICM20608D_REG_GYRO_ZOUT_H	0x47
#define ICM20608D_REG_USER_CTRL		0x6A
#define ICM20608D_REG_PWR_MGMT_1	0x6B
#define ICM20608D_REG_PWR_MGMT_2	0x6C
#define ICM20608D_REG_WHO_AM_I		0x75

#define ICM20608D_WHO_AM_I_VAL		0xAE
#define ICM20608D_DEV_NAME		"icm20608d"
#define ICM20608D_GYRO_DEV_NAME		"icm20608d_gyro"
#define ICM20608D_COMPATIBLE		"inven,icm20608d"

/* CONFIG: FIFO/filter setting used by the stock driver (DLPF cfg 3) */
#define ICM20608D_CFG_DLPF		0x03
/* GYRO_CONFIG: FS_SEL = 3 -> +-2000 dps, 16.4 LSB/dps */
#define ICM20608D_GYRO_FS_2000		0x18
/* ACCEL_CONFIG: AFS_SEL = 0 -> +-2 g, 16384 LSB/g */
#define ICM20608D_ACCEL_FS_2G		0x00
/* ACCEL_CONFIG2: DLPF cfg 3 */
#define ICM20608D_ACCEL_DLPF		0x03
/* PWR_MGMT_1: CLKSEL = PLL, no sleep, no cycle */
#define ICM20608D_PWR_CLK_PLL		0x01
#define ICM20608D_PWR_RESET		0x80

#define ICM20608D_ACCEL_LSB_PER_G	16384
#define ICM20608D_GYRO_LSB_PER_DPS	16

#endif /* __ICM20608D_H__ */
