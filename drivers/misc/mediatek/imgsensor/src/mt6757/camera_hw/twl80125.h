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

#ifndef _TWL80125_H_
#define _TWL80125_H_

#include <linux/types.h>

/*
 * TWL80125 camera LDO, Meizu PRO 7 Standard (pro7s / M1792L / MT6757CD).
 *
 * I2C bus 3, 7-bit address 0x50. The block is enabled by GPIO87
 * (pinctrl state "twl80125_en_1" high / "twl80125_en_0" low, owned by
 * kd_camera_hw.c) and is controlled purely through SMBus byte-data
 * transfers. Register map and sequences are disassembly-verified against
 * the stock boot image, see the stock kernel
 */

#define TWL80125_DRVNAME	"TWL80125"
#define TWL80125_I2C_BUSNUM	3
#define TWL80125_I2C_ADDR	0x50

/*
 * Per-rail bits in the LDO enable register 0x0b. 0x20/0x04 are proven to be
 * the main / main2 AFVDD rails (the stock AF helpers touch only those two);
 * the rest of the attribution is inference (§9.1 "Bits per sensor").
 */
#define TWL80125_BIT_MAIN_AF		0x20	/* rear colour AFVDD */
#define TWL80125_BIT_MAIN_AVDD		0x40	/* rear colour AVDD */
#define TWL80125_BIT_MAIN_SENSOR	0x02	/* rear colour DVDD */
#define TWL80125_BIT_DOVDD		0x10	/* shared DOVDD: front + rear mono */
#define TWL80125_BIT_MAIN2_AF		0x04	/* rear mono AFVDD */
#define TWL80125_BIT_MAIN2_AVDD		0x08	/* rear mono AVDD */
#define TWL80125_BIT_MAIN2_SENSOR	0x01	/* rear mono DVDD */

/*
 * mode == pinSetIdx: 0 rear colour IMX386, 1 front S5K3P8SP,
 * 2 rear mono IMX386. Always rewrites 0x0a first.
 */
int TWL80125_set_voltage(int mode);
int TWL80125_Enable_LDO(u8 bits);
int TWL80125_Disable_LDO(u8 bits);

/* AFVDD helpers, signature matches the lens drivers' extern declarations. */
int camera_main_af_power(int on);
int camera_main2_af_power(int on);

/*
 * GPIO87 ("twl80125_en") control implemented in kd_camera_hw.c, which owns
 * the camera pinctrl handle.
 *
 * kd_twl80125_en_pin(): reference counted master enable. The rail block is
 * only driven low when the last user (colour / front / mono) drops it, so
 * two camera sessions do not cut each other off.
 * kd_twl80125_en_pin_assert(): idempotent "keep the block enabled", used by
 * the AFVDD helpers so a lens open/close never disturbs the imaging rails.
 */
int kd_twl80125_en_pin(int on);
void kd_twl80125_en_pin_assert(void);

/* DIAGNOSTIC (k38): dump regs 0x00..0x0b for the camera SUB probe. */
int TWL80125_dump(char *buf, size_t len);

#endif /* _TWL80125_H_ */
