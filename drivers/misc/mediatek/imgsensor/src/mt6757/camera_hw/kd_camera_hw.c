/*
 * Copyright (C) 2015 MediaTek Inc.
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

#include <linux/videodev2.h>
#include <linux/i2c.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/cdev.h>
#include <linux/uaccess.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/fs.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <asm/atomic.h>

#include "kd_camera_typedef.h"
#include "kd_imgsensor.h"
#include "kd_imgsensor_define.h"
#include "kd_camera_feature.h"
#include "kd_camera_hw.h"
#include "twl80125.h"
#include "mach/gpio_const.h"
#include "mt-plat/mtk_gpio.h"
/******************************************************************************
 * Debug configuration
 ******************************************************************************/
#define PFX "[kd_camera_hw]"

#define DEBUG_CAMERA_HW_K
#ifdef DEBUG_CAMERA_HW_K
#define PK_DBG(fmt, arg...)			pr_debug(PFX fmt, ##arg)
#define PK_ERR(fmt, arg...)         pr_err(fmt, ##arg)
#define PK_INFO(fmt, arg...)		pr_debug(PFX fmt, ##arg)
#else
#define PK_DBG(fmt, arg...)
#define PK_ERR(fmt, arg...)			pr_err(fmt, ##arg)
#define PK_INFO(fmt, arg...)		pr_debug(PFX fmt, ##arg)
#endif


#define IDX_PS_MODE 1
#define IDX_PS_ON   2
#define IDX_PS_OFF  3


#define IDX_PS_CMRST 0
#define IDX_PS_CMPDN 4

/*
 * The front (CAM1) reset is GPIO118 - stock DTB "cam1@0"/"cam1@1" carry
 * pins = <0x7600> (pin 0x76 = 118, function 0 = GPIO) and stock
 * kdCISModulePowerOn drives it low before the rails and high before
 * ISP_MCLK2_EN. Only used for the power-sequence readback below.
 */
#define CAM1_RST_GPIO_NUM 118



u32 pinSetIdx;		/* default main sensor */
u32 pinSet[3][8] = {
	/* for main sensor */
	{CAMERA_CMRST_PIN,
		CAMERA_CMRST_PIN_M_GPIO,	/* mode */
		GPIO_OUT_ONE,		/* ON state */
		GPIO_OUT_ZERO,		/* OFF state */
		CAMERA_CMPDN_PIN,
		CAMERA_CMPDN_PIN_M_GPIO,
		GPIO_OUT_ONE,
		GPIO_OUT_ZERO,
	},
	/* for sub sensor */
	{CAMERA_CMRST1_PIN,
		CAMERA_CMRST1_PIN_M_GPIO,
		GPIO_OUT_ONE,
		GPIO_OUT_ZERO,
		CAMERA_CMPDN1_PIN,
		CAMERA_CMPDN1_PIN_M_GPIO,
		GPIO_OUT_ONE,
		GPIO_OUT_ZERO,
	},
	/* for Main2 sensor */
	{CAMERA_CMRST2_PIN,
		CAMERA_CMRST2_PIN_M_GPIO,
		GPIO_OUT_ONE,
		GPIO_OUT_ZERO,
		CAMERA_CMPDN2_PIN,
		CAMERA_CMPDN2_PIN_M_GPIO,
		GPIO_OUT_ONE,
		GPIO_OUT_ZERO,
	},
};

#ifndef CONFIG_MTK_LEGACY
#define CUST_AVDD		(AVDD - AVDD)
#define CUST_DVDD		(DVDD - AVDD)
#define CUST_DOVDD		(DOVDD - AVDD)
#define CUST_AFVDD		(AFVDD - AVDD)
#define CUST_SUB_AVDD		(SUB_AVDD - AVDD)
#define CUST_SUB_DVDD		(SUB_DVDD - AVDD)
#define CUST_SUB_DOVDD		(SUB_DOVDD - AVDD)
#define CUST_MAIN2_AVDD		(MAIN2_AVDD - AVDD)
#define CUST_MAIN2_DVDD		(MAIN2_DVDD - AVDD)
#define CUST_MAIN2_DOVDD	(MAIN2_DOVDD - AVDD)

#endif


PowerCust PowerCustList = {
	{
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_High},	/* for AVDD; */
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_High},	/* for DVDD; */
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_Low},	/* for DOVDD; */
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_Low},	/* for AFVDD; */
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_High},	/* for SUB_AVDD; */
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_Low},	/* for SUB_DVDD; */
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_High},	/* for SUB_DOVDD; */
		{GPIO_SUPPORTED, GPIO_MODE_GPIO, Vol_High},	/* for MAIN2_AVDD; */
		{GPIO_SUPPORTED, GPIO_MODE_GPIO, Vol_High},	/* for MAIN2_DVDD; */
		{GPIO_UNSUPPORTED, GPIO_MODE_GPIO, Vol_High},	/* for MAIN2_DOVDD; */
		/* {GPIO_SUPPORTED, GPIO_MODE_GPIO, Vol_Low}, */
	}
};



PowerUp PowerOnList = {
	{
#if defined(IMX386_MIPI_RAW)
		/*
		 * Rear colour IMX386 (cam0): NOT used - pinSetIdx 0 is powered by
		 * the stock-exact kdPowerSeqMain(). Kept only so the legacy table
		 * still describes a sane order for out-of-tree ports.
		 */
		{SENSOR_DRVNAME_IMX386_MIPI_RAW,
			{
				{RST, Vol_Low, 0},
				{SensorMCLK, Vol_High, 0},
				{DOVDD, Vol_1800, 1},
				{RST, Vol_High, 2}
			},
		},
#endif
#if defined(IMX386_MIPI_MONO)
		/*
		 * Rear monochrome IMX386 (cam2): NOT used - pinSetIdx 2 is powered
		 * by the stock-exact kdPowerSeqMain2() (TWL80125 rails only, no
		 * PMIC rail, reset GPIO111, MCLK2).
		 */
		{SENSOR_DRVNAME_IMX386_MIPI_MONO,
			{
				{SensorMCLK, Vol_High, 0},
				{RST, Vol_Low, 1},
				{RST, Vol_High, 2},
			},
		},
#endif
#if defined(IMX338_MIPI_RAW)
		{SENSOR_DRVNAME_IMX338_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{AVDD, Vol_2800, 0},
				{DOVDD, Vol_1800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 0},
				{PDN, Vol_Low, 0},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 0},
				{RST, Vol_High, 1}
			},
		},
#endif
#if defined(S5K3P8SP_MIPI_RAW)
		/*
		 * Front S5K3P8SP (cam1): NOT used - pinSetIdx 1 is powered by the
		 * stock-exact kdPowerSeqSub() (SUB_AVDD 2.8 V, TWL80125 DOVDD bit,
		 * SUB_DVDD 1.2 V, cam1_rst GPIO118, MCLK2).
		 */
		{SENSOR_DRVNAME_S5K3P8SP_MIPI_RAW,
			{
				{RST, Vol_Low, 1},
				{AVDD, Vol_2800, 5},
				{DVDD, Vol_1200, 2},
				{RST, Vol_High, 5},
				{SensorMCLK, Vol_High, 5},
			},
		},
#endif
#if defined(S5K3M2_MIPI_RAW)
		{SENSOR_DRVNAME_S5K3M2_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 4},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 1},
				{RST, Vol_High, 0},
			},
		},
#endif
#if defined(S5K3M3_MIPI_RAW)
		{SENSOR_DRVNAME_S5K3M3_MIPI_RAW,
			{
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1050, 0},
				{DOVDD, Vol_1800, 0},
				{RST, Vol_Low, 12},
				{SensorMCLK, Vol_High, 10},
				{RST, Vol_High, 8}
			},
		},
#endif
#if defined(S5K3P3SX_MIPI_RAW)
		{SENSOR_DRVNAME_S5K3P3SX_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 4},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 1},
				{RST, Vol_High, 0},
			},
		},
#endif
#if defined(S5K3P8SN_MIPI_RAW)
		{SENSOR_DRVNAME_S5K3P8SN_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1050, 0},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 4},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 1},
				{RST, Vol_High, 0},
			},
		},
#endif
#if defined(S5K5E2YA_MIPI_RAW)
		{SENSOR_DRVNAME_S5K5E2YA_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 4},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 1},
				{RST, Vol_High, 0},
			},
		},
#endif
#if defined(OV16880_MIPI_RAW)
		{SENSOR_DRVNAME_OV16880_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{DOVDD, Vol_1800, 1},
				{AVDD, Vol_2800, 1},
				{DVDD, Vol_1200, 5},
				{AFVDD, Vol_2800, 1},
				{PDN, Vol_High, 1},
				{RST, Vol_High, 2}
			},
		},
#endif
#if defined(S5K2P8_MIPI_RAW)
		{SENSOR_DRVNAME_S5K2P8_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 4},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 1},
				{RST, Vol_High, 0},
			},
		},
#endif
#if defined(IMX258_MIPI_RAW)
		{SENSOR_DRVNAME_IMX258_MIPI_RAW,
			{
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 0},
				{DOVDD, Vol_1800, 10},
				{RST, Vol_Low, 12},
				{SensorMCLK, Vol_High, 6},
				{RST, Vol_High, 12}
			},
		},
#endif
#if defined(IMX258_MIPI_MONO)
		{SENSOR_DRVNAME_IMX258_MIPI_MONO,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 1},
				{PDN, Vol_High, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(OV8858_MIPI_RAW)
		{SENSOR_DRVNAME_OV8858_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{DOVDD, Vol_1800, 1},
				{AVDD, Vol_2800, 1},
				{DVDD, Vol_1200, 5},
				{AFVDD, Vol_2800, 1},
				{PDN, Vol_High, 1},
				{RST, Vol_High, 2}
			},
		},
#endif
#if defined(S5K2X8_MIPI_RAW)
		{SENSOR_DRVNAME_S5K2X8_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 1},
				{PDN, Vol_High, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(IMX214_MIPI_RAW)
		{SENSOR_DRVNAME_IMX214_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{AVDD, Vol_2800, 10},
				{DOVDD, Vol_1800, 10},
				{DVDD, Vol_1000, 10},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 0},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(IMX214_MIPI_MONO)
		{SENSOR_DRVNAME_IMX214_MIPI_MONO,
			{
				{SensorMCLK, Vol_High, 0},
				{AVDD, Vol_2800, 10},
				{DOVDD, Vol_1800, 10},
				{DVDD, Vol_1000, 10},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 0},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(IMX230_MIPI_RAW)
		{SENSOR_DRVNAME_IMX230_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{AVDD, Vol_2800, 10},
				{DOVDD, Vol_1800, 10},
				{DVDD, Vol_1200, 10},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 0},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(S5K3L8_MIPI_RAW)
		{SENSOR_DRVNAME_S5K3L8_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 1},
				{PDN, Vol_High, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(IMX362_MIPI_RAW)
		{SENSOR_DRVNAME_IMX362_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 1},
				{PDN, Vol_High, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(S5K2L7_MIPI_RAW)
		{SENSOR_DRVNAME_S5K2L7_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{DOVDD, Vol_1800, 0},
				{AVDD, Vol_2800, 0},
				{DVDD, Vol_1200, 0},
				{AFVDD, Vol_2800, 3},
				{PDN, Vol_High, 0},
				{RST, Vol_High, 5}
			},
		},
#endif
#if defined(IMX318_MIPI_RAW)
		{SENSOR_DRVNAME_IMX318_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{AVDD, Vol_2800, 10},
				{DOVDD, Vol_1800, 10},
				{DVDD, Vol_1200, 10},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 0},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(OV8865_MIPI_RAW)
		{SENSOR_DRVNAME_OV8865_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 5},
				{RST, Vol_Low, 5},
				{DOVDD, Vol_1800, 5},
				{AVDD, Vol_2800, 5},
				{DVDD, Vol_1200, 5},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_High, 5},
				{RST, Vol_High, 5}
			},
		},
#endif
#if defined(IMX219_MIPI_RAW)
		{SENSOR_DRVNAME_IMX219_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{AVDD, Vol_2800, 10},
				{DOVDD, Vol_1800, 10},
				{DVDD, Vol_1000, 10},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_Low, 0},
				{PDN, Vol_High, 0},
				{RST, Vol_Low, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
#if defined(OV5670_MIPI_RAW)
		{SENSOR_DRVNAME_OV5670_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 5},
				{RST, Vol_Low, 5},
				{DOVDD, Vol_1800, 5},
				{AVDD, Vol_2800, 5},
				{DVDD, Vol_1200, 5},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_High, 5},
				{RST, Vol_High, 5}
			},
		},
#endif
#if defined(OV5670_MIPI_RAW_2)
		{SENSOR_DRVNAME_OV5670_MIPI_RAW_2,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 5},
				{RST, Vol_Low, 5},
				{DOVDD, Vol_1800, 5},
				{AVDD, Vol_2800, 5},
				{DVDD, Vol_1200, 5},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_High, 5},
				{RST, Vol_High, 5}
			},
		},
#endif
#if defined(IMX300_MIPI_RAW)
		{SENSOR_DRVNAME_IMX300_MIPI_RAW,
			{
				{SensorMCLK, Vol_High, 0},
				{PDN, Vol_Low, 0},
				{RST, Vol_Low, 0},
				{AVDD, Vol_2800, 10},
				{DOVDD, Vol_1800, 10},
				{DVDD, Vol_1200, 10},
				{AFVDD, Vol_2800, 5},
				{PDN, Vol_High, 0},
				{RST, Vol_High, 0}
			},
		},
#endif
		/* add new sensor before this line */
		{NULL,},
	}
};


#define VOL_2800 2800000
#define VOL_1800 1800000
#define VOL_1500 1500000
#define VOL_1200 1200000
#define VOL_1220 1220000
#define VOL_1000 1000000

/* GPIO Pin control*/
struct platform_device *cam_plt_dev;
struct pinctrl *camctrl;
struct pinctrl_state *cam0_pnd_h;	/* main cam */
struct pinctrl_state *cam0_pnd_l;
struct pinctrl_state *cam0_rst_h;
struct pinctrl_state *cam0_rst_l;
struct pinctrl_state *cam1_pnd_h;	/* sub cam */
struct pinctrl_state *cam1_pnd_l;
struct pinctrl_state *cam1_rst_h;
struct pinctrl_state *cam1_rst_l;
struct pinctrl_state *cam2_pnd_h;	/* main2 cam */
struct pinctrl_state *cam2_pnd_l;
struct pinctrl_state *cam2_rst_h;
struct pinctrl_state *cam2_rst_l;
struct pinctrl_state *cam_ldo_vcama_h;	/* for AVDD */
struct pinctrl_state *cam_ldo_vcama_l;
struct pinctrl_state *cam_ldo_vcamd_h;	/* for DVDD */
struct pinctrl_state *cam_ldo_vcamd_l;
struct pinctrl_state *cam_ldo_vcamio_h;	/* for DOVDD */
struct pinctrl_state *cam_ldo_vcamio_l;
struct pinctrl_state *cam_ldo_vcamaf_h;	/* for AFVDD */
struct pinctrl_state *cam_ldo_vcamaf_l;
struct pinctrl_state *cam_ldo_sub_vcamd_h;	/* for SUB_DVDD */
struct pinctrl_state *cam_ldo_sub_vcamd_l;
struct pinctrl_state *cam_ldo_main2_vcamd_h;	/* for MAIN2_DVDD */
struct pinctrl_state *cam_ldo_main2_vcamd_l;
struct pinctrl_state *cam_mipi_switch_sel_h;	/* for mipi switch select */
struct pinctrl_state *cam_mipi_switch_sel_l;
struct pinctrl_state *twl80125_en_h;		/* for pro7s camera LDO */
struct pinctrl_state *twl80125_en_l;

int has_mipi_switch;

/*
 * GPIO87 ("twl80125_en") is the master enable of the TWL80125 LDO block: it is
 * dead until the pin is high and drops every camera rail when it goes low, so
 * it is reference counted per powered sensor (0 rear colour, 1 front, 2 rear
 * mono) instead of being driven low on every power-off like the stock kernel
 * does (stock tail @ 0xffffffc0006278ac selects twl80125_en_0 unconditionally,
 * which is safe there only because stock never runs two sockets at once).
 */
static DEFINE_MUTEX(twl80125_en_lock);
static int twl80125_en_users;

int kd_twl80125_en_pin(int on)
{
	int ret = 0;

	if (camctrl == NULL || IS_ERR(camctrl))
		return -ENODEV;

	mutex_lock(&twl80125_en_lock);
	if (on) {
		twl80125_en_users++;
		if (twl80125_en_h)
			ret = pinctrl_select_state(camctrl, twl80125_en_h);
	} else {
		if (twl80125_en_users > 0)
			twl80125_en_users--;
		if (twl80125_en_users == 0 && twl80125_en_l)
			ret = pinctrl_select_state(camctrl, twl80125_en_l);
	}
	mutex_unlock(&twl80125_en_lock);

	if (ret)
		PK_ERR("%s : pinctrl err, twl80125_en_%d (%d)\n", __func__,
		       on ? 1 : 0, ret);

	return ret;
}
EXPORT_SYMBOL(kd_twl80125_en_pin);

/* Idempotent "keep the block enabled", for the AFVDD helpers in twl80125.c. */
void kd_twl80125_en_pin_assert(void)
{
	if (camctrl == NULL || IS_ERR(camctrl))
		return;

	if (twl80125_en_h)
		pinctrl_select_state(camctrl, twl80125_en_h);
}
EXPORT_SYMBOL(kd_twl80125_en_pin_assert);

/*
 * Per-slot rail sequences, transcribed instruction by instruction from the
 * stock kdCISModulePowerOn (stock-boot-Image 0xffffffc00062783c, 0x388 B). The
 * three sensors this board actually drives do not follow the generic
 * PowerOnList at all - the stock kernel hard-codes one branch per pinSetIdx -
 * so the order, the TWL80125 bits and the settle times below are stock facts,
 * not guesses:
 *
 *   MAIN  (pinSetIdx 0) @ 0xffffffc000627ac4
 *     select(cam0_rst0) -> ISP_MCLK1_EN(1) -> Enable_LDO(0x20) -> 3 ms ->
 *     Enable_LDO(0x40) -> 3 ms -> _hwPowerOn(DOVDD, 1.800 V) -> 3 ms ->
 *     Enable_LDO(0x02) -> 3 ms -> select(cam0_rst1)
 *   MAIN2 (pinSetIdx 2) @ 0xffffffc000627b4c
 *     select(cam2_rst0) -> ISP_MCLK2_EN(1) -> Enable_LDO(0x04) -> 3 ms ->
 *     Enable_LDO(0x08) -> 3 ms -> Enable_LDO(0x10) -> 3 ms ->
 *     Enable_LDO(0x01) -> 3 ms -> select(cam2_rst1)
 *   SUB   (pinSetIdx 1) @ 0xffffffc0006279ac / kdPowerSeqSub() below
 *
 * The 3 ms settle is __const_udelay(0x00c49c08) = 12 884 488 loops / 0x10c7 =
 * 3000 us. Stock power-off never clears a TWL80125 enable bit: it only drops
 * reset, the MCLK gate, the PMIC rail and finally GPIO87 (common tail @
 * 0xffffffc0006278ac), which cuts the whole LDO block.
 */
static void kdPowerSeqMain(BOOL on)
{
	if (on) {
		mtkcam_gpio_set(0, RST, 0);
		ISP_MCLK1_EN(TRUE);
		TWL80125_Enable_LDO(TWL80125_BIT_MAIN_AF);
		mdelay(3);
		TWL80125_Enable_LDO(TWL80125_BIT_MAIN_AVDD);
		mdelay(3);
		if (!_hwPowerOn(DOVDD, VOL1800))
			PK_ERR("MAIN DOVDD 1.8V failed\n");
		mdelay(3);
		TWL80125_Enable_LDO(TWL80125_BIT_MAIN_SENSOR);
		mdelay(3);
		mtkcam_gpio_set(0, RST, 1);
	} else {
		mtkcam_gpio_set(0, RST, 0);
		ISP_MCLK1_EN(FALSE);
		_hwPowerDown(DOVDD);
	}
}

static void kdPowerSeqMain2(BOOL on)
{
	if (on) {
		/* Rear mono IMX386: cam2_rst is GPIO111 (stock DTB cam2@0/1 = 0x6f00) */
		mtkcam_gpio_set(2, RST, 0);
		ISP_MCLK2_EN(TRUE);
		TWL80125_Enable_LDO(TWL80125_BIT_MAIN2_AF);
		mdelay(3);
		TWL80125_Enable_LDO(TWL80125_BIT_MAIN2_AVDD);
		mdelay(3);
		TWL80125_Enable_LDO(TWL80125_BIT_DOVDD);
		mdelay(3);
		TWL80125_Enable_LDO(TWL80125_BIT_MAIN2_SENSOR);
		mdelay(3);
		mtkcam_gpio_set(2, RST, 1);
	} else {
		mtkcam_gpio_set(2, RST, 0);
		ISP_MCLK2_EN(FALSE);
	}
}

/*
 * Front S5K3P8SP, stock order @ 0xffffffc0006279ac:
 *   select(cam1_rst0) -> _hwPowerOn(SUB_AVDD, 2.800 V) -> 2 ms ->
 *   Enable_LDO(0x10) -> 2 ms -> _hwPowerOn(SUB_DVDD, 1.200 V) -> 3 ms ->
 *   select(cam1_rst1) -> ISP_MCLK2_EN(1)
 * Delays are __const_udelay(0x008312b0)=2000 us and (0x00c49c08)=3000 us.
 * cam1_rst is GPIO118 (stock DTB cam1@0/1 = 0x7600); SUB_AVDD is vcama1 and
 * SUB_DVDD is vcamd1 (stock-boot-Image Get_Cam_Regulator 0xffffffc000625d88
 * hardcoded "vcama1"/"vcamd1", bound via pro7s.dts &kd_camera_hw1).
 */
static int kdPowerSeqSub(BOOL on)
{
	if (on) {
		mtkcam_gpio_set(1, RST, 0);
		if (!_hwPowerOn(SUB_AVDD, VOL2800)) {
			PK_ERR("SUB_AVDD 2.8V failed\n");
			return -EIO;
		}
		mdelay(2);
		if (TWL80125_Enable_LDO(TWL80125_BIT_DOVDD))
			PK_ERR("TWL80125 DOVDD enable failed\n");
		mdelay(2);
		if (!_hwPowerOn(SUB_DVDD, VOL1200)) {
			PK_ERR("SUB_DVDD 1.2V failed\n");
			_hwPowerDown(SUB_AVDD);
			return -EIO;
		}
		mdelay(3);
		mtkcam_gpio_set(1, RST, 1);
		ISP_MCLK2_EN(TRUE);
		/*
		 * MCLK2 must be stable before the sensor's I2C comes up. Stock
		 * flyme-dmesg.txt:2040-2041 gives ~5.6 ms settle before first I2C.
		 */
		mdelay(5);
		/*
		 * DIAGNOSTIC: pad readback proving the reset line is really
		 * released.  The pin number is ORed with 0x80000000, the magic
		 * bit mt_gpio_pin_decrypt() uses to mark non-hardcoded users -
		 * without it every mt_get_gpio_*() call dumps a full stack
		 * trace into dmesg.  Expected: mode=0 (GPIO), dir=1 (output),
		 * out=1 (released); 'in' is the electrically sensed level.
		 */
		pr_info("[kd_camera_hw] SUB cam1_rst GPIO%d mode=%d dir=%d out=%d in=%d\n",
			CAM1_RST_GPIO_NUM,
			mt_get_gpio_mode(CAM1_RST_GPIO_NUM | 0x80000000),
			mt_get_gpio_dir(CAM1_RST_GPIO_NUM | 0x80000000),
			mt_get_gpio_out(CAM1_RST_GPIO_NUM | 0x80000000),
			mt_get_gpio_in(CAM1_RST_GPIO_NUM | 0x80000000));
	} else {
		mtkcam_gpio_set(1, RST, 0);
		ISP_MCLK2_EN(FALSE);
		_hwPowerDown(SUB_DVDD);
		_hwPowerDown(SUB_AVDD);
	}
	return 0;
}

int mtkcam_gpio_init(struct platform_device *pdev)
{
	struct pinctrl *camctrl_default = NULL;
	/*
	 * The pro7s DTB defines only 11 camera pinctrl states (default,
	 * cam{0,1,2}_rst{0,1}, cam_mipi_switch_sel_{0,1}, twl80125_en_{0,1}).
	 * Every other state this file knows about comes from the ALPS/J7-Max
	 * lineage and is absent here, so a missing state degrades to NULL and
	 * is skipped by mtkcam_gpio_set(); it is never an init failure.
	 */
	has_mipi_switch = 0;

	camctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(camctrl)) {
		dev_err(&pdev->dev, "Cannot find camera pinctrl!");
		return PTR_ERR(camctrl);
	}

#if 0 // J7 max doesn't have this PND for main cam
	/*Cam0 Power/Rst Ping initialization */
	cam0_pnd_h = pinctrl_lookup_state(camctrl, "cam0_pnd1");
	if (IS_ERR(cam0_pnd_h)) {
		ret = PTR_ERR(cam0_pnd_h);
		PK_ERR("%s : pinctrl err, cam0_pnd_h\n", __func__);
	}

	cam0_pnd_l = pinctrl_lookup_state(camctrl, "cam0_pnd0");
	if (IS_ERR(cam0_pnd_l)) {
		ret = PTR_ERR(cam0_pnd_l);
		PK_ERR("%s : pinctrl err, cam0_pnd_l\n", __func__);
	}
#endif

	cam0_rst_h = pinctrl_lookup_state(camctrl, "cam0_rst1");
	if (IS_ERR(cam0_rst_h)) {
		PK_ERR("%s : pinctrl err, cam0_rst_h\n", __func__);
		cam0_rst_h = NULL;
	}

	cam0_rst_l = pinctrl_lookup_state(camctrl, "cam0_rst0");
	if (IS_ERR(cam0_rst_l)) {
		PK_ERR("%s : pinctrl err, cam0_rst_l\n", __func__);
		cam0_rst_l = NULL;
	}

#if 0 // J7 max doesn't have this PND for sub cam
	/*Cam1 Power/Rst Ping initialization */
	cam1_pnd_h = pinctrl_lookup_state(camctrl, "cam1_pnd1");
	if (IS_ERR(cam1_pnd_h)) {
		ret = PTR_ERR(cam1_pnd_h);
		PK_ERR("%s : pinctrl err, cam1_pnd_h\n", __func__);
	}

	cam1_pnd_l = pinctrl_lookup_state(camctrl, "cam1_pnd0");
	if (IS_ERR(cam1_pnd_l)) {
		ret = PTR_ERR(cam1_pnd_l);
		PK_ERR("%s : pinctrl err, cam1_pnd_l\n", __func__);
	}
#endif

	cam1_rst_h = pinctrl_lookup_state(camctrl, "cam1_rst1");
	if (IS_ERR(cam1_rst_h)) {
		PK_ERR("%s : pinctrl err, cam1_rst_h\n", __func__);
		cam1_rst_h = NULL;
	}


	cam1_rst_l = pinctrl_lookup_state(camctrl, "cam1_rst0");
	if (IS_ERR(cam1_rst_l)) {
		PK_ERR("%s : pinctrl err, cam1_rst_l\n", __func__);
		cam1_rst_l = NULL;
	}

#if 0 // pro7s DTB has no pnd state for the mono camera either
	/*Cam2 Power/Ping initialization */
	cam2_pnd_h = pinctrl_lookup_state(camctrl, "cam2_pnd1");
	if (IS_ERR(cam2_pnd_h)) {
		ret = PTR_ERR(cam2_pnd_h);
		PK_ERR("%s : pinctrl err, cam2_pnd_h\n", __func__);
	}

	cam2_pnd_l = pinctrl_lookup_state(camctrl, "cam2_pnd0");
	if (IS_ERR(cam2_pnd_l)) {
		ret = PTR_ERR(cam2_pnd_l);
		PK_ERR("%s : pinctrl err, cam2_pnd_l\n", __func__);
	}
#endif

	/* Cam2 reset is GPIO111 and does exist: cam2_rst0 / cam2_rst1. */
	cam2_rst_h = pinctrl_lookup_state(camctrl, "cam2_rst1");
	if (IS_ERR(cam2_rst_h)) {
		PK_ERR("%s : pinctrl err, cam2_rst_h\n", __func__);
		cam2_rst_h = NULL;
	}


	cam2_rst_l = pinctrl_lookup_state(camctrl, "cam2_rst0");
	if (IS_ERR(cam2_rst_l)) {
		PK_ERR("%s : pinctrl err, cam2_rst_l\n", __func__);
		cam2_rst_l = NULL;
	}

#if 0 // J7 max doesn't have this power pins
	/*externel LDO enable */
	/*GPIO 253 */
	cam_ldo_vcama_h = pinctrl_lookup_state(camctrl, "cam_ldo_vcama_1");
	if (IS_ERR(cam_ldo_vcama_h)) {
		ret = PTR_ERR(cam_ldo_vcama_h);
		PK_ERR("%s : pinctrl err, cam_ldo_vcama_h\n", __func__);
	}

	cam_ldo_vcama_l = pinctrl_lookup_state(camctrl, "cam_ldo_vcama_0");
	if (IS_ERR(cam_ldo_vcama_l)) {
		ret = PTR_ERR(cam_ldo_vcama_l);
		PK_ERR("%s : pinctrl err, cam_ldo_vcama_l\n", __func__);
	}

	cam_ldo_vcamd_h = pinctrl_lookup_state(camctrl, "cam_ldo_vcamd_1");
	if (IS_ERR(cam_ldo_vcamd_h)) {
		ret = PTR_ERR(cam_ldo_vcamd_h);
		PK_DBG("%s : pinctrl err, cam_ldo_vcamd_h\n", __func__);
	}

	cam_ldo_vcamd_l = pinctrl_lookup_state(camctrl, "cam_ldo_vcamd_0");
	if (IS_ERR(cam_ldo_vcamd_l)) {
		ret = PTR_ERR(cam_ldo_vcamd_l);
		PK_DBG("%s : pinctrl err, cam_ldo_vcamd_l\n", __func__);
	}

	cam_ldo_vcamio_h = pinctrl_lookup_state(camctrl, "cam_ldo_vcamio_1");
	if (IS_ERR(cam_ldo_vcamio_h)) {
		ret = PTR_ERR(cam_ldo_vcamio_h);
		PK_DBG("%s : pinctrl err, cam_ldo_vcamio_h\n", __func__);
	}

	cam_ldo_vcamio_l = pinctrl_lookup_state(camctrl, "cam_ldo_vcamio_0");
	if (IS_ERR(cam_ldo_vcamio_l)) {
		ret = PTR_ERR(cam_ldo_vcamio_l);
		PK_DBG("%s : pinctrl err, cam_ldo_vcamio_l\n", __func__);
	}

	cam_ldo_vcamaf_h = pinctrl_lookup_state(camctrl, "cam_ldo_vcamaf_1");
	if (IS_ERR(cam_ldo_vcamaf_h)) {
		ret = PTR_ERR(cam_ldo_vcamaf_h);
		PK_DBG("%s : pinctrl err, cam_ldo_vcamaf_h\n", __func__);
	}

	cam_ldo_vcamaf_l = pinctrl_lookup_state(camctrl, "cam_ldo_vcamaf_0");
	if (IS_ERR(cam_ldo_vcamaf_l)) {
		ret = PTR_ERR(cam_ldo_vcamaf_l);
		PK_DBG("%s : pinctrl err, cam_ldo_vcamaf_l\n", __func__);
	}

	cam_ldo_sub_vcamd_h = pinctrl_lookup_state(camctrl, "cam_ldo_sub_vcamd_1");
	if (IS_ERR(cam_ldo_sub_vcamd_h)) {
		ret = PTR_ERR(cam_ldo_sub_vcamd_h);
		PK_DBG("%s : pinctrl err, cam_ldo_sub_vcamd_h\n", __func__);
	}

	cam_ldo_sub_vcamd_l = pinctrl_lookup_state(camctrl, "cam_ldo_sub_vcamd_0");
	if (IS_ERR(cam_ldo_sub_vcamd_l)) {
		ret = PTR_ERR(cam_ldo_sub_vcamd_l);
		PK_DBG("%s : pinctrl err, cam_ldo_sub_vcamd_l\n", __func__);
	}

	cam_ldo_main2_vcamd_h = pinctrl_lookup_state(camctrl, "cam_ldo_main2_vcamd_1");
	if (IS_ERR(cam_ldo_main2_vcamd_h)) {
		ret = PTR_ERR(cam_ldo_main2_vcamd_h);
		PK_DBG("%s : pinctrl err, cam_ldo_main2_vcamd_h\n", __func__);
	}

	cam_ldo_main2_vcamd_l = pinctrl_lookup_state(camctrl, "cam_ldo_main2_vcamd_0");
	if (IS_ERR(cam_ldo_main2_vcamd_l)) {
		ret = PTR_ERR(cam_ldo_main2_vcamd_l);
		PK_DBG("%s : pinctrl err, cam_ldo_main2_vcamd_l\n", __func__);
	}
#endif

	/*
	 * GPIO85 ("cam_mipi_switch_sel"): the stock DTB drives it low for
	 * cam_mipi_switch_sel_0 and high for cam_mipi_switch_sel_1. Verified
	 * from the stock kernel: LOW selects the front S5K3P8SP, HIGH selects
	 * the rear monochrome IMX386. The colour IMX386 has its own CSI port
	 * and is not multiplexed. Polarity is load bearing - do not invert.
	 * There is no "cam_mipi_switch_en" state on this board (dead in the
	 * stock kernel as well), only the select pin.
	 */
	cam_mipi_switch_sel_h = pinctrl_lookup_state(camctrl, "cam_mipi_switch_sel_1");
	cam_mipi_switch_sel_l = pinctrl_lookup_state(camctrl, "cam_mipi_switch_sel_0");
	if (!IS_ERR(cam_mipi_switch_sel_h) && !IS_ERR(cam_mipi_switch_sel_l)) {
		has_mipi_switch = 1;
	} else {
		has_mipi_switch = 0;
		cam_mipi_switch_sel_h = NULL;
		cam_mipi_switch_sel_l = NULL;
	}

	twl80125_en_h = pinctrl_lookup_state(camctrl, "twl80125_en_1");
	if (IS_ERR(twl80125_en_h))
		twl80125_en_h = NULL;

	twl80125_en_l = pinctrl_lookup_state(camctrl, "twl80125_en_0");
	if (IS_ERR(twl80125_en_l))
		twl80125_en_l = NULL;

	camctrl_default = devm_pinctrl_get_select_default(&pdev->dev);
	if (IS_ERR(camctrl_default)) {
		if (PTR_ERR(camctrl_default) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		pr_debug("%s : device pinctrl for default error\n", __func__);
	}

	if (camctrl != camctrl_default) {
		pr_err("ERROR CAM default setting error: expect:%p, actual:%p", camctrl, camctrl_default);
	}

	/* Every remaining state is optional on this board. */
	return 0;
}

int mtkcam_gpio_set(int PinIdx, int PwrType, int Val)
{
	int ret = 0;
	int sel_ret = 0;
	/* static signed int mAVDD_usercounter = 0; */
#if 0 // to prevent build error
	static signed int mDVDD_usercounter;
#endif

	if (camctrl == NULL || IS_ERR(camctrl))
		return -1;

	switch (PwrType) {
	case RST:
		/*
		 * The reset pad select result used to be discarded: a pad that
		 * another owner already muxed (-EBUSY) left the sensor in reset
		 * with no trace in dmesg, which is exactly how the front socket
		 * can NAK its i2c id read while every rail is up. Report it.
		 */
		if (PinIdx == 0) {
			if (Val == 0 && cam0_rst_l)
				sel_ret = pinctrl_select_state(camctrl, cam0_rst_l);
			else if (Val == 1 && cam0_rst_h)
				sel_ret = pinctrl_select_state(camctrl, cam0_rst_h);
			else
				PK_ERR("%s : pinctrl err, PinIdx %d, Val %d, RST\n", __func__,
				       PinIdx, Val);
		} else if (PinIdx == 1) {
			if (Val == 0 && cam1_rst_l)
				sel_ret = pinctrl_select_state(camctrl, cam1_rst_l);
			else if (Val == 1 && cam1_rst_h)
				sel_ret = pinctrl_select_state(camctrl, cam1_rst_h);
			else
				PK_ERR("%s : pinctrl err, PinIdx %d, Val %d, RST\n", __func__,
				       PinIdx, Val);
		} else {
			/* rear mono IMX386, GPIO111 */
			if (Val == 0 && cam2_rst_l)
				sel_ret = pinctrl_select_state(camctrl, cam2_rst_l);
			else if (Val == 1 && cam2_rst_h)
				sel_ret = pinctrl_select_state(camctrl, cam2_rst_h);
			else
				PK_ERR("%s : pinctrl err, PinIdx %d, Val %d, RST\n", __func__,
				       PinIdx, Val);
		}
		if (sel_ret)
			PK_ERR("%s : select_state failed, PinIdx %d, Val %d, RST (%d)\n",
			       __func__, PinIdx, Val, sel_ret);
		break;
	case PDN:
#if 0 // J7 max doesn't have this PND
		if (PinIdx == 0) {
			if (Val == 0 && !IS_ERR(cam0_pnd_l))
				pinctrl_select_state(camctrl, cam0_pnd_l);
			else if (Val == 1 && !IS_ERR(cam0_pnd_h))
				pinctrl_select_state(camctrl, cam0_pnd_h);
			else
				PK_ERR("%s : pinctrl err, PinIdx %d, Val %d, PDN\n", __func__,
				       PinIdx, Val);
		} else if (PinIdx == 1) {
			if (Val == 0 && !IS_ERR(cam1_pnd_l))
				pinctrl_select_state(camctrl, cam1_pnd_l);
			else if (Val == 1 && !IS_ERR(cam1_pnd_h))
				pinctrl_select_state(camctrl, cam1_pnd_h);
			else
				PK_ERR("%s : pinctrl err, PinIdx %d, Val %d, PDN\n", __func__,
				       PinIdx, Val);
		} else {
			if (Val == 0 && !IS_ERR(cam2_pnd_l))
				pinctrl_select_state(camctrl, cam2_pnd_l);
			else if (Val == 1 && !IS_ERR(cam2_pnd_h))
				pinctrl_select_state(camctrl, cam2_pnd_h);
			else
				PK_ERR("%s : pinctrl err, PinIdx %d, Val %d, PDN\n", __func__,
				       PinIdx, Val);
		}
#endif
		break;
	case MAIN2_DVDD:
	case SUB_AVDD:
	case MAIN2_AVDD:
#if 0 // J7 max doesn't have this power pins
		/*SUB_DVDD & SUB_AVDD MAIN2_AVDD use same cotrol GPIO */
		PK_DBG("mDVDD_usercounter(%d)\n", mDVDD_usercounter);
		if (Val == 0 && !IS_ERR(cam_ldo_main2_vcamd_l)) {
			mDVDD_usercounter--;
			if (mDVDD_usercounter <= 0) {
				if (mDVDD_usercounter < 0)
					PK_ERR("Please check AVDD pin control\n");

				mDVDD_usercounter = 0;
				pinctrl_select_state(camctrl, cam_ldo_main2_vcamd_l);
			}

		} else if (Val == 1 && !IS_ERR(cam_ldo_main2_vcamd_h)) {
			mDVDD_usercounter++;
			pinctrl_select_state(camctrl, cam_ldo_main2_vcamd_h);
		}
#endif
		break;
	case SensorMCLK:
		/*
		 * Neither the pro7s DTB nor the stock kernel has a "mcam_clk" or
		 * "vtcam_clk" pinctrl state; the MCLK gate is driven by
		 * ISP_MCLK1_EN()/ISP_MCLK2_EN() in hwpoweron() instead.
		 */
		break;
	case DVDD:
	case DOVDD:
	case AFVDD:
	default:
		PK_ERR("PwrType(%d) is invalid !!\n", PwrType);
		break;
	};

	PK_DBG("PinIdx(%d) PwrType(%d) val(%d)\n", PinIdx, PwrType, Val);

	return ret;
}

BOOL hwpoweron(PowerInformation pwInfo, char *mode_name)
{
	if (pwInfo.PowerType == AVDD) {
		if (pinSetIdx == 2) {
			if (PowerCustList.PowerCustInfo[CUST_MAIN2_AVDD].Gpio_Pin ==
			    GPIO_UNSUPPORTED) {
				if (_hwPowerOn(MAIN2_AVDD, pwInfo.Voltage) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to enable analog power2\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, MAIN2_AVDD,
						    PowerCustList.PowerCustInfo[CUST_MAIN2_AVDD].Voltage)) {
					PK_INFO("[CAMERA CUST_MAIN2_AVDD] set gpio failed!!\n");
				}
			}
		} else if (pinSetIdx == 1) {
			if (PowerCustList.PowerCustInfo[CUST_SUB_AVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerOn(SUB_AVDD, pwInfo.Voltage) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to enable analog power1\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, SUB_AVDD,
						    PowerCustList.PowerCustInfo[CUST_SUB_AVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_SUB_AVDD] set gpio failed!!\n");
				}
			}
		} else {
			if (PowerCustList.PowerCustInfo[CUST_AVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerOn(pwInfo.PowerType, pwInfo.Voltage) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to enable analog power0\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, AVDD,
						    PowerCustList.PowerCustInfo[CUST_AVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_AVDD] set gpio failed!!\n");
				}
			}
		}
	} else if (pwInfo.PowerType == DVDD) {
		if (pinSetIdx == 2) {
			if (PowerCustList.PowerCustInfo[CUST_MAIN2_DVDD].Gpio_Pin ==
			    GPIO_UNSUPPORTED) {
				PK_DBG("[CAMERA SENSOR] MAIN2 camera VCAM_D power on");
				/*vcamd: unsupportable voltage range: 1500000-1210000uV */
				if (pwInfo.Voltage == Vol_1200) {
					pwInfo.Voltage = Vol_1220;
					/* PK_INFO("[CAMERA SENSOR] Main2 camera VCAM_D power 1.2V to 1.21V\n"); */
				}
				if (_hwPowerOn(MAIN2_DVDD, pwInfo.Voltage) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to enable digital power2\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, MAIN2_DVDD,
						    PowerCustList.PowerCustInfo[CUST_MAIN2_DVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_MAIN2_DVDD] set gpio failed!!\n");
				}
			}
		} else if (pinSetIdx == 1) {
			if (PowerCustList.PowerCustInfo[CUST_SUB_DVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				PK_DBG("[CAMERA SENSOR] Sub camera VCAM_D power on");
				/*if (pwInfo.Voltage == Vol_1200) {
				 * pwInfo.Voltage = Vol_1220;
				 * PK_DBG("[CAMERA SENSOR] Sub camera VCAM_D power 1.2V to 1.21V\n");
				 * }
				 */
				if (_hwPowerOn(SUB_DVDD, pwInfo.Voltage) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to enable digital power1\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, SUB_DVDD,
						    PowerCustList.PowerCustInfo[CUST_SUB_DVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_SUB_DVDD] set gpio failed!!\n");
				}
			}
		} else {
			if (PowerCustList.PowerCustInfo[CUST_DVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				PK_DBG("[CAMERA SENSOR] Main camera VCAM_D power on");
				/* if (pwInfo.Voltage == Vol_1200) { */
				/* pwInfo.Voltage = Vol_1220; */
				/* PK_INFO("[CAMERA SENSOR] Sub camera VCAM_D power 1.2V to 1.21V\n"); */
				/* } */
				if (_hwPowerOn(DVDD, pwInfo.Voltage) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to enable digital power0\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, DVDD,
						    PowerCustList.PowerCustInfo[CUST_DVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_DVDD] set gpio failed!!\n");
				}
			}
		}
	} else if (pwInfo.PowerType == DOVDD) {
		if (PowerCustList.PowerCustInfo[CUST_DOVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
			if (_hwPowerOn(pwInfo.PowerType, pwInfo.Voltage) != TRUE) {
				PK_ERR("[CAMERA SENSOR] Fail to enable io power\n");
				return FALSE;
			}
		} else {
			if (mtkcam_gpio_set(pinSetIdx, DOVDD, PowerCustList.PowerCustInfo[CUST_DOVDD].Voltage))
				PK_ERR("[CAMERA CUST_DOVDD] set gpio failed!!\n");

		}
	} else if (pwInfo.PowerType == AFVDD) {
		/* PK_INFO("[CAMERA SENSOR] Skip AFVDD setting\n"); */
		if (pinSetIdx != 2) {	/*	MAIN2_AFVDD, same control with MAIN2_AVDD/DVDD	*/
			if (PowerCustList.PowerCustInfo[CUST_AFVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerOn(pwInfo.PowerType, pwInfo.Voltage) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to enable af power\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, AFVDD, PowerCustList.PowerCustInfo[CUST_AFVDD].Voltage))
					PK_ERR("[CAMERA CUST_AFVDD] set gpio failed!!\n");
			}
		}
	} else if (pwInfo.PowerType == PDN) {
		/* PK_INFO("hwPowerOn: PDN %d\n", pwInfo.Voltage); */
		/*mtkcam_gpio_set(pinSetIdx, PDN, pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_OFF]); */
		if (pwInfo.Voltage == Vol_High) {
			if (mtkcam_gpio_set(pinSetIdx, PDN, pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_ON]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
		} else {
			if (mtkcam_gpio_set(pinSetIdx, PDN, pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_OFF]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
		}
	} else if (pwInfo.PowerType == RST) {
		/*mtkcam_gpio_set(pinSetIdx, RST, pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF]); */
		if (pwInfo.Voltage == Vol_High) {
			if (mtkcam_gpio_set(pinSetIdx, RST, pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_ON]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
		} else {
			if (mtkcam_gpio_set(pinSetIdx, RST, pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
		}

	} else if (pwInfo.PowerType == SensorMCLK) {
		if (mtkcam_gpio_set(pinSetIdx, SensorMCLK, 0))
			PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");

		if (pinSetIdx == 0) {
			/* PK_INFO("Sensor MCLK1 On"); */
			ISP_MCLK1_EN(TRUE);
		} else if (pinSetIdx == 1) {
			/* PK_INFO("Sensor MCLK2 On"); */
			ISP_MCLK2_EN(TRUE);
		} else if (pinSetIdx == 2) {
			/* PK_INFO("Sensor MCLK2 On"); */
			ISP_MCLK2_EN(TRUE);
		} else {
			/* PK_INFO("Sensor MCLK3 On"); */
			ISP_MCLK1_EN(TRUE);
		}
	} else {
	}
	if (pwInfo.Delay > 0)
		mdelay(pwInfo.Delay);
	return TRUE;
}



BOOL hwpowerdown(PowerInformation pwInfo, char *mode_name)
{
	if (pwInfo.PowerType == AVDD) {
		if (pinSetIdx == 2) {
			if (PowerCustList.PowerCustInfo[CUST_MAIN2_AVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerDown(MAIN2_AVDD) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to diable analog power2\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, MAIN2_AVDD,
						    1 - PowerCustList.PowerCustInfo[CUST_MAIN2_AVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_AVDD] set gpio failed!!\n");
				}
			}
		} else if (pinSetIdx == 1) {
			if (PowerCustList.PowerCustInfo[CUST_SUB_AVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerDown(SUB_AVDD) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to diable analog power1\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, SUB_AVDD,
						    1 - PowerCustList.PowerCustInfo[CUST_SUB_AVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_AVDD] set gpio failed!!\n");
				}
			}
		} else {
			if (PowerCustList.PowerCustInfo[CUST_AVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerDown(AVDD) != TRUE) {
					PK_ERR("[CAMERA SENSOR]Fail to diable analog power0\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, AVDD,
						    1 - PowerCustList.PowerCustInfo[CUST_AVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_AVDD] set gpio failed!!\n");
				}
			}
		}
	} else if (pwInfo.PowerType == DVDD) {
		if (pinSetIdx == 2) {
			if (PowerCustList.PowerCustInfo[CUST_MAIN2_DVDD].Gpio_Pin ==
			    GPIO_UNSUPPORTED) {
				if (_hwPowerDown(MAIN2_DVDD) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to disable digital power2\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, MAIN2_DVDD,
						    1 - PowerCustList.PowerCustInfo[CUST_MAIN2_DVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_MAIN2_DVDD] set gpio failed!!\n");
				}
			}
		} else if (pinSetIdx == 1) {
			if (PowerCustList.PowerCustInfo[CUST_SUB_DVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerDown(SUB_DVDD) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to disable digital power1\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, SUB_DVDD,
						    1 - PowerCustList.PowerCustInfo[CUST_SUB_DVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_SUB_DVDD] set gpio failed!!\n");
				}
			}
		} else {
			if (PowerCustList.PowerCustInfo[CUST_DVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
				if (_hwPowerDown(DVDD) != TRUE) {
					PK_ERR("[CAMERA SENSOR] Fail to disable digital power0\n");
					return FALSE;
				}
			} else {
				if (mtkcam_gpio_set(pinSetIdx, DVDD,
						    1 - PowerCustList.PowerCustInfo[CUST_DVDD].Voltage)) {
					PK_ERR("[CAMERA CUST_DVDD] set gpio failed!!\n");
				}
			}
		}
	} else if (pwInfo.PowerType == DOVDD) {
		if (PowerCustList.PowerCustInfo[CUST_DOVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
			if (_hwPowerDown(pwInfo.PowerType) != TRUE) {
				PK_ERR("[CAMERA SENSOR] Fail to disable io power\n");
				return FALSE;
			}
		} else {
			if (mtkcam_gpio_set(pinSetIdx, DOVDD,
					    1 - PowerCustList.PowerCustInfo[CUST_DOVDD].Voltage)) {
				PK_ERR("[CAMERA CUST_DOVDD] set gpio failed!!\n");	/* 1-voltage for reverse */
			}
		}
	} else if (pwInfo.PowerType == AFVDD) {
		if (PowerCustList.PowerCustInfo[CUST_AFVDD].Gpio_Pin == GPIO_UNSUPPORTED) {
			if (_hwPowerDown(pwInfo.PowerType) != TRUE) {
				PK_ERR("[CAMERA SENSOR] Fail to disable af power\n");
				return FALSE;
			}
		} else {
			if (mtkcam_gpio_set(pinSetIdx, AFVDD,
					    1 - PowerCustList.PowerCustInfo[CUST_AFVDD].Voltage)) {
				PK_ERR("[CAMERA CUST_AFVDD] set gpio failed!!\n");	/* 1-voltage for reverse */
			}
		}
	} else if (pwInfo.PowerType == PDN) {
		/*PK_INFO("hwPowerDown: PDN %d\n", pwInfo.Voltage); */
		if (pwInfo.Voltage == Vol_High) {
			if (mtkcam_gpio_set(pinSetIdx, PDN, pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_ON]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
		} else {
			if (mtkcam_gpio_set(pinSetIdx, PDN, pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_OFF]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
		}
	} else if (pwInfo.PowerType == RST) {
		/*PK_INFO("hwPowerDown: RST %d\n", pwInfo.Voltage); */
		if (pwInfo.Voltage == Vol_High) {
			if (mtkcam_gpio_set(pinSetIdx, RST, pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_ON]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
		} else {
			if (mtkcam_gpio_set(pinSetIdx, RST, pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF]))
				PK_ERR("[CAMERA SENSOR] set gpio failed!!\n");
			if (pwInfo.Delay > 0)
				mdelay(pwInfo.Delay);
		}

	} else if (pwInfo.PowerType == SensorMCLK) {
		if (pinSetIdx == 0)
			ISP_MCLK1_EN(FALSE);
		else if (pinSetIdx == 1)
			ISP_MCLK2_EN(FALSE);
		else if (pinSetIdx == 2)
			ISP_MCLK2_EN(FALSE);
		else
			ISP_MCLK1_EN(FALSE);
	}
	return TRUE;
}




/*
 * Socket isolation: which sensor driver may be powered for which socket.
 *
 * (stock dmesg 20261130:1963): the vendor HAL searches the *front* socket
 * with the rear mono driver name ("currSensorName=imx386mipimono,pinSetIdx=1"),
 * so kdCISModulePowerOn() must not be driven by the name alone. The S5K3P8SP is
 * the only front sensor on this board, the mono IMX386 is only the second rear
 * sensor and the colour IMX386 is only the main sensor (stock dmesg
 * 20261130:1929/2036/2092 - one successful probe per socket).
 *
 * A name this file does not know about keeps the legacy permissive behaviour so
 * an unsupported module can still be brought up for debugging.
 */
BOOL kdSensorSlotAllowed(int socketIdx, const char *sensorName)
{
	if (sensorName == NULL)
		return TRUE;

#if defined(IMX386_MIPI_MONO)
	if (strcmp(sensorName, SENSOR_DRVNAME_IMX386_MIPI_MONO) == 0)
		return socketIdx == DUAL_CAMERA_MAIN_2_SENSOR;
#endif
#if defined(S5K3P8SP_MIPI_RAW)
	if (strcmp(sensorName, SENSOR_DRVNAME_S5K3P8SP_MIPI_RAW) == 0)
		return socketIdx == DUAL_CAMERA_SUB_SENSOR;
#endif
#if defined(IMX386_MIPI_RAW)
	if (strcmp(sensorName, SENSOR_DRVNAME_IMX386_MIPI_RAW) == 0)
		return socketIdx == DUAL_CAMERA_MAIN_SENSOR;
#endif

	return TRUE;
}

int kdCISModulePowerOn(CAMERA_DUAL_CAMERA_SENSOR_ENUM SensorIdx, char *currSensorName, BOOL On,
		       char *mode_name)
{
	int pwListIdx, pwIdx;
	BOOL sensorInPowerList = KAL_FALSE;
#if defined(CONFIG_MTK_IMGSENSOR_MAIN) || defined(CONFIG_MTK_IMGSENSOR_SUB) || defined(CONFIG_MTK_IMGSENSOR_MAIN2)
#define STRINGIZE(sensorName)       #sensorName
#define SENSOR_NAME(stringizedName) STRINGIZE(stringizedName)
	char *pSensorNameConfig;
#ifdef CONFIG_MTK_IMGSENSOR_MAIN
	pSensorNameConfig = SENSOR_NAME(CONFIG_MTK_IMGSENSOR_MAIN);
	if (SensorIdx == DUAL_CAMERA_MAIN_SENSOR
	    && strncmp(currSensorName, ++pSensorNameConfig, sizeof(SENSOR_NAME(CONFIG_MTK_IMGSENSOR_MAIN)) - 3))
		goto _kdCISModulePowerOn_exit_;
#endif
#ifdef CONFIG_MTK_IMGSENSOR_SUB
	pSensorNameConfig = SENSOR_NAME(CONFIG_MTK_IMGSENSOR_SUB);
	if (SensorIdx == DUAL_CAMERA_SUB_SENSOR
	    && strncmp(currSensorName, ++pSensorNameConfig, sizeof(SENSOR_NAME(CONFIG_MTK_IMGSENSOR_SUB)) - 3))
		goto _kdCISModulePowerOn_exit_;
#endif
#ifdef CONFIG_MTK_IMGSENSOR_MAIN2
	pSensorNameConfig = SENSOR_NAME(CONFIG_MTK_IMGSENSOR_MAIN2);
	if (SensorIdx == DUAL_CAMERA_MAIN_2_SENSOR
	    && strncmp(currSensorName, ++pSensorNameConfig, sizeof(SENSOR_NAME(CONFIG_MTK_IMGSENSOR_MAIN2)) - 3))
		goto _kdCISModulePowerOn_exit_;
#endif
#endif

	if (SensorIdx == DUAL_CAMERA_MAIN_SENSOR)
		pinSetIdx = 0;
	else if (SensorIdx == DUAL_CAMERA_SUB_SENSOR)
		pinSetIdx = 1;
	else if (SensorIdx == DUAL_CAMERA_MAIN_2_SENSOR)
		pinSetIdx = 2;

	/*
	 * Socket isolation (FACT, stock dmesg 20261130:1963/2092): the HAL walks
	 * the rear mono IMX386 through the *front* socket list as well
	 * ("kdCISModulePowerOn-OnOff:1:currSensorName=imx386mipimono,pinSetIdx=1").
	 * The mono must never be powered or probed for DUAL_CAMERA_SUB_SENSOR:
	 * its DOVDD (TWL80125 bit 0x10) and DVDD (vcamd2) are shared with the
	 * front rail set, so powering the front slot raises half of the mono and
	 * the HAL can latch the monochrome sensor as the selfie camera.
	 */
	if (!kdSensorSlotAllowed(SensorIdx, currSensorName)) {
		PK_ERR("[CAMERA] %s refused on socket %d (wrong slot)\n",
		       currSensorName ? currSensorName : "?", SensorIdx);
		goto _kdCISModulePowerOn_exit_;
	}

	/* power ON */
	if (On) {
		PK_INFO("PowerOn:SensorName=%s, pinSetIdx=%d, sensorIdx:%d\n", currSensorName,
			pinSetIdx, SensorIdx);
		/*
		 * TWL80125 common prologue as executed by the stock kernel:
		 * GPIO87 high, mipi switch select, 5 ms POR settle (stock xloops
		 * 0x147aeb8 / 0x10c7 = 5000 us), then the rail DACs for this
		 * sensor (set_voltage writes 0x0a=0x00 first, then the codes).
		 */
		kd_twl80125_en_pin(1);
		/* Stock selects the camera mux before the 5 ms TWL80125 POR delay. */
		if (has_mipi_switch) {
			if (SensorIdx == DUAL_CAMERA_SUB_SENSOR)
				pinctrl_select_state(camctrl, cam_mipi_switch_sel_l);
			else if (SensorIdx == DUAL_CAMERA_MAIN_2_SENSOR)
				pinctrl_select_state(camctrl, cam_mipi_switch_sel_h);
		}
		mdelay(5);
		if (TWL80125_set_voltage(pinSetIdx))
			PK_ERR("TWL80125 set_voltage(%d) failed\n", pinSetIdx);

		/*
		 * Stock has no generic table walk for the three cameras this
		 * board drives: kdCISModulePowerOn() branches straight into one
		 * hard-coded sequence per pinSetIdx (see kdPowerSeq*()).
		 */
		switch (pinSetIdx) {
		case 0:
			kdPowerSeqMain(TRUE);
			pr_info("[kd_camera_hw] MAIN(%s) power-on done\n",
				currSensorName ? currSensorName : "?");
			return 0;
		case 1:
			if (kdPowerSeqSub(TRUE)) {
				kd_twl80125_en_pin(0);
				goto _kdCISModulePowerOn_exit_;
			}
			pr_info("[kd_camera_hw] SUB(%s) power-on done\n",
				currSensorName ? currSensorName : "?");
			return 0;
		case 2:
			kdPowerSeqMain2(TRUE);
			pr_info("[kd_camera_hw] MAIN2(%s) power-on done\n",
				currSensorName ? currSensorName : "?");
			return 0;
		default:
			break;
		}

		for (pwListIdx = 0; pwListIdx < 16; pwListIdx++) {
			if (currSensorName && (PowerOnList.PowerSeq[pwListIdx].SensorName != NULL)
			    && (strcmp(PowerOnList.PowerSeq[pwListIdx].SensorName, currSensorName) == 0)) {
				/* PK_INFO("sensorIdx:%d\n", SensorIdx); */

				sensorInPowerList = KAL_TRUE;

				for (pwIdx = 0; pwIdx < 10; pwIdx++) {
					PK_DBG("PowerType:%d\n",
					       PowerOnList.PowerSeq[pwListIdx].PowerInfo[pwIdx].PowerType);

					if (PowerOnList.PowerSeq[pwListIdx].PowerInfo[pwIdx].PowerType == VDD_None) {
						PK_DBG("pwIdx=%d\n", pwIdx);
						break;
					} else if (hwpoweron(PowerOnList.PowerSeq[pwListIdx].
							     PowerInfo[pwIdx], mode_name) == FALSE) {
						goto _kdCISModulePowerOn_exit_;
					}
				}
				break;
			} else if (PowerOnList.PowerSeq[pwListIdx].SensorName == NULL) {
				break;
			}
		}
#if 0
		/* Temp solution: default power on/off sequence */
		if (sensorInPowerList == KAL_FALSE) {
			PK_INFO("Default power on sequence");

			if (pinSetIdx == 0)
				ISP_MCLK1_EN(1);
			else if (pinSetIdx == 1)
				ISP_MCLK2_EN(1);

			/* First Power Pin low and Reset Pin Low */
			if (pinSet[pinSetIdx][IDX_PS_CMPDN] != GPIO_CAMERA_INVALID) {
				if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMPDN],
						     pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_MODE])) {
					PK_INFO("[CAMERA LENS] set gpio mode failed!! (CMPDN)\n");
				}
				if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMPDN], GPIO_DIR_OUT))
					PK_INFO("[CAMERA LENS] set gpio dir failed!! (CMPDN)\n");

				if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMPDN],
						    pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_OFF])) {
					PK_INFO("[CAMERA LENS] set gpio failed!! (CMPDN)\n");
				}
			}

			if (pinSet[pinSetIdx][IDX_PS_CMRST] != GPIO_CAMERA_INVALID) {
				if (pinSetIdx == 0) {
#ifndef CONFIG_MTK_MT6306_SUPPORT
					if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMRST],
							     pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_MODE])) {
						PK_INFO("[CAMERA SENSOR] set gpio mode failed!! (CMRST)\n");
					}
					if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");
					if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
							    pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
#else
					if (mt6306_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");
					if (mt6306_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
								pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
#endif
				} else {
					if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMRST],
							     pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_MODE])) {
						PK_INFO("[CAMERA SENSOR] set gpio mode failed!! (CMRST)\n");
					}
					if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");
					if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
							    pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
				}
			}
			/* VCAM_IO */
			if (hwPowerOn(CAMERA_POWER_VCAM_D2, VOL_1800 * 1000, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to enable digital power (VCAM_IO), power id = %d\n",
					CAMERA_POWER_VCAM_D2);
				goto _kdCISModulePowerOn_exit_;
			}
			/* VCAM_A */
			if (hwPowerOn(CAMERA_POWER_VCAM_A, VOL_2800 * 1000, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to enable analog power (VCAM_A), power id = %d\n",
					CAMERA_POWER_VCAM_A);
				goto _kdCISModulePowerOn_exit_;
			}

			if (hwPowerOn(CAMERA_POWER_VCAM_D, VOL_1800 * 1000, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to enable digital power (VCAM_D), power id = %d\n",
					CAMERA_POWER_VCAM_D);
				goto _kdCISModulePowerOn_exit_;
			}
			/* AF_VCC */
			if (hwPowerOn(CAMERA_POWER_VCAM_A2, VOL_2800 * 1000, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to enable analog power (VCAM_AF), power id = %d\n",
					CAMERA_POWER_VCAM_A2);
				goto _kdCISModulePowerOn_exit_;
			}

			mdelay(5);

			/* enable active sensor */
			if (pinSet[pinSetIdx][IDX_PS_CMPDN] != GPIO_CAMERA_INVALID) {
				if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMPDN],
						     pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_MODE])) {
					PK_INFO("[CAMERA LENS] set gpio mode failed!! (CMPDN)\n");
				}
				if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMPDN], GPIO_DIR_OUT))
					PK_INFO("[CAMERA LENS] set gpio dir failed!! (CMPDN)\n");

				if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMPDN],
						    pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_ON])) {
					PK_INFO("[CAMERA LENS] set gpio failed!! (CMPDN)\n");
				}
			}

			mdelay(1);

			if (pinSet[pinSetIdx][IDX_PS_CMRST] != GPIO_CAMERA_INVALID) {
				if (pinSetIdx == 0) {
#ifndef CONFIG_MTK_MT6306_SUPPORT
					if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMRST],
							     pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_MODE])) {
						PK_INFO("[CAMERA SENSOR] set gpio mode failed!! (CMRST)\n");
					}
					if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");

					if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
							    pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_ON])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
#else
					if (mt6306_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");

					if (mt6306_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
								pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_ON])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
#endif

				} else {
					if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMRST],
							     pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_MODE])) {
						PK_INFO("[CAMERA SENSOR] set gpio mode failed!! (CMRST)\n");
					}
					if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");

					if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
							    pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_ON])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
				}
			}




		}
		/*
		 * if(pinSetIdx==0)
		 * for(;;)
		 * {}
		 */
		/*
		 * if(pinSetIdx==1)
		 * for(;;)
		 * {}
		 */
#endif
	} else {
		/* power OFF */
		PK_INFO("PowerOFF:pinSetIdx=%d, sensorIdx:%d\n", pinSetIdx, SensorIdx);

		/*
		 * Stock order (FACT, 0xffffffc00062790c / 0x627a70 / 0x627a88):
		 * reset low -> MCLK gate off -> PMIC rails off -> GPIO87 low in
		 * the common tail. No TWL80125 enable bit is ever cleared.
		 */
		switch (pinSetIdx) {
		case 0:
			kdPowerSeqMain(FALSE);
			kd_twl80125_en_pin(0);
			return 0;
		case 1:
			kdPowerSeqSub(FALSE);
			kd_twl80125_en_pin(0);
			return 0;
		case 2:
			kdPowerSeqMain2(FALSE);
			kd_twl80125_en_pin(0);
			return 0;
		default:
			break;
		}

		for (pwListIdx = 0; pwListIdx < 16; pwListIdx++) {
			if (currSensorName && (PowerOnList.PowerSeq[pwListIdx].SensorName != NULL)
			    && (strcmp(PowerOnList.PowerSeq[pwListIdx].SensorName, currSensorName) == 0)) {
				/*PK_INFO("kdCISModulePowerOn get in---\n"); */
				/* PK_INFO("sensorIdx:%d\n", SensorIdx); */

				sensorInPowerList = KAL_TRUE;

				for (pwIdx = 9; pwIdx >= 0; pwIdx--) {
					PK_DBG("PowerType:%d\n",
					       PowerOnList.PowerSeq[pwListIdx].PowerInfo[pwIdx].PowerType);

					if (PowerOnList.PowerSeq[pwListIdx].PowerInfo[pwIdx].PowerType == VDD_None) {
						PK_DBG("pwIdx=%d\n", pwIdx);
					} else if (hwpowerdown(PowerOnList.PowerSeq[pwListIdx].
							       PowerInfo[pwIdx], mode_name) == FALSE) {
					    PK_ERR("PowerOFF:pinSetIdx=%d, sensorIdx:%d, PowerType:%d fail!\n", pinSetIdx, SensorIdx,
                            PowerOnList.PowerSeq[pwListIdx].PowerInfo[pwIdx].PowerType);
					    if(pwIdx > 0)
                        {
                            PK_ERR("PowerOFF: need to turn off another power current index(%d)\n", pwIdx);
                        }else
                        {
						goto _kdCISModulePowerOn_exit_;
                        }
					} else if ((pwIdx > 0) &&
						   (PowerOnList.PowerSeq[pwListIdx].PowerInfo[pwIdx - 1].Delay > 0)) {
						mdelay(PowerOnList.PowerSeq[pwListIdx].PowerInfo[pwIdx - 1].Delay);
					}
				}
			} else if (PowerOnList.PowerSeq[pwListIdx].SensorName == NULL) {
				break;
			}
		}

		/*
		 * TWL80125 tail: release GPIO87 (reference counted, so powering
		 * down one socket does not cut another one's rails). Stock does
		 * not clear any enable bit here; GPIO87 is the master switch.
		 */
		kd_twl80125_en_pin(0);
#if 0
		/* Temp solution: default power on/off sequence */
		if (sensorInPowerList == KAL_FALSE) {
			PK_INFO("Default power off sequence");

			if (pinSetIdx == 0)
				ISP_MCLK1_EN(0);
			else if (pinSetIdx == 1)
				ISP_MCLK2_EN(0);

			/* Set Power Pin low and Reset Pin Low */
			if (pinSet[pinSetIdx][IDX_PS_CMPDN] != GPIO_CAMERA_INVALID) {
				if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMPDN],
						     pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_MODE])) {
					PK_INFO("[CAMERA LENS] set gpio mode failed!! (CMPDN)\n");
				}
				if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMPDN], GPIO_DIR_OUT))
					PK_INFO("[CAMERA LENS] set gpio dir failed!! (CMPDN)\n");

				if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMPDN],
						    pinSet[pinSetIdx][IDX_PS_CMPDN + IDX_PS_OFF])) {
					PK_INFO("[CAMERA LENS] set gpio failed!! (CMPDN)\n");
				}
			}


			if (pinSet[pinSetIdx][IDX_PS_CMRST] != GPIO_CAMERA_INVALID) {
				if (pinSetIdx == 0) {
#ifndef CONFIG_MTK_MT6306_SUPPORT
					if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMRST],
							     pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_MODE])) {
						PK_INFO("[CAMERA SENSOR] set gpio mode failed!! (CMRST)\n");
					}
					if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");
					if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
							    pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
#else
					if (mt6306_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST], GPIO_DIR_OUT))
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");
					if (mt6306_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
								pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
#endif
				} else {
					if (mt_set_gpio_mode(pinSet[pinSetIdx][IDX_PS_CMRST],
							     pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_MODE])) {
						PK_INFO("[CAMERA SENSOR] set gpio mode failed!! (CMRST)\n");
					}
					if (mt_set_gpio_dir(pinSet[pinSetIdx][IDX_PS_CMRST],
							    GPIO_DIR_OUT)) {
						PK_INFO("[CAMERA SENSOR] set gpio dir failed!! (CMRST)\n");
					}
					if (mt_set_gpio_out(pinSet[pinSetIdx][IDX_PS_CMRST],
							    pinSet[pinSetIdx][IDX_PS_CMRST + IDX_PS_OFF])) {
						PK_INFO("[CAMERA SENSOR] set gpio failed!! (CMRST)\n");
					}
				}
			}


			if (hwPowerDown(CAMERA_POWER_VCAM_D, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to OFF core power (VCAM_D), power id = %d\n",
					CAMERA_POWER_VCAM_D);
				goto _kdCISModulePowerOn_exit_;
			}
			/* VCAM_A */
			if (hwPowerDown(CAMERA_POWER_VCAM_A, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to OFF analog power (VCAM_A), power id= (%d)\n",
					CAMERA_POWER_VCAM_A);
				/* return -EIO; */
				goto _kdCISModulePowerOn_exit_;
			}
			/* VCAM_IO */
			if (hwPowerDown(CAMERA_POWER_VCAM_D2, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to OFF digital power (VCAM_IO), power id = %d\n",
					CAMERA_POWER_VCAM_D2);
				/* return -EIO; */
				goto _kdCISModulePowerOn_exit_;
			}
			/* AF_VCC */
			if (hwPowerDown(CAMERA_POWER_VCAM_A2, mode_name) != TRUE) {
				PK_INFO("[CAMERA SENSOR] Fail to OFF AF power (VCAM_AF), power id = %d\n",
					CAMERA_POWER_VCAM_A2);
				/* return -EIO; */
				goto _kdCISModulePowerOn_exit_;
			}


		}
#endif
	}			/*  */

	return 0;

_kdCISModulePowerOn_exit_:
	return -EIO;
}
EXPORT_SYMBOL(kdCISModulePowerOn);

/*
 * DIAGNOSTIC (k38 camera SUB probe, rollback = revert commit):
 * /sys/kernel/debug/kd_camera_hw/power
 *   write "<idx> <0|1>" (0=MAIN imx386mipiraw, 1=SUB s5k3p8mipiraw,
 *   2=MAIN2 imx386mipimono) -> kdCISModulePowerOn(..., "diag");
 *   read -> TWL80125 regs 0x00..0x0b. kd_camera_hw holds no regulator
 *   handles (power is pinctrl GPIO states + TWL80125), so none are dumped.
 */
static DEFINE_MUTEX(kd_diag_lock);
static int kd_diag_on[3];

static const char * const kd_diag_names[3] = {
	"imx386mipiraw",
	"s5k3p8mipiraw",
	"imx386mipimono",
};

static const CAMERA_DUAL_CAMERA_SENSOR_ENUM kd_diag_idx[3] = {
	DUAL_CAMERA_MAIN_SENSOR,
	DUAL_CAMERA_SUB_SENSOR,
	DUAL_CAMERA_MAIN_2_SENSOR,
};

static int kd_diag_power_show(struct seq_file *m, void *v)
{
	char buf[512];
	int n;

	n = TWL80125_dump(buf, sizeof(buf));
	if (n > 0)
		seq_write(m, buf, n);
	seq_printf(m, "kd_diag_on: MAIN=%d SUB=%d MAIN2=%d\n",
		   kd_diag_on[0], kd_diag_on[1], kd_diag_on[2]);
	seq_puts(m, "regulator handles: none (power via pinctrl GPIO states + TWL80125)\n");
	return 0;
}

static int kd_diag_power_open(struct inode *inode, struct file *file)
{
	return single_open(file, kd_diag_power_show, inode->i_private);
}

static ssize_t kd_diag_power_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	char kbuf[16];
	int idx, on, ret;

	if (count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, ubuf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	if (sscanf(kbuf, "%d %d", &idx, &on) != 2 || idx < 0 || idx > 2 || (on != 0 && on != 1))
		return -EINVAL;

	mutex_lock(&kd_diag_lock);
	if (!!kd_diag_on[idx] == !!on) {
		mutex_unlock(&kd_diag_lock);
		pr_info(PFX "diag: idx %d already %s\n", idx, on ? "on" : "off");
		return count;
	}

	ret = kdCISModulePowerOn(kd_diag_idx[idx], (char *)kd_diag_names[idx], on, "diag");
	if (!ret)
		kd_diag_on[idx] = on;
	mutex_unlock(&kd_diag_lock);

	pr_info(PFX "diag: idx %d (%s) -> %s, ret %d\n",
		idx, kd_diag_names[idx], on ? "on" : "off", ret);
	return count;
}

static const struct file_operations kd_diag_power_fops = {
	.owner = THIS_MODULE,
	.open = kd_diag_power_open,
	.read = seq_read,
	.write = kd_diag_power_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init kd_camera_hw_init(void)
{
	struct dentry *dir;

	dir = debugfs_create_dir("kd_camera_hw", NULL);
	if (!IS_ERR_OR_NULL(dir))
		debugfs_create_file("power", 0600, dir, NULL, &kd_diag_power_fops);
	return 0;
}
arch_initcall(kd_camera_hw_init);

/* !-- */
/*  */
