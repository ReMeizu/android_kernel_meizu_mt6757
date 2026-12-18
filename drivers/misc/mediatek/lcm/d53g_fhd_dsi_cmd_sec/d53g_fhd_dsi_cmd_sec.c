/*
 * Copyright (C) 2017 Meizu Telecom Equipment Co., Ltd.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

/*
 * Meizu PRO 7 Standard (pro7s / M1792L, MT6757CD) main AMOLED panel driver.
 *
 * Reversed from the stock Flyme 4.4.15 kernel (stock-boot-Image,
 * BASE_VA 0xffffffc000080000).  Every command byte, delay and DSI timing
 * below was read back from the stock image; the exact VA of each table and
 * function is noted next to it.
 *
 * Stock mapping (kallsyms + stock-boot-Image):
 *   lcm_driver_list[0]                     @ 0xffffffc00127bab8
 *   d53g_fhd_dsi_cmd_sec_lcm_drv           @ 0xffffffc00127c898
 *   lcm_set_util_funcs                     @ 0xffffffc000523c88
 *   lcm_get_params                         @ 0xffffffc000523bac
 *   lcm_init                               @ 0xffffffc000523d78
 *   lcm_suspend                            @ 0xffffffc000523dd0
 *   lcm_resume                             @ 0xffffffc0005240e0
 *   lcm_update                             @ 0xffffffc0005237b0
 *   lcm_compare_id                         @ 0xffffffc00052389c  (return 1)
 *   lcm_setbacklight                       @ 0xffffffc000524074
 *   lcm_setbacklight_cmdq                  @ 0xffffffc00052393c
 *   lcm_set_hbm                            @ 0xffffffc000523ec4
 *   lcm_set_lut                            @ 0xffffffc000523f34
 *   lcm_get_panel_id                       @ 0xffffffc0005238ac
 *   lcm_get_lcd_density                    @ 0xffffffc0005238a4  (480)
 *   lcm_power_switch                       @ 0xffffffc0005239ac
 *   lcm_initialization_setting             @ 0xffffffc00127bac8  (32 entries)
 *   lcm_suspend_setting                    @ 0xffffffc00127c3c8  (5 entries)
 *   sec_hbmon_1frm                         @ 0xffffffc00127c530
 *   sec_hbmoff_1frm                        @ 0xffffffc00127c5c0
 *   sec_lut_off                            @ 0xffffffc00127c650
 *   sec_lut_sRGB                           @ 0xffffffc00127c6e8
 *   sec_lut_AdobeRGB                       @ 0xffffffc00127c778
 *   sec_lut_Adaptive                       @ 0xffffffc00127c808
 *
 * The stock LCM_DRIVER of this panel carries three extra callbacks
 * (set_hbm @+0x138, set_lut, get_panel_id @+0x110, get_lcd_density @+0x118)
 * that this kernel's <lcm_drv.h> does not declare.  They are kept as real
 * functions here and reachable through .ioctl (see LCM_DRV_IOCTL_SET_*),
 * so no reversed functionality is dropped.
 */

#define LOG_TAG "LCM"

#ifndef BUILD_LK
#include <linux/string.h>
#include <linux/kernel.h>
#endif

#include "lcm_drv.h"

#ifdef BUILD_LK
#include <platform/upmu_common.h>
#else
#include <mt-plat/upmu_common.h>
#endif

#ifdef CONFIG_MTK_LEGACY
#include <mach/mt_gpio.h>
#include <mach/gpio_const.h>
#include <cust_gpio_usage.h>
#include <cust_i2c.h>
#endif

#ifdef BUILD_LK
#define lcm_print(fmt, args...)	dprintf(CRITICAL, "[LCM:D53G]"fmt, ##args)
#else
#define lcm_print(fmt, args...)	pr_info("[LCM:D53G]"fmt, ##args)
#endif

#define LCM_DSI_CMD_MODE	1
#define FRAME_WIDTH		(1080)
#define FRAME_HEIGHT		(1920)

/* Stock reports 480 dpi for the main panel (lcm_get_lcd_density). */
#define LCM_LCD_DENSITY		(480)

/* Stock does not program dsi.physical_width/height for this panel. */

#define REGFLAG_PORT_SWAP	0xFFFA
#define REGFLAG_DELAY		0xFFFC
#define REGFLAG_END_OF_TABLE	0xFFFD

/* Meizu-private ioctl codes, used because this kernel's LCM_DRIVER has no
 * set_hbm/set_lut/get_panel_id slots (see the header note above). The same
 * numbers are mirrored in video/mt6757/videox/disp_lcm.h for disp_lcm_ioctl()
 * callers; keep the two in sync.
 */
#define LCM_DRV_IOCTL_SET_HBM		0x200
#define LCM_DRV_IOCTL_SET_LUT		0x201
#define LCM_DRV_IOCTL_GET_PANEL_ID	0x202
#define LCM_DRV_IOCTL_GET_LCD_DENSITY	0x203
#define LCM_DRV_IOCTL_SET_ACL		0x204
#define LCM_DRV_IOCTL_GET_HBM		0x205
#define LCM_DRV_IOCTL_GET_ACL		0x206
#define LCM_DRV_IOCTL_GET_LUT		0x207

/* Index of the DCS 0x57 (LUT select) entry inside
 * lcm_initialization_setting.  Stock keeps it in a variable at
 * 0xffffffc00127c6e0 (value 22) and patches para_list[0] in place so that
 * an ESD recovery re-init restores the selected LUT.
 */
#define LUT_CMD_INDEX		22

#define LUT_OFF			0x40
#define LUT_SRGB		0x4C
#define LUT_ADOBE_RGB		0x44
#define LUT_ADAPTIVE		0xA4

/* DCS 0x55 is the Samsung AMOLED ACL (ambient contrast / sunlight
 * legibility) command; lcm_initialization_setting[12] already sends it with
 * 0x00 = ACL off. Stock never wrote 0x55 again after init, so the three ACL
 * strengths below were unreachable on a stock build; they are the vendor
 * parameter values for the four DCS 0x55 states.
 */
#define ACL_OFF			0x00
#define ACL_LEVEL1		0x01
#define ACL_LEVEL2		0x02
#define ACL_LEVEL3		0x03

static LCM_UTIL_FUNCS lcm_util = {0};

#define SET_RESET_PIN(v)		(lcm_util.set_reset_pin((v)))
#define MDELAY(n)			(lcm_util.mdelay(n))

#define set_gpio_lcd_enp(v)		(lcm_util.set_gpio_lcd_enp_bias((v)))

#define dsi_set_cmd_by_cmdq_v22(handle, cmd, count, ppara, force_update) \
		lcm_util.dsi_set_cmdq_V22(handle, cmd, (unsigned char)(count), \
					  (unsigned char *)(ppara), (unsigned char)(force_update))
#define dsi_set_cmdq_V2(cmd, count, ppara, force_update) \
		lcm_util.dsi_set_cmdq_V2(cmd, count, ppara, force_update)
#define dsi_set_cmdq(pdata, queue_size, force_update) \
		lcm_util.dsi_set_cmdq(pdata, queue_size, force_update)
#define read_reg_v2(cmd, buffer, buffer_size) \
		lcm_util.dsi_dcs_read_lcm_reg_v2(cmd, buffer, buffer_size)

struct LCM_setting_table {
	unsigned int cmd;
	unsigned char count;
	unsigned char para_list[64];
};

static struct LCM_setting_table lcm_initialization_setting[] = {
	/* sleep out */
	{0x11, 1, {0x00} },
	{REGFLAG_DELAY, 21, {} },
	{0xFC, 2, {0x5A, 0x5A} },
	{0xB0, 1, {0x01} },
	{0xD2, 1, {0x20} },
	{0xFC, 2, {0xA5, 0xA5} },
	/* TE on, 1 frame V-blank */
	{0x35, 1, {0x00} },
	{0xFC, 2, {0x5A, 0x5A} },
	{0xF4, 2, {0x00, 0x01} },
	{0xFC, 2, {0xA5, 0xA5} },
	/* HBM off + brightness 0 */
	{0x53, 1, {0x20} },
	{0x51, 1, {0x00} },
	{0x55, 1, {0x00} },
	/* gamma / LUT block */
	{0xF0, 2, {0x5A, 0x5A} },
	{0xED, 1, {0xBE} },
	{0xB0, 1, {0x08} },			/* sRGB */
	{0xED, 21, {0x9F, 0x04, 0x04, 0x38, 0xCF, 0x12, 0x06, 0x05,
		    0xB1, 0x46, 0xF0, 0xD2, 0xBD, 0x0A, 0xC3, 0xDB,
		    0xCC, 0x15, 0xFF, 0xFF, 0xFF} },
	{0xB0, 1, {0x1D} },			/* AdobeRGB */
	{0xED, 21, {0xDF, 0x05, 0x06, 0x00, 0xD2, 0x00, 0x07, 0x05,
		    0xC1, 0x03, 0xE9, 0xCC, 0xFA, 0x0C, 0xCC, 0xF0,
		    0xE4, 0x07, 0xFF, 0xFF, 0xFF} },
	{0xB0, 1, {0x32} },			/* Adaptive / DCI-P3 */
	{0xED, 21, {0xB5, 0x01, 0x00, 0x00, 0xFF, 0x00, 0x03, 0x00,
		    0xE0, 0x01, 0xFF, 0xCF, 0xA9, 0x00, 0xAD, 0xFF,
		    0xE5, 0x00, 0xFF, 0xFF, 0xFF} },
	{0xF0, 2, {0xA5, 0xA5} },
	/* LUT select, patched by lcm_set_lut() - FACT index 22 */
	{0x57, 1, {LUT_OFF} },
	{0xF0, 2, {0x5A, 0x5A} },
	{0xFC, 2, {0x5A, 0x5A} },
	/* Vendor command 0xFF, 7 parameters {0,0,0,0,0,0,2}.
	 * Meaning not confirmed - TODO (possibly MIPI/packet related).
	 */
	{0xFF, 7, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02} },
	{0xCC, 2, {0x55, 0x4A} },
	{0xF0, 2, {0xA5, 0xA5} },
	{0xFC, 2, {0xA5, 0xA5} },
	{REGFLAG_DELAY, 81, {} },
	/* display on */
	{0x29, 1, {0x00} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

static struct LCM_setting_table lcm_suspend_setting[] = {
	/* display off */
	{0x28, 1, {0x00} },
	{REGFLAG_DELAY, 40, {} },
	/* sleep in */
	{0x10, 1, {0x00} },
	{REGFLAG_DELAY, 160, {} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

static struct LCM_setting_table sec_hbmon_1frm[] = {
	{0x53, 1, {0xE0} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

static struct LCM_setting_table sec_hbmoff_1frm[] = {
	{0x53, 1, {0x20} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

static struct LCM_setting_table sec_lut_off[] = {
	{0x57, 1, {LUT_OFF} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

static struct LCM_setting_table sec_lut_sRGB[] = {
	{0x57, 1, {LUT_SRGB} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

static struct LCM_setting_table sec_lut_AdobeRGB[] = {
	{0x57, 1, {LUT_ADOBE_RGB} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

static struct LCM_setting_table sec_lut_Adaptive[] = {
	{0x57, 1, {LUT_ADAPTIVE} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

/* ACL level pushed by lcm_set_acl(); para_list[0] is patched in place, the
 * same way lcm_setbacklight() drives 0x51.
 */
static struct LCM_setting_table sec_acl_1frm[] = {
	{0x55, 1, {ACL_OFF} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

/* Main backlight state - stock VA 0xffffffc0015c0ce8. */
static unsigned int last_brightness_level;

/* Shadow of the three panel states this driver can be told to switch.
 *
 * ACL and the colour LUT are patched into lcm_initialization_setting, so they
 * survive lcm_resume()/ESD recovery and the shadows stay valid.
 *
 * HBM is deliberately NOT patched in: it is a transient ~600 nit boost, and
 * carrying it over a pocket wake would burn power and heat. Entry 10 of the
 * init table keeps sending 0x53 = 0x20 (HBM off), so hbm_state is cleared
 * wherever the hardware really goes back to 0x20: lcm_init(), lcm_resume()
 * and lcm_suspend() (which drops the panel rails, so the panel also loses the
 * register on its own). /sys/class/meizu/lcm/hbm therefore never reports a
 * state the panel is not in.
 */
static unsigned int hbm_state;
static unsigned int acl_state;
static unsigned int lut_state;

static void push_table(struct LCM_setting_table *table, unsigned int count,
		       unsigned char force_update)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		unsigned int cmd = table[i].cmd;

		switch (cmd) {
		case REGFLAG_DELAY:
			MDELAY(table[i].count);
			break;
		case REGFLAG_END_OF_TABLE:
			break;
		case REGFLAG_PORT_SWAP:
			break;
		default:
			dsi_set_cmdq_V2(cmd, table[i].count,
					table[i].para_list, force_update);
			break;
		}
	}
}

/* Command-queue variant, used by the backlight / HBM / LUT paths. */
static void push_table_cmdq(void *handle, struct LCM_setting_table *table,
			    unsigned int count, unsigned char force_update)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		unsigned int cmd = table[i].cmd;

		switch (cmd) {
		case REGFLAG_DELAY:
			MDELAY(table[i].count);
			break;
		case REGFLAG_END_OF_TABLE:
			break;
		case REGFLAG_PORT_SWAP:
			break;
		default:
			dsi_set_cmd_by_cmdq_v22(handle, cmd, table[i].count,
						table[i].para_list, force_update);
			break;
		}
	}
}

/*
 * Patch the single DCS <cmd> entry of lcm_initialization_setting in place so
 * that an ESD recovery / lcm_resume() re-init keeps the user's selection.
 * This is the trick stock lcm_set_lut() plays with LUT_CMD_INDEX, but looked
 * up by command byte so editing the table cannot silently move the index.
 */
static void lcm_patch_init_table(unsigned int cmd, unsigned char code)
{
	unsigned int i;

	for (i = 0; i < ARY_SIZE(lcm_initialization_setting); i++) {
		if (lcm_initialization_setting[i].cmd == cmd) {
			lcm_initialization_setting[i].para_list[0] = code;
			return;
		}
	}

	lcm_print("%s: no 0x%x entry in init table\n", __func__, cmd);
}

static void lcm_setbacklight_cmdq(void *handle, unsigned int level);

/* lcm_setbacklight @ 0xffffffc000524074 - no clamping, direct 0x51. */
static void lcm_setbacklight(unsigned int level)
{
	lcm_print("%s: main oled backlight level = %d\n", __func__, level);

	last_brightness_level = level;
	dsi_set_cmd_by_cmdq_v22(NULL, 0x51, 1, &level, 1);
}

static void lcm_setbacklight_cmdq(void *handle, unsigned int level)
{
	lcm_print("%s: main oled backlight level = %d\n", __func__, level);

	last_brightness_level = level;
	dsi_set_cmd_by_cmdq_v22(handle, 0x51, 1, &level, 1);
}

/*
 * Stock lcm_power_switch() @ 0xffffffc0005239ac checks (get_hw_version() & 7) <= 6.
 * On M1792L (pro7s), get_hw_version() == 0x14 (20), so (20 & 7) == 4 <= 6:
 *   on:  0x1A40[11:8]=0x0D, 0x1814[0]=1, mdelay(5),
 *        0x1A74[11:8]=0x0C, 0x1708[0]=1, mdelay(11),
 *        reset 1->0->1 (2ms/2ms/11ms)
 *   off: reset 0, mdelay(11), 0x1708[0]=0, mdelay(5), 0x1814[0]=0
 */
static void lcm_power_switch(unsigned int enable)
{
	lcm_print("%s enable = %d \n", __func__, enable);

	if (enable) {
		pmic_config_interface(0x1A40, 0x0D, 0x0F, 8);
		pmic_config_interface(0x1814, 0x01, 0x01, 0);
		MDELAY(5);
		pmic_config_interface(0x1A74, 0x0C, 0x0F, 8);
		pmic_config_interface(0x1708, 0x01, 0x01, 0);
		MDELAY(11);
		SET_RESET_PIN(1);
		MDELAY(2);
		SET_RESET_PIN(0);
		MDELAY(2);
		SET_RESET_PIN(1);
		MDELAY(11);
	} else {
		SET_RESET_PIN(0);
		MDELAY(11);
		/* Keep 0x1708 (VCAMD2) enabled: it is shared with fts_touch@49
		 * (vcamd2-supply); cutting it during FBIOBLANK / ESD recovery
		 * cold-resets the STM touch IC out from under meizu_stm_fts.
		 */
		MDELAY(5);
		pmic_config_interface(0x1814, 0x00, 0x01, 0);
	}
}

static void lcm_set_util_funcs(const LCM_UTIL_FUNCS *util)
{
	memcpy(&lcm_util, util, sizeof(LCM_UTIL_FUNCS));
}

static void lcm_get_params(LCM_PARAMS *params)
{
	memset(params, 0, sizeof(LCM_PARAMS));

	params->type = LCM_TYPE_DSI;
	params->lcm_if = LCM_INTERFACE_DSI0;
	params->lcm_cmd_if = LCM_INTERFACE_DSI0;

	params->width = FRAME_WIDTH;
	params->height = FRAME_HEIGHT;

#if (LCM_DSI_CMD_MODE)
	params->dsi.mode = CMD_MODE;
#else
	params->dsi.mode = BURST_VDO_MODE;
#endif

	params->dsi.LANE_NUM = LCM_FOUR_LANE;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;

	params->dsi.intermediat_buffer_num = 0;
	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;
	params->dsi.word_count = FRAME_WIDTH * 3;
	params->dsi.packet_size = 256;

	params->dsi.vertical_sync_active = 13;
	params->dsi.vertical_backporch = 11;
	params->dsi.vertical_frontporch = 5;
	params->dsi.vertical_active_line = FRAME_HEIGHT;

	params->dsi.horizontal_sync_active = 14;
	params->dsi.horizontal_backporch = 18;
	params->dsi.horizontal_frontporch = 18;
	params->dsi.horizontal_active_pixel = FRAME_WIDTH;

	/* HS_TRAIL = 10, PLL_CLOCK = 465 MHz, SSC disabled. */
	params->dsi.HS_TRAIL = 10;
	params->dsi.PLL_CLOCK = 465;
	params->dsi.ssc_disable = 1;

	/* Disable TE-EINT ESD recovery loop: without dsi_te EINT in DTS,
	 * RECOVERY_BOOT (IDLE_MGR off) fails ESD 5x at t=3.6s and blanks d53g.
	 */
	params->dsi.esd_check_enable = 0;
	params->dsi.customization_esd_check_enable = 0;
}

static void lcm_init_power(void)
{
	lcm_print("%s\n", __func__);
}

static void lcm_resume_power(void)
{
	lcm_print("%s\n", __func__);
}

static void lcm_suspend_power(void)
{
	lcm_print("%s\n", __func__);
}

static void lcm_init(void)
{
	lcm_print("[LCM] %s\n", __func__);

	/* init table entry 10 leaves 0x53 at 0x20 (HBM off) */
	hbm_state = 0;

	lcm_power_switch(1);
	push_table(lcm_initialization_setting,
		   ARY_SIZE(lcm_initialization_setting), 1);

	/* restore backlight after init / ESD recovery; never leave AMOLED at 0 */
	lcm_setbacklight_cmdq(NULL,
			      last_brightness_level ? last_brightness_level : 180);
}

static void lcm_suspend(void)
{
	lcm_print("[LCM] %s\n", __func__);

	/* the rails go down below, so the panel loses 0x53 = 0xE0 (HBM on) */
	hbm_state = 0;

	push_table(lcm_suspend_setting, ARY_SIZE(lcm_suspend_setting), 1);
	lcm_power_switch(0);
}

static void lcm_resume(void)
{
	lcm_print("[LCM] %s\n", __func__);

	/* init table entry 10 leaves 0x53 at 0x20 (HBM off) */
	hbm_state = 0;

	/* Stock resume == power on + full init table + backlight.
	 * The selected LUT survives because entry 22 was patched in place.
	 */
	lcm_power_switch(1);
	push_table(lcm_initialization_setting,
		   ARY_SIZE(lcm_initialization_setting), 1);

	lcm_setbacklight_cmdq(NULL,
			      last_brightness_level ? last_brightness_level : 180);
}

static void lcm_update(unsigned int x, unsigned int y, unsigned int width,
		       unsigned int height)
{
	unsigned int x0 = x;
	unsigned int y0 = y;
	unsigned int x1 = x0 + width - 1;
	unsigned int y1 = y0 + height - 1;

	unsigned char x0_MSB = ((x0 >> 8) & 0xFF);
	unsigned char x0_LSB = (x0 & 0xFF);
	unsigned char x1_MSB = ((x1 >> 8) & 0xFF);
	unsigned char x1_LSB = (x1 & 0xFF);
	unsigned char y0_MSB = ((y0 >> 8) & 0xFF);
	unsigned char y0_LSB = (y0 & 0xFF);
	unsigned char y1_MSB = ((y1 >> 8) & 0xFF);
	unsigned char y1_LSB = (y1 & 0xFF);

	unsigned int data_array[16];

	data_array[0] = 0x00053902;
	data_array[1] = (x1_MSB << 24) | (x0_LSB << 16) | (x0_MSB << 8) | 0x2a;
	data_array[2] = (x1_LSB);
	dsi_set_cmdq(data_array, 3, 1);

	data_array[0] = 0x00053902;
	data_array[1] = (y1_MSB << 24) | (y0_LSB << 16) | (y0_MSB << 8) | 0x2b;
	data_array[2] = (y1_LSB);
	dsi_set_cmdq(data_array, 3, 1);

	data_array[0] = 0x002c3909;
	dsi_set_cmdq(data_array, 1, 0);
}

/* lcm_compare_id @ 0xffffffc00052389c is `return 1;` - the panel has
 * no readable ID path in production builds.
 */
static unsigned int lcm_compare_id(void)
{
	return 1;
}

/* lcm_get_panel_id @ 0xffffffc0005238ac reads DCS 0xDA/0xDB/0xDC. */
static unsigned int lcm_get_panel_id(void)
{
	unsigned char buffer[4] = {0};
	unsigned int panel_id;

	read_reg_v2(0xDA, &buffer[0], 1);
	read_reg_v2(0xDB, &buffer[1], 1);
	read_reg_v2(0xDC, &buffer[2], 1);
	panel_id = (buffer[0] << 16) | (buffer[1] << 8) | buffer[2];
	lcm_print("get panel id :%x\n", panel_id);

	return panel_id;
}

/* lcm_get_lcd_density @ 0xffffffc0005238a4. */
static unsigned int lcm_get_lcd_density(void)
{
	return LCM_LCD_DENSITY;
}

/* lcm_set_hbm @ 0xffffffc000523ec4 - DCS 0x53: 0xE0 on, 0x20 off. */
static unsigned int lcm_set_hbm(unsigned int onoff)
{
	lcm_print("%s, onoff = %d\n", __func__, onoff);

	onoff = onoff ? 1 : 0;

	if (onoff)
		push_table_cmdq(NULL, sec_hbmon_1frm,
				ARY_SIZE(sec_hbmon_1frm), 1);
	else
		push_table_cmdq(NULL, sec_hbmoff_1frm,
				ARY_SIZE(sec_hbmoff_1frm), 1);

	hbm_state = onoff;

	return 0;
}

/*
 * lcm_set_lut @ 0xffffffc000523f34
 *   0 -> 0x40 (LUT off)   1 -> 0x4C (sRGB)
 *   2 -> 0x44 (AdobeRGB)  3 -> 0xA4 (Adaptive), default -> Adaptive
 * It pushes the matching 0x57 entry and patches
 * lcm_initialization_setting[22].para_list[0] so that re-init keeps it.
 */
static unsigned int lcm_set_lut(unsigned int val)
{
	struct LCM_setting_table *lut;
	unsigned char code;

	lcm_print("%s, val = %d\n", __func__, val);

	switch (val) {
	case 0:
		lut = sec_lut_off;
		code = LUT_OFF;
		break;
	case 1:
		lut = sec_lut_sRGB;
		code = LUT_SRGB;
		break;
	case 2:
		lut = sec_lut_AdobeRGB;
		code = LUT_ADOBE_RGB;
		break;
	case 3:
	default:
		lut = sec_lut_Adaptive;
		code = LUT_ADAPTIVE;
		break;
	}

	push_table_cmdq(NULL, lut, ARY_SIZE(sec_lut_off), 1);
	lcm_initialization_setting[LUT_CMD_INDEX].para_list[0] = code;
	lut_state = (val > 3) ? 3 : val;

	return 0;
}

/*
 * ACL (DCS 0x55). Not a stock entry point - the vendor table only ever left
 * it at 0x00 - but the parameter space is the documented 0x00..0x03 and the
 * command itself is already in the init table, so driving it costs one short
 * packet and cannot desynchronise the panel.
 *
 * INFERENCE: 0x00 = off, 0x01/0x02/0x03 = increasing ambient-contrast
 * strength; level 1 is the one Pro7Parts' default enable maps to.
 */
static unsigned int lcm_set_acl(unsigned int level)
{
	unsigned char code;

	if (level > 3)
		level = 3;

	switch (level) {
	case 0:
		code = ACL_OFF;
		break;
	case 1:
		code = ACL_LEVEL1;
		break;
	case 2:
		code = ACL_LEVEL2;
		break;
	default:
		code = ACL_LEVEL3;
		break;
	}

	lcm_print("%s, level = %d (0x%02x)\n", __func__, level, code);

	sec_acl_1frm[0].para_list[0] = code;
	push_table_cmdq(NULL, sec_acl_1frm, ARY_SIZE(sec_acl_1frm), 1);

	/* keeps ACL across lcm_resume() / ESD recovery, like the LUT above */
	lcm_patch_init_table(0x55, code);
	acl_state = level;

	return 0;
}

static int lcm_ioctl(LCM_DRV_IOCTL_CMD cmd, unsigned int data)
{
	switch ((unsigned int)cmd) {
	case LCM_DRV_IOCTL_SET_HBM:
		return (int)lcm_set_hbm(data);
	case LCM_DRV_IOCTL_SET_LUT:
		return (int)lcm_set_lut(data);
	case LCM_DRV_IOCTL_SET_ACL:
		return (int)lcm_set_acl(data);
	case LCM_DRV_IOCTL_GET_PANEL_ID:
		return (int)lcm_get_panel_id();
	case LCM_DRV_IOCTL_GET_LCD_DENSITY:
		return (int)lcm_get_lcd_density();
	case LCM_DRV_IOCTL_GET_HBM:
		return (int)hbm_state;
	case LCM_DRV_IOCTL_GET_ACL:
		return (int)acl_state;
	case LCM_DRV_IOCTL_GET_LUT:
		return (int)lut_state;
	default:
		break;
	}

	lcm_print("%s: unsupported cmd 0x%x\n", __func__, cmd);
	return -1;
}

LCM_DRIVER d53g_fhd_dsi_cmd_sec_lcm_drv = {
	.name = "d53g_fhd_dsi_cmd_sec",
	.set_util_funcs = lcm_set_util_funcs,
	.get_params = lcm_get_params,
	.init = lcm_init,
	.suspend = lcm_suspend,
	.resume = lcm_resume,
	.compare_id = lcm_compare_id,
	.init_power = lcm_init_power,
	.resume_power = lcm_resume_power,
	.suspend_power = lcm_suspend_power,
	.update = lcm_update,
	.set_backlight = lcm_setbacklight,
	.set_backlight_cmdq = lcm_setbacklight_cmdq,
	.ioctl = lcm_ioctl,
};
