/*
 * Copyright (C) 2017 Meizu Telecom Equipment Co., Ltd.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

/*
 * Meizu PRO 7 Standard (pro7s / M1792L, MT6757CD) rear AMOLED sub display.
 * Panel: 2.0" HVGA-class 240x536, RM67162 controller, DSI1, FOUR/TWO lane.
 *
 * Fully reversed from the stock Flyme 4.4.15 kernel (stock-boot-Image,
 * BASE_VA 0xffffffc000080000).  Structure and every command byte below
 * come from the stock image, not from a guessed datasheet sequence.
 *
 * Stock mapping (kallsyms + stock-boot-Image):
 *   lcm_driver_list[1]                 @ 0xffffffc00127bab8 (+8)
 *   rm67162_hvga_vdo_m1791_lcm_drv     @ 0xffffffc00127d180
 *   lcm_set_util_funcs                 @ 0xffffffc000524438
 *   lcm_get_params                     @ 0xffffffc000524374
 *   lcm_init                           @ 0xffffffc0005245a8
 *   lcm_suspend                        @ 0xffffffc000524724
 *   lcm_resume                         @ 0xffffffc0005246f8
 *   lcm_update                         @ 0xffffffc000524264
 *   lcm_compare_id                     @ 0xffffffc000524154  (return 1)
 *   lcm_setbacklight                   @ 0xffffffc000524528
 *   lcm_setbacklight_cmdq              @ 0xffffffc0005241f4
 *   lcm_get_sub_lcd_density            @ 0xffffffc00052415c  (320)
 *   lcm_get_sub_panel_id               @ 0xffffffc000524164  (DCS 0xDA/0xDB)
 *   rm67162 init table                 @ 0xffffffc00127cac0  (19 entries)
 *   rm67162 suspend table              @ 0xffffffc00127d018  (5 entries)
 *   rm67162 backlight table            @ 0xffffffc00127ca30  (0x51 + END)
 *
 * Probed as the external/secondary display:
 *   dmesg: "[EXTD]:disp_lcm_probe SUCCESS. lcm name:rm67162_hvga_vdo_m1791"
 *   DTB:   atag,videolfb-lcmname = "d53g_fhd_dsi_cmd_sec rm67162_hvga_vdo_m1791"
 *   sysfs: /sys/class/leds/sub-backlight (DTB led@7, "mediatek,sub-backlight")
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
#define lcm_print(fmt, args...)	dprintf(CRITICAL, "[LCM:RM67162]"fmt, ##args)
#else
#define lcm_print(fmt, args...)	pr_info("[LCM:RM67162]"fmt, ##args)
#endif

#define FRAME_WIDTH		(240)
#define FRAME_HEIGHT		(536)

/* Dsi.physical_width = 20 mm, dsi.physical_height = 42 mm. */
#define PHYSICAL_WIDTH		(20)
#define PHYSICAL_HEIGHT		(42)

/* lcm_get_sub_lcd_density @ 0xffffffc00052415c returns 320. */
#define SUB_LCD_DENSITY		(320)

/* Backlight is clamped to 10..255 before being sent (DCS 0x51). */
#define SUB_BL_MIN_LEVEL	10
#define SUB_BL_MAX_LEVEL	255

#define REGFLAG_PORT_SWAP	0xFFFA
#define REGFLAG_DELAY		0xFFFC
#define REGFLAG_END_OF_TABLE	0xFFFD

/* Meizu-private ioctl codes - this kernel's LCM_DRIVER has no
 * get_sub_lcd_density/get_sub_panel_id slots.
 *
 * The 0x2xx codes are the driver's original ones; 0x3xx is the group reachable
 * from /sys/class/meizu/sub_lcm (mirrored in
 * video/mt6757/videox/disp_lcm.h, keep the two in sync).
 */
#define LCM_DRV_IOCTL_GET_LCD_DENSITY	0x200
#define LCM_DRV_IOCTL_GET_PANEL_ID	0x201

#define LCM_SUB_IOCTL_SET_HBM		0x300
#define LCM_SUB_IOCTL_SET_AOD		0x301
#define LCM_SUB_IOCTL_GET_PANEL_ID	0x302
#define LCM_SUB_IOCTL_GET_HBM		0x303

/* Stock gates the sub-panel power/reset sequence on get_hw_version()
 * (VA 0xffffffc0007e8244, Meizu /proc/hw_version helper): the M1792L value
 * (20) additionally programs PMIC 0x1A5C / 0x1732 / 0x1730.  That helper is
 * not part of this tree yet, so it is referenced weakly and the M1792L path
 * is assumed when it is absent.  TODO: bind to the real hw-version driver.
 */
#define MEIZU_HW_VERSION_M1792L	20

extern int get_hw_version(void) __attribute__((weak));

static int sub_lcd_hw_version(void)
{
	if (get_hw_version)
		return get_hw_version();

	return MEIZU_HW_VERSION_M1792L;
}

static LCM_UTIL_FUNCS lcm_util = {0};

#define SET_RESET_PIN(v)		(lcm_util.set_reset_pin((v)))
#define MDELAY(n)			(lcm_util.mdelay(n))

#define set_gpio_lcd_enp(v)		(lcm_util.set_gpio_lcd_enp_bias((v)))
#define set_lcd_power_seq(v)		(lcm_util.set_lcd_power_seq ? \
					 lcm_util.set_lcd_power_seq((v)) : \
					 set_gpio_lcd_enp((v)))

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

/* rm67162 init table, stock VA 0xffffffc00127cac0, 19 entries.
 * 0xFE is the RM67162 page/command-set selector.
 */
static struct LCM_setting_table lcm_initialization_setting[] = {
	{0xFE, 1, {0x04} },
	{0x6A, 1, {0x00} },
	{0xFE, 1, {0x05} },
	{0x05, 1, {0x00} },
	{0xFE, 1, {0x07} },
	{0x07, 1, {0x4F} },
	{0xFE, 1, {0x01} },
	{0x2A, 1, {0x02} },
	{0x2B, 1, {0x73} },
	{0xFE, 1, {0x0A} },
	{0x29, 1, {0x10} },
	{0xFE, 1, {0x00} },
	/* TE on */
	{0x35, 1, {0x00} },
	{0x51, 1, {0x00} },
	{0x53, 1, {0x20} },
	/* sleep out */
	{0x11, 0, {} },
	{REGFLAG_DELAY, 121, {} },
	/* display on */
	{0x29, 0, {} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

/* rm67162 suspend table, stock VA 0xffffffc00127d018, 5 entries. */
static struct LCM_setting_table lcm_suspend_setting[] = {
	{0xFE, 1, {0x00} },
	/* display off */
	{0x28, 0, {} },
	/* sleep in */
	{0x10, 0, {} },
	{REGFLAG_DELAY, 121, {} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

/* Stock VA 0xffffffc00127ca30 - lcm_setbacklight() patches
 * para_list[0] with the clamped level before pushing.
 */
static struct LCM_setting_table lcm_backlight_level_setting[] = {
	{0xFE, 1, {0x00} },
	{0x51, 1, {0x00} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

/* Sub backlight state - stock VA 0xffffffc0015c0df8. */
static unsigned int sub_last_brightness_level;

/* Hw revision copy - stock VA 0xffffffc0015c0dfc. */
static unsigned int sub_lcd_hw_version_cache;

/* DCS 0x53 shadow. The init table always programs 0x20 (HBM off), so this is
 * reset wherever the panel replays the init table (lcm_init/lcm_suspend).
 */
static unsigned int sub_hbm_state;

/* 0x53 HBM, page 0 - the init table and lcm_setbacklight() both select page 0
 * with 0xFE first, so the same is done here instead of trusting the page a
 * previous command left behind.
 */
static struct LCM_setting_table sub_hbm_setting[] = {
	{0xFE, 1, {0x00} },
	{0x53, 1, {0x20} },
	{REGFLAG_END_OF_TABLE, 0, {} }
};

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

static void lcm_set_util_funcs(const LCM_UTIL_FUNCS *util)
{
	memcpy(&lcm_util, util, sizeof(LCM_UTIL_FUNCS));
}

static void lcm_get_params(LCM_PARAMS *params)
{
	memset(params, 0, sizeof(LCM_PARAMS));

	params->type = LCM_TYPE_DSI;
	/* The rear panel hangs on DSI1 (lcm_if = lcm_cmd_if = 2). */
	params->lcm_if = LCM_INTERFACE_DSI1;
	params->lcm_cmd_if = LCM_INTERFACE_DSI1;

	params->width = FRAME_WIDTH;
	params->height = FRAME_HEIGHT;

	/* Stock leaves dsi.mode at 0 (CMD_MODE) for this panel even
	 * though the driver name says "vdo"; ext_disp drives it accordingly.
	 */
	params->dsi.mode = CMD_MODE;

	/* Stock rm67162::lcm_get_params @ 0xffffffc000524410 stores 1 (LCM_ONE_LANE) */
	params->dsi.LANE_NUM = LCM_ONE_LANE;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;

	params->dsi.intermediat_buffer_num = 0;
	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;
	params->dsi.word_count = FRAME_WIDTH * 3;
	params->dsi.packet_size = 256;

	params->dsi.vertical_sync_active = 4;
	params->dsi.vertical_backporch = 12;
	params->dsi.vertical_frontporch = 20;
	params->dsi.vertical_active_line = FRAME_HEIGHT;

	params->dsi.horizontal_sync_active = 20;
	params->dsi.horizontal_backporch = 40;
	params->dsi.horizontal_frontporch = 20;
	params->dsi.horizontal_active_pixel = FRAME_WIDTH;

	/* HS_TRAIL = 7, CLK_TRAIL = 6, DA_HS_EXIT = 20, PLL 200 MHz. */
	params->dsi.HS_TRAIL = 7;
	params->dsi.CLK_TRAIL = 6;
	params->dsi.DA_HS_EXIT = 20;
	params->dsi.PLL_CLOCK = 200;

	/* Stock rm67162::lcm_get_params @ 0xffffffc000524428 stores 1 */
	params->dsi.esd_check_enable = 1;
	params->dsi.customization_esd_check_enable = 0;

	params->physical_width = PHYSICAL_WIDTH;
	params->physical_height = PHYSICAL_HEIGHT;
}

/*
 * lcm_setbacklight @ 0xffffffc000524528
 *   level < 10 -> 10, level > 255 -> 255, then DCS 0x51 through the table.
 */
static void lcm_setbacklight(unsigned int level)
{
	unsigned char value;

	lcm_print("%s, sub lcd backlight: level = %d\n", __func__, level);

	if (level < SUB_BL_MIN_LEVEL)
		level = SUB_BL_MIN_LEVEL;
	if (level > SUB_BL_MAX_LEVEL)
		level = SUB_BL_MAX_LEVEL;

	value = (unsigned char)level;
	sub_last_brightness_level = level;

	lcm_backlight_level_setting[1].para_list[0] = value;
	push_table(lcm_backlight_level_setting,
		   ARY_SIZE(lcm_backlight_level_setting), 1);
}

/* lcm_setbacklight_cmdq @ 0xffffffc0005241f4 - no clamping here. */
static void lcm_setbacklight_cmdq(void *handle, unsigned int level)
{
	lcm_print("%s, sub lcd backlight: level = %d\n", __func__, level);

	sub_last_brightness_level = level;
	dsi_set_cmd_by_cmdq_v22(handle, 0x51, 1, &level, 1);
}

static void lcm_init_power(void)
{
	lcm_print("%s: sub lcd\n", __func__);
}

static void lcm_resume_power(void)
{
	lcm_print("%s: sub lcd\n", __func__);
}

static void lcm_suspend_power(void)
{
	lcm_print("%s: sub lcd suspend\n", __func__);
}

/*
 * lcm_init @ 0xffffffc0005245a8
 *   hw = get_hw_version();
 *   printk("sub lcd")
 *   enable rail; if hw != 20 { ... } else { PMIC 0x1A5C[11:8]=0x0C,
 *                                            0x1732[0]=1, 0x1730[0]=1 }
 *   mdelay(11); reset low; mdelay(2); reset high; mdelay(11);
 *   "set te pin"; push init table (19); restore backlight.
 */
static void lcm_init(void)
{
	sub_lcd_hw_version_cache = sub_lcd_hw_version();

	lcm_print("%s: sub lcd (hw=%d)\n", __func__, sub_lcd_hw_version_cache);
	lcm_print("%s sub lcd enable = %d\n", __func__, 1);

	set_lcd_power_seq(1);

	if (sub_lcd_hw_version_cache == MEIZU_HW_VERSION_M1792L) {
		pmic_config_interface(0x1A5C, 0x0C, 0x0F, 8);
		pmic_config_interface(0x1732, 0x01, 0x01, 0);
		pmic_config_interface(0x1730, 0x01, 0x01, 0);
	}

	MDELAY(11);
	SET_RESET_PIN(0);
	MDELAY(2);
	SET_RESET_PIN(1);
	MDELAY(11);

	lcm_print("%s: set te pin\n", __func__);
	if (lcm_util.set_te_pin)
		lcm_util.set_te_pin();

	/* init table entry 14 keeps 0x53 at 0x20 (HBM off) */
	sub_hbm_state = 0;

	push_table(lcm_initialization_setting,
		   ARY_SIZE(lcm_initialization_setting), 1);
	lcm_print("%s: init table pushed (19 cmds)\n", __func__);

	if (sub_last_brightness_level)
		lcm_setbacklight(sub_last_brightness_level);
}

/*
 * lcm_suspend @ 0xffffffc000524724
 *   push suspend table (5); reset low; mdelay(10);
 *   hw == 20: PMIC 0x1730[0]=0, 0x1732[0]=0; then rail off.
 */
static void lcm_suspend(void)
{
	sub_lcd_hw_version_cache = sub_lcd_hw_version();

	lcm_print("%s: sub lcd suspend\n", __func__);

	/* rails go down below, so the panel loses 0x53 = 0xE0 (HBM on) */
	sub_hbm_state = 0;

	push_table(lcm_suspend_setting, ARY_SIZE(lcm_suspend_setting), 1);

	lcm_print("%s sub lcd enable = %d \n", __func__, 0);

	SET_RESET_PIN(0);
	MDELAY(10);

	if (sub_lcd_hw_version_cache == MEIZU_HW_VERSION_M1792L) {
		pmic_config_interface(0x1730, 0x00, 0x01, 0);
		pmic_config_interface(0x1732, 0x00, 0x01, 0);
	}

	set_lcd_power_seq(0);
}

/* lcm_resume @ 0xffffffc0005246f8 is "lcm_init()" only. */
static void lcm_resume(void)
{
	lcm_print("%s: sub lcd\n", __func__);

	lcm_init();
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

/* lcm_compare_id @ 0xffffffc000524154 is `return 1;`. */
static unsigned int lcm_compare_id(void)
{
	return 1;
}

/* lcm_get_sub_panel_id @ 0xffffffc000524164 - DCS 0xDA / 0xDB. */
static unsigned int lcm_get_panel_id(void)
{
	unsigned char buffer[4] = {0};
	unsigned int panel_id;

	read_reg_v2(0xDA, &buffer[0], 1);
	read_reg_v2(0xDB, &buffer[1], 1);
	panel_id = (buffer[0] << 8) | buffer[1];
	lcm_print("get sub panel id: 0x%x\n", panel_id);

	return panel_id;
}

/* lcm_get_sub_lcd_density @ 0xffffffc00052415c returns 320. */
static unsigned int lcm_get_lcd_density(void)
{
	return SUB_LCD_DENSITY;
}

/*
 * Rear AMOLED high brightness mode. DCS 0x53 is already in the init table with
 * 0x20 (mode off); 0xE0 is the "HBM on" value the Samsung-family main panel
 * uses (d53g_fhd_dsi_cmd_sec.c). 0xFE = page 0 is sent first so the write does
 * not depend on the page a previous command left selected.
 *
 * the RM67162 is a Raydium AMOLED driver IC and no datasheet bit
 * map for 0x53 exists in this tree, so 0xE0 is only assumed to mean the same
 * thing it does on the main panel. Recovery is local and trivial: write 0
 * (0x20), or re-open /dev/subdisp_fb, which replays the init table.
 */
static unsigned int lcm_set_hbm(unsigned int onoff)
{
	lcm_print("%s, onoff = %d\n", __func__, onoff);

	onoff = onoff ? 1 : 0;

	sub_hbm_setting[1].para_list[0] = onoff ? 0xE0 : 0x20;
	push_table(sub_hbm_setting, ARY_SIZE(sub_hbm_setting), 1);

	sub_hbm_state = onoff;

	return 0;
}

/*
 * No AOD: MIPI DCS 0x39/0x38 is Idle Mode (reduced colour depth, power
 * saving), not an always-on-display mode, and the reversed 19-entry init table
 * carries no low-power/partial-display sequence at all. Sending 0x39 would
 * visibly degrade the rear panel until the next full lcm_init(), so the
 * request is refused instead of guessed at. 0 is an accepted no-op.
 */
static unsigned int lcm_set_aod(unsigned int onoff)
{
	lcm_print("%s, onoff = %d\n", __func__, onoff);

	if (!onoff)
		return 0;

	lcm_print("%s: no AOD sequence reversed for rm67162, refusing\n",
		  __func__);

	return -EOPNOTSUPP;
}

static int lcm_ioctl(LCM_DRV_IOCTL_CMD cmd, unsigned int data)
{
	switch ((unsigned int)cmd) {
	case LCM_DRV_IOCTL_GET_LCD_DENSITY:
		return (int)lcm_get_lcd_density();
	case LCM_DRV_IOCTL_GET_PANEL_ID:
	case LCM_SUB_IOCTL_GET_PANEL_ID:
		return (int)lcm_get_panel_id();
	case LCM_SUB_IOCTL_SET_HBM:
		return (int)lcm_set_hbm(data);
	case LCM_SUB_IOCTL_GET_HBM:
		return (int)sub_hbm_state;
	case LCM_SUB_IOCTL_SET_AOD:
		return (int)lcm_set_aod(data);
	default:
		break;
	}

	lcm_print("%s: unsupported cmd 0x%x\n", __func__, cmd);
	return -1;
}

LCM_DRIVER rm67162_hvga_vdo_m1791_lcm_drv = {
	.name = "rm67162_hvga_vdo_m1791",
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
