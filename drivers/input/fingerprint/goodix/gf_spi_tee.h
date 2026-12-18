/* Goodix's GF316M/GF318M/GF3118M/GF518M/GF5118M/GF516M/GF816M/GF3208/GF5216
 *  fingerprint sensor linux driver for TEE
 *
 * 2010 - 2015 Goodix Technology.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */


#ifndef __GF_SPI_TEE_H
#define __GF_SPI_TEE_H

#include <linux/types.h>
#include <linux/netlink.h>
#include <linux/cdev.h>
#include "mtk_spi.h"

/**************************debug******************************/
#define ERR_LOG  (0)
#define INFO_LOG (1)
#define DEBUG_LOG (2)


#define gf_debug(level, fmt, args...) do { \
			if (g_debug_level >= level) {\
				pr_warn("[gf] " fmt, ##args); \
			} \
		} while (0)

#define FUNC_ENTRY()  gf_debug(DEBUG_LOG, "%s, %d, enter\n", __func__, __LINE__)
#define FUNC_EXIT()  gf_debug(DEBUG_LOG, "%s, %d, exit\n", __func__, __LINE__)

/**********************IO Magic**********************/
#define GF_IOC_MAGIC	'g'

typedef enum gf_key_event {
	GF_KEY_NONE = 0,
	GF_KEY_HOME,
	GF_KEY_POWER,
	GF_KEY_MENU,
	GF_KEY_BACK,
	GF_KEY_CAPTURE,
	GF_KEY_UP,
	GF_KEY_DOWN,
	GF_KEY_RIGHT,
	GF_KEY_LEFT,
	GF_KEY_TAP,
	GF_KEY_HEAVY
} gf_key_event_t;

struct gf_key {
	enum gf_key_event key;
	uint32_t value;   /* key down = 1, key up = 0 */
};

enum gf_netlink_cmd {
	GF_NETLINK_TEST = 0,
	GF_NETLINK_IRQ = 1,
	GF_NETLINK_SCREEN_OFF,
	GF_NETLINK_SCREEN_ON
};

struct gf_ioc_transfer {
	u8 cmd;    /* spi read = 0, spi  write = 1 */
	u8 reserved;
	u16 addr;
	u32 len;
	u8 *buf;
};

struct gf_ioc_chip_info {
	u8 vendor_id;
	u8 mode;
	u8 operation;
	u8 reserved[5];
};

/*
 * Meizu PRO 7 (pro7s) stock HAL ioctl ABI.
 *
 * Decoded from libgf_hal.so and from the stock gf_ioctl() dispatcher,
 * the same as in the stock kernel. The values
 * are taken from it.
 */
#define GF_C_MODULE_INFO_LEN	13

struct gf_ioc_c_module_info {
	u8 vendor_id;
	u8 module_info[GF_C_MODULE_INFO_LEN - 1];
};

/*
 * The stock HAL sends _IOW('g', 14, 4) = 0x4004670e from
 * gf_hal_send_nav_event(). GF_IOC_FTM below is _IOR('g', 14, u8) =
 * 0x8001670e: only the _IOC direction bit differs, so both commands are
 * distinct 32-bit values and can be dispatched from the same switch().
 */
/* define commands */
#define GF_IOC_INIT			_IOR(GF_IOC_MAGIC, 0, u8)
#define GF_IOC_EXIT			_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET			_IO(GF_IOC_MAGIC, 2)

#define GF_IOC_ENABLE_IRQ		_IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ		_IO(GF_IOC_MAGIC, 4)

#define GF_IOC_ENABLE_SPI_CLK		_IO(GF_IOC_MAGIC, 5)
#define GF_IOC_DISABLE_SPI_CLK		_IO(GF_IOC_MAGIC, 6)

#define GF_IOC_ENABLE_POWER		_IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER		_IO(GF_IOC_MAGIC, 8)

#define GF_IOC_INPUT_KEY_EVENT		_IOW(GF_IOC_MAGIC, 9, struct gf_key)

/* fp sensor has change to sleep mode while screen off */
#define GF_IOC_ENTER_SLEEP_MODE		_IO(GF_IOC_MAGIC, 10)
#define GF_IOC_GET_FW_INFO		_IOR(GF_IOC_MAGIC, 11, u8)
#define GF_IOC_REMOVE		_IO(GF_IOC_MAGIC, 12)
#define GF_IOC_CHIP_INFO	_IOR(GF_IOC_MAGIC, 13, struct gf_ioc_chip_info)
/*goodix SMT*/
#define GF_IOC_FTM		_IOR(GF_IOC_MAGIC, 14, u8)

/*
 * Stock nav event = _IOW('g', 14, 4) = 0x4004670e, sent from
 * gf_hal_send_nav_event(). Same _IOC nr as GF_IOC_FTM above, but a
 * different direction bit, i.e. a different command value.
 */
#define GF_IOC_NAV_EVENT	_IOW(GF_IOC_MAGIC, 14, u32)

/* Stock C-module info = _IOW('g', 18, 13) = 0x400d6712. */
#define GF_IOC_GET_C_MODULE_INFO	_IOW(GF_IOC_MAGIC, 18, \
				     struct gf_ioc_c_module_info)

/*
 * Nav event values accepted by the stock gf_nav_event handler; it
 * rejects anything outside 1..10 and swallows 1/2 (finger up/down).
 * Keycodes are the exact ones the stock jump table emits.
 */
#define GF_NAV_FINGER_UP	1
#define GF_NAV_FINGER_DOWN	2
#define GF_NAV_UP		3
#define GF_NAV_DOWN		4
#define GF_NAV_LEFT		5
#define GF_NAV_RIGHT		6
#define GF_NAV_CLICK		7
#define GF_NAV_CHAT		8
#define GF_NAV_SEARCH		9
#define GF_NAV_VOICE		10

#define GF_NAV_CLICK_KEY	114	/* KEY_VOLUMEDOWN slot, remapped by fp-keys.kl */
#define GF_NAV_CHAT_KEY		216	/* KEY_CHAT */
#define GF_NAV_SEARCH_KEY	217	/* KEY_SEARCH */
#define GF_NAV_VOICE_KEY	115	/* KEY_VOLUMEUP slot, remapped by fp-keys.kl */

/*
 * Stock gf_key.key ids used by GF_IOC_INPUT_KEY_EVENT. These are
 * hard-coded numbers in the stock HAL/dispatcher and do NOT follow the
 * gf_key_event enum above (there, 1 is GF_KEY_HOME; on this board 1 is the
 * mBack tap that stock reports as KEY_BACK).
 */
#define GF_KEY_ID_BACK		1	/* -> KEY_BACK (158) */
#define GF_KEY_ID_POWER		2	/* -> KEY_POWER (116) */
#define GF_KEY_ID_CAMERA	5	/* -> KEY_CAMERA (212) */
#define GF_KEY_ID_F24		6	/* -> KEY_F24 (194) */


/* for SPI REE transfer */
#define GF_IOC_TRANSFER_CMD		_IOWR(GF_IOC_MAGIC, 15, struct gf_ioc_transfer)
#define  GF_IOC_MAXNR    16  /* THIS MACRO IS NOT USED NOW... */

struct gf_device {
	dev_t devno;
	struct cdev cdev;
	struct device *device;
	struct class *class;
	struct spi_device *spi;
	int device_count;
	struct mt_chip_conf spi_mcc;

	spinlock_t spi_lock;
	struct list_head device_entry;

	struct input_dev *input;

	u8 *spi_buffer;  /* only used for SPI transfer internal */
	struct mutex buf_lock;
	u8 buf_status;

	/* for netlink use */
	struct sock *nl_sk;

#ifdef CONFIG_HAS_EARLYSUSPEND
	struct early_suspend early_suspend;
#else
	struct notifier_block notifier;
#endif

	u8 probe_finish;
	u8 irq_count;

	/* bit24-bit32 of signal count */
	/* bit16-bit23 of event type, 1: key down; 2: key up; 3: fp data ready; 4: home key */
	/* bit0-bit15 of event type, buffer status register */
	u32 event_type;
	u8 sig_count;
	u8 is_sleep_mode;
	u8 system_status;

	u32 cs_gpio;
	u32 reset_gpio;
	u32 irq_gpio;
	u32 irq_num;
	u8  need_update;
	u32 irq;

#ifdef CONFIG_OF
	struct pinctrl *pinctrl_gpios;
	struct pinctrl_state *pins_default;
	struct pinctrl_state *pins_miso_spi, *pins_miso_pullhigh, *pins_miso_pulllow;
	struct pinctrl_state *pins_reset_high, *pins_reset_low;
#endif

	struct regulator *fp_pwr;
};

#ifndef CONFIG_GOODIX_SENSOR_TYPE
#define CONFIG_GOODIX_SENSOR_TYPE "GF5216"
#endif

/**************************REE SPI******************************/

#ifndef SUPPORT_REE_SPI
#define SUPPORT_REE_SPI
#endif

#ifdef SUPPORT_REE_SPI

#define HIGH_SPEED 6
#define LOW_SPEED  1

#define ERR_NO_SENSOR    111
#define ERR_FW_DESTROY   112
#define ERR_PREPARE_FAIL 113

/**********************function defination**********************/
void gf_spi_setup_conf_ree(struct gf_device *gf_dev, u32 speed, enum spi_transfer_mode mode);
int gf_spi_read_bytes_ree(struct gf_device *gf_dev, u16 addr, u32 data_len, u8 *rx_buf);
int gf_spi_write_bytes_ree(struct gf_device *gf_dev, u16 addr, u32 data_len, u8 *tx_buf);
int gf_spi_read_byte_ree(struct gf_device *gf_dev, u16 addr, u8 *value);
int gf_spi_write_byte_ree(struct gf_device *gf_dev, u16 addr, u8 value);

#endif

#endif	/* __GF_SPI_TEE_H */
