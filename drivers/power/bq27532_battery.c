/*
 * TI BQ27532 fuel gauge driver for Meizu PRO 7 (pro7s / M1792L, MT6757CD).
 *
 * The driver was reconstructed from the live stock Flyme kernel:
 *   - symbol map: kallsyms.txt
 *   - image:      pro7s-stock-dump-20261130/stock-boot-Image (BASE_VA 0xffffffc000080000)
 *   - devicetree: pro7s-stock-dump-20261130/stock-boot-dtb.dts
 *
 * Hardware (FACT, from the decompiled stock DTB):
 *   i2c@1100f000 (controller "id = <3>", reg 0x11011000) -> bus 3, 100 kHz,
 *   node "bq27532@55", compatible = "mediatek,bq27532", reg = <0x55>.
 *   The INT pin is described by a separate node:
 *     fuelgauge-intr { compatible = "ti,bq27532_int-eint";
 *                      bq27532_int_gpio = <0x05>; };
 *
 * Every register number below was read out of the stock binary, not invented;
 * wherever the meaning is a reconstruction instead of an observation it is
 * marked INFERENCE / TODO.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/jiffies.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/err.h>
#include <linux/kernel.h>

#include <mt-plat/mtk_rtc.h>
#if IS_ENABLED(CONFIG_MTK_SMART_BATTERY)
#include <mt-plat/charger_type.h>
#endif

#define BQ27532_DRV_VERSION	"1.0.0-re (pro7s RE 20261130)"

/*
 * BQ27532 command registers, as used by the stock driver through
 * i2c_smbus_read_word_data()/i2c_smbus_write_word_data().
 * The stock symbol that issues the read is named in every line.
 */
#define BQ27532_REG_CONTROL	0x00	/* is_device_existed, sub-control access */
#define BQ27532_REG_TEMP	0x06	/* read_temperature: 0.1 K, /10 - 273 */
#define BQ27532_REG_VOLTAGE	0x08	/* battery_voltage: mV            */
#define BQ27532_REG_FLAGS	0x0A	/* read_health: Flags()           */
#define BQ27532_REG_REM_CAP	0x10	/* remain_capacity: mAh           */
#define BQ27532_REG_FULL_CAP	0x12	/* read_fullchargecapacity: mAh   */
#define BQ27532_REG_CURRENT	0x14	/* battery_current (average): mA  */
#define BQ27532_REG_INT_TEMP	0x16	/* read_int_temperature: 0.1 K    */
#define BQ27532_REG_RES_SCALE	0x18	/* read_res_scale                 */
#define BQ27532_REG_CYCLES	0x1E	/* read_cyct: cycle count         */
#define BQ27532_REG_SOC		0x20	/* read_soc: percent (1..100)     */
#define BQ27532_REG_CURRENT_NOW	0x22	/* battery_current_now: mA       */
#define BQ27532_REG_FINE_Q_PASS	0x24	/* poll(): "fineqpass" dump field  */
#define BQ27532_REG_DOD0	0x66	/* read_dod0                      */
#define BQ27532_REG_REM_CAP_UF	0x6C	/* poll(): "remainingCapacityUnfiltered" */
#define BQ27532_REG_FULL_CAP_UF	0x70	/* poll(): "fullChargeCapacityUnfiltered" */
#define BQ27532_REG_TRUE_SOC	0x74	/* read_truesoc                  */

/* Control() sub-commands written as a 16 bit word to BQ27532_REG_CONTROL. */
#define BQ27532_CTRL_STATUS	0x0000	/* check_seal_state() reads this */
#define BQ27532_CTRL_TRUESOC_A	0x0047	/* sync_truesoc(), first step  */
#define BQ27532_CTRL_TRUESOC_B	0x001E	/* sync_truesoc(), second step */

/*
 * CONTROL_STATUS() bit fields used by check_seal_state() (masks 0x6000,
 * 0x2000 taken from the disassembly, meaning per TI CONTROL_STATUS layout).
 */
#define BQ27532_STATUS_FAS	0x2000	/* full access (unsealed) */
#define BQ27532_STATUS_SS	0x4000	/* sealed                 */

/* Flags() bits mapped by read_health(). masks 0x2 and 0x8000. */
#define BQ27532_FLAG_SOCF	BIT(1)
#define BQ27532_FLAG_OVERHEAT	BIT(15)

/* Fallback values returned by the stock driver when the gauge is silent. */
#define BQ27532_DEFAULT_VOLTAGE_UV	3800000	/* 0x39fbc0 */
#define BQ27532_DEFAULT_CURRENT_UA	1000000	/* 0x0f4240 */
#define BQ27532_DEFAULT_TEMP_C		25	/* 25 *C    */
#define BQ27532_DEFAULT_SOC_PCT		19	/* w1 = 19  */
#define BQ27532_INVALID_READ		(-EINVAL)

#define BQ27532_RETRY			5
#define BQ27532_RETRY_MS		50
#define BQ27532_TEMP_RETRY		4
#define BQ27532_TEMP_RETRY_MS		5
#define BQ27532_TEMP_MIN_C		(-21)	/* Temp + 21 <= 82 */
#define BQ27532_TEMP_MAX_C		61
#define BQ27532_TEMP_SYNC_DELTA		4	/* |temp - last| > 4 */
#define BQ27532_TEMP_SYNC_BELOW		24	/* Temp <= 24        */
#define BQ27532_TEMP_RTC_OFFSET		0x40	/* Value +- 0x40     */
#define BQ27532_TEMP_INVALID		(-100)	/* Sentinel          */
#define BQ27532_SOC_SYNC_DELTA		9	/* |soc - truesoc| > 9 */

/* Polling periods, FACT from bq27532_battery_poll(). */
#define BQ27532_POLL_CRITICAL_MS	500	/* soc <= 1  */
#define BQ27532_POLL_LOW_MS		1250	/* soc <= 14 */
#define BQ27532_POLL_MID_MS		2500	/* soc < 20  */
#define BQ27532_POLL_NORMAL_MS		5000

struct bq27532_chip {
	struct i2c_client *client;
	struct mutex lock;		/* guards the I2C bus, mutex name
					 * "&di->bat_i2c_access" */
	struct power_supply *battery;
	struct power_supply_desc battery_desc;
	struct delayed_work fg_work;
	int irq;
	bool dev_exists;		/* Info->flag @ +0x2c8 */
	int temperature;		/* *C,  info + 0x290 */
	int vbat_uv;			/* uV,  info + 0x298 */
	int ibat_ua;			/* uA,  info + 0x29c */
	int soc;			/* %,   info + 0x2a0 */
	int last_temp;			/* *C,  info + 0x100 */
	int debug_soc;			/* -1 = follow the gauge */
};

/* The stock driver is a single-instance driver built on a global pointer. */
static struct bq27532_chip *g_bq27532;

/* ------------------------------------------------------------------------- */
/* register access                                                           */
/* ------------------------------------------------------------------------- */

/*
 * Stock bq27532_read_word() locks the driver mutex, retries the transfer
 * 5 times with a 50 ms pause and logs "%s read i2c fail:reg = 0x%x".
 */
static int bq27532_read_word(struct bq27532_chip *chip, u8 reg)
{
	int ret = BQ27532_INVALID_READ;
	int i;

	mutex_lock(&chip->lock);
	for (i = 0; i < BQ27532_RETRY; i++) {
		ret = i2c_smbus_read_word_data(chip->client, reg);
		if (ret >= 0)
			break;
		dev_err(&chip->client->dev,
			"bq27532: read i2c fail: reg = 0x%x, ret = %d\n",
			reg, ret);
		msleep(BQ27532_RETRY_MS);
	}
	mutex_unlock(&chip->lock);

	return ret;
}

static int bq27532_write_word(struct bq27532_chip *chip, u8 reg, u16 value)
{
	int ret = BQ27532_INVALID_READ;
	int i;

	mutex_lock(&chip->lock);
	for (i = 0; i < BQ27532_RETRY; i++) {
		ret = i2c_smbus_write_word_data(chip->client, reg, value);
		if (!ret)
			break;
		dev_err(&chip->client->dev,
			"bq27532: write i2c fail: reg = 0x%x, ret = %d\n",
			reg, ret);
		msleep(BQ27532_RETRY_MS);
	}
	mutex_unlock(&chip->lock);

	return ret;
}

/*
 * __bq27532_read_subctrl_reg() - write the sub-command word to
 * Control(), wait ~10 bus cycles, then read Control() back. Two attempts.
 */
static int bq27532_read_subctrl(struct bq27532_chip *chip, u16 subcmd)
{
	int ret = BQ27532_INVALID_READ;
	int i, j;

	mutex_lock(&chip->lock);
	for (i = 0; i < 2; i++) {
		udelay(200);
		ret = i2c_smbus_write_word_data(chip->client,
						BQ27532_REG_CONTROL, subcmd);
		if (!ret) {
			for (j = 0; j < 10; j++)
				udelay(100);
			ret = i2c_smbus_read_word_data(chip->client,
						       BQ27532_REG_CONTROL);
			if (ret >= 0)
				break;
		}
	}
	mutex_unlock(&chip->lock);

	return ret;
}

static int bq27532_write_subctrl(struct bq27532_chip *chip, u16 subcmd)
{
	return bq27532_write_word(chip, BQ27532_REG_CONTROL, subcmd);
}

/*
 * __bq27532_read_block()/__bq27532_write_block() - raw I2C block access
 * used by the stock bqfs/CFG-update engine, 3 attempts with 5 ms pauses.
 * The engine itself is not reconstructed (see pro7s_power_re.md).
 */
int bq27532_read_block(u8 cmd, u8 *buf, u8 len)
{
	struct i2c_msg msg[2];
	u8 reg = cmd;
	int ret;
	int i;

	if (!g_bq27532)
		return BQ27532_INVALID_READ;

	msg[0].addr = g_bq27532->client->addr;
	msg[0].flags = 0;
	msg[0].len = 1;
	msg[0].buf = &reg;
	msg[1].addr = g_bq27532->client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].len = len;
	msg[1].buf = buf;

	mutex_lock(&g_bq27532->lock);
	for (i = 0; i < 3; i++) {
		ret = i2c_transfer(g_bq27532->client->adapter, msg, 2);
		if (ret >= 0) {
			ret = 0;
			break;
		}
		msleep(5);
	}
	mutex_unlock(&g_bq27532->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(bq27532_read_block);

int bq27532_write_block(u8 cmd, u8 *buf, u8 len)
{
	struct i2c_msg msg;
	u8 *data;
	int ret;
	int i;

	if (!g_bq27532)
		return BQ27532_INVALID_READ;

	data = kmalloc(len + 1, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data[0] = cmd;
	memcpy(&data[1], buf, len);

	msg.addr = g_bq27532->client->addr;
	msg.flags = 0;
	msg.len = len + 1;
	msg.buf = data;

	mutex_lock(&g_bq27532->lock);
	for (i = 0; i < 3; i++) {
		ret = i2c_transfer(g_bq27532->client->adapter, &msg, 1);
		if (ret >= 0) {
			ret = 0;
			break;
		}
		msleep(5);
	}
	mutex_unlock(&g_bq27532->lock);

	kfree(data);

	return ret;
}
EXPORT_SYMBOL_GPL(bq27532_write_block);

/* ------------------------------------------------------------------------- */
/* measurements                                                              */
/* ------------------------------------------------------------------------- */

/*
 * Stock returns -EINVAL when the chip was not detected, 0/1 otherwise
 * (bit test of the inverted read result). Exported for the MTK charge path.
 */
int bq27532_is_device_existed(void)
{
	if (!g_bq27532)
		return -1;

	return g_bq27532->dev_exists ? 1 : 0;
}
EXPORT_SYMBOL_GPL(bq27532_is_device_existed);

/* Reg 0x08 in mV, scaled by 1000; 3.8 V fallback on any error. */
int bq27532_battery_voltage(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return BQ27532_DEFAULT_VOLTAGE_UV;
	if (g_bq27532->debug_soc >= 0)
		return g_bq27532->vbat_uv;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_VOLTAGE);
	if (ret < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading voltage\n");
		return BQ27532_DEFAULT_VOLTAGE_UV;
	}

	return ret * 1000;
}
EXPORT_SYMBOL_GPL(bq27532_battery_voltage);

/*
 * Reg 0x14 (average current) and reg 0x22 (instantaneous current),
 * signed 16 bit mA scaled by 1000; 1 A fallback when the gauge is absent.
 */
int bq27532_battery_current(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return BQ27532_DEFAULT_CURRENT_UA;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_CURRENT);
	if (ret < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading current\n");
		return ret;
	}

	return (s16)ret * 1000;
}
EXPORT_SYMBOL_GPL(bq27532_battery_current);

int bq27532_battery_current_now(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return BQ27532_DEFAULT_CURRENT_UA;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_CURRENT_NOW);
	if (ret < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading current\n");
		return ret;
	}

	return (s16)ret * 1000;
}
EXPORT_SYMBOL_GPL(bq27532_battery_current_now);

/* Reg 0x20, accepted only inside 1..100, five attempts, 19 % fallback. */
int bq27532_battery_read_soc(void)
{
	struct bq27532_chip *chip = g_bq27532;
	int ret;
	int i;

	if (!chip)
		return BQ27532_DEFAULT_SOC_PCT;
	if (chip->debug_soc >= 0)
		return chip->debug_soc;
	if (!chip->dev_exists)
		return BQ27532_DEFAULT_SOC_PCT;

	for (i = 0; i < BQ27532_RETRY; i++) {
		ret = bq27532_read_word(chip, BQ27532_REG_SOC);
		if (ret == 0) {
			/* Gauge reports 0 -> report 1 only above 3.3 V */
			return (chip->vbat_uv > 3300000) ? 1 : 0;
		}
		if (ret >= 1 && ret <= 100)
			return ret;
		dev_err(&chip->client->dev,
			"bq27532: error reading relative State-of-Charge\n");
	}

	return BQ27532_DEFAULT_SOC_PCT;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_soc);

/* Reg 0x74, "TrueSOC". */
int bq27532_battery_read_truesoc(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return BQ27532_INVALID_READ;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_TRUE_SOC);
	if (ret < 0)
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading Truesoc\n");

	return ret;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_truesoc);

/* Reg 0x1E, reported without any scaling. */
int bq27532_battery_read_cyct(void)
{
	int ret;

	if (!g_bq27532)
		return BQ27532_INVALID_READ;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_CYCLES);
	if (ret < 0)
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading cycle count total\n");

	return ret;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_cyct);

/*
 * Reg 0x0A. bit1 -> HEALTH_DEAD, bit15 -> HEALTH_OVERHEAT, else GOOD.
 * This is exactly what the stock disassembly computes (tbz #1 / and 0x8000).
 */
int bq27532_battery_read_health(void)
{
	int flags;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return POWER_SUPPLY_HEALTH_UNKNOWN;

	flags = bq27532_read_word(g_bq27532, BQ27532_REG_FLAGS);
	if (flags < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading flag register:%d\n", flags);
		return flags;
	}
	if (flags & BQ27532_FLAG_SOCF)
		return POWER_SUPPLY_HEALTH_DEAD;

	return (flags & BQ27532_FLAG_OVERHEAT) ? POWER_SUPPLY_HEALTH_OVERHEAT :
						  POWER_SUPPLY_HEALTH_GOOD;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_health);

/* Reg 0x18. */
int bq27532_battery_read_res_scale(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return -1;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_RES_SCALE);
	if (ret < 0)
		dev_err(&g_bq27532->client->dev,
			"bq27532: Read Res Scale failed\n");

	return ret;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_res_scale);

/* Reg 0x10 (signed), reg 0x12. */
int bq27532_battery_remain_capacity(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return 0;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_REM_CAP);
	if (ret < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading remain capacity\n");
		return ret;
	}

	return (s16)ret;
}
EXPORT_SYMBOL_GPL(bq27532_battery_remain_capacity);

int bq27532_battery_read_fullchargecapacity(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return 0;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_FULL_CAP);
	if (ret < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading full charge capacity\n");
		return ret;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_fullchargecapacity);

/* Reg 0x66, used only for the "dump battery_status" log. */
int bq27532_battery_read_dod0(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return BQ27532_INVALID_READ;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_DOD0);
	if (ret < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: Read dod register failed\n");
		return ret;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_dod0);

/*
 * Third() sequence of bq27532_sync_truesoc(): Control(0x0047),
 * 10 ms pause, Control(0x001E). Forced by the stock driver at startup and
 * whenever |soc - truesoc| > 9 or the battery temperature jumps.
 * INFERENCE: the two sub-commands make the gauge reload SOC from its true-SOC
 * model; the exact TI names are not printed by the stock binary.
 */
void bq27532_sync_truesoc(void)
{
	if (!g_bq27532 || !g_bq27532->dev_exists)
		return;

	bq27532_write_subctrl(g_bq27532, BQ27532_CTRL_TRUESOC_A);
	msleep(10);
	bq27532_write_subctrl(g_bq27532, BQ27532_CTRL_TRUESOC_B);
	dev_dbg(&g_bq27532->client->dev,
		"bq27532: soc sync to truesoc\n");
}
EXPORT_SYMBOL_GPL(bq27532_sync_truesoc);

/*
 * Read Control() and decode CONTROL_STATUS into
 *   1 = nothing sealed, 2 = full access unsealed, 3 = sealed,
 *   negative = I2C error.
 */
int bq27532_check_seal_state(void)
{
	int status;

	if (!g_bq27532)
		return BQ27532_INVALID_READ;

	status = bq27532_read_subctrl(g_bq27532, BQ27532_CTRL_STATUS);
	if (status < 0)
		return status;
	if (!(status & (BQ27532_STATUS_FAS | BQ27532_STATUS_SS)))
		return 1;
	if (status & BQ27532_STATUS_FAS)
		return 2;

	return 3;
}
EXPORT_SYMBOL_GPL(bq27532_check_seal_state);

/*
 * Reg 0x06, value is 0.1 K, result = raw / 10 - 273, retried up to four
 * times while the value leaves the -21..61 *C window, then the Meizu
 * "temperature jump -> resync true SOC" heuristic is applied.
 * INFERENCE: the last temperature is kept in the RTC spare register with a
 * 0x40 offset, as the stock code does (get/set_rtc_spare_fg_value()).
 */
int bq27532_battery_read_temperature(void)
{
	struct bq27532_chip *chip = g_bq27532;
	int ret;
	int temp = BQ27532_DEFAULT_TEMP_C;
	int i;

	if (!chip || !chip->dev_exists)
		return BQ27532_DEFAULT_TEMP_C;

	for (i = 0; i < BQ27532_TEMP_RETRY; i++) {
		ret = bq27532_read_word(chip, BQ27532_REG_TEMP);
		if (ret < 0) {
			dev_err(&chip->client->dev,
				"bq27532: error reading temperature, return default temperature 25 oC\n");
			return BQ27532_DEFAULT_TEMP_C;
		}
		temp = (s16)ret / 10 - 273;
		if (temp >= BQ27532_TEMP_MIN_C && temp <= BQ27532_TEMP_MAX_C)
			break;
		dev_err(&chip->client->dev,
			"bq27532: temp read error %d, read again\n", temp);
		msleep(BQ27532_TEMP_RETRY_MS);
	}

	if (chip->last_temp == BQ27532_TEMP_INVALID) {
		chip->last_temp = get_rtc_spare_fg_value() -
				  BQ27532_TEMP_RTC_OFFSET;
		if (chip->last_temp == -BQ27532_TEMP_RTC_OFFSET) {
			chip->last_temp = BQ27532_DEFAULT_TEMP_C;
			set_rtc_spare_fg_value(chip->last_temp +
					       BQ27532_TEMP_RTC_OFFSET);
		}
	}

	if (abs(temp - chip->last_temp) > BQ27532_TEMP_SYNC_DELTA &&
	    temp <= BQ27532_TEMP_SYNC_BELOW) {
		dev_dbg(&chip->client->dev,
			"bq27532: temp = %d last_temp=%d & soc sync to truesoc\n",
			temp, chip->last_temp);
		chip->last_temp = temp;
		set_rtc_spare_fg_value(temp + BQ27532_TEMP_RTC_OFFSET);
		bq27532_sync_truesoc();
	}

	return temp;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_temperature);

/* Same formula, reg 0x16. */
int bq27532_battery_read_int_temperature(void)
{
	int ret;

	if (!g_bq27532 || !g_bq27532->dev_exists)
		return BQ27532_DEFAULT_TEMP_C;

	ret = bq27532_read_word(g_bq27532, BQ27532_REG_INT_TEMP);
	if (ret < 0) {
		dev_err(&g_bq27532->client->dev,
			"bq27532: error reading temperature, return default temperature 25 oC\n");
		return BQ27532_DEFAULT_TEMP_C;
	}

	return (s16)ret / 10 - 273;
}
EXPORT_SYMBOL_GPL(bq27532_battery_read_int_temperature);

/* ------------------------------------------------------------------------- */
/* power_supply                                                              */
/* ------------------------------------------------------------------------- */

/*
 * Stock property table = { STATUS, HEALTH, PRESENT, TECHNOLOGY,
 * CAPACITY, MANUFACTURER, TEMP, VOLTAGE_NOW, CURRENT_NOW, batt_vol,
 * adjust_power }.
 * MANUFACTURER (the ATL / ATL-SW / GY cell vendor) is dropped here because it
 * is derived from fgauge_get_batid(), which this tree does not provide.
 */
static enum power_supply_property bq27532_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
};

static int bq27532_battery_get_property(struct power_supply *psy,
					enum power_supply_property psp,
					union power_supply_propval *val)
{
	struct bq27532_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		/*
		 * The stock driver asks the MTK charger layer whether a
		 * charger is present (mt_get_charger_type()), reports FULL at
		 * 100 % and NOT_CHARGING when nothing is plugged in.
		 */
		if (!chip->dev_exists) {
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			break;
		}
#if IS_ENABLED(CONFIG_MTK_SMART_BATTERY)
		if (mt_get_charger_type() == CHARGER_UNKNOWN) {
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
			break;
		}
#endif
		if (chip->soc >= 100)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = bq27532_battery_read_health();
		if (val->intval < 0)
			val->intval = POWER_SUPPLY_HEALTH_UNKNOWN;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = chip->dev_exists ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = chip->soc;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = chip->temperature * 10;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = chip->vbat_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = chip->ibat_ua;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		val->intval = bq27532_battery_current();
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = bq27532_battery_read_cyct();
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = bq27532_battery_remain_capacity() * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = bq27532_battery_read_fullchargecapacity() * 1000;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int bq27532_battery_power_supply_init(struct bq27532_chip *chip)
{
	struct power_supply_config psy_cfg = {};
	struct power_supply *psy;

	chip->battery_desc.name = "bq27532-battery";
	chip->battery_desc.type = POWER_SUPPLY_TYPE_BATTERY;
	chip->battery_desc.properties = bq27532_battery_props;
	chip->battery_desc.num_properties = ARRAY_SIZE(bq27532_battery_props);
	chip->battery_desc.get_property = bq27532_battery_get_property;

	psy_cfg.drv_data = chip;
	psy_cfg.of_node = chip->client->dev.of_node;

	psy = devm_power_supply_register(&chip->client->dev,
					 &chip->battery_desc, &psy_cfg);
	if (IS_ERR(psy)) {
		/*
		 * The MTK battery driver already owns the "battery" name in most
		 * of our configurations, so fall back to a private name instead
		 * of failing the probe.
		 */
		chip->battery_desc.name = "bq27532-battery";
		psy = devm_power_supply_register(&chip->client->dev,
						 &chip->battery_desc, &psy_cfg);
		if (IS_ERR(psy)) {
			dev_err(&chip->client->dev,
				"bq27532: unable to register power supply\n");
			return PTR_ERR(psy);
		}
	}
	chip->battery = psy;

	return 0;
}

/* ------------------------------------------------------------------------- */
/* polling                                                                   */
/* ------------------------------------------------------------------------- */

/* 500 ms <= 1 %, 1250 ms <= 14 %, 2500 ms < 20 %, otherwise 5 s. */
static unsigned int bq27532_poll_interval(int soc)
{
	if (soc <= 1)
		return BQ27532_POLL_CRITICAL_MS;
	if (soc <= 14)
		return BQ27532_POLL_LOW_MS;
	if (soc < 20)
		return BQ27532_POLL_MID_MS;

	return BQ27532_POLL_NORMAL_MS;
}

static void bq27532_log_status(struct bq27532_chip *chip)
{
	dev_dbg(&chip->client->dev,
		"bq27532: control 0x%02x, temp %d, vbat %d uV, ibat %d uA, soc %d, truesoc %d, dod0 0x%x\n",
		bq27532_read_subctrl(chip, BQ27532_CTRL_STATUS) & 0xff,
		chip->temperature, chip->vbat_uv, chip->ibat_ua, chip->soc,
		bq27532_battery_read_truesoc(), bq27532_battery_read_dod0());
}

static void bq27532_battery_poll(struct work_struct *work)
{
	struct bq27532_chip *chip =
		container_of(work, struct bq27532_chip, fg_work.work);
	int truesoc;

	chip->temperature = bq27532_battery_read_temperature();
	chip->soc = bq27532_battery_read_soc();
	chip->ibat_ua = bq27532_battery_current_now();
	chip->vbat_uv = bq27532_battery_voltage();

	truesoc = bq27532_battery_read_truesoc();
	if (truesoc >= 0 && abs(chip->soc - truesoc) > BQ27532_SOC_SYNC_DELTA)
		bq27532_sync_truesoc();

	if (chip->battery)
		power_supply_changed(chip->battery);

	bq27532_log_status(chip);

	schedule_delayed_work(&chip->fg_work,
			      msecs_to_jiffies(bq27532_poll_interval(chip->soc)));
}

/*
 * The gauge INT pin is wired to an EINT; the stock handler refreshes the
 * cached values and notifies power_supply_changed() right away.
 */
static irqreturn_t bq27532_irq_thread(int irq, void *data)
{
	struct bq27532_chip *chip = data;

	chip->temperature = bq27532_battery_read_temperature();
	chip->soc = bq27532_battery_read_soc();
	chip->ibat_ua = bq27532_battery_current_now();
	chip->vbat_uv = bq27532_battery_voltage();

	if (chip->battery)
		power_supply_changed(chip->battery);

	return IRQ_HANDLED;
}

/* ------------------------------------------------------------------------- */
/* sysfs                                                                     */
/* ------------------------------------------------------------------------- */

/*
 * The stock driver creates a group on the i2c device itself (and a
 * /sys/class/meizu/battery symlink on top of it). Only the attributes whose
 * data path was fully reconstructed are exposed here; fw_version, df_version,
 * device_type, ocv_cali and rom_update belong to the not reconstructed bqfs
 * path and are listed as TODO in pro7s_power_re.md.
 */
static ssize_t is_fuelguage_existed_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct bq27532_chip *chip = dev_get_drvdata(dev);

	if (!chip)
		return -ENODEV;

	return sprintf(buf, "%d\n", chip->dev_exists ? 1 : 0);
}

static ssize_t real_temp_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct bq27532_chip *chip = dev_get_drvdata(dev);

	if (!chip)
		return -ENODEV;

	return sprintf(buf, "%d\n", bq27532_battery_read_temperature());
}

static ssize_t seal_state_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	return sprintf(buf, "%d\n", bq27532_check_seal_state());
}

static ssize_t sync_truesoc_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	bq27532_sync_truesoc();

	return count;
}

static ssize_t debug_soc_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct bq27532_chip *chip = dev_get_drvdata(dev);

	if (!chip)
		return -ENODEV;

	return sprintf(buf, "%d\n", chip->soc);
}

/* INFERENCE: debug override, mirrors the writable "debug_soc" of the stock node. */
static ssize_t debug_soc_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct bq27532_chip *chip = dev_get_drvdata(dev);
	long val;

	if (!chip)
		return -ENODEV;
	if (kstrtol(buf, 10, &val))
		return -EINVAL;
	if (val < -1 || val > 100)
		return -EINVAL;

	chip->debug_soc = (int)val;
	if (chip->debug_soc >= 0)
		chip->soc = chip->debug_soc;
	power_supply_changed(chip->battery);

	return count;
}

static DEVICE_ATTR_RO(is_fuelguage_existed);
static DEVICE_ATTR_RO(real_temp);
static DEVICE_ATTR_RO(seal_state);
static DEVICE_ATTR_WO(sync_truesoc);
static DEVICE_ATTR_RW(debug_soc);

static struct attribute *bq27532_attrs[] = {
	&dev_attr_is_fuelguage_existed.attr,
	&dev_attr_real_temp.attr,
	&dev_attr_seal_state.attr,
	&dev_attr_sync_truesoc.attr,
	&dev_attr_debug_soc.attr,
	NULL,
};

static const struct attribute_group bq27532_attr_group = {
	.attrs = bq27532_attrs,
};

/* ------------------------------------------------------------------------- */
/* probe / remove                                                            */
/* ------------------------------------------------------------------------- */

static int bq27532_request_irq(struct bq27532_chip *chip)
{
	struct device_node *np;
	u32 gpio;
	int irq;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "ti,bq27532_int-eint");
	if (!np) {
		dev_warn(&chip->client->dev,
			 "bq27532: no ti,bq27532_int-eint node, polling only\n");
		return -ENODEV;
	}

	ret = of_property_read_u32_array(np, "bq27532_int_gpio", &gpio, 1);
	if (ret) {
		dev_err(&chip->client->dev,
			"bq27532: ti,bq27532_int_gpio dts parse error\n");
		return ret;
	}

	ret = gpio_request_one(gpio, GPIOF_DIR_IN, "bq27532_irq");
	if (ret) {
		dev_err(&chip->client->dev,
			"bq27532: unable to request gpio %u\n", gpio);
		return ret;
	}

	irq = gpio_to_irq(gpio);
	if (irq < 0) {
		dev_err(&chip->client->dev,
			"bq27532: unable to map gpio %u to an irq\n", gpio);
		gpio_free(gpio);
		return irq;
	}

	/* INFERENCE: the gauge INT pin is an active low open drain output. */
	ret = request_threaded_irq(irq, NULL, bq27532_irq_thread,
				   IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				   "bq27532_irq", chip);
	if (ret) {
		dev_err(&chip->client->dev,
			"bq27532: unable to request irq %d\n", irq);
		gpio_free(gpio);
		return ret;
	}

	irq_set_irq_wake(irq, 1);
	chip->irq = irq;

	dev_info(&chip->client->dev,
		 "bq27532: set EINT finished, bq27532_gpio=%u, bq27532_irq=%d\n",
		 gpio, irq);

	return 0;
}

static int bq27532_battery_probe(struct i2c_client *client,
				 const struct i2c_device_id *id)
{
	struct bq27532_chip *chip;
	int ret;
	int truesoc;

	dev_info(&client->dev, "bq27532: start, drv %s\n", BQ27532_DRV_VERSION);

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_READ_WORD_DATA)) {
		dev_err(&client->dev, "bq27532: i2c functionality missing\n");
		return -EIO;
	}

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip) {
		dev_err(&client->dev, "bq27532: failed to allocate device info data\n");
		return -ENOMEM;
	}

	chip->client = client;
	chip->debug_soc = -1;
	chip->last_temp = BQ27532_TEMP_INVALID;
	mutex_init(&chip->lock);

	i2c_set_clientdata(client, chip);
	g_bq27532 = chip;

	ret = sysfs_create_group(&client->dev.kobj, &bq27532_attr_group);
	if (ret)
		dev_err(&client->dev, "bq27532: could not create sysfs files\n");

	/* Presence is tested by a plain Control() read. */
	ret = bq27532_read_word(chip, BQ27532_REG_CONTROL);
	chip->dev_exists = (ret >= 0);

	if (!chip->dev_exists) {
		dev_err(&client->dev, "bq27532: the device is not existed\n");
		goto out_poll;
	}
	dev_info(&client->dev, "bq27532: the device is existed\n");

	chip->temperature = bq27532_battery_read_temperature();
	chip->soc = bq27532_battery_read_soc();
	chip->ibat_ua = bq27532_battery_current_now();
	chip->vbat_uv = bq27532_battery_voltage();

	/* Re-align SOC with TrueSOC at boot when it drifted. */
	truesoc = bq27532_battery_read_truesoc();
	if (truesoc >= 0 && abs(chip->soc - truesoc) > BQ27532_SOC_SYNC_DELTA) {
		dev_info(&client->dev,
			 "bq27532: soc sync to truesoc at startup\n");
		bq27532_sync_truesoc();
	}

out_poll:
	ret = bq27532_battery_power_supply_init(chip);
	if (ret)
		goto err_group;

	INIT_DELAYED_WORK(&chip->fg_work, bq27532_battery_poll);

	ret = bq27532_request_irq(chip);
	if (ret)
		dev_warn(&client->dev,
			 "bq27532: running without gauge interrupt\n");

	schedule_delayed_work(&chip->fg_work,
			      msecs_to_jiffies(bq27532_poll_interval(chip->soc)));

	return 0;

err_group:
	sysfs_remove_group(&client->dev.kobj, &bq27532_attr_group);

	return ret;
}

static int bq27532_battery_remove(struct i2c_client *client)
{
	struct bq27532_chip *chip = i2c_get_clientdata(client);

	if (!chip)
		return 0;

	cancel_delayed_work_sync(&chip->fg_work);
	if (chip->irq > 0)
		disable_irq(chip->irq);
	sysfs_remove_group(&client->dev.kobj, &bq27532_attr_group);
	g_bq27532 = NULL;

	return 0;
}

static int bq27532_pm_suspend(struct device *dev)
{
	/* The stock suspend hook is a no-op. */
	return 0;
}

static int bq27532_pm_resume(struct device *dev)
{
	struct bq27532_chip *chip = dev_get_drvdata(dev);

	if (!chip) {
		dev_err(dev, "bq27532: di_info is NULL\n");
		return 0;
	}

	/* Refresh the gauge as soon as we are back from resume. */
	if (chip->dev_exists)
		mod_delayed_work(system_wq, &chip->fg_work, 0);

	return 0;
}

static const struct dev_pm_ops bq27532_pm_ops = {
	.suspend = bq27532_pm_suspend,
	.resume = bq27532_pm_resume,
};

static const struct i2c_device_id bq27532_id[] = {
	{ "bq27532", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bq27532_id);

static const struct of_device_id bq27532_of_ids[] = {
	{ .compatible = "mediatek,bq27532" },	/* Stock DTB */
	{ }
};
MODULE_DEVICE_TABLE(of, bq27532_of_ids);

static struct i2c_driver bq27532_battery_driver = {
	.driver = {
		.name = "bq27532",
		.of_match_table = of_match_ptr(bq27532_of_ids),
		.pm = &bq27532_pm_ops,
	},
	.probe = bq27532_battery_probe,
	.remove = bq27532_battery_remove,
	.id_table = bq27532_id,
};

static int __init bq27532_battery_init(void)
{
	int ret;

	ret = i2c_add_driver(&bq27532_battery_driver);
	if (ret)
		pr_err("Unable to register bq27532 i2c driver\n");

	return ret;
}

static void __exit bq27532_battery_exit(void)
{
	i2c_del_driver(&bq27532_battery_driver);
}

module_init(bq27532_battery_init);
module_exit(bq27532_battery_exit);

MODULE_AUTHOR("Meizu PRO 7 reverse engineering");
MODULE_DESCRIPTION("TI BQ27532 fuel gauge (Meizu PRO 7 / MT6757CD)");
MODULE_LICENSE("GPL v2");
MODULE_VERSION(BQ27532_DRV_VERSION);
