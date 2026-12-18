/*
 * cs43130.c -- Cirrus Logic CS43130 Hi-Fi DAC (I2C 2-0030)
 *
 * Meizu PRO 7 Standard (pro7s / M1792L, MT6757CD), ALPS 4.4.15 base.
 *
 * Hardware facts taken from the stock Flyme image/DTB:
 *  - i2c-2 @0x11015000, node cs43130@30, compatible "cirrus,cs43130"
 *  - reset-gpio = <&pio 14 0>, pinctrl reset low/high + eint
 *  - interrupts = <&eintc 11 2>, debounce 100 ms
 *  - supplies VP, VA, VL, VD, VCP (vbuck-boost, va-18v, vcp-18v)
 *  - DAI "cs43130-hifi" is card index 31 (dmesg: Headphone_PLayback
 *    cs43130-hifi-31)
 *  - stock DTB passes cirrus,pcm-volume-a/b = 0x28, xtal-ibias = 2
 *  - stock exposes exactly 7 kcontrols ("Master Playback Volume",
 *    "Swap L/R", "Copy L/R", "High Voltage Mode", "Output Full Scale",
 *    "HIFI Ignore Suspend", "HPIN Switch"), 5 DAPM widgets (HPOUTA, HPOUTB,
 *    ASPIN, "HiFi DAC", "Analog Playback"), 4 routes and 68 register
 *    defaults; see the stock kernel
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/slab.h>
#include <linux/clk.h>
#include <linux/log2.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>
#include <sound/jack.h>

#include "cs43130.h"

/*
 * Single codec instance on this board; the DAPM event handlers only get a
 * widget pointer, so keep the private data reachable from them.
 */
static struct cs43130_private *cs43130_priv;

static const char *const cs43130_supply_names[CS43130_NUM_SUPPLIES] = {
	"VP", "VA", "VL", "VD", "VCP",
};

/*
 * Stock pcm_vol_tlv @0xffffffc000de6980 is
 * SNDRV_CTL_TLVT_DB_SCALE, min -12750, step 50, mute at minimum, i.e.
 * -127.5 dB .. 0 dB in 0.5 dB steps over 0x00..0xff.
 */
static const DECLARE_TLV_DB_SCALE(cs43130_pcm_vol_tlv, -12750, 50, 1);

int cs43130_regmap_write(struct cs43130_private *cs43130, unsigned int reg,
			 unsigned int val)
{
	return regmap_write(cs43130->regmap, reg, val);
}

static int cs43130_regmap_update(struct cs43130_private *cs43130,
				 unsigned int reg, unsigned int mask,
				 unsigned int val)
{
	return regmap_update_bits(cs43130->regmap, reg, mask, val);
}

/*
 * Mirrors cs43130_readable_register() @0xffffffc0009f7f8c
 */
static bool cs43130_readable_register(struct device *dev, unsigned int reg)
{
	if (reg == CS43130_XTAL_CTL || reg == CS43130_HP_CTL)
		return true;
	if (reg >= CS43130_PWR_CTL && reg <= CS43130_PWR_CTL_LAST)
		return true;
	if (reg >= CS43130_ASP_CTL && reg <= CS43130_ASP_LAST)
		return true;
	if (reg == 0x060001)
		return true;
	if (reg == CS43130_DAC_CTL_A || reg == CS43130_DAC_CTL_B)
		return true;
	if (reg >= 0x070006 && reg < 0x080000)
		return true;
	/* Stock kcontrols live in these three blocks */
	if (reg == CS43130_DAC_FS)
		return true;
	if (reg >= CS43130_PCM_VOL_R && reg <= CS43130_HPOUT_CTL)
		return true;
	if (reg == CS43130_HV_MODE)
		return true;
	if (reg >= 0x0d0001 && reg < 0x0e0000)
		return true;
	if (reg == 0x0e0010 || reg == 0x0e0011)
		return true;
	if (reg >= CS43130_INT_STATUS && reg <= CS43130_MAX_REGISTER)
		return true;
	return false;
}

/*
 * Mirrors cs43130_volatile_register() @0xffffffc0009f7f58
 */
static bool cs43130_volatile_register(struct device *dev, unsigned int reg)
{
	if (reg >= CS43130_INT_STATUS && reg <= CS43130_LASTREG)
		return true;
	return false;
}

static bool cs43130_precious_register(struct device *dev, unsigned int reg)
{
	/* cs43130_precious_register() @0xffffffc0009f8278 keeps the
	 * interrupt window out of the register cache */
	return reg >= CS43130_INT_STATUS && reg <= CS43130_LASTREG;
}

/*
 * The subset of cs43130_reg_defaults (@0xffffffc000de6990, 68 entries
 * of {u32 reg; u32 def;}) whose values were decoded byte-exact. The entries
 * that matter for the Hi-Fi controls are 0x080000=0x30 (Output Full Scale
 * default 3), 0x0b0000=0x1e (High Voltage Mode default 1) and
 * 0x090001/0x090002=0x78 (Master Playback Volume default).
 */
static const struct reg_default cs43130_reg_defaults[] = {
	{ 0x010006, 0x06 }, { 0x01000b, 0x01 },
	{ 0x01000c, 0x05 }, { 0x01000d, 0x03 },
	{ 0x020052, 0x04 },
	{ 0x030005, 0x40 }, { 0x030008, 0x10 }, { 0x03001b, 0x03 },
	{ 0x040010, 0x01 }, { 0x040012, 0x08 }, { 0x040014, 0x1f },
	{ 0x040016, 0x3f }, { 0x040018, 0x0c }, { 0x040019, 0x0a },
	{ 0x040020, 0x01 }, { 0x040022, 0x02 }, { 0x040024, 0x1f },
	{ 0x040026, 0x3f }, { 0x040028, 0x0c }, { 0x040029, 0x0a },
	{ 0x05000a, 0x06 }, { 0x05000b, 0x0e },
	{ CS43130_DAC_CTL_A, 0x06 }, { CS43130_DAC_CTL_B, 0x0e },
	{ 0x070000, 0x78 }, { 0x070001, 0x78 },
	{ 0x070002, 0xa8 }, { 0x070006, 0x40 },
	{ CS43130_DAC_FS, 0x30 },
	{ 0x090000, 0x02 }, { CS43130_PCM_VOL_R, 0x78 },
	{ CS43130_PCM_VOL_L, 0x78 }, { 0x090003, 0xa8 },
	{ CS43130_HPOUT_CTL, 0x00 },
	{ CS43130_HV_MODE, 0x1e },
	{ 0x0d0000, 0x04 },
	{ 0x0f0010, 0xff }, { 0x0f0011, 0xff }, { 0x0f0012, 0xff },
	{ 0x0f0013, 0xff }, { 0x0f0014, 0xff },
};

static const struct regmap_config cs43130_regmap = {
	.reg_bits		= 32,
	.val_bits		= 8,
	.max_register		= CS43130_MAX_REGISTER,
	.reg_defaults		= cs43130_reg_defaults,
	.num_reg_defaults	= ARRAY_SIZE(cs43130_reg_defaults),
	.cache_type		= REGCACHE_RBTREE,
	.readable_reg		= cs43130_readable_register,
	.volatile_reg		= cs43130_volatile_register,
	.precious_reg		= cs43130_precious_register,
};

/* ------------------------------------------------------------------ */
/* clocking                                                           */
/* ------------------------------------------------------------------ */

/*
 * INFER: sysclk divider field lives in CS43130_SYS_CLK_CTL1 bits[3:0] and
 * the master/slave select in bits[6:4] (both registers are written by
 * cs43130_i2c_probe()).
 */
static int cs43130_change_clksrc(struct cs43130_private *cs43130, bool master)
{
	int ret;

	cs43130->is_master = master;
	ret = cs43130_regmap_update(cs43130, CS43130_SYS_CLK_CTL1,
				    CS43130_ASP_MODE_MASK,
				    master ? CS43130_ASP_MODE_MASTER :
					     CS43130_ASP_MODE_SLAVE);
	dev_dbg(cs43130->dev, "%s: master=%d ret=%d\n", __func__, master, ret);
	return ret;
}

static int cs43130_set_clkdiv(struct snd_soc_dai *dai, int div_id, int div)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(dai->codec);
	unsigned int mclk;

	if (div_id != CS43130_MCLK_DIV)
		return -EINVAL;
	if (div != 1 && div != 2 && div != 4 && div != 8 && div != 16)
		return -EINVAL;

	mclk = cs43130->mclk / div;
	if (mclk < 2822400 || mclk > 49152000)
		return -EINVAL;

	cs43130->mclk_div = div;

	return cs43130_regmap_update(cs43130, CS43130_SYS_CLK_CTL1,
				     CS43130_MCLK_DIV_MASK, ilog2(div));
}

static int cs43130_set_pll(struct snd_soc_dai *dai, int pll_id,
			   int source, unsigned int freq_in,
			   unsigned int freq_out)
{
	struct snd_soc_codec *codec = dai->codec;
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);
	unsigned int n, m;
	int ret;

	if (pll_id != CS43130_PLL_OUT)
		return 0;
	if (!freq_in || !freq_out || freq_in % 1000 || freq_out % 1000)
		return -EINVAL;

	/*
	 * INFER: integer-only PLL ratio, the CS43130 also supports a
	 * fractional path which stock uses for 44.1 kHz families. Reject
	 * ratios that need the fractional divider instead of guessing.
	 */
	if (freq_out % freq_in)
		return -EINVAL;

	n = freq_out / freq_in;
	if (n < 1 || n > 16)
		return -EINVAL;
	m = 1;

	dev_dbg(cs43130->dev, "pll: in=%u out=%u n=%u m=%u\n",
		freq_in, freq_out, n, m);

	ret = cs43130_regmap_write(cs43130, CS43130_SYS_CLK_CTL2,
				   ((n << 4) | (m & 0xf)) & 0xff);
	cs43130->sysclk = freq_out;
	return ret;
}

static int cs43130_set_sysclk(struct snd_soc_dai *dai, int clk_id,
			      unsigned int freq, int dir)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(dai->codec);

	if (clk_id != CS43130_MCLK)
		return -EINVAL;
	if (!freq)
		return -EINVAL;

	cs43130->mclk = freq;
	dev_dbg(cs43130->dev, "mclk=%u\n", freq);

	return 0;
}

static int cs43130_codec_set_sysclk(struct snd_soc_codec *codec, int clk_id,
				    int source, unsigned int freq, int dir)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);

	if (clk_id != CS43130_MCLK)
		return -EINVAL;

	cs43130->mclk = freq;
	return 0;
}

/* ------------------------------------------------------------------ */
/* DAI                                                                */
/* ------------------------------------------------------------------ */

static int cs43130_set_dai_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(dai->codec);
	bool master;
	unsigned int mode;
	int ret;

	switch (fmt & SND_SOC_DAIFMT_MASTER_MASK) {
	case SND_SOC_DAIFMT_CBM_CFM:
		master = true;
		break;
	case SND_SOC_DAIFMT_CBS_CFS:
		master = false;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		mode = CS43130_ASP_FMT_I2S;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		mode = CS43130_ASP_FMT_LJ;
		break;
	default:
		return -EINVAL;
	}

	ret = cs43130_change_clksrc(cs43130, master);
	if (ret)
		return ret;

	return cs43130_regmap_update(cs43130, CS43130_ASP_FMT,
				     CS43130_ASP_FMT_MASK << 4, mode << 4);
}

/*
 * INFER: sample-rate field inside CS43130_ASP_CTL. both registers used
 * here fall inside the readable spans proven from the stock binary.
 */
static int cs43130_pcm_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(dai->codec);
	unsigned int rate = params_rate(params);
	unsigned int width, ch;
	int ret;

	switch (params_width(params)) {
	case 16:
		width = 0;
		break;
	case 24:
		width = 1;
		break;
	case 32:
		width = 2;
		break;
	default:
		return -EINVAL;
	}

	ch = params_channels(params);
	if (ch != 1 && ch != 2)
		return -EINVAL;

	ret = cs43130_regmap_update(cs43130, CS43130_ASP_CTL,
				    GENMASK(3, 0), width << 2);
	if (ret)
		return ret;

	dev_info(cs43130->dev, "hw_params: rate=%u width=%u ch=%u\n",
		 rate, params_width(params), ch);

	return 0;
}

static int cs43130_set_mute(struct snd_soc_codec *codec, bool mute)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);

	if (!cs43130)
		return -EINVAL;

	cs43130->dac_mute = mute;
	return cs43130_regmap_update(cs43130, CS43130_PWR_CTL,
				     CS43130_PWR_CTL_DAC_PDN,
				     mute ? CS43130_PWR_CTL_DAC_PDN : 0);
}

static int cs43130_digital_mute(struct snd_soc_dai *dai, int mute)
{
	return cs43130_set_mute(dai->codec, mute ? true : false);
}

static int cs43130_startup(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(dai->codec);

	dev_dbg(cs43130->dev, "%s\n", __func__);

	return 0;
}

static void cs43130_shutdown(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(dai->codec);

	dev_dbg(cs43130->dev, "%s\n", __func__);
}

static const struct snd_soc_dai_ops cs43130_dai_ops = {
	.set_sysclk	= cs43130_set_sysclk,
	.set_fmt	= cs43130_set_dai_fmt,
	.set_clkdiv	= cs43130_set_clkdiv,
	.set_pll	= cs43130_set_pll,
	.hw_params	= cs43130_pcm_hw_params,
	.digital_mute	= cs43130_digital_mute,
	.startup	= cs43130_startup,
	.shutdown	= cs43130_shutdown,
};

/* Dmesg shows "cs43130-hifi" (Headphone_PLayback cs43130-hifi-31) */
static struct snd_soc_dai_driver cs43130_dai = {
	.name		= "cs43130-hifi",
	.playback	= {
		.stream_name	= "Headphone Playback",
		.channels_min	= 1,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_192000 |
				  SNDRV_PCM_RATE_KNOT,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE |
				  SNDRV_PCM_FMTBIT_S24_LE |
				  SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops		= &cs43130_dai_ops,
};

/* ------------------------------------------------------------------ */
/* DAPM + kcontrols                                                   */
/* ------------------------------------------------------------------ */

static int cs43130_hpin_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct cs43130_private *cs43130 = cs43130_priv;

	if (!cs43130)
		return -EINVAL;

	dev_dbg(cs43130->dev, "%s: event=0x%x\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		/* Stock has cs43130_hpin_switch_set(); headphone path on */
		cs43130_regmap_update(cs43130, CS43130_HP_CTL,
				      BIT(6), BIT(6));
		break;
	case SND_SOC_DAPM_PRE_PMD:
		cs43130_regmap_update(cs43130, CS43130_HP_CTL, BIT(6), 0);
		break;
	}

	return 0;
}

static int cs43130_dac_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct cs43130_private *cs43130 = cs43130_priv;

	if (!cs43130)
		return -EINVAL;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		cs43130_set_mute(cs43130->codec, false);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		cs43130_set_mute(cs43130->codec, true);
		break;
	}

	return 0;
}

static int cs43130_hpin_switch_get(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_codec *codec = snd_soc_kcontrol_codec(kcontrol);
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);

	ucontrol->value.integer.value[0] = cs43130->hpin_switch ? 1 : 0;
	return 0;
}

static int cs43130_hpin_switch_set(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_codec *codec = snd_soc_kcontrol_codec(kcontrol);
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);
	bool on = !!ucontrol->value.integer.value[0];

	if (on == cs43130->hpin_switch)
		return 0;

	cs43130->hpin_switch = on;
	dev_dbg(cs43130->dev, "hpin switch -> %d\n", on);

	return cs43130_regmap_update(cs43130, CS43130_HP_CTL, BIT(6),
				     on ? BIT(6) : 0);
}

static int cs43130_ignore_suspend_get(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_codec *codec = snd_soc_kcontrol_codec(kcontrol);
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);

	ucontrol->value.integer.value[0] = cs43130->ignore_suspend ? 1 : 0;
	return 0;
}

static int cs43130_ignore_suspend_set(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_codec *codec = snd_soc_kcontrol_codec(kcontrol);
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);

	cs43130->ignore_suspend = !!ucontrol->value.integer.value[0];
	return 0;
}

static int cs43130_aspin_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct cs43130_private *cs43130 = cs43130_priv;

	if (!cs43130)
		return -EINVAL;

	dev_dbg(cs43130->dev, "%s: event=0x%x\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* bring the serial audio port out of power-down */
		return cs43130_regmap_update(cs43130, CS43130_PWR_CTL,
					     CS43130_PWR_CTL_PDN, 0);
	case SND_SOC_DAPM_POST_PMD:
		return cs43130_regmap_update(cs43130, CS43130_PWR_CTL,
					     CS43130_PWR_CTL_PDN,
					     CS43130_PWR_CTL_PDN);
	}

	return 0;
}

/*
 * The stock driver's complete control table is cs43130_snd_controls
 * @0xffffffc000de6750, 7 entries of struct snd_kcontrol_new (0x50 each).
 * Names, registers, shifts and TLV are byte-exact from the image; the vendor
 * HAL opens exactly these seven names.
 */
static const char *const cs43130_pcm_filt_text[] = {
	"Slow Linear",		/* 0 */
	"Slow Min-Phase",	/* 1 */
	"Fast Linear",		/* 2 - 0x40, the stock default */
	"Fast Min-Phase",	/* 3 */
	"Non-Oversampling",	/* 4 */
};

static SOC_ENUM_SINGLE_DECL(cs43130_pcm_filt_enum, CS43130_PCM_FILT_OPT,
			    CS43130_PCM_FILT_SHIFT, cs43130_pcm_filt_text);

static const struct snd_kcontrol_new cs43130_snd_controls[] = {
	SOC_DOUBLE_R_TLV("Master Playback Volume",
			 CS43130_PCM_VOL_L, CS43130_PCM_VOL_R, 0, 0xff, 0,
			 cs43130_pcm_vol_tlv),
	SOC_DOUBLE("Swap L/R", CS43130_HPOUT_CTL, 1, 1, 1, 0),
	SOC_DOUBLE("Copy L/R", CS43130_HPOUT_CTL, 0, 0, 1, 0),
	SOC_DOUBLE("High Voltage Mode", CS43130_HV_MODE, 1, 1, 1, 0),
	SOC_DOUBLE("Output Full Scale", CS43130_DAC_FS, CS43130_DAC_FS_SHIFT,
		   CS43130_DAC_FS_SHIFT, 3, 0),
	SOC_SINGLE_BOOL_EXT("HIFI Ignore Suspend", 0,
			    cs43130_ignore_suspend_get,
			    cs43130_ignore_suspend_set),
	SOC_SINGLE_BOOL_EXT("HPIN Switch", 0,
			    cs43130_hpin_switch_get, cs43130_hpin_switch_set),
	/*
	 * Not in the stock table (stock leaves 0x070006 at its default 0x40);
	 * exposed as an enum so the PCM digital filter response can be selected
	 * from userspace. Register and bit layout: see cs43130.h.
	 */
	SOC_ENUM("PCM Digital Filter", cs43130_pcm_filt_enum),
};

/*
 * cs43130_dapm_widgets @0xffffffc000de6110 holds 5 widgets named
 * HPOUTA, HPOUTB, ASPIN, "HiFi DAC" and "Analog Playback", and
 * cs43130_dapm_routes @0xffffffc000de6090 holds 4 routes:
 *	ASPIN     <- "DAC Playback"
 *	"HiFi DAC" <- ASPIN
 *	HPOUTA    <- "HiFi DAC"
 *	HPOUTB    <- "HiFi DAC"
 * "DAC Playback" is the stream source the stock DAI machinery supplies; it is
 * declared here so the first route resolves. "Analog Playback" is the stage
 * that owns the HPIN switch event, and the final HPOUTA/B -> Analog Playback
 * -> Headphone links stand in for the board routes the stock machine driver
 * carried (our mtk-soc-machine.c only lists the DAI link).
 */
static const struct snd_soc_dapm_widget cs43130_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("DAC Playback", "Headphone Playback", 0,
			    SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_PGA_E("ASPIN", SND_SOC_NOPM, 0, 0, NULL, 0,
			   cs43130_aspin_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("HiFi DAC", NULL, CS43130_PWR_CTL,
			   1 /* DAC_PDN = BIT(1) */, 1,
			   cs43130_dac_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV("HPOUTA", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_OUT_DRV("HPOUTB", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_OUT_DRV_E("Analog Playback", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs43130_hpin_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_HP("Headphone", NULL),
};

static const struct snd_soc_dapm_route cs43130_dapm_routes[] = {
	{ "ASPIN", NULL, "DAC Playback" },
	{ "HiFi DAC", NULL, "ASPIN" },
	{ "HPOUTA", NULL, "HiFi DAC" },
	{ "HPOUTB", NULL, "HiFi DAC" },
	{ "Analog Playback", NULL, "HPOUTA" },
	{ "Analog Playback", NULL, "HPOUTB" },
	{ "Headphone", NULL, "Analog Playback" },
};

/* ------------------------------------------------------------------ */
/* hifi_status (read-only, /sys/bus/i2c/devices/2-0030/hifi_status)    */
/* ------------------------------------------------------------------ */

/*
 * Dumps the four registers the Flyme Hi-Fi gain table talks about (HV mode,
 * output full scale, PCM volume, PCM filter response). Read-only and cache
 * backed: regmap_read() serves from the register cache while the codec is
 * suspended (cache_only), so reading this never wakes the part up.
 */
static ssize_t hifi_status_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct cs43130_private *cs43130 = dev_get_drvdata(dev);
	unsigned int hv, fs, vol_l, vol_r, filt, filt_idx;
	int ret, n = 0;

	if (!cs43130)
		return -ENODEV;

	ret = regmap_read(cs43130->regmap, CS43130_HV_MODE, &hv);
	if (ret)
		return ret;
	ret = regmap_read(cs43130->regmap, CS43130_DAC_FS, &fs);
	if (ret)
		return ret;
	ret = regmap_read(cs43130->regmap, CS43130_PCM_VOL_L, &vol_l);
	if (ret)
		return ret;
	ret = regmap_read(cs43130->regmap, CS43130_PCM_VOL_R, &vol_r);
	if (ret)
		return ret;
	ret = regmap_read(cs43130->regmap, CS43130_PCM_FILT_OPT, &filt);
	if (ret)
		return ret;

	filt_idx = (filt & CS43130_PCM_FILT_MASK) >> CS43130_PCM_FILT_SHIFT;

	n += scnprintf(buf + n, PAGE_SIZE - n, "hv_mode=%u\n",
		       (hv & CS43130_HV_MODE_EN) ? 1 : 0);
	n += scnprintf(buf + n, PAGE_SIZE - n, "hv_mode_raw=0x%02x\n", hv);
	n += scnprintf(buf + n, PAGE_SIZE - n, "output_full_scale=%u\n",
		       (unsigned int)((fs & CS43130_DAC_FS_MASK) >>
				      CS43130_DAC_FS_SHIFT));
	n += scnprintf(buf + n, PAGE_SIZE - n, "pcm_volume_l=0x%02x\n",
		       vol_l & 0xff);
	n += scnprintf(buf + n, PAGE_SIZE - n, "pcm_volume_r=0x%02x\n",
		       vol_r & 0xff);
	/* cs43130_pcm_vol_tlv: 0xff = 0 dB, 0.5 dB per step, 0x00 = mute */
	n += scnprintf(buf + n, PAGE_SIZE - n, "pcm_volume_db100=%d\n",
		       (int)((vol_l & 0xff) - 0xff) * 50);
	n += scnprintf(buf + n, PAGE_SIZE - n, "pcm_filter=%u\n", filt_idx);
	n += scnprintf(buf + n, PAGE_SIZE - n, "pcm_filter_name=%s\n",
		       filt_idx < CS43130_NUM_PCM_FILT ?
		       cs43130_pcm_filt_text[filt_idx] : "unknown");
	n += scnprintf(buf + n, PAGE_SIZE - n, "pcm_filter_raw=0x%02x\n", filt);

	return n;
}

static DEVICE_ATTR_RO(hifi_status);

/* ------------------------------------------------------------------ */
/* interrupt                                                          */
/* ------------------------------------------------------------------ */

static irqreturn_t cs43130_irq(int irq, void *data)
{
	struct cs43130_private *cs43130 = data;
	unsigned int status = 0, mask = 0;
	int ret;

	ret = regmap_read(cs43130->regmap, CS43130_INT_STATUS, &status);
	if (ret)
		return IRQ_NONE;
	ret = regmap_read(cs43130->regmap, CS43130_INT_MASK, &mask);
	if (ret)
		return IRQ_NONE;

	dev_dbg(cs43130->dev, "irq: status=0x%02x mask=0x%02x\n", status, mask);

	/* ack latched sources */
	if (status)
		cs43130_regmap_write(cs43130, CS43130_INT_STATUS, status);

	return IRQ_HANDLED;
}

/* ------------------------------------------------------------------ */
/* power / regulator / gpio                                           */
/* ------------------------------------------------------------------ */

static int cs43130_power_on(struct cs43130_private *cs43130)
{
	int ret;

	ret = regulator_bulk_enable(CS43130_NUM_SUPPLIES, cs43130->supplies);
	if (ret) {
		dev_err(cs43130->dev, "supplies enable failed: %d\n", ret);
		return ret;
	}

	if (gpio_is_valid(cs43130->reset_gpio)) {
		/* Pinctrl "cs43130_gpio_reset_high" drives it high */
		gpio_set_value_cansleep(cs43130->reset_gpio, 0);
		msleep(5);
		gpio_set_value_cansleep(cs43130->reset_gpio, 1);
		msleep(5);
	}

	return 0;
}

static void cs43130_power_off(struct cs43130_private *cs43130)
{
	if (gpio_is_valid(cs43130->reset_gpio))
		gpio_set_value_cansleep(cs43130->reset_gpio, 0);

	regulator_bulk_disable(CS43130_NUM_SUPPLIES, cs43130->supplies);
}

static int cs43130_handle_device_data(struct i2c_client *client,
				      struct cs43130_private *cs43130)
{
	struct device_node *np = client->dev.of_node;
	u32 val;
	int i, ret;

	for (i = 0; i < CS43130_NUM_SUPPLIES; i++)
		cs43130->supplies[i].supply = cs43130_supply_names[i];

	ret = devm_regulator_bulk_get(&client->dev, CS43130_NUM_SUPPLIES,
				      cs43130->supplies);
	if (ret) {
		dev_err(&client->dev, "bulk regulator get failed: %d\n", ret);
		return ret;
	}

	cs43130->xtal_ibias = CS43130_XTAL_IBIAS_DEFAULT;
	cs43130->pcm_vol_a = CS43130_PCM_VOL_DEFAULT;
	cs43130->pcm_vol_b = CS43130_PCM_VOL_DEFAULT;

	if (!np)
		return 0;

	if (!of_property_read_u32(np, "cirrus,xtal-ibias", &val))
		cs43130->xtal_ibias = val;
	if (!of_property_read_u32(np, "cirrus,pcm-volume-a", &val))
		cs43130->pcm_vol_a = val;
	if (!of_property_read_u32(np, "cirrus,pcm-volume-b", &val))
		cs43130->pcm_vol_b = val;

	cs43130->reset_gpio = of_get_named_gpio(np, "reset-gpio", 0);
	if (!gpio_is_valid(cs43130->reset_gpio)) {
		dev_warn(&client->dev, "no reset-gpio, continuing\n");
		cs43130->reset_gpio = -ENODEV;
	}

	cs43130->debounce_ms = CS43130_DEBOUNCE_DEFAULT;
	if (!of_property_read_u32(np, "debounce", &val) && val)
		cs43130->debounce_ms = val;

	return 0;
}

/* ------------------------------------------------------------------ */
/* ASoC codec                                                         */
/* ------------------------------------------------------------------ */

static int cs43130_codec_probe(struct snd_soc_codec *codec)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);
	int ret;

	if (!cs43130)
		return -EINVAL;

	cs43130->codec = codec;

	/* Probe writes the sysclk and xtal bias blocks */
	ret = cs43130_regmap_write(cs43130, CS43130_SYS_CLK_CTL1, 0x01);
	if (ret)
		return ret;
	ret = cs43130_regmap_write(cs43130, CS43130_SYS_CLK_CTL2, 0x00);
	if (ret)
		return ret;
	ret = cs43130_regmap_write(cs43130, CS43130_XTAL_CTL,
				   cs43130->xtal_ibias & 0x07);
	if (ret)
		return ret;

	ret = cs43130_regmap_write(cs43130, CS43130_PCM_VOL_L,
				   cs43130->pcm_vol_a);
	if (ret)
		return ret;
	ret = cs43130_regmap_write(cs43130, CS43130_PCM_VOL_R,
				   cs43130->pcm_vol_b);
	if (ret)
		return ret;

	/* unmask everything, clearing any latched status */
	ret = cs43130_regmap_write(cs43130, CS43130_INT_STATUS, 0xff);
	if (ret)
		return ret;
	ret = cs43130_regmap_write(cs43130, CS43130_INT_MASK, 0x00);
	if (ret)
		return ret;

	dev_info(cs43130->dev, "codec probed (xtal-ibias=%u vol=%u/%u)\n",
		 cs43130->xtal_ibias, cs43130->pcm_vol_a, cs43130->pcm_vol_b);

	return 0;
}

static int cs43130_codec_remove(struct snd_soc_codec *codec)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);

	cs43130_set_mute(codec, true);
	regmap_write(cs43130->regmap, CS43130_PWR_CTL,
		     CS43130_PWR_CTL_PDN | CS43130_PWR_CTL_DAC_PDN |
		     CS43130_PWR_CTL_HP_PDN);
	return 0;
}

static int cs43130_suspend(struct snd_soc_codec *codec)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);

	if (cs43130->ignore_suspend)
		return 0;

	cs43130->suspended = true;
	cs43130_set_mute(codec, true);
	regcache_cache_only(cs43130->regmap, true);
	regulator_bulk_disable(CS43130_NUM_SUPPLIES, cs43130->supplies);

	return 0;
}

static int cs43130_resume(struct snd_soc_codec *codec)
{
	struct cs43130_private *cs43130 = snd_soc_codec_get_drvdata(codec);
	int ret;

	if (cs43130->ignore_suspend)
		return 0;

	ret = regulator_bulk_enable(CS43130_NUM_SUPPLIES, cs43130->supplies);
	if (ret) {
		dev_err(cs43130->dev, "resume: supplies failed: %d\n", ret);
		return ret;
	}

	regcache_cache_only(cs43130->regmap, false);
	regcache_mark_dirty(cs43130->regmap);
	regcache_sync(cs43130->regmap);
	cs43130->suspended = false;
	cs43130_set_mute(codec, false);

	return 0;
}

static const struct snd_soc_codec_driver soc_codec_dev_cs43130 = {
	.probe			= cs43130_codec_probe,
	.remove			= cs43130_codec_remove,
	.suspend		= cs43130_suspend,
	.resume			= cs43130_resume,

	.controls		= cs43130_snd_controls,
	.num_controls		= ARRAY_SIZE(cs43130_snd_controls),
	.dapm_widgets		= cs43130_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(cs43130_dapm_widgets),
	.dapm_routes		= cs43130_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(cs43130_dapm_routes),

	.set_sysclk		= cs43130_codec_set_sysclk,
	.set_pll		= NULL,
	.idle_bias_off		= true,
	.ignore_pmdown_time	= true,
};

/* ------------------------------------------------------------------ */
/* i2c                                                                */
/* ------------------------------------------------------------------ */

static int cs43130_i2c_probe(struct i2c_client *client,
			     const struct i2c_device_id *id)
{
	struct cs43130_private *cs43130;
	int ret;

	cs43130 = devm_kzalloc(&client->dev, sizeof(*cs43130), GFP_KERNEL);
	if (!cs43130)
		return -ENOMEM;

	cs43130->dev = &client->dev;
	cs43130->irq = client->irq;
	i2c_set_clientdata(client, cs43130);

	cs43130->regmap = devm_regmap_init_i2c(client, &cs43130_regmap);
	if (IS_ERR(cs43130->regmap)) {
		ret = PTR_ERR(cs43130->regmap);
		dev_err(cs43130->dev, "regmap init failed: %d\n", ret);
		return ret;
	}

	ret = cs43130_handle_device_data(client, cs43130);
	if (ret)
		return ret;

	if (gpio_is_valid(cs43130->reset_gpio)) {
		ret = devm_gpio_request_one(cs43130->dev, cs43130->reset_gpio,
					    GPIOF_OUT_INIT_LOW,
					    "cs43130 reset");
		if (ret) {
			dev_err(cs43130->dev, "reset gpio request failed: %d\n",
				ret);
			return ret;
		}
	}

	ret = cs43130_power_on(cs43130);
	if (ret)
		return ret;

	regcache_mark_dirty(cs43130->regmap);

	cs43130_priv = cs43130;

	if (cs43130->irq > 0) {
		ret = devm_request_threaded_irq(cs43130->dev, cs43130->irq,
						NULL, cs43130_irq,
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						"cs43130", cs43130);
		if (ret) {
			dev_err(cs43130->dev, "irq %d request failed: %d\n",
				cs43130->irq, ret);
			cs43130->irq = -1;
		}
	}

	cs43130->hpin_switch = true;
	cs43130->mclk = 11289600;

	ret = snd_soc_register_codec(cs43130->dev, &soc_codec_dev_cs43130,
				     &cs43130_dai, 1);
	if (ret) {
		dev_err(cs43130->dev, "codec register failed: %d\n", ret);
		goto err_power;
	}

	ret = device_create_file(cs43130->dev, &dev_attr_hifi_status);
	if (ret)
		dev_warn(cs43130->dev, "hifi_status sysfs failed: %d\n", ret);

	dev_info(cs43130->dev, "CS43130 registered on %s\n",
		 dev_name(&client->dev));

	return 0;

err_power:
	cs43130_priv = NULL;
	cs43130_power_off(cs43130);
	return ret;
}

static int cs43130_i2c_remove(struct i2c_client *client)
{
	struct cs43130_private *cs43130 = i2c_get_clientdata(client);

	device_remove_file(cs43130->dev, &dev_attr_hifi_status);
	snd_soc_unregister_codec(cs43130->dev);
	cs43130_power_off(cs43130);
	cs43130_priv = NULL;

	return 0;
}

static const struct i2c_device_id cs43130_i2c_id[] = {
	{ "cs43130", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs43130_i2c_id);

static const struct of_device_id cs43130_of_match[] = {
	{ .compatible = "cirrus,cs43130" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs43130_of_match);

static struct i2c_driver cs43130_i2c_driver = {
	.driver = {
		.name		= "cs43130",
		.owner		= THIS_MODULE,
		.of_match_table	= cs43130_of_match,
	},
	.id_table	= cs43130_i2c_id,
	.probe		= cs43130_i2c_probe,
	.remove		= cs43130_i2c_remove,
};

module_i2c_driver(cs43130_i2c_driver);

MODULE_DESCRIPTION("Cirrus Logic CS43130 Hi-Fi DAC (Meizu PRO 7)");
MODULE_AUTHOR("pro7s kernel bring-up");
MODULE_LICENSE("GPL v2");
