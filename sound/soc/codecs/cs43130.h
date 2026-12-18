/*
 * cs43130.h -- Cirrus Logic CS43130 Hi-Fi DAC register map
 *
 * Reconstructed for Meizu PRO 7 Standard (pro7s / M1792L, MT6757CD)
 * from the stock Flyme 4.4.15 image (stock-boot-Image, BASE_VA
 * 0xffffffc000080000) and the stock DTB.
 *
 * Tags: FACT  = decoded from the stock binary / stock DTB
 *       INFER = inferred, confirm against CS43130 datasheet
 */

#ifndef _CS43130_H
#define _CS43130_H

/*
 * cs43130_readable_register() @0xffffffc0009f7f8c is a range
 * whitelist; decoding the compare immediates gives the readable spans
 *   0x020019, 0x020052, 0x030000..0x03001b, 0x040002..0x040029,
 *   0x060001, 0x06000a..0x06000b, 0x070006.., 0x090004..,
 *   0x0d0001.., 0x0e0010..0x0e0011
 * cs43130_volatile_register() @0xffffffc0009f7f58 marks the
 * 0x010000 window and 0x0f0000..0x0f0004 as volatile.
 * cs43130_i2c_probe() writes 0x010000, 0x010001, 0x020052,
 * 0x0f0000 and neighbouring playback registers during bring-up.
 * The 68 stock register defaults (cs43130_reg_defaults
 * @0xffffffc000de6990) also cover 0x010006..0x01000d, 0x05000a/b,
 * 0x080000, 0x090000..0x090004, 0x0b0000 and 0x0f0010..0x0f0014, and the
 * stock kcontrols live on 0x00080000, 0x00090001/2/4 and 0x000b0000, so
 * the whole map below is readable and cached.
 */

#define CS43130_SYS_CLK_CTL1		0x010000	/* Probe writes */
#define CS43130_SYS_CLK_CTL2		0x010001	/* Probe writes */
#define CS43130_XTAL_CTL		0x020019	/* Readable */
#define CS43130_HP_CTL			0x020052	/* Probe writes */
#define CS43130_PWR_CTL			0x030000	/* Readable */
#define CS43130_PWR_CTL_LAST		0x03001b	/* Readable */
#define CS43130_ASP_CTL			0x040002	/* Readable */
#define CS43130_ASP_FMT			0x040004	/* Readable */
#define CS43130_ASP_LAST		0x040029	/* Readable */
#define CS43130_DAC_CTL_A		0x06000a	/* Default 0x06 */
#define CS43130_DAC_CTL_B		0x06000b	/* Default 0x0e */
/*
 * Stock "Master Playback Volume" is SOC_DOUBLE_R_TLV with
 * reg 0x00090002 (left) / rreg 0x00090001 (right), shift 0, max 0xff.
 * The 0x0006xxxx pair above is a different (DAC) block and is NOT the
 * PCM volume register.
 */
#define CS43130_PCM_VOL_L		0x090002	/* Stock reg  */
#define CS43130_PCM_VOL_R		0x090001	/* Stock rreg */
#define CS43130_HPOUT_CTL		0x090004	/* Swap/Copy L/R */
#define CS43130_DAC_FS			0x080000	/* Output Full Scale */
#define CS43130_HV_MODE			0x0b0000	/* High Voltage Mode */
#define CS43130_INT_STATUS		0x0f0000	/* Volatile */
#define CS43130_INT_MASK		0x0f0001	/* Volatile */
#define CS43130_LASTREG			0x0f0004	/* Volatile end */
#define CS43130_MAX_REGISTER		0x0f0014	/* Last default */

/*
 * PCM path control / filter response.
 *
 * 0x00070006 is inside the stock readable-register whitelist (the 0x07
 * block starts exactly there) and the stock cs43130_reg_defaults table carries
 * { 0x00070006, 0x40 }.
 * INFERENCE: DS1093 places PCM_FILT_RESP in bits[7:5]; 0x40 = 0b010_00000 is
 * response 2. Candidates: 0 Slow Linear, 1 Slow Min-Phase, 2 Fast Linear,
 * 3 Fast Min-Phase, 4 Non-Oversampling. The selected default (2) reproduces the
 * stock byte 0x40 exactly, so "Fast Linear" is byte-identical to what Flyme
 * wrote regardless of what the neighbouring bits do.
 */
#define CS43130_PCM_FILT_OPT		0x070006
#define CS43130_PCM_FILT_SHIFT		5
#define CS43130_PCM_FILT_MASK		GENMASK(7, 5)
#define CS43130_PCM_FILT_FAST_LINEAR	2
#define CS43130_NUM_PCM_FILT		5

/* Bit positions used by the stock controls (§A.1 of the RE report) */
#define CS43130_HPOUT_SWAP_LR		BIT(1)		/* 0x090004 */
#define CS43130_HPOUT_COPY_LR		BIT(0)		/* 0x090004 */
#define CS43130_HV_MODE_EN		BIT(1)		/* 0x0b0000 */
#define CS43130_DAC_FS_SHIFT		4		/* 0x080000[5:4] */
#define CS43130_DAC_FS_MASK		GENMASK(5, 4)

/* INFER: bit assignments inside the blocks above (datasheet DS1093) */
#define CS43130_PWR_CTL_PDN		BIT(0)
#define CS43130_PWR_CTL_DAC_PDN		BIT(1)
#define CS43130_PWR_CTL_HP_PDN		BIT(2)

#define CS43130_MCLK_DIV_MASK		GENMASK(3, 0)
#define CS43130_MCLK_MS_MASK		GENMASK(6, 4)

#define CS43130_ASP_MODE_MASK		GENMASK(1, 0)
#define CS43130_ASP_MODE_MASTER		0x1
#define CS43130_ASP_MODE_SLAVE		0x0
#define CS43130_ASP_FMT_MASK		GENMASK(5, 4)
#define CS43130_ASP_FMT_I2S		0x0
#define CS43130_ASP_FMT_LJ		0x1

#define CS43130_INT_HPDET		BIT(0)
#define CS43130_INT_HPUNPLUG		BIT(1)
#define CS43130_INT_XTAL_ERR		BIT(2)

/* Stock DTB passes cirrus,pcm-volume-a/b = 0x28 for both channels */
#define CS43130_PCM_VOL_DEFAULT		0x28
/* Stock DTB passes cirrus,xtal-ibias = 2 */
#define CS43130_XTAL_IBIAS_DEFAULT	0x2

/* DTB reset-gpio = <&pio 14 0>, interrupts = <&eintc 11 2> */
#define CS43130_RESET_GPIO_DEFAULT	14
#define CS43130_EINT_DEFAULT		11
#define CS43130_DEBOUNCE_DEFAULT	100	/* ms, DTB debounce = <0x0b 0x64> */

/* clock ids used by the DAI ops */
#define CS43130_MCLK			0x01
#define CS43130_MCLK_DIV		0x02
#define CS43130_PLL_OUT			0x01

#define CS43130_NUM_SUPPLIES		5

struct cs43130_private {
	struct device *dev;
	struct regmap *regmap;
	struct snd_soc_codec *codec;

	struct regulator_bulk_data supplies[CS43130_NUM_SUPPLIES];
	int reset_gpio;
	int irq;
	int debounce_ms;

	unsigned int mclk;
	unsigned int mclk_div;
	unsigned int sysclk;
	unsigned int xtal_ibias;
	unsigned int pcm_vol_a;
	unsigned int pcm_vol_b;

	bool hpin_switch;
	bool ignore_suspend;
	bool is_master;
	bool dac_mute;
	bool suspended;
};

int cs43130_regmap_write(struct cs43130_private *cs43130, unsigned int reg,
			 unsigned int val);

#endif /* _CS43130_H */
