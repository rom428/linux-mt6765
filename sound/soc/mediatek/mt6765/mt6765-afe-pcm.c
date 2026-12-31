// SPDX-License-Identifier: GPL-2.0
/*
 * Audio front end of the MediaTek MT6765
 *
 * Only the playback from the memory (DL1) to the codec of the PMIC (ADDA), and
 * the capture from the codec to the memory (VUL), are supported. Based on the
 * driver of the MT6797.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../common/mtk-afe-fe-dai.h"
#include "../common/mtk-afe-platform-driver.h"
#include "../common/mtk-base-afe.h"
#include "../common/mtk-dai-adda-common.h"
#include "mt6765-reg.h"

enum {
	MT6765_MEMIF_DL1,
	MT6765_MEMIF_VUL,
	MT6765_MEMIF_NUM,
	MT6765_DAI_ADDA = MT6765_MEMIF_NUM,
};

enum {
	MT6765_IRQ_0,
	MT6765_IRQ_1,
	MT6765_IRQ_NUM,
};

/* The order matters: the bus clocks come first */
static const char * const mt6765_afe_clks[] = {
	"infra_sys_audio_clk",
	"top_mux_audio",
	"top_mux_aud_intbus",
	"aud_afe_clk",
};

struct mt6765_afe_private {
	struct clk_bulk_data clks[ARRAY_SIZE(mt6765_afe_clks)];
};

static const struct snd_pcm_hardware mt6765_afe_hardware = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE |
		   SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.period_bytes_min = 256,
	.period_bytes_max = 4 * 48 * 1024,
	.periods_min = 2,
	.periods_max = 256,
	.buffer_bytes_max = 8 * 48 * 1024,
};

static int mt6765_rate_transform(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return 0;
	case 11025:
		return 1;
	case 12000:
		return 2;
	case 16000:
		return 4;
	case 22050:
		return 5;
	case 24000:
		return 6;
	case 32000:
		return 8;
	case 44100:
		return 9;
	case 48000:
		return 10;
	default:
		return -EINVAL;
	}
}

static int mt6765_afe_fs(struct snd_pcm_substream *substream, unsigned int rate)
{
	return mt6765_rate_transform(rate);
}

static const struct mtk_base_memif_data memif_data[MT6765_MEMIF_NUM] = {
	[MT6765_MEMIF_DL1] = {
		.name = "DL1",
		.id = MT6765_MEMIF_DL1,
		.reg_ofs_base = AFE_DL1_BASE,
		.reg_ofs_cur = AFE_DL1_CUR,
		.reg_ofs_end = AFE_DL1_END,
		.fs_reg = AFE_DAC_CON1,
		.fs_shift = DL1_MODE_SFT,
		.fs_maskbit = DL1_MODE_MASK,
		.mono_reg = AFE_DAC_CON1,
		.mono_shift = DL1_DATA_SFT,
		.enable_reg = AFE_DAC_CON0,
		.enable_shift = DL1_ON_SFT,
		.hd_reg = AFE_MEMIF_HD_MODE,
		.hd_shift = DL1_HD_SFT,
		.hd_align_reg = AFE_MEMIF_HDALIGN,
		.hd_align_mshift = DL1_HD_ALIGN_SFT,
		.agent_disable_reg = -1,
		.msb_reg = -1,
	},
	[MT6765_MEMIF_VUL] = {
		.name = "VUL",
		.id = MT6765_MEMIF_VUL,
		.reg_ofs_base = AFE_VUL_BASE,
		.reg_ofs_cur = AFE_VUL_CUR,
		.reg_ofs_end = AFE_VUL_END,
		.fs_reg = AFE_DAC_CON1,
		.fs_shift = VUL_MODE_SFT,
		.fs_maskbit = VUL_MODE_MASK,
		.mono_reg = AFE_DAC_CON1,
		.mono_shift = VUL_DATA_SFT,
		.enable_reg = AFE_DAC_CON0,
		.enable_shift = VUL_ON_SFT,
		.hd_reg = AFE_MEMIF_HD_MODE,
		.hd_shift = VUL_HD_SFT,
		.hd_align_reg = AFE_MEMIF_HDALIGN,
		.hd_align_mshift = VUL_HD_ALIGN_SFT,
		.agent_disable_reg = -1,
		.msb_reg = -1,
	},
};

static const struct mtk_base_irq_data irq_data[MT6765_IRQ_NUM] = {
	[MT6765_IRQ_0] = {
		.id = MT6765_IRQ_0,
		.irq_cnt_reg = AFE_IRQ_MCU_CNT0,
		.irq_cnt_shift = 0,
		.irq_cnt_maskbit = IRQ0_MCU_CNT_MASK,
		.irq_fs_reg = AFE_IRQ_MCU_CON1,
		.irq_fs_shift = IRQ0_MCU_MODE_SFT,
		.irq_fs_maskbit = IRQ0_MCU_MODE_MASK,
		.irq_en_reg = AFE_IRQ_MCU_CON0,
		.irq_en_shift = IRQ0_MCU_SFT,
		.irq_clr_reg = AFE_IRQ_MCU_CLR,
		.irq_clr_shift = IRQ0_MCU_SFT,
	},
	[MT6765_IRQ_1] = {
		.id = MT6765_IRQ_1,
		.irq_cnt_reg = AFE_IRQ_MCU_CNT1,
		.irq_cnt_shift = 0,
		.irq_cnt_maskbit = IRQ1_MCU_CNT_MASK,
		.irq_fs_reg = AFE_IRQ_MCU_CON1,
		.irq_fs_shift = IRQ1_MCU_MODE_SFT,
		.irq_fs_maskbit = IRQ1_MCU_MODE_MASK,
		.irq_en_reg = AFE_IRQ_MCU_CON0,
		.irq_en_shift = IRQ1_MCU_SFT,
		.irq_clr_reg = AFE_IRQ_MCU_CLR,
		.irq_clr_shift = IRQ1_MCU_SFT,
	},
};

/* Every register that is not volatile, so that the cache is always complete */
static const struct reg_sequence mt6765_afe_init_regs[] = {
	{ AFE_DAC_CON0, 0 },
	{ AFE_DAC_CON1, 0 },
	{ AFE_CONN3, 0 },
	{ AFE_CONN4, 0 },
	{ AFE_DL1_BASE, 0 },
	{ AFE_DL1_END, 0 },
	{ AFE_CONN9, 0 },
	{ AFE_CONN10, 0 },
	{ AFE_VUL_BASE, 0 },
	{ AFE_VUL_END, 0 },
	{ AFE_CONN_24BIT, O_ADDA_DL_CH1 | O_ADDA_DL_CH2 | O_VUL_CH1 | O_VUL_CH2 },
	{ AFE_MEMIF_MSB, 0 },
	{ AFE_ADDA_DL_SRC2_CON0, 0 },
	{ AFE_ADDA_DL_SRC2_CON1, DL_2_GAIN_DEFAULT },
	{ AFE_ADDA_UL_SRC_CON0, 0 },
	{ AFE_ADDA_UL_DL_CON0, 0 },
	/* High pass filter of the capture: 35 Hz at 48 kHz */
	{ AFE_ADDA_IIR_COEF_02_01, 0x00000000 },
	{ AFE_ADDA_IIR_COEF_04_03, 0x00003fb8 },
	{ AFE_ADDA_IIR_COEF_06_05, 0x3fb80000 },
	{ AFE_ADDA_IIR_COEF_08_07, 0x3fb80000 },
	{ AFE_ADDA_IIR_COEF_10_09, 0x0000c048 },
	{ AFE_ADDA_PREDIS_CON0, 0 },
	{ AFE_ADDA_PREDIS_CON1, 0 },
	{ AFE_IRQ_MCU_CON0, 0 },
	{ AFE_IRQ_MCU_CON1, 0 },
	{ AFE_IRQ_MCU_CNT0, 0 },
	{ AFE_IRQ_MCU_CNT1, 0 },
	{ AFE_IRQ_MCU_EN, IRQ_MCU_ALL },
	{ AFE_MEMIF_HD_MODE, 0 },
	{ AFE_MEMIF_HDALIGN, MEMIF_NORMAL_MODE },
	{ AFE_ADDA_DL_SDM_DCCOMP_CON, SDM_LEVEL_NORMAL },
	{ AFE_ADDA_MTKAIF_CFG0, 0 },
	{ AFE_AUD_PAD_TOP_CFG, AUD_PAD_RX_FIFO_DEFAULT },
};

static bool mt6765_afe_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case AFE_DL1_CUR:
	case AFE_VUL_CUR:
	case AFE_DAC_MON:
	case AFE_IRQ_MCU_STATUS:
	case AFE_IRQ_MCU_CLR:
	/* Only some bits are known, so read the others from the hardware */
	case AFE_ADDA_TOP_CON0:
	case AFE_ADDA_MTKAIF_RX_CFG0:
		return true;
	default:
		return false;
	}
}

static bool mt6765_afe_accessible_reg(struct device *dev, unsigned int reg)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mt6765_afe_init_regs); i++)
		if (mt6765_afe_init_regs[i].reg == reg)
			return true;

	return mt6765_afe_volatile_reg(dev, reg);
}

static const struct regmap_config mt6765_afe_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = AFE_MAX_REGISTER,
	.readable_reg = mt6765_afe_accessible_reg,
	.writeable_reg = mt6765_afe_accessible_reg,
	.volatile_reg = mt6765_afe_volatile_reg,
	.cache_type = REGCACHE_FLAT_S,
};

static int mt6765_adda_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	unsigned int con0;
	int ret;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		ret = regmap_clear_bits(afe->regmap, AFE_ADDA_TOP_CON0,
					ADDA_UL_EXTERNAL_ADC);
		if (ret)
			return ret;

		ret = regmap_clear_bits(afe->regmap, AFE_ADDA_MTKAIF_RX_CFG0,
					MTKAIF_RX_DMIC);
		if (ret)
			return ret;

		con0 = mtk_adda_ul_rate_transform(afe, rate) << UL_VOICE_MODE_SFT;
		con0 |= UL_IIR_ON;

		/* The enable bit is controlled below, like in the playback */
		return regmap_update_bits(afe->regmap, AFE_ADDA_UL_SRC_CON0,
					  ~(u32)BIT(UL_SRC_ON_SFT), con0);
	}

	con0 = mtk_adda_dl_rate_transform(afe, rate) << DL_2_INPUT_MODE_SFT;
	con0 |= DL_2_UP_SAMPLING_X8 | DL_2_MUTE_OFF | DL_2_GAIN_ON;
	if (rate == 8000 || rate == 16000)
		con0 |= DL_2_VOICE_MODE;

	/* The power management of the audio paths controls the enable bit */
	return regmap_update_bits(afe->regmap, AFE_ADDA_DL_SRC2_CON0,
				  ~(u32)BIT(DL_2_SRC_ON_SFT), con0);
}

static int mt6765_adda_trigger(struct snd_pcm_substream *substream, int cmd,
			       struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	if (substream->stream != SNDRV_PCM_STREAM_CAPTURE)
		return 0;

	/* This FIFO needs the clock of the codec, which is on by now */
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		return regmap_set_bits(afe->regmap, AFE_AUD_PAD_TOP_CFG,
				       AUD_PAD_RX_FIFO_ON);
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		return regmap_clear_bits(afe->regmap, AFE_AUD_PAD_TOP_CFG,
					 AUD_PAD_RX_FIFO_ON);
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops mt6765_adda_ops = {
	.hw_params = mt6765_adda_hw_params,
	.trigger = mt6765_adda_trigger,
};

#define MT6765_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			SNDRV_PCM_FMTBIT_S24_LE |\
			SNDRV_PCM_FMTBIT_S32_LE)

#define MT6765_CAPTURE_RATES (SNDRV_PCM_RATE_8000 |\
			      SNDRV_PCM_RATE_16000 |\
			      SNDRV_PCM_RATE_32000 |\
			      SNDRV_PCM_RATE_48000)

static struct snd_soc_dai_driver mt6765_afe_dais[] = {
	{
		.name = "DL1",
		.id = MT6765_MEMIF_DL1,
		.playback = {
			.stream_name = "DL1",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_48000,
			.formats = MT6765_FORMATS,
		},
		.ops = &mtk_afe_fe_ops,
	}, {
		.name = "UL1",
		.id = MT6765_MEMIF_VUL,
		.capture = {
			.stream_name = "UL1",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MT6765_CAPTURE_RATES,
			.formats = MT6765_FORMATS,
		},
		.ops = &mtk_afe_fe_ops,
	}, {
		.name = "ADDA",
		.id = MT6765_DAI_ADDA,
		.playback = {
			.stream_name = "ADDA Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_48000,
			.formats = MT6765_FORMATS,
		},
		.capture = {
			.stream_name = "ADDA Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MT6765_CAPTURE_RATES,
			.formats = MT6765_FORMATS,
		},
		.ops = &mt6765_adda_ops,
	},
};

static const struct snd_kcontrol_new mt6765_adda_dl_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH1 Switch", AFE_CONN3, I_DL1_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH2 Switch", AFE_CONN3, I_DL1_CH2, 1, 0),
};

static const struct snd_kcontrol_new mt6765_adda_dl_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH1 Switch", AFE_CONN4, I_DL1_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH2 Switch", AFE_CONN4, I_DL1_CH2, 1, 0),
};

static const struct snd_kcontrol_new mt6765_ul1_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH1 Switch", AFE_CONN9, I_ADDA_UL_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH2 Switch", AFE_CONN9, I_ADDA_UL_CH2, 1, 0),
};

static const struct snd_kcontrol_new mt6765_ul1_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH1 Switch", AFE_CONN10, I_ADDA_UL_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH2 Switch", AFE_CONN10, I_ADDA_UL_CH2, 1, 0),
};

enum {
	SUPPLY_SEQ_CLK,
	SUPPLY_SEQ_ADDA_AFE_ON,
	SUPPLY_SEQ_ADDA_DL_ON,
	SUPPLY_SEQ_ADDA_UL_ON,
};

static int mt6765_adda_ul_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	/* One sample at 8 kHz, before the clocks stop */
	usleep_range(125, 135);

	return 0;
}

static const struct snd_soc_dapm_widget mt6765_afe_widgets[] = {
	SND_SOC_DAPM_MIXER("ADDA_DL_CH1", SND_SOC_NOPM, 0, 0,
			   mt6765_adda_dl_ch1_mix,
			   ARRAY_SIZE(mt6765_adda_dl_ch1_mix)),
	SND_SOC_DAPM_MIXER("ADDA_DL_CH2", SND_SOC_NOPM, 0, 0,
			   mt6765_adda_dl_ch2_mix,
			   ARRAY_SIZE(mt6765_adda_dl_ch2_mix)),
	SND_SOC_DAPM_MIXER("UL1_CH1", SND_SOC_NOPM, 0, 0,
			   mt6765_ul1_ch1_mix,
			   ARRAY_SIZE(mt6765_ul1_ch1_mix)),
	SND_SOC_DAPM_MIXER("UL1_CH2", SND_SOC_NOPM, 0, 0,
			   mt6765_ul1_ch2_mix,
			   ARRAY_SIZE(mt6765_ul1_ch2_mix)),

	SND_SOC_DAPM_SUPPLY_S("ADDA Enable", SUPPLY_SEQ_ADDA_AFE_ON,
			      AFE_ADDA_UL_DL_CON0, ADDA_AFE_ON_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("ADDA Playback Enable", SUPPLY_SEQ_ADDA_DL_ON,
			      AFE_ADDA_DL_SRC2_CON0, DL_2_SRC_ON_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("ADDA Capture Enable", SUPPLY_SEQ_ADDA_UL_ON,
			      AFE_ADDA_UL_SRC_CON0, UL_SRC_ON_SFT, 0,
			      mt6765_adda_ul_event, SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_CLOCK_SUPPLY("aud_dac_clk"),
	SND_SOC_DAPM_CLOCK_SUPPLY("aud_dac_predis_clk"),
	SND_SOC_DAPM_CLOCK_SUPPLY("aud_adc_clk"),
	SND_SOC_DAPM_CLOCK_SUPPLY("mtkaif_26m_clk"),
};

static const struct snd_soc_dapm_route mt6765_afe_routes[] = {
	{ "ADDA_DL_CH1", "DL1_CH1 Switch", "DL1" },
	{ "ADDA_DL_CH1", "DL1_CH2 Switch", "DL1" },
	{ "ADDA_DL_CH2", "DL1_CH1 Switch", "DL1" },
	{ "ADDA_DL_CH2", "DL1_CH2 Switch", "DL1" },

	{ "ADDA Playback", NULL, "ADDA_DL_CH1" },
	{ "ADDA Playback", NULL, "ADDA_DL_CH2" },

	{ "ADDA Playback", NULL, "ADDA Enable" },
	{ "ADDA Playback", NULL, "ADDA Playback Enable" },
	{ "ADDA Playback", NULL, "aud_dac_clk" },
	{ "ADDA Playback", NULL, "aud_dac_predis_clk" },
	{ "ADDA Playback", NULL, "mtkaif_26m_clk" },

	{ "UL1_CH1", "ADDA_UL_CH1 Switch", "ADDA Capture" },
	{ "UL1_CH1", "ADDA_UL_CH2 Switch", "ADDA Capture" },
	{ "UL1_CH2", "ADDA_UL_CH1 Switch", "ADDA Capture" },
	{ "UL1_CH2", "ADDA_UL_CH2 Switch", "ADDA Capture" },

	{ "UL1", NULL, "UL1_CH1" },
	{ "UL1", NULL, "UL1_CH2" },

	{ "ADDA Capture", NULL, "ADDA Enable" },
	{ "ADDA Capture", NULL, "ADDA Capture Enable" },
	{ "ADDA Capture", NULL, "aud_adc_clk" },
	{ "ADDA Capture", NULL, "mtkaif_26m_clk" },
};

static int mt6765_afe_component_probe(struct snd_soc_component *component)
{
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);

	snd_soc_component_init_regmap(component, afe->regmap);

	return 0;
}

static const struct snd_soc_component_driver mt6765_afe_component = {
	.name = "mt6765-afe-pcm-dai",
	.probe = mt6765_afe_component_probe,
	.dapm_widgets = mt6765_afe_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6765_afe_widgets),
	.dapm_routes = mt6765_afe_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6765_afe_routes),
};

static irqreturn_t mt6765_afe_irq_handler(int irq, void *data)
{
	struct mtk_base_afe *afe = data;
	unsigned int status;
	int i;

	if (regmap_read(afe->regmap, AFE_IRQ_MCU_STATUS, &status))
		return IRQ_NONE;

	status &= IRQ_MCU_ALL;
	if (!status)
		return IRQ_NONE;

	regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, status);

	for (i = 0; i < afe->memif_size; i++) {
		struct mtk_base_afe_memif *memif = &afe->memif[i];
		const struct mtk_base_irq_data *irq;

		if (!memif->substream || memif->irq_usage < 0)
			continue;

		irq = afe->irqs[memif->irq_usage].irq_data;
		if (status & BIT(irq->irq_en_shift))
			snd_pcm_period_elapsed(memif->substream);
	}

	return IRQ_HANDLED;
}

static int mt6765_afe_runtime_suspend(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6765_afe_private *priv = afe->platform_priv;
	unsigned int val;

	regmap_clear_bits(afe->regmap, AFE_DAC_CON0, AFE_ON);
	if (regmap_read_poll_timeout(afe->regmap, AFE_DAC_MON, val,
				     !(val & AFE_ON_RETM), 20, 100000))
		dev_warn(dev, "The audio front end did not stop\n");

	regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, IRQ_MCU_CLR_ALL);

	regcache_cache_only(afe->regmap, true);
	regcache_mark_dirty(afe->regmap);

	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);

	return 0;
}

static int mt6765_afe_runtime_resume(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6765_afe_private *priv = afe->platform_priv;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return ret;

	regcache_cache_only(afe->regmap, false);
	ret = regcache_sync(afe->regmap);
	if (!ret)
		ret = regmap_set_bits(afe->regmap, AFE_DAC_CON0, AFE_ON);
	if (ret) {
		regcache_cache_only(afe->regmap, true);
		regcache_mark_dirty(afe->regmap);
		clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);
	}

	return ret;
}

static int mt6765_afe_init_hw(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *priv = afe->platform_priv;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(afe->regmap, mt6765_afe_init_regs,
				     ARRAY_SIZE(mt6765_afe_init_regs));
	if (!ret)
		ret = regmap_write(afe->regmap, AFE_IRQ_MCU_CLR,
				   IRQ_MCU_CLR_ALL);

	/* The runtime resume writes the registers again */
	regcache_cache_only(afe->regmap, true);
	regcache_mark_dirty(afe->regmap);
	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);

	return ret;
}

static int mt6765_afe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6765_afe_private *priv;
	struct mtk_base_afe *afe;
	int i, irq, ret;

	afe = devm_kzalloc(dev, sizeof(*afe), GFP_KERNEL);
	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!afe || !priv)
		return -ENOMEM;

	afe->dev = dev;
	afe->platform_priv = priv;
	afe->mtk_afe_hardware = &mt6765_afe_hardware;
	afe->memif_fs = mt6765_afe_fs;
	afe->irq_fs = mt6765_afe_fs;
	mutex_init(&afe->irq_alloc_lock);
	platform_set_drvdata(pdev, afe);

	for (i = 0; i < ARRAY_SIZE(priv->clks); i++)
		priv->clks[i].id = mt6765_afe_clks[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get the clocks\n");

	afe->base_addr = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(afe->base_addr))
		return PTR_ERR(afe->base_addr);

	afe->regmap = devm_regmap_init_mmio(dev, afe->base_addr,
					    &mt6765_afe_regmap_config);
	if (IS_ERR(afe->regmap))
		return PTR_ERR(afe->regmap);

	afe->memif_size = MT6765_MEMIF_NUM;
	afe->memif = devm_kcalloc(dev, afe->memif_size, sizeof(*afe->memif),
				  GFP_KERNEL);
	afe->irqs_size = MT6765_IRQ_NUM;
	afe->irqs = devm_kcalloc(dev, afe->irqs_size, sizeof(*afe->irqs),
				 GFP_KERNEL);
	if (!afe->memif || !afe->irqs)
		return -ENOMEM;

	for (i = 0; i < afe->memif_size; i++) {
		afe->memif[i].data = &memif_data[i];
		afe->memif[i].irq_usage = -1;
	}
	for (i = 0; i < afe->irqs_size; i++)
		afe->irqs[i].irq_data = &irq_data[i];

	ret = mt6765_afe_init_hw(afe);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to start the hardware\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, mt6765_afe_irq_handler, 0,
			       dev_name(dev), afe);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request the IRQ\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(dev, &mtk_afe_pcm_platform,
					      NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register the platform\n");

	ret = devm_snd_soc_register_component(dev, &mt6765_afe_component,
					      mt6765_afe_dais,
					      ARRAY_SIZE(mt6765_afe_dais));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register the DAIs\n");

	return 0;
}

static const struct dev_pm_ops mt6765_afe_pm_ops = {
	RUNTIME_PM_OPS(mt6765_afe_runtime_suspend,
		       mt6765_afe_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id mt6765_afe_of_match[] = {
	{ .compatible = "mediatek,mt6765-afe-pcm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6765_afe_of_match);

static struct platform_driver mt6765_afe_driver = {
	.driver = {
		.name = "mt6765-afe-pcm",
		.of_match_table = mt6765_afe_of_match,
		.pm = pm_ptr(&mt6765_afe_pm_ops),
	},
	.probe = mt6765_afe_probe,
};
module_platform_driver(mt6765_afe_driver);

MODULE_DESCRIPTION("MediaTek MT6765 audio front end driver");
MODULE_LICENSE("GPL");
