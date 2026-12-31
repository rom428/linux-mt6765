// SPDX-License-Identifier: GPL-2.0
/*
 * Sound card of the MediaTek MT6765 with the codec of the MT6357 PMIC
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/soc.h>

SND_SOC_DAILINK_DEFS(playback,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture,
	DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(primary_codec,
	DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "mt6357-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link mt6765_mt6357_dai_links[] = {
	/* Front ends */
	{
		.name = "Playback",
		.stream_name = "Playback",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback),
	},
	{
		.name = "Capture",
		.stream_name = "Capture",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture),
	},
	/* Back end */
	{
		.name = "Primary Codec",
		.no_pcm = 1,
		SND_SOC_DAILINK_REG(primary_codec),
	},
};

static const struct snd_soc_dapm_widget mt6765_mt6357_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
};

static const struct snd_kcontrol_new mt6765_mt6357_controls[] = {
	SOC_DAPM_PIN_SWITCH("Speaker"),
};

static struct snd_soc_card mt6765_mt6357_card = {
	.name = "mt6765-mt6357",
	.owner = THIS_MODULE,
	.dai_link = mt6765_mt6357_dai_links,
	.num_links = ARRAY_SIZE(mt6765_mt6357_dai_links),
	.dapm_widgets = mt6765_mt6357_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6765_mt6357_widgets),
	.controls = mt6765_mt6357_controls,
	.num_controls = ARRAY_SIZE(mt6765_mt6357_controls),
};

static void mt6765_mt6357_put_node(void *node)
{
	of_node_put(node);
}

static struct device_node *mt6765_mt6357_get_node(struct device *dev,
						  const char *name)
{
	struct device_node *node = of_parse_phandle(dev->of_node, name, 0);
	int ret;

	if (!node)
		return ERR_PTR(dev_err_probe(dev, -EINVAL, "Missing %s\n", name));

	ret = devm_add_action_or_reset(dev, mt6765_mt6357_put_node, node);
	if (ret)
		return ERR_PTR(ret);

	return node;
}

static int mt6765_mt6357_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &mt6765_mt6357_card;
	struct device_node *platform, *codec;
	struct snd_soc_dai_link *link;
	struct device *dev = &pdev->dev;
	int i, ret;

	card->dev = dev;

	platform = mt6765_mt6357_get_node(dev, "mediatek,platform");
	if (IS_ERR(platform))
		return PTR_ERR(platform);

	codec = mt6765_mt6357_get_node(dev, "mediatek,audio-codec");
	if (IS_ERR(codec))
		return PTR_ERR(codec);

	for_each_card_prelinks(card, i, link) {
		link->platforms->of_node = platform;
		if (link->no_pcm)
			link->codecs->of_node = codec;
	}

	ret = snd_soc_of_parse_aux_devs(card, "aux-devs");
	if (ret)
		return dev_err_probe(dev, ret, "Failed to parse aux-devs\n");

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		return ret;

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register the card\n");

	return 0;
}

static const struct of_device_id mt6765_mt6357_of_match[] = {
	{ .compatible = "mediatek,mt6765-mt6357-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6765_mt6357_of_match);

static struct platform_driver mt6765_mt6357_driver = {
	.driver = {
		.name = "mt6765-mt6357",
		.of_match_table = mt6765_mt6357_of_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = mt6765_mt6357_probe,
};
module_platform_driver(mt6765_mt6357_driver);

MODULE_DESCRIPTION("MediaTek MT6765 sound card with the MT6357 codec");
MODULE_LICENSE("GPL");
