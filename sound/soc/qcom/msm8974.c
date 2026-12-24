// SPDX-License-Identifier: GPL-2.0-only

#include <linux/input.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include "common.h"
#include "qdsp6/q6afe.h"

#define MSM8974_MI2S_BCLK_RATE	1536000
#define MSM8974_SLIM_MAX_RX_CH	13
#define MSM8974_SLIM_MAX_TX_CH	16

static const unsigned int msm8974_slim_rx_ch[MSM8974_SLIM_MAX_RX_CH] = {
	144, 145, 146, 147, 148, 149, 150, 151, 152, 153, 154, 155, 156,
};

static const unsigned int msm8974_slim_tx_ch[MSM8974_SLIM_MAX_TX_CH] = {
	128, 129, 130, 131, 132, 133, 134, 135, 136, 137, 138, 139, 140, 141, 142, 143,
};

static int msm8974_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd, struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = rate->max = 48000;
	channels->min = channels->max = rtd->dai_link->id == SLIMBUS_0_TX ? 1 : 2;
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, rtd->dai_link->id == SLIMBUS_0_RX ? SNDRV_PCM_FORMAT_S24_LE : SNDRV_PCM_FORMAT_S16_LE);

	return 0;
}

static int msm8974_mi2s_startup(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	ret = snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_BP_FP | SND_SOC_DAIFMT_I2S);
	if (ret)
		return ret;

	ret = snd_soc_dai_set_sysclk(cpu_dai, LPAIF_BIT_CLK, MSM8974_MI2S_BCLK_RATE, 0);
	if (ret)
		dev_err(rtd->card->dev, "failed to enable MI2S bit clock: %d\n", ret);

	return ret;
}

static void msm8974_mi2s_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	ret = snd_soc_dai_set_sysclk(cpu_dai, LPAIF_BIT_CLK, 0, 0);
	if (ret)
		dev_err(rtd->card->dev, "failed to disable MI2S bit clock: %d\n", ret);
}

static const struct snd_soc_ops msm8974_mi2s_ops = {
	.startup = msm8974_mi2s_startup,
	.shutdown = msm8974_mi2s_shutdown,
};

static int msm8974_slim_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);

	return snd_soc_dai_set_channel_map(codec_dai, ARRAY_SIZE(msm8974_slim_tx_ch), msm8974_slim_tx_ch,
					   ARRAY_SIZE(msm8974_slim_rx_ch), msm8974_slim_rx_ch);
}

static int msm8974_slim_hw_params(struct snd_pcm_substream *substream, struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int rx_ch[MSM8974_SLIM_MAX_RX_CH], tx_ch[MSM8974_SLIM_MAX_TX_CH];
	unsigned int rx_ch_cnt = 0, tx_ch_cnt = 0;
	int ret;

	ret = snd_soc_dai_get_channel_map(codec_dai, &tx_ch_cnt, tx_ch, &rx_ch_cnt, rx_ch);
	if (ret) {
		dev_err(rtd->card->dev, "failed to get codec channel map: %d\n", ret);
		return ret;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL, rx_ch_cnt, rx_ch);
	else
		ret = snd_soc_dai_set_channel_map(cpu_dai, tx_ch_cnt, tx_ch, 0, NULL);

	if (ret)
		dev_err(rtd->card->dev, "failed to set cpu channel map: %d\n", ret);

	return ret;
}

static const struct snd_soc_ops msm8974_slim_ops = {
	.hw_params = msm8974_slim_hw_params,
};

static int msm8974_late_probe(struct snd_soc_card *card)
{
	struct snd_soc_jack *jack = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *component;
	int ret;

	if (list_empty(&card->aux_comp_list))
		return 0;

	ret = snd_soc_card_jack_new(card, "Headset Jack", SND_JACK_HEADSET | SND_JACK_BTN_0, jack);
	if (ret)
		return ret;

	snd_jack_set_key(jack->jack, SND_JACK_BTN_0, KEY_PLAYPAUSE);

	for_each_card_auxs(card, component) {
		ret = snd_soc_component_set_jack(component, jack, NULL);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	return 0;
}

static int msm8974_platform_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link *link;
	struct snd_soc_card *card;
	struct snd_soc_jack *jack;
	int ret;
	int i;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	jack = devm_kzalloc(dev, sizeof(*jack), GFP_KERNEL);
	if (!jack)
		return -ENOMEM;

	card->driver_name = "msm8974";
	card->components = "qdsp6";
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->late_probe = msm8974_late_probe;
	snd_soc_card_set_drvdata(card, jack);
	dev_set_drvdata(dev, card);

	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	for_each_card_prelinks(card, i, link) {
		if (!link->no_pcm)
			continue;

		link->be_hw_params_fixup = msm8974_be_hw_params_fixup;

		if (link->id == SLIMBUS_0_RX) {
			link->init = msm8974_slim_init;
			link->ops = &msm8974_slim_ops;
		} else if (link->id == SLIMBUS_0_TX) {
			link->ops = &msm8974_slim_ops;
		} else {
			link->ops = &msm8974_mi2s_ops;
		}
	}

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id msm8974_snd_dt_match[] = {
	{ .compatible = "qcom,msm8974-qdsp6-sndcard" },
	{}
};
MODULE_DEVICE_TABLE(of, msm8974_snd_dt_match);

static struct platform_driver msm8974_snd_driver = {
	.probe = msm8974_platform_probe,
	.driver = {
		.name = "msm-snd-msm8974",
		.of_match_table = msm8974_snd_dt_match,
	},
};
module_platform_driver(msm8974_snd_driver);

MODULE_DESCRIPTION("MSM8974 QDSP6 ASoC Machine Driver");
MODULE_LICENSE("GPL");
