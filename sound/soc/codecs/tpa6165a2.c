// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TPA6165A2 headset detection and headphone amplifier
 *
 * Based on the downstream Motorola driver (sound/soc/codecs/tpa6165a2.c),
 * Copyright (C) 2012-2013 Motorola Mobility LLC
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define TPA6165_REG_STATUS1		0x00
#define TPA6165_REG_STATUS2		0x01
#define TPA6165_REG_STATUS3		0x02
#define TPA6165_REG_INT_MASK1		0x04
#define TPA6165_REG_INT_MASK2		0x05
#define TPA6165_REG_HPH_VOL1		0x07
#define TPA6165_REG_HPH_VOL2		0x08
#define TPA6165_REG_MICB_CTL		0x09
#define TPA6165_REG_REV_ID		0x0b
#define TPA6165_REG_RSVD1		0x12
#define TPA6165_REG_RSVD2		0x13
#define TPA6165_REG_KEYSCAN_DEBOUNCE	0x15
#define TPA6165_REG_KEYSCAN_DELAY	0x16
#define TPA6165_REG_JACK_DETECT_HW1	0x18
#define TPA6165_REG_ACC_STATE		0x19
#define TPA6165_REG_JACK_DETECT_HW2	0x1a
#define TPA6165_REG_CLK_CTL		0x1c
#define TPA6165_REG_ENABLE1		0x1d
#define TPA6165_REG_ENABLE2		0x1e
#define TPA6165_REG_TEST_ADDR		0x66
#define TPA6165_REG_TEST_DATA		0x6f

#define TPA6165_STATUS1_JACK_DETECT	BIT(7)
#define TPA6165_STATUS1_DET_DONE	BIT(6)
#define TPA6165_STATUS1_VOL_SLEW_DONE	BIT(5)
#define TPA6165_STATUS1_JACK_SENSE	BIT(2)
#define TPA6165_STATUS1_JACK_BUTTON	BIT(1)
#define TPA6165_STATUS2_MULTI_BUTTON	BIT(2)
#define TPA6165_STATUS2_PRESS		BIT(1)
#define TPA6165_STATUS3_DEVICE_RESET	BIT(3)

#define TPA6165_INT_MASK1_VOL_SLEW	BIT(5)
#define TPA6165_INT_MASK1_DEFAULT	0xc2
#define TPA6165_INT_MASK2_DEFAULT	0x04

#define TPA6165_ENABLE1_SLEEP		BIT(6)
#define TPA6165_ENABLE2_LEFT_RIGHT	GENMASK(7, 6)
#define TPA6165_ENABLE2_MIC_BIAS	BIT(4)
#define TPA6165_ENABLE2_MIC_AMP		BIT(3)
#define TPA6165_ENABLE2_MODE		GENMASK(1, 0)

#define TPA6165_CLK_CTL_BUTTON_DETECT	BIT(7)

#define TPA6165_ACC_STATE_FORCE		BIT(7)
#define TPA6165_ACC_STATE_TYPE		GENMASK(6, 0)

#define TPA6165_ACC_STEREO_MIC_ON_SLEEVE	0x01
#define TPA6165_ACC_STEREO_MIC_ON_RING		0x02
#define TPA6165_ACC_MONO_MIC_ON_SLEEVE1		0x0a
#define TPA6165_ACC_MONO_MIC_ON_RING3		0x0f
#define TPA6165_ACC_STEREO_HEADPHONE1		0x10
#define TPA6165_ACC_STEREO_HEADPHONE2		0x11
#define TPA6165_ACC_STEREO_HEADPHONE3		0x12
#define TPA6165_ACC_STEREO_LINEOUT1		0x1a
#define TPA6165_ACC_STEREO_LINEOUT2		0x1b
#define TPA6165_ACC_STEREO_LINEOUT3		0x1c
#define TPA6165_ACC_STEREO_LINEOUT4		0x1f

#define TPA6165_SPECIAL_HS_CHECK_MS	100

enum tpa6165_power_state {
	TPA6165_SLEEP,
	TPA6165_SPECIAL_SLEEP,
	TPA6165_WAKEUP,
};

struct tpa6165 {
	struct device *dev;
	struct regmap *regmap;
	struct snd_soc_jack *jack;
	struct mutex lock;

	enum tpa6165_power_state power_state;
	unsigned int status1;
	unsigned int status2;
	unsigned int status3;
	unsigned int acc_state;
	int jack_type;

	bool amp_on;
	bool inserted;
	bool special_hs;
	bool button_detect;
	bool button_pressed;
};

static const char * const tpa6165_supplies[] = {
	"vdd", "micvdd",
};

static const struct reg_sequence tpa6165_reg_defaults[] = {
	{ TPA6165_REG_ENABLE2, 0x39 },
	{ TPA6165_REG_INT_MASK1, TPA6165_INT_MASK1_DEFAULT },
	{ TPA6165_REG_INT_MASK2, TPA6165_INT_MASK2_DEFAULT },
	{ TPA6165_REG_HPH_VOL1, 0xb9 },
	{ TPA6165_REG_HPH_VOL2, 0x39 },
	{ TPA6165_REG_MICB_CTL, 0x04 },
	{ TPA6165_REG_RSVD1, 0x01 },
	{ TPA6165_REG_RSVD2, 0x45 },
	{ TPA6165_REG_KEYSCAN_DEBOUNCE, 0xff },
	{ TPA6165_REG_KEYSCAN_DELAY, 0x00 },
	{ TPA6165_REG_JACK_DETECT_HW1, 0x80 },
	{ TPA6165_REG_JACK_DETECT_HW2, 0x95 },
	{ TPA6165_REG_CLK_CTL, 0x00 },
	{ TPA6165_REG_ENABLE1, 0xc0 },
};

static void tpa6165_set_power_state(struct tpa6165 *tpa, enum tpa6165_power_state state)
{
	switch (state) {
	case TPA6165_SPECIAL_SLEEP:
		regmap_clear_bits(tpa->regmap, TPA6165_REG_ENABLE1, TPA6165_ENABLE1_SLEEP);
		regmap_update_bits(tpa->regmap, TPA6165_REG_ENABLE2,
				   TPA6165_ENABLE2_MODE | TPA6165_ENABLE2_LEFT_RIGHT | TPA6165_ENABLE2_MIC_AMP |
				   TPA6165_ENABLE2_MIC_BIAS, TPA6165_ENABLE2_MIC_BIAS);
		break;
	case TPA6165_SLEEP:
		regmap_set_bits(tpa->regmap, TPA6165_REG_ENABLE1, TPA6165_ENABLE1_SLEEP);
		regmap_update_bits(tpa->regmap, TPA6165_REG_ENABLE2, TPA6165_ENABLE2_MODE, 1);
		break;
	case TPA6165_WAKEUP:
		regmap_update_bits(tpa->regmap, TPA6165_REG_ENABLE2, TPA6165_ENABLE2_MODE, 1);
		regmap_clear_bits(tpa->regmap, TPA6165_REG_ENABLE1, TPA6165_ENABLE1_SLEEP);
		break;
	}

	tpa->power_state = state;
}

static void tpa6165_idle(struct tpa6165 *tpa)
{
	if (tpa->inserted)
		tpa6165_set_power_state(tpa, TPA6165_SPECIAL_SLEEP);
	else
		tpa6165_set_power_state(tpa, TPA6165_SLEEP);
}

static void tpa6165_set_button_detect(struct tpa6165 *tpa, bool enable)
{
	regmap_update_bits(tpa->regmap, TPA6165_REG_CLK_CTL, TPA6165_CLK_CTL_BUTTON_DETECT,
			   enable ? TPA6165_CLK_CTL_BUTTON_DETECT : 0);
	regmap_write(tpa->regmap, TPA6165_REG_TEST_ADDR, 0xf1);
	regmap_write(tpa->regmap, TPA6165_REG_TEST_DATA, enable ? 0x01 : 0x00);
	regmap_write(tpa->regmap, TPA6165_REG_TEST_ADDR, 0x00);

	tpa->button_detect = enable;
}

static void tpa6165_read_status(struct tpa6165 *tpa)
{
	regmap_read(tpa->regmap, TPA6165_REG_STATUS1, &tpa->status1);
	regmap_read(tpa->regmap, TPA6165_REG_STATUS2, &tpa->status2);
	regmap_read(tpa->regmap, TPA6165_REG_STATUS3, &tpa->status3);
	regmap_read(tpa->regmap, TPA6165_REG_ACC_STATE, &tpa->acc_state);
}

static void tpa6165_force_acc_type(struct tpa6165 *tpa, unsigned int type)
{
	regmap_write(tpa->regmap, TPA6165_REG_ACC_STATE, type);
	regmap_write(tpa->regmap, TPA6165_REG_ACC_STATE, TPA6165_ACC_STATE_FORCE | type);
}

static void tpa6165_mask_irqs(struct tpa6165 *tpa, bool mask)
{
	regmap_write(tpa->regmap, TPA6165_REG_INT_MASK1, mask ? 0 : TPA6165_INT_MASK1_DEFAULT);
	regmap_write(tpa->regmap, TPA6165_REG_INT_MASK2, mask ? 0 : TPA6165_INT_MASK2_DEFAULT);
}

static int tpa6165_get_jack_type(struct tpa6165 *tpa)
{
	unsigned int acc = FIELD_GET(TPA6165_ACC_STATE_TYPE, tpa->acc_state);
	int type;

	switch (acc) {
	case TPA6165_ACC_STEREO_MIC_ON_SLEEVE:
		if (tpa->special_hs)
			return SND_JACK_HEADSET;

		tpa6165_mask_irqs(tpa, true);
		msleep(TPA6165_SPECIAL_HS_CHECK_MS);
		tpa6165_read_status(tpa);

		if (tpa->status1 & TPA6165_STATUS1_JACK_DETECT) {
			type = SND_JACK_HEADSET;
		} else {
			tpa->special_hs = true;
			type = 0;
			tpa6165_set_power_state(tpa, TPA6165_WAKEUP);
		}

		tpa6165_mask_irqs(tpa, false);
		break;
	case TPA6165_ACC_STEREO_MIC_ON_RING:
	case TPA6165_ACC_MONO_MIC_ON_SLEEVE1 ... TPA6165_ACC_MONO_MIC_ON_RING3:
		type = SND_JACK_HEADSET;
		break;
	case TPA6165_ACC_STEREO_HEADPHONE2:
	case TPA6165_ACC_STEREO_HEADPHONE3:
		tpa6165_force_acc_type(tpa, TPA6165_ACC_STEREO_HEADPHONE1);
		fallthrough;
	case TPA6165_ACC_STEREO_HEADPHONE1:
		type = SND_JACK_HEADPHONE;
		break;
	case TPA6165_ACC_STEREO_LINEOUT2:
	case TPA6165_ACC_STEREO_LINEOUT3:
	case TPA6165_ACC_STEREO_LINEOUT4:
		tpa6165_force_acc_type(tpa, TPA6165_ACC_STEREO_LINEOUT1);
		fallthrough;
	case TPA6165_ACC_STEREO_LINEOUT1:
		type = SND_JACK_HEADPHONE;
		break;
	default:
		dev_info(tpa->dev, "unsupported accessory type %#x\n", acc);
		type = 0;
		break;
	}

	if (acc != TPA6165_ACC_STEREO_MIC_ON_SLEEVE)
		tpa->special_hs = false;

	if (type && tpa->amp_on)
		tpa6165_set_power_state(tpa, TPA6165_WAKEUP);
	else if (type == SND_JACK_HEADSET)
		tpa6165_set_power_state(tpa, TPA6165_SPECIAL_SLEEP);

	return type;
}

static void tpa6165_report_button(struct tpa6165 *tpa)
{
	bool pressed = tpa->status2 & TPA6165_STATUS2_PRESS;

	if (tpa->status1 & TPA6165_STATUS1_JACK_BUTTON) {
		if (!tpa->button_detect) {
			tpa6165_set_power_state(tpa, TPA6165_WAKEUP);
			tpa6165_set_button_detect(tpa, true);
			return;
		}

		if (pressed && !tpa->button_pressed) {
			snd_soc_jack_report(tpa->jack, SND_JACK_BTN_0, SND_JACK_BTN_0);
			tpa->button_pressed = true;
		} else if (!pressed && tpa->button_pressed) {
			snd_soc_jack_report(tpa->jack, 0, SND_JACK_BTN_0);
			tpa->button_pressed = false;

			if (!tpa->amp_on)
				tpa6165_idle(tpa);

			tpa6165_set_button_detect(tpa, false);
		}
	} else if ((tpa->status2 & TPA6165_STATUS2_MULTI_BUTTON) && tpa->button_detect && !tpa->amp_on) {
		tpa6165_idle(tpa);
		tpa6165_set_button_detect(tpa, false);
	}
}

static void tpa6165_detect(struct tpa6165 *tpa)
{
	bool detected;

	tpa6165_read_status(tpa);

	detected = tpa->status1 & TPA6165_STATUS1_JACK_DETECT;

	if (tpa->status3 & TPA6165_STATUS3_DEVICE_RESET) {
		dev_warn(tpa->dev, "device reset, reinitializing\n");
		regmap_multi_reg_write(tpa->regmap, tpa6165_reg_defaults, ARRAY_SIZE(tpa6165_reg_defaults));
	}

	if (detected && !tpa->inserted) {
		tpa->jack_type = tpa6165_get_jack_type(tpa);

		if (tpa->jack_type) {
			tpa->inserted = true;
			snd_soc_jack_report(tpa->jack, tpa->jack_type, SND_JACK_HEADSET);
		}
	} else if (!detected && tpa->inserted) {
		tpa->inserted = false;
		tpa->jack_type = 0;
		snd_soc_jack_report(tpa->jack, 0, SND_JACK_HEADSET | SND_JACK_BTN_0);

		tpa->button_pressed = false;
		tpa->special_hs = false;
		tpa6165_set_button_detect(tpa, false);
		tpa6165_set_power_state(tpa, TPA6165_SLEEP);
	} else if (detected) {
		tpa6165_report_button(tpa);
	}

	if (tpa->status1 & TPA6165_STATUS1_VOL_SLEW_DONE) {
		if (!tpa->amp_on && !tpa->button_detect)
			tpa6165_idle(tpa);

		regmap_clear_bits(tpa->regmap, TPA6165_REG_INT_MASK1, TPA6165_INT_MASK1_VOL_SLEW);
	}
}

static irqreturn_t tpa6165_irq_thread(int irq, void *data)
{
	struct tpa6165 *tpa = data;

	mutex_lock(&tpa->lock);

	if (tpa->jack)
		tpa6165_detect(tpa);
	else
		tpa6165_read_status(tpa);

	mutex_unlock(&tpa->lock);

	return IRQ_HANDLED;
}

static int tpa6165_amp_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct tpa6165 *tpa = snd_soc_component_get_drvdata(comp);
	unsigned int en2;

	mutex_lock(&tpa->lock);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		tpa->amp_on = true;

		if (tpa->inserted)
			tpa6165_set_power_state(tpa, TPA6165_WAKEUP);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		tpa->amp_on = false;

		regmap_read(tpa->regmap, TPA6165_REG_ENABLE2, &en2);

		if ((en2 & TPA6165_ENABLE2_LEFT_RIGHT) && tpa->power_state == TPA6165_WAKEUP) {
			regmap_set_bits(tpa->regmap, TPA6165_REG_INT_MASK1, TPA6165_INT_MASK1_VOL_SLEW);
			regmap_clear_bits(tpa->regmap, TPA6165_REG_ENABLE2,
					  TPA6165_ENABLE2_MODE | TPA6165_ENABLE2_LEFT_RIGHT);
		}
		break;
	}

	mutex_unlock(&tpa->lock);

	return 0;
}

static int tpa6165_set_jack(struct snd_soc_component *comp, struct snd_soc_jack *jack, void *data)
{
	struct tpa6165 *tpa = snd_soc_component_get_drvdata(comp);

	mutex_lock(&tpa->lock);

	tpa->jack = jack;

	if (jack)
		tpa6165_detect(tpa);

	mutex_unlock(&tpa->lock);

	return 0;
}

static const struct snd_soc_dapm_widget tpa6165_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("INL"),
	SND_SOC_DAPM_INPUT("INR"),
	SND_SOC_DAPM_SUPPLY("Amp", SND_SOC_NOPM, 0, 0, tpa6165_amp_event, SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("HPL"),
	SND_SOC_DAPM_OUTPUT("HPR"),
};

static const struct snd_soc_dapm_route tpa6165_dapm_routes[] = {
	{ "HPL", NULL, "INL" },
	{ "HPR", NULL, "INR" },
	{ "HPL", NULL, "Amp" },
	{ "HPR", NULL, "Amp" },
};

static const struct snd_soc_component_driver tpa6165_component_drv = {
	.set_jack = tpa6165_set_jack,
	.dapm_widgets = tpa6165_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(tpa6165_dapm_widgets),
	.dapm_routes = tpa6165_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(tpa6165_dapm_routes),
};

static const struct regmap_config tpa6165_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = TPA6165_REG_TEST_DATA,
	.cache_type = REGCACHE_NONE,
};

static int tpa6165_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct tpa6165 *tpa;
	unsigned int rev;
	int ret;

	tpa = devm_kzalloc(dev, sizeof(*tpa), GFP_KERNEL);
	if (!tpa)
		return -ENOMEM;

	tpa->dev = dev;
	mutex_init(&tpa->lock);
	i2c_set_clientdata(client, tpa);

	tpa->regmap = devm_regmap_init_i2c(client, &tpa6165_regmap_config);
	if (IS_ERR(tpa->regmap))
		return dev_err_probe(dev, PTR_ERR(tpa->regmap), "failed to init regmap\n");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(tpa6165_supplies), tpa6165_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	usleep_range(10000, 11000);

	ret = regmap_read(tpa->regmap, TPA6165_REG_REV_ID, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read revision\n");

	dev_info(dev, "TPA6165A2 revision %#x\n", rev);

	ret = regmap_multi_reg_write(tpa->regmap, tpa6165_reg_defaults, ARRAY_SIZE(tpa6165_reg_defaults));
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize registers\n");

	tpa->power_state = TPA6165_SLEEP;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, tpa6165_irq_thread, IRQF_ONESHOT, "tpa6165", tpa);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	devm_device_init_wakeup(dev);
	devm_pm_set_wake_irq(dev, client->irq);

	return devm_snd_soc_register_component(dev, &tpa6165_component_drv, NULL, 0);
}

static const struct of_device_id tpa6165_of_match[] = {
	{ .compatible = "ti,tpa6165a2" },
	{}
};
MODULE_DEVICE_TABLE(of, tpa6165_of_match);

static const struct i2c_device_id tpa6165_i2c_id[] = {
	{ "tpa6165a2" },
	{}
};
MODULE_DEVICE_TABLE(i2c, tpa6165_i2c_id);

static struct i2c_driver tpa6165_i2c_driver = {
	.driver = {
		.name = "tpa6165a2",
		.of_match_table = tpa6165_of_match,
	},
	.probe = tpa6165_probe,
	.id_table = tpa6165_i2c_id,
};
module_i2c_driver(tpa6165_i2c_driver);

MODULE_DESCRIPTION("TI TPA6165A2 headset detection and amplifier driver");
MODULE_LICENSE("GPL");
