// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm WCD9320 (Taiko) audio codec, SLIMbus interface
 *
 * Register sequences are taken from the downstream Qualcomm driver (sound/soc/codecs/wcd9320.c,
 * wcd9xxx-common.c, wcd9xxx-resmgr.c), Copyright (c) 2012-2014, The Linux Foundation.
 * The SLIMbus and regmap handling follows wcd9335.c, Copyright (c) 2017-2018, Linaro Limited.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/slimbus.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>

#include "wcd9320.h"

#define WCD9320_RATES_MASK	(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_32000 | \
				 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000)
#define WCD9320_FORMATS		(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE)

#define WCD9320_RX_START		16
#define WCD9320_RX_MAX			13
#define WCD9320_NUM_INTERPOLATORS	7
#define WCD9320_SLIM_NUM_PORT_REG	3

#define WCD9320_SLIM_RX_CH(p)		{ .port = (p) + WCD9320_RX_START, .shift = (p) }
#define WCD9320_SLIM_WATER_MARK_12BYTES	2
#define WCD9320_SLIM_PORT_ENABLE	1
#define WCD9320_SLIM_WATER_MARK_VAL	((WCD9320_SLIM_WATER_MARK_12BYTES << 1) | WCD9320_SLIM_PORT_ENABLE)
#define WCD9320_SLIM_IRQ_OVERFLOW	BIT(0)
#define WCD9320_SLIM_IRQ_UNDERFLOW	BIT(1)

#define WCD9320_IRQ_SLIMBUS		0

#define WCD9320_CHIP_ID_MAJOR_LO	0x02
#define WCD9320_CHIP_ID_MAJOR_HI	0x01
#define WCD9320_CHIP_ID_MINOR_V2	0x01

#define WCD9320_HPH_PA_SETTLE_US	13000
#define WCD9320_BUCK_SETTLE_US		50
#define WCD9320_NCP_SETTLE_US		50
#define WCD9320_BUCK_VREF_0P494V	0x3f
#define WCD9320_NCP_FCLK_LEVEL_8	0x08

#define WCD9320_CLSH_STATE_HPHL		BIT(1)
#define WCD9320_CLSH_STATE_HPHR		BIT(2)

enum {
	AIF1_PB = 0,
	AIF2_PB,
	AIF3_PB,
	NUM_CODEC_DAIS,
};

struct wcd9320_slim_ch {
	u32 ch_num;
	u16 port;
	u16 shift;
	struct list_head list;
};

struct wcd9320_slim_dai {
	struct list_head slim_ch_list;
	struct slim_stream_config sconfig;
	struct slim_stream_runtime *sruntime;
};

struct wcd9320_codec {
	struct device *dev;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;

	struct slim_device *slim;
	struct slim_device *slim_ifc_dev;
	struct regmap *regmap;
	struct regmap *if_regmap;
	struct regmap_irq_chip_data *irq_data;

	struct wcd9320_slim_ch rx_chs[WCD9320_RX_MAX];
	unsigned int rx_port_value[WCD9320_RX_MAX];
	struct wcd9320_slim_dai dai[NUM_CODEC_DAIS];

	u8 clsh_state;
};

static const char * const wcd9320_supplies[] = {
	"vdd-buck", "vdd-tx-h", "vdd-rx-h", "vddpx-1", "vdd-a-1p2v", "vddcx-1", "vddcx-2",
};

static const struct wcd9320_slim_ch wcd9320_rx_chs[WCD9320_RX_MAX] = {
	WCD9320_SLIM_RX_CH(0),
	WCD9320_SLIM_RX_CH(1),
	WCD9320_SLIM_RX_CH(2),
	WCD9320_SLIM_RX_CH(3),
	WCD9320_SLIM_RX_CH(4),
	WCD9320_SLIM_RX_CH(5),
	WCD9320_SLIM_RX_CH(6),
	WCD9320_SLIM_RX_CH(7),
	WCD9320_SLIM_RX_CH(8),
	WCD9320_SLIM_RX_CH(9),
	WCD9320_SLIM_RX_CH(10),
	WCD9320_SLIM_RX_CH(11),
	WCD9320_SLIM_RX_CH(12),
};

struct wcd9320_reg_mask_val {
	u16 reg;
	u8 mask;
	u8 val;
};

static const struct wcd9320_reg_mask_val wcd9320_reg_defaults[] = {
	{ WCD9320_CHIP_CTL, 0xff, 0x02 },
	{ WCD9320_CDC_CLK_POWER_CTL, 0xff, 0x03 },
	{ WCD9320_RX_EAR_CMBUFF, 0xff, 0x05 },
	{ WCD9320_CDC_RX1_B5_CTL, 0xff, 0x78 },
	{ WCD9320_CDC_RX2_B5_CTL, 0xff, 0x78 },
	{ WCD9320_CDC_RX3_B5_CTL, 0xff, 0x78 },
	{ WCD9320_CDC_RX4_B5_CTL, 0xff, 0x78 },
	{ WCD9320_CDC_RX5_B5_CTL, 0xff, 0x78 },
	{ WCD9320_CDC_RX6_B5_CTL, 0xff, 0x78 },
	{ WCD9320_CDC_RX7_B5_CTL, 0xff, 0x78 },
	{ WCD9320_CDC_RX1_B6_CTL, 0xff, 0xa0 },
	{ WCD9320_CDC_RX2_B6_CTL, 0xff, 0xa0 },
	{ WCD9320_CDC_RX3_B6_CTL, 0xff, 0x80 },
	{ WCD9320_CDC_RX4_B6_CTL, 0xff, 0x80 },
	{ WCD9320_CDC_RX5_B6_CTL, 0xff, 0x80 },
	{ WCD9320_CDC_RX6_B6_CTL, 0xff, 0x80 },
	{ WCD9320_CDC_RX7_B6_CTL, 0xff, 0x80 },
	{ WCD9320_MAD_ANA_CTRL, 0xff, 0xf1 },
	{ WCD9320_CDC_MAD_MAIN_CTL_1, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_MAIN_CTL_2, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_1, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_2, 0xff, 0x03 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_3, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_4, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_5, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_6, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_7, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_CTL_8, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_IIR_CTL_PTR, 0xff, 0x00 },
	{ WCD9320_CDC_MAD_AUDIO_IIR_CTL_VAL, 0xff, 0x40 },
	{ WCD9320_CDC_DEBUG_B7_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_CLK_OTHR_RESET_B1_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_CLK_OTHR_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_CONN_MAD, 0xff, 0x01 },
	{ WCD9320_RX_HPH_BIAS_PA, 0xff, 0x55 },
	{ WCD9320_BUCK_CTRL_CCL_4, 0xff, 0x51 },
	{ WCD9320_BUCK_CTRL_CCL_1, 0xff, 0x5b },

	{ WCD9320_CDC_TX_1_GAIN, 0xff, 0x02 },
	{ WCD9320_CDC_TX_2_GAIN, 0xff, 0x02 },
	{ WCD9320_CDC_TX_1_2_ADC_IB, 0xff, 0x44 },
	{ WCD9320_CDC_TX_3_GAIN, 0xff, 0x02 },
	{ WCD9320_CDC_TX_4_GAIN, 0xff, 0x02 },
	{ WCD9320_CDC_TX_3_4_ADC_IB, 0xff, 0x44 },
	{ WCD9320_CDC_TX_5_GAIN, 0xff, 0x02 },
	{ WCD9320_CDC_TX_6_GAIN, 0xff, 0x02 },
	{ WCD9320_CDC_TX_5_6_ADC_IB, 0xff, 0x44 },
	{ WCD9320_BUCK_MODE_3, 0xff, 0xce },
	{ WCD9320_BUCK_CTRL_VCL_1, 0xff, 0x08 },
	{ WCD9320_BUCK_CTRL_CCL_4, 0xff, 0x51 },
	{ WCD9320_NCP_DTEST, 0xff, 0x10 },
	{ WCD9320_RX_HPH_CHOP_CTL, 0xff, 0xa4 },
	{ WCD9320_RX_HPH_OCP_CTL, 0xff, 0x69 },
	{ WCD9320_RX_HPH_CNP_WG_CTL, 0xff, 0xda },
	{ WCD9320_RX_HPH_CNP_WG_TIME, 0xff, 0x15 },
	{ WCD9320_RX_EAR_BIAS_PA, 0xff, 0x76 },
	{ WCD9320_RX_EAR_CNP, 0xff, 0xc0 },
	{ WCD9320_RX_LINE_BIAS_PA, 0xff, 0x78 },
	{ WCD9320_RX_LINE_1_TEST, 0xff, 0x02 },
	{ WCD9320_RX_LINE_2_TEST, 0xff, 0x02 },
	{ WCD9320_RX_LINE_3_TEST, 0xff, 0x02 },
	{ WCD9320_RX_LINE_4_TEST, 0xff, 0x02 },
	{ WCD9320_SPKR_DRV_OCP_CTL, 0xff, 0x97 },
	{ WCD9320_SPKR_DRV_CLIP_DET, 0xff, 0x01 },
	{ WCD9320_SPKR_DRV_IEC, 0xff, 0x00 },
	{ WCD9320_CDC_TX1_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX2_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX3_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX4_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX5_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX6_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX7_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX8_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX9_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_TX10_MUX_CTL, 0xff, 0x48 },
	{ WCD9320_CDC_RX1_B4_CTL, 0xff, 0x08 },
	{ WCD9320_CDC_RX2_B4_CTL, 0xff, 0x08 },
	{ WCD9320_CDC_RX3_B4_CTL, 0xff, 0x08 },
	{ WCD9320_CDC_RX4_B4_CTL, 0xff, 0x08 },
	{ WCD9320_CDC_RX5_B4_CTL, 0xff, 0x08 },
	{ WCD9320_CDC_RX6_B4_CTL, 0xff, 0x08 },
	{ WCD9320_CDC_RX7_B4_CTL, 0xff, 0x08 },
	{ WCD9320_CDC_VBAT_GAIN_UPD_MON, 0xff, 0x00 },
	{ WCD9320_CDC_PA_RAMP_B1_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_PA_RAMP_B2_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_PA_RAMP_B3_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_PA_RAMP_B4_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_SPKR_CLIPDET_B1_CTL, 0xff, 0x00 },
	{ WCD9320_CDC_COMP0_B4_CTL, 0xff, 0x37 },
	{ WCD9320_CDC_COMP0_B5_CTL, 0xff, 0x7f },

	{ WCD9320_RX_HPH_OCP_CTL, 0xe1, 0x61 },
	{ WCD9320_RX_COM_OCP_COUNT, 0xff, 0xff },
	{ WCD9320_RX_HPH_L_TEST, 0x01, 0x01 },
	{ WCD9320_RX_HPH_R_TEST, 0x01, 0x01 },
	{ WCD9320_RX_HPH_L_GAIN, 0x20, 0x20 },
	{ WCD9320_RX_HPH_R_GAIN, 0x20, 0x20 },
	{ WCD9320_RX_LINE_1_GAIN, 0x20, 0x20 },
	{ WCD9320_RX_LINE_2_GAIN, 0x20, 0x20 },
	{ WCD9320_RX_LINE_3_GAIN, 0x20, 0x20 },
	{ WCD9320_RX_LINE_4_GAIN, 0x20, 0x20 },
	{ WCD9320_SPKR_DRV_GAIN, 0x04, 0x04 },
	{ WCD9320_CDC_COMP0_B4_CTL, 0x3f, 0x37 },
	{ WCD9320_CDC_COMP1_B4_CTL, 0x3f, 0x37 },
	{ WCD9320_CDC_COMP2_B4_CTL, 0x3f, 0x37 },
	{ WCD9320_CDC_COMP0_B5_CTL, 0x7f, 0x7f },
	{ WCD9320_CDC_COMP1_B5_CTL, 0x7f, 0x7f },
	{ WCD9320_CDC_COMP2_B5_CTL, 0x7f, 0x7f },
	{ WCD9320_RX_HPH_CNP_WG_CTL, 0xff, 0xdb },
	{ WCD9320_RX_HPH_CNP_WG_TIME, 0xff, 0x58 },
	{ WCD9320_RX_HPH_BIAS_WG_OCP, 0xff, 0x1a },
	{ WCD9320_RX_HPH_CHOP_CTL, 0xff, 0x24 },
	{ WCD9320_NCP_CLK, 0xff, 0xfc },
	{ WCD9320_BIAS_CURR_CTL_2, 0xff, 0x04 },
	{ WCD9320_CDC_CONN_MAD, 0x0f, 0x08 },
	{ WCD9320_HDRIVE_OVERRIDE, 0x07, 0x01 },
};

static const struct wcd9320_reg_mask_val wcd9320_clsh_hph_params[] = {
	{ WCD9320_CDC_CLSH_BUCK_NCP_VARS, 0x03, 0x00 },
	{ WCD9320_CDC_CLSH_BUCK_NCP_VARS, 0x0c, 0x04 },
	{ WCD9320_CDC_CLSH_BUCK_NCP_VARS, 0x10, 0x00 },
	{ WCD9320_CDC_CLSH_B2_CTL, 0x03, 0x01 },
	{ WCD9320_CDC_CLSH_B2_CTL, 0x0c, 0x04 },
	{ WCD9320_CDC_CLSH_B2_CTL, 0xf0, 0x30 },
	{ WCD9320_CDC_CLSH_B3_CTL, 0xf0, 0x30 },
	{ WCD9320_CDC_CLSH_B3_CTL, 0x0f, 0x0b },
	{ WCD9320_CDC_CLSH_B1_CTL, 0x20, 0x20 },
	{ WCD9320_CDC_CLSH_B1_CTL, 0x02, 0x02 },

	{ WCD9320_CDC_CLSH_B1_CTL, 0x40, 0x00 },
	{ WCD9320_CDC_CLSH_V_PA_HD_HPH, 0x3f, 0x0d },
	{ WCD9320_CDC_CLSH_V_PA_MIN_HPH, 0x3f, 0x1d },
	{ WCD9320_CDC_CLSH_IDLE_HPH_THSD, 0x3f, 0x13 },
	{ WCD9320_CDC_CLSH_FCLKONLY_HPH_THSD, 0x1f, 0x19 },
	{ WCD9320_CDC_CLSH_I_PA_FACT_HPH_L, 0xff, 0x97 },
	{ WCD9320_CDC_CLSH_I_PA_FACT_HPH_U, 0xff, 0x05 },
	{ WCD9320_CDC_CLSH_K_ADDR, 0x80, 0x00 },
	{ WCD9320_CDC_CLSH_K_ADDR, 0x0f, 0x00 },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0xae },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0x01 },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0x1c },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0x00 },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0x24 },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0x00 },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0x25 },
	{ WCD9320_CDC_CLSH_K_DATA, 0xff, 0x00 },
};

static const u16 wcd9320_rx_digital_gain_reg[WCD9320_NUM_INTERPOLATORS] = {
	WCD9320_CDC_RX1_VOL_CTL_B2_CTL,
	WCD9320_CDC_RX2_VOL_CTL_B2_CTL,
	WCD9320_CDC_RX3_VOL_CTL_B2_CTL,
	WCD9320_CDC_RX4_VOL_CTL_B2_CTL,
	WCD9320_CDC_RX5_VOL_CTL_B2_CTL,
	WCD9320_CDC_RX6_VOL_CTL_B2_CTL,
	WCD9320_CDC_RX7_VOL_CTL_B2_CTL,
};

static const DECLARE_TLV_DB_SCALE(digital_gain, -8400, 100, 0);
static const DECLARE_TLV_DB_SCALE(line_gain, 0, 7, 1);

static const char * const rx_mix1_text[] = {
	"ZERO", "SRC1", "SRC2", "IIR1", "IIR2", "RX1", "RX2", "RX3", "RX4", "RX5", "RX6", "RX7",
};

static const char * const slim_rx_mux_text[] = {
	"ZERO", "AIF1_PB", "AIF2_PB", "AIF3_PB",
};

static const char * const class_h_dsm_text[] = {
	"ZERO", "DSM_HPHL_RX1", "DSM_SPKR_RX7",
};

static SOC_ENUM_SINGLE_DECL(rx1_mix1_inp1_enum, WCD9320_CDC_CONN_RX1_B1_CTL, 0, rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx1_mix1_inp2_enum, WCD9320_CDC_CONN_RX1_B1_CTL, 4, rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx1_mix1_inp3_enum, WCD9320_CDC_CONN_RX1_B2_CTL, 0, rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx2_mix1_inp1_enum, WCD9320_CDC_CONN_RX2_B1_CTL, 0, rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx2_mix1_inp2_enum, WCD9320_CDC_CONN_RX2_B1_CTL, 4, rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(class_h_dsm_enum, WCD9320_CDC_CONN_CLSH_CTL, 4, class_h_dsm_text);
static SOC_ENUM_SINGLE_EXT_DECL(slim_rx_mux_enum, slim_rx_mux_text);

static const struct snd_kcontrol_new rx1_mix1_inp1_mux = SOC_DAPM_ENUM("RX1 MIX1 INP1 Mux", rx1_mix1_inp1_enum);
static const struct snd_kcontrol_new rx1_mix1_inp2_mux = SOC_DAPM_ENUM("RX1 MIX1 INP2 Mux", rx1_mix1_inp2_enum);
static const struct snd_kcontrol_new rx1_mix1_inp3_mux = SOC_DAPM_ENUM("RX1 MIX1 INP3 Mux", rx1_mix1_inp3_enum);
static const struct snd_kcontrol_new rx2_mix1_inp1_mux = SOC_DAPM_ENUM("RX2 MIX1 INP1 Mux", rx2_mix1_inp1_enum);
static const struct snd_kcontrol_new rx2_mix1_inp2_mux = SOC_DAPM_ENUM("RX2 MIX1 INP2 Mux", rx2_mix1_inp2_enum);
static const struct snd_kcontrol_new class_h_dsm_mux = SOC_DAPM_ENUM("CLASS_H_DSM MUX Mux", class_h_dsm_enum);

static const struct snd_kcontrol_new hphl_switch[] = {
	SOC_DAPM_SINGLE("Switch", WCD9320_RX_HPH_L_DAC_CTL, 6, 1, 0),
};

static int slim_rx_mux_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct wcd9320_codec *wcd = dev_get_drvdata(snd_soc_dapm_to_dev(w->dapm));

	ucontrol->value.enumerated.item[0] = wcd->rx_port_value[w->shift];

	return 0;
}

static int slim_rx_mux_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct wcd9320_codec *wcd = dev_get_drvdata(snd_soc_dapm_to_dev(w->dapm));
	struct soc_enum *e = (struct soc_enum *)kc->private_value;
	unsigned int value = ucontrol->value.enumerated.item[0];
	u32 port_id = w->shift;

	if (value >= ARRAY_SIZE(slim_rx_mux_text))
		return -EINVAL;

	if (wcd->rx_port_value[port_id] == value)
		return 0;

	wcd->rx_port_value[port_id] = value;
	list_del_init(&wcd->rx_chs[port_id].list);

	if (value)
		list_add_tail(&wcd->rx_chs[port_id].list, &wcd->dai[value - 1].slim_ch_list);

	snd_soc_dapm_mux_update_power(w->dapm, kc, value, e, NULL);

	return 1;
}

static const struct snd_kcontrol_new slim_rx_mux[] = {
	SOC_DAPM_ENUM_EXT("SLIM RX1 Mux", slim_rx_mux_enum, slim_rx_mux_get, slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX2 Mux", slim_rx_mux_enum, slim_rx_mux_get, slim_rx_mux_put),
};

static const struct snd_kcontrol_new wcd9320_snd_controls[] = {
	SOC_SINGLE_S8_TLV("RX1 Digital Volume", WCD9320_CDC_RX1_VOL_CTL_B2_CTL, -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX2 Digital Volume", WCD9320_CDC_RX2_VOL_CTL_B2_CTL, -84, 40, digital_gain),
	SOC_SINGLE_TLV("HPHL Volume", WCD9320_RX_HPH_L_GAIN, 0, 20, 1, line_gain),
	SOC_SINGLE_TLV("HPHR Volume", WCD9320_RX_HPH_R_GAIN, 0, 20, 1, line_gain),
};

static void wcd9320_update_bits_table(struct snd_soc_component *comp, const struct wcd9320_reg_mask_val *table,
				      int count)
{
	int i;

	for (i = 0; i < count; i++) {
		if (table[i].mask == 0xff)
			snd_soc_component_write(comp, table[i].reg, table[i].val);
		else
			snd_soc_component_update_bits(comp, table[i].reg, table[i].mask, table[i].val);
	}
}

static void wcd9320_clsh_hph_enable(struct snd_soc_component *comp, bool enable)
{
	if (enable) {
		wcd9320_update_bits_table(comp, wcd9320_clsh_hph_params, ARRAY_SIZE(wcd9320_clsh_hph_params));

		snd_soc_component_update_bits(comp, WCD9320_CDC_CLSH_B1_CTL, 0x01, 0x01);
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_OTHR_CTL, 0x01, 0x01);
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLSH_B1_CTL, 0x02, 0x02);

		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_5, 0x02, 0x02);
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_4, 0xff, WCD9320_BUCK_VREF_0P494V);
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_1, 0x04, 0x04);
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_3, 0x04, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_3, 0x08, 0x00);
		usleep_range(WCD9320_BUCK_SETTLE_US, WCD9320_BUCK_SETTLE_US + 10);

		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_1, 0x80, 0x80);

		snd_soc_component_update_bits(comp, WCD9320_NCP_STATIC, 0x10, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_NCP_STATIC, 0x0f, WCD9320_NCP_FCLK_LEVEL_8);
		snd_soc_component_update_bits(comp, WCD9320_NCP_STATIC, 0x20, 0x20);

		if (snd_soc_component_update_bits(comp, WCD9320_NCP_EN, 0x01, 0x01) > 0)
			usleep_range(WCD9320_NCP_SETTLE_US, WCD9320_NCP_SETTLE_US + 10);
	} else {
		snd_soc_component_update_bits(comp, WCD9320_NCP_EN, 0x01, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_1, 0x80, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_OTHR_CTL, 0x01, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLSH_B1_CTL, 0x01, 0x00);
	}
}

static void wcd9320_clsh_pre_dac(struct snd_soc_component *comp, u8 state)
{
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(comp);

	if (!wcd->clsh_state)
		wcd9320_clsh_hph_enable(comp, true);

	wcd->clsh_state |= state;
}

static void wcd9320_clsh_post_pa(struct snd_soc_component *comp, u8 state, bool enable)
{
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(comp);

	if (enable) {
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_5, 0x02, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_NCP_STATIC, 0x20, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_3, 0x04, 0x04);
		snd_soc_component_update_bits(comp, WCD9320_BUCK_MODE_3, 0x08, 0x08);
		return;
	}

	if (!(wcd->clsh_state & state))
		return;

	wcd->clsh_state &= ~state;

	if (!wcd->clsh_state)
		wcd9320_clsh_hph_enable(comp, false);
}

static int wcd9320_codec_enable_mclk(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(comp);
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ret = clk_prepare_enable(wcd->mclk);
		if (ret) {
			dev_err(wcd->dev, "failed to enable mclk: %d\n", ret);
			return ret;
		}

		snd_soc_component_update_bits(comp, WCD9320_BIAS_CENTRAL_BG_CTL, 0x80, 0x80);
		snd_soc_component_update_bits(comp, WCD9320_BIAS_CENTRAL_BG_CTL, 0x04, 0x04);
		snd_soc_component_update_bits(comp, WCD9320_BIAS_CENTRAL_BG_CTL, 0x01, 0x01);
		usleep_range(1000, 1100);
		snd_soc_component_update_bits(comp, WCD9320_BIAS_CENTRAL_BG_CTL, 0x80, 0x00);

		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN1, 0x08, 0x00);

		if (snd_soc_component_read(comp, WCD9320_RC_OSC_FREQ) & 0x80) {
			snd_soc_component_write(comp, WCD9320_CLK_BUFF_EN2, 0x02);
			snd_soc_component_update_bits(comp, WCD9320_BIAS_OSC_BG_CTL, 0x01, 0x00);
			snd_soc_component_update_bits(comp, WCD9320_RC_OSC_FREQ, 0x80, 0x00);
		}

		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN1, 0x0c, 0x04);
		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN1, 0x01, 0x01);
		usleep_range(1000, 1200);
		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN2, 0x02, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN2, 0x04, 0x04);
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_MCLK_CTL, 0x01, 0x01);
		usleep_range(50, 60);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN2, 0x04, 0x00);
		usleep_range(50, 60);
		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN2, 0x02, 0x02);
		snd_soc_component_update_bits(comp, WCD9320_CLK_BUFF_EN1, 0x05, 0x00);
		usleep_range(50, 60);

		snd_soc_component_update_bits(comp, WCD9320_BIAS_CENTRAL_BG_CTL, 0x03, 0x00);
		usleep_range(100, 110);

		clk_disable_unprepare(wcd->mclk);
		break;
	}

	return 0;
}

static int wcd9320_codec_enable_rx_bias(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_RX_COM_BIAS, 0x80, 0x80);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_RX_COM_BIAS, 0x80, 0x00);
		break;
	}

	return 0;
}

static int wcd9320_codec_enable_slim(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_slim_dai *dai = &wcd->dai[w->shift];
	struct wcd9320_slim_ch *ch;
	unsigned int reg, val;
	int port;

	if (event != SND_SOC_DAPM_POST_PMU)
		return 0;

	list_for_each_entry(ch, &dai->slim_ch_list, list) {
		port = ch->port - WCD9320_RX_START;
		reg = WCD9320_SLIM_PGD_PORT_INT_EN0 + port / 8;

		regmap_read(wcd->if_regmap, reg, &val);

		if (!(val & BIT(port % 8)))
			regmap_write(wcd->if_regmap, reg, val | BIT(port % 8));
	}

	return 0;
}

static int wcd9320_codec_enable_interpolator(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	u16 gain_reg = wcd9320_rx_digital_gain_reg[w->shift];

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_RX_RESET_CTL, BIT(w->shift), BIT(w->shift));
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_RX_RESET_CTL, BIT(w->shift), 0x00);
		break;
	case SND_SOC_DAPM_POST_PMU:
		snd_soc_component_write(comp, gain_reg, snd_soc_component_read(comp, gain_reg));
		break;
	}

	return 0;
}

static int wcd9320_codec_dsm_mux_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	unsigned int val;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		val = snd_soc_component_read(comp, WCD9320_CDC_CONN_CLSH_CTL) & 0x30;

		if (val == 0x10)
			snd_soc_component_update_bits(comp, WCD9320_CDC_CONN_CLSH_CTL, 0x0c, 0x04);
		else if (val == 0x20)
			snd_soc_component_update_bits(comp, WCD9320_CDC_CONN_CLSH_CTL, 0x0c, 0x08);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_CDC_CONN_CLSH_CTL, 0x0c, 0x00);
		break;
	}

	return 0;
}

static int wcd9320_hphl_dac_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_RDAC_CLK_EN_CTL, 0x02, 0x02);
		wcd9320_clsh_pre_dac(comp, WCD9320_CLSH_STATE_HPHL);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_RDAC_CLK_EN_CTL, 0x02, 0x00);
		break;
	}

	return 0;
}

static int wcd9320_hphr_dac_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_RDAC_CLK_EN_CTL, 0x04, 0x04);
		snd_soc_component_update_bits(comp, WCD9320_RX_HPH_R_DAC_CTL, 0x40, 0x40);
		wcd9320_clsh_pre_dac(comp, WCD9320_CLSH_STATE_HPHR);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLK_RDAC_CLK_EN_CTL, 0x04, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_RX_HPH_R_DAC_CTL, 0x40, 0x00);
		break;
	}

	return 0;
}

static int wcd9320_hph_pa_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	u8 state = w->shift == 5 ? WCD9320_CLSH_STATE_HPHL : WCD9320_CLSH_STATE_HPHR;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		usleep_range(WCD9320_HPH_PA_SETTLE_US, WCD9320_HPH_PA_SETTLE_US + 1000);
		wcd9320_clsh_post_pa(comp, state, true);
		break;
	case SND_SOC_DAPM_POST_PMD:
		usleep_range(WCD9320_HPH_PA_SETTLE_US, WCD9320_HPH_PA_SETTLE_US + 1000);
		wcd9320_clsh_post_pa(comp, state, false);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget wcd9320_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN_E("AIF1 PB", "AIF1 Playback", 0, SND_SOC_NOPM, AIF1_PB, 0,
			      wcd9320_codec_enable_slim, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_AIF_IN_E("AIF2 PB", "AIF2 Playback", 0, SND_SOC_NOPM, AIF2_PB, 0,
			      wcd9320_codec_enable_slim, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_AIF_IN_E("AIF3 PB", "AIF3 Playback", 0, SND_SOC_NOPM, AIF3_PB, 0,
			      wcd9320_codec_enable_slim, SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_MUX("SLIM RX1 MUX", SND_SOC_NOPM, 0, 0, &slim_rx_mux[0]),
	SND_SOC_DAPM_MUX("SLIM RX2 MUX", SND_SOC_NOPM, 1, 0, &slim_rx_mux[1]),
	SND_SOC_DAPM_MIXER("SLIM RX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX2", SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_MUX("RX1 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx1_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx1_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP3", SND_SOC_NOPM, 0, 0, &rx1_mix1_inp3_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx2_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx2_mix1_inp2_mux),

	SND_SOC_DAPM_MIXER("RX1 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_MIXER_E("RX1 INTERP", WCD9320_CDC_CLK_RX_B1_CTL, 0, 0, NULL, 0,
			     wcd9320_codec_enable_interpolator, SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX2 INTERP", WCD9320_CDC_CLK_RX_B1_CTL, 1, 0, NULL, 0,
			     wcd9320_codec_enable_interpolator, SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_MIXER("RX1 CHAIN", WCD9320_CDC_RX1_B6_CTL, 5, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 CHAIN", WCD9320_CDC_RX2_B6_CTL, 5, 0, NULL, 0),

	SND_SOC_DAPM_MUX_E("CLASS_H_DSM MUX", SND_SOC_NOPM, 0, 0, &class_h_dsm_mux,
			   wcd9320_codec_dsm_mux_event, SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_MIXER_E("HPHL DAC", WCD9320_RX_HPH_L_DAC_CTL, 7, 0, hphl_switch, ARRAY_SIZE(hphl_switch),
			     wcd9320_hphl_dac_event, SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("HPHR DAC", NULL, WCD9320_RX_HPH_R_DAC_CTL, 7, 0,
			   wcd9320_hphr_dac_event, SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_PGA_E("HPHL PA", WCD9320_RX_HPH_CNP_EN, 5, 0, NULL, 0,
			   wcd9320_hph_pa_event, SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("HPHR PA", WCD9320_RX_HPH_CNP_EN, 4, 0, NULL, 0,
			   wcd9320_hph_pa_event, SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_OUTPUT("HPHL"),
	SND_SOC_DAPM_OUTPUT("HPHR"),

	SND_SOC_DAPM_SUPPLY("RX_BIAS", SND_SOC_NOPM, 0, 0,
			    wcd9320_codec_enable_rx_bias, SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MCLK", SND_SOC_NOPM, 0, 0,
			    wcd9320_codec_enable_mclk, SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route wcd9320_audio_map[] = {
	{ "SLIM RX1 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX1 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX1 MUX", "AIF3_PB", "AIF3 PB" },
	{ "SLIM RX2 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX2 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX2 MUX", "AIF3_PB", "AIF3 PB" },

	{ "SLIM RX1", NULL, "SLIM RX1 MUX" },
	{ "SLIM RX2", NULL, "SLIM RX2 MUX" },

	{ "RX1 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX1 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX1 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX1 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX1 MIX1 INP3", "RX1", "SLIM RX1" },
	{ "RX1 MIX1 INP3", "RX2", "SLIM RX2" },
	{ "RX2 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX2 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX2 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX2 MIX1 INP2", "RX2", "SLIM RX2" },

	{ "RX1 MIX1", NULL, "RX1 MIX1 INP1" },
	{ "RX1 MIX1", NULL, "RX1 MIX1 INP2" },
	{ "RX1 MIX1", NULL, "RX1 MIX1 INP3" },
	{ "RX2 MIX1", NULL, "RX2 MIX1 INP1" },
	{ "RX2 MIX1", NULL, "RX2 MIX1 INP2" },

	{ "RX1 INTERP", NULL, "RX1 MIX1" },
	{ "RX2 INTERP", NULL, "RX2 MIX1" },
	{ "RX1 CHAIN", NULL, "RX1 INTERP" },
	{ "RX2 CHAIN", NULL, "RX2 INTERP" },

	{ "CLASS_H_DSM MUX", "DSM_HPHL_RX1", "RX1 CHAIN" },
	{ "HPHL DAC", "Switch", "CLASS_H_DSM MUX" },
	{ "HPHR DAC", NULL, "RX2 CHAIN" },

	{ "HPHL DAC", NULL, "RX_BIAS" },
	{ "HPHR DAC", NULL, "RX_BIAS" },
	{ "RX_BIAS", NULL, "MCLK" },

	{ "HPHL PA", NULL, "HPHL DAC" },
	{ "HPHR PA", NULL, "HPHR DAC" },
	{ "HPHL", NULL, "HPHL PA" },
	{ "HPHR", NULL, "HPHR PA" },
};

static int wcd9320_set_interpolator_rate(struct snd_soc_dai *dai, u8 rate_val)
{
	struct snd_soc_component *comp = dai->component;
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_slim_ch *ch;
	unsigned int b1, b2;
	u8 inp;
	u16 reg;
	int j;

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list) {
		inp = ch->port - WCD9320_RX_START + 5;
		reg = WCD9320_CDC_CONN_RX1_B1_CTL;

		for (j = 0; j < WCD9320_NUM_INTERPOLATORS; j++) {
			b1 = snd_soc_component_read(comp, reg);
			b2 = snd_soc_component_read(comp, reg + 1);

			if ((b1 & 0x0f) == inp || ((b1 >> 4) & 0x0f) == inp || (b2 & 0x0f) == inp)
				snd_soc_component_update_bits(comp, WCD9320_CDC_RX1_B5_CTL + 8 * j, 0xe0, rate_val);

			reg += j < 2 ? 3 : 2;
		}
	}

	return 0;
}

static void wcd9320_set_rx_port_format(struct snd_soc_dai *dai, int width)
{
	struct snd_soc_component *comp = dai->component;
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_slim_ch *ch;
	unsigned int bit_sel = width == 16 ? 0x2 : 0x0;
	int port;

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list) {
		port = ch->port - WCD9320_RX_START;

		if (port <= 3)
			snd_soc_component_update_bits(comp, WCD9320_CDC_CONN_RX_SB_B1_CTL, 0x3 << (port * 2),
						      bit_sel << (port * 2));
		else if (port <= 6)
			snd_soc_component_update_bits(comp, WCD9320_CDC_CONN_RX_SB_B2_CTL, 0x3 << ((port - 4) * 2),
						      bit_sel << ((port - 4) * 2));
	}
}

static int wcd9320_slim_set_hw_params(struct wcd9320_codec *wcd, struct wcd9320_slim_dai *dai_data)
{
	struct slim_stream_config *cfg = &dai_data->sconfig;
	struct wcd9320_slim_ch *ch;
	u16 payload = 0;
	int ret, i;

	cfg->ch_count = 0;
	cfg->direction = SNDRV_PCM_STREAM_PLAYBACK;
	cfg->port_mask = 0;

	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		cfg->ch_count++;
		payload |= BIT(ch->shift);
		cfg->port_mask |= BIT(ch->port);
	}

	kfree(cfg->chs);
	cfg->chs = kcalloc(cfg->ch_count, sizeof(unsigned int), GFP_KERNEL);
	if (!cfg->chs)
		return -ENOMEM;

	i = 0;
	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		cfg->chs[i++] = ch->ch_num;

		ret = regmap_write(wcd->if_regmap, WCD9320_SLIM_PGD_RX_PORT_MULTI_CHNL_0(ch->port), payload);
		if (ret)
			return ret;

		ret = regmap_write(wcd->if_regmap, WCD9320_SLIM_PGD_RX_PORT_CFG(ch->port), WCD9320_SLIM_WATER_MARK_VAL);
		if (ret)
			return ret;
	}

	if (!dai_data->sruntime) {
		dai_data->sruntime = slim_stream_allocate(wcd->slim, "WCD9320-SLIM");
		if (IS_ERR(dai_data->sruntime)) {
			ret = PTR_ERR(dai_data->sruntime);
			dai_data->sruntime = NULL;
			return ret;
		}
	}

	return 0;
}

static int wcd9320_hw_params(struct snd_pcm_substream *substream, struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_slim_dai *dai_data = &wcd->dai[dai->id];
	u8 rate_val;
	int ret;

	switch (params_rate(params)) {
	case 8000:
		rate_val = 0x00;
		break;
	case 16000:
		rate_val = 0x20;
		break;
	case 32000:
		rate_val = 0x40;
		break;
	case 48000:
		rate_val = 0x60;
		break;
	case 96000:
		rate_val = 0x80;
		break;
	case 192000:
		rate_val = 0xa0;
		break;
	default:
		dev_err(wcd->dev, "invalid sample rate %u\n", params_rate(params));
		return -EINVAL;
	}

	switch (params_width(params)) {
	case 16:
	case 24:
		break;
	default:
		dev_err(wcd->dev, "invalid sample width %d\n", params_width(params));
		return -EINVAL;
	}

	ret = wcd9320_set_interpolator_rate(dai, rate_val);
	if (ret)
		return ret;

	wcd9320_set_rx_port_format(dai, params_width(params));

	dai_data->sconfig.bps = params_width(params);
	dai_data->sconfig.rate = params_rate(params);

	ret = wcd9320_slim_set_hw_params(wcd, dai_data);
	if (ret)
		dev_err(wcd->dev, "failed to set SLIMbus hw params: %d\n", ret);

	return ret;
}

static int wcd9320_trigger(struct snd_pcm_substream *substream, int cmd, struct snd_soc_dai *dai)
{
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_slim_dai *dai_data = &wcd->dai[dai->id];

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		slim_stream_prepare(dai_data->sruntime, &dai_data->sconfig);
		slim_stream_enable(dai_data->sruntime);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		slim_stream_disable(dai_data->sruntime);
		slim_stream_unprepare(dai_data->sruntime);
		break;
	}

	return 0;
}

static int wcd9320_set_channel_map(struct snd_soc_dai *dai, unsigned int tx_num, const unsigned int *tx_slot,
				   unsigned int rx_num, const unsigned int *rx_slot)
{
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	int i;

	if (!rx_slot || rx_num > WCD9320_RX_MAX) {
		dev_err(wcd->dev, "invalid rx slots\n");
		return -EINVAL;
	}

	for (i = 0; i < rx_num; i++)
		wcd->rx_chs[i].ch_num = rx_slot[i];

	return 0;
}

static int wcd9320_get_channel_map(const struct snd_soc_dai *dai, unsigned int *tx_num, unsigned int *tx_slot,
				   unsigned int *rx_num, unsigned int *rx_slot)
{
	struct wcd9320_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_slim_ch *ch;
	int i = 0;

	if (!rx_slot || !rx_num) {
		dev_err(wcd->dev, "invalid rx slots\n");
		return -EINVAL;
	}

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list)
		rx_slot[i++] = ch->ch_num;

	*rx_num = i;

	return 0;
}

static const struct snd_soc_dai_ops wcd9320_dai_ops = {
	.hw_params = wcd9320_hw_params,
	.trigger = wcd9320_trigger,
	.set_channel_map = wcd9320_set_channel_map,
	.get_channel_map = wcd9320_get_channel_map,
};

static struct snd_soc_dai_driver wcd9320_slim_dais[] = {
	{
		.name = "wcd9320_rx1",
		.id = AIF1_PB,
		.playback = {
			.stream_name = "AIF1 Playback",
			.rates = WCD9320_RATES_MASK,
			.formats = WCD9320_FORMATS,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
	{
		.name = "wcd9320_rx2",
		.id = AIF2_PB,
		.playback = {
			.stream_name = "AIF2 Playback",
			.rates = WCD9320_RATES_MASK,
			.formats = WCD9320_FORMATS,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
	{
		.name = "wcd9320_rx3",
		.id = AIF3_PB,
		.playback = {
			.stream_name = "AIF3 Playback",
			.rates = WCD9320_RATES_MASK,
			.formats = WCD9320_FORMATS,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
};

static irqreturn_t wcd9320_slimbus_irq(int irq, void *data)
{
	struct wcd9320_codec *wcd = data;
	unsigned long status = 0;
	unsigned int i, j, port, val, int_val, en_reg;
	irqreturn_t ret = IRQ_NONE;
	bool tx;

	for (i = WCD9320_SLIM_PGD_PORT_INT_STATUS_RX_0, j = 0; i <= WCD9320_SLIM_PGD_PORT_INT_STATUS_TX_1; i++, j++) {
		regmap_read(wcd->if_regmap, i, &val);
		status |= (unsigned long)val << (8 * j);
	}

	for_each_set_bit(j, &status, 32) {
		tx = j >= 16;
		port = tx ? j - 16 : j;
		en_reg = (tx ? WCD9320_SLIM_PGD_PORT_INT_TX_EN0 : WCD9320_SLIM_PGD_PORT_INT_EN0) + port / 8;

		regmap_read(wcd->if_regmap, (tx ? WCD9320_SLIM_PGD_PORT_INT_TX_SOURCE0 :
					     WCD9320_SLIM_PGD_PORT_INT_RX_SOURCE0) + port, &val);

		if (val & (WCD9320_SLIM_IRQ_OVERFLOW | WCD9320_SLIM_IRQ_UNDERFLOW)) {
			dev_err_ratelimited(wcd->dev, "%s on %s port %u\n",
					    val & WCD9320_SLIM_IRQ_OVERFLOW ? "overflow" : "underflow",
					    tx ? "TX" : "RX", port);

			regmap_read(wcd->if_regmap, en_reg, &int_val);
			regmap_write(wcd->if_regmap, en_reg, int_val & ~BIT(port % 8));
		}

		regmap_write(wcd->if_regmap, WCD9320_SLIM_PGD_PORT_INT_CLR_RX_0 + j / 8, BIT(j % 8));
		ret = IRQ_HANDLED;
	}

	return ret;
}

static int wcd9320_setup_irqs(struct wcd9320_codec *wcd)
{
	int irq, ret, i;

	irq = regmap_irq_get_virq(wcd->irq_data, WCD9320_IRQ_SLIMBUS);
	if (irq < 0)
		return dev_err_probe(wcd->dev, irq, "failed to get SLIMbus slave irq\n");

	ret = devm_request_threaded_irq(wcd->dev, irq, NULL, wcd9320_slimbus_irq,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT, "SLIM Slave", wcd);
	if (ret)
		return dev_err_probe(wcd->dev, ret, "failed to request SLIMbus slave irq\n");

	for (i = 0; i < WCD9320_SLIM_NUM_PORT_REG; i++)
		regmap_write(wcd->if_regmap, WCD9320_SLIM_PGD_PORT_INT_EN0 + i, 0xff);

	return 0;
}

static int wcd9320_codec_probe(struct snd_soc_component *comp)
{
	struct wcd9320_codec *wcd = dev_get_drvdata(comp->dev);

	snd_soc_component_init_regmap(comp, wcd->regmap);

	wcd9320_update_bits_table(comp, wcd9320_reg_defaults, ARRAY_SIZE(wcd9320_reg_defaults));

	return wcd9320_setup_irqs(wcd);
}

static void wcd9320_codec_remove(struct snd_soc_component *comp)
{
	struct wcd9320_codec *wcd = dev_get_drvdata(comp->dev);
	int i;

	for (i = 0; i < WCD9320_SLIM_NUM_PORT_REG; i++)
		regmap_write(wcd->if_regmap, WCD9320_SLIM_PGD_PORT_INT_EN0 + i, 0x00);

	for (i = 0; i < NUM_CODEC_DAIS; i++) {
		kfree(wcd->dai[i].sconfig.chs);
		wcd->dai[i].sconfig.chs = NULL;

		if (wcd->dai[i].sruntime) {
			slim_stream_free(wcd->dai[i].sruntime);
			wcd->dai[i].sruntime = NULL;
		}
	}
}

static const struct snd_soc_component_driver wcd9320_component_drv = {
	.probe = wcd9320_codec_probe,
	.remove = wcd9320_codec_remove,
	.controls = wcd9320_snd_controls,
	.num_controls = ARRAY_SIZE(wcd9320_snd_controls),
	.dapm_widgets = wcd9320_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcd9320_dapm_widgets),
	.dapm_routes = wcd9320_audio_map,
	.num_dapm_routes = ARRAY_SIZE(wcd9320_audio_map),
	.endianness = 1,
};

static bool wcd9320_is_volatile_register(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case WCD9320_CHIP_ID_BYTE_0 ... WCD9320_CHIP_VERSION:
	case WCD9320_INTR_STATUS0 ... WCD9320_INTR_CLEAR3:
	case WCD9320_RC_OSC_FREQ:
	case WCD9320_BIAS_CENTRAL_BG_CTL:
	case WCD9320_RX_HPH_L_STATUS:
	case WCD9320_RX_HPH_R_STATUS:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config wcd9320_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.cache_type = REGCACHE_MAPLE,
	.max_register = WCD9320_MAX_REGISTER,
	.volatile_reg = wcd9320_is_volatile_register,
};

static const struct regmap_config wcd9320_ifc_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = WCD9320_SLIM_PGD_MAX_REGISTER,
};

static const struct regmap_irq wcd9320_codec_irqs[] = {
	[WCD9320_IRQ_SLIMBUS] = {
		.reg_offset = 0,
		.mask = BIT(0),
		.type = {
			.type_reg_offset = 0,
			.type_reg_mask = BIT(0),
			.types_supported = IRQ_TYPE_EDGE_BOTH,
		},
	},
};

static const unsigned int wcd9320_config_regs[] = {
	WCD9320_INTR_LEVEL0,
};

static const struct regmap_irq_chip wcd9320_regmap_irq_chip = {
	.name = "wcd9320_irq",
	.status_base = WCD9320_INTR_STATUS0,
	.mask_base = WCD9320_INTR_MASK0,
	.ack_base = WCD9320_INTR_CLEAR0,
	.num_regs = 4,
	.irqs = wcd9320_codec_irqs,
	.num_irqs = ARRAY_SIZE(wcd9320_codec_irqs),
	.config_base = wcd9320_config_regs,
	.num_config_bases = ARRAY_SIZE(wcd9320_config_regs),
	.num_config_regs = 4,
	.set_type_config = regmap_irq_set_type_config_simple,
};

static int wcd9320_bring_up(struct wcd9320_codec *wcd)
{
	unsigned int id[4], version;
	int ret, i;

	regmap_write(wcd->regmap, WCD9320_LEAKAGE_CTL, 0x04);
	regmap_write(wcd->regmap, WCD9320_CDC_CTL, 0x00);
	usleep_range(5000, 5500);
	regmap_write(wcd->regmap, WCD9320_CDC_CTL, 0x03);
	regmap_write(wcd->regmap, WCD9320_LEAKAGE_CTL, 0x03);

	for (i = 0; i < ARRAY_SIZE(id); i++) {
		ret = regmap_read(wcd->regmap, WCD9320_CHIP_ID_BYTE_0 + i, &id[i]);
		if (ret)
			return dev_err_probe(wcd->dev, ret, "failed to read chip id\n");
	}

	regmap_read(wcd->regmap, WCD9320_CHIP_VERSION, &version);

	if (id[2] != WCD9320_CHIP_ID_MAJOR_LO || id[3] != WCD9320_CHIP_ID_MAJOR_HI)
		return dev_err_probe(wcd->dev, -ENODEV, "unknown chip id %02x %02x %02x %02x\n",
				     id[0], id[1], id[2], id[3]);

	if (id[0] != WCD9320_CHIP_ID_MINOR_V2)
		return dev_err_probe(wcd->dev, -ENODEV, "WCD9320 v1.0 is not supported (minor id %02x)\n", id[0]);

	dev_info(wcd->dev, "WCD9320 v2.0, chip version %02x\n", version);

	return 0;
}

static int wcd9320_irq_init(struct wcd9320_codec *wcd)
{
	int intr1, ret;

	intr1 = of_irq_get_byname(wcd->dev->of_node, "intr1");
	if (intr1 < 0)
		return dev_err_probe(wcd->dev, intr1, "failed to get intr1\n");

	ret = devm_regmap_add_irq_chip(wcd->dev, wcd->regmap, intr1, IRQF_TRIGGER_HIGH, 0,
				       &wcd9320_regmap_irq_chip, &wcd->irq_data);
	if (ret)
		return dev_err_probe(wcd->dev, ret, "failed to register irq chip\n");

	return 0;
}

static int wcd9320_slim_probe(struct slim_device *slim)
{
	struct device *dev = &slim->dev;
	struct wcd9320_codec *wcd;
	int ret;

	wcd = devm_kzalloc(dev, sizeof(*wcd), GFP_KERNEL);
	if (!wcd)
		return -ENOMEM;

	wcd->dev = dev;
	memcpy(wcd->rx_chs, wcd9320_rx_chs, sizeof(wcd9320_rx_chs));

	wcd->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(wcd->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(wcd->reset_gpio), "failed to get reset gpio\n");

	wcd->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(wcd->mclk))
		return dev_err_probe(dev, PTR_ERR(wcd->mclk), "failed to get mclk\n");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(wcd9320_supplies), wcd9320_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	msleep(20);
	gpiod_set_value_cansleep(wcd->reset_gpio, 0);
	msleep(20);

	dev_set_drvdata(dev, wcd);

	return 0;
}

static int wcd9320_slim_status(struct slim_device *sdev, enum slim_device_status status)
{
	struct device *dev = &sdev->dev;
	struct wcd9320_codec *wcd = dev_get_drvdata(dev);
	struct device_node *ifc_dev_np;
	int i, ret;

	if (status != SLIM_DEVICE_STATUS_UP || wcd->regmap)
		return 0;

	ifc_dev_np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!ifc_dev_np)
		return dev_err_probe(dev, -EINVAL, "no slim-ifc-dev\n");

	wcd->slim = sdev;
	wcd->slim_ifc_dev = of_slim_get_device(sdev->ctrl, ifc_dev_np);
	of_node_put(ifc_dev_np);
	if (!wcd->slim_ifc_dev)
		return dev_err_probe(dev, -EINVAL, "failed to get SLIMbus interface device\n");

	slim_get_logical_addr(wcd->slim_ifc_dev);

	wcd->regmap = devm_regmap_init_slimbus(sdev, &wcd9320_regmap_config);
	if (IS_ERR(wcd->regmap)) {
		ret = PTR_ERR(wcd->regmap);
		wcd->regmap = NULL;
		return dev_err_probe(dev, ret, "failed to init regmap\n");
	}

	wcd->if_regmap = devm_regmap_init_slimbus(wcd->slim_ifc_dev, &wcd9320_ifc_regmap_config);
	if (IS_ERR(wcd->if_regmap))
		return dev_err_probe(dev, PTR_ERR(wcd->if_regmap), "failed to init interface regmap\n");

	ret = wcd9320_bring_up(wcd);
	if (ret)
		return ret;

	ret = wcd9320_irq_init(wcd);
	if (ret)
		return ret;

	for (i = 0; i < NUM_CODEC_DAIS; i++)
		INIT_LIST_HEAD(&wcd->dai[i].slim_ch_list);

	for (i = 0; i < WCD9320_RX_MAX; i++)
		INIT_LIST_HEAD(&wcd->rx_chs[i].list);

	return devm_snd_soc_register_component(dev, &wcd9320_component_drv, wcd9320_slim_dais,
					       ARRAY_SIZE(wcd9320_slim_dais));
}

static const struct slim_device_id wcd9320_slim_id[] = {
	{ SLIM_MANF_ID_QCOM, SLIM_PROD_CODE_WCD9320, 0x1, 0x0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcd9320_slim_id);

static struct slim_driver wcd9320_slim_driver = {
	.driver = {
		.name = "wcd9320-slim",
	},
	.probe = wcd9320_slim_probe,
	.device_status = wcd9320_slim_status,
	.id_table = wcd9320_slim_id,
};
module_slim_driver(wcd9320_slim_driver);

MODULE_DESCRIPTION("Qualcomm WCD9320 (Taiko) codec driver");
MODULE_LICENSE("GPL");
