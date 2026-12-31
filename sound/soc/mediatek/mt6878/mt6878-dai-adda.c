// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6878 ALSA SoC AFE -- ADDA DAI (internal PMIC-codec link)
 *
 * Copyright (c) 2026 Jan Benedikt <karagos01@gmail.com>
 *
 * The ADDA block is the downlink path from the AFE memory interfaces to the
 * MT6369 PMIC analog codec over the MTKAIF serial link. This driver wires up
 * the downlink (playback) path only: the DL0 memif is routed into the ADDA
 * downlink SRC through the connection matrix, the ADDA downlink and the AFE
 * analog interface are enabled, and the data is handed to the codec.
 *
 * All register values are reverse engineered from the downstream vendor module
 * (snd-soc-mt6878-afe.ko): mtk_dai_adda_hw_params() for the downlink SRC/SDM
 * setup and mtk_adda_dl_ch{1,2}_mix for the connection-matrix mixer controls.
 * The uplink (capture), MTKAIF calibration and sidetone paths are added later.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "mt6878-afe-common.h"
#include "mt6878-afe-gpio.h"
#include "../common/mtk-afe-fe-dai.h"

enum {
	SUPPLY_SEQ_ADDA_MTKAIF_CFG,
	SUPPLY_SEQ_ADDA_UL_MTKAIF,
	SUPPLY_SEQ_ADDA_AFE_ON,
	SUPPLY_SEQ_ADDA_DL_ON,
	SUPPLY_SEQ_ADDA_UL_ON,
};

/*
 * MTKAIF shared RX pad-top config. Captured from stock earpiece playback;
 * the AFE_MTKAIF{0,1}_CFG0 registers (0x1190/0x11f0) are left at their
 * hardware default (0) as stock does - the active link config lives in the
 * adjacent 0x1194.. registers, which already hold the correct reset values.
 */
#define MTKAIF_PAD_VAL		0x000000b9

/* downlink SRC2_CON0 rate word (rate field pre-positioned, RE from the .ko) */
static int mtk_adda_dl_rate_transform(struct mtk_base_afe *afe,
				      unsigned int rate, u32 *val)
{
	switch (rate) {
	case 8000:
		*val = 0x000c1820;
		break;
	case 11025:
		*val = 0x010c1800;
		break;
	case 12000:
		*val = 0x020c1800;
		break;
	case 16000:
		*val = 0x040c1820;
		break;
	case 22050:
		*val = 0x050c1800;
		break;
	case 24000:
		*val = 0x060c1800;
		break;
	case 32000:
		*val = 0x080c1800;
		break;
	case 44100:
		*val = 0x090c1800;
		break;
	case 48000:
		*val = 0x0a0c1800;
		break;
	case 88200:
		*val = 0x0d0c1800;
		break;
	case 96000:
		*val = 0x0e0c1800;
		break;
	case 176400:
		*val = 0x110c1800;
		break;
	case 192000:
		*val = 0x120c1800;
		break;
	default:
		dev_err(afe->dev, "%s(), rate %u unsupported\n",
			__func__, rate);
		return -EINVAL;
	}

	return 0;
}

/* uplink SRC_CON0 rate word (RE from the stock capture ftrace) */
static int mtk_adda_ul_rate_transform(struct mtk_base_afe *afe,
				      unsigned int rate, u32 *val)
{
	switch (rate) {
	case 8000:
		*val = 0x00080400;
		break;
	case 16000:
		*val = 0x00040400;
		break;
	case 32000:
		*val = 0x00020400;
		break;
	case 48000:
		*val = 0x00060400;
		break;
	case 96000:
		*val = 0x000e0400;
		break;
	case 192000:
		*val = 0x00160400;
		break;
	default:
		dev_err(afe->dev, "%s(), rate %u unsupported\n",
			__func__, rate);
		return -EINVAL;
	}

	return 0;
}

/* connection-matrix mixers: route the DL0 memif into the ADDA downlink */
static const struct snd_kcontrol_new mtk_adda_dl_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL0_CH1", AFE_CONN_ADDA_DL_CH1,
				    I_DL0_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("PCM_1_CAP_CH1", AFE_CONN_ADDA_DL_CH1_PCM,
				    I_PCM_1_CAP_CH1, 1, 0),
};

static const struct snd_kcontrol_new mtk_adda_dl_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL0_CH2", AFE_CONN_ADDA_DL_CH2,
				    I_DL0_CH2, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("PCM_1_CAP_CH1", AFE_CONN_ADDA_DL_CH2_PCM,
				    I_PCM_1_CAP_CH1, 1, 0),
};

/* connection-matrix mixers: route the ADDA uplink into the VUL9 memif */
static const struct snd_kcontrol_new mtk_adda_vul9_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH1", AFE_CONN_VUL9_CH1,
				    I_ADDA_UL_CH1, 1, 0),
};

static const struct snd_kcontrol_new mtk_adda_vul9_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH2", AFE_CONN_VUL9_CH2,
				    I_ADDA_UL_CH2, 1, 0),
};

/*
 * The MTKAIF link configuration (CFG0/CFG1 enable and the RX pad config) is
 * shared between playback and capture. Track users so stopping one stream in
 * full duplex does not tear the link down for the other, and disable it when
 * the last stream stops.
 */
static int mtk_adda_mtkaif_get(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *priv = afe->platform_priv;
	int ret = 0;

	guard(mutex)(&priv->mtkaif_lock);
	if (priv->mtkaif_refs++ == 0) {
		ret = regmap_write(afe->regmap, AFE_MTKAIF0_CFG0,
				   AFE_MTKAIF_CFG0_CFG);
		if (!ret)
			ret = regmap_write(afe->regmap, AFE_MTKAIF1_CFG0,
					   AFE_MTKAIF_CFG0_CFG);
		if (!ret)
			ret = regmap_write(afe->regmap, AFE_MTKAIF0_CFG0,
					   AFE_MTKAIF_CFG0_EN);
		if (!ret)
			ret = regmap_write(afe->regmap, AFE_MTKAIF1_CFG0,
					   AFE_MTKAIF_CFG0_EN);
		if (ret)
			priv->mtkaif_refs--;
	}

	return ret;
}

static void mtk_adda_mtkaif_put(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *priv = afe->platform_priv;

	guard(mutex)(&priv->mtkaif_lock);
	if (WARN_ON_ONCE(priv->mtkaif_refs <= 0))
		return;
	if (--priv->mtkaif_refs)
		return;

	regmap_write(afe->regmap, AFE_MTKAIF0_CFG0, 0);
	regmap_write(afe->regmap, AFE_MTKAIF1_CFG0, 0);
	regmap_write(afe->regmap, AFE_MTKAIF0_RX_CFG2, 0);
	regmap_write(afe->regmap, AFE_MTKAIF1_RX_CFG2, 0);
	regmap_write(afe->regmap, AFE_ADDA_MTKAIF_RX_CFG0, 0);
}

static struct mtk_afe_adda_priv *mtk_adda_dai_priv(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	return afe_priv->dai_priv[MT6878_DAI_ADDA];
}

/*
 * The ADDA interface clock bits in AFE_ADDA_UL_DL_CON0 are shared by the
 * playback and capture stages: refcount them and clear the clock only when
 * the last DAPM user powers down.
 */
static int mtk_adda_ul_dl_clk_get(struct mtk_base_afe *afe)
{
	struct mtk_afe_adda_priv *priv = mtk_adda_dai_priv(afe);
	int ret = 0;

	guard(mutex)(&priv->lock);
	if (priv->ul_dl_clk_refs++ == 0) {
		ret = regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
					 AFE_ADDA_UL_DL_CON0_CLK_MASK,
					 AFE_ADDA_UL_DL_CON0_CLK_VAL);
		if (ret)
			priv->ul_dl_clk_refs--;
	}

	return ret;
}

static void mtk_adda_ul_dl_clk_put(struct mtk_base_afe *afe)
{
	struct mtk_afe_adda_priv *priv = mtk_adda_dai_priv(afe);

	guard(mutex)(&priv->lock);
	if (WARN_ON_ONCE(priv->ul_dl_clk_refs <= 0))
		return;
	if (--priv->ul_dl_clk_refs)
		return;

	regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
			   AFE_ADDA_UL_DL_CON0_CLK_MASK, 0);
}

/* Capture-only streams enable the downlink SRC to clock the shared ADDA block;
 * clear it on capture teardown unless a playback stream now owns it.
 */
static void mtk_adda_capture_dl_src_put(struct mtk_base_afe *afe)
{
	struct mtk_afe_adda_priv *priv = mtk_adda_dai_priv(afe);

	guard(mutex)(&priv->lock);
	if (!priv->dl_src_capture_on)
		return;
	priv->dl_src_capture_on = false;
	if (!priv->dl_playback_on)
		regmap_update_bits(afe->regmap, AFE_ADDA_DL_SRC2_CON0,
				   BIT(AFE_ADDA_DL_SRC2_CON0_SRC_ON_SFT) | BIT(0),
				   0);
}

static int mtk_adda_dl_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol,
			     int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mtk_afe_adda_priv *priv = mtk_adda_dai_priv(afe);
	int ret = 0;

	dev_dbg(afe->dev, "%s(), name %s, event 0x%x\n",
		__func__, w->name, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ret = mtk_adda_ul_dl_clk_get(afe);
		if (ret)
			return ret;
		ret = regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
					 AFE_ADDA_UL_DL_CON0_ADDA_AFE_ON,
					 AFE_ADDA_UL_DL_CON0_ADDA_AFE_ON);
		if (ret)
			goto err_clk;
		/* mux the MTKAIF downlink data line to the audio function */
		ret = mt6878_afe_gpio_request(afe, true, MT6878_DAI_ADDA, 0);
		if (ret) {
			regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
					   AFE_ADDA_UL_DL_CON0_ADDA_AFE_ON, 0);
			goto err_clk;
		}
		mutex_lock(&priv->lock);
		priv->dl_playback_on = true;
		mutex_unlock(&priv->lock);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* drop the downlink AFE-on, then drain before releasing pins */
		regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
				   AFE_ADDA_UL_DL_CON0_ADDA_AFE_ON, 0);
		usleep_range(125, 150);
		ret = mt6878_afe_gpio_request(afe, false, MT6878_DAI_ADDA, 0);
		mutex_lock(&priv->lock);
		priv->dl_playback_on = false;
		mutex_unlock(&priv->lock);
		mtk_adda_ul_dl_clk_put(afe);
		break;
	default:
		break;
	}

	return ret;

err_clk:
	mtk_adda_ul_dl_clk_put(afe);
	return ret;
}

/* Configure the MTKAIF RX pad that carries the samples to/from the MT6369
 * PMIC codec. Matches stock earpiece playback.
 */
static int mtk_adda_mtkaif_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol,
				 int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/*
		 * Enable both halves of the MTKAIF serial link so the downlink
		 * can clock samples to the codec. The uplink path enables this
		 * too; for a playback-only stream it must be done here or the
		 * MT6369 never receives the downlink data (silent output).
		 */
		ret = mtk_adda_mtkaif_get(afe);
		if (ret)
			return ret;
		ret = regmap_write(afe->regmap, AFE_ADDA_MTKAIF_RX_CFG0,
				   MTKAIF_PAD_VAL);
		if (ret)
			mtk_adda_mtkaif_put(afe);
		return ret;
	case SND_SOC_DAPM_POST_PMD:
		mtk_adda_mtkaif_put(afe);
		break;
	default:
		break;
	}

	return 0;
}

static int mtk_adda_ul_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol,
			     int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	int ret = 0;

	dev_dbg(afe->dev, "%s(), name %s, event 0x%x\n",
		__func__, w->name, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ret = mtk_adda_ul_dl_clk_get(afe);
		if (ret)
			return ret;
		ret = regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
					 AFE_ADDA_UL_DL_CON0_UL_CFG,
					 AFE_ADDA_UL_DL_CON0_UL_CFG);
		if (!ret)
			ret = regmap_update_bits(afe->regmap,
						 AFE_ADDA_UL_DL_CON0,
						 AFE_ADDA_UL_DL_CON0_ADDA_UL_AFE_ON,
						 AFE_ADDA_UL_DL_CON0_ADDA_UL_AFE_ON);
		if (ret)
			goto err_ul;
		/* mux the MTKAIF uplink data lines to the audio function */
		ret = mt6878_afe_gpio_request(afe, true, MT6878_DAI_ADDA, 1);
		if (ret)
			goto err_ul;
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* drop the uplink AFE-on/config before releasing the pins */
		regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
				   AFE_ADDA_UL_DL_CON0_ADDA_UL_AFE_ON |
				   AFE_ADDA_UL_DL_CON0_UL_CFG, 0);
		/* let the uplink SRC drain before the pins are released */
		usleep_range(125, 150);
		mtk_adda_capture_dl_src_put(afe);
		ret = mt6878_afe_gpio_request(afe, false, MT6878_DAI_ADDA, 1);
		mtk_adda_ul_dl_clk_put(afe);
		break;
	default:
		break;
	}

	return ret;

err_ul:
	regmap_update_bits(afe->regmap, AFE_ADDA_UL_DL_CON0,
			   AFE_ADDA_UL_DL_CON0_ADDA_UL_AFE_ON |
			   AFE_ADDA_UL_DL_CON0_UL_CFG, 0);
	mtk_adda_ul_dl_clk_put(afe);
	return ret;
}

/*
 * Bring up the MTKAIF serial link for the uplink direction. RE from the stock
 * capture ftrace: enable both link halves (CFG0 bit31) and the RX channels
 * (RX_CFG2), then assert the shared RX pad enable.
 */
static int mtk_adda_ul_mtkaif_event(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *kcontrol,
				    int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	unsigned int rx_cfg2_0 = AFE_MTKAIF_RX_CFG2_BASE;
	unsigned int rx_cfg2_1 = AFE_MTKAIF_RX_CFG2_BASE;
	int cycle0 = afe_priv->mtkaif_phase_cycle[0];
	int cycle1 = afe_priv->mtkaif_phase_cycle[1];
	int delay_cycle = cycle0 > cycle1 ? cycle0 - cycle1 : cycle1 - cycle0;
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/*
		 * Program the per-MISO RX sampling delay from the measured
		 * monitor cycle counts: delay the line with the lower count by
		 * the difference so both lines are sampled together. When both
		 * counts are equal the delay is zero.
		 */
		if (delay_cycle > AFE_MTKAIF_RXIF_DELAY_CYCLE_MAX) {
			dev_err(afe->dev,
				"MTKAIF RX cycle difference out of range: %d/%d\n",
				cycle0, cycle1);
			return -ERANGE;
		}
		if (cycle0 > cycle1)
			rx_cfg2_1 |= AFE_MTKAIF_RXIF_DELAY_DATA |
				     FIELD_PREP(AFE_MTKAIF_RXIF_DELAY_CYCLE_MASK,
						delay_cycle);
		else if (cycle1 > cycle0)
			rx_cfg2_0 |= AFE_MTKAIF_RXIF_DELAY_DATA |
				     FIELD_PREP(AFE_MTKAIF_RXIF_DELAY_CYCLE_MASK,
						delay_cycle);

		ret = mtk_adda_mtkaif_get(afe);
		if (ret)
			return ret;

		ret = regmap_write(afe->regmap, AFE_MTKAIF0_RX_CFG2, rx_cfg2_0);
		if (!ret)
			ret = regmap_write(afe->regmap, AFE_MTKAIF1_RX_CFG2,
					   rx_cfg2_1);
		if (!ret)
			ret = regmap_write(afe->regmap, AFE_ADDA_MTKAIF_RX_CFG0,
					   AFE_ADDA_MTKAIF_RX_CFG0_UL);
		if (ret)
			mtk_adda_mtkaif_put(afe);
		return ret;
	case SND_SOC_DAPM_POST_PMD:
		mtk_adda_mtkaif_put(afe);
		break;
	default:
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget mtk_dai_adda_widgets[] = {
	/* inter-connections */
	SND_SOC_DAPM_MIXER("ADDA_DL_CH1", SND_SOC_NOPM, 0, 0,
			   mtk_adda_dl_ch1_mix,
			   ARRAY_SIZE(mtk_adda_dl_ch1_mix)),
	SND_SOC_DAPM_MIXER("ADDA_DL_CH2", SND_SOC_NOPM, 0, 0,
			   mtk_adda_dl_ch2_mix,
			   ARRAY_SIZE(mtk_adda_dl_ch2_mix)),

	SND_SOC_DAPM_SUPPLY_S("ADDA Playback Enable", SUPPLY_SEQ_ADDA_DL_ON,
			      AFE_ADDA_DL_SRC2_CON0,
			      AFE_ADDA_DL_SRC2_CON0_SRC_ON_SFT, 0,
			      mtk_adda_dl_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY_S("MTKAIF Config", SUPPLY_SEQ_ADDA_MTKAIF_CFG,
			      SND_SOC_NOPM, 0, 0, mtk_adda_mtkaif_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	/* uplink (capture) inter-connections */
	SND_SOC_DAPM_MIXER("VUL9_CH1", SND_SOC_NOPM, 0, 0,
			   mtk_adda_vul9_ch1_mix,
			   ARRAY_SIZE(mtk_adda_vul9_ch1_mix)),
	SND_SOC_DAPM_MIXER("VUL9_CH2", SND_SOC_NOPM, 0, 0,
			   mtk_adda_vul9_ch2_mix,
			   ARRAY_SIZE(mtk_adda_vul9_ch2_mix)),

	SND_SOC_DAPM_SUPPLY_S("ADDA Capture Enable", SUPPLY_SEQ_ADDA_UL_ON,
			      AFE_ADDA_UL_SRC_CON0,
			      AFE_ADDA_UL_SRC_CON0_SRC_ON_SFT, 0,
			      mtk_adda_ul_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY_S("ADDA UL MTKAIF", SUPPLY_SEQ_ADDA_UL_MTKAIF,
			      SND_SOC_NOPM, 0, 0, mtk_adda_ul_mtkaif_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route mtk_dai_adda_routes[] = {
	/* playback */
	{"ADDA_DL_CH1", "DL0_CH1", "DL0"},
	{"ADDA_DL_CH2", "DL0_CH2", "DL0"},
	{"ADDA_DL_CH1", "PCM_1_CAP_CH1", "PCM 1 Capture"},
	{"ADDA_DL_CH2", "PCM_1_CAP_CH1", "PCM 1 Capture"},

	{"ADDA Playback", NULL, "ADDA_DL_CH1"},
	{"ADDA Playback", NULL, "ADDA_DL_CH2"},

	{"ADDA Playback", NULL, "ADDA Playback Enable"},
	{"ADDA Playback", NULL, "MTKAIF Config"},

	/* capture: ADDA uplink -> connection matrix -> VUL9 memif */
	{"VUL9_CH1", "ADDA_UL_CH1", "ADDA Capture"},
	{"VUL9_CH2", "ADDA_UL_CH2", "ADDA Capture"},

	{"UL9", NULL, "VUL9_CH1"},
	{"UL9", NULL, "VUL9_CH2"},

	{"ADDA Capture", NULL, "ADDA Capture Enable"},
	{"ADDA Capture", NULL, "ADDA UL MTKAIF"},
};

/*
 * Downlink digital gain (AFE_ADDA_DL_SRC2_CON1): two copies of a linear
 * 16-bit gain, 0xf74f being 0 dB. Exposed in 1 dB steps from -40 dB to
 * 0 dB, with 0 as mute. It sits in front of both the earpiece and the
 * loudspeaker, also during a call, and extends the analog output gains,
 * which do not go below -10 dB.
 */
#define MTK_ADDA_DL_GAIN_MAX	41

static const u16 mtk_adda_dl_gain_table[MTK_ADDA_DL_GAIN_MAX + 1] = {
	0x0000, 0x0279, 0x02c6, 0x031d, 0x037e, 0x03eb, 0x0466, 0x04ef,
	0x0589, 0x0636, 0x06f8, 0x07d2, 0x08c6, 0x09d8, 0x0b0c, 0x0c65,
	0x0de8, 0x0f9b, 0x1182, 0x13a5, 0x160b, 0x18bb, 0x1bc0, 0x1f22,
	0x22ef, 0x2732, 0x2bfa, 0x3158, 0x375e, 0x3e1f, 0x45b3, 0x4e35,
	0x57c0, 0x6275, 0x6e78, 0x7bf3, 0x8b12, 0x9c0b, 0xaf15, 0xc472,
	0xdc6a, 0xf74f,
};

static const DECLARE_TLV_DB_SCALE(mtk_adda_dl_gain_tlv, -4100, 100, 1);

static u32 mtk_adda_dl_gain_word(unsigned int val)
{
	u32 g = mtk_adda_dl_gain_table[min(val, MTK_ADDA_DL_GAIN_MAX)];

	return g << 16 | g;
}

static struct mtk_afe_adda_priv *mtk_adda_priv(struct snd_kcontrol *kcontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	return afe_priv->dai_priv[MT6878_DAI_ADDA];
}

static int mtk_adda_dl_gain_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = mtk_adda_priv(kcontrol)->dl_gain;

	return 0;
}

static int mtk_adda_dl_gain_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mtk_afe_adda_priv *adda_priv = mtk_adda_priv(kcontrol);
	unsigned int val = ucontrol->value.integer.value[0];

	if (val > MTK_ADDA_DL_GAIN_MAX)
		return -EINVAL;
	if (val == adda_priv->dl_gain)
		return 0;

	adda_priv->dl_gain = val;

	/* hw_params programs it otherwise; only touch a powered AFE */
	if (pm_runtime_get_if_in_use(afe->dev) > 0) {
		regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON1,
			     mtk_adda_dl_gain_word(val));
		pm_runtime_put(afe->dev);
	}

	return 1;
}

static const struct snd_kcontrol_new mtk_adda_controls[] = {
	SOC_SINGLE_EXT_TLV("ADDA DL Playback Volume", SND_SOC_NOPM, 0,
			   MTK_ADDA_DL_GAIN_MAX, 0, mtk_adda_dl_gain_get,
			   mtk_adda_dl_gain_put, mtk_adda_dl_gain_tlv),
};

/* dai ops */
static int mtk_dai_adda_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	unsigned int rate = params_rate(params);
	struct mtk_afe_adda_priv *adda_priv;
	u32 rate_word;
	int ret;

	adda_priv = afe_priv->dai_priv[dai->id];
	if (!adda_priv)
		return -EINVAL;

	dev_dbg(afe->dev, "%s(), id %d, stream %d, rate %d\n",
		__func__, dai->id, substream->stream, rate);

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		adda_priv->ul_rate = rate;

		/*
		 * Enable the ADDA downlink SRC as well: the stock capture path
		 * turns the DL SRC on to clock the shared ADDA block even when
		 * only capturing (no DL data flows without the DL interconnect).
		 * Leave it alone when a playback stream has already set it up,
		 * possibly at another rate (e.g. a call at 16 kHz).
		 */
		if (!snd_soc_dai_stream_active(dai, SNDRV_PCM_STREAM_PLAYBACK)) {
			regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON0,
				     AFE_ADDA_DL_SRC2_48K |
				     BIT(AFE_ADDA_DL_SRC2_CON0_SRC_ON_SFT) |
				     BIT(0));
			regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON1,
				     mtk_adda_dl_gain_word(adda_priv->dl_gain));
			regmap_write(afe->regmap, AFE_ADDA_DL_SDM_DITHER_CON,
				     0x190000);
			guard(mutex)(&adda_priv->lock);
			adda_priv->dl_src_capture_on = true;
		}

		/* uplink SRC gain (0 dB) - without this the SRC output is muted */
		regmap_write(afe->regmap, AFE_ADDA_UL_SRC_CON1,
			     AFE_ADDA_UL_SRC_CON1_VAL);
		regmap_write(afe->regmap, AFE_ADDA_UL_SRC2_CON1,
			     AFE_ADDA_UL_SRC_CON1_VAL);

		/* uplink SRC fixed coefficient/voice-mode setup (RE verbatim) */
		regmap_write(afe->regmap, AFE_ADDA_UL_SRC_VOICE_MODE_CFG1, 0);
		regmap_write(afe->regmap, AFE_ADDA_UL_SRC_VOICE_MODE_CFG2,
			     0x00003fb8);
		regmap_write(afe->regmap, AFE_ADDA_UL_SRC_VOICE_MODE_CFG3,
			     0x3fb80000);
		regmap_write(afe->regmap, AFE_ADDA_UL_SRC_VOICE_MODE_CFG4,
			     0x3fb80000);
		regmap_write(afe->regmap, AFE_ADDA_UL_SRC_VOICE_MODE_CFG5,
			     0x0000c048);

		/*
		 * program the UL SRC rate; the SRC-on bit is driven by DAPM and
		 * may already be set (e.g. the uplink feeds the modem PCM, whose
		 * playback path powers it before the capture stream is set up)
		 */
		ret = mtk_adda_ul_rate_transform(afe, rate, &rate_word);
		if (ret)
			return ret;
		regmap_update_bits(afe->regmap, AFE_ADDA_UL_SRC_CON0,
				   (u32)~BIT(AFE_ADDA_UL_SRC_CON0_SRC_ON_SFT),
				   rate_word);

		/* The ADDA UL clock/AFE-on are driven by the DAPM event. */
		return 0;
	}

	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	adda_priv->dl_rate = rate;

	/* clean the sigma-delta modulator path */
	regmap_write(afe->regmap, AFE_ADDA_DL_SDM_DCCOMP_CON, 0);
	regmap_write(afe->regmap, AFE_ADDA_DL_SDM_TEST, 0);

	/* set the downlink SRC rate and turn the SRC on (bit1) plus the
	 * downlink mute-off/enable at bit0, matching stock playback.
	 */
	ret = mtk_adda_dl_rate_transform(afe, rate, &rate_word);
	if (ret)
		return ret;
	regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON0,
		     rate_word |
		     BIT(AFE_ADDA_DL_SRC2_CON0_SRC_ON_SFT) | BIT(0));
	regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON1,
		     mtk_adda_dl_gain_word(adda_priv->dl_gain));

	/* sigma-delta dither */
	regmap_write(afe->regmap, AFE_ADDA_DL_SDM_DITHER_CON, 0x190000);
	regmap_update_bits(afe->regmap, AFE_ADDA_DL_SDM_DITHER_CON, 0x1f, 0);

	return 0;
}

static const struct snd_soc_dai_ops mtk_dai_adda_ops = {
	.hw_params = mtk_dai_adda_hw_params,
};

/* dai driver */
#define MTK_ADDA_PLAYBACK_RATES (SNDRV_PCM_RATE_8000_48000 |\
				 SNDRV_PCM_RATE_88200 |\
				 SNDRV_PCM_RATE_96000 |\
				 SNDRV_PCM_RATE_176400 |\
				 SNDRV_PCM_RATE_192000)

/* the uplink SRC has no 11.025/22.05/44.1 kHz family, nor 12/24 kHz */
#define MTK_ADDA_CAPTURE_RATES (SNDRV_PCM_RATE_8000 |\
				SNDRV_PCM_RATE_16000 |\
				SNDRV_PCM_RATE_32000 |\
				SNDRV_PCM_RATE_48000 |\
				SNDRV_PCM_RATE_96000 |\
				SNDRV_PCM_RATE_192000)

#define MTK_ADDA_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			  SNDRV_PCM_FMTBIT_S24_LE |\
			  SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mtk_dai_adda_driver[] = {
	{
		.name = "ADDA",
		.id = MT6878_DAI_ADDA,
		.playback = {
			.stream_name = "ADDA Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ADDA_PLAYBACK_RATES,
			.formats = MTK_ADDA_FORMATS,
		},
		.capture = {
			.stream_name = "ADDA Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ADDA_CAPTURE_RATES,
			.formats = MTK_ADDA_FORMATS,
		},
		.ops = &mtk_dai_adda_ops,
	},
};

static int mt6878_dai_adda_set_priv(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct mtk_afe_adda_priv *priv;

	priv = devm_kzalloc(afe->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->lock);
	priv->dl_gain = MTK_ADDA_DL_GAIN_MAX;	/* 0 dB */
	afe_priv->dai_priv[MT6878_DAI_ADDA] = priv;

	return 0;
}

int mt6878_dai_adda_register(struct mtk_base_afe *afe)
{
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mtk_dai_adda_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mtk_dai_adda_driver);

	dai->controls = mtk_adda_controls;
	dai->num_controls = ARRAY_SIZE(mtk_adda_controls);
	dai->dapm_widgets = mtk_dai_adda_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtk_dai_adda_widgets);
	dai->dapm_routes = mtk_dai_adda_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtk_dai_adda_routes);

	return mt6878_dai_adda_set_priv(afe);
}
