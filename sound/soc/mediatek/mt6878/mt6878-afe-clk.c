// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6878 AFE clock control
 *
 * Copyright (c) 2026 Jan Benedikt <karagos01@gmail.com>
 *
 * The clock bring-up follows the downstream vendor module's mt6878_init_clock()
 * and its runtime-PM clock enable/disable helpers, reconstructed from the
 * reverse-engineered snd-soc-mt6878-afe.ko:
 *
 *   - All 34 named clocks (aud_* gates, top_* muxes/dividers, *_ck_peri bus
 *     clocks) are fetched from device tree.
 *   - The apmixedsys, topckgen and infracfg syscons are looked up by phandle
 *     so the APLL2 state can be verified while the topckgen audio muxes,
 *     dividers and APLL2 rate are driven through the registered clocks.
 *   - The always-on peripheral bus clocks are enabled once; the APLL-fed muxes
 *     are parked on the 26 MHz crystal (the IPM2.0 "hopping & 26M" scheme).
 *   - runtime resume/suspend enable/disable the AFE sub-block gates and the
 *     audio-interface and audio-H bus muxes through the clock framework; the
 *     ETDM_IN4/OUT4 gates are driven through the parent audiosys provider.
 *
 * The aud_* gates are provided by the audiosys clock controller, which shares
 * the AFE register region (see the "mediatek,mt6878-audiosys" syscon in the
 * binding); that controller is a separate driver and must be present for this
 * AFE to bind.
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/arm-smccc.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/regmap.h>

#include "mt6878-afe-clk.h"
#include "mt6878-afe-common.h"

/*
 * MediaTek audio secure-monitor call. The stock driver issues this whenever
 * the AFE clocks are turned on (sub-command 7); it hands the audio clock
 * state to the secure world.
 */
#define MT6878_AUDIO_SMC_ID		0xc2000517
#define MT6878_AUDIO_SMC_OP_CLK_ON	7

static const char *const aud_clks[MT6878_CLK_NUM] = {
	[MT6878_CLK_AUD_HOPPING]		= "aud_hopping_clk",
	[MT6878_CLK_AUD_F26M]			= "aud_f26m_clk",
	[MT6878_CLK_AUD_DL0_DAC]		= "aud_dl0_dac_clk",
	[MT6878_CLK_AUD_DL0_DAC_HIRES]		= "aud_dl0_dac_hires_clk",
	[MT6878_CLK_AUD_DL0_DAC_PREDIS]		= "aud_dl0_dac_predis_clk",
	[MT6878_CLK_AUD_UL0_ADC]		= "aud_ul0_adc_clk",
	[MT6878_CLK_AUD_UL0_ADC_HIRES]		= "aud_ul0_adc_hires_clk",
	[MT6878_CLK_AUD_UL1_ADC]		= "aud_ul1_adc_clk",
	[MT6878_CLK_AUD_UL1_ADC_HIRES]		= "aud_ul1_adc_hires_clk",
	[MT6878_CLK_AUD_APLL1]			= "aud_apll1_clk",
	[MT6878_CLK_AUD_APLL2]			= "aud_apll2_clk",
	[MT6878_CLK_AUD_APLL_TUNER1]		= "aud_apll_tuner1_clk",
	[MT6878_CLK_AUD_APLL_TUNER2]		= "aud_apll_tuner2_clk",
	[MT6878_CLK_TOP_MUX_AUDIO_INT]		= "top_mux_audio_int",
	[MT6878_CLK_TOP_MAINPLL_D4_D4]		= "top_mainpll_d4_d4",
	[MT6878_CLK_TOP_MUX_AUD_1]		= "top_mux_aud_1",
	[MT6878_CLK_TOP_APLL1_CK]		= "top_apll1_ck",
	[MT6878_CLK_TOP_MUX_AUD_2]		= "top_mux_aud_2",
	[MT6878_CLK_TOP_APLL2_CK]		= "top_apll2_ck",
	[MT6878_CLK_TOP_MUX_AUD_ENG1]		= "top_mux_aud_eng1",
	[MT6878_CLK_TOP_APLL1_D4]		= "top_apll1_d4",
	[MT6878_CLK_TOP_MUX_AUD_ENG2]		= "top_mux_aud_eng2",
	[MT6878_CLK_TOP_APLL2_D4]		= "top_apll2_d4",
	[MT6878_CLK_TOP_MUX_AUDIO_H]		= "top_mux_audio_h",
	[MT6878_CLK_TOP_APLL1_D2]		= "top_apll1_d2",
	[MT6878_CLK_TOP_APLL2_D2]		= "top_apll2_d2",
	[MT6878_CLK_TOP_I2SIN1_M_SEL]		= "top_i2sin1_m_sel",
	[MT6878_CLK_TOP_FMI2S_M_SEL]		= "top_fmi2s_m_sel",
	[MT6878_CLK_TOP_APLL12_DIV_I2SIN1]	= "top_apll12_div_i2sin1",
	[MT6878_CLK_TOP_APLL12_DIV_FMI2S]	= "top_apll12_div_fmi2s",
	[MT6878_CLK_TOP_CLK26M]			= "top_clk26m_clk",
	[MT6878_CLK_AUD_SLV_CK_PERI]		= "aud_slv_ck_peri",
	[MT6878_CLK_AUD_MST_CK_PERI]		= "aud_mst_ck_peri",
	[MT6878_CLK_AUD_INTBUS_CK_PERI]		= "aud_intbus_ck_peri",
};

static void mt6878_apll2_park_muxes(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct clk *clk_26m = afe_priv->clk[MT6878_CLK_TOP_CLK26M];

	clk_set_parent(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_H], clk_26m);
	clk_set_parent(afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_ENG2], clk_26m);
	clk_set_parent(afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_2], clk_26m);
}

/*
 * Enable APLL2 and the topckgen/AFE clock path used by the ETDM I2S speaker
 * bus. The APLL2 frequency, topckgen mux parents and divider/gate clocks are
 * all driven through the clock framework so this works on a clean boot with
 * no bootloader-preprogrammed APLL2 state; the PLL change strobe and enable
 * bit are handled by the apmixedsys clock driver.
 */
int mt6878_apll2_enable(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct regmap *apmixed = afe_priv->apmixedsys;
	struct clk *apll2 = afe_priv->clk[MT6878_CLK_TOP_APLL2_CK];
	struct clk *apll2_d4 = afe_priv->clk[MT6878_CLK_TOP_APLL2_D4];
	struct clk *mux_aud2 = afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_2];
	struct clk *mux_engen2 = afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_ENG2];
	struct clk *mux_audioh = afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_H];
	unsigned long rate;
	u32 con1 = 0, pcw = 0, pll_en = 0;
	int ret;

	if (afe_priv->apll2_enabled)
		return 0;

	ret = clk_set_rate(apll2, MT6878_APLL2_RATE_HZ);
	if (ret) {
		dev_err(afe->dev, "failed to set APLL2 rate: %d\n", ret);
		return ret;
	}
	rate = clk_get_rate(apll2);
	if (rate < MT6878_APLL2_RATE_HZ - MT6878_APLL2_RATE_HZ / 200 ||
	    rate > MT6878_APLL2_RATE_HZ + MT6878_APLL2_RATE_HZ / 200) {
		dev_err(afe->dev, "APLL2 rate is %lu Hz, expected %llu Hz\n",
			rate, MT6878_APLL2_RATE_HZ);
		return -EINVAL;
	}

	ret = clk_set_parent(mux_aud2, apll2);
	if (ret) {
		dev_err(afe->dev, "failed to select APLL2 for aud_2: %d\n", ret);
		return ret;
	}
	ret = clk_set_parent(mux_engen2, apll2_d4);
	if (ret) {
		dev_err(afe->dev, "failed to select APLL2_D4 for aud_engen2: %d\n",
			ret);
		goto err_park;
	}
	ret = clk_set_parent(mux_audioh, apll2);
	if (ret) {
		dev_err(afe->dev, "failed to select APLL2 for audio_h: %d\n",
			ret);
		goto err_park;
	}

	/*
	 * Enable the AFE APLL2/tuner gates through the audiosys clock
	 * controller; this also prepares and enables the topckgen mux and the
	 * APLL2 PLL through the clock framework.
	 */
	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_AUD_APLL2]);
	if (ret) {
		dev_err(afe->dev, "failed to enable APLL2 gate: %d\n", ret);
		goto err_park;
	}
	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_AUD_APLL_TUNER2]);
	if (ret) {
		dev_err(afe->dev, "failed to enable APLL2 tuner gate: %d\n",
			ret);
		goto err_apll2_gate;
	}

	/* verify the PLL enable state programmed by the clock framework */
	usleep_range(20, 40);
	ret = regmap_read(apmixed, MT6878_PLLEN_ALL_REG, &pll_en);
	if (ret)
		goto err_tuner_gate;
	if (!(pll_en & BIT(MT6878_APLL2_PLL_EN_BIT))) {
		dev_err(afe->dev, "APLL2 did not start: PLLEN_ALL=%#x\n",
			pll_en);
		ret = -EIO;
		goto err_tuner_gate;
	}

	/* program the AFE APLL2 tuner and enable the APLL2 engine */
	regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG,
			   AFE_APLL2_TUNER_CFG_XTAL_EN_128FS_SEL_MASK <<
			   AFE_APLL2_TUNER_CFG_XTAL_EN_128FS_SEL_SFT |
			   AFE_APLL2_TUNER_CFG_APLL_DIV_MASK <<
			   AFE_APLL2_TUNER_CFG_APLL_DIV_SFT |
			   AFE_APLL2_TUNER_CFG_UPPER_BOUND_MASK <<
			   AFE_APLL2_TUNER_CFG_UPPER_BOUND_SFT,
			   0x2 << AFE_APLL2_TUNER_CFG_XTAL_EN_128FS_SEL_SFT |
			   7 << AFE_APLL2_TUNER_CFG_APLL_DIV_SFT |
			   3 << AFE_APLL2_TUNER_CFG_UPPER_BOUND_SFT);
	regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG,
			   AFE_APLL2_TUNER_CFG_FREQ_TUNER_EN,
			   AFE_APLL2_TUNER_CFG_FREQ_TUNER_EN);
	regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
			   AUDIO_ENGEN_CON0_APLL2_EN_ON,
			   AUDIO_ENGEN_CON0_APLL2_EN_ON);

	afe_priv->apll2_enabled = true;
	regmap_read(apmixed, MT6878_APLL2_CON1_REG, &con1);
	regmap_read(apmixed, MT6878_APLL2_CON2_REG, &pcw);
	dev_info(afe->dev,
		 "APLL2 on: CON1=%#x CON2=%#x rate=%lu PLLEN_ALL=%#x\n",
		 con1, pcw, rate, pll_en);
	return 0;

err_tuner_gate:
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_AUD_APLL_TUNER2]);
err_apll2_gate:
	mt6878_apll2_park_muxes(afe);
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_AUD_APLL2]);
	return ret;
err_park:
	mt6878_apll2_park_muxes(afe);
	return ret;
}

void mt6878_apll2_disable(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	if (!afe_priv->apll2_enabled)
		return;

	regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
			   AUDIO_ENGEN_CON0_APLL2_EN_ON, 0);
	regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG,
			   AFE_APLL2_TUNER_CFG_FREQ_TUNER_EN, 0);

	/* park the muxes on 26 MHz before stopping the APLL2 parents */
	mt6878_apll2_park_muxes(afe);
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_AUD_APLL_TUNER2]);
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_AUD_APLL2]);

	afe_priv->apll2_enabled = false;
	dev_dbg(afe->dev, "APLL2 off\n");
}

/*
 * Program the I2SIN1 master-clock divider to mclk_rate from APLL2 through
 * the registered topckgen mux/divider clocks.
 */
int mt6878_i2s_mclk_enable(struct mtk_base_afe *afe, unsigned int mclk_rate)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct clk *div_clk = afe_priv->clk[MT6878_CLK_TOP_APLL12_DIV_I2SIN1];
	struct clk *mux_clk = afe_priv->clk[MT6878_CLK_TOP_I2SIN1_M_SEL];
	unsigned long div, rate;
	int ret;

	if (!mclk_rate || MT6878_APLL2_RATE_HZ % mclk_rate)
		return -EINVAL;
	div = MT6878_APLL2_RATE_HZ / mclk_rate;
	if (!div || div > 256)
		return -EINVAL;

	ret = clk_set_parent(mux_clk, afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_2]);
	if (ret)
		return ret;
	ret = clk_set_rate(div_clk, mclk_rate);
	if (ret)
		return ret;
	rate = clk_get_rate(div_clk);
	if (rate != mclk_rate) {
		dev_err(afe->dev, "I2SIN1 MCK rate %lu != requested %u\n",
			rate, mclk_rate);
		return -EINVAL;
	}

	return clk_prepare_enable(div_clk);
}

void mt6878_i2s_mclk_disable(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_APLL12_DIV_I2SIN1]);
}

static void mt6878_set_parent(struct mtk_base_afe *afe, int clk_id,
			      int parent_id)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_set_parent(afe_priv->clk[clk_id], afe_priv->clk[parent_id]);
	if (ret)
		dev_info(afe->dev, "clk_set_parent %s-%s failed %d\n",
			 aud_clks[clk_id], aud_clks[parent_id], ret);
}

/* Enable the always-on peripheral bus clocks (kept on for the device life). */
static int mt6878_afe_enable_ao_clock(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_AUD_INTBUS_CK_PERI]);
	if (ret)
		goto err_intbus;

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_AUD_SLV_CK_PERI]);
	if (ret)
		goto err_slv;

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_AUD_MST_CK_PERI]);
	if (ret)
		goto err_mst;

	return 0;

err_mst:
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_AUD_SLV_CK_PERI]);
err_slv:
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_AUD_INTBUS_CK_PERI]);
err_intbus:
	dev_info(afe->dev, "failed to enable always-on peri clocks %d\n", ret);
	return ret;
}

/*
 * Park the APLL-fed audio muxes (aud_1, aud_2, audio_h) on the 26 MHz crystal.
 * Done once at init so the audio tree starts from a known, low-power state.
 */
static int mt6878_afe_disable_apll(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_H]);
	if (ret)
		goto err_audio_h;

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_1]);
	if (ret)
		goto err_aud_1;
	mt6878_set_parent(afe, MT6878_CLK_TOP_MUX_AUD_1, MT6878_CLK_TOP_CLK26M);

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_2]);
	if (ret)
		goto err_aud_2;
	mt6878_set_parent(afe, MT6878_CLK_TOP_MUX_AUD_2, MT6878_CLK_TOP_CLK26M);

	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_1]);
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_2]);
	mt6878_set_parent(afe, MT6878_CLK_TOP_MUX_AUDIO_H, MT6878_CLK_TOP_CLK26M);
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_H]);

	return 0;

err_aud_2:
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUD_1]);
err_aud_1:
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_H]);
err_audio_h:
	dev_info(afe->dev, "failed to park APLL muxes on 26M %d\n", ret);
	return ret;
}

static const int mt6878_afe_gate_ids[] = {
	MT6878_CLK_AUD_HOPPING,
	MT6878_CLK_AUD_F26M,
	MT6878_CLK_AUD_DL0_DAC,
	MT6878_CLK_AUD_DL0_DAC_HIRES,
	MT6878_CLK_AUD_DL0_DAC_PREDIS,
	MT6878_CLK_AUD_UL0_ADC,
	MT6878_CLK_AUD_UL0_ADC_HIRES,
	MT6878_CLK_AUD_UL1_ADC,
	MT6878_CLK_AUD_UL1_ADC_HIRES,
};

static int mt6878_afe_enable_gates(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(mt6878_afe_gate_ids); i++) {
		int id = mt6878_afe_gate_ids[i];

		ret = clk_prepare_enable(afe_priv->clk[id]);
		if (ret) {
			while (--i >= 0) {
				const int gate = mt6878_afe_gate_ids[i];

				clk_disable_unprepare(afe_priv->clk[gate]);
			}
			dev_err(afe->dev, "failed to enable AFE gate %s: %d\n",
				aud_clks[id], ret);
			return ret;
		}
	}

	return 0;
}

static void mt6878_afe_disable_gates(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int i;

	for (i = ARRAY_SIZE(mt6878_afe_gate_ids) - 1; i >= 0; i--)
		clk_disable_unprepare(afe_priv->clk[mt6878_afe_gate_ids[i]]);
}

int mt6878_afe_enable_clock(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct arm_smccc_res res;
	int ret;

	ret = mt6878_afe_enable_gates(afe);
	if (ret)
		return ret;

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_INT]);
	if (ret)
		goto err_audio_int;
	mt6878_set_parent(afe, MT6878_CLK_TOP_MUX_AUDIO_INT,
			  MT6878_CLK_TOP_CLK26M);

	ret = clk_prepare_enable(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_H]);
	if (ret)
		goto err_audio_h;
	mt6878_set_parent(afe, MT6878_CLK_TOP_MUX_AUDIO_H, MT6878_CLK_TOP_CLK26M);

	arm_smccc_smc(MT6878_AUDIO_SMC_ID, MT6878_AUDIO_SMC_OP_CLK_ON,
		      0, 0, 0, 0, 0, 0, &res);

	return 0;

err_audio_h:
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_INT]);
err_audio_int:
	mt6878_afe_disable_gates(afe);
	dev_info(afe->dev, "failed to enable AFE clocks %d\n", ret);
	return ret;
}

void mt6878_afe_disable_clock(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	mt6878_set_parent(afe, MT6878_CLK_TOP_MUX_AUDIO_INT,
			  MT6878_CLK_TOP_CLK26M);
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_INT]);

	mt6878_set_parent(afe, MT6878_CLK_TOP_MUX_AUDIO_H, MT6878_CLK_TOP_CLK26M);
	clk_disable_unprepare(afe_priv->clk[MT6878_CLK_TOP_MUX_AUDIO_H]);

	mt6878_afe_disable_gates(afe);
}

static void mt6878_clk_put_action(void *data)
{
	struct clk *clk = data;

	clk_put(clk);
}

static struct clk *mt6878_afe_get_etdm_clk(struct mtk_base_afe *afe,
					   unsigned int id)
{
	struct of_phandle_args clkspec = {
		.args_count = 1,
	};

	if (!afe->dev->parent || !afe->dev->parent->of_node)
		return ERR_PTR(-ENODEV);

	clkspec.np = afe->dev->parent->of_node;
	clkspec.args[0] = id;
	return of_clk_get_from_provider(&clkspec);
}

/*
 * The ETDM_IN4/OUT4 sub-block gates are registered by the parent audiosys
 * clock controller (which is also the AFE node's parent). They are not part
 * of the AFE node's clock list, so resolve them directly from that provider
 * and drive them through the clock framework with the rest of the audiosys
 * gates.
 */
int mt6878_afe_etdm_clk_enable(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_prepare_enable(afe_priv->etdm_in4_clk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(afe_priv->etdm_out4_clk);
	if (ret)
		clk_disable_unprepare(afe_priv->etdm_in4_clk);

	return ret;
}

void mt6878_afe_etdm_clk_disable(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	clk_disable_unprepare(afe_priv->etdm_out4_clk);
	clk_disable_unprepare(afe_priv->etdm_in4_clk);
}

int mt6878_init_clock(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct device_node *np = afe->dev->of_node;
	int i, ret;

	afe_priv->clk = devm_kcalloc(afe->dev, MT6878_CLK_NUM,
				     sizeof(*afe_priv->clk), GFP_KERNEL);
	if (!afe_priv->clk)
		return -ENOMEM;

	for (i = 0; i < MT6878_CLK_NUM; i++) {
		afe_priv->clk[i] = devm_clk_get(afe->dev, aud_clks[i]);
		if (IS_ERR(afe_priv->clk[i]))
			return dev_err_probe(afe->dev, PTR_ERR(afe_priv->clk[i]),
					     "devm_clk_get %s failed\n",
					     aud_clks[i]);
	}

	afe_priv->etdm_in4_clk = mt6878_afe_get_etdm_clk(afe,
							 CLK_AFE_ETDM_IN4);
	if (IS_ERR(afe_priv->etdm_in4_clk))
		return dev_err_probe(afe->dev, PTR_ERR(afe_priv->etdm_in4_clk),
				     "failed to get ETDM IN4 clock\n");
	ret = devm_add_action_or_reset(afe->dev, mt6878_clk_put_action,
				       afe_priv->etdm_in4_clk);
	if (ret)
		return ret;

	afe_priv->etdm_out4_clk = mt6878_afe_get_etdm_clk(afe,
							  CLK_AFE_ETDM_OUT4);
	if (IS_ERR(afe_priv->etdm_out4_clk))
		return dev_err_probe(afe->dev, PTR_ERR(afe_priv->etdm_out4_clk),
				     "failed to get ETDM OUT4 clock\n");
	ret = devm_add_action_or_reset(afe->dev, mt6878_clk_put_action,
				       afe_priv->etdm_out4_clk);
	if (ret)
		return ret;

	afe_priv->topckgen = syscon_regmap_lookup_by_phandle(np,
							     "mediatek,topckgen");
	if (IS_ERR(afe_priv->topckgen))
		return dev_err_probe(afe->dev, PTR_ERR(afe_priv->topckgen),
				     "cannot find topckgen controller\n");

	afe_priv->apmixedsys = syscon_regmap_lookup_by_phandle(np,
							       "mediatek,apmixedsys");
	if (IS_ERR(afe_priv->apmixedsys))
		return dev_err_probe(afe->dev, PTR_ERR(afe_priv->apmixedsys),
				     "cannot find apmixedsys controller\n");

	afe_priv->infracfg = syscon_regmap_lookup_by_phandle(np,
							     "mediatek,infracfg");
	if (IS_ERR(afe_priv->infracfg))
		return dev_err_probe(afe->dev, PTR_ERR(afe_priv->infracfg),
				     "cannot find infracfg controller\n");

	/* APLL2 rate is programmed through the clock framework when needed */
	afe_priv->apll2_enabled = false;

	ret = mt6878_afe_disable_apll(afe);
	if (ret)
		return ret;

	ret = mt6878_afe_enable_ao_clock(afe);
	if (ret)
		return ret;

	return 0;
}
