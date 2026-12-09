/*
 * Copyright (c) 2021 Teslabs Engineering S.L.
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT st_stm32_currsmp_shunt

#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <stm32_ll_adc.h>

#include <spinner/drivers/currsmp.h>
#include <spinner/utils/stm32_adc.h>

LOG_MODULE_REGISTER(currsmp_shunt_stm32, CONFIG_SPINNER_CURRSMP_LOG_LEVEL);

/*******************************************************************************
 * Private
 ******************************************************************************/

struct currsmp_shunt_stm32_config {
	ADC_TypeDef *adc;
	struct stm32_pclken pclken;
	uint32_t adc_irq;
	uint8_t adc_resolution;
	uint16_t adc_tsample;
	uint32_t adc_ch_a;
	uint32_t adc_ch_b;
	uint32_t adc_ch_c;
	uint32_t adc_trigger;
	bool has_vbus;
	uint32_t adc_ch_vbus;
	uint16_t vbus_tsample;
	float vbus_scale;
	bool has_aux;
	uint32_t adc_ch_aux;
	uint16_t aux_tsample;
	/* ADC converting the auxiliary input on its own (NULL: injected) */
	ADC_TypeDef *aux_adc;
	struct stm32_pclken aux_pclken;
	/* aux_adc oversampling: log2(ratio), right shift (0: off) */
	uint8_t aux_ovs_log2;
	uint8_t aux_ovs_shift;
	const struct pinctrl_dev_config *pcfg;
};

struct currsmp_shunt_stm32_data {
	currsmp_regulation_cb_t regulation_cb;
	void *regulation_ctx;
	uint16_t i_a_offset;
	uint16_t i_b_offset;
	uint16_t i_c_offset;
	uint8_t sector;
	uint32_t jsqr[3];
};

ISR_DIRECT_DECLARE(adc_irq)
{
	const struct device *dev = DEVICE_DT_INST_GET(0);
	const struct currsmp_shunt_stm32_config *config = dev->config;
	struct currsmp_shunt_stm32_data *data = dev->data;

	if (LL_ADC_IsActiveFlag_JEOS(config->adc)) {
		LL_ADC_ClearFlag_JEOS(config->adc);
		data->regulation_cb(data->regulation_ctx);
	}

	return 0;
}

/** Injected ranks after the two current ranks: bus voltage, auxiliary. */
#define N_EXTRA_MAX 2U

/** Rank (LL_ADC_INJ_RANK_x) of the auxiliary input: after bus voltage. */
#define AUX_RANK(config)                                                       \
	((config)->has_vbus ? LL_ADC_INJ_RANK_4 : LL_ADC_INJ_RANK_3)

static uint32_t adc_jsqr_ch(uint32_t channel)
{
	uint32_t ch = __LL_ADC_CHANNEL_TO_DECIMAL_NB(channel);

#ifdef CONFIG_SOC_SERIES_STM32F3X
	/* F3X ADC uses channels 1..18, indexed from 0..17 */
	ch--;
#endif

	return ch & ADC_INJ_RANK_ID_JSQR_MASK;
}

/**
 * Compute the ADC injected sequence register (JSQR) for the given 2 current
 * channels, plus optional extra channels (bus voltage, auxiliary input).
 *
 * Extra channels go last so they do not delay the current samples.
 *
 * @param[in] trigger ADC trigger.
 * @param[in] rank1_ch Rank 1 channel.
 * @param[in] rank2_ch Rank 2 channel.
 * @param[in] extra Extra channels (ranks 3, 4).
 * @param[in] n_extra Number of extra channels (0..2).
 *
 * @return Computed JSQR register value.
 */
static uint32_t adc_calc_jsqr(uint32_t trigger, uint32_t rank1_ch,
			      uint32_t rank2_ch, const uint32_t *extra,
			      uint8_t n_extra)
{
	static const uint32_t extra_pos[N_EXTRA_MAX] = {
		ADC_INJ_RANK_3_JSQR_BITOFFSET_POS,
		ADC_INJ_RANK_4_JSQR_BITOFFSET_POS,
	};
	uint32_t jsqr;

	jsqr = (adc_jsqr_ch(rank1_ch) << ADC_INJ_RANK_1_JSQR_BITOFFSET_POS) |
	       (adc_jsqr_ch(rank2_ch) << ADC_INJ_RANK_2_JSQR_BITOFFSET_POS) |
	       LL_ADC_INJ_TRIG_EXT_RISING | trigger;

	for (uint8_t i = 0U; i < n_extra; i++) {
		jsqr |= adc_jsqr_ch(extra[i]) << extra_pos[i];
	}

	/* JL: number of conversions - 1 */
	return jsqr | (1U + n_extra);
}

/**
 * @brief Power up, calibrate and enable an ADC.
 *
 * @param[in] adc ADC instance.
 * @param[in] pclken ADC clock.
 *
 * @return 0 on success, negative errno otherwise.
 */
static int adc_power_up(ADC_TypeDef *adc, const struct stm32_pclken *pclken)
{
	uint32_t adc_clk;
	int ret;

	/* enable internal ADC regulator */
#if defined(CONFIG_SOC_SERIES_STM32G4X)
	LL_ADC_DisableDeepPowerDown(adc);
#endif
	LL_ADC_EnableInternalRegulator(adc);
	k_busy_wait(LL_ADC_DELAY_INTERNAL_REGUL_STAB_US);
	if (!LL_ADC_IsInternalRegulatorEnabled(adc)) {
		LOG_ERR("ADC internal regulator not enabled within expected "
			"time");
		return -EIO;
	}

	/* calibrate ADC */
	LL_ADC_StartCalibration(adc, LL_ADC_SINGLE_ENDED);
	while (LL_ADC_IsCalibrationOnGoing(adc))
		;

	/* wait to enable ADC after calibration */
	ret = stm32_adc_clk_get(adc, pclken, &adc_clk);
	if (ret < 0) {
		return ret;
	}

	k_busy_wait(MAX(1U, (uint32_t)((1.0e6f / (float)adc_clk) *
				       LL_ADC_DELAY_CALIB_ENABLE_ADC_CYCLES)));

	/* enable ADC */
	LL_ADC_Enable(adc);
	while (LL_ADC_IsActiveFlag_ADRDY(adc) != 1U)
		;

	return 0;
}

/**
 * @brief Configure the auxiliary ADC: the auxiliary channel alone, converted
 * continuously (free running), so its data register always holds a sample
 * at most one conversion old (~1.5 us). Needs the common ADC instance to be
 * configured already.
 *
 * @param[in] dev Current sampling device.
 *
 * @return 0 on success, negative errno otherwise.
 */
static int aux_adc_configure(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;
	ADC_TypeDef *adc = config->aux_adc;
	const struct device *clk;
	LL_ADC_InitTypeDef adc_init;
	LL_ADC_REG_InitTypeDef adc_rinit;
	uint32_t smp;
	int ret;

	clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
	ret = clock_control_on(clk,
			       (clock_control_subsys_t *)&config->aux_pclken);
	if (ret < 0) {
		LOG_ERR("Could not turn on auxiliary ADC clock (%d)", ret);
		return ret;
	}

	LL_ADC_StructInit(&adc_init);
	ret = stm32_adc_res_get(config->adc_resolution, &adc_init.Resolution);
	if (ret < 0) {
		return ret;
	}

	if (LL_ADC_Init(adc, &adc_init) != SUCCESS) {
		LOG_ERR("Could not initialize auxiliary ADC");
		return -EIO;
	}

	LL_ADC_REG_StructInit(&adc_rinit);
	adc_rinit.TriggerSource = LL_ADC_REG_TRIG_SOFTWARE;
	adc_rinit.SequencerLength = LL_ADC_REG_SEQ_SCAN_DISABLE;
	adc_rinit.ContinuousMode = LL_ADC_REG_CONV_CONTINUOUS;
	adc_rinit.Overrun = LL_ADC_REG_OVR_DATA_OVERWRITTEN;
	if (LL_ADC_REG_Init(adc, &adc_rinit) != SUCCESS) {
		LOG_ERR("Could not initialize auxiliary ADC regular group");
		return -EIO;
	}

	LL_ADC_REG_SetSequencerRanks(adc, LL_ADC_REG_RANK_1,
				     config->adc_ch_aux);

	ret = stm32_adc_smp_get(config->aux_tsample, &smp);
	if (ret < 0) {
		LOG_ERR("Unsupported ADC auxiliary sampling time");
		return ret;
	}

	LL_ADC_SetChannelSamplingTime(adc, config->adc_ch_aux, smp);

	if (config->aux_ovs_log2 > 0U) {
#if defined(ADC_CFGR2_ROVSE)
		/* CFGR2 OVSR = log2(ratio) - 1, OVSS = right shift */
		LL_ADC_SetOverSamplingScope(adc,
					    LL_ADC_OVS_GRP_REGULAR_CONTINUED);
		LL_ADC_ConfigOverSamplingRatioShift(
			adc,
			(uint32_t)(config->aux_ovs_log2 - 1U)
				<< ADC_CFGR2_OVSR_Pos,
			(uint32_t)config->aux_ovs_shift << ADC_CFGR2_OVSS_Pos);
#else
		LOG_ERR("aux-oversampling: no ADC oversampler on this series");
		return -ENOTSUP;
#endif
	}

	ret = adc_power_up(adc, &config->aux_pclken);
	if (ret < 0) {
		return ret;
	}

	LL_ADC_REG_StartConversion(adc);

	return 0;
}

/**
 * @brief Configure ADC.
 *
 * @param[in] dev Current sampling device.
 *
 * @return 0 on success, negative errno otherwise.
 */
static int adc_configure(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	int ret;
	const struct device *clk;
	uint32_t smp;
	LL_ADC_CommonInitTypeDef adc_cinit;
	LL_ADC_InitTypeDef adc_init;
	LL_ADC_REG_InitTypeDef adc_rinit;
	LL_ADC_INJ_InitTypeDef adc_jinit;

	/* enable ADC clock */
	clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
	ret = clock_control_on(clk, (clock_control_subsys_t *)&config->pclken);
	if (ret < 0) {
		LOG_ERR("Could not turn on ADC clock (%d)", ret);
		return ret;
	}

	/* configure common ADC instance */
	LL_ADC_CommonStructInit(&adc_cinit);
	if (config->adc_resolution == 6U) {
		adc_cinit.CommonClock = LL_ADC_CLOCK_SYNC_PCLK_DIV2;
	} else {
		adc_cinit.CommonClock = LL_ADC_CLOCK_SYNC_PCLK_DIV4;
	}
	if (LL_ADC_CommonInit(__LL_ADC_COMMON_INSTANCE(config->adc),
			      &adc_cinit) != SUCCESS) {
		LOG_ERR("Could not initialize common ADC");
		return -EIO;
	}

	/* configure ADC */
	LL_ADC_StructInit(&adc_init);

	ret = stm32_adc_res_get(config->adc_resolution, &adc_init.Resolution);
	if (ret < 0) {
		LOG_ERR("Unsupported ADC resolution");
		return ret;
	}

	if (LL_ADC_Init(config->adc, &adc_init) != SUCCESS) {
		LOG_ERR("Could not initialize ADC");
		return -EIO;
	}

	/* configure ADC (regular) */
	LL_ADC_REG_StructInit(&adc_rinit);
	adc_rinit.Overrun = LL_ADC_REG_OVR_DATA_PRESERVED;
	if (LL_ADC_REG_Init(config->adc, &adc_rinit) != SUCCESS) {
		LOG_ERR("Could not initialize ADC regular group");
		return -EIO;
	}

	/* configure ADC (injected) */
	LL_ADC_INJ_StructInit(&adc_jinit);
	adc_jinit.TriggerSource =
		config->adc_trigger | LL_ADC_INJ_TRIG_EXT_RISING;
	if (LL_ADC_INJ_Init(config->adc, &adc_jinit) != SUCCESS) {
		LOG_ERR("Could not initialize ADC injected group");
		return -EIO;
	}

	/* configure sampling time */
	ret = stm32_adc_smp_get(config->adc_tsample, &smp);
	if (ret < 0) {
		LOG_ERR("Unsupported ADC sampling time");
		return ret;
	}

	LL_ADC_SetChannelSamplingTime(config->adc, config->adc_ch_a, smp);
	LL_ADC_SetChannelSamplingTime(config->adc, config->adc_ch_b, smp);
	LL_ADC_SetChannelSamplingTime(config->adc, config->adc_ch_c, smp);

	if (config->has_vbus) {
		ret = stm32_adc_smp_get(config->vbus_tsample, &smp);
		if (ret < 0) {
			LOG_ERR("Unsupported ADC bus voltage sampling time");
			return ret;
		}

		LL_ADC_SetChannelSamplingTime(config->adc, config->adc_ch_vbus,
					      smp);
	}

	if (config->has_aux && (config->aux_adc == NULL)) {
		ret = stm32_adc_smp_get(config->aux_tsample, &smp);
		if (ret < 0) {
			LOG_ERR("Unsupported ADC auxiliary sampling time");
			return ret;
		}

		LL_ADC_SetChannelSamplingTime(config->adc, config->adc_ch_aux,
					      smp);
	}

	ret = adc_power_up(config->adc, &config->pclken);
	if (ret < 0) {
		return ret;
	}

	if (config->has_aux && (config->aux_adc != NULL)) {
		ret = aux_adc_configure(dev);
		if (ret < 0) {
			return ret;
		}
	}

	/*
	 * configure ADC IRQ: lowest zero latency level, so that a more
	 * urgent zero latency IRQ (turn pulse edge timer) can preempt the
	 * regulation (with one level, all zero latency IRQs share it)
	 */
	LL_ADC_EnableIT_JEOS(config->adc);

	IRQ_DIRECT_CONNECT(DT_IRQ_BY_IDX(DT_INST_PARENT(0), 0, irq),
			   ZERO_LATENCY_LEVELS - 1, adc_irq, IRQ_ZERO_LATENCY);
	irq_enable(config->adc_irq);

	return 0;
}

/**
 * @brief Perform regular ADC read.
 *
 * @param dev Current sampling device
 * @param channel ADC channel
 *
 * @return Sample value.
 */
static uint16_t adc_read(const struct device *dev, uint32_t channel)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	/* configure sequencer: only one channel */
	LL_ADC_REG_SetSequencerLength(config->adc, LL_ADC_REG_SEQ_SCAN_DISABLE);
	LL_ADC_REG_SetSequencerRanks(config->adc, LL_ADC_REG_RANK_1, channel);

	/* perform regular conversion */
	LL_ADC_REG_StartConversion(config->adc);
	while (LL_ADC_IsActiveFlag_EOS(config->adc) != 1U)
		;

	LL_ADC_ClearFlag_EOS(config->adc);

	return (uint16_t)LL_ADC_REG_ReadConversionData32(config->adc);
}

/*******************************************************************************
 * API
 ******************************************************************************/

static void currsmp_shunt_stm32_configure(const struct device *dev,
					  currsmp_regulation_cb_t regulation_cb,
					  void *ctx)
{
	struct currsmp_shunt_stm32_data *data = dev->data;

	data->regulation_cb = regulation_cb;
	data->regulation_ctx = ctx;
}

static void currsmp_shunt_stm32_get_currents(const struct device *dev,
					     struct currsmp_curr *curr)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;
	struct currsmp_shunt_stm32_data *data = dev->data;

	uint16_t val_ch1;
	uint16_t val_ch2;
	int16_t i_a = 0, i_b = 0, i_c = 0;

	val_ch1 = (uint16_t)LL_ADC_INJ_ReadConversionData32(config->adc,
							    LL_ADC_INJ_RANK_1);
	val_ch2 = (uint16_t)LL_ADC_INJ_ReadConversionData32(config->adc,
							    LL_ADC_INJ_RANK_2);

	switch (data->sector) {
	case 1U:
		i_b = data->i_b_offset - val_ch1;
		i_c = data->i_c_offset - val_ch2;
		i_a = -(i_b + i_c);
		break;
	case 2U:
		i_a = data->i_a_offset - val_ch1;
		i_c = data->i_c_offset - val_ch2;
		i_b = -(i_a + i_c);
		break;
	case 3U:
		i_a = data->i_a_offset - val_ch1;
		i_c = data->i_c_offset - val_ch2;
		i_b = -(i_a + i_c);
		break;
	case 4U:
		i_a = data->i_a_offset - val_ch2;
		i_b = data->i_b_offset - val_ch1;
		i_c = -(i_a + i_b);
		break;
	case 5U:
		i_a = data->i_a_offset - val_ch2;
		i_b = data->i_b_offset - val_ch1;
		i_c = -(i_a + i_b);
		break;
	case 6U:
		i_b = data->i_b_offset - val_ch1;
		i_c = data->i_c_offset - val_ch2;
		i_a = -(i_b + i_c);
		break;
	default:
		__ASSERT(NULL, "Unexpected sector");
		break;
	}

	curr->i_a = (float)i_a / (2U << (config->adc_resolution - 1U));
	curr->i_b = (float)i_b / (2U << (config->adc_resolution - 1U));
	curr->i_c = (float)i_c / (2U << (config->adc_resolution - 1U));
}

static float currsmp_shunt_stm32_get_vbus(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	if (!config->has_vbus) {
		return 0.0f;
	}

	return (float)LL_ADC_INJ_ReadConversionData32(config->adc,
						      LL_ADC_INJ_RANK_3) *
	       config->vbus_scale;
}

static float currsmp_shunt_stm32_get_aux(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	if (!config->has_aux) {
		return -1.0f;
	}

	if (config->aux_adc != NULL) {
		/* oversampling keeps log2(ratio) - shift extra bits */
		return (float)LL_ADC_REG_ReadConversionData32(config->aux_adc) /
		       (float)(1UL << (config->adc_resolution +
				       config->aux_ovs_log2 -
				       config->aux_ovs_shift));
	}

	return (float)LL_ADC_INJ_ReadConversionData32(config->adc,
						      AUX_RANK(config)) /
	       (float)(1U << config->adc_resolution);
}

static void currsmp_shunt_stm32_set_sector(const struct device *dev,
					   uint8_t sector)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;
	struct currsmp_shunt_stm32_data *data = dev->data;

	data->sector = sector;
	config->adc->JSQR = data->jsqr[sector / 2U % 3U];
}

static uint32_t currsmp_shunt_stm32_get_smp_time(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	int ret;
	uint32_t clk;
	float t_sar;

	ret = stm32_adc_clk_get(config->adc, &config->pclken, &clk);
	if (ret < 0) {
		LOG_ERR("Could not obtain ADC clock rate");
		return 0U;
	}

	ret = stm32_adc_t_sar_get(config->adc_resolution, &t_sar);
	if (ret < 0) {
		LOG_ERR("Could not obtain ADC SAR time");
		return 0U;
	}

	return (uint32_t)((1.0e9f / (float)clk) *
			  (t_sar + 2.0f * (float)config->adc_tsample));
}

static void currsmp_shunt_stm32_start(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;
	struct currsmp_shunt_stm32_data *data = dev->data;

	/* calibrate a, b, c offset */
	LL_ADC_ClearFlag_EOS(config->adc);

	data->i_a_offset = adc_read(dev, config->adc_ch_a);
	data->i_b_offset = adc_read(dev, config->adc_ch_b);
	data->i_c_offset = adc_read(dev, config->adc_ch_c);

	/* start injected conversions (triggered by sv-pwm) */
	LL_ADC_ClearFlag_JEOS(config->adc);
	LL_ADC_INJ_StartConversion(config->adc);
}

static void currsmp_shunt_stm32_stop(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	LL_ADC_INJ_StopConversion(config->adc);
	while (LL_ADC_INJ_IsStopConversionOngoing(config->adc) != 0U)
		;

	while (LL_ADC_INJ_IsConversionOngoing(config->adc) != 0U)
		;
}

static void currsmp_shunt_stm32_pause(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	LL_ADC_DisableIT_JEOS(config->adc);
}

static void currsmp_shunt_stm32_resume(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;

	LL_ADC_EnableIT_JEOS(config->adc);
}

static const struct currsmp_driver_api currsmp_shunt_stm32_driver_api = {
	.configure = currsmp_shunt_stm32_configure,
	.get_currents = currsmp_shunt_stm32_get_currents,
	.get_vbus = currsmp_shunt_stm32_get_vbus,
	.get_aux = currsmp_shunt_stm32_get_aux,
	.set_sector = currsmp_shunt_stm32_set_sector,
	.get_smp_time = currsmp_shunt_stm32_get_smp_time,
	.start = currsmp_shunt_stm32_start,
	.stop = currsmp_shunt_stm32_stop,
	.pause = currsmp_shunt_stm32_pause,
	.resume = currsmp_shunt_stm32_resume,
};

/*******************************************************************************
 * Initialization
 ******************************************************************************/

static int currsmp_shunt_stm32_init(const struct device *dev)
{
	const struct currsmp_shunt_stm32_config *config = dev->config;
	struct currsmp_shunt_stm32_data *data = dev->data;
	uint32_t extra[N_EXTRA_MAX];
	uint8_t n_extra = 0U;

	int ret;

	/* configure pinmux */
	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("pinctrl setup failed (%d)", ret);
		return ret;
	}

	/* configure ADC */
	ret = adc_configure(dev);
	if (ret < 0) {
		return ret;
	}

	/* pre-compute ADC injected sequences */
	if (config->has_vbus) {
		extra[n_extra++] = config->adc_ch_vbus;
	}
	if (config->has_aux && (config->aux_adc == NULL)) {
		extra[n_extra++] = config->adc_ch_aux;
	}

	data->jsqr[0] = adc_calc_jsqr(config->adc_trigger, config->adc_ch_b,
				      config->adc_ch_c, extra, n_extra);
	data->jsqr[1] = adc_calc_jsqr(config->adc_trigger, config->adc_ch_a,
				      config->adc_ch_c, extra, n_extra);
	data->jsqr[2] = adc_calc_jsqr(config->adc_trigger, config->adc_ch_b,
				      config->adc_ch_a, extra, n_extra);

	return 0;
}

PINCTRL_DT_INST_DEFINE(0);

BUILD_ASSERT(!DT_INST_NODE_HAS_PROP(0, aux_adc) ||
		     DT_INST_NODE_HAS_PROP(0, aux_channel),
	     "aux-adc needs aux-channel");
BUILD_ASSERT((DT_INST_PROP(0, aux_oversampling) == 1) ||
		     DT_INST_NODE_HAS_PROP(0, aux_adc),
	     "aux-oversampling needs aux-adc");

/*
 * aux-adc oversampling: keep as many extra bits as fit in the 16-bit data
 * register, shift the rest out.
 */
#define AUX_OVS_LOG2 LOG2CEIL(DT_INST_PROP(0, aux_oversampling))
#define AUX_OVS_EXTRA MIN(AUX_OVS_LOG2, 16 - DT_INST_PROP(0, adc_resolution))
#define AUX_OVS_SHIFT (AUX_OVS_LOG2 - AUX_OVS_EXTRA)
BUILD_ASSERT(!DT_INST_NODE_HAS_PROP(0, aux_adc) ||
		     !DT_NODE_HAS_STATUS_OKAY(DT_INST_PHANDLE(0, aux_adc)),
	     "aux-adc must stay disabled (not used by the Zephyr ADC driver)");

BUILD_ASSERT(!DT_INST_NODE_HAS_PROP(0, vbus_channel) ||
		     DT_INST_NODE_HAS_PROP(0, vbus_scale_mv),
	     "vbus-scale-mv is required when vbus-channel is set");

static const struct currsmp_shunt_stm32_config currsmp_shunt_stm32_config = {
	.adc = (ADC_TypeDef *)DT_REG_ADDR(DT_INST_PARENT(0)),
	.pclken = STM32_CLOCK_INFO(0, DT_INST_PARENT(0)),
	.adc_irq = DT_IRQ_BY_IDX(DT_INST_PARENT(0), 0, irq),
	.adc_resolution = DT_INST_PROP(0, adc_resolution),
	.adc_tsample = DT_INST_PROP(0, adc_tsample),
	.adc_ch_a = __LL_ADC_DECIMAL_NB_TO_CHANNEL(
		DT_INST_PROP_BY_IDX(0, adc_channels, 0)),
	.adc_ch_b = __LL_ADC_DECIMAL_NB_TO_CHANNEL(
		DT_INST_PROP_BY_IDX(0, adc_channels, 1)),
	.adc_ch_c = __LL_ADC_DECIMAL_NB_TO_CHANNEL(
		DT_INST_PROP_BY_IDX(0, adc_channels, 2)),
	.adc_trigger = DT_INST_PROP(0, adc_trigger),
	.has_vbus = DT_INST_NODE_HAS_PROP(0, vbus_channel),
	.adc_ch_vbus = __LL_ADC_DECIMAL_NB_TO_CHANNEL(
		DT_INST_PROP_OR(0, vbus_channel, 0)),
	.vbus_tsample = DT_INST_PROP(0, vbus_tsample),
	/* ADC counts -> volts */
	.vbus_scale = DT_INST_PROP_OR(0, vbus_scale_mv, 0) * 1e-3f /
		      (float)(1U << DT_INST_PROP(0, adc_resolution)),
	.has_aux = DT_INST_NODE_HAS_PROP(0, aux_channel),
	.adc_ch_aux = __LL_ADC_DECIMAL_NB_TO_CHANNEL(
		DT_INST_PROP_OR(0, aux_channel, 0)),
	.aux_tsample = DT_INST_PROP(0, aux_tsample),
#if DT_INST_NODE_HAS_PROP(0, aux_adc)
	.aux_adc = (ADC_TypeDef *)DT_REG_ADDR(DT_INST_PHANDLE(0, aux_adc)),
	.aux_pclken = STM32_CLOCK_INFO(0, DT_INST_PHANDLE(0, aux_adc)),
	.aux_ovs_log2 = AUX_OVS_LOG2,
	.aux_ovs_shift = AUX_OVS_SHIFT,
#endif
	.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(0),
};

static struct currsmp_shunt_stm32_data currsmp_shunt_stm32_data;

DEVICE_DT_INST_DEFINE(0, &currsmp_shunt_stm32_init, NULL,
		      &currsmp_shunt_stm32_data, &currsmp_shunt_stm32_config,
		      POST_KERNEL, CONFIG_SPINNER_CURRSMP_INIT_PRIORITY,
		      &currsmp_shunt_stm32_driver_api);
