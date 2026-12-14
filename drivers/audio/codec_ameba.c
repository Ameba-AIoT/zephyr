/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Playback path of the Ameba internal audio codec: the SPORT of the i2s phandle feeds the codec DAC
 * through the codec I2S0 port, and the DAC drives the line out or the headphone out. The PCM
 * data is streamed by the application with the I2S API of the SPORT.
 */

#define DT_DRV_COMPAT realtek_ameba_codec_dac

/* Include <soc.h> before <ameba_soc.h> to avoid redefining unlikely() macro */
#include <soc.h>
#include <ameba_soc.h>

#include <zephyr/audio/codec.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(codec_ameba, CONFIG_AUDIO_CODEC_LOG_LEVEL);

/* DAC digital gain: 0x00 is -65.625 dB, 0xaf is 0 dB, in 0.375 dB steps */
#define CODEC_AMEBA_DAC_GAIN_0DB   0xafU
#define CODEC_AMEBA_DAC_VOL_MIN_DB (-65)
#define CODEC_AMEBA_DAC_VOL_MAX_DB 0

struct codec_ameba_config {
	const struct device *i2s_dev;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	struct gpio_dt_spec amp_gpio;
	uint32_t amp_enable_delay_ms;
	uint32_t output;
};

struct codec_ameba_data {
	struct k_mutex lock;
	bool configured;
	bool output_on;
	bool mute;
	uint32_t gain;
	/* Requested by set_property(), written to the DAC by apply_properties() */
	bool pending_mute;
	uint32_t pending_gain;
};

static int codec_ameba_sample_rate(uint32_t rate, uint32_t *sr)
{
	switch (rate) {
	case 8000:
		*sr = SR_8K;
		break;
	case 11025:
		*sr = SR_11P025K;
		break;
	case 12000:
		*sr = SR_12K;
		break;
	case 16000:
		*sr = SR_16K;
		break;
	case 22050:
		*sr = SR_22P05K;
		break;
	case 24000:
		*sr = SR_24K;
		break;
	case 32000:
		*sr = SR_32K;
		break;
	case 44100:
		*sr = SR_44P1K;
		break;
	case 48000:
		*sr = SR_48K;
		break;
	case 88200:
		*sr = SR_88P2K;
		break;
	case 96000:
		*sr = SR_96K;
		break;
	case 176400:
		*sr = SR_176P4K;
		break;
	case 192000:
		*sr = SR_192K;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void codec_ameba_write_volume(const struct device *dev)
{
	struct codec_ameba_data *data = dev->data;

	AUDIO_CODEC_SetDACVolume(DAC_L, data->gain);
	AUDIO_CODEC_SetDACVolume(DAC_R, data->gain);
	AUDIO_CODEC_SetDACMute(DAC_L, data->mute ? MUTE : UNMUTE);
	AUDIO_CODEC_SetDACMute(DAC_R, data->mute ? MUTE : UNMUTE);
}

static void codec_ameba_amp_set(const struct device *dev, bool on)
{
	const struct codec_ameba_config *cfg = dev->config;

	if (cfg->amp_gpio.port == NULL) {
		return;
	}
	(void)gpio_pin_set_dt(&cfg->amp_gpio, on ? 1 : 0);
	if (on) {
		k_msleep(cfg->amp_enable_delay_ms);
	}
}

static int codec_ameba_configure(const struct device *dev, struct audio_codec_cfg *cfg)
{
	const struct codec_ameba_config *config = dev->config;
	struct codec_ameba_data *data = dev->data;
	struct i2s_config *i2s = &cfg->dai_cfg.i2s;
	I2S_InitTypeDef init;
	uint32_t sr;

	if (cfg->dai_type != AUDIO_DAI_TYPE_I2S) {
		LOG_ERR("Only the I2S DAI is supported");
		return -ENOTSUP;
	}
	if ((cfg->dai_route != AUDIO_ROUTE_PLAYBACK) &&
	    (cfg->dai_route != AUDIO_ROUTE_PLAYBACK_CAPTURE)) {
		LOG_ERR("Only the playback route is supported");
		return -ENOTSUP;
	}
	if (codec_ameba_sample_rate(i2s->frame_clk_freq, &sr) != 0) {
		LOG_ERR("Sample rate %u not supported", i2s->frame_clk_freq);
		return -EINVAL;
	}
	if ((i2s->word_size != 16U) && (i2s->word_size != 24U)) {
		LOG_ERR("Word size %u not supported", i2s->word_size);
		return -EINVAL;
	}
	if ((i2s->channels != 1U) && (i2s->channels != 2U)) {
		LOG_ERR("%u channels not supported", i2s->channels);
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	/* The DAC is fed by the codec I2S0 port, from the internal SPORT */
	AUDIO_CODEC_SetAudioIP(ENABLE);
	AUDIO_CODEC_SetLDOMode(POWER_ON);
	AUDIO_CODEC_I2S_StructInit(&init);
	init.CODEC_SelI2STxSR = sr;
	init.CODEC_SelI2STxWordLen = (i2s->word_size == 24U) ? WL_24 : WL_16;
	AUDIO_CODEC_Playback(I2S0, config->output, &init);
	/* The SPORT runs on the I2S PLL: let the DAC ASRC track it */
	AUDIO_CODEC_SetDACASRC(sr, ENABLE);
	/* Playback() unmutes at its own gain: keep the DAC muted until start_output() */
	AUDIO_CODEC_SetDACMute(DAC_L, MUTE);
	AUDIO_CODEC_SetDACMute(DAC_R, MUTE);
	data->configured = true;

	k_mutex_unlock(&data->lock);

	return 0;
}

static void codec_ameba_start_output(const struct device *dev)
{
	struct codec_ameba_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->configured && !data->output_on) {
		/* Amplifier first, unmute once it settled, so no pop reaches the speaker */
		codec_ameba_amp_set(dev, true);
		codec_ameba_write_volume(dev);
		data->output_on = true;
	}
	k_mutex_unlock(&data->lock);
}

static void codec_ameba_stop_output(const struct device *dev)
{
	struct codec_ameba_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->output_on) {
		AUDIO_CODEC_SetDACMute(DAC_L, MUTE);
		AUDIO_CODEC_SetDACMute(DAC_R, MUTE);
		codec_ameba_amp_set(dev, false);
		data->output_on = false;
	}
	k_mutex_unlock(&data->lock);
}

/*
 * AUDIO_PROPERTY_OUTPUT_VOLUME: val.vol is the DAC gain in dB, -65 to 0, of all channels.
 * AUDIO_PROPERTY_OUTPUT_MUTE: val.mute. Both take effect with apply_properties().
 */
static int codec_ameba_set_property(const struct device *dev, audio_property_t property,
				    audio_channel_t channel, audio_property_value_t val)
{
	struct codec_ameba_data *data = dev->data;
	int ret = 0;

	if (channel != AUDIO_CHANNEL_ALL) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	switch (property) {
	case AUDIO_PROPERTY_OUTPUT_VOLUME:
		if ((val.vol < CODEC_AMEBA_DAC_VOL_MIN_DB) ||
		    (val.vol > CODEC_AMEBA_DAC_VOL_MAX_DB)) {
			ret = -EINVAL;
			break;
		}
		/* 0.375 dB steps: dB * 8 / 3 steps below 0 dB */
		data->pending_gain = CODEC_AMEBA_DAC_GAIN_0DB - (uint32_t)((-val.vol * 8) / 3);
		break;
	case AUDIO_PROPERTY_OUTPUT_MUTE:
		data->pending_mute = val.mute;
		break;
	default:
		ret = -ENOTSUP;
		break;
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

static int codec_ameba_apply_properties(const struct device *dev)
{
	struct codec_ameba_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->gain = data->pending_gain;
	data->mute = data->pending_mute;
	if (data->output_on) {
		codec_ameba_write_volume(dev);
	}
	k_mutex_unlock(&data->lock);

	return 0;
}

static const struct audio_codec_api codec_ameba_api = {
	.configure = codec_ameba_configure,
	.start_output = codec_ameba_start_output,
	.stop_output = codec_ameba_stop_output,
	.set_property = codec_ameba_set_property,
	.apply_properties = codec_ameba_apply_properties,
};

static int codec_ameba_init(const struct device *dev)
{
	const struct codec_ameba_config *cfg = dev->config;
	struct codec_ameba_data *data = dev->data;
	int ret;

	k_mutex_init(&data->lock);
	data->gain = CODEC_AMEBA_DAC_GAIN_0DB;
	data->pending_gain = CODEC_AMEBA_DAC_GAIN_0DB;

	if (!device_is_ready(cfg->i2s_dev)) {
		LOG_ERR("I2S device %s not ready", cfg->i2s_dev->name);
		return -ENODEV;
	}

	if (!device_is_ready(cfg->clock_dev)) {
		LOG_ERR("Clock control device not ready");
		return -ENODEV;
	}
	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if ((ret < 0) && (ret != -EALREADY)) {
		LOG_ERR("Could not enable the codec clock: %d", ret);
		return -EIO;
	}

	if (cfg->amp_gpio.port != NULL) {
		if (!gpio_is_ready_dt(&cfg->amp_gpio)) {
			LOG_ERR("Amplifier GPIO not ready");
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&cfg->amp_gpio, GPIO_OUTPUT_INACTIVE);
		if (ret < 0) {
			return ret;
		}
	}

	return 0;
}

#define CODEC_AMEBA_OUTPUT(n) (DT_INST_ENUM_IDX(n, output) == 0 ? APP_LINE_OUT : APP_HPO_OUT)

#define CODEC_AMEBA_INIT(n)                                                                        \
	static const struct codec_ameba_config codec_ameba_config_##n = {                          \
		.i2s_dev = DEVICE_DT_GET(DT_INST_PHANDLE(n, i2s)),                                 \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, idx),               \
		.amp_gpio = GPIO_DT_SPEC_INST_GET_OR(n, amp_gpios, {0}),                           \
		.amp_enable_delay_ms = DT_INST_PROP(n, amp_enable_delay_ms),                       \
		.output = CODEC_AMEBA_OUTPUT(n),                                                   \
	};                                                                                         \
                                                                                                   \
	static struct codec_ameba_data codec_ameba_data_##n;                                       \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, codec_ameba_init, NULL, &codec_ameba_data_##n,                    \
			      &codec_ameba_config_##n, POST_KERNEL,                                \
			      CONFIG_AUDIO_CODEC_INIT_PRIORITY, &codec_ameba_api);

DT_INST_FOREACH_STATUS_OKAY(CODEC_AMEBA_INIT)
