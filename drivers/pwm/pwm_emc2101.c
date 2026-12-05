/*
 * Copyright (c) 2026 Peter Vamos
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT microchip_emc2101_pwm

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#define EMC2101_REG_FAN_CONFIG  0x4a
#define EMC2101_REG_FAN_SETTING 0x4c
#define EMC2101_REG_PWM_FREQ    0x4d

#define EMC2101_FAN_MANUAL   BIT(5)
#define EMC2101_FAN_INVERTED BIT(4)

#define EMC2101_PWM_CLOCK      360000U
#define EMC2101_PWM_MAX_PERIOD 62U

struct emc2101_pwm_config {
	struct i2c_dt_spec i2c;
	const struct device *parent;
};

struct emc2101_pwm_data {
	struct k_mutex lock;
};

static int emc2101_set_cycles(const struct device *dev, uint32_t channel, uint32_t period_cycles,
			      uint32_t pulse_cycles, pwm_flags_t flags)
{
	const struct emc2101_pwm_config *config = dev->config;
	struct emc2101_pwm_data *data = dev->data;
	uint8_t fan_config = EMC2101_FAN_MANUAL;
	int ret;

	if (channel != 0 || pulse_cycles > period_cycles) {
		return -EINVAL;
	}

	/* A zero period and pulse request a constant inactive output. */
	if (period_cycles != 0 && (period_cycles < 2 || period_cycles > EMC2101_PWM_MAX_PERIOD ||
				   period_cycles % 2 != 0)) {
		return -ENOTSUP;
	}

	if (flags & ~PWM_POLARITY_INVERTED) {
		return -ENOTSUP;
	}

	if (flags & PWM_POLARITY_INVERTED) {
		fan_config |= EMC2101_FAN_INVERTED;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = i2c_reg_write_byte_dt(&config->i2c, EMC2101_REG_FAN_CONFIG, fan_config);
	if (ret != 0) {
		goto out;
	}

	if (period_cycles != 0) {
		ret = i2c_reg_write_byte_dt(&config->i2c, EMC2101_REG_PWM_FREQ, period_cycles / 2);
		if (ret != 0) {
			goto out;
		}
	}

	ret = i2c_reg_write_byte_dt(&config->i2c, EMC2101_REG_FAN_SETTING, pulse_cycles);

out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int emc2101_get_cycles_per_sec(const struct device *dev, uint32_t channel, uint64_t *cycles)
{
	ARG_UNUSED(dev);

	if (channel != 0) {
		return -EINVAL;
	}

	*cycles = EMC2101_PWM_CLOCK;
	return 0;
}

static int emc2101_pwm_init(const struct device *dev)
{
	const struct emc2101_pwm_config *config = dev->config;
	struct emc2101_pwm_data *data = dev->data;

	if (!device_is_ready(config->parent) || !i2c_is_ready_dt(&config->i2c)) {
		return -ENODEV;
	}

	k_mutex_init(&data->lock);

	return 0;
}

static DEVICE_API(pwm, emc2101_pwm_api) = {
	.set_cycles = emc2101_set_cycles,
	.get_cycles_per_sec = emc2101_get_cycles_per_sec,
};

#define EMC2101_PWM_DEFINE(inst)                                                                   \
	static struct emc2101_pwm_data pwm_data_##inst;                                            \
	static const struct emc2101_pwm_config pwm_config_##inst = {                               \
		.i2c = I2C_DT_SPEC_GET(DT_INST_PARENT(inst)),                                      \
		.parent = DEVICE_DT_GET(DT_INST_PARENT(inst)),                                     \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, emc2101_pwm_init, NULL, &pwm_data_##inst, &pwm_config_##inst,  \
			      POST_KERNEL, CONFIG_PWM_EMC2101_INIT_PRIORITY, &emc2101_pwm_api);

DT_INST_FOREACH_STATUS_OKAY(EMC2101_PWM_DEFINE)
