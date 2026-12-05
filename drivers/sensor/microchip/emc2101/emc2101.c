/*
 * Copyright (c) 2026 Peter Vamos
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT microchip_emc2101_sensor

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>

#define EMC2101_REG_TEMP      0x00
#define EMC2101_REG_TACH_LOW  0x46
#define EMC2101_REG_TACH_HIGH 0x47
#define EMC2101_TACH_FACTOR   5400000U

struct emc2101_sensor_config {
	struct i2c_dt_spec i2c;
	const struct device *parent;
};

struct emc2101_sensor_data {
	int8_t temperature;
	uint16_t tach_count;
	bool temperature_valid;
	bool tach_valid;
};

static int emc2101_read_tach(const struct i2c_dt_spec *i2c, uint16_t *count)
{
	uint8_t high1;
	uint8_t high2;
	uint8_t low;
	int ret;

	for (int i = 0; i < 5; i++) {
		ret = i2c_reg_read_byte_dt(i2c, EMC2101_REG_TACH_HIGH, &high1);
		if (ret != 0) {
			return ret;
		}

		ret = i2c_reg_read_byte_dt(i2c, EMC2101_REG_TACH_LOW, &low);
		if (ret != 0) {
			return ret;
		}

		ret = i2c_reg_read_byte_dt(i2c, EMC2101_REG_TACH_HIGH, &high2);
		if (ret != 0) {
			return ret;
		}

		if (high1 == high2) {
			*count = ((uint16_t)high2 << 8) | low;
			return 0;
		}
	}

	return -EAGAIN;
}

static int emc2101_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	const struct emc2101_sensor_config *config = dev->config;
	struct emc2101_sensor_data *data = dev->data;
	bool fetch_temp = chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_DIE_TEMP;
	bool fetch_tach = chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_RPM;
	uint8_t temperature = 0;
	uint16_t tach_count = 0;
	int ret;

	if (!fetch_temp && !fetch_tach) {
		return -ENOTSUP;
	}

	/* Invalidate all requested channels before starting I2C operations. */
	if (fetch_temp) {
		data->temperature_valid = false;
	}

	if (fetch_tach) {
		data->tach_valid = false;
	}

	if (fetch_temp) {
		ret = i2c_reg_read_byte_dt(&config->i2c, EMC2101_REG_TEMP, &temperature);
		if (ret != 0) {
			return ret;
		}
	}

	if (fetch_tach) {
		ret = emc2101_read_tach(&config->i2c, &tach_count);
		if (ret != 0) {
			return ret;
		}
	}

	/* Publish requested measurements only after successful transfers. */
	if (fetch_temp) {
		data->temperature = (int8_t)temperature;
		data->temperature_valid = true;
	}

	if (fetch_tach) {
		data->tach_count = tach_count;
		data->tach_valid = tach_count != 0 && tach_count != UINT16_MAX;
	}

	return 0;
}

static int emc2101_channel_get(const struct device *dev, enum sensor_channel chan,
			       struct sensor_value *val)
{
	const struct emc2101_sensor_data *data = dev->data;

	switch (chan) {
	case SENSOR_CHAN_DIE_TEMP:
		if (!data->temperature_valid) {
			return -ENODATA;
		}

		val->val1 = data->temperature;
		val->val2 = 0;
		return 0;

	case SENSOR_CHAN_RPM:
		if (!data->tach_valid) {
			return -ENODATA;
		}

		val->val1 = EMC2101_TACH_FACTOR / data->tach_count;
		val->val2 = 0;
		return 0;

	default:
		return -ENOTSUP;
	}
}

static int emc2101_sensor_init(const struct device *dev)
{
	const struct emc2101_sensor_config *config = dev->config;

	if (!device_is_ready(config->parent) || !i2c_is_ready_dt(&config->i2c)) {
		return -ENODEV;
	}

	return 0;
}

static DEVICE_API(sensor, emc2101_sensor_api) = {
	.sample_fetch = emc2101_sample_fetch,
	.channel_get = emc2101_channel_get,
};

#define EMC2101_SENSOR_DEFINE(inst)                                                                \
	static struct emc2101_sensor_data emc2101_data_##inst;                                     \
	static const struct emc2101_sensor_config config_##inst = {                                \
		.i2c = I2C_DT_SPEC_GET(DT_INST_PARENT(inst)),                                      \
		.parent = DEVICE_DT_GET(DT_INST_PARENT(inst)),                                     \
	};                                                                                         \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, emc2101_sensor_init, NULL, &emc2101_data_##inst,        \
				     &config_##inst, POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY,     \
				     &emc2101_sensor_api);

DT_INST_FOREACH_STATUS_OKAY(EMC2101_SENSOR_DEFINE)
