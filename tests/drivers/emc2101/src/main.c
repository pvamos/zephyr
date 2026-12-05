/*
 * Copyright (c) 2026 Peter Vamos
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/i2c_emul.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/ztest.h>

#define REG_TEMP         0x00
#define REG_CONFIG       0x03
#define REG_CONFIG_WRITE 0x09
#define REG_TACH_LOW     0x46
#define REG_TACH_HIGH    0x47
#define REG_FAN_CONFIG   0x4a
#define REG_FAN_SETTING  0x4c
#define REG_PWM_FREQ     0x4d
#define REG_PRODUCT      0xfd
#define REG_MANUFACTURER 0xfe

struct emc2101_emul_data {
	uint8_t regs[256];
	int fail_reg;
	bool unstable_tach;
};

static struct emc2101_emul_data good_data;
static struct emc2101_emul_data bad_data;

static const struct device *const parent = DEVICE_DT_GET(DT_NODELABEL(emc2101));

static const struct device *const bad_parent = DEVICE_DT_GET(DT_NODELABEL(emc2101_bad));

static const struct device *const sensor = DEVICE_DT_GET(DT_NODELABEL(emc_sensor));

static const struct device *const pwm = DEVICE_DT_GET(DT_NODELABEL(emc_pwm));

static int emc2101_emul_init(const struct emul *emul, const struct device *bus)
{
	struct emc2101_emul_data *data = emul->data;

	ARG_UNUSED(bus);

	memset(data, 0, sizeof(*data));

	data->fail_reg = -1;
	data->regs[REG_PRODUCT] = (data == &good_data) ? 0x28 : 0x00;
	data->regs[REG_MANUFACTURER] = 0x5d;
	data->regs[REG_CONFIG] = 0x50;

	data->regs[REG_TACH_LOW] = 0xff;
	data->regs[REG_TACH_HIGH] = 0xff;

	return 0;
}

static int emc2101_emul_transfer(const struct emul *emul, struct i2c_msg *msgs, int num_msgs,
				 int addr)
{
	struct emc2101_emul_data *data = emul->data;
	uint8_t reg;

	ARG_UNUSED(addr);

	if (num_msgs == 1 && msgs[0].len == 2 && !(msgs[0].flags & I2C_MSG_READ)) {

		reg = msgs[0].buf[0];

		if (reg == data->fail_reg) {
			return -EIO;
		}

		data->regs[reg] = msgs[0].buf[1];

		if (reg == REG_CONFIG_WRITE) {
			data->regs[REG_CONFIG] = msgs[0].buf[1];
		}

		return 0;
	}

	if (num_msgs == 2 && msgs[0].len == 1 && msgs[1].len == 1 &&
	    !(msgs[0].flags & I2C_MSG_READ) && (msgs[1].flags & I2C_MSG_READ)) {

		reg = msgs[0].buf[0];

		if (reg == data->fail_reg) {
			return -EIO;
		}

		if (reg == REG_TACH_HIGH && data->unstable_tach) {
			data->regs[reg]++;
		}

		msgs[1].buf[0] = data->regs[reg];

		return 0;
	}

	return -EIO;
}

static const struct i2c_emul_api emc2101_emul_api = {
	.transfer = emc2101_emul_transfer,
};

EMUL_DT_DEFINE(DT_NODELABEL(emc2101), emc2101_emul_init, &good_data, NULL, &emc2101_emul_api, NULL);

EMUL_DT_DEFINE(DT_NODELABEL(emc2101_bad), emc2101_emul_init, &bad_data, NULL, &emc2101_emul_api,
	       NULL);

static void set_tach(uint16_t count)
{
	good_data.regs[REG_TACH_LOW] = count & 0xff;
	good_data.regs[REG_TACH_HIGH] = count >> 8;
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	good_data.fail_reg = -1;
	good_data.unstable_tach = false;
	good_data.regs[REG_TEMP] = 22;

	set_tach(1800);
}

ZTEST(emc2101, test_initialization)
{
	zassert_true(device_is_ready(parent));
	zassert_true(device_is_ready(sensor));
	zassert_true(device_is_ready(pwm));

	zassert_false(device_is_ready(bad_parent));

	zassert_equal(good_data.regs[REG_CONFIG], 0x04);
}

ZTEST(emc2101, test_positive_temperature)
{
	struct sensor_value val;

	good_data.regs[REG_TEMP] = 25;

	zassert_ok(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_DIE_TEMP));

	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val));

	zassert_equal(val.val1, 25);
	zassert_equal(val.val2, 0);
}

ZTEST(emc2101, test_negative_temperature)
{
	struct sensor_value val;

	good_data.regs[REG_TEMP] = (uint8_t)-5;

	zassert_ok(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_DIE_TEMP));

	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val));

	zassert_equal(val.val1, -5);
	zassert_equal(val.val2, 0);
}

ZTEST(emc2101, test_rpm)
{
	struct sensor_value val;

	set_tach(1800);

	zassert_ok(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_RPM));

	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val));

	zassert_equal(val.val1, 3000);

	set_tach(18000);

	zassert_ok(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_RPM));

	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val));

	zassert_equal(val.val1, 300);
}

ZTEST(emc2101, test_missing_tach)
{
	struct sensor_value val;

	set_tach(0xffff);

	zassert_ok(sensor_sample_fetch(sensor));

	zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val), -ENODATA);

	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val));

	set_tach(0);

	zassert_ok(sensor_sample_fetch(sensor));

	zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val), -ENODATA);
}

ZTEST(emc2101, test_unstable_tach)
{
	struct sensor_value val;

	good_data.unstable_tach = true;

	zassert_equal(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_RPM), -EAGAIN);

	zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val), -ENODATA);
}

ZTEST(emc2101, test_pwm_clock)
{
	uint64_t cycles;

	zassert_ok(pwm_get_cycles_per_sec(pwm, 0, &cycles));

	zassert_equal(cycles, 360000);
}

ZTEST(emc2101, test_pwm_duty)
{
	for (uint32_t pulse = 0; pulse <= 14; pulse++) {
		zassert_ok(pwm_set_cycles(pwm, 0, 14, pulse, PWM_POLARITY_NORMAL));

		zassert_equal(good_data.regs[REG_FAN_CONFIG], 0x20);
		zassert_equal(good_data.regs[REG_PWM_FREQ], 7);
		zassert_equal(good_data.regs[REG_FAN_SETTING], pulse);
	}
}

ZTEST(emc2101, test_pwm_inverted)
{
	zassert_ok(pwm_set_cycles(pwm, 0, 14, 7, PWM_POLARITY_INVERTED));

	zassert_equal(good_data.regs[REG_FAN_CONFIG], 0x30);
}

ZTEST(emc2101, test_pwm_invalid_parameters)
{
	zassert_equal(pwm_set_cycles(pwm, 1, 14, 7, PWM_POLARITY_NORMAL), -EINVAL);

	zassert_equal(pwm_set_cycles(pwm, 0, 13, 7, PWM_POLARITY_NORMAL), -ENOTSUP);

	zassert_equal(pwm_set_cycles(pwm, 0, 64, 7, PWM_POLARITY_NORMAL), -ENOTSUP);
}

ZTEST(emc2101, test_unsupported_sensor_channel)
{
	zassert_equal(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_HUMIDITY), -ENOTSUP);
}

ZTEST(emc2101, test_sensor_i2c_failure)
{
	struct sensor_value val;

	good_data.fail_reg = REG_TEMP;

	zassert_equal(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_DIE_TEMP), -EIO);

	zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val), -ENODATA);

	good_data.fail_reg = REG_TACH_LOW;

	zassert_equal(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_RPM), -EIO);

	good_data.fail_reg = -1;

	zassert_ok(sensor_sample_fetch(sensor));
}

ZTEST(emc2101, test_pwm_i2c_failure)
{
	const uint8_t regs[] = {
		REG_FAN_CONFIG,
		REG_PWM_FREQ,
		REG_FAN_SETTING,
	};

	for (int i = 0; i < ARRAY_SIZE(regs); i++) {
		good_data.fail_reg = regs[i];

		zassert_equal(pwm_set_cycles(pwm, 0, 14, 7, PWM_POLARITY_NORMAL), -EIO);

		good_data.fail_reg = -1;

		zassert_ok(pwm_set_cycles(pwm, 0, 14, 7, PWM_POLARITY_NORMAL));
	}
}

ZTEST(emc2101, test_combined_fetch_failure)
{
	struct sensor_value val;
	const uint8_t fail_regs[] = {
		REG_TEMP,
		REG_TACH_HIGH,
		REG_TACH_LOW,
	};

	for (int i = 0; i < ARRAY_SIZE(fail_regs); i++) {
		good_data.fail_reg = -1;

		zassert_ok(sensor_sample_fetch(sensor));
		zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val));
		zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val));

		good_data.fail_reg = fail_regs[i];

		zassert_equal(sensor_sample_fetch(sensor), -EIO);
		zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val), -ENODATA);
		zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val), -ENODATA);

		good_data.fail_reg = -1;

		zassert_ok(sensor_sample_fetch(sensor));
		zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val));
		zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val));
	}
}

ZTEST(emc2101, test_independent_channels)
{
	struct sensor_value val;

	zassert_ok(sensor_sample_fetch(sensor));

	good_data.fail_reg = REG_TEMP;

	zassert_equal(sensor_sample_fetch_chan(sensor, SENSOR_CHAN_DIE_TEMP), -EIO);
	zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &val), -ENODATA);

	/* A temperature failure must not invalidate a separate RPM sample. */
	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_RPM, &val));
	zassert_equal(val.val1, 3000);
}

ZTEST(emc2101, test_pwm_boundaries)
{
	const uint32_t periods[] = {2, 62};

	for (int i = 0; i < ARRAY_SIZE(periods); i++) {
		uint32_t period = periods[i];

		zassert_ok(pwm_set_cycles(pwm, 0, period, 0, PWM_POLARITY_NORMAL));
		zassert_equal(good_data.regs[REG_PWM_FREQ], period / 2);
		zassert_equal(good_data.regs[REG_FAN_SETTING], 0);

		zassert_ok(pwm_set_cycles(pwm, 0, period, period, PWM_POLARITY_NORMAL));
		zassert_equal(good_data.regs[REG_FAN_SETTING], period);
	}

	zassert_equal(pwm_set_cycles(pwm, 0, 1, 1, PWM_POLARITY_NORMAL), -ENOTSUP);
	zassert_equal(pwm_set_cycles(pwm, 0, 14, 15, PWM_POLARITY_NORMAL), -EINVAL);
	zassert_equal(pwm_set_cycles(pwm, 0, 14, 7, BIT(1)), -ENOTSUP);
}

ZTEST(emc2101, test_pwm_zero_period)
{
	zassert_ok(pwm_set_cycles(pwm, 0, 14, 7, PWM_POLARITY_NORMAL));

	zassert_ok(pwm_set_cycles(pwm, 0, 0, 0, PWM_POLARITY_NORMAL));

	zassert_equal(good_data.regs[REG_PWM_FREQ], 7);
	zassert_equal(good_data.regs[REG_FAN_SETTING], 0);

	zassert_ok(pwm_set_cycles(pwm, 0, 0, 0, PWM_POLARITY_INVERTED));

	zassert_equal(good_data.regs[REG_FAN_CONFIG], 0x30);
	zassert_equal(good_data.regs[REG_FAN_SETTING], 0);
}

ZTEST_SUITE(emc2101, NULL, NULL, before, NULL, NULL);
