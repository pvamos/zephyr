/*
 * Copyright (c) 2026 Peter Vamos
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT microchip_emc2101

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/util.h>

#define EMC2101_REG_CONFIG_READ  0x03
#define EMC2101_REG_CONFIG_WRITE 0x09
#define EMC2101_REG_PRODUCT_ID   0xfd
#define EMC2101_REG_MANUFACTURER 0xfe

#define EMC2101_MANUFACTURER_ID 0x5d
#define EMC2101_PRODUCT_ID      0x16
#define EMC2101_PRODUCT_ID_R    0x28

#define EMC2101_CONFIG_STANDBY BIT(6)
#define EMC2101_CONFIG_DAC     BIT(4)
#define EMC2101_CONFIG_TACH    BIT(2)

struct emc2101_config {
	struct i2c_dt_spec i2c;
};

static int emc2101_init(const struct device *dev)
{
	const struct emc2101_config *config = dev->config;
	uint8_t product;
	uint8_t manufacturer;
	uint8_t value;
	int ret;

	if (!i2c_is_ready_dt(&config->i2c)) {
		return -ENODEV;
	}

	ret = i2c_reg_read_byte_dt(&config->i2c, EMC2101_REG_PRODUCT_ID, &product);
	if (ret != 0) {
		return ret;
	}

	ret = i2c_reg_read_byte_dt(&config->i2c, EMC2101_REG_MANUFACTURER, &manufacturer);
	if (ret != 0) {
		return ret;
	}

	if (manufacturer != EMC2101_MANUFACTURER_ID ||
	    (product != EMC2101_PRODUCT_ID && product != EMC2101_PRODUCT_ID_R)) {
		return -ENODEV;
	}

	ret = i2c_reg_read_byte_dt(&config->i2c, EMC2101_REG_CONFIG_READ, &value);
	if (ret != 0) {
		return ret;
	}

	value &= ~(EMC2101_CONFIG_STANDBY | EMC2101_CONFIG_DAC);
	value |= EMC2101_CONFIG_TACH;

	return i2c_reg_write_byte_dt(&config->i2c, EMC2101_REG_CONFIG_WRITE, value);
}

#define EMC2101_DEFINE(inst)                                                                       \
	static const struct emc2101_config emc2101_config_##inst = {                               \
		.i2c = I2C_DT_SPEC_INST_GET(inst),                                                 \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, emc2101_init, NULL, NULL, &emc2101_config_##inst, POST_KERNEL, \
			      CONFIG_MFD_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(EMC2101_DEFINE)
