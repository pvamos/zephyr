/*
 * Copyright (c) 2024 espros photonics Co.
 * Copyright (c) 2024 Espressif Systems (Shanghai) CO LTD.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT espressif_esp32_lcd_cam_dvp

#include <hal/gdma_channel.h>
#include <esp_memory_utils.h>
#if defined(CONFIG_SOC_SERIES_ESP32S3)
#include <soc/gpio_reg.h>
#include <soc/gpio_struct.h>
#include <soc/gpio_sig_map.h>
#endif
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control/esp32_clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_esp32.h>
#include <zephyr/drivers/video.h>
#include <zephyr/drivers/interrupt_controller/intc_esp32.h>
#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>
#include <hal/cam_hal.h>
#include <hal/cam_ll.h>

#include <zephyr/logging/log.h>

#include "video_common.h"

LOG_MODULE_REGISTER(video_esp32_lcd_cam, CONFIG_VIDEO_LOG_LEVEL);

/* Match the GDMA descriptor limit and RX reload alignment. */
#define VIDEO_ESP32_DMA_BUFFER_MAX_SIZE 4092
#define VIDEO_ESP32_PSRAM_ALIGNMENT     64U

#ifdef CONFIG_POLL
#define VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(result)                                               \
	if (data->signal_out) {                                                                    \
		k_poll_signal_raise(data->signal_out, result);                                     \
	}
#else
#define VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(result)
#endif

enum video_esp32_cam_clk_sel_values {
	VIDEO_ESP32_CAM_CLK_SEL_NONE = 0,
	VIDEO_ESP32_CAM_CLK_SEL_XTAL = 1,
	VIDEO_ESP32_CAM_CLK_SEL_PLL_DIV2 = 2,
	VIDEO_ESP32_CAM_CLK_SEL_PLL_F160M = 3,
};

struct video_esp32_config {
	const struct device *dma_dev;
	const struct device *source_dev;
	uint32_t cam_clk;
	uint8_t rx_dma_channel;
	uint8_t data_width;
	uint8_t invert_de;
	uint8_t invert_byte_order;
	uint8_t invert_bit_order;
	uint8_t invert_pclk;
	uint8_t invert_hsync;
	uint8_t invert_vsync;
};

struct video_esp32_data {
	cam_hal_context_t hal;
	const struct video_esp32_config *config;
	struct video_format video_format;
	struct video_buffer *active_vbuf;
	bool is_streaming;
	struct k_spinlock capture_lock;
	bool capture_enabled;
	atomic_t rx_error;
	/* Private FIFO item used to wake a blocked dequeuer on DMA failure. */
	struct video_buffer rx_error_token;
	struct k_fifo fifo_in;
	struct k_fifo fifo_out;
#ifdef CONFIG_POLL
	struct k_poll_signal *signal_out;
#endif
};

static int video_esp32_reload_dma(struct video_esp32_data *data)
{
	const struct video_esp32_config *cfg = data->config;
	int ret = 0;

	if (data->active_vbuf == NULL) {
		LOG_ERR("No video buffer available. Enqueue some buffers first.");
		return -EAGAIN;
	}

	ret = dma_reload(cfg->dma_dev, cfg->rx_dma_channel, 0, (uint32_t)data->active_vbuf->buffer,
			 data->active_vbuf->bytesused);
	if (ret < 0) {
		LOG_ERR("Unable to reload DMA (%d)", ret);
		return ret;
	}

	ret = dma_start(cfg->dma_dev, cfg->rx_dma_channel);
	if (ret < 0) {
		LOG_ERR("Unable to start DMA (%d)", ret);
		return ret;
	}

	return 0;
}

static void video_esp32_rx_fail(struct video_esp32_data *data, int error)
{
	if (atomic_cas(&data->rx_error, 0, error)) {
		cam_hal_stop_streaming(&data->hal);
		/* Do not return the active buffer until DMA has stopped. */
		k_fifo_put(&data->fifo_out, &data->rx_error_token);
	}
}

static void video_esp32_complete_rx(const struct device *dev, struct video_esp32_data *data,
				    uint32_t channel, int status)
{
	const struct video_esp32_config *cfg = data->config;
	struct video_buffer *completed, *next;
	bool jpeg = data->video_format.pixelformat == VIDEO_PIX_FMT_JPEG;
	bool invalid;
	int ret;

	if (!data->active_vbuf || atomic_get(&data->rx_error)) {
		return;
	}

	if (status == DMA_STATUS_BLOCK) {
		LOG_DBG("received block");
		return;
	}

	if (status != DMA_STATUS_COMPLETE) {
		video_esp32_rx_fail(data, status == -ENOSPC ? -ENOSPC : -EIO);
		VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ERROR)
		LOG_ERR("DMA error: %d", status);
		return;
	}

	/*
	 * Stop the receiver before reloading variable-length JPEG frames.
	 * Restart resets the camera FIFO and resynchronizes to VSYNC.
	 */
	if (jpeg) {
		struct dma_status snapshot = {0};
		size_t capacity = data->active_vbuf->bytesused;

		cam_hal_stop_streaming(&data->hal);
		data->active_vbuf->timestamp = k_uptime_get_32();
		ret = dma_get_status(dev, channel, &snapshot);
		/* A full-capacity completion is ambiguous; reject it. */
		data->active_vbuf->bytesused =
			(!ret && snapshot.total_copied > 0 && snapshot.total_copied < capacity)
				? snapshot.total_copied
				: 0;
	} else {
		data->active_vbuf->timestamp = k_uptime_get_32();
		/* A camera EOF is not proof that the complete fixed-size frame arrived. */
		if (IS_ENABLED(CONFIG_SOC_SERIES_ESP32S3)) {
			struct dma_status snapshot = {0};

			ret = dma_get_status(dev, channel, &snapshot);

			if (ret || snapshot.total_copied != data->active_vbuf->bytesused) {
				data->active_vbuf->bytesused = 0;
			}
		}
	}

	completed = data->active_vbuf;
	next = k_fifo_get(&data->fifo_in, K_NO_WAIT);
	if (!next) {
		/* Pause the receiver when there is no buffer for the next frame. */
		cam_hal_stop_streaming(&data->hal);
		ret = dma_stop(cfg->dma_dev, cfg->rx_dma_channel);
		if (ret) {
			video_esp32_rx_fail(data, -EIO);
			VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ERROR)
			return;
		}
	}

	invalid = (jpeg || IS_ENABLED(CONFIG_SOC_SERIES_ESP32S3)) && !completed->bytesused;
	data->active_vbuf = next;
	k_fifo_put(&data->fifo_out, completed);
	if (invalid) {
		VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ERROR)
	} else {
		VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_DONE)
	}
	if (!next) {
		return;
	}

	ret = video_esp32_reload_dma(data);
	if (ret) {
		video_esp32_rx_fail(data, ret == -ENOSPC ? -ENOSPC : -EIO);
		VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ERROR)
	} else if (jpeg) {
		cam_hal_start_streaming(&data->hal);
	}
}

static void video_esp32_dma_rx_done(const struct device *dev, void *user_data, uint32_t channel,
				    int status)
{
	struct video_esp32_data *data = user_data;
	k_spinlock_key_t key = k_spin_lock(&data->capture_lock);

	if (data->capture_enabled) {
		video_esp32_complete_rx(dev, data, channel, status);
	}

	k_spin_unlock(&data->capture_lock, key);
}

static int video_esp32_stop_dma(struct video_esp32_data *data)
{
	const struct video_esp32_config *cfg = data->config;
	int ret;
	k_spinlock_key_t key = k_spin_lock(&data->capture_lock);

	/* Wait for an in-progress completion and prevent subsequent DMA reloads. */
	data->capture_enabled = false;
	k_spin_unlock(&data->capture_lock, key);

	ret = dma_stop(cfg->dma_dev, cfg->rx_dma_channel);
	cam_hal_stop_streaming(&data->hal);
	if (ret) {
		LOG_ERR("Unable to stop DMA (%d)", ret);
		return ret;
	}

	data->is_streaming = false;
	return 0;
}

static int video_esp32_set_stream(const struct device *dev, bool enable, enum video_buf_type type)
{
	const struct video_esp32_config *cfg = dev->config;
	struct video_esp32_data *data = dev->data;
	struct dma_status dma_status = {0};
	struct dma_config dma_cfg = {0};
	struct dma_block_config block = {0};
	struct video_buffer *vbuf;
	int error = 0;
	int ret;

	if (!enable) {
		LOG_DBG("Stop streaming");

		error = video_stream_stop(cfg->source_dev, type);
		if (error) {
			LOG_ERR("Failed to stop source device %s", cfg->source_dev->name);
		}

		/* Stop local acquisition even if the source cannot be stopped. */
		ret = video_esp32_stop_dma(data);
		return ret ? ret : error;
	}

	if (data->is_streaming || data->active_vbuf) {
		LOG_ERR("Cannot start %s, busy", dev->name);
		return -EBUSY;
	}

	LOG_DBG("Start streaming");

	if ((data->video_format.pixelformat == VIDEO_PIX_FMT_JPEG || atomic_get(&data->rx_error)) &&
	    !k_fifo_is_empty(&data->fifo_out)) {
		return -EBUSY;
	}
	atomic_set(&data->rx_error, 0);
#if defined(CONFIG_SOC_SERIES_ESP32S3)
	/*
	 * Apply the requested VSYNC inversion in the GPIO matrix instead
	 * of LCD_CAM to preserve frame-boundary detection. Keep the
	 * input routing selected by pinctrl.
	 */
	if (cfg->invert_vsync) {
		GPIO.func_in_sel_cfg[CAM_V_SYNC_IDX].val |= GPIO_FUNC0_IN_INV_SEL_M;
		cam_ll_enable_invert_vsync(data->hal.hw, false);
	}
#endif

	error = dma_get_status(cfg->dma_dev, cfg->rx_dma_channel, &dma_status);
	if (error) {
		LOG_ERR("Unable to get Rx status (%d)", error);
		return error;
	}

	if (dma_status.busy) {
		LOG_ERR("Rx DMA Channel %d is busy", cfg->rx_dma_channel);
		return -EBUSY;
	}

	data->active_vbuf = k_fifo_get(&data->fifo_in, K_NO_WAIT);
	if (!data->active_vbuf) {
		LOG_ERR("No enqueued video buffers available.");
		return -EAGAIN;
	}

	/* GDMA splits a contiguous buffer into hardware descriptors. */
	block.dest_address = (uintptr_t)data->active_vbuf->buffer;
	block.block_size = data->active_vbuf->bytesused;
	dma_cfg.block_count = 1U;
	dma_cfg.head_block = &block;
	if (IS_ENABLED(CONFIG_SOC_SERIES_ESP32S3) &&
	    IS_ENABLED(CONFIG_SOC_FAMILY_ESPRESSIF_SPIRAM)) {
		dma_cfg.source_burst_length = VIDEO_ESP32_PSRAM_ALIGNMENT;
		dma_cfg.dest_burst_length = VIDEO_ESP32_PSRAM_ALIGNMENT;
	}

	dma_cfg.channel_direction = PERIPHERAL_TO_MEMORY;
	dma_cfg.dma_callback = video_esp32_dma_rx_done;
	dma_cfg.user_data = data;
	dma_cfg.dma_slot = SOC_GDMA_TRIG_PERIPH_CAM0;
	dma_cfg.complete_callback_en = 1;

	error = dma_config(cfg->dma_dev, cfg->rx_dma_channel, &dma_cfg);
	if (error) {
		LOG_ERR("Unable to configure DMA (%d)", error);
		goto abort_buffer;
	}

	/* Retain ownership until DMA is known to have stopped. */
	data->is_streaming = true;
	k_spinlock_key_t key = k_spin_lock(&data->capture_lock);

	data->capture_enabled = true;
	k_spin_unlock(&data->capture_lock, key);

	error = dma_start(cfg->dma_dev, cfg->rx_dma_channel);
	if (error) {
		LOG_ERR("Unable to start DMA (%d)", error);
		goto stop_dma;
	}

	cam_hal_start_streaming(&data->hal);

	error = video_stream_start(cfg->source_dev, type);
	if (error) {
		LOG_ERR("Failed to start source device %s", cfg->source_dev->name);
		ret = video_stream_stop(cfg->source_dev, type);
		if (ret) {
			LOG_ERR("Failed to stop source device %s (%d)", cfg->source_dev->name, ret);
		}
		goto stop_dma;
	}

	return 0;

stop_dma:
	ret = video_esp32_stop_dma(data);
	if (ret) {
		return ret;
	}

abort_buffer:
	/* No DMA transfer is active: return the reserved buffer without a valid frame. */
	vbuf = data->active_vbuf;
	if (vbuf) {
		data->active_vbuf = NULL;
		vbuf->bytesused = 0;
		k_fifo_put(&data->fifo_out, vbuf);
		VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ABORTED)
	}

	return error;
}

static int video_esp32_get_caps(const struct device *dev, struct video_caps *caps)
{
	const struct video_esp32_config *config = dev->config;
	/* JPEG buffers and camera RX into PSRAM require 64-byte alignment on S3. */
	const size_t buf_align =
		IS_ENABLED(CONFIG_SOC_SERIES_ESP32S3) ? VIDEO_ESP32_PSRAM_ALIGNMENT : 1U;
	int ret;

	/* The source may leave the buffer requirements unchanged. */
	caps->min_vbuf_count = 2;
	caps->buf_align = buf_align;
	ret = video_get_caps(config->source_dev, caps);
	if (ret < 0) {
		return ret;
	}

	/* Keep the receiver's minimum and any larger source requirement. */
	caps->min_vbuf_count = MAX(caps->min_vbuf_count, 2);
	caps->buf_align = MAX(caps->buf_align, buf_align);

	return 0;
}

static int video_esp32_get_fmt(const struct device *dev, struct video_format *fmt)
{
	const struct video_esp32_config *cfg = dev->config;
	int ret = 0;

	LOG_DBG("Get format");

	ret = video_get_format(cfg->source_dev, fmt);
	if (ret < 0) {
		LOG_ERR("Failed to get format from source");
		return ret;
	}

	ret = video_estimate_fmt_size(fmt);
	if (ret < 0) {
		return ret;
	}

	return 0;
}

static bool video_esp32_format_busy(struct video_esp32_data *data)
{
	return data->is_streaming || data->active_vbuf || !k_fifo_is_empty(&data->fifo_in) ||
	       !k_fifo_is_empty(&data->fifo_out);
}

static int video_esp32_set_fmt(const struct device *dev, struct video_format *fmt)
{
	const struct video_esp32_config *cfg = dev->config;
	struct video_esp32_data *data = dev->data;
	int ret;

	if (fmt->pixelformat == VIDEO_PIX_FMT_JPEG && !IS_ENABLED(CONFIG_SOC_SERIES_ESP32S3)) {
		return -ENOTSUP;
	}
	if (video_esp32_format_busy(data)) {
		return -EBUSY;
	}

	ret = video_set_format(cfg->source_dev, fmt);
	if (ret < 0) {
		LOG_ERR("Failed to apply format to the source %s", cfg->source_dev->name);
		return ret;
	}

	ret = video_estimate_fmt_size(fmt);
	if (ret < 0) {
		LOG_ERR("Failed to estimate the format size");
		return ret;
	}

	data->video_format = *fmt;

	return 0;
}

static int video_esp32_check_dma_buffer(uint8_t *buffer, uint32_t length)
{
	uintptr_t start = (uintptr_t)buffer;
	uint32_t block_size = VIDEO_ESP32_DMA_BUFFER_MAX_SIZE;
	void *last;
	bool capable;

	if (buffer == NULL || length == 0U || length - 1U > UINTPTR_MAX - start) {
		return -EINVAL;
	}
	last = (void *)(start + length - 1U);
	capable = esp_ptr_dma_capable(buffer) && esp_ptr_dma_capable(last);
#if defined(CONFIG_SOC_FAMILY_ESPRESSIF_SPIRAM)
	if (esp_ptr_dma_ext_capable(buffer)) {
		capable = esp_ptr_dma_ext_capable(last);
		if (IS_ENABLED(CONFIG_SOC_SERIES_ESP32S3)) {
			if (!IS_ALIGNED(start | length, VIDEO_ESP32_PSRAM_ALIGNMENT)) {
				return -EINVAL;
			}
			block_size = ROUND_DOWN(block_size, VIDEO_ESP32_PSRAM_ALIGNMENT);
		}
	}
#endif
	if (!capable) {
		return -EINVAL;
	}

	if (DIV_ROUND_UP(length, block_size) > CONFIG_DMA_ESP32_MAX_DESCRIPTOR_NUM) {
		return -ENOBUFS;
	}
	return 0;
}

static int video_esp32_enqueue(const struct device *dev, struct video_buffer *vbuf)
{
	struct video_esp32_data *data = dev->data;
	uint32_t length;
	int ret;

	if (data->video_format.pixelformat == VIDEO_PIX_FMT_JPEG) {
		/* Compressed data has no fixed line stride. */
		length = vbuf->size;
		if (!IS_ALIGNED((uintptr_t)vbuf->buffer | length, VIDEO_ESP32_PSRAM_ALIGNMENT)) {
			return -EINVAL;
		}
	} else {
		uint64_t frame_size =
			(uint64_t)data->video_format.pitch * data->video_format.height;

		if (frame_size > vbuf->size) {
			return -EINVAL;
		}
		length = frame_size;
	}

	ret = video_esp32_check_dma_buffer(vbuf->buffer, length);
	if (ret != 0) {
		return ret;
	}
	vbuf->bytesused = length;
	vbuf->line_offset = 0;

	k_spinlock_key_t key = k_spin_lock(&data->capture_lock);

	k_fifo_put(&data->fifo_in, vbuf);
	if (data->capture_enabled && !data->active_vbuf && !atomic_get(&data->rx_error)) {
		data->active_vbuf = k_fifo_get(&data->fifo_in, K_NO_WAIT);
		ret = video_esp32_reload_dma(data);
		if (ret) {
			/* The buffer is owned by the driver until stop and dequeue. */
			video_esp32_rx_fail(data, ret == -ENOSPC ? -ENOSPC : -EIO);
			VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ERROR)
		} else {
			cam_hal_start_streaming(&data->hal);
		}
	}
	k_spin_unlock(&data->capture_lock, key);

	return 0;
}

/*
 * OV5640 DVP JPEG has zero padding after EOI within the DMA receive
 * length. Do not scan the unreceived part of the allocation, or depend
 * on the application's sentinel initialization. This checks framing,
 * not complete JPEG syntax or entropy data.
 */
static size_t video_esp32_jpeg_payload(const struct video_buffer *vbuf)
{
	const uint8_t *buf = vbuf->buffer;
	size_t end = vbuf->bytesused;

	if (end < 4 || end >= vbuf->size || buf[0] != 0xff || buf[1] != 0xd8) {
		return 0;
	}
	while (end > 2 && buf[end - 1] == 0) {
		--end;
	}
	if (end < 4 || buf[end - 2] != 0xff || buf[end - 1] != 0xd9) {
		return 0;
	}
	return end;
}

static int video_esp32_dequeue(const struct device *dev, struct video_buffer **vbuf,
			       k_timeout_t timeout)
{
	struct video_esp32_data *data = dev->data;

	*vbuf = k_fifo_get(&data->fifo_out, timeout);
	if (*vbuf == &data->rx_error_token) {
		*vbuf = NULL;
		return atomic_get(&data->rx_error);
	}
	LOG_DBG("Dequeue done, vbuf = %p", *vbuf);
	if (*vbuf == NULL) {
		return -EAGAIN;
	}

	if (data->video_format.pixelformat == VIDEO_PIX_FMT_JPEG) {
		/* Incomplete frames are returned with no valid payload. */
		(*vbuf)->bytesused = video_esp32_jpeg_payload(*vbuf);
	}

	return 0;
}

static int video_esp32_flush(const struct device *dev, bool cancel)
{
	struct video_esp32_data *data = dev->data;
	struct video_buffer *vbuf = NULL;

	if (cancel) {
		if (data->is_streaming) {
			return -EBUSY;
		}
		if (data->active_vbuf) {
			vbuf = data->active_vbuf;
			data->active_vbuf = NULL;
			vbuf->bytesused = 0;
			k_fifo_put(&data->fifo_out, vbuf);
			VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ABORTED)
		}
		while ((vbuf = k_fifo_get(&data->fifo_in, K_NO_WAIT)) != NULL) {
			vbuf->bytesused = 0;
			k_fifo_put(&data->fifo_out, vbuf);
			VIDEO_ESP32_RAISE_OUT_SIG_IF_ENABLED(VIDEO_BUF_ABORTED)
		}
	} else {
		for (;;) {
			k_spinlock_key_t key = k_spin_lock(&data->capture_lock);
			int error = atomic_get(&data->rx_error);
			bool pending = data->active_vbuf || !k_fifo_is_empty(&data->fifo_in);
			bool enabled = data->capture_enabled;

			k_spin_unlock(&data->capture_lock, key);

			/*
			 * A stopped stream may retain an error for its queued
			 * error token. Do not apply it to a new idle queue.
			 */
			if (!enabled) {
				return pending ? -EBUSY : 0;
			}
			if (error) {
				return error;
			}
			if (!pending) {
				break;
			}

			k_sleep(K_MSEC(1));
		}
	}

	return 0;
}

#ifdef CONFIG_POLL
int video_esp32_set_signal(const struct device *dev, struct k_poll_signal *sig)
{
	struct video_esp32_data *data = dev->data;

	data->signal_out = sig;
	return 0;
}
#endif

static void video_esp32_cam_ctrl_init(const struct device *dev)
{
	const struct video_esp32_config *cfg = dev->config;
	struct video_esp32_data *data = dev->data;

	const cam_hal_config_t hal_cfg = {
		.port = 0,
		.bit_swap_en = cfg->invert_bit_order,
		.byte_swap_en = cfg->invert_byte_order,
	};

	cam_hal_init(&data->hal, &hal_cfg);
	cam_ll_enable_invert_pclk(data->hal.hw, cfg->invert_pclk);
	cam_ll_set_input_data_width(data->hal.hw, cfg->data_width);
	cam_ll_enable_invert_de(data->hal.hw, cfg->invert_de);
	cam_ll_enable_invert_vsync(data->hal.hw, cfg->invert_vsync);
	cam_ll_enable_invert_hsync(data->hal.hw, cfg->invert_hsync);
}

static int video_esp32_set_frmival(const struct device *dev, struct video_frmival *frmival)
{
	const struct video_esp32_config *cfg = dev->config;

	return video_set_frmival(cfg->source_dev, frmival);
}

static int video_esp32_get_frmival(const struct device *dev, struct video_frmival *frmival)
{
	const struct video_esp32_config *cfg = dev->config;

	return video_get_frmival(cfg->source_dev, frmival);
}

static int video_esp32_enum_frmival(const struct device *dev, struct video_frmival_enum *fie)
{
	const struct video_esp32_config *cfg = dev->config;

	return video_enum_frmival(cfg->source_dev, fie);
}

static int video_esp32_init(const struct device *dev)
{
	const struct video_esp32_config *cfg = dev->config;
	struct video_esp32_data *data = dev->data;

	/*
	 * Camera clock (XCLK) is configured in esp_lcd_cam.c at PRE_KERNEL_2
	 * to ensure the image sensor receives clock before its I2C init.
	 */

	k_fifo_init(&data->fifo_in);
	k_fifo_init(&data->fifo_out);
	data->config = cfg;
	video_esp32_cam_ctrl_init(dev);

	if (!device_is_ready(cfg->dma_dev)) {
		LOG_ERR("DMA device not ready");
		return -ENODEV;
	}

	return 0;
}

int video_esp32_set_selection(const struct device *dev, struct video_selection *sel)
{
	struct video_esp32_data *data = dev->data;
	const struct video_esp32_config *cfg = dev->config;
	int ret;

	if (video_esp32_format_busy(data)) {
		return -EBUSY;
	}

	ret = video_set_selection(cfg->source_dev, sel);
	if (ret < 0) {
		return ret;
	}

	ret = video_get_format(cfg->source_dev, &data->video_format);
	if (ret < 0) {
		LOG_ERR("Failed to get format from source device");
		return ret;
	}

	return video_estimate_fmt_size(&data->video_format);
}

int video_esp32_get_selection(const struct device *dev, struct video_selection *sel)
{
	const struct video_esp32_config *cfg = dev->config;

	return video_get_selection(cfg->source_dev, sel);
}

static DEVICE_API(video, esp32_driver_api) = {
	/* mandatory callbacks */
	.set_format = video_esp32_set_fmt,
	.get_format = video_esp32_get_fmt,
	.set_stream = video_esp32_set_stream,
	.get_caps = video_esp32_get_caps,
	/* optional callbacks */
	.enqueue = video_esp32_enqueue,
	.dequeue = video_esp32_dequeue,
	.flush = video_esp32_flush,
	.set_selection = video_esp32_set_selection,
	.get_selection = video_esp32_get_selection,
	.set_frmival = video_esp32_set_frmival,
	.get_frmival = video_esp32_get_frmival,
	.enum_frmival = video_esp32_enum_frmival,
#ifdef CONFIG_POLL
	.set_signal = video_esp32_set_signal,
#endif
};

#define SOURCE_DEV(n) DEVICE_DT_GET(DT_INST_PHANDLE(n, source))

static const struct video_esp32_config esp32_config = {
	.source_dev = SOURCE_DEV(0),
	.dma_dev = DEVICE_DT_GET_OR_NULL(DT_DMAS_CTLR_BY_NAME(DT_INST_PARENT(0), rx)),
	.rx_dma_channel = DT_DMAS_CELL_BY_NAME(DT_INST_PARENT(0), rx, channel),
	.data_width = DT_INST_PROP_OR(0, data_width, 8),
	.invert_bit_order = DT_INST_PROP(0, invert_bit_order),
	.invert_byte_order = DT_INST_PROP(0, invert_byte_order),
	.invert_pclk = DT_INST_PROP(0, invert_pclk),
	.invert_de = DT_INST_PROP(0, invert_de),
	.invert_hsync = DT_INST_PROP(0, invert_hsync),
	.invert_vsync = DT_INST_PROP(0, invert_vsync),
	.cam_clk = DT_INST_PROP_OR(0, cam_clk, 0),
};

static struct video_esp32_data esp32_data = {0};

DEVICE_DT_INST_DEFINE(0, video_esp32_init, NULL, &esp32_data, &esp32_config, POST_KERNEL,
		      CONFIG_VIDEO_INIT_PRIORITY, &esp32_driver_api);

VIDEO_DEVICE_DEFINE(esp32, DEVICE_DT_INST_GET(0), SOURCE_DEV(0));
