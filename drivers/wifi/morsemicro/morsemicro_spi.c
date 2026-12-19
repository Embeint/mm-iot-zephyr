/*
 * Copyright 2024-2026 Morse Micro
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "morsemicro_log.h"
LOG_MODULE_DECLARE(LOG_MODULE_NAME);

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <errno.h>

#include "mmhal.h"

#include "morsemicro_common.h"

static struct gpio_callback spi_irq_gpio_cb;
static mmhal_irq_handler_t spi_irq_handler = NULL;

static union morsemicro_bus_config bus_config;

static uint8_t training_sequence[] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
				      0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

/**
 * @brief This function handles SPI IRQ interrupts.
 */
static void morsemicro_spi_irq_cb(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	if (spi_irq_handler != NULL) {
		spi_irq_handler();
	}
}

void mmhal_wlan_spi_cs_assert(void)
{
}

void mmhal_wlan_spi_cs_deassert(void)
{
}

uint8_t mmhal_wlan_spi_rw(uint8_t data)
{
	const struct device *spi = bus_config.spi.bus;
	const struct spi_config *spi_cfg = &bus_config.spi.config;
	int ret = 0;
	uint8_t read_val = 0;

	struct spi_buf tx_bufs[] = {{.buf = &data, .len = 1}};

	const struct spi_buf_set tx = {
		.buffers = tx_bufs,
		.count = 1,
	};

	struct spi_buf rx_bufs[] = {{.buf = &read_val, .len = 1}};

	const struct spi_buf_set rx = {
		.buffers = rx_bufs,
		.count = 1,
	};

	if ((ret = spi_transceive(spi, spi_cfg, &tx, &rx)) < 0) {
		LOG_ERR("Unhandled error %d in spi_tranceive\n", ret);
	}

	return read_val;
}

void mmhal_wlan_spi_read_buf(uint8_t *buf, unsigned len)
{
	const struct device *spi = bus_config.spi.bus;
	const struct spi_config *spi_cfg = &bus_config.spi.config;
	int ret = 0;

	struct spi_buf rx_bufs[] = {{.buf = buf, .len = len}};

	const struct spi_buf_set rx = {
		.buffers = rx_bufs,
		.count = 1,
	};

	if ((ret = spi_read(spi, spi_cfg, &rx)) < 0) {
		LOG_ERR("Unhandled error %d in spi_read()\n", ret);
	}
}

void mmhal_wlan_spi_write_buf(const uint8_t *buf, unsigned len)
{
	const struct device *spi = bus_config.spi.bus;
	const struct spi_config *spi_cfg = &bus_config.spi.config;
	int ret = 0;

	struct spi_buf tx_bufs[] = {{.buf = (void *)buf, .len = len}};

	const struct spi_buf_set tx = {
		.buffers = tx_bufs,
		.count = 1,
	};

	if ((ret = spi_write(spi, spi_cfg, &tx)) < 0) {
		LOG_ERR("Unhandled error %d in spi_write()\n", ret);
	}
}

void mmhal_wlan_send_training_seq(void)
{
	const struct device *spi = bus_config.spi.bus;
	struct gpio_dt_spec *cs_gpio = &bus_config.spi.config.cs.gpio;
	struct spi_config spi_cfg = bus_config.spi.config;
	gpio_flags_t flags = GPIO_OUTPUT_INACTIVE;
	int ret = 0;

	struct spi_buf tx_bufs = {.buf = (uint8_t *)training_sequence,
				  .len = sizeof(training_sequence)};

	const struct spi_buf_set tx = {
		.buffers = &tx_bufs,
		.count = 1,
	};

	ret = gpio_pin_get_config_dt(cs_gpio, &flags);
	if (ret == -ENOSYS) {
		LOG_DBG("Platform does not implement gpio_pin_get_config(), using default flags\n");
	} else if (ret < 0) {
		LOG_ERR("Unhandled error %d in gpio_pin_get_config_dt()\n", ret);
		return;
	}

	ret = gpio_pin_configure(cs_gpio->port, cs_gpio->pin, flags & ~(GPIO_ACTIVE_LOW));
	if (ret != 0) {
		LOG_ERR("Unhandled error %d in gpio_pin_configure()\n", ret);
		return;
	}

	ret = spi_transceive(spi, &spi_cfg, &tx, NULL);
	if (ret != 0) {
		LOG_ERR("Unhandled error %d in spi_transceive()\n", ret);
		return;
	}
	/* Release lock on SPI bus */
	ret = spi_release(spi, &spi_cfg);

	ret = gpio_pin_configure(cs_gpio->port, cs_gpio->pin, flags | GPIO_ACTIVE_LOW);
	if (ret != 0) {
		LOG_ERR("Unhandled error %d in gpio_pin_configure()\n", ret);
		return;
	}
}

void mmhal_wlan_register_spi_irq_handler(mmhal_irq_handler_t handler)
{
	spi_irq_handler = handler;
}

bool mmhal_wlan_spi_irq_is_asserted(void)
{
	int ret = 0;
	if ((ret = gpio_pin_get_dt(&bus_config.spi_irq)) < 0) {
		LOG_ERR("Unhandled exception %d in %s\n", ret, __func__);
		return false;
	}
	return !!ret;
}

void mmhal_wlan_set_spi_irq_enabled(bool enabled)
{
	if (enabled) {
		/* The transiver will hold the IRQ line low if there is additional information
		 * to be retrived. Ideally the interrupt pin would be configured as a low level
		 * interrupt.
		 */
		if (mmhal_wlan_spi_irq_is_asserted()) {
			if (spi_irq_handler != NULL) {
				spi_irq_handler();
			}
		}
		gpio_pin_interrupt_configure_dt(&bus_config.spi_irq, GPIO_INT_EDGE_TO_ACTIVE);
	} else {
		gpio_pin_interrupt_configure_dt(&bus_config.spi_irq, GPIO_INT_DISABLE);
	}
}

#ifdef CONFIG_WIFI_MORSEMICRO_SPI_COALESCE

/*
 * SDIO over SPI transport, replacing the weak implementation in the SDK (sdio_spi.c).
 *
 * The SDK implementation performs every control byte (start/stop tokens, CRC bytes,
 * command responses) as a separate SPI transfer. Each transfer has a fixed driver
 * overhead that dominates the bus time of a single byte, limiting throughput.
 *
 * This implementation places the same bytes on the bus, but combines the fixed parts of
 * each protocol phase into single contiguous transfers. Contiguous buffers are used
 * instead of scatter lists as DMA backed SPI drivers perform each buffer segment as an
 * independent DMA transfer.
 *
 * Command and block write transfers clock in one byte more than the typical response
 * latency. Received bytes not consumed by the response are kept and used by subsequent
 * polls before more bytes are clocked from the bus. Only the variable length polling
 * loops remain byte-by-byte.
 */

#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/drivers/crc.h>

#define SDIO_SPI_MAX_BUS_ATTEMPTS 200
#define SDIO_SPI_MAX_RSP_ATTEMPTS 4

#define SDIO_SPI_TKN_MULTI_WRITE        0xFC
#define SDIO_SPI_TKN_READ_SINGLE_WRITE  0xFE
#define SDIO_SPI_TKN_STOP_TRANSACTION   0xFD
#define SDIO_SPI_TKN_DATA_RSP_ACCEPTED  (0xE1 | (0x02 << 1))
#define SDIO_SPI_TKN_DATA_RSP_REJ_CRC   (0xE1 | (0x05 << 1))
#define SDIO_SPI_TKN_DATA_RSP_REJ_WRITE (0xE1 | (0x06 << 1))

#define SDIO_DIR_HOST_TO_CARD BIT(6)
#define SDIO_CMD52            52
#define SDIO_CMD53            53
#define SDIO_CMD63            63

#define SDIO_SPI_CMD_LEN        6
/* Command, followed by the first three response bytes */
#define SDIO_SPI_CMD_RSP_LEN    3
#define SDIO_SPI_CMD_XFER_LEN   (SDIO_SPI_CMD_LEN + SDIO_SPI_CMD_RSP_LEN)
/* Largest SDIO block size */
#define SDIO_SPI_BLOCK_MAX      512
/* Dummy byte, start token, block, CRC16, first two response bytes */
#define SDIO_SPI_WRITE_RSP_LEN  2
#define SDIO_SPI_WRITE_OVERHEAD (4 + SDIO_SPI_WRITE_RSP_LEN)
#define SDIO_SPI_BOUNCE_LEN     (SDIO_SPI_BLOCK_MAX + SDIO_SPI_WRITE_OVERHEAD)

/* Buffers must reside in RAM for DMA, access is serialised by the morselib transport */
static uint8_t sdio_spi_tx[SDIO_SPI_BOUNCE_LEN] __aligned(4);
static uint8_t sdio_spi_rx[SDIO_SPI_BOUNCE_LEN] __aligned(4);
static uint8_t sdio_spi_idle[SDIO_SPI_BOUNCE_LEN] __aligned(4) = {
	[0 ... SDIO_SPI_BOUNCE_LEN - 1] = 0xFF,
};

#if defined(CONFIG_CRC_DRIVER) && DT_HAS_CHOSEN(zephyr_crc) &&                                     \
	DT_NODE_HAS_STATUS_OKAY(DT_CHOSEN(zephyr_crc))
#define SDIO_SPI_CRC_DEV DEVICE_DT_GET(DT_CHOSEN(zephyr_crc))
#endif

/* CRC16-XMODEM of a data block, using the CRC accelerator when available */
static uint16_t sdio_spi_crc16(const uint8_t *data, size_t len)
{
#ifdef SDIO_SPI_CRC_DEV
	struct crc_ctx ctx = {
		.type = CRC16_ITU_T,
		.polynomial = CRC16_CCITT_POLY,
		.seed = 0x0000,
		.reversed = 0,
	};
	int ret;

	if (crc_begin(SDIO_SPI_CRC_DEV, &ctx) == 0) {
		ret = crc_update(SDIO_SPI_CRC_DEV, &ctx, data, len);
		/* Finish releases the accelerator, even after a failed update */
		if ((crc_finish(SDIO_SPI_CRC_DEV, &ctx) == 0) && (ret == 0)) {
			return ctx.result;
		}
	}
#endif /* SDIO_SPI_CRC_DEV */
	return crc16_itu_t(0x0000, data, len);
}

static int sdio_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
	const struct spi_buf tx_buf = {.buf = (void *)tx, .len = len};
	const struct spi_buf rx_buf = {.buf = rx, .len = len};
	const struct spi_buf_set tx_set = {.buffers = &tx_buf, .count = 1};
	const struct spi_buf_set rx_set = {.buffers = &rx_buf, .count = 1};
	int ret;

	ret = spi_transceive(bus_config.spi.bus, &bus_config.spi.config, &tx_set, &rx_set);
	if (ret < 0) {
		LOG_ERR("Unhandled error %d in spi_transceive()", ret);
	}
	return ret;
}

/* Bytes clocked in by a previous transfer, not yet consumed */
static uint8_t sdio_spi_ahead[MAX(SDIO_SPI_CMD_RSP_LEN, SDIO_SPI_WRITE_RSP_LEN)];
static uint8_t sdio_spi_ahead_pos, sdio_spi_ahead_len;

static void sdio_spi_ahead_set(const uint8_t *buf, size_t len)
{
	memcpy(sdio_spi_ahead, buf, len);
	sdio_spi_ahead_pos = 0;
	sdio_spi_ahead_len = len;
}

/* Bytes clocked in before a host transmission no longer describe the bus state */
static void sdio_spi_ahead_clear(void)
{
	sdio_spi_ahead_pos = 0;
	sdio_spi_ahead_len = 0;
}

static uint8_t sdio_spi_receive(void)
{
	if (sdio_spi_ahead_pos < sdio_spi_ahead_len) {
		return sdio_spi_ahead[sdio_spi_ahead_pos++];
	}
	return mmhal_wlan_spi_rw(0xFF);
}

static bool sdio_spi_wait_ready(void)
{
	uint8_t result = 0;

	for (int attempt = 0; attempt < SDIO_SPI_MAX_BUS_ATTEMPTS; attempt++) {
		result = sdio_spi_receive();
		if (result == 0xFF) {
			return true;
		}
	}
	LOG_WRN("Bus not ready after %d attempts (0x%02x)", SDIO_SPI_MAX_BUS_ATTEMPTS, result);
	return false;
}

int mmhal_wlan_sdio_cmd(uint8_t cmd_idx, uint32_t arg, uint32_t *rsp)
{
	uint8_t *cmd = sdio_spi_tx;
	uint8_t status, data;
	int ret;

	if ((cmd_idx != SDIO_CMD63) && !sdio_spi_wait_ready()) {
		LOG_WRN("CMD%u: Unable to send cmd -- bus not ready", cmd_idx);
		return MMHAL_SDIO_DATA_TIMEOUT;
	}

	cmd[0] = cmd_idx | SDIO_DIR_HOST_TO_CARD;
	sys_put_be32(arg, &cmd[1]);
	if ((cmd_idx == SDIO_CMD52) || (cmd_idx == SDIO_CMD53)) {
		/* crc7_be() returns the CRC left justified, LSB is the end bit */
		cmd[5] = crc7_be(0x00, cmd, SDIO_SPI_CMD_LEN - 1) | 0x01;
	} else {
		cmd[5] = 0xFF;
	}
	/* Clock in the first response bytes in the same transfer */
	memset(&cmd[SDIO_SPI_CMD_LEN], 0xFF, SDIO_SPI_CMD_RSP_LEN);

	sdio_spi_ahead_clear();
	if (sdio_spi_xfer(cmd, sdio_spi_rx, SDIO_SPI_CMD_XFER_LEN) < 0) {
		return MMHAL_SDIO_OTHER_ERROR;
	}
	sdio_spi_ahead_set(&sdio_spi_rx[SDIO_SPI_CMD_LEN], SDIO_SPI_CMD_RSP_LEN);

	/* R5 response: status byte, followed by data byte. Any following bytes are left for
	 * the next poll, for CMD53 reads they may contain the data start token.
	 */
	status = sdio_spi_receive();
	data = sdio_spi_receive();
	for (int attempt = 1; (status == 0xFF) && (attempt < SDIO_SPI_MAX_BUS_ATTEMPTS);
	     attempt++) {
		status = data;
		data = sdio_spi_receive();
	}

	if (status != 0x00) {
		ret = MMHAL_SDIO_OTHER_ERROR;
	} else if ((cmd_idx == SDIO_CMD53) && (data != 0x00)) {
		ret = MMHAL_SDIO_OTHER_ERROR;
	} else {
		ret = 0;
	}

	if ((ret != 0) && ((cmd_idx == SDIO_CMD52) || (cmd_idx == SDIO_CMD53))) {
		/* CMD0/CMD63 are expected to fail during startup, only report data commands.
		 * Higher layers retry or drop the operation without reporting it.
		 */
		static uint32_t cmd_failures;

		cmd_failures++;
		LOG_WRN_RATELIMIT("CMD%u: invalid response (0x%02x 0x%02x), %u total", cmd_idx,
				  status, data, cmd_failures);
	}

	if (rsp != NULL) {
		*rsp = data;
	}
	return ret;
}

static int sdio_spi_data_rsp_check(uint8_t token)
{
	switch (token) {
	case SDIO_SPI_TKN_DATA_RSP_ACCEPTED:
		return 0;
	case SDIO_SPI_TKN_DATA_RSP_REJ_CRC:
		LOG_WRN("WR: rejected due to CRC");
		return MMHAL_SDIO_DATA_CRC_ERROR;
	case SDIO_SPI_TKN_DATA_RSP_REJ_WRITE:
		LOG_WRN("WR: write error");
		return MMHAL_SDIO_OTHER_ERROR;
	default:
		LOG_WRN("WR: invalid/no token received (0x%02x)", token);
		return MMHAL_SDIO_OTHER_ERROR;
	}
}

static int sdio_spi_cmd53_put_data(const struct mmhal_wlan_sdio_cmd53_write_args *args)
{
	uint8_t start_tkn = SDIO_SPI_TKN_READ_SINGLE_WRITE;
	const uint8_t *data = args->data;
	uint32_t cnt = args->transfer_length;
	int ret = MMHAL_SDIO_OTHER_ERROR;
	uint32_t size;

	if (args->block_size != 0) {
		size = args->block_size;
		if (cnt > 1) {
			start_tkn = SDIO_SPI_TKN_MULTI_WRITE;
		}
	} else {
		size = cnt;
	}

	while (cnt > 0) {
		uint16_t crc16 = sdio_spi_crc16(data, size);
		uint8_t rsp;

		if (args->block_size == 0) {
			cnt = 0;
		} else {
			cnt--;
		}

		if (!sdio_spi_wait_ready()) {
			ret = MMHAL_SDIO_DATA_TIMEOUT;
			goto exit;
		}

		if (size <= SDIO_SPI_BLOCK_MAX) {
			/* Dummy byte, start token, data, CRC and first response bytes */
			sdio_spi_tx[0] = 0xFF;
			sdio_spi_tx[1] = start_tkn;
			memcpy(&sdio_spi_tx[2], data, size);
			sys_put_be16(crc16, &sdio_spi_tx[2 + size]);
			memset(&sdio_spi_tx[4 + size], 0xFF, SDIO_SPI_WRITE_RSP_LEN);
			sdio_spi_ahead_clear();
			if (sdio_spi_xfer(sdio_spi_tx, sdio_spi_rx,
					  size + SDIO_SPI_WRITE_OVERHEAD) < 0) {
				goto exit;
			}
			/* Bytes following the response token are busy or ready polls */
			sdio_spi_ahead_set(&sdio_spi_rx[4 + size], SDIO_SPI_WRITE_RSP_LEN);
			rsp = sdio_spi_receive();
		} else {
			sdio_spi_ahead_clear();
			(void)sdio_spi_receive();
			(void)mmhal_wlan_spi_rw(start_tkn);
			mmhal_wlan_spi_write_buf(data, size);
			(void)mmhal_wlan_spi_rw(crc16 >> 8);
			(void)mmhal_wlan_spi_rw(crc16 & 0xFF);
			rsp = sdio_spi_receive();
		}
		data += size;

		for (int attempt = 1; (rsp == 0xFF) && (attempt < SDIO_SPI_MAX_RSP_ATTEMPTS);
		     attempt++) {
			rsp = sdio_spi_receive();
		}

		ret = sdio_spi_data_rsp_check(rsp);
		if (ret != 0) {
			goto exit;
		}
	}

exit:
	if (start_tkn == SDIO_SPI_TKN_MULTI_WRITE) {
		/* Stop token, followed by the first ready poll */
		sdio_spi_tx[0] = SDIO_SPI_TKN_STOP_TRANSACTION;
		sdio_spi_tx[1] = 0xFF;
		sdio_spi_ahead_clear();
		if ((sdio_spi_xfer(sdio_spi_tx, sdio_spi_rx, 2) == 0) && (sdio_spi_rx[1] == 0xFF)) {
			return ret;
		}
	}
	(void)sdio_spi_wait_ready();
	return ret;
}

static int sdio_spi_cmd53_get_data(const struct mmhal_wlan_sdio_cmd53_read_args *args)
{
	uint8_t *data = args->data;
	uint32_t byte_cnt;

	if (args->block_size == 0) {
		byte_cnt = args->transfer_length;
	} else {
		byte_cnt = args->transfer_length * args->block_size;
	}

	while (byte_cnt > 0) {
		uint32_t size = byte_cnt;
		uint16_t rx_crc16;
		uint8_t token = 0;
		const uint8_t *head;
		size_t ahead;

		for (int attempt = 0; attempt < SDIO_SPI_MAX_BUS_ATTEMPTS; attempt++) {
			token = sdio_spi_receive();
			if (token == SDIO_SPI_TKN_READ_SINGLE_WRITE) {
				break;
			}
		}
		if (token != SDIO_SPI_TKN_READ_SINGLE_WRITE) {
			LOG_WRN("Timeout waiting for CMD53 read ready");
			return MMHAL_SDIO_DATA_TIMEOUT;
		}

		if ((args->block_size != 0) && (args->block_size < byte_cnt)) {
			size = args->block_size;
		}

		/* Leading bytes of the block may already have been clocked in */
		ahead = sdio_spi_ahead_len - sdio_spi_ahead_pos;
		head = &sdio_spi_ahead[sdio_spi_ahead_pos];
		__ASSERT_NO_MSG(ahead < size);
		sdio_spi_ahead_clear();

		if (size <= SDIO_SPI_BLOCK_MAX) {
			/* Data and CRC in a single transfer */
			uint8_t *rx = &sdio_spi_rx[ahead];

			memcpy(sdio_spi_rx, head, ahead);
			if (sdio_spi_xfer(sdio_spi_idle, rx, size + 2 - ahead) < 0) {
				return MMHAL_SDIO_OTHER_ERROR;
			}
			memcpy(data, sdio_spi_rx, size);
			rx_crc16 = sys_get_be16(&sdio_spi_rx[size]);
		} else {
			memcpy(data, head, ahead);
			mmhal_wlan_spi_read_buf(data + ahead, size - ahead);
			rx_crc16 = sdio_spi_receive() << 8;
			rx_crc16 |= sdio_spi_receive();
		}

		if (sdio_spi_crc16(data, size) != rx_crc16) {
			LOG_WRN("RD: CRC failed");
			return MMHAL_SDIO_DATA_CRC_ERROR;
		}

		data += size;
		byte_cnt -= size;
	}
	return 0;
}

int mmhal_wlan_sdio_cmd53_write(const struct mmhal_wlan_sdio_cmd53_write_args *args)
{
	int ret = mmhal_wlan_sdio_cmd(SDIO_CMD53, args->sdio_arg, NULL);

	if ((ret == 0) && (args->transfer_length > 0)) {
		ret = sdio_spi_cmd53_put_data(args);
	}
	return ret;
}

int mmhal_wlan_sdio_cmd53_read(const struct mmhal_wlan_sdio_cmd53_read_args *args)
{
	int ret = mmhal_wlan_sdio_cmd(SDIO_CMD53, args->sdio_arg, NULL);

	if ((ret == 0) && (args->transfer_length > 0)) {
		ret = sdio_spi_cmd53_get_data(args);
	}
	return ret;
}

#endif /* CONFIG_WIFI_MORSEMICRO_SPI_COALESCE */

static int morsemicro_bus_init(const struct device *dev)
{
	bus_config = ((const struct morsemicro_config *)dev->config)->bus_config;

	if (!spi_is_ready_dt(&bus_config.spi)) {
		LOG_ERR("SPI bus %s not ready", bus_config.spi.bus->name);
		return -ENODEV;
	}

	if (!gpio_is_ready_dt(&bus_config.spi_irq)) {
		LOG_ERR("%s: device %s is not ready", dev->name, bus_config.spi_irq.port->name);
		return -ENODEV;
	}
	gpio_pin_configure_dt(&bus_config.spi_irq, GPIO_INPUT | GPIO_PULL_UP);
	gpio_pin_interrupt_configure_dt(&bus_config.spi_irq, GPIO_INT_DISABLE);

	gpio_init_callback(&spi_irq_gpio_cb, morsemicro_spi_irq_cb, BIT(bus_config.spi_irq.pin));
	gpio_add_callback(bus_config.spi_irq.port, &spi_irq_gpio_cb);

	return 0;
}

static int morsemicro_bus_release()
{
	int ret = spi_release(bus_config.spi.bus, &bus_config.spi.config);

	if (ret != 0) {
		LOG_ERR("Failed to release SPI bus: %d", ret);
	}

	return ret;
}

const struct morsemicro_bus_ops morsemicro_bus_ops_spi = {
	.init = morsemicro_bus_init,
	.release = morsemicro_bus_release,
};
