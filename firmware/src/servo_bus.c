/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Servo bus on the XIAO's D6 (TX) and D7 (RX): uart21 on the nRF54L15, uart0
 * on the nRF52840. Wired to the Seeed Bus Servo Driver Board in UART mode
 * (back pads open, see docs/WIRING.md). Per Seeed's schematic that board
 * switches its RX buffer off while TX is low, so it does not echo; set
 * CONFIG_AHAND_BUS_ECHO only for an adapter that does.
 */

#include "servo_bus.h"

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

#if CONFIG_AHAND_RX_PIN >= 0
#include <hal/nrf_gpio.h>
#endif

LOG_MODULE_REGISTER(servo_bus, CONFIG_AHAND_LOG_LEVEL);

#define SERVO_UART_NODE DT_ALIAS(servo_uart)
#if !DT_NODE_HAS_STATUS_OKAY(SERVO_UART_NODE)
#error "Add a servo-uart alias in the board overlay (see boards/*.overlay)"
#endif

static const struct device *const uart = DEVICE_DT_GET(SERVO_UART_NODE);

RING_BUF_DECLARE(rx_ring, 512);
static K_SEM_DEFINE(rx_sem, 0, 1);
static K_MUTEX_DEFINE(bus_lock);
static uint32_t timeout_ms = CONFIG_AHAND_BUS_TIMEOUT_MS;

static void uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	if (!uart_irq_update(dev)) {
		return;
	}
	while (uart_irq_rx_ready(dev)) {
		uint8_t buf[32];
		int n = uart_fifo_read(dev, buf, sizeof(buf));

		if (n <= 0) {
			break;
		}
		ring_buf_put(&rx_ring, buf, (uint32_t)n);
		k_sem_give(&rx_sem);
	}
}

int servo_bus_init(void)
{
	if (!device_is_ready(uart)) {
		LOG_ERR("servo UART not ready");
		return -ENODEV;
	}
	int err = uart_irq_callback_user_data_set(uart, uart_isr, NULL);

	if (err) {
		LOG_ERR("UART irq callback: %d", err);
		return err;
	}
	uart_irq_rx_enable(uart);
	LOG_INF("servo bus on %s at %u baud", uart->name, servo_bus_baud());
	return 0;
}

uint32_t servo_bus_baud(void)
{
	struct uart_config cfg;

	if (uart_config_get(uart, &cfg) == 0) {
		return cfg.baudrate;
	}
	return DT_PROP(SERVO_UART_NODE, current_speed);
}

int servo_bus_set_baud(uint32_t baud)
{
	struct uart_config cfg;
	int err;

	k_mutex_lock(&bus_lock, K_FOREVER);
	err = uart_config_get(uart, &cfg);
	if (err == 0) {
		cfg.baudrate = baud;
		err = uart_configure(uart, &cfg);
	}
	k_mutex_unlock(&bus_lock);
	return err;
}

void servo_bus_set_timeout_ms(uint32_t ms)
{
	timeout_ms = ms;
}

uint32_t servo_bus_timeout_ms(void)
{
	return timeout_ms;
}

static void flush_rx(void)
{
	uart_irq_rx_disable(uart);
	ring_buf_reset(&rx_ring);
	k_sem_reset(&rx_sem);
	uart_irq_rx_enable(uart);
}

/* Read exactly `n` bytes (or until the deadline) into out (may be NULL). */
static size_t collect(uint8_t *out, size_t n, int64_t deadline)
{
	size_t got = 0;

	while (got < n) {
		uint8_t tmp[32];
		uint32_t want = (uint32_t)MIN(n - got, sizeof(tmp));
		uint32_t r = ring_buf_get(&rx_ring, tmp, want);

		if (r) {
			if (out) {
				memcpy(out + got, tmp, r);
			}
			got += r;
			continue;
		}
		int64_t left = deadline - k_uptime_get();

		if (left <= 0 || k_sem_take(&rx_sem, K_MSEC(left)) != 0) {
			/* One last look: data may have raced the timeout. */
			if (ring_buf_is_empty(&rx_ring)) {
				break;
			}
		}
	}
	return got;
}

int servo_bus_xfer(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
	k_mutex_lock(&bus_lock, K_FOREVER);
	flush_rx();
	for (size_t i = 0; i < tx_len; i++) {
		uart_poll_out(uart, tx[i]);
	}
	int64_t deadline = k_uptime_get() + timeout_ms;

	if (IS_ENABLED(CONFIG_AHAND_BUS_ECHO)) {
		(void)collect(NULL, tx_len, deadline);
	}
	size_t got = rx_len ? collect(rx, rx_len, deadline) : 0;

	k_mutex_unlock(&bus_lock);
	return (int)got;
}

int servo_bus_line_probe(const uint8_t *tx, size_t tx_len, uint32_t window_us,
			 struct servo_line_stats *st)
{
#if CONFIG_AHAND_RX_PIN < 0
	ARG_UNUSED(tx);
	ARG_UNUSED(tx_len);
	ARG_UNUSED(window_us);
	ARG_UNUSED(st);
	return -ENOTSUP;
#else
	const uint32_t pin = CONFIG_AHAND_RX_PIN;
	const uint64_t hz = sys_clock_hw_cycles_per_sec();
	const uint32_t span = (uint32_t)((uint64_t)window_us * hz / 1000000U);

	memset(st, 0, sizeof(*st));
	st->window_us = window_us;

	k_mutex_lock(&bus_lock, K_FOREVER);
	flush_rx();
	st->idle_high = nrf_gpio_pin_read(pin) != 0;
	for (size_t i = 0; i < tx_len; i++) {
		uart_poll_out(uart, tx[i]);
	}

	/*
	 * Busy-read the pin. The UART keeps receiving through its interrupt
	 * at the same time, so the two counts can be compared. The clock is
	 * read once per 16 pin reads to keep the sampling fast; the sample
	 * rate is reported so a short pulse that slipped between reads can
	 * be judged.
	 */
	const uint32_t start = k_cycle_get_32();
	uint32_t now = start;
	uint32_t prev = nrf_gpio_pin_read(pin);

	while ((uint32_t)(now - start) < span) {
		for (int k = 0; k < 16; k++) {
			uint32_t v = nrf_gpio_pin_read(pin);

			st->samples++;
			if (!v) {
				st->low_samples++;
				if (prev) {
					if (st->falls == 0) {
						uint32_t c = k_cycle_get_32() - start;

						st->first_fall_us = (uint32_t)((uint64_t)c * 1000000U / hz);
					}
					st->falls++;
				}
			}
			prev = v;
		}
		now = k_cycle_get_32();
	}
	st->end_high = prev != 0;
	/* Let the last byte's interrupt land before counting. */
	k_busy_wait(50);
	st->rx_bytes = ring_buf_size_get(&rx_ring);
	k_mutex_unlock(&bus_lock);
	return 0;
#endif
}

int servo_send(const uint8_t *frame, size_t len)
{
	int r = servo_bus_xfer(frame, len, NULL, 0);

	return r < 0 ? r : 0;
}

/* Send a frame and decode the status reply carrying `n_params` bytes. */
static int request(const uint8_t *frame, size_t len, uint8_t id, uint8_t *params,
		   size_t n_params, uint8_t *err_flags)
{
	uint8_t rx[FT_MIN_FRAME + 64];
	size_t want = FT_MIN_FRAME + n_params;

	if (want > sizeof(rx)) {
		return -EINVAL;
	}
	int got = servo_bus_xfer(frame, len, rx, want);

	if (got <= 0) {
		return -ETIMEDOUT;
	}
	struct ft_status st;
	int r = ft_decode_reply(rx, (size_t)got, id, n_params, &st);

	if (r == FT_E_TRUNCATED || r == FT_E_NO_HEADER) {
		return -ETIMEDOUT;
	}
	if (r < 0) {
		return r;
	}
	if (params && n_params) {
		memcpy(params, st.params, n_params);
	}
	if (err_flags) {
		*err_flags = st.error;
	}
	return 0;
}

int servo_ping(uint8_t id)
{
	uint8_t f[8];
	int n = ft_encode(id, FT_PING, NULL, 0, f, sizeof(f));

	return n < 0 ? n : request(f, (size_t)n, id, NULL, 0, NULL);
}

int servo_read(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out, uint8_t *err_flags)
{
	uint8_t f[8];
	int n = ft_encode_read(id, addr, len, f, sizeof(f));

	return n < 0 ? n : request(f, (size_t)n, id, out, len, err_flags);
}

int servo_write(uint8_t id, uint8_t addr, const uint8_t *data, size_t len)
{
	uint8_t f[FT_MAX_FRAME];
	int n = ft_encode_write(id, FT_WRITE, addr, data, len, f, sizeof(f));

	if (n < 0) {
		return n;
	}
	if (id == FT_BROADCAST_ID) {
		return servo_send(f, (size_t)n);
	}
	return request(f, (size_t)n, id, NULL, 0, NULL);
}

int servo_write_u8(uint8_t id, uint8_t addr, uint8_t v)
{
	return servo_write(id, addr, &v, 1);
}

struct sync_ctx {
	uint8_t *out;
	uint8_t *answered;
	uint8_t len;
	size_t base;
};

static void sync_store(void *arg, size_t index, const struct ft_status *st)
{
	struct sync_ctx *c = arg;
	size_t i = c->base + index;

	memcpy(&c->out[i * c->len], st->params, c->len);
	c->answered[i] = 1;
}

int servo_sync_read(uint8_t addr, uint8_t len, const uint8_t *ids, size_t n_ids,
		    uint8_t *out, uint8_t *answered)
{
	size_t per_chunk = (FT_MAX_FRAME - 4) / ft_sync_read_reply_len(1, len);
	int total = 0;

	if (per_chunk == 0) {
		return -EINVAL;
	}
	memset(answered, 0, n_ids);
	for (size_t base = 0; base < n_ids; base += per_chunk) {
		size_t n = MIN(per_chunk, n_ids - base);
		uint8_t tx[FT_MAX_FRAME];
		uint8_t rx[FT_MAX_FRAME];
		int flen = ft_encode_sync_read(addr, len, &ids[base], n, tx, sizeof(tx));

		if (flen < 0) {
			return flen;
		}
		int got = servo_bus_xfer(tx, (size_t)flen, rx, ft_sync_read_reply_len(n, len));

		if (got < 0) {
			return got;
		}
		struct sync_ctx c = {.out = out, .answered = answered, .len = len, .base = base};
		int r = ft_decode_sync_read(rx, (size_t)got, &ids[base], n, len, sync_store, &c);

		/* A cut-off last frame only means a servo went quiet mid-reply. */
		if (r < 0 && r != FT_E_TRUNCATED) {
			return r;
		}
		for (size_t i = 0; i < n; i++) {
			total += answered[base + i];
		}
	}
	return total;
}
