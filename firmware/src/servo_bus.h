/* SPDX-License-Identifier: Apache-2.0 */
/* Half-duplex Feetech bus on the XIAO's D6/D7 UART (uart21). */

#ifndef AH_SERVO_BUS_H
#define AH_SERVO_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "feetech.h"

int servo_bus_init(void);
int servo_bus_set_baud(uint32_t baud);
uint32_t servo_bus_baud(void);
void servo_bus_set_timeout_ms(uint32_t ms);
uint32_t servo_bus_timeout_ms(void);

/*
 * Send `tx`, then collect up to `rx_len` reply bytes until the timeout.
 * Returns the number of bytes received (may be less than rx_len), or < 0.
 */
int servo_bus_xfer(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len);

/* What `servo_bus_line_probe` saw on the RX pin (D7). */
struct servo_line_stats {
	bool idle_high;      /* RX level just before sending */
	bool end_high;       /* RX level at the end of the window */
	uint32_t samples;    /* pin reads in the window */
	uint32_t low_samples;
	uint32_t falls;      /* high-to-low edges: start bits and 0 bits */
	uint32_t first_fall_us; /* from the end of sending to the first edge */
	uint32_t window_us;
	uint32_t rx_bytes;   /* bytes the UART received in the same window */
};

/*
 * Send `tx` (may be empty), then read the RX pin directly for `window_us`
 * and count what arrives, beside the UART. Tells a silent line apart from
 * a reply the UART fails to receive. -ENOTSUP when CONFIG_AHAND_RX_PIN < 0.
 */
int servo_bus_line_probe(const uint8_t *tx, size_t tx_len, uint32_t window_us,
			 struct servo_line_stats *st);

/* Protocol helpers. Return 0 on success, -ETIMEDOUT, -EIO, or a ft_err code. */
int servo_ping(uint8_t id);
int servo_read(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out, uint8_t *err_flags);
int servo_write(uint8_t id, uint8_t addr, const uint8_t *data, size_t n);
int servo_write_u8(uint8_t id, uint8_t addr, uint8_t v);
int servo_send(const uint8_t *frame, size_t len); /* no reply expected */

/*
 * SYNC_READ `len` bytes at `addr` from each servo in `ids` (STS3215 only).
 * Servo i's bytes go to out[i * len]; answered[i] is set to 1 if it replied.
 * Returns the number of servos that answered, or < 0. Long requests are
 * split so each reply fits in one FT_MAX_FRAME buffer.
 */
int servo_sync_read(uint8_t addr, uint8_t len, const uint8_t *ids, size_t n_ids,
		    uint8_t *out, uint8_t *answered);

#endif /* AH_SERVO_BUS_H */
