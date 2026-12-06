/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Amazing Hand firmware for the Seeed XIAO nRF54L15 and nRF52840 (Sense).
 *
 * - Servo bus: D6 (TX) / D7 (RX) at 1 Mbaud, to the Seeed Bus Servo Driver
 *   Board in UART mode (uart21 on the nRF54L15, uart0 on the nRF52840).
 * - Console: the board's USB port with `ah ...` shell commands (uart20 through
 *   the on-board debugger on the nRF54L15, USB CDC ACM on the nRF52840).
 * - User button (nRF54L15): start or stop Pollen's demo loop.
 * - LED: on while the demo runs.
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "hand.h"
#include "servo_bus.h"

LOG_MODULE_REGISTER(main, CONFIG_AHAND_LOG_LEVEL);

#if DT_NODE_EXISTS(DT_ALIAS(sw0))
#define HAVE_BUTTON 1
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static struct gpio_callback button_cb;
#endif

#if DT_NODE_EXISTS(DT_ALIAS(led0))
#define HAVE_LED 1
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#endif

#ifdef HAVE_BUTTON
static void toggle_demo(struct k_work *work)
{
	ARG_UNUSED(work);
	if (hand_demo_running()) {
		hand_demo_stop();
	} else {
		(void)hand_demo_start(0);
	}
}

static K_WORK_DELAYABLE_DEFINE(button_work, toggle_demo);

static void button_pressed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	/* Debounce: act 50 ms after the last edge. */
	k_work_reschedule(&button_work, K_MSEC(50));
}

static void button_init(void)
{
	if (!gpio_is_ready_dt(&button) ||
	    gpio_pin_configure_dt(&button, GPIO_INPUT) ||
	    gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE)) {
		LOG_WRN("user button unavailable");
		return;
	}
	gpio_init_callback(&button_cb, button_pressed, BIT(button.pin));
	gpio_add_callback(button.port, &button_cb);
}
#endif

int main(void)
{
	int err = servo_bus_init();

	if (err) {
		LOG_ERR("servo bus init failed (%d)", err);
	}
	hand_init();
#ifdef HAVE_BUTTON
	button_init();
#endif
#ifdef HAVE_LED
	bool led_ok = gpio_is_ready_dt(&led) && gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE) == 0;
#endif
	LOG_INF("Amazing Hand firmware ready. Type `ah help` or `ah version`.");

	if (IS_ENABLED(CONFIG_AHAND_AUTOSTART_DEMO)) {
		k_msleep(1000);
		(void)hand_demo_start(0);
	}

	for (;;) {
#ifdef HAVE_LED
		if (led_ok) {
			gpio_pin_set_dt(&led, hand_demo_running());
		}
#endif
		k_msleep(100);
	}
	return 0;
}
