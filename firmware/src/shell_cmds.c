/* SPDX-License-Identifier: Apache-2.0 */
/*
 * `ah` shell commands on the USB serial console.
 *
 * Every command ends with one line that starts with `#OK` or `#ERR`, so the
 * host tool (`ahand --via nrf ...`) can drive the board over plain text.
 * `ah xfer` passes raw Feetech frames through, which lets every host command
 * work through the board.
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "hand.h"
#include "servo_bus.h"

/* 0.2.0: `ah xfer` prints a whole frame (up to FT_MAX_FRAME bytes) on one
 * line; the host asks for longer sniffs only from this version on. */
#define FW_VERSION "0.2.0"

#define OK(sh, ...) shell_print(sh, "#OK " __VA_ARGS__)
#define FAIL(sh, ...) (shell_print(sh, "#ERR " __VA_ARGS__), -EINVAL)

static const char *errstr(int err)
{
	switch (err) {
	case -ETIMEDOUT: return "timeout (no reply)";
	case -EBUSY: return "busy: the demo is running (ah demo stop)";
	case -EINVAL: return "invalid argument";
	case -ENOTSUP: return "not supported in this build";
	default: return err <= FT_E_BUFFER && err >= FT_E_WRONG_PARAMS ? ft_strerror(err) : "error";
	}
}

static bool parse_long(const char *s, long min, long max, long *out)
{
	char *end;
	long v = strtol(s, &end, 0);

	if (*s == '\0' || *end != '\0' || v < min || v > max) {
		return false;
	}
	*out = v;
	return true;
}

static bool parse_id(const char *s, uint8_t *id)
{
	long v;

	if (!parse_long(s, 0, FT_BROADCAST_ID, &v)) {
		return false;
	}
	*id = (uint8_t)v;
	return true;
}

static bool parse_float(const char *s, float *out)
{
	char *end;
	float v = strtof(s, &end);

	if (*s == '\0' || *end != '\0') {
		return false;
	}
	*out = v;
	return true;
}

static bool parse_bool(const char *s, bool *out)
{
	if (!strcmp(s, "on") || !strcmp(s, "1") || !strcmp(s, "true")) {
		*out = true;
		return true;
	}
	if (!strcmp(s, "off") || !strcmp(s, "0") || !strcmp(s, "false")) {
		*out = false;
		return true;
	}
	return false;
}

static int hexval(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	c = (char)(c | 0x20);
	return (c >= 'a' && c <= 'f') ? c - 'a' + 10 : -1;
}

static void print_hex_line(const struct shell *sh, const char *prefix, const uint8_t *b, size_t n)
{
	static const char digits[] = "0123456789abcdef";
	/* Room for a whole frame: `ah xfer` replies (sync reads) can exceed
	 * 64 bytes, and a shorter line silently cut them. Static to spare the
	 * shell stack; only the shell thread prints. */
	static char line[2 * FT_MAX_FRAME + 1];
	size_t k = 0;

	for (size_t i = 0; i < n && k + 2 < sizeof(line); i++) {
		line[k++] = digits[b[i] >> 4];
		line[k++] = digits[b[i] & 0xF];
	}
	line[k] = '\0';
	shell_print(sh, "%s%s", prefix, line);
}

static enum ft_model model_of(uint8_t id)
{
	struct ah_config *c = hand_config();

	for (uint8_t h = 0; h < c->n_hands; h++) {
		for (int f = 0; f < AH_FINGERS; f++) {
			if (c->hand[h].f[f].id[0] == id || c->hand[h].f[f].id[1] == id) {
				return c->hand[h].model;
			}
		}
	}
	return c->hand[0].model;
}

static int cmd_version(const struct shell *sh, size_t argc, char **argv)
{
	struct ah_config *c = hand_config();

	OK(sh, "amazing-hand-fw " FW_VERSION " board=" CONFIG_BOARD " model=%s hands=%u baud=%u",
	   ft_model_name(c->hand[0].model), c->n_hands, servo_bus_baud());
	return 0;
}

/* ah xfer <rx_len> <hex>: raw frame passthrough for the host driver. */
static int cmd_xfer(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t tx[FT_MAX_FRAME];
	uint8_t rx[FT_MAX_FRAME];
	long rx_len;
	size_t n = 0;

	if (!parse_long(argv[1], 0, sizeof(rx), &rx_len)) {
		return FAIL(sh, "bad rx_len");
	}
	for (size_t a = 2; a < argc; a++) {
		const char *p = argv[a];

		while (*p) {
			int hi = hexval(p[0]);
			int lo = p[1] ? hexval(p[1]) : -1;

			if (hi < 0 || lo < 0 || n >= sizeof(tx)) {
				return FAIL(sh, "bad hex");
			}
			tx[n++] = (uint8_t)(hi << 4 | lo);
			p += 2;
		}
	}
	if (n == 0) {
		return FAIL(sh, "empty frame");
	}
	int got = servo_bus_xfer(tx, n, rx, (size_t)rx_len);

	if (got < 0) {
		return FAIL(sh, "%s", errstr(got));
	}
	/* Short replies are returned as is; the host reports the timeout. */
	print_hex_line(sh, "#OK ", rx, (size_t)got);
	return 0;
}

static int cmd_baud(const struct shell *sh, size_t argc, char **argv)
{
	long baud;

	if (argc > 1) {
		if (!parse_long(argv[1], 1200, 3000000, &baud)) {
			return FAIL(sh, "bad baud rate");
		}
		int err = servo_bus_set_baud((uint32_t)baud);

		if (err) {
			return FAIL(sh, "UART refused %ld baud (%d)", baud, err);
		}
	}
	OK(sh, "%u", servo_bus_baud());
	return 0;
}

static int cmd_timeout(const struct shell *sh, size_t argc, char **argv)
{
	long ms;

	if (argc > 1) {
		if (!parse_long(argv[1], 1, 5000, &ms)) {
			return FAIL(sh, "timeout must be 1..5000 ms");
		}
		servo_bus_set_timeout_ms((uint32_t)ms);
	}
	OK(sh, "%u", servo_bus_timeout_ms());
	return 0;
}

static int cmd_model(const struct shell *sh, size_t argc, char **argv)
{
	struct ah_config *c = hand_config();

	if (argc > 1) {
		enum ft_model m;

		if (!ft_model_parse(argv[1], &m)) {
			return FAIL(sh, "model is SCS0009 or STS3215");
		}
		hand_lock();
		for (int h = 0; h < AH_MAX_HANDS; h++) {
			c->hand[h].model = m;
		}
		hand_unlock();
	}
	OK(sh, "%s", ft_model_name(c->hand[0].model));
	return 0;
}

static int cmd_ping(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t id;

	if (!parse_id(argv[1], &id)) {
		return FAIL(sh, "bad id");
	}
	int err = servo_ping(id);

	if (err) {
		return FAIL(sh, "servo %u: %s", id, errstr(err));
	}
	OK(sh, "servo %u answered", id);
	return 0;
}

/*
 * ah rxline <id|-> [us]: ping `id` (or send nothing with `-`), then read the
 * RX pin (D7) directly for `us` microseconds and compare what the pin saw
 * with what the UART received. The driver board blocks its own echo, so a
 * healthy line shows nothing while sending and the servo's reply after.
 */
static int cmd_rxline(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t f[8];
	int n = 0;
	long us = 2000;
	struct servo_line_stats st;

	if (strcmp(argv[1], "-") != 0) {
		uint8_t id;

		if (!parse_id(argv[1], &id)) {
			return FAIL(sh, "bad id");
		}
		n = ft_encode(id, FT_PING, NULL, 0, f, sizeof(f));
		if (n < 0) {
			return FAIL(sh, "%s", errstr(n));
		}
	}
	if (argc > 2 && !parse_long(argv[2], 100, 10000000, &us)) {
		return FAIL(sh, "window must be 100 to 10000000 us");
	}
	int err = servo_bus_line_probe(f, (size_t)n, (uint32_t)us, &st);

	if (err) {
		return FAIL(sh, "%s", errstr(err));
	}
	shell_print(sh, "D7 before: %s, after: %s", st.idle_high ? "high" : "LOW",
		    st.end_high ? "high" : "LOW");
	shell_print(sh, "%u pin reads in %u us (about %u per us), %u low",
		    st.samples, st.window_us, st.samples / MAX(st.window_us, 1U),
		    st.low_samples);
	if (st.falls) {
		shell_print(sh, "%u falling edges, the first %u us after sending",
			    st.falls, st.first_fall_us);
	} else {
		shell_print(sh, "no falling edges");
	}
	shell_print(sh, "UART received %u byte(s) in the same window", st.rx_bytes);

	if (st.samples && st.low_samples == st.samples) {
		shell_print(sh, "verdict: D7 is held low. Something drives the board's "
			    "RX buffer low: a servo without power on the Data line, a "
			    "short, or a buffer fault. Check DC IN and the Data line.");
	} else if (st.falls == 0 && st.low_samples == 0) {
		shell_print(sh, "verdict: nothing reached D7. Either no servo answered "
			    "(power, ID, baud) or the board's RX buffer is switched off "
			    "(TXEN, test point TP8, stuck high). See docs/BUS-DEBUG.md.");
	} else if (st.rx_bytes == 0) {
		shell_print(sh, "verdict: bits reached D7 but the UART got nothing. "
			    "The XIAO's UART setup is at fault, not the board or the "
			    "servos. Try the uart00 build.");
	} else {
		shell_print(sh, "verdict: bits reached D7 and the UART received them. "
			    "Read them with ah xfer or ahand sniff.");
	}
	OK(sh, "rxline");
	return 0;
}

static int cmd_scan(const struct shell *sh, size_t argc, char **argv)
{
	long from = 1, to = 30;
	char list[4 * 64] = "";
	char bad[4 * 32] = "";
	size_t len = 0, blen = 0;
	int found = 0, garbled = 0;

	if ((argc > 1 && !parse_long(argv[1], 0, FT_MAX_ID, &from)) ||
	    (argc > 2 && !parse_long(argv[2], 0, FT_MAX_ID, &to)) || from > to) {
		return FAIL(sh, "usage: ah scan [from] [to]");
	}
	for (long id = from; id <= to; id++) {
		int r = servo_ping((uint8_t)id);

		if (r == 0) {
			found++;
			if (len + 5 < sizeof(list)) {
				len += snprintk(list + len, sizeof(list) - len, "%s%ld",
						found > 1 ? "," : "", id);
			}
		} else if (r != -ETIMEDOUT) {
			/* Bytes came back but not a valid reply: servos sharing
			 * the ID, the wrong baud rate or noise. Say so instead of
			 * reporting the ID as empty. */
			garbled++;
			if (blen + 5 < sizeof(bad)) {
				blen += snprintk(bad + blen, sizeof(bad) - blen, "%s%ld",
						 garbled > 1 ? "," : "", id);
			}
		}
	}
	if (garbled) {
		OK(sh, "%d servo(s): %s garbled: %s", found, list, bad);
	} else {
		OK(sh, "%d servo(s): %s", found, list);
	}
	return 0;
}

static int cmd_read(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t id, b[15], flags = 0;

	if (!parse_id(argv[1], &id)) {
		return FAIL(sh, "bad id");
	}
	/* 56..70: position, speed, load, voltage, temperature, ..., current. */
	int err = servo_read(id, FT_REG_PRESENT_POS, sizeof(b), b, &flags);

	if (err) {
		return FAIL(sh, "servo %u: %s", id, errstr(err));
	}
	enum ft_model m = model_of(id);

	OK(sh, "id=%u pos=%.1f deg speed=%u load=%u voltage=%.1f V temp=%u C moving=%u status=0x%02x",
	   id, (double)ft_steps_to_deg(m, ft_get_u16(m, &b[0])), ft_get_u16(m, &b[2]) & 0x7FFF,
	   ft_get_u16(m, &b[4]) & 0x3FF, b[6] / 10.0, b[7], b[10], flags);
	return 0;
}

/* Change a servo ID: unlock EEPROM, write the ID, check, lock again. */
static int cmd_setid(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t from, to;

	if (!parse_id(argv[1], &from) || !parse_id(argv[2], &to) || to > FT_MAX_ID ||
	    from == FT_BROADCAST_ID) {
		return FAIL(sh, "usage: ah setid <old 0-253> <new 0-253>");
	}
	if (from == to) {
		OK(sh, "servo already has id %u", to);
		return 0;
	}
	if (servo_ping(from) != 0) {
		return FAIL(sh, "no servo answers at id %u", from);
	}
	if (servo_ping(to) == 0) {
		return FAIL(sh, "id %u is already taken", to);
	}
	uint8_t lock = ft_model_lock_addr(model_of(from));
	int err = servo_write_u8(from, lock, 0);

	if (err) {
		return FAIL(sh, "unlock failed: %s", errstr(err));
	}
	/* The ack may come from the new ID or not at all; check with a ping. */
	(void)servo_write_u8(from, FT_REG_ID, to);
	k_msleep(20);
	if (servo_ping(to) != 0) {
		(void)servo_write_u8(from, lock, 1);
		return FAIL(sh, "servo did not answer at new id %u", to);
	}
	(void)servo_write_u8(to, lock, 1);
	OK(sh, "servo %u is now id %u", from, to);
	return 0;
}

static int cmd_torque(const struct shell *sh, size_t argc, char **argv)
{
	bool on;
	uint8_t id;
	int err;

	if (!parse_bool(argv[1], &on)) {
		return FAIL(sh, "usage: ah torque <on|off> [id]");
	}
	if (argc > 2) {
		if (!parse_id(argv[2], &id)) {
			return FAIL(sh, "bad id");
		}
		err = servo_write_u8(id, FT_REG_TORQUE, on);
	} else {
		err = hand_torque(on);
	}
	if (err) {
		return FAIL(sh, "%s", errstr(err));
	}
	OK(sh, "torque %s", on ? "on" : "off");
	return 0;
}

static int cmd_goto(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t id, blk[6];
	float deg, speed = 7.0f;

	if (!parse_id(argv[1], &id) || !parse_float(argv[2], &deg) ||
	    (argc > 3 && !parse_float(argv[3], &speed))) {
		return FAIL(sh, "usage: ah goto <id> <deg> [speed rad/s]");
	}
	enum ft_model m = model_of(id);

	ft_goal_block(m, deg, speed, blk);
	int err = servo_write(id, FT_REG_GOAL_POS, blk, sizeof(blk));

	if (err) {
		return FAIL(sh, "servo %u: %s", id, errstr(err));
	}
	OK(sh, "servo %u -> %.1f deg", id, (double)deg);
	return 0;
}

static int cmd_move(const struct shell *sh, size_t argc, char **argv)
{
	enum ah_finger f;
	float a1, a2, speed = 7.0f;

	if (!ah_finger_parse(argv[1], &f) || !parse_float(argv[2], &a1) ||
	    !parse_float(argv[3], &a2) || (argc > 4 && !parse_float(argv[4], &speed))) {
		return FAIL(sh, "usage: ah move <index|middle|ring|thumb> <a1> <a2> [speed]");
	}
	int err = hand_move(f, a1, a2, speed);

	if (err) {
		return FAIL(sh, "%s", errstr(err));
	}
	OK(sh, "%s -> %.0f, %.0f", ah_finger_name(f), (double)a1, (double)a2);
	return 0;
}

static int cmd_pose(const struct shell *sh, size_t argc, char **argv)
{
	const struct ah_gesture *g = ah_gesture_find(argv[1]);

	if (!g) {
		return FAIL(sh, "unknown gesture %s (see ah gestures)", argv[1]);
	}
	int err = hand_play(g);

	if (err) {
		return FAIL(sh, "%s", errstr(err));
	}
	OK(sh, "%s", g->name);
	return 0;
}

static int cmd_gestures(const struct shell *sh, size_t argc, char **argv)
{
	for (size_t i = 0; i < ah_gesture_count(); i++) {
		const struct ah_gesture *g = ah_gesture_at(i);

		shell_print(sh, "%-18s %s", g->name, g->description);
	}
	OK(sh, "%u gestures", (unsigned int)ah_gesture_count());
	return 0;
}

static int cmd_demo(const struct shell *sh, size_t argc, char **argv)
{
	long loops = 0;

	if (argc > 1 && !strcmp(argv[1], "stop")) {
		hand_demo_stop();
		OK(sh, "stopping after the current gesture");
		return 0;
	}
	if (argc > 1 && !strcmp(argv[1], "status")) {
		OK(sh, "%s", hand_demo_running() ? "running" : "idle");
		return 0;
	}
	if (argc > 1 && !parse_long(argv[1], 0, 100000, &loops)) {
		return FAIL(sh, "usage: ah demo [loops|stop|status] (0 = forever)");
	}
	if (hand_demo_start((uint32_t)loops)) {
		return FAIL(sh, "demo already running");
	}
	OK(sh, "demo started (%s)", loops ? argv[1] : "until ah demo stop");
	return 0;
}

static int cmd_hands(const struct shell *sh, size_t argc, char **argv)
{
	long n;

	if (argc > 1) {
		if (!parse_long(argv[1], 1, AH_MAX_HANDS, &n)) {
			return FAIL(sh, "1 or 2 hands");
		}
		hand_reset_config((uint8_t)n);
	}
	struct ah_config *c = hand_config();

	for (uint8_t h = 0; h < c->n_hands; h++) {
		const struct ah_hand_cfg *hc = &c->hand[h];

		shell_print(sh, "hand %u: %s, %s, ids %u..%u%s", h, ah_side_name(hc->side),
			    ft_model_name(hc->model), hc->f[0].id[0], hc->f[3].id[1],
			    (c->selected & BIT(h)) ? ", selected" : "");
	}
	OK(sh, "%u hand(s)", c->n_hands);
	return 0;
}

/* ah side <right|left|both>: one hand: set its side; two hands: pick which move. */
static int cmd_side(const struct shell *sh, size_t argc, char **argv)
{
	struct ah_config *c = hand_config();
	enum ah_side s;

	if (argc > 1) {
		hand_lock();
		if (!strcmp(argv[1], "both")) {
			c->selected = BIT(c->n_hands) - 1;
		} else if (ah_side_parse(argv[1], &s)) {
			if (c->n_hands == 1) {
				c->hand[0].side = s;
				c->selected = 1;
			} else {
				c->selected = 0;
				for (uint8_t h = 0; h < c->n_hands; h++) {
					if (c->hand[h].side == s) {
						c->selected |= BIT(h);
					}
				}
			}
		} else {
			hand_unlock();
			return FAIL(sh, "side is right, left or both");
		}
		hand_unlock();
	}
	OK(sh, "%s", c->n_hands == 1 ? ah_side_name(c->hand[0].side)
		     : c->selected == 3 ? "both"
		     : c->selected == 1 ? ah_side_name(c->hand[0].side)
					: ah_side_name(c->hand[1].side));
	return 0;
}

static int cmd_speed(const struct shell *sh, size_t argc, char **argv)
{
	struct ah_config *c = hand_config();
	float scale;

	if (argc > 1) {
		if (!parse_float(argv[1], &scale) || scale <= 0.0f || scale > 10.0f) {
			return FAIL(sh, "scale must be > 0 and <= 10");
		}
		hand_lock();
		for (int h = 0; h < AH_MAX_HANDS; h++) {
			c->hand[h].speed_scale = scale;
		}
		hand_unlock();
	}
	OK(sh, "%.2f", (double)c->hand[0].speed_scale);
	return 0;
}

static bool parse_hand_finger(const struct shell *sh, char **argv, uint8_t *h, enum ah_finger *f)
{
	long v;

	if (!parse_long(argv[1], 0, hand_config()->n_hands - 1, &v) ||
	    !ah_finger_parse(argv[2], f)) {
		return false;
	}
	*h = (uint8_t)v;
	return true;
}

static int cmd_calib_show(const struct shell *sh, size_t argc, char **argv)
{
	struct ah_config *c = hand_config();

	for (uint8_t h = 0; h < c->n_hands; h++) {
		for (int f = 0; f < AH_FINGERS; f++) {
			const struct ah_finger_cfg *fc = &c->hand[h].f[f];

			shell_print(sh, "hand %u %-6s ids %3u %3u middle %6.1f %6.1f invert %u %u", h,
				    ah_finger_name(f), fc->id[0], fc->id[1],
				    (double)fc->middle_deg[0], (double)fc->middle_deg[1],
				    fc->invert[0], fc->invert[1]);
		}
	}
	OK(sh, "calibration");
	return 0;
}

static int cmd_calib_middle(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t h;
	enum ah_finger f;
	float m1, m2;

	if (!parse_hand_finger(sh, argv, &h, &f) || !parse_float(argv[3], &m1) ||
	    !parse_float(argv[4], &m2)) {
		return FAIL(sh, "usage: ah calib middle <hand> <finger> <m1 deg> <m2 deg>");
	}
	hand_lock();
	hand_config()->hand[h].f[f].middle_deg[0] = m1;
	hand_config()->hand[h].f[f].middle_deg[1] = m2;
	hand_unlock();
	OK(sh, "hand %u %s middle %.1f %.1f", h, ah_finger_name(f), (double)m1, (double)m2);
	return 0;
}

static int cmd_calib_invert(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t h;
	enum ah_finger f;
	bool i1, i2;

	if (!parse_hand_finger(sh, argv, &h, &f) || !parse_bool(argv[3], &i1) ||
	    !parse_bool(argv[4], &i2)) {
		return FAIL(sh, "usage: ah calib invert <hand> <finger> <0|1> <0|1>");
	}
	hand_lock();
	hand_config()->hand[h].f[f].invert[0] = i1;
	hand_config()->hand[h].f[f].invert[1] = i2;
	hand_unlock();
	OK(sh, "hand %u %s invert %u %u", h, ah_finger_name(f), i1, i2);
	return 0;
}

static int cmd_calib_ids(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t h;
	enum ah_finger f;
	uint8_t id1, id2;

	if (!parse_hand_finger(sh, argv, &h, &f) || !parse_id(argv[3], &id1) ||
	    !parse_id(argv[4], &id2) || id1 > FT_MAX_ID || id2 > FT_MAX_ID) {
		return FAIL(sh, "usage: ah calib ids <hand> <finger> <id1> <id2>");
	}
	hand_lock();
	hand_config()->hand[h].f[f].id[0] = id1;
	hand_config()->hand[h].f[f].id[1] = id2;
	hand_unlock();
	OK(sh, "hand %u %s ids %u %u", h, ah_finger_name(f), id1, id2);
	return 0;
}

/* Turn torque off, let the user place the fingers, then store the angles. */
static int cmd_calib_capture(const struct shell *sh, size_t argc, char **argv)
{
	long h = 0;
	float deg[AH_FINGERS][2];

	if (argc > 1 && !parse_long(argv[1], 0, hand_config()->n_hands - 1, &h)) {
		return FAIL(sh, "bad hand index");
	}
	int err = hand_read_positions((uint8_t)h, deg);

	if (err) {
		return FAIL(sh, "read failed: %s", errstr(err));
	}
	hand_lock();
	for (int f = 0; f < AH_FINGERS; f++) {
		struct ah_finger_cfg *fc = &hand_config()->hand[h].f[f];

		fc->middle_deg[0] = deg[f][0];
		fc->middle_deg[1] = deg[f][1];
	}
	hand_unlock();
	OK(sh, "captured middle positions of hand %ld (ah save to keep them)", h);
	return 0;
}

static int cmd_save(const struct shell *sh, size_t argc, char **argv)
{
	int err = hand_save();

	if (err) {
		return FAIL(sh, "save failed: %s", errstr(err));
	}
	OK(sh, "saved");
	return 0;
}

static int cmd_reset(const struct shell *sh, size_t argc, char **argv)
{
	hand_reset_config(hand_config()->n_hands);
	OK(sh, "defaults restored (ah save to keep them)");
	return 0;
}

static int cmd_positions(const struct shell *sh, size_t argc, char **argv)
{
	struct ah_config *c = hand_config();

	for (uint8_t h = 0; h < c->n_hands; h++) {
		float deg[AH_FINGERS][2];
		int err = hand_read_positions(h, deg);

		if (err) {
			return FAIL(sh, "hand %u: %s", h, errstr(err));
		}
		for (int f = 0; f < AH_FINGERS; f++) {
			shell_print(sh, "hand %u %-6s %6.1f %6.1f", h, ah_finger_name(f),
				    (double)deg[f][0], (double)deg[f][1]);
		}
	}
	OK(sh, "positions");
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_calib,
	SHELL_CMD_ARG(show, NULL, "Show IDs, middle offsets and inversion", cmd_calib_show, 1, 0),
	SHELL_CMD_ARG(middle, NULL, "<hand> <finger> <m1> <m2>: middle angles (deg)",
		      cmd_calib_middle, 5, 0),
	SHELL_CMD_ARG(invert, NULL, "<hand> <finger> <0|1> <0|1>", cmd_calib_invert, 5, 0),
	SHELL_CMD_ARG(ids, NULL, "<hand> <finger> <id1> <id2>", cmd_calib_ids, 5, 0),
	SHELL_CMD_ARG(capture, NULL, "[hand]: store present angles as middle", cmd_calib_capture,
		      1, 1),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_ah,
	SHELL_CMD_ARG(version, NULL, "Firmware version and settings", cmd_version, 1, 0),
	SHELL_CMD_ARG(xfer, NULL, "<rx_len> <hex>: raw frame passthrough", cmd_xfer, 3, 8),
	SHELL_CMD_ARG(baud, NULL, "[rate]: servo UART baud rate", cmd_baud, 1, 1),
	SHELL_CMD_ARG(timeout, NULL, "[ms]: reply timeout", cmd_timeout, 1, 1),
	SHELL_CMD_ARG(model, NULL, "[SCS0009|STS3215]: servo model", cmd_model, 1, 1),
	SHELL_CMD_ARG(ping, NULL, "<id>", cmd_ping, 2, 0),
	SHELL_CMD_ARG(rxline, NULL, "<id|-> [us]: watch the RX pin (D7) after a ping",
		      cmd_rxline, 2, 1),
	SHELL_CMD_ARG(scan, NULL, "[from] [to]: list answering IDs", cmd_scan, 1, 2),
	SHELL_CMD_ARG(read, NULL, "<id>: position, load, voltage, temperature", cmd_read, 2, 0),
	SHELL_CMD_ARG(setid, NULL, "<old> <new>: change a servo ID", cmd_setid, 3, 0),
	SHELL_CMD_ARG(torque, NULL, "<on|off> [id]", cmd_torque, 2, 1),
	SHELL_CMD_ARG(goto, NULL, "<id> <deg> [speed]: move one servo", cmd_goto, 3, 1),
	SHELL_CMD_ARG(move, NULL, "<finger> <a1> <a2> [speed]: move one finger", cmd_move, 4, 1),
	SHELL_CMD_ARG(pose, NULL, "<gesture>: play a gesture", cmd_pose, 2, 0),
	SHELL_CMD_ARG(gestures, NULL, "List gestures", cmd_gestures, 1, 0),
	SHELL_CMD_ARG(demo, NULL, "[loops|stop|status]: Pollen's demo loop", cmd_demo, 1, 1),
	SHELL_CMD_ARG(hands, NULL, "[1|2]: number of hands on the bus", cmd_hands, 1, 1),
	SHELL_CMD_ARG(side, NULL, "[right|left|both]", cmd_side, 1, 1),
	SHELL_CMD_ARG(speed, NULL, "[scale]: speed multiplier", cmd_speed, 1, 1),
	SHELL_CMD(calib, &sub_calib, "Calibration", NULL),
	SHELL_CMD_ARG(positions, NULL, "Present angle of every servo", cmd_positions, 1, 0),
	SHELL_CMD_ARG(save, NULL, "Keep the configuration in flash", cmd_save, 1, 0),
	SHELL_CMD_ARG(reset, NULL, "Restore default configuration", cmd_reset, 1, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(ah, &sub_ah, "Amazing Hand", NULL);
