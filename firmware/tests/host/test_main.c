/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Host unit tests for firmware/src/feetech.c and hand_core.c.
 *
 * Expected frames come from the Rust crates (cargo run -p amazing-hand
 * --example dump_frames), so the firmware and the host driver must agree
 * byte for byte.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "feetech.h"
#include "hand_core.h"

static int failures;
static int checks;

#define CHECK(cond)                                                                    \
	do {                                                                           \
		checks++;                                                              \
		if (!(cond)) {                                                         \
			failures++;                                                    \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
		}                                                                      \
	} while (0)

#define CHECK_BYTES(got, got_len, want)                                                \
	do {                                                                           \
		checks++;                                                              \
		if ((size_t)(got_len) != sizeof(want) ||                               \
		    memcmp((got), (want), sizeof(want)) != 0) {                        \
			failures++;                                                    \
			printf("FAIL %s:%d: %s differs (len %d, want %d)\n", __FILE__,  \
			       __LINE__, #want, (int)(got_len), (int)sizeof(want));    \
		}                                                                      \
	} while (0)

static void test_checksum_and_ping(void)
{
	uint8_t out[16];
	/* Ping ID 1: FF FF 01 02 01 FB */
	static const uint8_t want[] = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB};
	int n = ft_encode(1, FT_PING, NULL, 0, out, sizeof(out));

	CHECK_BYTES(out, n, want);
	CHECK(ft_encode(1, FT_PING, NULL, 0, out, 5) == FT_E_BUFFER);
}

static void test_read_write(void)
{
	uint8_t out[32];
	/* Read 2 bytes of present position from ID 1. */
	static const uint8_t rd[] = {0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE};
	int n = ft_encode_read(1, FT_REG_PRESENT_POS, 2, out, sizeof(out));

	CHECK_BYTES(out, n, rd);

	/* Torque on for ID 3. */
	const uint8_t one = 1;
	static const uint8_t wr[] = {0xFF, 0xFF, 0x03, 0x04, 0x03, 0x28, 0x01, 0xCC};

	n = ft_encode_write(3, FT_WRITE, FT_REG_TORQUE, &one, 1, out, sizeof(out));
	CHECK_BYTES(out, n, wr);

	CHECK(ft_expected_reply_len(1, FT_READ, 2) == 8);
	CHECK(ft_expected_reply_len(FT_BROADCAST_ID, FT_WRITE, 0) == 0);
	CHECK(ft_expected_reply_len(FT_BROADCAST_ID, FT_SYNC_WRITE, 0) == 0);
	CHECK(ft_expected_reply_len(FT_BROADCAST_ID, FT_PING, 0) == 6);
}

static void test_decode(void)
{
	struct ft_status st;
	/* Position reply from ID 1 with noise and an extra 0xFF in front. */
	const uint8_t buf[] = {0x00, 0x13, 0xFF, 0xFF, 0xFF, 0x01, 0x04, 0x00, 0x01, 0xFF, 0xFA};
	int n = ft_decode_status(buf, sizeof(buf), &st);

	CHECK(n == (int)sizeof(buf));
	CHECK(st.id == 1);
	CHECK(st.error == 0);
	CHECK(st.n_params == 2);
	CHECK(ft_get_u16(FT_SCS0009, st.params) == 0x01FF);
	CHECK(ft_decode_reply(buf, sizeof(buf), 1, 2, &st) > 0);
	CHECK(ft_decode_reply(buf, sizeof(buf), 2, 2, &st) == FT_E_WRONG_ID);
	CHECK(ft_decode_reply(buf, sizeof(buf), 1, 1, &st) == FT_E_WRONG_PARAMS);

	uint8_t bad[sizeof(buf)];

	memcpy(bad, buf, sizeof(buf));
	bad[sizeof(bad) - 1] ^= 1;
	CHECK(ft_decode_status(bad, sizeof(bad), &st) == FT_E_CHECKSUM);
	CHECK(ft_decode_status(buf, 7, &st) == FT_E_TRUNCATED);
	CHECK(ft_decode_status((const uint8_t *)"\x01\x02", 2, &st) == FT_E_NO_HEADER);
	CHECK(ft_decode_status((const uint8_t *)"\x01\xFF", 2, &st) == FT_E_TRUNCATED);
}

static void test_model_math(void)
{
	CHECK(ft_deg_to_steps(FT_SCS0009, 0) == 511);
	CHECK(ft_deg_to_steps(FT_STS3215, 0) == 2048);
	CHECK(ft_deg_to_steps(FT_SCS0009, 1000) == 1023);
	CHECK(ft_deg_to_steps(FT_SCS0009, -1000) == 0);
	CHECK(ft_deg_to_steps(FT_SCS0009, -35) == 392);
	CHECK(fabsf(ft_steps_to_deg(FT_SCS0009, ft_deg_to_steps(FT_SCS0009, -20)) + 19.92f) < 0.05f);
	CHECK(ft_speed_to_raw(FT_SCS0009, 7.0f) == 1369);
	CHECK(ft_speed_to_raw(FT_SCS0009, -7.0f) == 1369);

	uint8_t b[2];

	ft_put_u16(FT_SCS0009, 0x1234, b);
	CHECK(b[0] == 0x12 && b[1] == 0x34);
	ft_put_u16(FT_STS3215, 0x1234, b);
	CHECK(b[0] == 0x34 && b[1] == 0x12);

	uint8_t blk[6];
	static const uint8_t blk0[] = {0x01, 0xFF, 0, 0, 0, 0};

	ft_goal_block(FT_SCS0009, 0, 0, blk);
	CHECK_BYTES(blk, 6, blk0);

	CHECK(ft_baud_code(1000000) == 0);
	CHECK(ft_baud_code(115200) == 4);
	CHECK(ft_baud_code(12345) == -1);
	CHECK(ft_baud_from_code(6) == 57600);

	enum ft_model m;

	CHECK(ft_model_parse("STS3215", &m) && m == FT_STS3215);
	CHECK(ft_model_parse("scs0009", &m) && m == FT_SCS0009);
	CHECK(!ft_model_parse("xl330", &m));
}

/* `open` on one right hand, IDs 1..8 (from the Rust driver). */
static const uint8_t open_frame[] = {
	0xff, 0xff, 0xfe, 0x3c, 0x83, 0x2a, 0x06, 0x01, 0x01, 0x88, 0x00, 0x00, 0x05, 0x59,
	0x02, 0x02, 0x76, 0x00, 0x00, 0x05, 0x59, 0x03, 0x01, 0x88, 0x00, 0x00, 0x05, 0x59,
	0x04, 0x02, 0x76, 0x00, 0x00, 0x05, 0x59, 0x05, 0x01, 0x88, 0x00, 0x00, 0x05, 0x59,
	0x06, 0x02, 0x76, 0x00, 0x00, 0x05, 0x59, 0x07, 0x01, 0x88, 0x00, 0x00, 0x05, 0x59,
	0x08, 0x02, 0x76, 0x00, 0x00, 0x05, 0x59, 0xfa,
};

/* `spread` on two hands: right on 1..8, left on 11..18 (from the Rust driver). */
static const uint8_t spread_both_frame[] = {
	0xff, 0xff, 0xfe, 0x74, 0x83, 0x2a, 0x06, 0x01, 0x02, 0x0d, 0x00, 0x00, 0x05, 0x59,
	0x02, 0x03, 0x32, 0x00, 0x00, 0x05, 0x59, 0x03, 0x01, 0x92, 0x00, 0x00, 0x05, 0x59,
	0x04, 0x02, 0x6c, 0x00, 0x00, 0x05, 0x59, 0x05, 0x00, 0xcc, 0x00, 0x00, 0x05, 0x59,
	0x06, 0x01, 0xf1, 0x00, 0x00, 0x05, 0x59, 0x07, 0x00, 0xcc, 0x00, 0x00, 0x05, 0x59,
	0x08, 0x01, 0xf1, 0x00, 0x00, 0x05, 0x59, 0x0b, 0x01, 0x32, 0x00, 0x00, 0x05, 0x59,
	0x0c, 0x01, 0xff, 0x00, 0x00, 0x05, 0x59, 0x0d, 0x01, 0x88, 0x00, 0x00, 0x05, 0x59,
	0x0e, 0x02, 0x76, 0x00, 0x00, 0x05, 0x59, 0x0f, 0x01, 0xf1, 0x00, 0x00, 0x05, 0x59,
	0x10, 0x03, 0x32, 0x00, 0x00, 0x05, 0x59, 0x11, 0x01, 0xf1, 0x00, 0x00, 0x05, 0x59,
	0x12, 0x03, 0x32, 0x00, 0x00, 0x05, 0x59, 0x1f,
};

static void test_gestures_match_rust(void)
{
	struct ah_config c;
	uint8_t out[FT_MAX_FRAME];
	uint16_t wait = 99;

	ah_config_default(&c, 1);
	const struct ah_gesture *g = ah_gesture_find("Open");

	CHECK(g != NULL);
	if (g) {
		int n = ah_build_step(&c, g, 0, out, sizeof(out), &wait);

		CHECK_BYTES(out, n, open_frame);
		CHECK(wait == 0);
	}

	ah_config_default(&c, 2);
	g = ah_gesture_find("spread");
	CHECK(g != NULL);
	if (g) {
		int n = ah_build_step(&c, g, 0, out, sizeof(out), &wait);

		CHECK_BYTES(out, n, spread_both_frame);
	}
}

static void test_gesture_table(void)
{
	CHECK(ah_gesture_count() >= 13);
	CHECK(ah_demo_count() == 16);
	CHECK(ah_gesture_find("index-pointing") != NULL);
	CHECK(ah_gesture_find("wave") == NULL);
	for (size_t i = 0; i < ah_gesture_count(); i++) {
		const struct ah_gesture *g = ah_gesture_at(i);

		CHECK(g->n_steps > 0);
		for (size_t s = 0; s < g->n_steps; s++) {
			CHECK(g->right[s].mask != 0 && g->left[s].mask != 0);
		}
	}
	for (size_t i = 0; i < ah_demo_count(); i++) {
		CHECK(ah_demo_at(i)->gesture < ah_gesture_count());
	}

	/* Progressive open moves one finger per step and waits 200 ms. */
	struct ah_config c;
	uint8_t out[FT_MAX_FRAME];
	uint16_t wait = 0;

	ah_config_default(&c, 1);
	const struct ah_gesture *g = ah_gesture_find("open_progressive");
	int n = ah_build_step(&c, g, 0, out, sizeof(out), &wait);

	CHECK(n == 6 + 2 + 2 * 7);
	CHECK(wait == 200);
	CHECK(ah_build_step(&c, g, g->n_steps, out, sizeof(out), &wait) == FT_E_WRONG_PARAMS);
}

static void test_calibration_and_sides(void)
{
	struct ah_config c;
	uint8_t out[FT_MAX_FRAME];

	ah_config_default(&c, 1);
	c.hand[0].f[AH_INDEX].middle_deg[0] = 10.0f;
	c.hand[0].f[AH_INDEX].invert[1] = true;
	CHECK(ah_servo_deg(&c.hand[0].f[AH_INDEX], 0, 5.0f) == 15.0f);
	CHECK(ah_servo_deg(&c.hand[0].f[AH_INDEX], 1, 5.0f) == -5.0f);

	struct ah_move mv = {.hand = 0, .finger = AH_INDEX, .a1 = 0, .a2 = 0, .speed = 7};
	int n = ah_build_moves(&c, &mv, 1, out, sizeof(out));

	CHECK(n == 6 + 2 + 2 * 7);
	/* Servo 1 goal: 10 deg from the middle -> 511 + 34 = 545 = 0x0221. */
	CHECK(out[7] == 1 && out[8] == 0x02 && out[9] == 0x21);

	enum ah_side s;
	enum ah_finger f;

	CHECK(ah_side_parse("LEFT", &s) && s == AH_LEFT);
	CHECK(ah_finger_parse("Thumb", &f) && f == AH_THUMB);
	CHECK(!ah_finger_parse("pinky", &f));

	mv.hand = 1; /* only one hand configured */
	CHECK(ah_build_moves(&c, &mv, 1, out, sizeof(out)) == FT_E_WRONG_PARAMS);
}

static void test_sts_model(void)
{
	struct ah_config c;
	uint8_t out[FT_MAX_FRAME];

	ah_config_default(&c, 1);
	for (int h = 0; h < 1; h++) {
		c.hand[h].model = FT_STS3215;
	}
	struct ah_move mv = {.hand = 0, .finger = AH_THUMB, .a1 = 90, .a2 = -90, .speed = 3};
	int n = ah_build_moves(&c, &mv, 1, out, sizeof(out));

	CHECK(n > 0);
	/* 90 deg on STS3215: 2048 + 1024 = 3072 = 0x0C00, little-endian. */
	CHECK(out[7] == 7 && out[8] == 0x00 && out[9] == 0x0C);
	/* -90 deg: 1024 = 0x0400. */
	CHECK(out[14] == 8 && out[15] == 0x00 && out[16] == 0x04);
}

/* Build one status frame (error 0) into out; returns its length. */
static size_t status_frame(uint8_t id, const uint8_t *params, size_t n, uint8_t *out)
{
	int len = ft_encode(id, FT_PING, params, n, out, FT_MAX_FRAME);

	out[4] = 0; /* error byte */
	out[len - 1] = ft_checksum(&out[2], (size_t)len - 3);
	return (size_t)len;
}

struct sync_seen {
	int ids[4];
	uint16_t raw[4];
};

static void on_sync(void *ctx, size_t index, const struct ft_status *st)
{
	struct sync_seen *seen = ctx;

	seen->ids[index] = st->id;
	seen->raw[index] = ft_get_u16(FT_STS3215, st->params);
}

static void test_sync_read(void)
{
	uint8_t out[32];
	/* Same frame as the Rust crate's test: read 56/2 from servos 1, 2, 3. */
	static const uint8_t want[] = {0xFF, 0xFF, 0xFE, 0x07, 0x82, 0x38,
				       0x02, 0x01, 0x02, 0x03, 0x38};
	static const uint8_t ids[] = {1, 2, 3};
	int n = ft_encode_sync_read(FT_REG_PRESENT_POS, 2, ids, 3, out, sizeof(out));

	CHECK_BYTES(out, n, want);
	CHECK(ft_sync_read_reply_len(3, 2) == 24);
	CHECK(ft_expected_reply_len(FT_BROADCAST_ID, FT_SYNC_READ, 2) == 0);
	CHECK(ft_encode_sync_read(56, 2, ids, 3, out, 10) == FT_E_BUFFER);

	/* Servo 2 is missing: replies from 1 and 3 only. */
	uint8_t rx[64];
	static const uint8_t p1[] = {0x00, 0x08}, p3[] = {0xFF, 0x07};
	size_t len = status_frame(1, p1, 2, rx);

	len += status_frame(3, p3, 2, &rx[len]);
	struct sync_seen seen = {{-1, -1, -1, -1}, {0}};

	CHECK(ft_decode_sync_read(rx, len, ids, 3, 2, on_sync, &seen) == 2);
	CHECK(seen.ids[0] == 1 && seen.raw[0] == 0x0800);
	CHECK(seen.ids[1] == -1);
	CHECK(seen.ids[2] == 3 && seen.raw[2] == 0x07FF);

	/* Out of order and wrong length are rejected. */
	static const uint8_t ids_31[] = {3, 1};

	CHECK(ft_decode_sync_read(rx, len, ids_31, 2, 2, NULL, NULL) == FT_E_WRONG_ID);
	CHECK(ft_decode_sync_read(rx, len, ids, 3, 1, NULL, NULL) == FT_E_WRONG_PARAMS);
	CHECK(ft_decode_sync_read(rx, 0, ids, 3, 2, NULL, NULL) == 0);
}

static void test_signed_values(void)
{
	CHECK(ft_from_sign_magnitude(0x8005, 15) == -5);
	CHECK(ft_from_sign_magnitude(0x0405, 10) == -5);
	CHECK(ft_to_sign_magnitude(-5, 15) == 0x8005);
	CHECK(ft_to_sign_magnitude(-5000, 10) == 0x07FF);
	CHECK(ft_decode_position(FT_STS3215, 0x800A) == -10);
	CHECK(ft_decode_position(FT_SCS0009, 0xFC00 | 511) == 511);
	CHECK(ft_decode_load(FT_SCS0009, 0x0400 | 300) == -300);
	CHECK(ft_steps_to_deg(FT_STS3215, 0x800A) < -180.0f);
	CHECK(ft_model_has_sync_read(FT_STS3215));
	CHECK(!ft_model_has_sync_read(FT_SCS0009));
}

int main(void)
{
	test_checksum_and_ping();
	test_read_write();
	test_decode();
	test_model_math();
	test_gestures_match_rust();
	test_gesture_table();
	test_calibration_and_sides();
	test_sts_model();
	test_sync_read();
	test_signed_values();
	printf("%d checks, %d failures\n", checks, failures);
	return failures ? 1 : 0;
}
