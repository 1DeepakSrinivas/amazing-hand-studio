/* SPDX-License-Identifier: Apache-2.0 */
/* Amazing Hand kinematics and frame building. See hand_core.h. */

#include "hand_core.h"

#include <ctype.h>
#include <string.h>

#include "gestures_table.h"

static const char *const finger_names[AH_FINGERS] = {"index", "middle", "ring", "thumb"};

static bool name_eq(const char *a, const char *b)
{
	for (;; a++, b++) {
		char x = (char)tolower((unsigned char)*a);
		char y = (char)tolower((unsigned char)*b);

		if (x == '-' || x == ' ') {
			x = '_';
		}
		if (y == '-' || y == ' ') {
			y = '_';
		}
		if (x != y) {
			return false;
		}
		if (x == '\0') {
			return true;
		}
	}
}

const char *ah_finger_name(enum ah_finger f)
{
	return f < AH_FINGERS ? finger_names[f] : "?";
}

bool ah_finger_parse(const char *s, enum ah_finger *out)
{
	for (int i = 0; i < AH_FINGERS; i++) {
		if (name_eq(s, finger_names[i])) {
			*out = (enum ah_finger)i;
			return true;
		}
	}
	return false;
}

const char *ah_side_name(enum ah_side s)
{
	return s == AH_LEFT ? "left" : "right";
}

bool ah_side_parse(const char *s, enum ah_side *out)
{
	if (name_eq(s, "right") || name_eq(s, "r")) {
		*out = AH_RIGHT;
		return true;
	}
	if (name_eq(s, "left") || name_eq(s, "l")) {
		*out = AH_LEFT;
		return true;
	}
	return false;
}

void ah_hand_default(struct ah_hand_cfg *h, enum ah_side side, uint8_t first_id)
{
	memset(h, 0, sizeof(*h));
	h->side = side;
	h->model = FT_SCS0009;
	h->speed_scale = 1.0f;
	for (int k = 0; k < AH_FINGERS; k++) {
		h->f[k].id[0] = (uint8_t)(first_id + 2 * k);
		h->f[k].id[1] = (uint8_t)(first_id + 2 * k + 1);
	}
}

void ah_config_default(struct ah_config *c, uint8_t n_hands)
{
	memset(c, 0, sizeof(*c));
	if (n_hands >= 2) {
		c->n_hands = 2;
		ah_hand_default(&c->hand[0], AH_RIGHT, 1);
		ah_hand_default(&c->hand[1], AH_LEFT, 11);
		c->selected = 0x3;
	} else {
		c->n_hands = 1;
		ah_hand_default(&c->hand[0], AH_RIGHT, 1);
		c->selected = 0x1;
	}
}

float ah_servo_deg(const struct ah_finger_cfg *f, int motor, float angle)
{
	return f->middle_deg[motor] + (f->invert[motor] ? -angle : angle);
}

int ah_build_moves(const struct ah_config *c, const struct ah_move *moves, size_t n,
		   uint8_t *out, size_t cap)
{
	uint8_t ids[2 * AH_FINGERS * AH_MAX_HANDS];
	uint8_t data[sizeof(ids) * 6];
	size_t k = 0;

	if (n == 0) {
		return 0;
	}
	if (n * 2 > sizeof(ids)) {
		return FT_E_TOO_LONG;
	}
	for (size_t i = 0; i < n; i++) {
		const struct ah_move *mv = &moves[i];

		if (mv->hand >= c->n_hands || mv->finger >= AH_FINGERS) {
			return FT_E_WRONG_PARAMS;
		}
		const struct ah_hand_cfg *h = &c->hand[mv->hand];
		const struct ah_finger_cfg *f = &h->f[mv->finger];
		float speed = mv->speed * h->speed_scale;
		const float angle[2] = {mv->a1, mv->a2};

		for (int m = 0; m < 2; m++) {
			ids[k] = f->id[m];
			ft_goal_block(h->model, ah_servo_deg(f, m, angle[m]), speed, &data[k * 6]);
			k++;
		}
	}
	return ft_encode_sync_write(FT_REG_GOAL_POS, 6, ids, k, data, out, cap);
}

int ah_build_step(const struct ah_config *c, const struct ah_gesture *g, size_t step,
		  uint8_t *out, size_t cap, uint16_t *wait_ms)
{
	struct ah_move moves[AH_FINGERS * AH_MAX_HANDS];
	size_t n = 0;
	uint16_t wait = 0;

	if (step >= g->n_steps) {
		return FT_E_WRONG_PARAMS;
	}
	for (uint8_t h = 0; h < c->n_hands; h++) {
		if (!(c->selected & (1u << h))) {
			continue;
		}
		const struct ah_step *s =
			c->hand[h].side == AH_LEFT ? &g->left[step] : &g->right[step];

		if (s->wait_ms > wait) {
			wait = s->wait_ms;
		}
		for (uint8_t f = 0; f < AH_FINGERS; f++) {
			if (!(s->mask & (1u << f))) {
				continue;
			}
			moves[n++] = (struct ah_move){
				.hand = h,
				.finger = f,
				.a1 = s->t[f].m1_ddeg / 10.0f,
				.a2 = s->t[f].m2_ddeg / 10.0f,
				.speed = s->t[f].speed_crad / 100.0f,
			};
		}
	}
	if (wait_ms) {
		*wait_ms = wait;
	}
	return ah_build_moves(c, moves, n, out, cap);
}

size_t ah_gesture_count(void)
{
	return AH_GESTURE_COUNT;
}

const struct ah_gesture *ah_gesture_at(size_t i)
{
	return i < AH_GESTURE_COUNT ? &ah_gestures[i] : NULL;
}

const struct ah_gesture *ah_gesture_find(const char *name)
{
	for (size_t i = 0; i < AH_GESTURE_COUNT; i++) {
		if (name_eq(name, ah_gestures[i].name)) {
			return &ah_gestures[i];
		}
	}
	return NULL;
}

size_t ah_demo_count(void)
{
	return AH_DEMO_COUNT;
}

const struct ah_demo_entry *ah_demo_at(size_t i)
{
	return i < AH_DEMO_COUNT ? &ah_demo[i] : NULL;
}
