/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Amazing Hand kinematics and frame building, independent of Zephyr.
 *
 * Same rules as Pollen Robotics' scripts and the Rust `amazing-hand` crate:
 *   servo angle = middle_deg + (invert ? -angle : angle)
 * and each gesture step is sent as one SYNC WRITE of
 * [goal position, goal time, goal speed] to every servo that moves.
 */

#ifndef AH_HAND_CORE_H
#define AH_HAND_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "feetech.h"
#include "gestures.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AH_MAX_HANDS 2

enum ah_side {
	AH_RIGHT = 0,
	AH_LEFT = 1,
};

struct ah_finger_cfg {
	uint8_t id[2];
	float middle_deg[2]; /* calibration: angle of the "middle" pose */
	bool invert[2];
};

struct ah_hand_cfg {
	enum ah_side side;
	enum ft_model model;
	float speed_scale;
	struct ah_finger_cfg f[AH_FINGERS];
};

struct ah_config {
	uint8_t n_hands;
	uint8_t selected; /* bit mask of hands that gestures drive */
	struct ah_hand_cfg hand[AH_MAX_HANDS];
};

struct ah_move {
	uint8_t hand;
	uint8_t finger;
	float a1;
	float a2;
	float speed; /* rad/s */
};

const char *ah_finger_name(enum ah_finger f);
bool ah_finger_parse(const char *s, enum ah_finger *out);
const char *ah_side_name(enum ah_side s);
bool ah_side_parse(const char *s, enum ah_side *out);

/* IDs first_id .. first_id + 7 in Pollen's order: index, middle, ring, thumb. */
void ah_hand_default(struct ah_hand_cfg *h, enum ah_side side, uint8_t first_id);
/* One right hand on IDs 1..8 (two hands: right 1..8, left 11..18). */
void ah_config_default(struct ah_config *c, uint8_t n_hands);
float ah_servo_deg(const struct ah_finger_cfg *f, int motor, float angle);

/* Build one SYNC WRITE frame for `moves`. Returns frame length or < 0. */
int ah_build_moves(const struct ah_config *c, const struct ah_move *moves, size_t n,
		   uint8_t *out, size_t cap);

/*
 * Build the SYNC WRITE frame for step `step` of gesture `g` on every selected
 * hand. `wait_ms` gets the pause to apply after the step.
 */
int ah_build_step(const struct ah_config *c, const struct ah_gesture *g, size_t step,
		  uint8_t *out, size_t cap, uint16_t *wait_ms);

/* Gesture table access (table generated from shared/gestures.toml). */
size_t ah_gesture_count(void);
const struct ah_gesture *ah_gesture_at(size_t i);
/* Case-insensitive, '-' matches '_'. Returns NULL if unknown. */
const struct ah_gesture *ah_gesture_find(const char *name);
size_t ah_demo_count(void);
const struct ah_demo_entry *ah_demo_at(size_t i);

#ifdef __cplusplus
}
#endif

#endif /* AH_HAND_CORE_H */
