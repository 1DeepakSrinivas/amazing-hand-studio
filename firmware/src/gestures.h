/* SPDX-License-Identifier: Apache-2.0 */
/* Gesture table types. The data lives in the generated gestures_table.h. */

#ifndef AH_GESTURES_H
#define AH_GESTURES_H

#include <stdint.h>

enum ah_finger {
	AH_INDEX = 0,
	AH_MIDDLE = 1,
	AH_RING = 2,
	AH_THUMB = 3,
	AH_FINGERS = 4,
};

/* One finger target: angles in tenths of a degree, speed in 0.01 rad/s. */
struct ah_target {
	int16_t m1_ddeg;
	int16_t m2_ddeg;
	uint16_t speed_crad;
};

struct ah_step {
	uint8_t mask; /* bit n set: finger n moves in this step */
	uint16_t wait_ms;
	struct ah_target t[AH_FINGERS];
};

struct ah_gesture {
	const char *name;
	const char *description;
	const struct ah_step *right;
	const struct ah_step *left;
	uint8_t n_steps;
};

struct ah_demo_entry {
	uint8_t gesture; /* index into the gesture table */
	uint16_t hold_ms;
};

#endif /* AH_GESTURES_H */
