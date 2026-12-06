/* SPDX-License-Identifier: Apache-2.0 */
/* Hand state on the board: configuration, gestures, demo loop, persistence. */

#ifndef AH_HAND_H
#define AH_HAND_H

#include <stdbool.h>
#include <stdint.h>

#include "hand_core.h"

int hand_init(void);

/* The live configuration. Take the lock around changes. */
struct ah_config *hand_config(void);
void hand_lock(void);
void hand_unlock(void);

int hand_move(enum ah_finger finger, float a1, float a2, float speed);
int hand_play(const struct ah_gesture *g);
int hand_torque(bool on);
/* Read the present angle of every servo of hand `h` into deg[finger][motor]. */
int hand_read_positions(uint8_t h, float deg[AH_FINGERS][2]);

/* Demo loop in its own thread. loops = 0 runs until stopped. */
int hand_demo_start(uint32_t loops);
void hand_demo_stop(void);
bool hand_demo_running(void);

/* Save or reload the configuration in flash (no-op without settings). */
int hand_save(void);
void hand_reset_config(uint8_t n_hands);

#endif /* AH_HAND_H */
