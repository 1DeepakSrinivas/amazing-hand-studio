/* SPDX-License-Identifier: Apache-2.0 */
/* Hand state on the board. See hand.h. */

#include "hand.h"

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#if defined(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif

#include "servo_bus.h"

LOG_MODULE_REGISTER(hand, CONFIG_AHAND_LOG_LEVEL);

/* Pause after each frame, like the host driver (STEP_SETTLE). */
#define STEP_SETTLE_MS 5
#define CONFIG_MAGIC 0x41480001u /* "AH" + layout version 1 */

static struct ah_config cfg;
static K_MUTEX_DEFINE(cfg_lock);

static atomic_t demo_stop;
static atomic_t demo_busy;
static uint32_t demo_loops;
K_THREAD_STACK_DEFINE(demo_stack, 2048);
static struct k_thread demo_thread;
static K_SEM_DEFINE(demo_go, 0, 1);

struct ah_config *hand_config(void)
{
	return &cfg;
}

void hand_lock(void)
{
	k_mutex_lock(&cfg_lock, K_FOREVER);
}

void hand_unlock(void)
{
	k_mutex_unlock(&cfg_lock);
}

int hand_move(enum ah_finger finger, float a1, float a2, float speed)
{
	struct ah_move moves[AH_MAX_HANDS];
	uint8_t frame[FT_MAX_FRAME];
	size_t n = 0;

	hand_lock();
	for (uint8_t h = 0; h < cfg.n_hands; h++) {
		if (cfg.selected & BIT(h)) {
			moves[n++] = (struct ah_move){h, (uint8_t)finger, a1, a2, speed};
		}
	}
	int len = ah_build_moves(&cfg, moves, n, frame, sizeof(frame));

	hand_unlock();
	if (len <= 0) {
		return len < 0 ? -EINVAL : 0;
	}
	int r = servo_send(frame, (size_t)len);

	k_msleep(STEP_SETTLE_MS);
	return r;
}

static int play(const struct ah_gesture *g, bool honour_stop)
{
	uint8_t frame[FT_MAX_FRAME];

	for (size_t s = 0; s < g->n_steps; s++) {
		uint16_t wait = 0;

		if (honour_stop && atomic_get(&demo_stop)) {
			return -ECANCELED;
		}
		hand_lock();
		int len = ah_build_step(&cfg, g, s, frame, sizeof(frame), &wait);

		hand_unlock();
		if (len < 0) {
			return -EINVAL;
		}
		if (len > 0) {
			int r = servo_send(frame, (size_t)len);

			if (r) {
				return r;
			}
		}
		k_msleep(STEP_SETTLE_MS + wait);
	}
	return 0;
}

int hand_play(const struct ah_gesture *g)
{
	if (atomic_get(&demo_busy)) {
		return -EBUSY;
	}
	return play(g, false);
}

int hand_torque(bool on)
{
	uint8_t ids[2 * AH_FINGERS * AH_MAX_HANDS];
	uint8_t data[sizeof(ids)];
	uint8_t frame[FT_MAX_FRAME];
	size_t n = 0;

	hand_lock();
	for (uint8_t h = 0; h < cfg.n_hands; h++) {
		if (!(cfg.selected & BIT(h))) {
			continue;
		}
		for (int f = 0; f < AH_FINGERS; f++) {
			for (int m = 0; m < 2; m++) {
				ids[n] = cfg.hand[h].f[f].id[m];
				data[n++] = on ? 1 : 0;
			}
		}
	}
	hand_unlock();
	int len = ft_encode_sync_write(FT_REG_TORQUE, 1, ids, n, data, frame, sizeof(frame));

	return len < 0 ? -EINVAL : servo_send(frame, (size_t)len);
}

int hand_read_positions(uint8_t h, float deg[AH_FINGERS][2])
{
	struct ah_hand_cfg hc;

	hand_lock();
	if (h >= cfg.n_hands) {
		hand_unlock();
		return -EINVAL;
	}
	hc = cfg.hand[h];
	hand_unlock();

	/* STS3215: one SYNC_READ for the whole hand; read singly what it missed. */
	uint8_t ids[AH_FINGERS * 2];
	uint8_t raw[AH_FINGERS * 2][2];
	uint8_t answered[AH_FINGERS * 2] = {0};

	for (int f = 0; f < AH_FINGERS; f++) {
		ids[2 * f] = hc.f[f].id[0];
		ids[2 * f + 1] = hc.f[f].id[1];
	}
	if (ft_model_has_sync_read(hc.model)) {
		(void)servo_sync_read(FT_REG_PRESENT_POS, 2, ids, ARRAY_SIZE(ids), &raw[0][0],
				      answered);
	}
	for (size_t i = 0; i < ARRAY_SIZE(ids); i++) {
		if (!answered[i]) {
			int r = servo_read(ids[i], FT_REG_PRESENT_POS, 2, raw[i], NULL);

			if (r) {
				return r;
			}
		}
		deg[i / 2][i % 2] = ft_steps_to_deg(hc.model, ft_get_u16(hc.model, raw[i]));
	}
	return 0;
}

static void demo_entry(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	for (;;) {
		k_sem_take(&demo_go, K_FOREVER);
		uint32_t done = 0;

		LOG_INF("demo started");
		while (!atomic_get(&demo_stop) && (demo_loops == 0 || done < demo_loops)) {
			for (size_t i = 0; i < ah_demo_count() && !atomic_get(&demo_stop); i++) {
				const struct ah_demo_entry *e = ah_demo_at(i);
				const struct ah_gesture *g = ah_gesture_at(e->gesture);

				if (play(g, true) == 0) {
					k_msleep(e->hold_ms);
				}
			}
			done++;
		}
		LOG_INF("demo stopped after %u loop(s)", done);
		atomic_set(&demo_busy, 0);
	}
}

int hand_demo_start(uint32_t loops)
{
	if (!atomic_cas(&demo_busy, 0, 1)) {
		return -EBUSY;
	}
	demo_loops = loops;
	atomic_set(&demo_stop, 0);
	k_sem_give(&demo_go);
	return 0;
}

void hand_demo_stop(void)
{
	atomic_set(&demo_stop, 1);
}

bool hand_demo_running(void)
{
	return atomic_get(&demo_busy) != 0;
}

void hand_reset_config(uint8_t n_hands)
{
	hand_lock();
	ah_config_default(&cfg, n_hands);
	if (IS_ENABLED(CONFIG_AHAND_DEFAULT_MODEL_STS3215)) {
		for (int h = 0; h < AH_MAX_HANDS; h++) {
			cfg.hand[h].model = FT_STS3215;
		}
	}
	if (n_hands < 2 && IS_ENABLED(CONFIG_AHAND_DEFAULT_SIDE_LEFT)) {
		cfg.hand[0].side = AH_LEFT;
	}
	hand_unlock();
}

#if defined(CONFIG_SETTINGS)
struct stored_config {
	uint32_t magic;
	struct ah_config cfg;
};

static int settings_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg)
{
	struct stored_config sc;

	if (strcmp(name, "cfg") != 0) {
		return -ENOENT;
	}
	if (len != sizeof(sc)) {
		LOG_WRN("stored config has another layout, using defaults");
		return 0;
	}
	if (read_cb(cb_arg, &sc, sizeof(sc)) != sizeof(sc) || sc.magic != CONFIG_MAGIC ||
	    sc.cfg.n_hands < 1 || sc.cfg.n_hands > AH_MAX_HANDS) {
		LOG_WRN("stored config ignored");
		return 0;
	}
	hand_lock();
	cfg = sc.cfg;
	hand_unlock();
	LOG_INF("loaded saved config (%u hand(s))", cfg.n_hands);
	return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(ahand, "ahand", NULL, settings_set, NULL, NULL);

int hand_save(void)
{
	struct stored_config sc = {.magic = CONFIG_MAGIC};

	hand_lock();
	sc.cfg = cfg;
	hand_unlock();
	return settings_save_one("ahand/cfg", &sc, sizeof(sc));
}
#else
int hand_save(void)
{
	return -ENOTSUP;
}
#endif

int hand_init(void)
{
	hand_reset_config(CONFIG_AHAND_HANDS);
#if defined(CONFIG_SETTINGS)
	int err = settings_subsys_init();

	if (err) {
		LOG_WRN("settings unavailable (%d), config will not persist", err);
	} else {
		settings_load_subtree("ahand");
	}
#endif
	k_thread_create(&demo_thread, demo_stack, K_THREAD_STACK_SIZEOF(demo_stack), demo_entry,
			NULL, NULL, NULL, K_PRIO_PREEMPT(8), 0, K_NO_WAIT);
	k_thread_name_set(&demo_thread, "ahand_demo");
	return 0;
}
