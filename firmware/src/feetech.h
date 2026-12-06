/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Feetech SCS/STS serial bus protocol: frame encoding and decoding.
 *
 * Pure C99 with no Zephyr dependency, so it is unit tested on the host
 * (firmware/tests/host). It mirrors the Rust `feetech` crate.
 *
 * Request: FF FF ID LEN INSTR PARAMS... CHK
 * Reply:   FF FF ID LEN ERROR PARAMS... CHK
 * LEN = number of params + 2, CHK = ~(ID + LEN + INSTR/ERROR + PARAMS).
 */

#ifndef AH_FEETECH_H
#define AH_FEETECH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FT_BROADCAST_ID 0xFE
#define FT_MAX_ID 253
#define FT_MIN_FRAME 6
#define FT_MAX_FRAME 259

enum ft_inst {
	FT_PING = 0x01,
	FT_READ = 0x02,
	FT_WRITE = 0x03,
	FT_REG_WRITE = 0x04,
	FT_ACTION = 0x05,
	FT_SYNC_WRITE = 0x83,
};

/* Register addresses shared by the SCS0009 and STS3215 memory maps. */
enum ft_reg {
	FT_REG_FW_MAJOR = 0,
	FT_REG_FW_MINOR = 1,
	FT_REG_MODEL = 3,
	FT_REG_ID = 5,
	FT_REG_BAUD = 6,
	FT_REG_MIN_ANGLE = 9,
	FT_REG_MAX_ANGLE = 11,
	FT_REG_TORQUE = 40,
	FT_REG_ACC = 41,
	FT_REG_GOAL_POS = 42,
	FT_REG_GOAL_TIME = 44,
	FT_REG_GOAL_SPEED = 46,
	FT_REG_PRESENT_POS = 56,
	FT_REG_PRESENT_SPEED = 58,
	FT_REG_PRESENT_LOAD = 60,
	FT_REG_VOLTAGE = 62,
	FT_REG_TEMPERATURE = 63,
	FT_REG_HW_ERROR = 65,
	FT_REG_MOVING = 66,
	FT_REG_CURRENT = 69,
};

/* Negative return codes. */
enum ft_err {
	FT_E_BUFFER = -1,   /* output buffer too small */
	FT_E_TOO_LONG = -2, /* more than 253 params */
	FT_E_NO_HEADER = -3,
	FT_E_TRUNCATED = -4,
	FT_E_BAD_LENGTH = -5,
	FT_E_CHECKSUM = -6,
	FT_E_WRONG_ID = -7,
	FT_E_WRONG_PARAMS = -8,
};

enum ft_model {
	FT_SCS0009 = 0, /* original Amazing Hand: 1024 steps / 300 deg, big-endian */
	FT_STS3215 = 1, /* enhanced build: 4096 steps / 360 deg, little-endian */
};

struct ft_status {
	uint8_t id;
	uint8_t error;
	const uint8_t *params;
	size_t n_params;
};

const char *ft_strerror(int err);

/* Checksum over bytes from ID to the last param (no header, no checksum). */
uint8_t ft_checksum(const uint8_t *body, size_t len);

/* All encoders return the frame length, or a negative ft_err. */
int ft_encode(uint8_t id, uint8_t inst, const uint8_t *params, size_t n_params,
	      uint8_t *out, size_t cap);
int ft_encode_read(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out, size_t cap);
int ft_encode_write(uint8_t id, uint8_t inst, uint8_t addr, const uint8_t *data,
		    size_t n, uint8_t *out, size_t cap);
int ft_encode_sync_write(uint8_t addr, uint8_t block_len, const uint8_t *ids,
			 size_t n_ids, const uint8_t *data, uint8_t *out, size_t cap);

/* Length of the status reply to expect (0 when none is sent). */
size_t ft_expected_reply_len(uint8_t id, uint8_t inst, uint8_t read_len);

/*
 * Find and check one status frame in `buf`, skipping leading noise.
 * Returns the number of bytes consumed, or a negative ft_err.
 */
int ft_decode_status(const uint8_t *buf, size_t len, struct ft_status *st);

/* Decode a reply and check its ID and parameter count. */
int ft_decode_reply(const uint8_t *buf, size_t len, uint8_t id, size_t n_params,
		    struct ft_status *st);

/* Servo model helpers. */
const char *ft_model_name(enum ft_model m);
bool ft_model_parse(const char *s, enum ft_model *out);
uint16_t ft_model_resolution(enum ft_model m);
float ft_model_range_deg(enum ft_model m);
uint16_t ft_model_center(enum ft_model m);
uint8_t ft_model_lock_addr(enum ft_model m);
uint16_t ft_deg_to_steps(enum ft_model m, float deg);
float ft_steps_to_deg(enum ft_model m, uint16_t steps);
uint16_t ft_speed_to_raw(enum ft_model m, float rad_per_s);
void ft_put_u16(enum ft_model m, uint16_t v, uint8_t out[2]);
uint16_t ft_get_u16(enum ft_model m, const uint8_t in[2]);
/* [goal position, goal time = 0, goal speed], 6 bytes at FT_REG_GOAL_POS. */
void ft_goal_block(enum ft_model m, float deg, float speed_rad_s, uint8_t out[6]);

/* Feetech baud-rate register codes (0 = 1 Mbaud ... 7 = 38400). */
int ft_baud_code(uint32_t baud);
uint32_t ft_baud_from_code(uint8_t code);

#ifdef __cplusplus
}
#endif

#endif /* AH_FEETECH_H */
