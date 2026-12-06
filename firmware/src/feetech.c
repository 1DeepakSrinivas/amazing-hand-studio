/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Feetech SCS/STS protocol. See feetech.h.
 * Pure C99, host-testable. Mirrors crates/feetech in Rust.
 */

#include "feetech.h"

#include <ctype.h>
#include <string.h>

#define PI_F 3.14159265358979f

const char *ft_strerror(int err)
{
	switch (err) {
	case FT_E_BUFFER: return "buffer too small";
	case FT_E_TOO_LONG: return "too many parameters";
	case FT_E_NO_HEADER: return "no FF FF header";
	case FT_E_TRUNCATED: return "truncated reply";
	case FT_E_BAD_LENGTH: return "bad length byte";
	case FT_E_CHECKSUM: return "checksum mismatch";
	case FT_E_WRONG_ID: return "reply from another ID";
	case FT_E_WRONG_PARAMS: return "unexpected reply length";
	default: return err >= 0 ? "ok" : "unknown error";
	}
}

uint8_t ft_checksum(const uint8_t *body, size_t len)
{
	uint8_t sum = 0;

	for (size_t i = 0; i < len; i++) {
		sum = (uint8_t)(sum + body[i]);
	}
	return (uint8_t)~sum;
}

int ft_encode(uint8_t id, uint8_t inst, const uint8_t *params, size_t n_params,
	      uint8_t *out, size_t cap)
{
	if (n_params > 253) {
		return FT_E_TOO_LONG;
	}
	size_t total = n_params + 6;

	if (cap < total) {
		return FT_E_BUFFER;
	}
	out[0] = 0xFF;
	out[1] = 0xFF;
	out[2] = id;
	out[3] = (uint8_t)(n_params + 2);
	out[4] = inst;
	if (n_params) {
		memcpy(&out[5], params, n_params);
	}
	out[total - 1] = ft_checksum(&out[2], total - 3);
	return (int)total;
}

int ft_encode_read(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out, size_t cap)
{
	const uint8_t p[2] = {addr, len};

	return ft_encode(id, FT_READ, p, sizeof(p), out, cap);
}

int ft_encode_write(uint8_t id, uint8_t inst, uint8_t addr, const uint8_t *data,
		    size_t n, uint8_t *out, size_t cap)
{
	if (n > 252) {
		return FT_E_TOO_LONG;
	}
	size_t total = n + 7;

	if (cap < total) {
		return FT_E_BUFFER;
	}
	/* Build in place: params = addr, data. */
	out[5] = addr;
	if (n) {
		memmove(&out[6], data, n);
	}
	out[0] = 0xFF;
	out[1] = 0xFF;
	out[2] = id;
	out[3] = (uint8_t)(n + 3);
	out[4] = inst;
	out[total - 1] = ft_checksum(&out[2], total - 3);
	return (int)total;
}

int ft_encode_sync_write(uint8_t addr, uint8_t block_len, const uint8_t *ids,
			 size_t n_ids, const uint8_t *data, uint8_t *out, size_t cap)
{
	size_t n_params = 2 + n_ids * ((size_t)block_len + 1);

	if (n_params > 253) {
		return FT_E_TOO_LONG;
	}
	size_t total = n_params + 6;

	if (cap < total) {
		return FT_E_BUFFER;
	}
	out[0] = 0xFF;
	out[1] = 0xFF;
	out[2] = FT_BROADCAST_ID;
	out[3] = (uint8_t)(n_params + 2);
	out[4] = FT_SYNC_WRITE;
	out[5] = addr;
	out[6] = block_len;
	uint8_t *p = &out[7];

	for (size_t i = 0; i < n_ids; i++) {
		*p++ = ids[i];
		memcpy(p, &data[i * block_len], block_len);
		p += block_len;
	}
	out[total - 1] = ft_checksum(&out[2], total - 3);
	return (int)total;
}

size_t ft_expected_reply_len(uint8_t id, uint8_t inst, uint8_t read_len)
{
	if (inst == FT_SYNC_WRITE) {
		return 0;
	}
	if (inst == FT_PING) {
		return FT_MIN_FRAME;
	}
	if (id == FT_BROADCAST_ID) {
		return 0;
	}
	if (inst == FT_READ) {
		return FT_MIN_FRAME + read_len;
	}
	return FT_MIN_FRAME;
}

int ft_decode_status(const uint8_t *buf, size_t len, struct ft_status *st)
{
	size_t start = 0;
	bool found = false;

	for (; start + 1 < len; start++) {
		if (buf[start] == 0xFF && buf[start + 1] == 0xFF) {
			found = true;
			break;
		}
	}
	if (!found) {
		return (len && buf[len - 1] == 0xFF) ? FT_E_TRUNCATED : FT_E_NO_HEADER;
	}
	/* A run of 0xFF bytes may precede the real header. */
	size_t s = start;

	while (s + 2 < len && buf[s + 2] == 0xFF) {
		s++;
	}
	const uint8_t *f = &buf[s];
	size_t avail = len - s;

	if (avail < 4) {
		return FT_E_TRUNCATED;
	}
	uint8_t flen = f[3];

	if (flen < 2) {
		return FT_E_BAD_LENGTH;
	}
	size_t total = 4 + (size_t)flen;

	if (avail < total) {
		return FT_E_TRUNCATED;
	}
	if (ft_checksum(&f[2], total - 3) != f[total - 1]) {
		return FT_E_CHECKSUM;
	}
	st->id = f[2];
	st->error = f[4];
	st->params = &f[5];
	st->n_params = total - 6;
	return (int)(s + total);
}

int ft_decode_reply(const uint8_t *buf, size_t len, uint8_t id, size_t n_params,
		    struct ft_status *st)
{
	int r = ft_decode_status(buf, len, st);

	if (r < 0) {
		return r;
	}
	if (id != FT_BROADCAST_ID && st->id != id) {
		return FT_E_WRONG_ID;
	}
	if (st->n_params != n_params) {
		return FT_E_WRONG_PARAMS;
	}
	return r;
}

const char *ft_model_name(enum ft_model m)
{
	return m == FT_STS3215 ? "STS3215" : "SCS0009";
}

static bool str_ieq(const char *a, const char *b)
{
	while (*a && *b) {
		if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) {
			return false;
		}
		a++;
		b++;
	}
	return *a == *b;
}

bool ft_model_parse(const char *s, enum ft_model *out)
{
	if (str_ieq(s, "scs0009") || str_ieq(s, "scs")) {
		*out = FT_SCS0009;
		return true;
	}
	if (str_ieq(s, "sts3215") || str_ieq(s, "sts")) {
		*out = FT_STS3215;
		return true;
	}
	return false;
}

uint16_t ft_model_resolution(enum ft_model m)
{
	return m == FT_STS3215 ? 4096 : 1024;
}

float ft_model_range_deg(enum ft_model m)
{
	return m == FT_STS3215 ? 360.0f : 300.0f;
}

uint16_t ft_model_center(enum ft_model m)
{
	return m == FT_STS3215 ? 2048 : 511;
}

uint8_t ft_model_lock_addr(enum ft_model m)
{
	return m == FT_STS3215 ? 55 : 48;
}

static float deg_per_step(enum ft_model m)
{
	return ft_model_range_deg(m) / (float)ft_model_resolution(m);
}

/* Same rounding as the Rust crate: add 0.5 and truncate (inputs are >= 0). */
static uint32_t round_pos(float x)
{
	return (uint32_t)(x + 0.5f);
}

uint16_t ft_deg_to_steps(enum ft_model m, float deg)
{
	float raw = (float)ft_model_center(m) + deg / deg_per_step(m);
	float max = (float)(ft_model_resolution(m) - 1);

	if (raw < 0.0f) {
		raw = 0.0f;
	}
	if (raw > max) {
		raw = max;
	}
	return (uint16_t)round_pos(raw);
}

float ft_steps_to_deg(enum ft_model m, uint16_t steps)
{
	steps &= (m == FT_STS3215) ? 0x7FFF : 0x3FF;
	return ((float)steps - (float)ft_model_center(m)) * deg_per_step(m);
}

uint16_t ft_speed_to_raw(enum ft_model m, float rad_per_s)
{
	float steps_per_rad = (float)ft_model_resolution(m) /
			      (ft_model_range_deg(m) * PI_F / 180.0f);
	float raw = (rad_per_s < 0 ? -rad_per_s : rad_per_s) * steps_per_rad;

	if (raw > 32767.0f) {
		raw = 32767.0f;
	}
	return (uint16_t)round_pos(raw);
}

void ft_put_u16(enum ft_model m, uint16_t v, uint8_t out[2])
{
	if (m == FT_SCS0009) {
		out[0] = (uint8_t)(v >> 8);
		out[1] = (uint8_t)v;
	} else {
		out[0] = (uint8_t)v;
		out[1] = (uint8_t)(v >> 8);
	}
}

uint16_t ft_get_u16(enum ft_model m, const uint8_t in[2])
{
	if (m == FT_SCS0009) {
		return (uint16_t)((in[0] << 8) | in[1]);
	}
	return (uint16_t)((in[1] << 8) | in[0]);
}

void ft_goal_block(enum ft_model m, float deg, float speed_rad_s, uint8_t out[6])
{
	ft_put_u16(m, ft_deg_to_steps(m, deg), &out[0]);
	ft_put_u16(m, 0, &out[2]);
	ft_put_u16(m, ft_speed_to_raw(m, speed_rad_s), &out[4]);
}

static const uint32_t baud_table[] = {
	1000000, 500000, 250000, 128000, 115200, 76800,
	57600, 38400, 19200, 14400, 9600, 4800,
};

int ft_baud_code(uint32_t baud)
{
	for (size_t i = 0; i < sizeof(baud_table) / sizeof(baud_table[0]); i++) {
		if (baud_table[i] == baud) {
			return (int)i;
		}
	}
	return -1;
}

uint32_t ft_baud_from_code(uint8_t code)
{
	return code < sizeof(baud_table) / sizeof(baud_table[0]) ? baud_table[code] : 0;
}
