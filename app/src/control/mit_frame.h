/*
 * mit_frame.h - CAN frames of the MIT Mini Cheetah controller, plus a float version for CAN FD.
 *
 * command, 8 bytes:  p:16 | v:12 | kp:12 | kd:12 | t_ff:12      (big endian, scaled to the limits)
 * reply,   8 bytes:  id:8 | p:16 | v:12 | t:12 | temperature + 40 deg C : 8 | error code : 8
 *                    the same frame as CubeMars AK actuators in MIT mode
 * command, 20 bytes: float p, v, kp, kd, t_ff                   (CAN FD, little endian)
 * reply,   20 bytes: float p, v, t, vbus; u8 id, mode; u16 faults
 * special, 8 bytes:  FF FF FF FF FF FF FF xx    xx = FC run, FD stop, FE set zero, FB calibrate
 */
#ifndef MIT_FRAME_H_
#define MIT_FRAME_H_

#include <math.h>
#include <string.h>

#include "config/limits.h"
#include "control/joint.h"

#define MIT_COMMAND_LEN      8
#define MIT_REPLY_LEN        8
#define MIT_TEMP_OFFSET      40.0f      /* 0..255 means -40..215 deg C */
#define MIT_FD_LEN           20
#define MIT_SPECIAL_RUN      0xFC
#define MIT_SPECIAL_STOP     0xFD
#define MIT_SPECIAL_ZERO     0xFE
#define MIT_SPECIAL_CAL      0xFB

#define TO_UINT(x, max, bits)                                                                    \
	((uint32_t)((fminf(fmaxf((x), -(max)), (max)) + (max)) *                                 \
		    ((float)((1u << (bits)) - 1u) / (2.0f * (max))) + 0.5f))
#define TO_UINT_POSITIVE(x, max, bits)                                                           \
	((uint32_t)(fminf(fmaxf((x), 0.0f), (max)) * ((float)((1u << (bits)) - 1u) / (max)) + 0.5f))
#define FROM_UINT(u, max, bits)                                                                  \
	((float)(u) * (2.0f * (max) / (float)((1u << (bits)) - 1u)) - (max))
#define FROM_UINT_POSITIVE(u, max, bits) ((float)(u) * ((max) / (float)((1u << (bits)) - 1u)))

static inline bool mit_is_special(const uint8_t b[8])
{
	static const uint8_t ff[7] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

	return memcmp(b, ff, sizeof(ff)) == 0 && b[7] >= MIT_SPECIAL_CAL && b[7] <= MIT_SPECIAL_ZERO;
}

static inline struct mit_command mit_unpack(const uint8_t b[8])
{
	return (struct mit_command){
		.p    = FROM_UINT((b[0] << 8) | b[1], P_MAX_RAD, 16),
		.v    = FROM_UINT((b[2] << 4) | (b[3] >> 4), V_MAX_RADS, 12),
		.kp   = FROM_UINT_POSITIVE(((b[3] & 0xF) << 8) | b[4], KP_MAX, 12),
		.kd   = FROM_UINT_POSITIVE((b[5] << 4) | (b[6] >> 4), KD_MAX, 12),
		.t_ff = FROM_UINT(((b[6] & 0xF) << 8) | b[7], T_MAX_NM, 12),
	};
}

/* error code: 0 = no fault, 1 = motor too hot, the rest from the list in joint.h */
static inline uint8_t mit_error_code(uint32_t faults, float motor_temp_c)
{
#define ERROR_CODE(mask, code)  if (faults & (mask)) { return (code); }
	ERROR_CODE_LIST(ERROR_CODE)
#undef ERROR_CODE
	return motor_temp_c >= MOTOR_TEMP_MAX_C ? ERROR_MOTOR_HOT : 0;
}

static inline void mit_pack_reply(uint8_t b[8], uint8_t id, float pos, float vel, float torque,
				  float temp_c, uint8_t error)
{
	uint32_t p = TO_UINT(pos, P_MAX_RAD, 16);
	uint32_t v = TO_UINT(vel, V_MAX_RADS, 12);
	uint32_t t = TO_UINT(torque, T_MAX_NM, 12);

	b[0] = id;
	b[1] = p >> 8;
	b[2] = p;
	b[3] = v >> 4;
	b[4] = (v << 4) | (t >> 8);
	b[5] = t;
	b[6] = (uint8_t)(fminf(fmaxf(temp_c + MIT_TEMP_OFFSET, 0.0f), 255.0f) + 0.5f);
	b[7] = error;
}

/* CAN FD: plain floats. Returns false for NaN, infinity or gains that are out of range. */
static inline bool mit_unpack_fd(const uint8_t b[20], struct mit_command *cmd)
{
	memcpy(cmd, b, sizeof(*cmd));
	return isfinite(cmd->p) && isfinite(cmd->v) && isfinite(cmd->t_ff) &&
	       cmd->kp >= 0.0f && cmd->kp <= KP_MAX && cmd->kd >= 0.0f && cmd->kd <= KD_MAX;
}

#endif
