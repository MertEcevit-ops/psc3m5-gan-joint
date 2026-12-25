/*
 * foc_macros.h - the motor maths, one macro per formula. No hardware, no state.
 * Amplitude-invariant transforms: a phase current of 10 A peak is a dq vector of length 10.
 */
#ifndef FOC_MACROS_H_
#define FOC_MACROS_H_

#include <math.h>
#include <stdint.h>

#define PI_F                 3.14159265f
#define SQRT3_F              1.73205081f
#define INV_SQRT3_F          0.57735027f

#define MIN2(a, b)           ((a) < (b) ? (a) : (b))
#define MAX2(a, b)           ((a) > (b) ? (a) : (b))
#define MIN3(a, b, c)        MIN2(MIN2(a, b), c)
#define MAX3(a, b, c)        MAX2(MAX2(a, b), c)
#define MEDIAN3(a, b, c)     MAX2(MIN2(a, b), MIN2(MAX2(a, b), c))
#undef CLAMP   /* Zephyr has its own, for integers */
#define CLAMP(x, lo, hi)     ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
/* 1 below `from`, 0 above `to`, straight line in between */
#define FADE_OUT(x, from, to) CLAMP(((to) - (x)) / ((to) - (from)), 0.0f, 1.0f)

/* angle into [-pi, pi]; only for values that are at most a few turns off */
#define WRAP_PI(x)           ((x) - TWO_PI * floorf((x) / TWO_PI + 0.5f))

/* sin and cos together, error < 2e-6. Quarter-turn reduction, then short polynomials. */
#define SINCOS(angle, s, c)                                                                      \
	do {                                                                                     \
		float q_ = floorf((angle) * (2.0f / PI_F) + 0.5f);                               \
		float r_ = ((angle) - q_ * 1.57079625f) - q_ * 7.54978942e-8f;                   \
		float r2_ = r_ * r_;                                                             \
		float s_ = r_ + r_ * r2_ * (-1.6666654611e-1f +                                  \
				 r2_ * (8.3321608736e-3f - r2_ * 1.9515295891e-4f));             \
		float c_ = 1.0f - 0.5f * r2_ + r2_ * r2_ * (4.166664568298827e-2f +              \
				 r2_ * (-1.388731625493765e-3f + r2_ * 2.443315711809948e-5f));  \
		int32_t k_ = (int32_t)q_ & 3;                                                    \
		(s) = (k_ == 0) ? s_ : (k_ == 1) ? c_ : (k_ == 2) ? -s_ : -c_;                   \
		(c) = (k_ == 0) ? c_ : (k_ == 1) ? -s_ : (k_ == 2) ? -c_ : s_;                   \
	} while (0)

/* three phases -> two axes, fixed to the stator */
#define CLARKE(iu, iv, iw, al, be)                                                               \
	do {                                                                                     \
		(al) = (2.0f * (iu) - (iv) - (iw)) * (1.0f / 3.0f);                              \
		(be) = ((iv) - (iw)) * INV_SQRT3_F;                                              \
	} while (0)

/* stator axes -> rotor axes (d = magnet direction, q = torque) */
#define PARK(al, be, s, c, d, q)                                                                 \
	do {                                                                                     \
		(d) = (c) * (al) + (s) * (be);                                                   \
		(q) = (c) * (be) - (s) * (al);                                                   \
	} while (0)

#define INVERSE_PARK(d, q, s, c, al, be)                                                         \
	do {                                                                                     \
		(al) = (c) * (d) - (s) * (q);                                                    \
		(be) = (s) * (d) + (c) * (q);                                                    \
	} while (0)

#define INVERSE_CLARKE(al, be, u, v, w)                                                          \
	do {                                                                                     \
		(u) = (al);                                                                      \
		(v) = -0.5f * (al) + 0.5f * SQRT3_F * (be);                                      \
		(w) = -0.5f * (al) - 0.5f * SQRT3_F * (be);                                      \
	} while (0)

/* phase voltages -> duties, centred (space-vector modulation by min/max injection) */
#define SPACE_VECTOR(vu, vv, vw, inv_vbus, du, dv, dw)                                           \
	do {                                                                                     \
		float mid_ = 0.5f * (MIN3(vu, vv, vw) + MAX3(vu, vv, vw));                       \
		(du) = 0.5f + ((vu) - mid_) * (inv_vbus);                                        \
		(dv) = 0.5f + ((vv) - mid_) * (inv_vbus);                                        \
		(dw) = 0.5f + ((vw) - mid_) * (inv_vbus);                                        \
	} while (0)

/* During dead time the motor current, not the switch, decides the voltage: each phase loses
 * (or gains) one dead time per period. Add it back; fade through zero below 1 A. */
#define DEADTIME_COMPENSATE(duty, amps)                                                          \
	((duty) += DEADTIME_DUTY * CLAMP((amps), -1.0f, 1.0f))

/* PI step whose integral is corrected afterwards by PI_ANTI_WINDUP */
#define PI_STEP(err, integral, feedforward, out)                                                 \
	do {                                                                                     \
		(integral) += CURRENT_KI_PER_LOOP * (err);                                       \
		(out) = CURRENT_KP * (err) + (integral) + (feedforward);                         \
	} while (0)
#define PI_ANTI_WINDUP(integral, wanted, applied) ((integral) += (applied) - (wanted))

/* Heat of one phase after HEAT_STEP_MS. `amps2` = sum of the squared currents of that time.
 * The factor 2: a sine with a peak of I_RATED_A has a mean square of I_RATED_A^2 / 2: heat 1.0.  */
#define HEAT_STEP(copper, body, amps2)                                                           \
	do {                                                                                     \
		float load_ = 2.0f * (amps2) /                                                   \
			      ((float)MS_TO_LOOPS(HEAT_STEP_MS) * I_RATED_A * I_RATED_A);        \
		(copper) += (HEAT_WINDING_SHARE * load_ - (copper)) *                            \
			    (0.001f * HEAT_STEP_MS / HEAT_WINDING_S);                            \
		(body) += ((1.0f - HEAT_WINDING_SHARE) * load_ - (body)) *                       \
			  (0.001f * HEAT_STEP_MS / HEAT_BODY_S);                                 \
		(amps2) = 0.0f;                                                                  \
	} while (0)

/* The MIT controller: a spring, a damper and a torque, all at the joint output. */
#define MIT_TORQUE(cmd, pos, vel)                                                                \
	((cmd).kp * ((cmd).p - (pos)) + (cmd).kd * ((cmd).v - (vel)) + (cmd).t_ff)

#endif
