/*
 * fast_loop.c - the whole control loop, 25 000 times per second, READ IT FROM TOP TO BOTTOM.
 *
 * Runs in the ADC-done interrupt, above everything else in the system (also above Zephyr).
 * All hardware access goes through the HW_* macros of hw/hw.h; the PC tests replace that header
 * with a simulated motor and run this very same file.
 */
#include "config/board.h"
#include "config/timing.h"
#include "config/motor.h"
#include "config/limits.h"
#include "control/foc_macros.h"
#include "control/joint.h"
#include "hw/hw.h"

struct joint joint;

#define FAULT_IF(cond, name)  do { if (cond) { j->faults |= FAULT_##name; } } while (0)
#define ENTER(new_mode)       do { j->mode = (new_mode); j->mode_loops = 0; } while (0)

HW_FAST_CODE void fast_loop(void)
{
	struct joint *const j = &joint;

	/* ===== STEP 1: start the stopwatch ======================================================= */
	uint32_t t_start = HW_CYCLES();
	j->loops++;
	j->mode_loops++;

	/* ===== STEP 2: phase currents and supply ================================================== */
	/* The INA241 of a phase needs ~2 us after that phase has switched. STEP 10 of the last loop
	 * worked out how long each phase had been quiet when this sample was taken.                */
	float quiet_min = MIN3(j->quiet_u, j->quiet_v, j->quiet_w);

	j->iu = ((float)HW_ADC(ADC_CH_IU) - j->offset_u) * (AMPS_PER_COUNT * CURRENT_POLARITY);
	j->iv = ((float)HW_ADC(ADC_CH_IV) - j->offset_v) * (AMPS_PER_COUNT * CURRENT_POLARITY);
	j->iw = ((float)HW_ADC(ADC_CH_IW) - j->offset_w) * (AMPS_PER_COUNT * CURRENT_POLARITY);
	j->vbus += 0.1f * ((float)HW_ADC(ADC_CH_VBUS) * VOLTS_PER_COUNT - j->vbus);

	/* At most one phase is too fresh: rebuild it, the three currents always add up to zero.     */
	j->dropped_phase = -1;
	if (quiet_min < CURRENT_VALID_WINDOW && j->mode >= MODE_CALIBRATE) {
		if (quiet_min == j->quiet_u) {
			j->iu = -j->iv - j->iw;
			j->dropped_phase = 0;
		} else if (quiet_min == j->quiet_v) {
			j->iv = -j->iu - j->iw;
			j->dropped_phase = 1;
		} else {
			j->iw = -j->iu - j->iv;
			j->dropped_phase = 2;
		}
	}

	/* ===== STEP 3: rotor angle and speed ======================================================= */
	uint16_t raw15;
	bool frame_ok = HW_ENCODER_READ(&raw15);    /* answer to the request of the last loop */
	HW_ENCODER_REQUEST();                       /* ask for the next one */

	j->theta += j->omega * CONTROL_S;           /* predict ... */
	if (frame_ok) {                             /* ... and correct with the measurement */
		float measured = j->enc_dir * (float)raw15 * (TWO_PI / 32768.0f);
		float error = WRAP_PI(measured - j->theta);

		j->theta += TRACK_ANGLE_GAIN * error;
		j->omega += TRACK_SPEED_GAIN * error;
		j->encoder_errors = 0;
	} else {
		j->encoder_errors++;
		j->encoder_errors_total++;
	}
	if (j->theta >= TWO_PI) {
		j->theta -= TWO_PI;
		j->turns++;
	} else if (j->theta < 0.0f) {
		j->theta += TWO_PI;
		j->turns--;
	}
	float motor_angle = (float)j->turns * TWO_PI + j->theta;

	j->pos = motor_angle / GEAR_RATIO - j->zero_pos;
	j->vel = j->omega / GEAR_RATIO;

	/* ===== STEP 4: is everything healthy? ====================================================== */
	FAULT_IF(HW_PWM_WAS_STOPPED(), HW_TRIP);
	FAULT_IF(j->vbus > VBUS_MAX_V, OVER_VOLTAGE);
	/* the capacitors keep vbus up for a while after the supply switch opened: ask the switch itself */
	bool supply_good = HW_SUPPLY_GOOD();

	j->supply_bad_loops = supply_good ? 0 : j->supply_bad_loops + 1;
	if (j->mode >= MODE_CALIBRATE) {
		FAULT_IF(MAX3(fabsf(j->iu), fabsf(j->iv), fabsf(j->iw)) > I_TRIP_A, OVER_CURRENT);
		FAULT_IF(j->vbus < VBUS_MIN_V, UNDER_VOLTAGE);
		FAULT_IF(j->temp_c > TEMP_MAX_C, OVER_TEMP);
		FAULT_IF(j->encoder_errors >= ENCODER_MAX_ERRORS, ENCODER);
		FAULT_IF(j->overruns >= OVERRUN_MAX, OVERRUN);
		FAULT_IF(j->supply_bad_loops >= SUPPLY_BAD_LOOPS, SUPPLY_SWITCH);
	}

	/* how warm is the motor winding? (no sensor there: calculated from the current) */
	if (j->mode >= MODE_CALIBRATE) {
		j->amps2_u += j->iu * j->iu;
		j->amps2_v += j->iv * j->iv;
		j->amps2_w += j->iw * j->iw;
	}
	if (++j->heat_loops >= MS_TO_LOOPS(HEAT_STEP_MS)) { /* also while the bridge is off: it cools */
		j->heat_loops = 0;
		HEAT_STEP(j->copper_u, j->body_u, j->amps2_u);
		HEAT_STEP(j->copper_v, j->body_v, j->amps2_v);
		HEAT_STEP(j->copper_w, j->body_w, j->amps2_w);
		j->motor_heat = MAX3(j->copper_u + j->body_u, j->copper_v + j->body_v,
				     j->copper_w + j->body_w);
	}

	/* ===== STEP 5: which mode are we in? ======================================================== */
	enum joint_request request = j->request;

	j->request = REQ_NONE;
	if (j->faults != 0 && j->mode != MODE_FAULT) {
		HW_PWM_OFF();
		ENTER(MODE_FAULT);
	} else if (request == REQ_IDLE && j->mode != MODE_OFFSET) {
		HW_PWM_OFF();
		HW_CLEAR_TRIP();
		j->faults = 0;                      /* leaving is what clears a fault */
		j->overruns = 0;
		j->encoder_errors = 0;
		j->supply_restart = !supply_good;
		ENTER(MODE_IDLE);
	} else if (j->mode == MODE_IDLE && request == REQ_ZERO) {
		j->zero_pos += j->pos;
		j->save_calibration = true;
	} else if (j->mode == MODE_IDLE && supply_good &&
		   (request == REQ_CALIBRATE || (request == REQ_RUN && j->calibrated))) {
		j->vd_int = 0.0f;
		j->vq_int = 0.0f;
		j->du = 0.5f;
		j->dv = 0.5f;
		j->dw = 0.5f;
		j->quiet_u = j->quiet_v = j->quiet_w = 0.5f;
		j->command_age = MS_TO_LOOPS(COMMAND_TIMEOUT_MS);  /* no command yet */
		if (request == REQ_CALIBRATE) {
			j->calibrated = false;
			j->enc_dir = 1.0f;
		}
		ENTER(request == REQ_RUN ? MODE_RUN : MODE_CALIBRATE);
		HW_PWM_ON();
	}

	/* ===== STEP 6: what current do we want? ====================================================== */
	/* electrical angle at the moment the current was sampled: the encoder was asked one loop
	 * ago, and the sample point may have moved between valley and peak since then            */
	float sample_s = j->sample_peak ? SAMPLE_PEAK_S : SAMPLE_VALLEY_S;
	float encoder_age_s = CONTROL_S + sample_s - j->last_sample_s;
	float theta_e = (float)POLE_PAIRS * (j->theta - j->enc_offset + j->omega * encoder_age_s);

	j->last_sample_s = sample_s;
	float omega_e = (float)POLE_PAIRS * j->omega;

	switch (j->mode) {
	case MODE_OFFSET:   /* average the amplifier zeros; nothing switches yet */
		j->offset_u += ((float)HW_ADC(ADC_CH_IU) - j->offset_u) / (float)j->mode_loops;
		j->offset_v += ((float)HW_ADC(ADC_CH_IV) - j->offset_v) / (float)j->mode_loops;
		j->offset_w += ((float)HW_ADC(ADC_CH_IW) - j->offset_w) / (float)j->mode_loops;
		if (j->mode_loops >= OFFSET_LOOPS) {
			/* the encoder knows one motor turn: start in the turn closest to zero */
			j->turns = (j->pos > PI_F / GEAR_RATIO) ? -1 : (j->pos < -PI_F / GEAR_RATIO);
			FAULT_IF(MAX3(fabsf(j->offset_u - ADC_MID_COUNTS),
				      fabsf(j->offset_v - ADC_MID_COUNTS),
				      fabsf(j->offset_w - ADC_MID_COUNTS)) > OFFSET_MAX_COUNTS,
				 CURRENT_OFFSET);
			j->copper_u = j->copper_v = j->copper_w = HEAT_AT_START * HEAT_WINDING_SHARE;
			j->body_u = j->body_v = j->body_w = HEAT_AT_START * (1.0f - HEAT_WINDING_SHARE);
			j->motor_heat = HEAT_AT_START;
			ENTER(MODE_IDLE);
		}
		goto finish;

	case MODE_IDLE:
	case MODE_FAULT:
		/* The timers run on and exchange old and new values: write both sides neutral, so that
		 * the next start does not begin with the duties of the last run.                     */
		HW_PWM_SET_DUTIES(0.5f, 0.5f, 0.5f);
		HW_SAMPLE_AT(SAMPLE_VALLEY_TICK);
		j->sample_peak = false;
		goto finish;

	case MODE_CALIBRATE: { /* pull the rotor with a slowly turning current: hold, forward, back */
		/* a rotor without friction swings around the held angle: average the second half */
#define AVERAGE_OF_HOLD(value, since) \
	do { \
		if ((since) > hold / 2) { \
			(value) += (motor_angle - (value)) / (float)((since) - hold / 2); \
		} \
	} while (0)
		const uint32_t hold = MS_TO_LOOPS(1000), sweep = MS_TO_LOOPS(2000);
		const float step = 4.0f * TWO_PI / (float)sweep;    /* 4 electrical turns */
		uint32_t n = j->mode_loops;

		if (n <= hold) {
			j->cal_angle = 0.0f;
			AVERAGE_OF_HOLD(j->cal_start, n);
		} else if (n <= hold + sweep) {
			j->cal_angle += step;
		} else if (n <= 2 * hold + sweep) {
			AVERAGE_OF_HOLD(j->cal_top, n - hold - sweep);
		} else if (n <= 2 * hold + 2 * sweep) {
			j->cal_angle -= step;
		} else if (n <= 3 * hold + 2 * sweep) {
			AVERAGE_OF_HOLD(j->cal_last, n - 2 * hold - 2 * sweep);
		} else {
			float travel = j->cal_top - j->cal_start;
			float expect = 4.0f * TWO_PI / (float)POLE_PAIRS;
			float middle = 0.5f * (j->cal_start + j->cal_last);  /* friction cancels */

			HW_PWM_OFF();
			FAULT_IF(fabsf(fabsf(travel) - expect) > 0.2f * expect, CALIBRATION);
			j->cal_travel = travel;
			if (travel < 0.0f) { /* encoder counts the other way round: mirror it */
				j->enc_dir = -1.0f;
				middle = -middle;
				j->theta = WRAP_PI(-j->theta);
				j->theta += (j->theta < 0.0f) ? TWO_PI : 0.0f;
			}
			j->enc_offset = WRAP_PI(middle);
			j->turns = 0;
			j->omega = 0.0f;
			j->zero_pos = j->theta / GEAR_RATIO;
			j->calibrated = j->faults == 0;
			j->save_calibration = j->calibrated;
			ENTER(MODE_IDLE);
			goto finish;
		}
		theta_e = j->cal_angle;
		omega_e = 0.0f;
		j->id_ref = I_CALIBRATION_A * MIN2((float)n / (0.5f * (float)hold), 1.0f);
		j->iq_ref = 0.0f;
		break;
	}

	case MODE_RUN: { /* the MIT controller */
		struct mit_command cmd = j->command_slot[j->command_index & 1];

		if (j->command_age >= MS_TO_LOOPS(COMMAND_TIMEOUT_MS)) { /* master is gone */
			cmd = (struct mit_command){ .kd = TIMEOUT_KD };
		} else {
			j->command_age++;
		}
		float torque = MIT_TORQUE(cmd, j->pos, j->vel);
		float limit = I_HOT_A + (I_LIMIT_A - I_HOT_A) * FADE_OUT(j->motor_heat, HEAT_FADE, 1.0f);

		limit *= FADE_OUT(j->temp_c, TEMP_FADE_C, TEMP_MAX_C);
		limit *= FADE_OUT(j->motor_temp_c, MOTOR_TEMP_FADE_C, MOTOR_TEMP_MAX_C);

		j->id_ref = 0.0f;
		j->iq_ref = CLAMP(torque / (KT_NM_PER_A * GEAR_RATIO), -limit, limit);
		if (j->iq_ref * j->omega < 0.0f) { /* braking feeds the supply: fade when it rises */
			j->iq_ref *= FADE_OUT(j->vbus, VBUS_SOFT_V, VBUS_MAX_V);
		}
		break;
	}
	}

	/* ===== STEP 7: measured current in rotor axes ================================================= */
	float s, c, i_al, i_be;

	SINCOS(theta_e, s, c);
	CLARKE(j->iu, j->iv, j->iw, i_al, i_be);
	PARK(i_al, i_be, s, c, j->id, j->iq);
	j->torque = j->iq * (KT_NM_PER_A * GEAR_RATIO);

	/* ===== STEP 8: current controllers, limited to the voltage we have ============================ */
	float vd_want, vq_want;
	float v_max = j->vbus * (DUTY_MAX - DUTY_MIN) * INV_SQRT3_F;

	PI_STEP(j->id_ref - j->id, j->vd_int, -omega_e * PHASE_L_H * j->iq, vd_want);
	PI_STEP(j->iq_ref - j->iq, j->vq_int, omega_e * (PHASE_L_H * j->id + FLUX_WB), vq_want);

	/* not enough voltage: the d axis goes first, or the current vector would swing away */
	j->vd = CLAMP(vd_want, -v_max, v_max);
	float vq_max = sqrtf(MAX2(v_max * v_max - j->vd * j->vd, 0.0f));

	j->vq = CLAMP(vq_want, -vq_max, vq_max);
	PI_ANTI_WINDUP(j->vd_int, vd_want, j->vd);
	PI_ANTI_WINDUP(j->vq_int, vq_want, j->vq);

	/* ===== STEP 9: voltage -> duties =============================================================== */
	float v_al, v_be, vu, vv, vw, du, dv, dw;
	float inv_vbus = 1.0f / MAX2(j->vbus, 1.0f);

	/* the new voltage is centred 1.5 periods after the start of this one: turn it ahead */
	SINCOS(theta_e + omega_e * (1.5f * CONTROL_S - sample_s), s, c);
	INVERSE_PARK(j->vd, j->vq, s, c, v_al, v_be);
	INVERSE_CLARKE(v_al, v_be, vu, vv, vw);
	SPACE_VECTOR(vu, vv, vw, inv_vbus, du, dv, dw);
	DEADTIME_COMPENSATE(du, j->iu);
	DEADTIME_COMPENSATE(dv, j->iv);
	DEADTIME_COMPENSATE(dw, j->iw);
	du = CLAMP(du, DUTY_MIN, DUTY_MAX);
	dv = CLAMP(dv, DUTY_MIN, DUTY_MAX);
	dw = CLAMP(dw, DUTY_MIN, DUTY_MAX);
	if (!(du + dv + dw < 3.0f)) {               /* also true for NaN */
		j->faults |= FAULT_NOT_A_NUMBER;
		HW_PWM_OFF();
		goto finish;
	}

	/* ===== STEP 10: where to sample next time? ====================================================== */
	/* Valley (all low sides on) comes right after the duties that are active now, peak (all high
	 * sides on) after the new ones. Take the point where the second-worst phase is quiet longer:
	 * then at most one phase is ever too fresh.                                                  */
	bool peak = MEDIAN3(du, dv, dw) > MEDIAN3(1.0f - j->du, 1.0f - j->dv, 1.0f - j->dw);

	j->sample_peak = peak;
	j->quiet_u = peak ? du : 1.0f - j->du;
	j->quiet_v = peak ? dv : 1.0f - j->dv;
	j->quiet_w = peak ? dw : 1.0f - j->dw;
	j->du = du;
	j->dv = dv;
	j->dw = dw;

	/* ===== STEP 11: hand everything to the timers, active from the next control period ============== */
	HW_PWM_SET_DUTIES(du, dv, dw);
	HW_SAMPLE_AT(peak ? SAMPLE_PEAK_TICK : SAMPLE_VALLEY_TICK);
	j->overruns = HW_BEFORE_SWAP() ? 0 : j->overruns + 1;

	/* ===== STEP 12: stop the stopwatch =============================================================== */
finish:
	j->loop_cycles = HW_CYCLES() - t_start;
	j->loop_cycles_max = MAX2(j->loop_cycles_max, j->loop_cycles);
}
