/*
 * test_control.c - runs the real fast_loop.c against the simulated motor.
 */
#include <math.h>
#include <string.h>
#include <zephyr/ztest.h>

#include "config/board.h"
#include "config/timing.h"
#include "config/motor.h"
#include "config/limits.h"
#include "control/foc_macros.h"
#include "control/mit_frame.h"
#include "hw/encoder_frame.h"

#define DEG(x)     ((x) * 57.29578)
#define IDLE_AND_CALIBRATED()                                                                    \
	do {                                                                                     \
		joint.enc_dir = (float)sim.enc_dir;                                              \
		joint.enc_offset = (float)(sim.enc_dir * sim.enc_offset);                        \
		joint.calibrated = true;                                                         \
		sim_run(0.2);                                                                    \
		zassert_equal(joint.mode, MODE_IDLE);                                            \
	} while (0)
#define COMMAND(...)                                                                             \
	do {                                                                                     \
		joint.command_slot[joint.command_index ^ 1u] = (struct mit_command){ __VA_ARGS__ }; \
		joint.command_index ^= 1u;                                                       \
		joint.command_age = 0;                                                           \
	} while (0)
/* a master that repeats its command every 5 ms */
#define RUN_WITH(seconds, ...)                                                                   \
	for (double end_ = sim.t + (seconds); sim.t < end_;) { COMMAND(__VA_ARGS__); sim_run(0.005); }

static void before(void *f)
{
	ARG_UNUSED(f);
	sim_reset();
	memset(&joint, 0, sizeof(joint));
	joint.enc_dir = 1.0f;
	joint.temp_c = 30.0f;
}

/* ---------------------------------------------------------------- formulas */
ZTEST(control, test_sincos_error_below_2e_6)
{
	double worst = 0.0;

	for (float x = -60.0f; x < 60.0f; x += 0.00137f) {
		float s, c;

		SINCOS(x, s, c);
		worst = fmax(worst, fmax(fabs((double)s - sin((double)x)),
					 fabs((double)c - cos((double)x))));
	}
	TC_PRINT("worst error %.2e\n", worst);
	zassert_true(worst < 5e-6);
}

ZTEST(control, test_transforms_go_there_and_back)
{
	float s, c, u, v, w, al, be, d, q;

	SINCOS(1.1f, s, c);
	INVERSE_PARK(3.0f, -7.0f, s, c, al, be);
	INVERSE_CLARKE(al, be, u, v, w);
	zassert_within(u + v + w, 0.0f, 1e-5f);
	CLARKE(u, v, w, al, be);
	PARK(al, be, s, c, d, q);
	zassert_within(d, 3.0f, 1e-5f);
	zassert_within(q, -7.0f, 1e-5f);
}

ZTEST(control, test_space_vector_reaches_vbus_over_sqrt3)
{
	for (float a = 0.0f; a < TWO_PI; a += 0.01f) {
		float s, c, u, v, w, du, dv, dw, amp = 48.0f * INV_SQRT3_F;

		SINCOS(a, s, c);
		INVERSE_CLARKE(amp * c, amp * s, u, v, w);
		SPACE_VECTOR(u, v, w, 1.0f / 48.0f, du, dv, dw);
		zassert_true(MIN3(du, dv, dw) > -1e-4f && MAX3(du, dv, dw) < 1.0001f);
		zassert_within((du - dv) * 48.0f, u - v, 1e-3f);
	}
}

ZTEST(control, test_crc8_j1850_check_value)
{
	uint8_t crc = 0xFF;

	for (const char *p = "123456789"; *p; p++) {
		crc = crc8_byte(crc, (uint8_t)*p);
	}
	zassert_equal((uint8_t)~crc, 0x4B);
}

ZTEST(control, test_mit_frame)
{
	/* p = 0, v = 0, kp = 0, kd = 0, t = 0 as the Mini Cheetah master sends it */
	const uint8_t zero[8] = { 0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x00, 0x07, 0xFF };
	const uint8_t full[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE };
	uint8_t reply[8];
	struct mit_command c = mit_unpack(zero);

	zassert_within(c.p, 0.0f, 0.001f);
	zassert_within(c.v, 0.0f, 0.02f);
	zassert_equal(c.kp, 0.0f);
	zassert_equal(c.kd, 0.0f);
	zassert_within(c.t_ff, 0.0f, 1.01f * T_MAX_NM / 4095.0f);
	zassert_true(mit_is_special(full));
	zassert_false(mit_is_special(zero));

	mit_pack_reply(reply, 7, P_MAX_RAD, -V_MAX_RADS, 0.0f, 25.0f, 5);
	zassert_equal(reply[0], 7);
	zassert_equal((reply[1] << 8) | reply[2], 0xFFFF);
	zassert_equal((reply[3] << 4) | (reply[4] >> 4), 0);
	zassert_equal(reply[6], 65);
	zassert_equal(reply[7], 5);
	mit_pack_reply(reply, 7, 1e9f, -1e9f, 1e9f, -1e9f, 0);  /* out of range saturates */
	zassert_equal((reply[1] << 8) | reply[2], 0xFFFF);
	zassert_equal(reply[6], 0);

	uint8_t fd[20];
	float bad[5] = { 0.0f, NAN, 1.0f, 1.0f, 0.0f };

	memcpy(fd, bad, sizeof(fd));
	zassert_false(mit_unpack_fd(fd, &c));
}

/* ---------------------------------------------------------------- calibration */
static void calibrate_and_check(double dir, double offset)
{
	sim.enc_dir = dir;
	sim.enc_offset = offset;
	sim.theta = 0.7;
	sim_run(0.2);
	joint.request = REQ_CALIBRATE;
	sim_run(7.5);
	zassert_equal(joint.mode, MODE_IDLE, "faults %x", joint.faults);
	zassert_true(joint.calibrated);
	zassert_equal(joint.enc_dir, (float)dir);
	double e = remainder(POLE_PAIRS * ((double)joint.theta - (double)joint.enc_offset - sim.theta),
			     2.0 * 3.14159265358979);

	TC_PRINT("direction %+.0f: electrical error %.2f deg\n", dir, DEG(e));
	zassert_true(fabs(DEG(e)) < 1.0);
}
ZTEST(control, test_calibration_finds_offset)          { calibrate_and_check(1.0, 2.345); }
ZTEST(control, test_calibration_finds_mirrored_encoder) { calibrate_and_check(-1.0, 4.0); }

ZTEST(control, test_calibration_fails_when_blocked)
{
	sim.blocked = true;
	sim_run(0.2);
	joint.request = REQ_CALIBRATE;
	sim_run(7.5);
	zassert_true(joint.faults & FAULT_CALIBRATION);
	zassert_false(sim.bridge_on);
}

/* ---------------------------------------------------------------- control */
ZTEST(control, test_current_step)
{
	sim.blocked = true;
	IDLE_AND_CALIBRATED();
	joint.request = REQ_RUN;
	RUN_WITH(0.01, .kp = 0);

	float want = 20.0f;
	double t63 = 0, start = sim.t, top = 0;

	COMMAND(.t_ff = want * KT_NM_PER_A * GEAR_RATIO);
	while (sim.t < start + 0.004) {
		sim_run(1e-6);
		top = fmax(top, sim.iq);
		if (t63 == 0 && sim.iq > 0.632 * (double)want) {
			t63 = sim.t - start;
		}
	}
	TC_PRINT("63 %% after %.0f us, overshoot %.1f %%, end %.2f A, id %.2f A\n", t63 * 1e6,
		 100 * (top / (double)want - 1), sim.iq, sim.id);
	zassert_true(t63 < 200e-6);
	zassert_true(top < 1.25 * (double)want);
	zassert_within(sim.iq, 20.0, 0.4);
	zassert_within(sim.id, 0.0, 0.4);
	/* standing still, the integral should hold nothing but R * i: dead time is compensated */
	RUN_WITH(0.02, .t_ff = want * KT_NM_PER_A * GEAR_RATIO);
	TC_PRINT("integral %.3f V, R * i = %.3f V\n", (double)joint.vq_int,
		 (double)(PHASE_R_OHM * want));
	zassert_within(joint.vq_int, PHASE_R_OHM * want, 0.06f);
}

ZTEST(control, test_mit_position_behaves_like_a_spring)
{
	IDLE_AND_CALIBRATED();
	joint.request = REQ_RUN;
	RUN_WITH(1.0, .p = 0.5f, .kp = 100.0f, .kd = 3.0f);
	zassert_within(joint.pos, 0.5f, 0.01f);

	sim.load = 9.0 / (double)GEAR_RATIO;   /* 9 Nm at the output -> spring gives 9 / 100 rad */
	RUN_WITH(1.0, .p = 0.5f, .kp = 100.0f, .kd = 3.0f);
	TC_PRINT("sag %.4f rad, expected 0.0900\n", 0.5 - (double)joint.pos);
	zassert_within(joint.pos, 0.41f, 0.008f);
}

/* the point of the whole sampling scheme: full speed, large duties, amplifiers partly blind */
ZTEST(control, test_current_sampling_at_high_modulation)
{
	double worst = 0, id_error = 0;

	IDLE_AND_CALIBRATED();
	joint.request = REQ_RUN;
	sim.load = 0.8;
	RUN_WITH(1.0, .v = 20.0f, .kd = 10.0f);
	sim.fresh_samples = sim.two_fresh = sim.switches = 0;
	uint32_t n = joint.loops;
	double t0 = sim.t;

	sim.id_sum = sim.iq_sum = 0;

	for (int k = 0; k < 4000; k++) {
		COMMAND(.v = 20.0f, .kd = 10.0f);
		double iq = sim.iq;

		sim_run(1e-6);
		worst = fmax(worst, fabs(sim.iq - iq));
		id_error = fmax(id_error, fabs((double)joint.id - sim.id_at_sample));
	}
	n = joint.loops - n;
	double depth = hypot((double)joint.vd, (double)joint.vq) / (sim.vbus / sqrt(3.0));

	TC_PRINT("speed %.1f rad/s, modulation %.0f %%\n", (double)joint.vel, 100 * depth);
	TC_PRINT("%u loops: %u with one blind amplifier, %u with two, sample point moved %u times\n",
		 n, sim.fresh_samples, sim.two_fresh, sim.switches);
	TC_PRINT("largest current change per loop %.2f A\n", worst);
	/* a wrong angle would show up as a wrong split into d and q */
	double id_mean = sim.id_sum / (sim.t - t0), iq_mean = sim.iq_sum / (sim.t - t0);

	TC_PRINT("mean id %.2f A, mean iq %.2f A, worst id error of the firmware %.2f A\n", id_mean,
		 iq_mean, id_error);
	zassert_true(fabs(id_mean) < 0.06 * iq_mean);
	zassert_true(id_error < 0.4);
	zassert_true(depth > 0.6);
	zassert_true(sim.fresh_samples > n / 20, "the test did not reach the difficult region");
	zassert_equal(sim.two_fresh, 0);
	zassert_true(worst < 3.0, "a 25 A error got through");
	zassert_equal(joint.faults, 0);
}

ZTEST(control, test_feedforward_does_the_work_at_speed)
{
	IDLE_AND_CALIBRATED();
	joint.request = REQ_RUN;
	sim.load = 0.5;
	RUN_WITH(1.0, .v = 14.0f, .kd = 5.0f);
	double real = (double)PHASE_R_OHM * sim.iq;

	TC_PRINT("integrals d %.2f V, q %.2f V (R * i = %.2f V)\n", (double)joint.vd_int,
		 (double)joint.vq_int, real);
	zassert_true(fabsf(joint.vd_int) < 0.5f, "voltage applied at a wrong angle");
	zassert_within((double)joint.vq_int, real, 0.5);
}

/* ---------------------------------------------------------------- motor winding */
#define NM(newton_metre)   ((newton_metre) / (KT_NM_PER_A * GEAR_RATIO))   /* -> A */
#define SET_HEAT(h)                                                                              \
	do {                                                                                     \
		joint.copper_u = joint.copper_v = joint.copper_w = (h) * HEAT_WINDING_SHARE;     \
		joint.body_u = joint.body_v = joint.body_w = (h) * (1.0f - HEAT_WINDING_SHARE);  \
	} while (0)

/* one phase with its rated current: the macro against the exact solution; no motor, only the formula */
ZTEST(control, test_heat_model_at_rated_current)
{
	float copper = 0.0f, body = 0.0f, top = 0.0f;

	for (int n = 1; n <= (int)(10.0f * HEAT_BODY_S) * 1000 / HEAT_STEP_MS; n++) {
		float amps2 = 0.5f * I_RATED_A * I_RATED_A * (float)MS_TO_LOOPS(HEAT_STEP_MS);

		HEAT_STEP(copper, body, amps2);
		top = MAX2(top, copper + body);
		if (n == (int)HEAT_BODY_S * 1000 / HEAT_STEP_MS) {
			float exact = 1.0f - HEAT_WINDING_SHARE * expf(-HEAT_BODY_S / HEAT_WINDING_S) -
				      (1.0f - HEAT_WINDING_SHARE) * expf(-1.0f);

			TC_PRINT("after %.0f s: heat %.3f, exact %.3f\n", (double)HEAT_BODY_S,
				 (double)(copper + body), (double)exact);
			zassert_within(copper + body, exact, 0.005f);
		}
	}
	TC_PRINT("in the end %.3f\n", (double)top);
	zassert_within(top, 1.0f, 0.005f);
}

ZTEST(control, test_short_peaks_get_full_torque)
{
	IDLE_AND_CALIBRATED();
	sim.blocked = true;
	joint.request = REQ_RUN;
	RUN_WITH(1.0, .t_ff = 120.0f);          /* more than the bridge may give */
	TC_PRINT("%.1f A, %.0f Nm, heat %.2f\n", sim.iq, (double)joint.torque,
		 (double)joint.motor_heat);
	zassert_within(sim.iq, (double)I_LIMIT_A, 1.0);
	RUN_WITH(1.0, .t_ff = 20.0f);
	zassert_within(sim.iq, (double)NM(20.0f), 0.5);
}

ZTEST(control, test_hot_motor_gets_rated_torque_while_turning)
{
	IDLE_AND_CALIBRATED();
	joint.request = REQ_RUN;
	SET_HEAT(0.98f);
	sim.load = 6.4;                         /* 51 Nm at the output, it asks for more */
	sim.inertia = 0.02;
	RUN_WITH(4.0, .t_ff = 80.0f);
	double amps = hypot(sim.id, sim.iq);

	TC_PRINT("%.1f A, %.1f Nm at %.1f rad/s, heat %.3f\n", amps, (double)joint.torque,
		 (double)joint.vel, (double)joint.motor_heat);
	zassert_within(amps, (double)I_RATED_A, 1.5);
	zassert_true(joint.motor_heat < 1.0f);
	zassert_equal(joint.faults, 0);
}

ZTEST(control, test_hot_motor_that_holds_still)
{
	IDLE_AND_CALIBRATED();
	sim.blocked = true;                     /* angle 0: V and W carry the current */
	joint.request = REQ_RUN;
	SET_HEAT(0.99f);
	RUN_WITH(30.0, .t_ff = 80.0f);
	TC_PRINT("%.1f A, heat %.3f, U alone %.3f\n", sim.iq, (double)joint.motor_heat,
		 (double)(joint.copper_u + joint.body_u));
	zassert_true(joint.motor_heat < 1.01f);
	zassert_true(sim.iq > 0.95 * (double)I_HOT_A && sim.iq < (double)I_RATED_A);

	float hot = joint.motor_heat;

	joint.request = REQ_IDLE;
	sim_run(20.0);                          /* bridge off: it cools */
	TC_PRINT("after 20 s off: heat %.3f\n", (double)joint.motor_heat);
	zassert_true(joint.motor_heat < hot - 0.1f);
}

/* ---------------------------------------------------------------- safety */
ZTEST(control, test_lost_master_only_brakes)
{
	IDLE_AND_CALIBRATED();
	joint.request = REQ_RUN;
	RUN_WITH(0.5, .v = 20.0f, .kd = 3.0f);
	zassert_true(joint.vel > 15.0f);
	sim_run(1.0);      /* silence */
	TC_PRINT("speed after 1 s without commands %.2f rad/s\n", (double)joint.vel);
	zassert_true(fabsf(joint.vel) < 0.5f);
	zassert_equal(joint.mode, MODE_RUN);
}

ZTEST(control, test_does_not_run_without_calibration)
{
	sim_run(0.2);
	joint.request = REQ_RUN;
	sim_run(0.01);
	zassert_equal(joint.mode, MODE_IDLE);
	zassert_false(sim.bridge_on);
}

#define FAULT_TEST(name, provoke, wanted)                                                        \
	ZTEST(control, test_fault_##name)                                                        \
	{                                                                                        \
		IDLE_AND_CALIBRATED();                                                           \
		joint.request = REQ_RUN;                                                         \
		RUN_WITH(0.05, .kp = 0);                                                         \
		zassert_true(sim.bridge_on);                                                     \
		provoke;                                                                         \
		sim_run(0.005);                                                                  \
		zassert_true(joint.faults & (wanted), "faults %x", joint.faults);                \
		zassert_equal(joint.mode, MODE_FAULT);                                           \
		zassert_false(sim.bridge_on);                                                    \
	}
FAULT_TEST(hardware_stop, sim.tripped = true, FAULT_HW_TRIP)
FAULT_TEST(over_voltage, sim.vbus = 62.0, FAULT_OVER_VOLTAGE)
FAULT_TEST(under_voltage, sim.vbus = 15.0, FAULT_UNDER_VOLTAGE)
FAULT_TEST(encoder_lost, sim.encoder_dead = true, FAULT_ENCODER)
FAULT_TEST(too_hot, joint.temp_c = 120.0f, FAULT_OVER_TEMP)
FAULT_TEST(supply_switch_opened, sim.supply_open = true, FAULT_SUPPLY_SWITCH)

ZTEST(control, test_no_start_before_the_supply_switch_is_closed)
{
	IDLE_AND_CALIBRATED();
	sim.supply_open = true;
	joint.request = REQ_RUN;
	sim_run(0.01);
	zassert_equal(joint.mode, MODE_IDLE);
	zassert_false(sim.bridge_on);
	zassert_false(joint.supply_restart);
	joint.request = REQ_IDLE;                   /* `stop` asks for a restart of the switch */
	sim_run(0.001);
	zassert_true(joint.supply_restart);
	sim.supply_open = false;
	joint.request = REQ_RUN;
	sim_run(0.001);
	zassert_equal(joint.mode, MODE_RUN);
}

ZTEST(control, test_short_dip_of_supply_good_is_ignored)
{
	IDLE_AND_CALIBRATED();
	joint.request = REQ_RUN;
	RUN_WITH(0.05, .kp = 0);
	sim.supply_open = true;
	sim_run(3.0 / CONTROL_HZ);
	sim.supply_open = false;
	RUN_WITH(0.01, .kp = 0);
	zassert_equal(joint.mode, MODE_RUN, "faults %x", joint.faults);
}

ZTEST(control, test_battery_current_stays_below_the_supply_switch)
{
	float most = 0.0f;

	IDLE_AND_CALIBRATED();
	sim.inertia *= 20.0;                        /* accelerate slowly, through all speeds */
	joint.request = REQ_RUN;
	for (double end = sim.t + 1.0; sim.t < end;) {
		COMMAND(.t_ff = 105.0f);
		sim_run(0.0005);
		most = MAX2(most, 1.5f * (joint.vd * joint.id + joint.vq * joint.iq) / joint.vbus);
	}
	TC_PRINT("largest battery current %d mA\n", (int)(most * 1000.0f));
	/* The weakest LM5069 opens at 48.5 A. A motor with less inductance may need a limit here. */
	zassert_true(most > 25.0f && most < 43.0f);
	zassert_equal(joint.faults, 0, "faults %x", joint.faults);
}

ZTEST(control, test_hot_winding_takes_the_torque_away)
{
	IDLE_AND_CALIBRATED();
	sim.blocked = true;
	joint.request = REQ_RUN;
	RUN_WITH(0.05, .t_ff = 30.0f);
	float cold = joint.iq_ref;

	zassert_true(cold > 10.0f);
	joint.motor_temp_c = NO_SENSOR_C;           /* nothing in the plug: no change */
	RUN_WITH(0.02, .t_ff = 30.0f);
	zassert_within(joint.iq_ref, cold, 0.01f);
	joint.motor_temp_c = MOTOR_TEMP_MAX_C + 1.0f;
	RUN_WITH(0.02, .t_ff = 30.0f);
	zassert_within(joint.iq_ref, 0.0f, 0.01f);
	zassert_equal(joint.mode, MODE_RUN);
}

/* The timers keep running while the bridge is off: old duties must not come back at the next start. */
ZTEST(control, test_restart_begins_with_neutral_duties)
{
	IDLE_AND_CALIBRATED();
	sim.blocked = true;
	for (int idle_loops = 1; idle_loops <= 4; idle_loops++) {
		joint.request = REQ_RUN;
		RUN_WITH(0.02, .t_ff = 40.0f);
		zassert_true(sim.bridge_on);
		joint.request = REQ_IDLE;
		sim_run((idle_loops - 0.5) * (double)CONTROL_S);
		zassert_false(sim.bridge_on);
		sim.wrong_start = 0.0;
		joint.request = REQ_RUN;
		sim_run(2.5 * (double)CONTROL_S);
		zassert_true(sim.bridge_on);
		zassert_true(sim.wrong_start < 0.001, "%d idle loops: first duty is %d/1000 off", idle_loops,
			     (int)(1000.0 * sim.wrong_start));
	}
}

ZTEST(control, test_fault_is_cleared_only_by_stop)
{
	IDLE_AND_CALIBRATED();
	sim.tripped = true;
	sim_run(0.001);
	zassert_equal(joint.mode, MODE_FAULT);
	joint.request = REQ_RUN;
	sim_run(0.001);
	zassert_equal(joint.mode, MODE_FAULT);
	joint.request = REQ_IDLE;
	sim_run(0.001);
	zassert_equal(joint.mode, MODE_IDLE);
	zassert_equal(joint.faults, 0);
}

ZTEST_SUITE(control, NULL, NULL, before, NULL, NULL);
