/*
 * test_board.c - FIRST THING TO RUN ON A NEW BOARD.
 *
 * Supply: a bench supply at 24 V limited to 0.1 A. NO MOTOR CONNECTED.
 * The bridge is only switched on in the last test, at 50 % duty on all phases (no voltage between
 * them). Put a scope on the gates there and measure the dead time: software cannot see it.
 *
 *   west twister -T tests/board --board-root boards -p gan_joint_psc3m5 \
 *       --device-testing --device-serial /dev/ttyUSB0 --west-runner jlink
 */
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "config/limits.h"
#include "config/motor.h"
#include "config/timing.h"
#include "control/foc_macros.h"
#include "control/joint.h"
#include "hw/calibration_store.h"
#include "hw/hw.h"

#define COUNTER(cnt)         Cy_TCPWM_PWM_GetCounter(TIMER, (cnt))
#define RUNNING(cnt)         ((Cy_TCPWM_PWM_GetStatus(TIMER, (cnt)) & CY_TCPWM_PWM_STATUS_COUNTER_RUNNING) != 0u)

static void *setup(void)       /* the same boot order as main.c */
{
	hw_pins_init();
	calibration_load(&joint);
	hw_timers_init();
	zassert_true(hw_adc_init(), "ADC does not start: check VDDA");
	hw_encoder_init();
	hw_protection_init();
	hw_start();
	k_msleep(400);
	return NULL;
}

ZTEST(board, test_1_control_loop_runs_at_25_khz)
{
	uint32_t loops = joint.loops;

	k_msleep(1000);
	loops = joint.loops - loops;
	TC_PRINT("%u loops per second\n", loops);
	zassert_within(loops, CONTROL_HZ, CONTROL_HZ / 100);
}

ZTEST(board, test_2_three_phase_timers_are_in_step)
{
	for (int k = 0; k < 1000; k++) {
		unsigned int key = irq_lock();
		int u = COUNTER(CNT_U), v = COUNTER(CNT_V), w = COUNTER(CNT_W);

		irq_unlock(key);
		/* reading takes time: the same delay between u and v as between v and w */
		if (u < v && v < w) {
			zassert_within(w - v, v - u, 24, "u %d v %d w %d", u, v, w);
		}
	}
	zassert_true(RUNNING(CNT_U) && RUNNING(CNT_V) && RUNNING(CNT_W));
}

ZTEST(board, test_3_current_amplifiers_rest_in_the_middle)
{
	TC_PRINT("INA241 at 0 A: U %d V %d W %d counts, 2048 is ideal\n", (int)joint.offset_u,
		 (int)joint.offset_v, (int)joint.offset_w);
	zassert_within(joint.offset_u, ADC_MID_COUNTS, OFFSET_MAX_COUNTS);
	zassert_within(joint.offset_v, ADC_MID_COUNTS, OFFSET_MAX_COUNTS);
	zassert_within(joint.offset_w, ADC_MID_COUNTS, OFFSET_MAX_COUNTS);
	zassert_equal(joint.faults & FAULT_CURRENT_OFFSET, 0);
}

ZTEST(board, test_4_current_noise)
{
	float worst = 0.0f;

	for (int k = 0; k < 2000; k++) {
		worst = MAX2(worst, MAX3(fabsf(joint.iu), fabsf(joint.iv), fabsf(joint.iw)));
		k_busy_wait(50);
	}
	TC_PRINT("largest reading without current: %d mA\n", (int)(worst * 1000.0f));
	zassert_true(worst < 0.5f);
}

ZTEST(board, test_5_supply_voltage_is_plausible)
{
	TC_PRINT("supply %d mV: compare with the bench supply\n", (int)(joint.vbus * 1000.0f));
	zassert_true(joint.vbus > 20.0f && joint.vbus < 28.0f);
}

ZTEST(board, test_5b_supply_switch_is_closed)
{
	zassert_true(HW_SUPPLY_GOOD(), "LM5069 did not start: measure VM and its TIMER pin");
	zassert_within(joint.vbus, joint.vbat, 1.0f, "bridge %d mV, battery %d mV",
		       (int)(joint.vbus * 1000.0f), (int)(joint.vbat * 1000.0f));
	TC_PRINT("bridge %d mC, motor winding %d mC (-273000 = no sensor in J3)\n",
		 (int)(hw_read_temperature() * 1000.0f), (int)(hw_read_motor_temperature() * 1000.0f));
}

ZTEST(board, test_6_encoder_answers_without_errors)
{
	uint32_t errors = joint.encoder_errors_total;

	k_msleep(1000);
	errors = joint.encoder_errors_total - errors;
	TC_PRINT("%u bad frames in 1 s, angle %d mrad\n", errors, (int)(joint.theta * 1000.0f));
	zassert_equal(errors, 0);
}

ZTEST(board, test_7_fast_loop_fits_into_its_time)
{
	uint32_t budget = CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC / CONTROL_HZ;

	TC_PRINT("idle loop: worst %u of %u cycles\n", joint.loop_cycles_max, budget);
	zassert_true(joint.loop_cycles_max < budget / 2);
}

ZTEST(board, test_8_stop_line_stops_the_timers_without_cpu)
{
	/* A pulse on the same trigger line the fault pin uses. The pin itself: short P8.0 to ground
	 * through 1 kOhm by hand while `joint state` runs, it must report the hardware stop.      */
	zassert_true(RUNNING(CNT_U));
	(void)Cy_TrigMux_SwTrigger(TRIG_OUT_MUX_10_TCPWM0_TR_IN4, CY_TRIGGER_TWO_CYCLES);
	k_msleep(1);
	zassert_false(RUNNING(CNT_U) || RUNNING(CNT_V) || RUNNING(CNT_W),
		      "the stop line does NOT stop the bridge: do not connect a motor");
	zassert_true(joint.faults & FAULT_HW_TRIP);

	joint.request = REQ_IDLE;
	k_msleep(10);
	zassert_true(RUNNING(CNT_U) && RUNNING(CNT_V) && RUNNING(CNT_W));
	zassert_equal(joint.mode, MODE_IDLE);
}

ZTEST(board, test_9_bridge_on_for_the_scope)
{
	TC_PRINT("bridge on for 5 s at 50 %%: measure the dead time of BOTH paralleled bridges now.\n"
		 "expected at the gate signals: %d ns\n", DEADTIME_TICKS * 1000 / (TIMER_HZ / 1000000));
	hw_bridge_on();
	k_msleep(5000);
	hw_bridge_off();
	zassert_equal(joint.faults, 0, "faults %x", joint.faults);
}

ZTEST_SUITE(board, NULL, setup, NULL, NULL, NULL);
