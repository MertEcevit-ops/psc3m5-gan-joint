/*
 * main.c - START READING HERE. Boot from top to bottom, then the slow loop.
 *
 *   main()          boot, then 1000 x per second: temperature, lamps, flash, watchdog of the loop
 *   fast_loop()     25 000 x per second in an interrupt: the motor            (fast_loop.c)
 *   can_mit.c       a CAN frame arrives: new command in, position out
 *   shell.c         `joint ...` commands on the serial port
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "comms/can_mit.h"
#include "config/limits.h"
#include "config/timing.h"
#include "control/joint.h"
#include "hw/calibration_store.h"
#include "hw/hw.h"

LOG_MODULE_REGISTER(joint_main, LOG_LEVEL_INF);

#define BOOT_STEP(number, what, call)                                                            \
	do { LOG_INF("boot %d: %s", (number), (what)); call; } while (0)
#define EVERY_MS(ms)         if (now_ms % (ms) == 0u)

int main(void)
{
	/* ===== boot ============================================================================== */
	BOOT_STEP(1, "pins: gates off",                    hw_pins_init());
	BOOT_STEP(2, "calibration from flash",             calibration_load(&joint));
	BOOT_STEP(3, "timers: PWM, sample, swap",          hw_timers_init());
	BOOT_STEP(4, "ADC and over-current window",
		  if (!hw_adc_init()) { joint.faults |= FAULT_ANALOG; });
	BOOT_STEP(5, "encoder",                            hw_encoder_init());
	BOOT_STEP(6, "hardware stop paths",                hw_protection_init());
	BOOT_STEP(7, "control loop at 25 kHz",             hw_start());
	BOOT_STEP(8, "CAN",                                can_mit_init());

	/* ===== slow loop: everything that has time =================================================== */
	uint32_t last_loops = 0u;

	for (uint32_t now_ms = 0u;; now_ms++) {
		k_msleep(1);

		EVERY_MS(10) {
			joint.temp_c = hw_read_temperature();
			hw_request_temperature();
		}
		EVERY_MS(100) {
			PIN_SET(PIN_LED_RED, joint.mode == MODE_FAULT ||
					     (joint.mode == MODE_RUN && now_ms % 1000u < 500u));
			if (joint.loops == last_loops) { /* the control interrupt is dead */
				hw_bridge_off();
				joint.faults |= FAULT_OVERRUN;
				LOG_ERR("control loop stands still");
			}
			last_loops = joint.loops;
		}
		if (joint.save_calibration && joint.mode == MODE_IDLE) { /* flash stops the CPU: only here */
			joint.save_calibration = false;
			LOG_INF("calibration saved: %s", calibration_save(&joint) ? "yes" : "NO");
		}
	}
	return 0;
}
