/*
 * shell.c - bring-up commands on the serial port (115200 baud): joint state | run | stop | cal | zero
 */
#include <zephyr/shell/shell.h>

#include "config/timing.h"
#include "control/joint.h"

#define MILLI(x)             ((int)((x) * 1000.0f))
#define PRINT(...)           shell_print(sh, __VA_ARGS__)

#define PRINT_FAULT(name, bit, text)                                                             \
	if (joint.faults & FAULT_##name) { PRINT("  FAULT: %s", text); }

static int cmd_state(const struct shell *sh, size_t argc, char **argv)
{
	static const char *const modes[] = { "offset", "idle", "calibrate", "run", "FAULT" };

	PRINT("mode %s, calibrated %d", modes[joint.mode], joint.calibrated);
	FAULT_LIST(PRINT_FAULT)
	PRINT("position %d mrad, speed %d mrad/s, torque %d mNm", MILLI(joint.pos),
	      MILLI(joint.vel), MILLI(joint.torque));
	PRINT("current U %d V %d W %d mA, id %d iq %d mA", MILLI(joint.iu), MILLI(joint.iv),
	      MILLI(joint.iw), MILLI(joint.id), MILLI(joint.iq));
	PRINT("battery %d mV, bridge %d mV, %d mC", MILLI(joint.vbat), MILLI(joint.vbus),
	      MILLI(joint.temp_c));
	PRINT("supply switch %s", joint.supply_bad_loops ? "OPEN" : "closed");
	if (joint.motor_temp_c > NO_SENSOR_C) {
		PRINT("motor winding %d mC", MILLI(joint.motor_temp_c));
	}
	PRINT("motor winding at %d %% of its heat limit", (int)(joint.motor_heat * 100.0f));
	PRINT("fast loop %u cycles, worst %u of %u", joint.loop_cycles, joint.loop_cycles_max,
	      CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC / CONTROL_HZ);
	PRINT("encoder errors %u", joint.encoder_errors_total);
	return 0;
}

#define REQUEST_COMMAND(name, value)                                                             \
	static int cmd_##name(const struct shell *sh, size_t argc, char **argv)                  \
	{                                                                                        \
		joint.request = (value);                                                         \
		return 0;                                                                        \
	}
REQUEST_COMMAND(run, REQ_RUN)
REQUEST_COMMAND(stop, REQ_IDLE)
REQUEST_COMMAND(cal, REQ_CALIBRATE)
REQUEST_COMMAND(zero, REQ_ZERO)

SHELL_STATIC_SUBCMD_SET_CREATE(joint_cmds,
	SHELL_CMD(state, NULL, "everything measured", cmd_state),
	SHELL_CMD(run, NULL, "bridge on, wait for CAN commands", cmd_run),
	SHELL_CMD(stop, NULL, "bridge off, clear faults", cmd_stop),
	SHELL_CMD(cal, NULL, "find the encoder offset: THE MOTOR TURNS", cmd_cal),
	SHELL_CMD(zero, NULL, "this position is 0", cmd_zero),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(joint, &joint_cmds, "robot joint", NULL);
