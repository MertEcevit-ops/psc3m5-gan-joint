/*
 * joint.h - all data of the joint in one place. Written by the fast loop, read by everyone else.
 */
#ifndef JOINT_H_
#define JOINT_H_

#include <stdbool.h>
#include <stdint.h>

enum joint_mode {
	MODE_OFFSET = 0, /* bridge off, measuring the zero of the current amplifiers */
	MODE_IDLE,       /* bridge off, everything is measured                       */
	MODE_CALIBRATE,  /* turning slowly to find the encoder offset and direction  */
	MODE_RUN,        /* MIT control                                              */
	MODE_FAULT,      /* bridge off until `clear` is requested                    */
};

enum joint_request { REQ_NONE = 0, REQ_RUN, REQ_IDLE, REQ_CALIBRATE, REQ_ZERO };

#define FAULT_LIST(X)                                                                            \
	X(HW_TRIP,        0, "hardware over-current stop")                                       \
	X(OVER_CURRENT,   1, "phase current above the limit")                                    \
	X(OVER_VOLTAGE,   2, "supply too high")                                                  \
	X(UNDER_VOLTAGE,  3, "supply too low")                                                   \
	X(OVER_TEMP,      4, "power stage too hot")                                              \
	X(ENCODER,        5, "encoder frames lost or wrong")                                     \
	X(CURRENT_OFFSET, 6, "current amplifier zero out of range")                              \
	X(OVERRUN,        7, "control loop too slow")                                            \
	X(NOT_A_NUMBER,   8, "calculation went wrong")                                           \
	X(CALIBRATION,    9, "calibration failed: motor blocked or wrong pole pairs")            \
	X(ANALOG,        10, "ADC did not start")                                                \
	X(SUPPLY_SWITCH, 11, "supply switch open: over-current, or still starting")
/* The one-byte error code of the CAN answer: codes 0..7 as the CubeMars AK actuators send them (AK
 * Series Module Driver Manual V1.0.17), 8 is our own. With several faults the first line here wins. */
#define ERROR_CODE_LIST(X)                                                                       \
	X(FAULT_HW_TRIP | FAULT_OVER_CURRENT | FAULT_SUPPLY_SWITCH,  2) /* over-current          */  \
	X(FAULT_OVER_VOLTAGE,                                        3)                            \
	X(FAULT_UNDER_VOLTAGE,                                       4)                            \
	X(FAULT_ENCODER,                                             5)                            \
	X(FAULT_OVER_TEMP,                                           6) /* power stage too hot   */  \
	X(FAULT_CALIBRATION,                                         7) /* motor blocked         */  \
	X(~0u,                                                       8) /* the drive itself: ADC, */ \
									/* amplifier, loop, NaN   */
#define ERROR_MOTOR_HOT      1  /* no fault here: the torque is faded to zero, see limits.h */

#define FAULT_ENUM(name, bit, text) FAULT_##name = 1u << (bit),
enum joint_fault { FAULT_LIST(FAULT_ENUM) };

#define NO_SENSOR_C          (-273.0f)

struct mit_command { float p, v, kp, kd, t_ff; }; /* rad, rad/s, Nm/rad, Nm s/rad, Nm */

struct joint {
	/* requests from outside */
	volatile enum joint_request request;
	volatile uint32_t command_index;       /* which of the two slots is valid */
	struct mit_command command_slot[2];
	volatile uint32_t command_age;         /* control loops since the last command */

	/* state */
	volatile enum joint_mode mode;
	volatile uint32_t faults;
	volatile uint32_t loops;
	uint32_t mode_loops;                   /* control loops since the mode was entered */

	/* measured */
	float iu, iv, iw, id, iq, vbus, vbat, temp_c;
	float motor_temp_c;                    /* winding; NO_SENSOR_C without one     */
	float theta, omega;                    /* motor shaft [rad in 0..2pi, rad/s] */
	int32_t turns;
	float pos, vel, torque;                /* joint output [rad, rad/s, Nm]      */

	/* current sampling */
	float offset_u, offset_v, offset_w;    /* ADC counts */
	float du, dv, dw;                      /* duties last given to the timers               */
	float quiet_u, quiet_v, quiet_w;       /* time since the phase switched, 1 = half period */
	bool sample_peak;                      /* where the next current is sampled             */
	float last_sample_s;                   /* when, after the start of the control period   */
	int8_t dropped_phase;                  /* -1, or the phase rebuilt from the other two   */

	/* heat of the motor winding, 1 = limit; per phase: copper + everything around it */
	float amps2_u, amps2_v, amps2_w;       /* squared currents, added up for HEAT_STEP_MS   */
	float copper_u, copper_v, copper_w, body_u, body_v, body_w;
	uint32_t heat_loops;
	float motor_heat;                      /* the hottest phase                             */

	/* controllers */
	float id_ref, iq_ref, vd, vq, vd_int, vq_int;

	/* encoder calibration (kept in flash) */
	float enc_offset;                      /* motor angle where the magnet points at phase U */
	float enc_dir;                         /* +1 or -1 */
	float zero_pos;                        /* output angle that counts as 0 */
	bool calibrated;
	volatile bool save_calibration;
	float cal_angle, cal_start, cal_top, cal_travel, cal_last;

	/* health */
	uint32_t encoder_errors, overruns, encoder_errors_total;
	uint32_t supply_bad_loops;             /* control loops since the supply switch opened */
	volatile bool supply_restart;          /* the slow loop shall unlock the supply switch */
	uint32_t loop_cycles, loop_cycles_max; /* CPU clock cycles of one fast loop */
};

extern struct joint joint;

#endif
