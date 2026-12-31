/*
 * limits.h - what the joint may do, and what makes it stop.
 */
#ifndef LIMITS_H_
#define LIMITS_H_

/* ---- current [A peak] ------------------------------------------------------------------------
 * One half bridge: 25 A rms on the reference board. Two never share perfectly: use 80 % of 2x.
 * This protects the BRIDGE. 56.6 A are about 100 Nm with the motor of motor.h.                  */
#define PARALLEL_BRIDGES     2
#define SHARING_FACTOR       0.80f
#define I_LIMIT_A            (25.0f * PARALLEL_BRIDGES * SHARING_FACTOR * 1.41421f)  /* 56.6 */
#define I_TRIP_A             65.0f      /* ADC limit unit stops the PWM without the CPU         */
#define I_CALIBRATION_A      10.0f

/* ---- motor winding (heat model: motor.h) --------------------------------------------------------
 * Short peaks get the full I_LIMIT_A. Only when the winding comes close to its limit the allowed
 * current sinks, and it comes back while the motor cools.
 * Every phase is watched on its own: a joint that holds still may have the peak current in ONE phase
 * all the time, which heats that phase twice as much as turning does. Hence the / sqrt(2).       */
#define HEAT_FADE            0.90f      /* from here to 1.0 the limit sinks ...                 */
#define I_HOT_A              (I_RATED_A / 1.41421f)  /* ... to what one phase stands forever    */
#define HEAT_AT_START        0.5f       /* nobody knows how warm the motor is after power-up    */
#define HEAT_STEP_MS         10

/* ---- supply [V] ------------------------------------------------------------------------------- */
#define VBUS_MIN_V           20.0f
#define VBUS_SOFT_V          56.0f      /* from here braking torque is faded out ...            */
#define VBUS_MAX_V           60.0f      /* ... and here the bridge is switched off              */

/* ---- temperature [deg C] ------------------------------------------------------------------------ */
#define TEMP_FADE_C          85.0f      /* torque is faded out from here to TEMP_MAX_C          */
#define TEMP_MAX_C           105.0f
#define MOTOR_TEMP_FADE_C    100.0f     /* the same for the winding, if a sensor is in plug J3  */
#define MOTOR_TEMP_MAX_C     120.0f     /* no fault: the torque is simply zero from here on     */

/* ---- supply switch LM5069: opens by itself above 55 A and then stays open ------------------------- */
#define SUPPLY_BAD_LOOPS     5          /* open for this many control loops = fault             */
#define SUPPLY_OFF_MS        50         /* off time that unlocks it: C4 (10 nF) needs 15 ms     */
#define SUPPLY_RETRY_MS      1000       /* at most one restart per second                       */

/* ---- lost command: hold no position, only brake softly ------------------------------------------ */
#define COMMAND_TIMEOUT_MS   20
#define TIMEOUT_KD           1.0f       /* [Nm s/rad] at the output                             */

#define ENCODER_MAX_ERRORS   5          /* bad frames in a row                                  */
#define OVERRUN_MAX          3          /* late control loops in a row                          */
#define OFFSET_LOOPS         4096       /* current offset: average of this many samples         */
#define OFFSET_MAX_COUNTS    100        /* a larger offset means a broken amplifier             */

/* ---- MIT CAN frame: the master must use the same ranges -------------------------------------- */
#define CAN_BITRATE_NOTE     "1 Mbit/s classic, 1/5 Mbit/s CAN FD (set in the board file)"
#define CAN_NODE_ID          0x01
#ifndef CAN_REPLY_ID
#define CAN_REPLY_ID         CAN_NODE_ID /* as CubeMars AK; the Mini Cheetah answers to ID 0 */
#endif
#define P_MAX_RAD            12.5f
#define V_MAX_RADS           25.0f
#define KP_MAX               500.0f
#define KD_MAX               5.0f       /* KP, KD and P: the same ranges as CubeMars AK    */
#define T_MAX_NM             110.0f

#endif
