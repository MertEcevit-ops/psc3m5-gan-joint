/*
 * limits.h - what the joint may do, and what makes it stop.
 */
#ifndef LIMITS_H_
#define LIMITS_H_

/* ---- current [A peak] ------------------------------------------------------------------------
 * One half bridge: 25 A rms on the reference board. Two never share perfectly: use 80 % of 2x. */
#define PARALLEL_BRIDGES     2
#define SHARING_FACTOR       0.80f
#define I_LIMIT_A            (25.0f * PARALLEL_BRIDGES * SHARING_FACTOR * 1.41421f)  /* 56.6 */
#define I_TRIP_A             65.0f      /* ADC limit unit stops the PWM without the CPU         */
#define I_CALIBRATION_A      10.0f

/* ---- supply [V] ------------------------------------------------------------------------------- */
#define VBUS_MIN_V           20.0f
#define VBUS_SOFT_V          56.0f      /* from here braking torque is faded out ...            */
#define VBUS_MAX_V           60.0f      /* ... and here the bridge is switched off              */

/* ---- temperature [deg C] ------------------------------------------------------------------------ */
#define TEMP_FADE_C          85.0f      /* torque is faded out from here to TEMP_MAX_C          */
#define TEMP_MAX_C           105.0f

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
#define CAN_MASTER_ID        0x00
#define P_MAX_RAD            12.5f
#define V_MAX_RADS           45.0f
#define KP_MAX               500.0f
#define KD_MAX               5.0f
#define T_MAX_NM             54.0f

#endif
