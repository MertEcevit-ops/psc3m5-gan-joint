/*
 * motor.h - the motor, the gearbox and how fast the loops are.
 *
 * Example motor: CubeMars AKE90-8 KV35, 48 V, 55 Nm rated, 170 Nm peak, 210 rpm unloaded, sold without
 * electronics. All motor values are from its public data sheet; the heat model below is an estimate.
 */
#ifndef MOTOR_H_
#define MOTOR_H_

#define POLE_PAIRS           21
#define PHASE_R_OHM          (0.164f / 2.0f)         /* 164 mOhm between two wires              */
#define PHASE_L_H            (0.235e-3f / 2.0f)      /* 235 uH between two wires, Ld = Lq       */
#define GEAR_RATIO           8.0f

/* 55 Nm at 21 A. The data sheet calls them "ADC"; only read as A rms do they fit its KV value (then the
 * gearbox and iron lose 2 %). Above that the torque per amp drops: 170 Nm need 72 A, not 65.   */
#define I_RATED_A            (21.0f * 1.41421f)      /* [A peak] for any length of time         */
#define KT_NM_PER_A          (55.0f / I_RATED_A / GEAR_RATIO)  /* per peak phase amp, before the gearbox */

/* 28.5 V peak between two wires at 1000 rpm of the motor shaft -> magnet flux.
 * Check: 48 V / 28.5 V / 8 = 210 rpm unloaded at the output, as in the data sheet.             */
#define BACK_EMF_V_PER_KRPM  28.5f
#define FLUX_WB              (BACK_EMF_V_PER_KRPM * 0.577350f / (104.7198f * (float)POLE_PAIRS))

/* ---- how fast the winding heats up: ESTIMATE, the data sheet has no overload times ---------------
 * Heat 1.0 = the temperature the motor reaches with its rated current. Two parts add up: the copper
 * (small, fast) and the iron and housing around it (large, slow).
 * Measure it: hold a constant current, log the winding resistance or a sensor, fit the three numbers. */
#define HEAT_WINDING_SHARE   0.30f      /* this part of the heat is the copper ...              */
#define HEAT_WINDING_S       15.0f      /* ... and follows the current within 15 s              */
#define HEAT_BODY_S          300.0f     /* the rest needs 300 s                                 */

#define CURRENT_LOOP_BW_HZ   1500.0f    /* keep below CONTROL_HZ / 10                           */
#define ENCODER_BW_HZ        400.0f     /* speed estimate: lower = smoother, higher = faster    */

/* PI gains that cancel the motor's own pole (R and L) */
#define TWO_PI               6.28318531f
#define CURRENT_KP           (PHASE_L_H * TWO_PI * CURRENT_LOOP_BW_HZ)
#define CURRENT_KI_PER_LOOP  (PHASE_R_OHM * TWO_PI * CURRENT_LOOP_BW_HZ * CONTROL_S)
/* critically damped angle tracker */
#define TRACK_ANGLE_GAIN     (2.0f * TWO_PI * ENCODER_BW_HZ * CONTROL_S)
#define TRACK_SPEED_GAIN     (TWO_PI * ENCODER_BW_HZ * TWO_PI * ENCODER_BW_HZ * CONTROL_S)

#endif
