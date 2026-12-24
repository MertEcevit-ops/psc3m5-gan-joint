/*
 * motor.h - the motor, the gearbox and how fast the loops are. EXAMPLE VALUES: replace with yours.
 */
#ifndef MOTOR_H_
#define MOTOR_H_

#define POLE_PAIRS           14
#define PHASE_R_OHM          0.060f     /* phase to neutral                                     */
#define PHASE_L_H            45.0e-6f   /* phase to neutral, Ld = Lq                            */
#define KT_NM_PER_A          0.11f      /* torque per peak phase amp, before the gearbox        */
#define GEAR_RATIO           9.0f
#define FLUX_WB              (KT_NM_PER_A / (1.5f * (float)POLE_PAIRS))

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
