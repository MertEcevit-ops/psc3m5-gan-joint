/*
 * timing.h - every time in the system, derived from a few numbers and checked by the compiler.
 *
 *   one control period = PWM_PER_CONTROL switching periods (here 4 x 10 us = 40 us)
 *
 *   |<- sample, all 3 phases at once                      swap trigger ->|  |<- new duties active
 *   |--ADC--|------ fast_loop() ------|............ reserve .............|--|--ADC--|---
 *   0                                                            SWAP_TICK  CONTROL_TICKS
 */
#ifndef TIMING_H_
#define TIMING_H_

#define TIMER_HZ             240000000  /* PWM timer clock: 1 tick = 4.17 ns                    */
#define PWM_HZ               100000     /* switching frequency, as Infineon rates the board     */
#define PWM_PER_CONTROL      4          /* 100 kHz / 4 = 25 kHz control loop                    */

#define CONTROL_HZ           (PWM_HZ / PWM_PER_CONTROL)
#define CONTROL_S            (1.0f / (float)CONTROL_HZ)
#define PWM_TICKS            (TIMER_HZ / PWM_HZ)
#define CONTROL_TICKS        (PWM_TICKS * PWM_PER_CONTROL)
#define NS_TO_TICKS(ns)      (((ns) * (TIMER_HZ / 1000000) + 999) / 1000)      /* rounds up    */
#define MS_TO_LOOPS(ms)      ((ms) * (CONTROL_HZ / 1000))

/* ---- dead time ------------------------------------------------------------------------------
 * Two half bridges in parallel: one can still be on while the other one already turns on. The LMG2100R044
 * delays its inputs by 35 ns (typical) to 50 ns (longest), plus up to 8 ns between high and low side:
 * 23 ns worst case. Measure both switch nodes on a scope before lowering it.
 * Cost of dead time (GaN conducts backwards at 1.5 V or more): 1.5 V * I * 2 * t_dead * PWM_HZ.   */
#define DEADTIME_SINGLE_NS   21
#define DEADTIME_PARALLEL_NS 20
#define DEADTIME_NS          (DEADTIME_SINGLE_NS + DEADTIME_PARALLEL_NS)
#define DEADTIME_TICKS       NS_TO_TICKS(DEADTIME_NS)
#define DEADTIME_DUTY        ((float)DEADTIME_TICKS / (float)PWM_TICKS)

/* ---- shortest pulse both paralleled bridges are asked to make -------------------------------- */
#define MIN_PULSE_NS         150
#define DUTY_MIN             ((float)NS_TO_TICKS(MIN_PULSE_NS) / (float)PWM_TICKS)
#define DUTY_MAX             0.95f      /* the rest recharges the high-side bootstrap supplies  */

/* ---- when is an INA241 output valid after ITS OWN phase switched? -----------------------------
 * Datasheet SBOSA30: output held 1 us after a common-mode step, then 1 us to settle to 1 %.    */
#define INA241_HOLD_NS       1000
#define INA241_SETTLE_NS     1000
#define CURRENT_VALID_NS     (DEADTIME_NS + INA241_HOLD_NS + INA241_SETTLE_NS)
#define CURRENT_VALID_WINDOW (2.0f * (float)CURRENT_VALID_NS * 1.0e-9f * (float)PWM_HZ)

/* ---- where the ADC samples: both points are the centre of a zero vector (current = average) -- */
#define SAMPLE_VALLEY_TICK   24                         /* all low sides on; 100 ns after 0     */
#define SAMPLE_PEAK_TICK     (PWM_TICKS / 2)            /* all high sides on                    */
#define SAMPLE_VALLEY_S      ((float)SAMPLE_VALLEY_TICK / (float)TIMER_HZ)
#define SAMPLE_PEAK_S        ((float)SAMPLE_PEAK_TICK / (float)TIMER_HZ)
#define SWAP_TICK            (CONTROL_TICKS - 240)      /* new duties are armed 1 us before end */

/* ---- compile-time checks ----------------------------------------------------------------------- */
#define CHECK(name, cond)    _Static_assert(cond, name)
CHECK("PWM_TICKS must be even",                PWM_TICKS % 2 == 0);
CHECK("CONTROL_HZ must be a whole number",     PWM_HZ % PWM_PER_CONTROL == 0);
/* The median phase is always at least a quarter period away from its last edge. That quarter has
 * to be longer than the INA241 needs, or two phases could be invalid at once.                   */
CHECK("INA241 is too slow for this PWM_HZ",    1000000000 / PWM_HZ / 4 >= CURRENT_VALID_NS);
CHECK("INA241 PWM rejection ends at 125 kHz",  PWM_HZ <= 125000);

#endif
