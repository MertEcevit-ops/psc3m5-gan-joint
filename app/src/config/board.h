/*
 * board.h - what is soldered on the board.
 *
 * Written for the GaN joint board rev 0.5. Its pin map follows Infineon's REF_HUMA_MTR_48V_25A
 * (PSC3M5FDS2LHQ1, 256 KB flash).
 * Power stage: TI LMG2100R044 GaN half bridges, TWO IN PARALLEL per phase.
 * Current sense: one shunt + INA241 in the wire of each phase, instead of the TMR sensors.
 */
#ifndef BOARD_H_
#define BOARD_H_

/* ---- phase current: shunt in the motor wire + INA241A4 ------------------------------------ */
#define SHUNT_OHM            0.0002f  /* 0.2 mOhm: 0.5 W at 50 A rms                            */
#define INA241_GAIN          100.0f   /* A1 10, A2 20, A3 50, A4 100, A5 200 V/V               */
#define INA241_SWING_MARGIN  0.2f     /* [V] output stays this far from the 3.3 V rail         */
#define CURRENT_POLARITY     (+1.0f)  /* +1: current INTO the motor raises the output          */

/* ---- analog scaling ----------------------------------------------------------------------- */
#define ADC_VREF             3.3f
#define ADC_COUNTS           4096.0f
#define ADC_MID_COUNTS       2048
#define VBUS_DIVIDER         (12.0f / (220.0f + 12.0f)) /* R45, R46. BEFORE the supply switch: use
							  * PIN_SUPPLY_GOOD to know about the bridge */
#define AMPS_PER_COUNT       (ADC_VREF / (ADC_COUNTS * SHUNT_OHM * INA241_GAIN))
#define VOLTS_PER_COUNT      (ADC_VREF / (ADC_COUNTS * VBUS_DIVIDER))
#define CURRENT_RANGE_A      ((ADC_VREF * 0.5f - INA241_SWING_MARGIN) / (SHUNT_OHM * INA241_GAIN))

/* ---- three NTCs, each with a 10 k pull-up: TH1 between the half bridges of U and V, TH2 between V
 * and W, and plug J3 for one in the motor winding. Nothing in J3 reads as "colder than possible".                                  */
#define NTC_R25_OHM          10000.0f
#define NTC_BETA             3950.0f
#define NTC_PULLUP_OHM       10000.0f
#define NTC_OPEN_COUNTS      4000       /* above: no sensor connected                          */

/* ---- the six gate signals: pin, and the timer output wired to it ------------------------------
 * Each signal drives the same input of BOTH paralleled half bridges.                             */
#define GATE_LIST(X)                                                                             \
	X(P4_0, P4_0_TCPWM0_LINE260)         /* U high side */                                   \
	X(P4_1, P4_1_TCPWM0_LINE_COMPL260)   /* U low side  */                                   \
	X(P4_2, P4_2_TCPWM0_LINE261)         /* V high side */                                   \
	X(P4_3, P4_3_TCPWM0_LINE_COMPL261)   /* V low side  */                                   \
	X(P4_4, P4_4_TCPWM0_LINE262)         /* W high side */                                   \
	X(P4_5, P4_5_TCPWM0_LINE_COMPL262)   /* W low side  */

/* ---- other pins ----------------------------------------------------------------------------- */
#define PIN_SUPPLY_SWITCH    P0_1   /* high = supply switch (LM5069) closed                    */
#define PIN_SUPPLY_GOOD      P1_0   /* high = that switch is fully on (its PGD output)         */
#define PIN_BRAKE            P0_0   /* high = 12 V on the holding brake (J2): brake released   */
#define PIN_FAULT_N          P8_0   /* low  = stop. Pulled up; free for a fault output          */
#define PIN_ENC_ENABLE_N     P4_7   /* low  = encoder powered                                   */
#define PIN_ENC_MOSI         P5_0   /* through 470 Ohm to the one data wire of the encoder ...   */
#define PIN_ENC_MISO         P5_1   /* ... which is read here                                   */
#define PIN_ENC_CLK          P5_2
#define PIN_ENC_CS           P5_3
#define PIN_LED_RED          P2_1   /* on = fault, blinking = running, off = idle        */

/* ---- ADC channels --------------------------------------------------------------------------- */
#define ADC_CH_IU            0
#define ADC_CH_IV            1
#define ADC_CH_IW            2
#define ADC_CH_VBUS          3      /* bridge voltage, behind the supply switch                */
#define ADC_CH_VBAT          4      /* battery voltage, before it                              */
#define ADC_MUX_TEMP         2      /* muxed sampler 2, input 0 = channel 20                   */
#define ADC_CH_TEMP          20
#define ADC_MUX_TEMP2        1      /* muxed sampler 1, input 0 = channel 16                   */
#define ADC_CH_TEMP2         16
#define ADC_MUX_MOTOR_TEMP   0      /* muxed sampler 0, input 0 = channel 12                   */
#define ADC_CH_MOTOR_TEMP    12

#endif
