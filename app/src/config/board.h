/*
 * board.h - what is soldered on the board.
 *
 * Pin map: Infineon REF_HUMA_MTR_48V_25A (PSC3M5FDS2LHQ1, 256 KB flash).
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
#define VBUS_DIVIDER         0.0519333f                 /* as on the reference board           */
#define AMPS_PER_COUNT       (ADC_VREF / (ADC_COUNTS * SHUNT_OHM * INA241_GAIN))
#define VOLTS_PER_COUNT      (ADC_VREF / (ADC_COUNTS * VBUS_DIVIDER))
#define CURRENT_RANGE_A      ((ADC_VREF * 0.5f - INA241_SWING_MARGIN) / (SHUNT_OHM * INA241_GAIN))

/* ---- NTC on the power stage (10 k, B = 3950, 10 k pull-up): check against the real part ----- */
#define NTC_R25_OHM          10000.0f
#define NTC_BETA             3950.0f
#define NTC_PULLUP_OHM       10000.0f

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
#define PIN_BRIDGE_ENABLE    P2_0   /* Infineon's bridges: high = awake. LMG2100: not connected */
#define PIN_FAULT_N          P8_0   /* low  = stop. Pulled up; free for a fault output          */
#define PIN_ENC_ENABLE_N     P4_7   /* low  = encoder powered                                   */
#define PIN_ENC_MOSI         P5_0   /* tied to MISO: the TLI5012B has one data wire             */
#define PIN_ENC_MISO         P5_1
#define PIN_ENC_CLK          P5_2
#define PIN_ENC_CS           P5_3
#define PIN_LED_RED          P2_1   /* on = fault, blinking = running, off = idle        */

/* ---- ADC channels --------------------------------------------------------------------------- */
#define ADC_CH_IU            0
#define ADC_CH_IV            1
#define ADC_CH_IW            2
#define ADC_CH_VBUS          4
#define ADC_MUX_TEMP         2      /* muxed sampler 2, input 0 = channel 20                   */
#define ADC_CH_TEMP          20

#endif
