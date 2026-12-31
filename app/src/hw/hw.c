/*
 * hw.c - sets up the chip, in the order it is called at boot. Runs once, then the hardware runs
 * by itself: timer -> ADC -> interrupt -> fast_loop() -> timer.
 *
 * Zephyr has no driver for PWM with dead time or for a timer-triggered ADC on this chip, so these
 * blocks are set up with Infineon's own low-level library (PDL), which Zephyr ships.
 */
#include <math.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

#include "config/limits.h"
#include "config/motor.h"
#include "control/foc_macros.h"
#include "control/joint.h"
#include "hw/hw.h"

/* ================================================================================================= */
/* 1: pins - gates low, safety switch open, encoder powered                                          */
/* ================================================================================================= */
#define PIN_OUTPUT(pin, value)                                                                   \
	Cy_GPIO_Pin_FastInit(PORT_NUM(pin), CY_GPIO_DM_STRONG_IN_OFF, (value), HSIOM_SEL_GPIO)
#define GATE_INIT_LOW(pin, timer_output)  PIN_OUTPUT(pin, 0u);

void hw_pins_init(void)
{
	GATE_LIST(GATE_INIT_LOW)
	PIN_OUTPUT(PIN_SUPPLY_SWITCH, 0u);
	PIN_OUTPUT(PIN_BRAKE, 0u);
	Cy_GPIO_Pin_FastInit(PORT_NUM(PIN_SUPPLY_GOOD), CY_GPIO_DM_HIGHZ, 1u, HSIOM_SEL_GPIO); /* R51 pulls up */
	PIN_OUTPUT(PIN_ENC_ENABLE_N, 0u);
	PIN_OUTPUT(PIN_LED_RED, 0u);
	Cy_GPIO_Pin_FastInit(PORT_NUM(PIN_FAULT_N), CY_GPIO_DM_PULLUP, 1u, P8_0_PERI_TR_IO_INPUT38);
}

/* ================================================================================================= */
/* 2: timers                                                                                         */
/* ================================================================================================= */
/* trigger lines into the timers */
#define ON_START             CY_TCPWM_INPUT_TRIG(1)   /* from software: all counters at once    */
#define ON_SWAP              CY_TCPWM_INPUT_TRIG(5)   /* from CNT_SWAP: new values from now on   */
#define ON_KILL_ADC          CY_TCPWM_INPUT_TRIG(0)   /* from the ADC over-current window        */
#define ON_KILL_PIN          CY_TCPWM_INPUT_TRIG(4)   /* from the fault pin P8.0                 */

/* what all five counters have in common: count 0 .. ticks-1, start and stop together */
#define COUNTER_COMMON(ticks)                                                                    \
	.clockPrescaler = CY_TCPWM_PWM_PRESCALER_DIVBY_1, .runMode = CY_TCPWM_PWM_CONTINUOUS,     \
	.period0 = (ticks) - 1u, .period1 = (ticks) - 1u,                                        \
	.interruptSources = CY_TCPWM_INT_NONE,                                                   \
	.startInput = ON_START, .startInputMode = CY_TCPWM_INPUT_RISINGEDGE,                     \
	.countInput = CY_TCPWM_INPUT_1, .countInputMode = CY_TCPWM_INPUT_LEVEL,                  \
	.reloadInput = CY_TCPWM_INPUT_0, .reloadInputMode = CY_TCPWM_INPUT_RISINGEDGE,           \
	.compare0MatchUp = true, .trigger0Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,              \
	.buffer_swap_enable = false, .dithering_mode = CY_TCPWM_DITHERING_DISABLE,                \
	.period_dithering_value = 128u, .duty_dithering_value = 128u,                            \
	.limiter = CY_TCPWM_DITHERING_LIMITER_7

/* output high between compare 0 and compare 1; the other output is its opposite, minus dead time */
static const cy_stc_tcpwm_pwm_config_t phase_config = {
	COUNTER_COMMON(PWM_TICKS),
	.pwmMode = CY_TCPWM_PWM_MODE_DEADTIME,
	.pwmAlignment = CY_TCPWM_PWM_ASYMMETRIC_CC0_CC1_ALIGN,
	.deadTimeClocks = DEADTIME_TICKS, .deadTimeClocks_linecompl_out = DEADTIME_TICKS,
	.deadTimeClocksBuff = DEADTIME_TICKS, .deadTimeClocksBuff_linecompl_out = DEADTIME_TICKS,
	.compare0 = PWM_TICKS / 4, .compare1 = PWM_TICKS / 4,           /* 50 % ...            */
	.compare2 = PWM_TICKS * 3 / 4, .compare3 = PWM_TICKS * 3 / 4,   /* ... until told else */
	.enableCompareSwap = true, .enableCompare1Swap = true, .compare1MatchUp = true,
	.swapInput = ON_SWAP, .swapInputMode = CY_TCPWM_INPUT_RISINGEDGE,
	.killMode = CY_TCPWM_PWM_STOP_ON_KILL, .immediateKill = true,
	.killInput = ON_KILL_ADC, .killInputMode = CY_TCPWM_INPUT_LEVEL,
	.kill1Input = ON_KILL_PIN, .kill1InputMode = CY_TCPWM_INPUT_LEVEL,
	.pwmOnDisable = CY_TCPWM_PWM_OUTPUT_LOW,
	.kill_line_polarity = CY_TCPWM_LINEOUT_AND_LINECMPOUT_IS_LOW,   /* stopped = both off  */
	.line_out_sel = CY_TCPWM_OUTPUT_PWM_SIGNAL,
	.line_out_sel_buff = CY_TCPWM_OUTPUT_PWM_SIGNAL,
	.linecompl_out_sel = CY_TCPWM_OUTPUT_INVERTED_PWM_SIGNAL,
	.linecompl_out_sel_buff = CY_TCPWM_OUTPUT_INVERTED_PWM_SIGNAL,
	.trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
};

/* a counter that only sends a trigger at `tick`, once per control period */
#define TICK_CONFIG(tick, swap_input)                                                            \
	{                                                                                        \
		COUNTER_COMMON(CONTROL_TICKS),                                                   \
		.pwmMode = CY_TCPWM_PWM_MODE_PWM, .pwmAlignment = CY_TCPWM_PWM_LEFT_ALIGN,       \
		.compare0 = (tick), .compare1 = (tick), .enableCompareSwap = true,               \
		.swapInput = (swap_input), .swapInputMode = CY_TCPWM_INPUT_RISINGEDGE,           \
		.killMode = CY_TCPWM_PWM_STOP_ON_KILL,                                           \
		.killInput = CY_TCPWM_INPUT_0, .killInputMode = CY_TCPWM_INPUT_LEVEL,            \
		.kill1Input = CY_TCPWM_INPUT_0, .kill1InputMode = CY_TCPWM_INPUT_LEVEL,          \
		.line_out_sel = CY_TCPWM_OUTPUT_PWM_SIGNAL,                                      \
		.line_out_sel_buff = CY_TCPWM_OUTPUT_PWM_SIGNAL,                                 \
		.linecompl_out_sel = CY_TCPWM_OUTPUT_INVERTED_PWM_SIGNAL,                        \
		.linecompl_out_sel_buff = CY_TCPWM_OUTPUT_INVERTED_PWM_SIGNAL,                   \
		.trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_CC0_MATCH,                              \
	}
static const cy_stc_tcpwm_pwm_config_t adc_tick_config = TICK_CONFIG(SAMPLE_VALLEY_TICK, ON_SWAP);
static const cy_stc_tcpwm_pwm_config_t swap_tick_config = TICK_CONFIG(SWAP_TICK, CY_TCPWM_INPUT_0);

#define COUNTER_LIST(X)                                                                          \
	X(CNT_U, phase_config) X(CNT_V, phase_config) X(CNT_W, phase_config)                     \
	X(CNT_ADC, adc_tick_config) X(CNT_SWAP, swap_tick_config)

#define COUNTER_CLOCK(cnt, config)                                                               \
	Cy_SysClk_PeriPclkAssignDivider((en_clk_dst_t)(PCLK_TCPWM0_CLOCK_COUNTER_EN256 +         \
						       ((cnt) - 256u)), CY_SYSCLK_DIV_8_BIT, 0u);
#define COUNTER_INIT(cnt, config)                                                                \
	(void)Cy_TCPWM_PWM_Init(TIMER, (cnt), &(config));                                        \
	Cy_TCPWM_PWM_Enable(TIMER, (cnt));
#define COUNTER_STOP(cnt, config)    Cy_TCPWM_PWM_Disable(TIMER, (cnt));

#define CONNECT(from, to, invert, type)                                                          \
	(void)Cy_TrigMux_Connect((from), (to), (invert), (type))

HW_FAST_CODE static void timers_start_together(void)
{
	(void)Cy_TrigMux_SwTrigger(TRIG_OUT_MUX_9_TCPWM0_TR_IN1, CY_TRIGGER_TWO_CYCLES);
}

void hw_timers_init(void)
{
	/* 240 MHz straight to all counters */
	(void)Cy_SysClk_PeriPclkDisableDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN256, CY_SYSCLK_DIV_8_BIT, 0u);
	(void)Cy_SysClk_PeriPclkSetDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN256, CY_SYSCLK_DIV_8_BIT, 0u, 0u);
	(void)Cy_SysClk_PeriPclkEnableDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN256, CY_SYSCLK_DIV_8_BIT, 0u);
	COUNTER_LIST(COUNTER_CLOCK)

	/* CNT_SWAP -> "new values from now on" of all counters,  CNT_ADC -> ADC start */
	CONNECT(TRIG_IN_MUX_10_TCPWM0_GRP1_OUT1_2, TRIG_OUT_MUX_10_TCPWM0_TR_IN5, false, TRIGGER_TYPE_EDGE);
	CONNECT(TRIG_IN_MUX_14_TCPWM0_GRP1_OUT1_3, TRIG_OUT_MUX_14_PASS_TR_A_IN0, false, TRIGGER_TYPE_EDGE);

	COUNTER_LIST(COUNTER_INIT)
}

/* ================================================================================================= */
/* 3: ADC - three currents and both voltages at the same instant, temperature when asked                */
/* ================================================================================================= */
#define TRIP_COUNTS          ((int32_t)(I_TRIP_A / AMPS_PER_COUNT))

/* outside this window = over-current; the ADC checks every sample itself */
static const cy_stc_hppass_sar_limit_t current_window = {
	.cond = CY_HPPASS_SAR_COND_OUTSIDE,
	.low = ADC_MID_COUNTS - TRIP_COUNTS, .high = ADC_MID_COUNTS + TRIP_COUNTS,
};
static const cy_stc_hppass_sar_chan_t current_channel = {
	.avg = CY_HPPASS_SAR_AVG_DISABLED, .limit = CY_HPPASS_SAR_LIMIT_0, .result = true,
	.fifo = CY_HPPASS_FIFO_DISABLED,
};
static const cy_stc_hppass_sar_chan_t plain_channel = {
	.avg = CY_HPPASS_SAR_AVG_DISABLED, .limit = CY_HPPASS_SAR_LIMIT_DISABLED, .result = true,
	.fifo = CY_HPPASS_FIFO_DISABLED,
};
/* group 0: started by CNT_ADC. All its samplers hold at the same moment. */
static const cy_stc_hppass_sar_grp_t control_group = {
	.dirSampMsk = BIT(ADC_CH_IU) | BIT(ADC_CH_IV) | BIT(ADC_CH_IW) | BIT(ADC_CH_VBUS) | BIT(ADC_CH_VBAT),
	.trig = CY_HPPASS_SAR_TRIG_0, .sampTime = CY_HPPASS_SAR_SAMP_TIME_0, .priority = true,
};
/* group 1: started by software, long sampling for the high-impedance NTC dividers */
static const cy_stc_hppass_sar_grp_t temperature_group = {
	.muxSampMsk = BIT(ADC_MUX_TEMP) | BIT(ADC_MUX_TEMP2) | BIT(ADC_MUX_MOTOR_TEMP),
	.trig = CY_HPPASS_SAR_TRIG_1, .sampTime = CY_HPPASS_SAR_SAMP_TIME_1, .priority = false,
};
static const cy_stc_hppass_sar_t adc_config = {
	.vref = CY_HPPASS_SAR_VREF_VDDA,
	.offsetCal = true, .linearCal = true, .gainCal = true, .aroute = true,
	.dirSampEnMsk = BIT(ADC_CH_IU) | BIT(ADC_CH_IV) | BIT(ADC_CH_IW) | BIT(ADC_CH_VBUS) | BIT(ADC_CH_VBAT),
	.muxSampEnMsk = BIT(ADC_MUX_TEMP) | BIT(ADC_MUX_TEMP2) | BIT(ADC_MUX_MOTOR_TEMP),
	.holdCount = 32u,
	.sampTime = { 24u, 240u, 32u },      /* [ADC clocks]: 100 ns for currents, 1 us for the NTC */
	.chan = { [ADC_CH_IU] = &current_channel, [ADC_CH_IV] = &current_channel,
		  [ADC_CH_IW] = &current_channel, [ADC_CH_VBUS] = &plain_channel,
		  [ADC_CH_VBAT] = &plain_channel, [ADC_CH_TEMP2] = &plain_channel,
		  [ADC_CH_TEMP] = &plain_channel, [ADC_CH_MOTOR_TEMP] = &plain_channel },
	.grp = { &control_group, &temperature_group },
	.limit = { &current_window },
};
/* the analog block starts itself: wait until ready, switch the ADC on, stop */
static const cy_stc_hppass_ac_stt_t analog_startup[] = {
	{ .condition = CY_HPPASS_CONDITION_BLOCK_READY, .action = CY_HPPASS_ACTION_WAIT_FOR,
	  .count = 1u, .sarUnlock = true, .sarEnable = true },
	{ .condition = CY_HPPASS_CONDITION_FALSE, .action = CY_HPPASS_ACTION_STOP, .count = 1u },
};
static const cy_stc_hppass_cfg_t analog_config = {
	.ac = { .sttEntriesNum = ARRAY_SIZE(analog_startup), .stt = analog_startup,
		.startupClkDiv = 24u,        /* start-up times as recommended by Infineon */
		.startup = { { .count = 200u, .sar = true, .csgChan = true },
			     { .count = 50u, .csgSlice = true }, { .csgReady = true } } },
	.sar = &adc_config,
	.trigIn = { { .type = CY_HPPASS_TR_HW_A, .hwMode = CY_HPPASS_PULSE_ON_POS_SINGLE_SYNC },
		    { .type = CY_HPPASS_TR_FW_PULSE } },
	.trigLevel = { { .limitMsk = BIT(0) } },   /* current window -> level output 0 */
};

bool hw_adc_init(void)
{
	return Cy_HPPASS_Init(&analog_config) == CY_HPPASS_SUCCESS &&
	       Cy_HPPASS_AC_Start(0u, 1000u) == CY_HPPASS_SUCCESS;
}

/* ================================================================================================= */
/* 4: encoder - 16-bit words at 8 Mbit/s, three words per frame                                      */
/* ================================================================================================= */
#define ENC_SPI_OVERSAMPLE   10u          /* 80 MHz / 10 = 8 Mbit/s */

static const cy_stc_scb_spi_config_t encoder_config = {
	.spiMode = CY_SCB_SPI_MASTER, .subMode = CY_SCB_SPI_MOTOROLA,
	.sclkMode = CY_SCB_SPI_CPHA1_CPOL0, .parity = CY_SCB_SPI_PARITY_NONE,
	.oversample = ENC_SPI_OVERSAMPLE, .rxDataWidth = 16u, .txDataWidth = 16u,
	.enableMsbFirst = true, .enableMisoLateSample = true,
	.ssPolarity = CY_SCB_SPI_ACTIVE_LOW, .ssSetupDelay = true, .ssHoldDelay = true,
	.ssInterFrameDelay = true,
};

void hw_encoder_init(void)
{
	/* One shared data wire and no pull-up on the board, so MOSI drives both ways. While the encoder
	 * answers we send ones: MOSI is then a 470 Ohm pull-up that the encoder easily pulls low.     */
	Cy_GPIO_Pin_FastInit(PORT_NUM(PIN_ENC_MOSI), CY_GPIO_DM_STRONG_IN_OFF, 1u, P5_0_SCB3_SPI_MOSI);
	Cy_GPIO_Pin_FastInit(PORT_NUM(PIN_ENC_MISO), CY_GPIO_DM_HIGHZ, 1u, P5_1_SCB3_SPI_MISO);
	Cy_GPIO_Pin_FastInit(PORT_NUM(PIN_ENC_CLK), CY_GPIO_DM_STRONG_IN_OFF, 0u, P5_2_SCB3_SPI_CLK);
	Cy_GPIO_Pin_FastInit(PORT_NUM(PIN_ENC_CS), CY_GPIO_DM_STRONG_IN_OFF, 1u, P5_3_SCB3_SPI_SELECT0);

	(void)Cy_SysClk_PeriPclkDisableDivider(PCLK_SCB3_CLOCK_SCB_EN, CY_SYSCLK_DIV_8_BIT, 3u);
	(void)Cy_SysClk_PeriPclkSetDivider(PCLK_SCB3_CLOCK_SCB_EN, CY_SYSCLK_DIV_8_BIT, 3u, 0u);
	(void)Cy_SysClk_PeriPclkEnableDivider(PCLK_SCB3_CLOCK_SCB_EN, CY_SYSCLK_DIV_8_BIT, 3u);
	(void)Cy_SysClk_PeriPclkAssignDivider(PCLK_SCB3_CLOCK_SCB_EN, CY_SYSCLK_DIV_8_BIT, 3u);

	(void)Cy_SCB_SPI_Init(ENC_SPI, &encoder_config, NULL);
	Cy_SCB_SPI_SetActiveSlaveSelect(ENC_SPI, CY_SCB_SPI_SLAVE_SELECT0);
	Cy_SCB_SPI_Enable(ENC_SPI);
}

/* ================================================================================================= */
/* 5: protection - both paths switch all six gates off without the CPU                               */
/* ================================================================================================= */
void hw_protection_init(void)
{
	CONNECT(TRIG_IN_MUX_9_PASS_LEVEL0, TRIG_OUT_MUX_9_TCPWM0_TR_IN0, false, TRIGGER_TYPE_LEVEL);
	CONNECT(TRIG_IN_MUX_10_HSIOM_TR_OUT38, TRIG_OUT_MUX_10_TCPWM0_TR_IN4, true, TRIGGER_TYPE_LEVEL);
}

/* ================================================================================================= */
/* 6: go                                                                                             */
/* ================================================================================================= */
#define CONTROL_IRQ          pass_interrupt_sar_entry_done_0_IRQn

extern void fast_loop(void);

/* Not a Zephyr interrupt: it may not call the kernel, and the kernel can never delay it. */
ISR_DIRECT_DECLARE(control_isr)
{
	Cy_HPPASS_SAR_Result_ClearInterrupt(CY_HPPASS_INTR_SAR_RESULT_GROUP_0);
	fast_loop();
	return 0;
}

void hw_start(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* cycle counter for loop_cycles */
	DWT->CYCCNT = 0u;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	PIN_SET(PIN_SUPPLY_SWITCH, 1u);           /* takes ~0.2 s, then PIN_SUPPLY_GOOD rises */
	hw_request_temperature();
	Cy_HPPASS_SAR_Result_SetInterruptMask(CY_HPPASS_INTR_SAR_RESULT_GROUP_0);
	IRQ_DIRECT_CONNECT(CONTROL_IRQ, 0, control_isr, IRQ_ZERO_LATENCY);
	irq_enable(CONTROL_IRQ);
	timers_start_together();
}

/* ================================================================================================= */
/* called from the fast loop                                                                         */
/* ================================================================================================= */
#define GATE_TO_TIMER(pin, timer_output)  Cy_GPIO_SetHSIOM(PORT_NUM(pin), timer_output);
#define GATE_TO_LOW(pin, timer_output)    Cy_GPIO_SetHSIOM(PORT_NUM(pin), HSIOM_SEL_GPIO);

HW_FAST_CODE void hw_bridge_on(void)
{
	HW_PWM_SET_DUTIES(0.5f, 0.5f, 0.5f);
	GATE_LIST(GATE_TO_TIMER)
}

/* The pins fall back to their GPIO value, which is always 0. The timers keep running. */
HW_FAST_CODE void hw_bridge_off(void)
{
	GATE_LIST(GATE_TO_LOW)
}

/* after a hardware stop the counters stand still: restart all five together */
void hw_clear_trip(void)
{
	Cy_HPPASS_SAR_Limit_ClearStatus(BIT(0));
	if (HW_PWM_WAS_STOPPED()) {
		COUNTER_LIST(COUNTER_STOP)
		COUNTER_LIST(COUNTER_INIT)
		timers_start_together();
	}
}

/* ================================================================================================= */
/* called from the slow loop                                                                         */
/* ================================================================================================= */
void hw_request_temperature(void)
{
	Cy_HPPASS_SetFwTriggerPulse(BIT(1));
}

static float ntc_to_celsius(uint32_t counts)
{
	float share = CLAMP((float)counts / ADC_COUNTS, 0.001f, 0.999f);
	float ohm = NTC_PULLUP_OHM * share / (1.0f - share);

	return 1.0f / (1.0f / 298.15f + logf(ohm / NTC_R25_OHM) / NTC_BETA) - 273.15f;
}

float hw_read_temperature(void)
{
	float uv = ntc_to_celsius(HW_ADC(ADC_CH_TEMP)), vw = ntc_to_celsius(HW_ADC(ADC_CH_TEMP2));

	return MAX2(uv, vw);
}

float hw_read_battery(void)
{
	return (float)HW_ADC(ADC_CH_VBAT) * VOLTS_PER_COUNT;
}

float hw_read_motor_temperature(void)
{
	uint32_t counts = HW_ADC(ADC_CH_MOTOR_TEMP);

	return counts > NTC_OPEN_COUNTS ? NO_SENSOR_C : ntc_to_celsius(counts);
}
