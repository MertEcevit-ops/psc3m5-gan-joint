/*
 * hw.h - the only door between the control code and the chip.
 * fast_loop.c uses nothing but these macros. The PC tests bring their own hw.h.
 */
#ifndef HW_H_
#define HW_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/toolchain.h>

#include "cy_pdl.h"
#include "config/board.h"
#include "config/timing.h"
#include "hw/encoder_frame.h"

/* ---- timers: TCPWM0 group 1, all started by one trigger, so they never drift apart ----------- */
#define TIMER                TCPWM0
#define CNT_U                260u   /* wired straight to P4.0 / P4.1, no trigger matrix between */
#define CNT_V                261u   /* P4.2 / P4.3 */
#define CNT_W                262u   /* P4.4 / P4.5 */
#define CNT_SWAP             258u   /* once per control period: "make the new duties active"    */
#define CNT_ADC              259u   /* once per control period: "sample now"                    */

/* pin macros: PIN_xxx is a name like P4_0, the library adds _PORT and _NUM to it */
#define PORT_NUM(pin)        _CONCAT(pin, _PORT), _CONCAT(pin, _NUM)
#define PIN_SET(pin, value)  Cy_GPIO_Write(PORT_NUM(pin), (value))

#define HW_FAST_CODE         __ramfunc      /* RAM: no flash wait states, no jitter */
#define HW_CYCLES()          (DWT->CYCCNT)

/* For the slow loop: a few instructions the fast loop must not interrupt. Zephyr's own locks do not
 * stop it (zero latency), this does. Keep it far below one control period.                        */
#define WITHOUT_FAST_LOOP(...)                                                                   \
	do {                                                                                     \
		uint32_t primask_ = __get_PRIMASK();                                             \
		__disable_irq();                                                                 \
		__VA_ARGS__                                                                      \
		__set_PRIMASK(primask_);                                                         \
	} while (0)

/* ---- STEP 2 ------------------------------------------------------------------------------------ */
#define HW_ADC(channel)      Cy_HPPASS_SAR_Result_ChannelRead(channel)

/* ---- STEP 3: three 16-bit words sit in the SPI FIFOs, no interrupt and no waiting --------------- */
#define ENC_SPI              SCB3
#define HW_ENCODER_REQUEST()                                                                     \
	do {                                                                                     \
		Cy_SCB_ClearRxFifo(ENC_SPI);                                                     \
		Cy_SCB_WriteTxFifo(ENC_SPI, TLI5012_READ_ANGLE);                                 \
		Cy_SCB_WriteTxFifo(ENC_SPI, 0xFFFFu);                                            \
		Cy_SCB_WriteTxFifo(ENC_SPI, 0xFFFFu);                                            \
	} while (0)

static ALWAYS_INLINE bool HW_ENCODER_READ(uint16_t *angle15)
{
	if (Cy_SCB_GetNumInRxFifo(ENC_SPI) != 3u) {
		return false;
	}
	(void)Cy_SCB_ReadRxFifo(ENC_SPI);                      /* echo of the command */
	uint16_t angle = (uint16_t)Cy_SCB_ReadRxFifo(ENC_SPI);
	uint16_t safety = (uint16_t)Cy_SCB_ReadRxFifo(ENC_SPI);

	return tli5012_decode(angle, safety, angle15);
}

#define HW_SUPPLY_GOOD()     (Cy_GPIO_Read(PORT_NUM(PIN_SUPPLY_GOOD)) != 0u)

/* ---- STEP 4 and 5: the bridge -------------------------------------------------------------------- */
#define HW_PWM_WAS_STOPPED()                                                                     \
	((Cy_TCPWM_PWM_GetStatus(TIMER, CNT_U) & CY_TCPWM_PWM_STATUS_COUNTER_RUNNING) == 0u)

void hw_bridge_on(void);
void hw_bridge_off(void);
void hw_clear_trip(void);
#define HW_PWM_ON()          hw_bridge_on()
#define HW_PWM_OFF()         hw_bridge_off()
#define HW_CLEAR_TRIP()      hw_clear_trip()

/* ---- STEP 11: the high side is on between CC0 and CC1, centred in the period ----------------------- */
#define SET_DUTY(phase, duty)                                                                    \
	do {                                                                                     \
		uint32_t half_ = (uint32_t)((duty) * (0.5f * (float)PWM_TICKS) + 0.5f);          \
		Cy_TCPWM_PWM_SetCompare0BufVal(TIMER, CNT_##phase, PWM_TICKS / 2 - half_);       \
		Cy_TCPWM_PWM_SetCompare1BufVal(TIMER, CNT_##phase, PWM_TICKS / 2 + half_);       \
	} while (0)
#define HW_PWM_SET_DUTIES(du, dv, dw)                                                            \
	do { SET_DUTY(U, du); SET_DUTY(V, dv); SET_DUTY(W, dw); } while (0)
#define HW_SAMPLE_AT(tick)   Cy_TCPWM_PWM_SetCompare0BufVal(TIMER, CNT_ADC, (tick))
#define HW_BEFORE_SWAP()     (Cy_TCPWM_PWM_GetCounter(TIMER, CNT_ADC) < SWAP_TICK)

/* ---- boot order (main.c calls these from top to bottom) ---------------------------------------------- */
void hw_pins_init(void);            /* 1: everything off and defined          */
void hw_timers_init(void);          /* 2: PWM, sample and swap timers         */
bool hw_adc_init(void);             /* 3: ADC, over-current window            */
void hw_encoder_init(void);         /* 4: SPI to the TLI5012B                 */
void hw_protection_init(void);      /* 5: who may stop the PWM without a CPU  */
void hw_start(void);                /* 6: interrupt on, all timers at once    */

void hw_request_temperature(void);
float hw_read_temperature(void);         /* power stage, the hotter of two sensors          */
float hw_read_battery(void);
float hw_read_motor_temperature(void);   /* winding, or NO_SENSOR_C                         */

#endif
