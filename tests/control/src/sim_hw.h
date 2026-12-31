/* sim_hw.h - the HW_* macros of the PC test: a simulated motor instead of the chip. */
#ifndef HW_H_
#define HW_H_

#include <stdbool.h>
#include <stdint.h>

struct sim {
	/* motor and load */
	double id, iq, theta, omega, inertia, load, friction, vbus;
	double enc_offset, enc_dir;
	bool blocked;
	/* timers */
	double active[3], before[3], pending[3]; /* pending <-> active are exchanged, not copied */
	double wrong_start;                      /* largest duty error in the first period after ON */
	uint32_t sample_tick, pending_tick;
	bool bridge_on, tripped, encoder_dead, supply_open;
	/* results */
	int adc[8];
	uint16_t frame[2], next_frame[2];
	unsigned int fresh_samples, two_fresh, wrong_phase_dropped, switches;
	double t, peak_current;
	double id_sum, iq_sum, id_at_sample; /* id_sum: integral over time */
};
extern struct sim sim;

void sim_reset(void);
void sim_run(double seconds);

uint32_t sim_encoder_word(void);
bool sim_encoder_read(uint16_t *angle15);
void sim_encoder_request(void);

#define HW_FAST_CODE
#define HW_CYCLES()              0u
#define HW_ADC(channel)          sim.adc[channel]
#define HW_ENCODER_READ(a)       sim_encoder_read(a)
#define HW_ENCODER_REQUEST()     sim_encoder_request()
#define HW_PWM_WAS_STOPPED()     sim.tripped
#define HW_SUPPLY_GOOD()         (!sim.supply_open)
#define HW_PWM_ON()              do { sim.bridge_on = true; for (int k_ = 0; k_ < 3; k_++) { \
					sim.pending[k_] = 0.5; } } while (0)
#define HW_PWM_OFF()             (sim.bridge_on = false)
#define HW_CLEAR_TRIP()          (sim.tripped = false)
#define HW_PWM_SET_DUTIES(u, v, w) \
	do { sim.pending[0] = (u); sim.pending[1] = (v); sim.pending[2] = (w); } while (0)
#define HW_SAMPLE_AT(tick)       (sim.pending_tick = (tick))
#define HW_BEFORE_SWAP()         true

#endif
