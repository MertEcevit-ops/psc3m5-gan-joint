/*
 * sim_motor.c - PMSM, inverter with dead time, INA241 with its blind time, 15-bit encoder.
 *
 * The blind time is worked out here from the simulated switching edges, independently of the
 * firmware. A current read too soon gets a gross error of 25 A, so a wrong choice cannot hide.
 */
#include <math.h>
#include <string.h>

#include "config/board.h"
#include "config/timing.h"
#include "config/motor.h"
#include "hw/encoder_frame.h"

struct sim sim;
extern void fast_loop(void);

#define SUBSTEPS   80
#define T_CONTROL  (1.0 / CONTROL_HZ)
#define T_PWM      (1.0 / PWM_HZ)
#define PH(k)      ((k) * 2.0 * 3.14159265358979 / 3.0)

void sim_reset(void)
{
	memset(&sim, 0, sizeof(sim));
	sim.inertia = 3.4e-4;     /* rotor of the motor in motor.h */
	sim.friction = 2.0e-4;
	sim.vbus = 48.0;
	sim.enc_dir = 1.0;
	sim.sample_tick = sim.pending_tick = SAMPLE_VALLEY_TICK;
	for (int k = 0; k < 3; k++) {
		sim.active[k] = sim.before[k] = sim.pending[k] = 0.5;
	}
}

static double phase_current(int k)
{
	double e = POLE_PAIRS * sim.theta - PH(k);

	return sim.bridge_on ? sim.id * cos(e) - sim.iq * sin(e) : 0.0;
}

static void advance(double seconds, const double duty[3], int steps)
{
	double dt = seconds / steps, r = PHASE_R_OHM, l = PHASE_L_H, flux = FLUX_WB;

	for (int n = 0; n < steps; n++) {
		double torque = -sim.load - sim.friction * sim.omega;

		if (sim.bridge_on) {
			double v[3], mean = 0.0, vd = 0.0, vq = 0.0;

			for (int k = 0; k < 3; k++) { /* dead time takes voltage from whoever pushes */
				double loss = (double)DEADTIME_DUTY * tanh(phase_current(k) / 0.2);

				v[k] = (duty[k] - loss) * sim.vbus;
				mean += v[k] / 3.0;
			}
			for (int k = 0; k < 3; k++) {
				double e = POLE_PAIRS * sim.theta - PH(k);

				vd += 2.0 / 3.0 * (v[k] - mean) * cos(e);
				vq -= 2.0 / 3.0 * (v[k] - mean) * sin(e);
			}
			double we = POLE_PAIRS * sim.omega;
			double did = (vd - r * sim.id + we * l * sim.iq) / l;
			double diq = (vq - r * sim.iq - we * (l * sim.id + flux)) / l;

			sim.id += did * dt;
			sim.iq += diq * dt;
			torque += (double)KT_NM_PER_A * sim.iq; /* less than 1.5 * p * flux * iq: losses */
			sim.peak_current = fmax(sim.peak_current, hypot(sim.id, sim.iq));
		} else {
			sim.id = sim.iq = 0.0;
		}
		if (sim.blocked) {
			sim.omega = 0.0;
		} else {
			sim.omega += torque / sim.inertia * dt;
			sim.theta += sim.omega * dt;
		}
		sim.t += dt;
		sim.id_sum += sim.id * dt;
		sim.iq_sum += sim.iq * dt;
	}
}

static void sample(bool peak)
{
	int fresh = 0;

	for (int k = 0; k < 3; k++) {
		double quiet = 0.5 * T_PWM * (peak ? sim.active[k] : 1.0 - sim.before[k]);
		double amps = phase_current(k);

		if (sim.bridge_on && quiet < CURRENT_VALID_NS * 1e-9 * 0.999) {
			amps += (k == 1) ? -25.0 : 25.0;
			fresh++;
		}
		double counts = ADC_MID_COUNTS + 7 * (k - 1) + amps / (double)AMPS_PER_COUNT;

		sim.adc[k] = (int)lrint(fmin(fmax(counts, 0.0), 4095.0));
	}
	sim.adc[ADC_CH_VBUS] = (int)lrint(sim.vbus / (double)VOLTS_PER_COUNT);
	sim.fresh_samples += fresh > 0;
	sim.two_fresh += fresh > 1;
}

void sim_encoder_request(void)
{
	double turns = (sim.enc_dir * sim.theta + sim.enc_offset) / (2.0 * 3.14159265358979);
	uint16_t angle = 0x8000u | (uint16_t)((uint32_t)floor((turns - floor(turns)) * 32768.0) & 0x7FFFu);

	sim.next_frame[0] = angle;
	sim.next_frame[1] = 0x7000u | tli5012_crc(TLI5012_READ_ANGLE, angle);
}

bool sim_encoder_read(uint16_t *angle15)
{
	return !sim.encoder_dead && tli5012_decode(sim.frame[0], sim.frame[1], angle15);
}

void sim_run(double seconds)
{
	for (double end = sim.t + seconds; sim.t < end;) {
		/* period boundary: the timers take over what the last loop wrote */
		memcpy(sim.before, sim.active, sizeof(sim.active));
		memcpy(sim.active, sim.pending, sizeof(sim.active));
		memcpy(sim.pending, sim.before, sizeof(sim.active));
		sim.switches += sim.sample_tick != sim.pending_tick;
		sim.sample_tick = sim.pending_tick;

		bool peak = sim.sample_tick == SAMPLE_PEAK_TICK;
		double first = peak ? 0.5 * T_PWM : 0.0;

		if (peak) {
			advance(first, sim.active, 10);
		}
		sample(peak);
		sim.id_at_sample = sim.id;
		memcpy(sim.frame, sim.next_frame, sizeof(sim.frame));
		bool was_on = sim.bridge_on;

		fast_loop();
		for (int k = 0; k < 3 && sim.bridge_on && !was_on; k++) {
			sim.wrong_start = fmax(sim.wrong_start, fabs(sim.active[k] - 0.5));
		}
		advance(T_CONTROL - first, sim.active, SUBSTEPS);
	}
}
