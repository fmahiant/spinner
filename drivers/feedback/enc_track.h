/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Absolute (single turn) encoder tracking: a type-2 PLL updated at the
 * sensor sample rate and extrapolated at the regulation rate, plus the
 * electrical offset / direction / pole pairs alignment.
 *
 * No Zephyr dependencies (host testable). Angles in mechanical turns
 * (0..1), electrical angles in degrees.
 */

#ifndef SPINNER_DRIVERS_FEEDBACK_ENC_TRACK_H_
#define SPINNER_DRIVERS_FEEDBACK_ENC_TRACK_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

enum enc_track_state {
	/** Current vector held at 0 deg el., rotor settling. */
	ENC_TRACK_ALIGN_HOLD,
	/** Current vector turned by one electrical turn, then held. */
	ENC_TRACK_ALIGN_TURN,
	/** Electrical angle from the encoder. */
	ENC_TRACK_RUN,
	/** Measured travel did not match one electrical turn. */
	ENC_TRACK_ALIGN_FAILED,
};

struct enc_track_cfg {
	/** PLL correction gains per sample (2 zeta wn Ts, wn^2 Ts). */
	float alpha;
	float beta;
	/** Sensor delay added to the sample age (s). */
	float latency;
	/** Motor pole pairs. */
	uint32_t pole_pairs;
	/**
	 * Duration of each alignment step (s). The rotor position is the mean
	 * angle over the second half of a step: a low friction rotor keeps
	 * swinging around the held angle, the mean is its rest position.
	 */
	float align_step;
	/** Samples needed before the PLL output is trusted. */
	uint32_t settle;
	/**
	 * Glitch gate (turns, 0 = off): once settled, a sample further than
	 * this from the prediction is ignored, up to gate_max in a row (then
	 * accepted, so that a real jump is eventually followed). Analog
	 * outputs pass through intermediate levels at the 0/360 deg wrap.
	 */
	float gate;
	uint32_t gate_max;
};

struct enc_track {
	enum enc_track_state state;
	/** Alignment done (kept across resets). */
	bool calibrated;
	/** Encoder direction w.r.t. electrical angle (+1/-1). */
	float dir;
	/** Electrical angle at encoder zero (deg). */
	float offset;
	/** PLL: mechanical angle (turns) and speed (turns/s). */
	float theta_m;
	float omega_m;
	/**
	 * Unwrapped mechanical angle during alignment (turns), starting from
	 * the first sample.
	 */
	float theta_u;
	/** Samples since reset. */
	uint32_t n_meas;
	/** Consecutive samples rejected by the glitch gate. */
	uint32_t rejects;
	/** Time in the current state (s). */
	float t;
	/** Alignment averaging. */
	float avg_sum;
	uint32_t avg_n;
	/** Mean unwrapped angle of the hold step. */
	float m0;
	/** Measured travel / expected travel of the last alignment. */
	float ratio;
	/** Output electrical angle (deg, 0..360). */
	float eangle;
};

/*
 * The current loop applies the reference along q (angle + 90 deg): reporting
 * a - 90 deg puts the current vector, and so the rotor d axis, at a.
 */
#define ENC_TRACK_HOLD(a) ((a) < 90.0f ? (a) + 270.0f : (a) - 90.0f)

/** Accepted travel error (fraction): detects pole pairs off by one up to 9. */
#define ENC_TRACK_TRAVEL_TOL 0.1f

static inline float enc_track_wrap1(float x)
{
	return x - floorf(x);
}

static inline float enc_track_wrap_half(float x)
{
	return x - floorf(x + 0.5f);
}

static inline float enc_track_wrap360(float x)
{
	return x - 360.0f * floorf(x * (1.0f / 360.0f));
}

/*
 * Average the unwrapped angle over the second half of an alignment step.
 * Returns true when the step is over, with the mean angle in *m.
 */
static inline bool enc_track_align_avg(struct enc_track *t,
				       const struct enc_track_cfg *c, float *m)
{
	if (t->t < 0.5f * c->align_step) {
		return false;
	}

	t->avg_sum += t->theta_u;
	t->avg_n++;

	if ((t->t < c->align_step) || (t->n_meas < c->settle)) {
		return false;
	}

	*m = t->avg_sum / (float)t->avg_n;
	t->avg_sum = 0.0f;
	t->avg_n = 0U;
	t->t = 0.0f;

	return true;
}

/** Reset (start): alignment only if not calibrated yet. */
static inline void enc_track_reset(struct enc_track *t)
{
	t->n_meas = 0U;
	t->rejects = 0U;
	t->omega_m = 0.0f;
	t->theta_u = 0.0f;
	t->t = 0.0f;
	t->avg_sum = 0.0f;
	t->avg_n = 0U;
	if (t->calibrated) {
		t->state = ENC_TRACK_RUN;
	} else {
		t->dir = 1.0f;
		t->state = ENC_TRACK_ALIGN_HOLD;
		t->eangle = ENC_TRACK_HOLD(0.0f);
	}
}

/** Forget the alignment (e.g. sensor or motor changed). */
static inline void enc_track_uncalibrate(struct enc_track *t)
{
	t->calibrated = false;
	enc_track_reset(t);
}

/**
 * @brief Advance one regulation cycle.
 *
 * Alignment (first start after boot, needs current):
 * 1. hold the current vector at 0 deg el.: rotor rest position m0;
 * 2. turn the current vector by +360 deg el. during half a step, hold it
 *    for the other half: rotor rest position m1.
 * The rotor travels one electrical turn, i.e. dir / pole_pairs mechanical
 * turns: this gives the direction and checks the pole pairs. The rotor d
 * axis is then at 0 deg el.: offset = -dir * pole_pairs * m1.
 *
 * @param dt Time since the previous call (s).
 * @param has_meas A new sample is available.
 * @param meas Sample (turns).
 * @param age Time elapsed since the sample was taken (s).
 */
static inline void enc_track_step(struct enc_track *t,
				  const struct enc_track_cfg *c, float dt,
				  bool has_meas, float meas, float age)
{
	float prev = t->theta_m;
	float e, d, m, a;

	t->theta_m = enc_track_wrap1(t->theta_m + t->omega_m * dt);

	if (has_meas) {
		if (t->n_meas == 0U) {
			t->theta_m = enc_track_wrap1(meas);
			t->omega_m = 0.0f;
			t->theta_u = t->theta_m;
			prev = t->theta_m;
		} else {
			/* compare with the estimate at the sampling time */
			e = enc_track_wrap_half(
				meas - (t->theta_m -
					t->omega_m * (age + c->latency)));
			if ((c->gate > 0.0f) && (t->n_meas >= c->settle) &&
			    (fabsf(e) > c->gate) && (t->rejects < c->gate_max)) {
				t->rejects++;
			} else {
				t->rejects = 0U;
				t->theta_m =
					enc_track_wrap1(t->theta_m + c->alpha * e);
				t->omega_m += c->beta * e;
			}
		}

		if (t->n_meas < UINT32_MAX) {
			t->n_meas++;
		}
	}

	t->t += dt;

	switch (t->state) {
	case ENC_TRACK_ALIGN_HOLD:
		t->theta_u += enc_track_wrap_half(t->theta_m - prev);
		t->eangle = ENC_TRACK_HOLD(0.0f);
		if (enc_track_align_avg(t, c, &m)) {
			t->m0 = m;
			t->state = ENC_TRACK_ALIGN_TURN;
		}
		break;

	case ENC_TRACK_ALIGN_TURN:
		t->theta_u += enc_track_wrap_half(t->theta_m - prev);
		a = 360.0f * fminf(t->t / (0.5f * c->align_step), 1.0f);
		t->eangle = enc_track_wrap360(ENC_TRACK_HOLD(0.0f) + a);
		if (enc_track_align_avg(t, c, &m)) {
			d = m - t->m0;
			t->ratio = fabsf(d) * (float)c->pole_pairs;
			if (fabsf(t->ratio - 1.0f) < ENC_TRACK_TRAVEL_TOL) {
				t->dir = (d > 0.0f) ? 1.0f : -1.0f;
				/* rotor d axis at 0 deg el. at theta_m ~ m */
				t->offset = enc_track_wrap360(
					-t->dir * (float)c->pole_pairs *
					360.0f * enc_track_wrap1(m));
				t->calibrated = true;
				t->state = ENC_TRACK_RUN;
			} else {
				t->state = ENC_TRACK_ALIGN_FAILED;
			}
		}
		break;

	case ENC_TRACK_RUN:
		t->eangle = enc_track_wrap360(
			t->dir * (float)c->pole_pairs * 360.0f * t->theta_m +
			t->offset);
		break;

	case ENC_TRACK_ALIGN_FAILED:
	default:
		t->eangle = ENC_TRACK_HOLD(0.0f);
		break;
	}
}

/** Electrical speed (Hz). */
static inline float enc_track_speed(const struct enc_track *t,
				    const struct enc_track_cfg *c)
{
	return t->dir * (float)c->pole_pairs * t->omega_m;
}

/** Angle and speed reflect the rotor. */
static inline bool enc_track_valid(const struct enc_track *t,
				   const struct enc_track_cfg *c)
{
	return (t->state == ENC_TRACK_RUN) && (t->n_meas >= c->settle);
}

#endif /* SPINNER_DRIVERS_FEEDBACK_ENC_TRACK_H_ */
