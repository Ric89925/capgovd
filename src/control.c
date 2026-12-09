/* control.c - capgovd's controller, ported from chassiscap v3.6 (see control.h).
 *
 * Temperatures that v3.6 wrote as fixed numbers are written here as offsets from
 * the setpoint, so a profile with another setpoint keeps the same shape. With
 * v3.6's setpoint of 48.5 C each one gives the original number, noted beside it.
 */
#include <math.h>
#include <string.h>
#include "control.h"

static double clampd(double v, double lo, double hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

static double mind(double a, double b) { return a < b ? a : b; }
static double maxd(double a, double b) { return a > b ? a : b; }
static int mini(int a, int b) { return a < b ? a : b; }
static int maxi(int a, int b) { return a > b ? a : b; }

static double target_for(const struct ctl_config *c, double learned, double predicted)
{
	return clampd(learned + c->gain * (c->setpoint - predicted),
		      c->target_min_w, c->target_max_w);
}

void ctl_init(struct ctl_state *s, const struct ctl_config *c)
{
	memset(s, 0, sizeof(*s));
	s->learned_w = c->start_w;
	s->last_move_t = -1e9;    /* "long ago" */
	s->last_release_t = -1e9;
}

/* No usable temperature. Same policy as v3.6's catch block. */
static int fail(struct ctl_state *s, struct ctl_output *out)
{
	s->fail_count++;
	out->events |= CTL_ERROR;
	s->started = 0;               /* v3.6 restarts its inner loop: timers start over */
	if (s->throttling && s->fail_count < 5) {
		out->sleep_ms = 3000;     /* keep the cap; dropping it let tz04 run up in v3 */
		return -1;
	}
	if (s->throttling)
		out->events |= CTL_RELEASE;
	s->throttling = 0;
	s->cap_mhz = 0;
	out->cap_mhz = 0;
	out->cap_changed = 1;
	s->have_temp = 0;
	s->have_last = 0;
	s->slope = 0.0;
	s->fail_count = 0;
	out->sleep_ms = 30000;
	return -1;
}

/* The five engage tests of v3.6, in its order. Returns the test's name or NULL. */
static const char *engage_test(const struct ctl_state *s, const struct ctl_config *c,
			       double predicted)
{
	double t = s->temp;

	if (t >= c->band_high)
		return "at the band";
	if (t >= c->setpoint - 1.0 && predicted >= c->band_high)          /* 47.5 */
		return "lookahead";
	if (t >= c->setpoint - 2.0 && s->slow_w > 1.3 * s->learned_w)     /* 46.5 */
		return "power";
	if (t >= c->setpoint - 4.5 && s->slope > 0 &&                     /* 44 */
	    t + 45.0 * s->slope >= c->setpoint + 1.5)                     /* 50 */
		return "45 s ahead";
	if (t >= c->slow_from && s->slope >= c->slow_slope &&
	    t + c->slow_ahead_s * s->slope >= c->slow_mark)
		return "slow climb";
	return NULL;
}

/* Inner loop with a power reading: move the cap so power follows the target. */
static int cap_from_power(struct ctl_state *s, const struct ctl_config *c,
			  double since_move, struct ctl_output *out)
{
	double excess = s->fast_w - s->target_w;
	int cap = s->cap_mhz;

	if (s->temp >= c->emergency && s->slope >= 0 && excess > 0 && cap > c->floor_mhz) {
		out->events |= CTL_EMERGENCY;
		return c->floor_mhz;
	}
	if (excess > 0.05 * s->target_w && since_move >= 2) {
		int next = cap - 100;
		if (excess > 0.3 * s->target_w) {
			/* Far over the target: jump to the estimated cap
			 * (power falls roughly with speed cubed). */
			double est = mini(cap, c->allcore_mhz) * pow(s->target_w / s->fast_w, 0.35);
			int jump = (int)floor(est / 100.0) * 100;
			next = mini(cap - 300, jump);
		}
		return maxi(c->floor_mhz, next);
	}
	if (excess < -0.4 * s->target_w && since_move >= 2)
		return mini(c->max_mhz, cap + 300);
	if (excess < -0.1 * s->target_w && since_move >= 4)
		return mini(c->max_mhz, cap + 100);
	return cap;
}

/* Inner loop without a power reading: one small step per fresh temperature. */
static int cap_from_temp(const struct ctl_state *s, const struct ctl_config *c)
{
	if (s->temp >= c->emergency)
		return c->floor_mhz;
	if (s->temp >= c->band_high)
		return maxi(c->floor_mhz, s->cap_mhz - 200);
	if (s->temp < c->setpoint - 0.5 && s->slope <= 0)                 /* 48.0 */
		return mini(c->max_mhz, s->cap_mhz + 100);
	return s->cap_mhz;
}

int ctl_step(struct ctl_state *s, const struct ctl_config *c,
	     const struct ctl_input *in, struct ctl_output *out)
{
	double now = in->now_s;
	double dt, predicted;
	int fresh = 0, stale_w;

	out->cap_changed = 0;
	out->events = 0;
	out->reason = NULL;

	if (!s->started) {
		s->started = 1;
		s->last_tick_t = now;
		s->last_temp_ok_t = now;
		s->last_watts_ok_t = now;
	}
	dt = maxd(0.2, now - s->last_tick_t);
	s->last_tick_t = now;

	/* Temperature: a value outside 5..110 C counts as a failed read. */
	if (in->temp_ok && in->temp_c >= 5 && in->temp_c <= 110) {
		s->temp = in->temp_c;
		s->have_temp = 1;
		s->last_temp_ok_t = now;
		/* Only a real reading clears the error count. v3.6 cleared it on
		 * every poll that did not fail, so a dead sensor (one error every
		 * ~20 s, ordinary polls between) never reached 5 and kept the cap. */
		s->fail_count = 0;
	}
	out->cap_mhz = s->cap_mhz;
	if (!s->have_temp || now - s->last_temp_ok_t > 20)
		return fail(s, out);

	/* Power: averaged over ~1.5 s (fast) and ~10 s (slow). */
	if (in->watts_ok && in->watts >= 0 && in->watts < 200) {
		s->fast_w += (1 - exp(-dt / 1.5)) * (in->watts - s->fast_w);
		s->slow_w += (1 - exp(-dt / 10.0)) * (in->watts - s->slow_w);
		s->last_watts_ok_t = now;
	}
	stale_w = now - s->last_watts_ok_t > 5;
	if (stale_w && !s->meter_lost) {
		s->meter_lost = 1;
		out->events |= CTL_METER_LOST;
	} else if (!stale_w && s->meter_lost) {
		s->meter_lost = 0;
		out->events |= CTL_METER_BACK;
	}

	/* Slope, from "fresh" readings only: a new value, or 7 s with the same value. */
	if (!s->have_last) {
		s->last_temp = s->temp;
		s->last_temp_t = now;
		s->have_last = 1;
	} else if (s->temp != s->last_temp) {
		s->gap_s = maxd(1.0, now - s->last_temp_t);
		s->slope = 0.6 * s->slope + 0.4 * (s->temp - s->last_temp) / s->gap_s;
		s->last_temp = s->temp;
		s->last_temp_t = now;
		fresh = 1;
	} else if (now - s->last_temp_t >= 7) {
		s->gap_s = now - s->last_temp_t;
		s->slope = 0.6 * s->slope;
		s->last_temp_t = now;
		fresh = 1;
	}
	predicted = s->temp + c->lookahead_s * s->slope;

	if (!s->throttling) {
		const char *why = engage_test(s, c, predicted);
		if (why) {
			s->throttling = 1;
			s->last_move_t = now;
			/* A learned value older than 10 minutes may be from other
			 * cooling: do not trust it above the first guess. */
			if (now - s->last_release_t > 600)
				s->learned_w = mind(s->learned_w, c->start_w);
			s->learned_w = mind(s->learned_w, maxd(c->start_w, 0.85 * s->slow_w));
			s->target_w = target_for(c, s->learned_w, predicted);
			s->cap_mhz = c->engage_mhz;
			out->cap_changed = 1;
			out->events |= CTL_ENGAGE;
			out->reason = why;
		}
	} else {
		int next;

		/* Outer loop, once per fresh reading: learn, then set the target. */
		if (fresh) {
			double err = c->setpoint - s->temp;
			int binding = s->fast_w >= 0.85 * s->target_w;
			if (!stale_w && (err < 0 || binding)) {
				double step = c->gain / c->integral_s * err * mind(s->gap_s, 15.0);
				if (s->temp > c->band_high)
					step *= c->hot_gain;
				s->learned_w += step;
			}
			if (s->temp >= c->emergency && s->slope >= 0)
				s->learned_w -= 1.0;
			s->learned_w = clampd(s->learned_w, c->learned_min_w, c->learned_max_w);
			s->target_w = target_for(c, s->learned_w, predicted);
		}

		if (stale_w)
			next = fresh ? cap_from_temp(s, c) : s->cap_mhz;
		else
			next = cap_from_power(s, c, now - s->last_move_t, out);
		if (next != s->cap_mhz) {
			s->cap_mhz = next;
			s->last_move_t = now;
			out->cap_changed = 1;
		}

		if (s->temp < c->release_below) {
			s->throttling = 0;
			s->cap_mhz = 0;
			s->last_release_t = now;
			out->cap_changed = 1;
			out->events |= CTL_RELEASE;
		}
	}

	out->cap_mhz = s->cap_mhz;
	if (s->throttling)
		out->sleep_ms = 1000;
	else if (s->temp >= c->setpoint - 2.5)                            /* 46 */
		out->sleep_ms = 2000;
	else if (s->temp >= c->setpoint - 4.5)                            /* 44 */
		out->sleep_ms = 5000;
	else
		out->sleep_ms = 15000;
	return 0;
}
