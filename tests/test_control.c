/* test_control.c - unit tests for control.c. No framework: each CHECK prints
 * the line that failed, and the exit code is the number of failures.
 * Time is simulated: each call passes its own now_s, so nothing sleeps. */
#include <stdio.h>
#include <string.h>
#include "control.h"

static int checks, failures;

#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
	printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

/* chassiscap v3.6's values (see control.h). */
static struct ctl_config v36(void)
{
	struct ctl_config c = {
		.setpoint = 48.5, .band_high = 49.0, .emergency = 49.6, .release_below = 46.0,
		.gain = 6.0, .integral_s = 300.0, .hot_gain = 3.0, .lookahead_s = 20.0,
		.start_w = 30.0, .target_min_w = 6.0, .target_max_w = 60.0,
		.learned_min_w = 8.0, .learned_max_w = 55.0,
		.floor_mhz = 1600, .max_mhz = 4400, .engage_mhz = 3200, .allcore_mhz = 3500,
		.slow_from = 47.0, .slow_slope = 0.012, .slow_ahead_s = 90.0, .slow_mark = 49.5,
	};
	return c;
}

static struct ctl_config cfg;
static struct ctl_state st;
static struct ctl_output out;

/* One poll. A temperature or power below -100 means "could not be read". */
static int poll_at(double t, double temp, double watts)
{
	struct ctl_input in;
	in.now_s = t;
	in.temp_ok = temp > -100;
	in.temp_c = temp;
	in.watts_ok = watts > -100;
	in.watts = watts;
	return ctl_step(&st, &cfg, &in, &out);
}

static void fresh_start(void)
{
	cfg = v36();
	ctl_init(&st, &cfg);
}

/* Engage at the band (49.0 C, steady, 20 W) and return the time it happened. */
static double engage_at_band(void)
{
	fresh_start();
	poll_at(0, 49.0, 20);
	return 0;
}

static void test_init(void)
{
	fresh_start();
	CHECK(st.learned_w == 30.0);
	CHECK(st.throttling == 0);
	CHECK(st.cap_mhz == 0);
}

static void test_no_temperature(void)
{
	fresh_start();
	CHECK(poll_at(0, -999, 10) == -1);
	CHECK(out.events & CTL_ERROR);
	CHECK(out.cap_mhz == 0);
	CHECK(out.sleep_ms == 30000);
}

/* Each reading from a fresh start: jumping 40 -> 44.5 C in 1 s would be a
 * steep slope and rightly engage the "45 s ahead" test. */
static void test_poll_intervals(void)
{
	fresh_start();
	poll_at(0, 40.0, 5);
	CHECK(out.sleep_ms == 15000);
	fresh_start();
	poll_at(0, 44.5, 5);
	CHECK(out.sleep_ms == 5000);
	fresh_start();
	poll_at(0, 46.2, 5);
	CHECK(out.sleep_ms == 2000);
	CHECK(st.throttling == 0);
}

static void test_engage_at_band(void)
{
	engage_at_band();
	CHECK(out.events & CTL_ENGAGE);
	CHECK(out.reason && strcmp(out.reason, "at the band") == 0);
	CHECK(out.cap_changed == 1);
	CHECK(out.cap_mhz == 3200);
	CHECK(out.sleep_ms == 1000);
	/* target = learned 30 + 6 * (48.5 - 49.0) = 27 W */
	CHECK(st.target_w > 26.99 && st.target_w < 27.01);
}

/* The v3.6 addition: a slow climb (0.026 C/s) engages before 47.5 C. */
static void test_slow_climb(void)
{
	int t;
	fresh_start();
	for (t = 0; t < 200 && !st.throttling; t++)
		poll_at(t, 45.0 + 0.026 * t, 10);
	CHECK(st.throttling == 1);
	CHECK(out.reason && strcmp(out.reason, "slow climb") == 0);
	CHECK(st.temp < 47.5);
}

/* Steady 46.6 C, 50 W: the 10 s power average passes 1.3 x 30 W. */
static void test_engage_on_power(void)
{
	int t;
	fresh_start();
	for (t = 0; t < 60 && !st.throttling; t++)
		poll_at(t, 46.6, 50);
	CHECK(st.throttling == 1);
	CHECK(out.reason && strcmp(out.reason, "power") == 0);
	CHECK(st.slow_w > 39.0);
}

static void test_release(void)
{
	engage_at_band();
	poll_at(1, 45.9, 10);
	CHECK(out.events & CTL_RELEASE);
	CHECK(st.throttling == 0);
	CHECK(out.cap_mhz == 0);
	CHECK(out.cap_changed == 1);
	CHECK(st.last_release_t == 1);
}

/* Far over the target: the cap jumps at least 300 MHz, lands on a 100 MHz
 * step and never goes below the floor. */
static void test_cap_jumps_down(void)
{
	int t;
	engage_at_band();
	for (t = 1; t <= 3; t++)
		poll_at(t, 49.0, 60);
	CHECK(st.cap_mhz <= 2900);
	CHECK(st.cap_mhz % 100 == 0);
	CHECK(st.cap_mhz >= 1600);
}

/* Far under the target: +300 MHz, but only 2 s after the last move. */
static void test_cap_rises(void)
{
	engage_at_band();
	poll_at(1, 49.0, 2);
	CHECK(st.cap_mhz == 3200);       /* 1 s since the engage: too soon */
	poll_at(2, 49.0, 2);
	CHECK(st.cap_mhz == 3500);
	poll_at(3, 49.0, 2);
	CHECK(st.cap_mhz == 3500);       /* 1 s since the last move */
}

/* At 49.6 C and rising, over the target: straight to the floor. */
static void test_emergency(void)
{
	engage_at_band();
	poll_at(1, 49.0, 40);
	poll_at(2, 49.6, 40);
	CHECK(out.events & CTL_EMERGENCY);
	CHECK(st.cap_mhz == 1600);
}

/* No power reading for more than 5 s: reported once; then once when it is back. */
static void test_meter_lost_and_back(void)
{
	int t, lost = 0, back = 0;
	fresh_start();
	poll_at(0, 40.0, 10);
	for (t = 1; t <= 10; t++) {
		poll_at(t, 40.0, -999);
		if (out.events & CTL_METER_LOST)
			lost++;
	}
	CHECK(lost == 1);
	CHECK(st.meter_lost == 1);
	poll_at(11, 40.0, 10);
	if (out.events & CTL_METER_BACK)
		back++;
	CHECK(back == 1);
	CHECK(st.meter_lost == 0);
}

/* Without a power reading, the cap moves on temperature alone: -200 MHz at the
 * band, only on a fresh reading. The meter is lost before the engage, because
 * for its first 5 s a lost meter still leaves the last power value in use. */
static void test_steer_on_temperature(void)
{
	int t;
	fresh_start();
	poll_at(0, 45.0, 10);
	for (t = 1; t <= 6; t++)
		poll_at(t, 45.0, -999);
	CHECK(st.meter_lost == 1);
	poll_at(7, 49.0, -999);          /* engages at the band */
	CHECK(st.cap_mhz == 3200);
	poll_at(8, 49.0, -999);          /* same reading: not fresh, no move */
	CHECK(st.cap_mhz == 3200);
	poll_at(9, 49.1, -999);          /* fresh, still at the band */
	CHECK(st.cap_mhz == 3000);
}

/* Sensor gone while capping: the cap stays through 4 errors (3 s retries),
 * the 5th releases it. Each error needs 20 s without a reading, because the
 * timers start over after every error, as in v3.6. The polls in between do not
 * clear the count (v3.6 did, so it never released; see control.c). */
static void test_errors_while_capping(void)
{
	double t = 0;
	int errors = 0, guard;
	engage_at_band();
	for (guard = 0; guard < 1000 && errors < 5; guard++) {
		t += 1;
		if (poll_at(t, -999, 20) == -1) {
			errors++;
			if (errors < 5) {        /* the cap stays where it was */
				CHECK(out.sleep_ms == 3000);
				CHECK(st.cap_mhz > 0);
				CHECK(out.cap_changed == 0);
			}
		}
	}
	CHECK(errors == 5);
	CHECK(out.events & CTL_RELEASE);
	CHECK(out.cap_mhz == 0);
	CHECK(out.cap_changed == 1);
	CHECK(out.sleep_ms == 30000);
	CHECK(t > 100);                  /* 5 x more than 20 s */
}

int main(void)
{
	test_init();
	test_no_temperature();
	test_poll_intervals();
	test_engage_at_band();
	test_slow_climb();
	test_engage_on_power();
	test_release();
	test_cap_jumps_down();
	test_cap_rises();
	test_emergency();
	test_meter_lost_and_back();
	test_steer_on_temperature();
	test_errors_while_capping();
	printf("%d/%d checks passed\n", checks - failures, checks);
	return failures;
}
