/* main.c - capgovd: the loop that ties sensor, controller and actuator together.
 *
 *   capgovd [--dry-run] <profile>
 *
 * Each poll: read the temperature and power, run one ctl_step(), write the cap
 * if it changed, log what happened, sleep as long as the controller asks.
 * SIGTERM or SIGINT ends the loop; the limits found at start are then put back.
 * --dry-run prints the writes instead of making them (sensors are still read).
 */
#define _POSIX_C_SOURCE 200809L
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "actuator.h"
#include "config.h"
#include "control.h"
#include "sensor.h"

#define CAPGOVD_VERSION "1.0"

/* Set by the signal handler, read by the loop. sig_atomic_t is the only type
 * a handler may safely write; volatile makes the loop re-read it every time. */
static volatile sig_atomic_t stop_requested;

static void on_signal(int sig)
{
	(void)sig;
	stop_requested = 1;
}

/* Seconds on a clock that never jumps (unlike the wall clock). */
static double now_s(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

/* One log line with the wall-clock time, like chassiscap's log. */
static void logf_(const char *fmt, ...)
{
	char stamp[32];
	time_t t = time(NULL);
	struct tm tmv;
	va_list ap;

	if (localtime_r(&t, &tmv) && strftime(stamp, sizeof(stamp), "%m-%d %H:%M:%S", &tmv))
		printf("%s ", stamp);
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	putchar('\n');
	fflush(stdout);
}

static void sleep_ms(int ms)
{
	struct timespec ts;
	ts.tv_sec = ms / 1000;
	ts.tv_nsec = (long)(ms % 1000) * 1000000L;
	nanosleep(&ts, NULL);   /* a signal cuts it short; the loop then checks stop_requested */
}

static void apply(struct actuator *act, int cap_mhz)
{
	int failed = act_set_cap(act, cap_mhz);
	if (failed)
		logf_("%d cpufreq write(s) failed (cap %d MHz)", failed, cap_mhz);
}

static void log_events(const struct ctl_state *s, const struct ctl_output *o)
{
	if (o->events & CTL_METER_LOST)
		logf_("power meter cannot be read: steering on temperature alone until it returns");
	if (o->events & CTL_METER_BACK)
		logf_("power meter is back");
	if (o->events & CTL_ERROR)
		logf_("no usable temperature (error %d)%s", s->fail_count,
		      (o->events & CTL_RELEASE) ? ": cap released" : "");
	if (o->events & CTL_ENGAGE)
		logf_("engage at %.1f C, slope %.3f C/s, power %.1f W, target %.1f W, cap %d MHz, test: %s",
		      s->temp, s->slope, s->slow_w, s->target_w, o->cap_mhz, o->reason);
	if (o->events & CTL_EMERGENCY)
		logf_("emergency brake at %.1f C: cap %d MHz", s->temp, o->cap_mhz);
	if ((o->events & CTL_RELEASE) && !(o->events & CTL_ERROR))
		logf_("release at %.1f C, learned hold %.1f W", s->temp, s->learned_w);
}

int main(int argc, char **argv)
{
	struct capgovd_config cfg;
	struct sensor sen;
	struct actuator act;
	struct ctl_state st;
	struct ctl_output out;
	const char *profile = NULL;
	int dry_run = 0, bad_args = 0, i;
	double last_status = 0;

	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--dry-run") == 0)
			dry_run = 1;
		else if (!profile && argv[i][0] != '-')
			profile = argv[i];
		else
			bad_args = 1;   /* unknown option, or a second profile */
	}
	if (!profile || bad_args) {
		fprintf(stderr, "usage: capgovd [--dry-run] <profile>\n");
		return 2;
	}
	if (config_load(profile, &cfg) != 0 ||
	    sensor_open(&sen, &cfg.sensor) != 0 ||
	    act_open(&act, cfg.cpufreq_dir, dry_run) != 0)
		return 1;

	signal(SIGTERM, on_signal);
	signal(SIGINT, on_signal);
	ctl_init(&st, &cfg.ctl);
	logf_("start capgovd %s (%s)%s: %d cpufreq policies", CAPGOVD_VERSION, profile,
	      dry_run ? ", dry run" : "", act.n);

	while (!stop_requested) {
		struct ctl_input in;
		double t = now_s();

		in.now_s = t;
		in.temp_ok = sensor_temp(&sen, &in.temp_c) == 0;
		in.watts_ok = sensor_power(&sen, t, &in.watts) == 0;
		if (!in.temp_ok)
			in.temp_c = 0;
		if (!in.watts_ok)
			in.watts = 0;

		ctl_step(&st, &cfg.ctl, &in, &out);
		log_events(&st, &out);       /* first, so the log says why before what */
		if (out.cap_changed)
			apply(&act, out.cap_mhz);

		/* While capping, a status line every 30 s (300 s once the cap is at
		 * its top and so not really limiting), as in v3.6. */
		if (out.events & CTL_ENGAGE)
			last_status = t;
		if (st.throttling &&
		    t - last_status >= (out.cap_mhz >= cfg.ctl.max_mhz ? 300 : 30)) {
			logf_("%.1f C, slope %.3f C/s, power %.1f W, target %.1f W, learned %.1f W, cap %d MHz",
			      st.temp, st.slope, st.fast_w, st.target_w, st.learned_w, out.cap_mhz);
			last_status = t;
		}
		sleep_ms(out.sleep_ms);
	}

	apply(&act, 0);
	logf_("stop: limits put back");
	return 0;
}
