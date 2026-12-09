/* sensor.c - reads capgovd's temperature and power from sysfs (see sensor.h). */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sensor.h"

/* Reads the first line of a file into buf, without the newline. 0 or -1. */
static int read_line(const char *path, char *buf, size_t len)
{
	FILE *f = fopen(path, "r");
	char *nl;

	if (!f)
		return -1;
	if (!fgets(buf, (int)len, f)) {
		fclose(f);
		return -1;
	}
	fclose(f);
	nl = strchr(buf, '\n');
	if (nl)
		*nl = '\0';
	return 0;
}

/* Reads one whole-number value. Fails on an empty file or trailing junk. */
static int read_ll(const char *path, long long *out)
{
	char buf[64], *end;
	long long v;

	if (read_line(path, buf, sizeof(buf)) != 0)
		return -1;
	errno = 0;
	v = strtoll(buf, &end, 10);
	if (end == buf || *end != '\0' || errno != 0)
		return -1;
	*out = v;
	return 0;
}

/* dir + "/" + name into buf. -1 if it does not fit. */
static int join(char *buf, size_t len, const char *dir, const char *name)
{
	int n = snprintf(buf, len, "%s/%s", dir, name);
	return (n < 0 || (size_t)n >= len) ? -1 : 0;
}

int sensor_open(struct sensor *s, const struct sensor_config *cfg)
{
	char path[2 * SENSOR_PATH_MAX];
	long long v;
	double t;

	memset(s, 0, sizeof(*s));
	s->cfg = *cfg;
	if (cfg->temp_div <= 0) {
		fprintf(stderr, "temp_div must be above 0\n");
		return -1;
	}
	if (sensor_temp(s, &t) != 0) {
		fprintf(stderr, "cannot read a temperature from %s\n", cfg->temp_path);
		return -1;
	}
	if (cfg->power_kind == POWER_RAPL) {
		if (join(path, sizeof(path), cfg->power_dir, "max_energy_range_uj") != 0 ||
		    read_ll(path, &v) != 0 || v <= 0) {
			fprintf(stderr, "cannot read %s/max_energy_range_uj\n", cfg->power_dir);
			return -1;
		}
		s->max_uj = (unsigned long long)v;
	}
	return 0;
}

int sensor_temp(const struct sensor *s, double *out_c)
{
	long long v;

	if (read_ll(s->cfg.temp_path, &v) != 0)
		return -1;
	*out_c = (double)v / s->cfg.temp_div;
	return 0;
}

/* RAPL: the counter only grows, in microjoules, and wraps at max_uj.
 * The first call has nothing to compare with and returns -1. */
static int power_rapl(struct sensor *s, double now_s, double *out_w)
{
	char path[2 * SENSOR_PATH_MAX];
	long long v;
	unsigned long long uj, delta;
	double dt;

	if (join(path, sizeof(path), s->cfg.power_dir, "energy_uj") != 0 ||
	    read_ll(path, &v) != 0 || v < 0) {
		s->have_energy = 0;
		return -1;
	}
	uj = (unsigned long long)v;
	if (!s->have_energy) {
		s->have_energy = 1;
		s->last_uj = uj;
		s->last_t = now_s;
		return -1;
	}
	dt = now_s - s->last_t;
	if (dt < 0.05)          /* too short to measure; keep the old sample */
		return -1;
	if (uj >= s->last_uj)
		delta = uj - s->last_uj;
	else                    /* wrapped */
		delta = s->max_uj - s->last_uj + uj;
	s->last_uj = uj;
	s->last_t = now_s;
	*out_w = (double)delta / 1e6 / dt;
	return 0;
}

int sensor_power(struct sensor *s, double now_s, double *out_w)
{
	if (s->cfg.power_kind == POWER_RAPL)
		return power_rapl(s, now_s, out_w);
	return -1;              /* power = none */
}
