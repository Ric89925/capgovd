/* config.c - reads capgovd's profile file (see config.h). */
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"

enum key_type { K_DOUBLE, K_INT, K_PATH, K_POWER };

struct key {
	const char *name;
	enum key_type type;
	size_t offset;    /* where the value goes inside struct capgovd_config */
	int required;
};

#define CFG(member) offsetof(struct capgovd_config, member)

static const struct key keys[] = {
	{ "setpoint",      K_DOUBLE, CFG(ctl.setpoint),        1 },
	{ "band_high",     K_DOUBLE, CFG(ctl.band_high),       1 },
	{ "emergency",     K_DOUBLE, CFG(ctl.emergency),       1 },
	{ "release_below", K_DOUBLE, CFG(ctl.release_below),   1 },
	{ "gain",          K_DOUBLE, CFG(ctl.gain),            1 },
	{ "integral_s",    K_DOUBLE, CFG(ctl.integral_s),      1 },
	{ "hot_gain",      K_DOUBLE, CFG(ctl.hot_gain),        1 },
	{ "lookahead_s",   K_DOUBLE, CFG(ctl.lookahead_s),     1 },
	{ "start_w",       K_DOUBLE, CFG(ctl.start_w),         1 },
	{ "target_min_w",  K_DOUBLE, CFG(ctl.target_min_w),    1 },
	{ "target_max_w",  K_DOUBLE, CFG(ctl.target_max_w),    1 },
	{ "learned_min_w", K_DOUBLE, CFG(ctl.learned_min_w),   1 },
	{ "learned_max_w", K_DOUBLE, CFG(ctl.learned_max_w),   1 },
	{ "floor_mhz",     K_INT,    CFG(ctl.floor_mhz),       1 },
	{ "max_mhz",       K_INT,    CFG(ctl.max_mhz),         1 },
	{ "engage_mhz",    K_INT,    CFG(ctl.engage_mhz),      1 },
	{ "allcore_mhz",   K_INT,    CFG(ctl.allcore_mhz),     1 },
	{ "slow_from",     K_DOUBLE, CFG(ctl.slow_from),       1 },
	{ "slow_slope",    K_DOUBLE, CFG(ctl.slow_slope),      1 },
	{ "slow_ahead_s",  K_DOUBLE, CFG(ctl.slow_ahead_s),    1 },
	{ "slow_mark",     K_DOUBLE, CFG(ctl.slow_mark),       1 },
	{ "temp_path",     K_PATH,   CFG(sensor.temp_path),    1 },
	{ "temp_div",      K_INT,    CFG(sensor.temp_div),     1 },
	{ "power",         K_POWER,  CFG(sensor.power_kind),   1 },
	{ "power_dir",     K_PATH,   CFG(sensor.power_dir),    0 },
	{ "cpufreq_dir",   K_PATH,   CFG(cpufreq_dir),         0 },
};
#define NKEYS (sizeof(keys) / sizeof(keys[0]))

/* Removes spaces at both ends, in place. */
static char *trim(char *s)
{
	char *end;

	while (isspace((unsigned char)*s))
		s++;
	end = s + strlen(s);
	while (end > s && isspace((unsigned char)end[-1]))
		*--end = '\0';
	return s;
}

/* Stores text as the key's type at its place in out. 0 or -1. */
static int store(const struct key *k, const char *text, struct capgovd_config *out)
{
	char *base = (char *)out + k->offset;
	char *end;

	switch (k->type) {
	case K_DOUBLE: {
		double v;
		errno = 0;
		v = strtod(text, &end);
		if (end == text || *end != '\0' || errno != 0)
			return -1;
		memcpy(base, &v, sizeof(v));
		return 0;
	}
	case K_INT: {
		long v;
		int iv;
		errno = 0;
		v = strtol(text, &end, 10);
		if (end == text || *end != '\0' || errno != 0 || v < INT_MIN || v > INT_MAX)
			return -1;
		iv = (int)v;
		memcpy(base, &iv, sizeof(iv));
		return 0;
	}
	case K_PATH:
		if (text[0] != '/' || strlen(text) >= SENSOR_PATH_MAX)
			return -1;
		strcpy(base, text);
		return 0;
	case K_POWER: {
		enum sensor_power_kind v;
		if (strcmp(text, "none") == 0)
			v = POWER_NONE;
		else if (strcmp(text, "rapl") == 0)
			v = POWER_RAPL;
		else
			return -1;
		memcpy(base, &v, sizeof(v));
		return 0;
	}
	}
	return -1;
}

/* The values must make sense together, or the controller misbehaves. */
static int check(const struct capgovd_config *c, const char *name)
{
	const struct ctl_config *k = &c->ctl;
	const char *why = NULL;

	if (!(k->release_below < k->setpoint && k->setpoint < k->band_high &&
	      k->band_high < k->emergency))
		why = "need release_below < setpoint < band_high < emergency";
	else if (k->gain <= 0 || k->integral_s <= 0 || k->hot_gain < 1 || k->lookahead_s < 0)
		why = "need gain > 0, integral_s > 0, hot_gain >= 1, lookahead_s >= 0";
	else if (!(0 < k->target_min_w && k->target_min_w < k->target_max_w &&
		   0 < k->learned_min_w && k->learned_min_w < k->learned_max_w))
		why = "need 0 < target_min_w < target_max_w and 0 < learned_min_w < learned_max_w";
	else if (!(0 < k->floor_mhz && k->floor_mhz <= k->engage_mhz && k->engage_mhz <= k->max_mhz &&
		   k->floor_mhz <= k->allcore_mhz))
		why = "need 0 < floor_mhz <= engage_mhz <= max_mhz and floor_mhz <= allcore_mhz";
	else if (k->slow_slope <= 0 || k->slow_ahead_s <= 0)
		why = "need slow_slope > 0 and slow_ahead_s > 0";
	else if (c->sensor.temp_div <= 0)
		why = "need temp_div > 0";
	else if (c->sensor.power_kind != POWER_NONE && c->sensor.power_dir[0] == '\0')
		why = "power_dir is needed unless power = none";
	if (why) {
		fprintf(stderr, "%s: %s\n", name, why);
		return -1;
	}
	return 0;
}

int config_read(FILE *f, const char *name, struct capgovd_config *out)
{
	char line[512];
	int seen[NKEYS];
	int lineno = 0;
	size_t i;

	memset(out, 0, sizeof(*out));
	memset(seen, 0, sizeof(seen));
	strcpy(out->cpufreq_dir, "/sys/devices/system/cpu/cpufreq");

	while (fgets(line, sizeof(line), f)) {
		char *s, *eq, *key, *val;

		lineno++;
		if (!strchr(line, '\n') && !feof(f)) {
			fprintf(stderr, "%s:%d: line too long\n", name, lineno);
			return -1;
		}
		s = trim(line);
		if (s[0] == '\0' || s[0] == '#')
			continue;
		eq = strchr(s, '=');
		if (!eq) {
			fprintf(stderr, "%s:%d: expected key = value\n", name, lineno);
			return -1;
		}
		*eq = '\0';
		key = trim(s);
		val = trim(eq + 1);
		for (i = 0; i < NKEYS; i++)
			if (strcmp(key, keys[i].name) == 0)
				break;
		if (i == NKEYS) {
			fprintf(stderr, "%s:%d: unknown key '%s'\n", name, lineno, key);
			return -1;
		}
		if (seen[i]) {
			fprintf(stderr, "%s:%d: '%s' given twice\n", name, lineno, key);
			return -1;
		}
		if (store(&keys[i], val, out) != 0) {
			fprintf(stderr, "%s:%d: bad value for '%s': '%s'\n", name, lineno, key, val);
			return -1;
		}
		seen[i] = 1;
	}
	for (i = 0; i < NKEYS; i++) {
		if (keys[i].required && !seen[i]) {
			fprintf(stderr, "%s: missing '%s'\n", name, keys[i].name);
			return -1;
		}
	}
	return check(out, name);
}

int config_load(const char *path, struct capgovd_config *out)
{
	FILE *f = fopen(path, "r");
	int r;

	if (!f) {
		fprintf(stderr, "cannot open %s\n", path);
		return -1;
	}
	r = config_read(f, path, out);
	fclose(f);
	return r;
}
