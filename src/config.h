/* config.h - capgovd's profile file.
 *
 * One "key = value" per line. Lines starting with # are comments; blank lines
 * are skipped. The file is only ever parsed, never run. Every controller and
 * sensor key must be given once; an unknown key, a repeated key or a value that
 * does not parse stops the load with the line number, so a typo cannot pass silently.
 * Optional keys: power_dir (not needed with power = none),
 * cpufreq_dir (/sys/devices/system/cpu/cpufreq).
 */
#ifndef CAPGOVD_CONFIG_H
#define CAPGOVD_CONFIG_H

#include <stdio.h>
#include "actuator.h"
#include "control.h"
#include "sensor.h"

struct capgovd_config {
	struct ctl_config ctl;
	struct sensor_config sensor;
	char cpufreq_dir[ACT_PATH_MAX];
};

/* Reads a profile from an open file; name is used in messages only.
 * Returns 0, or -1 with a message on stderr. */
int config_read(FILE *f, const char *name, struct capgovd_config *out);

/* Opens path and calls config_read(). */
int config_load(const char *path, struct capgovd_config *out);

#endif
