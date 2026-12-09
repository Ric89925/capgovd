/* actuator.c - writes capgovd's CPU frequency cap (see actuator.h). */
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "actuator.h"

/* Reads one whole number from dir/name. 0 or -1. */
static int read_khz(const char *dir, const char *name, long *out)
{
	char path[2 * ACT_PATH_MAX], buf[64], *end;
	FILE *f;
	long v;

	if (snprintf(path, sizeof(path), "%s/%s", dir, name) >= (int)sizeof(path))
		return -1;
	f = fopen(path, "r");
	if (!f)
		return -1;
	if (!fgets(buf, sizeof(buf), f)) {
		fclose(f);
		return -1;
	}
	fclose(f);
	errno = 0;
	v = strtol(buf, &end, 10);
	if (end == buf || (*end != '\0' && *end != '\n') || errno != 0 || v <= 0)
		return -1;
	*out = v;
	return 0;
}

/* Writes one value to dir/scaling_max_freq. A sysfs write that the kernel
 * refuses shows up at fclose, so its result is checked too. 0 or -1. */
static int write_max(const struct actuator *a, const struct act_policy *p, long khz)
{
	char path[2 * ACT_PATH_MAX];
	FILE *f;
	int bad;

	if (snprintf(path, sizeof(path), "%s/scaling_max_freq", p->dir) >= (int)sizeof(path))
		return -1;
	if (a->dry_run) {
		printf("dry-run: %s <- %ld\n", path, khz);
		return 0;
	}
	f = fopen(path, "w");
	if (!f)
		return -1;
	bad = fprintf(f, "%ld\n", khz) < 0;
	if (fclose(f) != 0)
		bad = 1;
	return bad ? -1 : 0;
}

int act_open(struct actuator *a, const char *cpufreq_dir, int dry_run)
{
	DIR *d;
	struct dirent *e;

	memset(a, 0, sizeof(*a));
	a->dry_run = dry_run;
	d = opendir(cpufreq_dir);
	if (!d) {
		fprintf(stderr, "cannot open %s\n", cpufreq_dir);
		return -1;
	}
	while ((e = readdir(d)) != NULL) {
		struct act_policy *p;

		if (strncmp(e->d_name, "policy", 6) != 0)
			continue;
		if (a->n == ACT_MAX_POLICIES) {
			fprintf(stderr, "more than %d cpufreq policies\n", ACT_MAX_POLICIES);
			break;
		}
		p = &a->p[a->n];
		if (snprintf(p->dir, sizeof(p->dir), "%s/%s", cpufreq_dir, e->d_name) >= (int)sizeof(p->dir))
			continue;
		if (read_khz(p->dir, "cpuinfo_min_freq", &p->min_khz) != 0 ||
		    read_khz(p->dir, "cpuinfo_max_freq", &p->max_khz) != 0 ||
		    read_khz(p->dir, "scaling_max_freq", &p->orig_khz) != 0) {
			fprintf(stderr, "skipping %s: cannot read its limits\n", p->dir);
			continue;
		}
		if (p->max_khz > a->top_khz)
			a->top_khz = p->max_khz;
		a->n++;
	}
	closedir(d);
	if (a->n == 0) {
		fprintf(stderr, "no usable cpufreq policy under %s\n", cpufreq_dir);
		return -1;
	}
	return 0;
}

int act_set_cap(struct actuator *a, int cap_mhz)
{
	int i, failed = 0;

	for (i = 0; i < a->n; i++) {
		const struct act_policy *p = &a->p[i];
		long khz;

		if (cap_mhz <= 0) {
			khz = p->orig_khz;
		} else {
			/* Same share of this cluster's top as the cap is of the fastest one's.
			 * long long: 4400000 (the cap in kHz) x 4400000 kHz does not fit in 32 bits. */
			khz = (long)((long long)cap_mhz * 1000 * p->max_khz / a->top_khz);
			if (khz > p->max_khz)
				khz = p->max_khz;
			if (khz < p->min_khz)
				khz = p->min_khz;
		}
		if (write_max(a, p, khz) != 0)
			failed++;
	}
	return failed;
}
