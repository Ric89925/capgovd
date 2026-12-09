/* actuator.h - capgovd's output: the CPU frequency cap, through Linux cpufreq.
 *
 * Writes scaling_max_freq of every cpufreq policy (one policy per CPU cluster).
 * The cap is given in MHz for the fastest cluster; every other cluster gets the
 * same share of its own top speed. chassiscap v3.6 did the same on Windows: the
 * E-cores got 75 % of the P-core cap, because their top speed is 75 % of the P-cores'.
 * The values found at start are kept, and put back on release and on exit.
 */
#ifndef CAPGOVD_ACTUATOR_H
#define CAPGOVD_ACTUATOR_H

#define ACT_MAX_POLICIES 16
#define ACT_PATH_MAX 256

struct act_policy {
	char dir[ACT_PATH_MAX];   /* e.g. /sys/devices/system/cpu/cpufreq/policy0 */
	long min_khz;             /* cpuinfo_min_freq: the hardware floor */
	long max_khz;             /* cpuinfo_max_freq: the hardware top */
	long orig_khz;            /* scaling_max_freq when capgovd started */
};

struct actuator {
	struct act_policy p[ACT_MAX_POLICIES];
	int n;
	long top_khz;             /* the highest max_khz of all policies */
	int dry_run;              /* 1 = print what would be written, write nothing */
};

/* Finds the policies under cpufreq_dir (normally /sys/devices/system/cpu/cpufreq)
 * and saves their current limits. Returns 0, or -1 with a message on stderr. */
int act_open(struct actuator *a, const char *cpufreq_dir, int dry_run);

/* Sets the cap. 0 puts back the values found at start. Returns the number of
 * writes that failed (0 = all done). */
int act_set_cap(struct actuator *a, int cap_mhz);

#endif
