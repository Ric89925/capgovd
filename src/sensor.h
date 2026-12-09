/* sensor.h - capgovd's inputs: one temperature and one power reading, from sysfs.
 *
 * Temperature: a sysfs file holding one integer, divided by temp_div.
 *   On the Surface Pro 9 this is tz04: temp4_input of the surface_thermal hwmon
 *   device (label I_RTS4, millidegrees, div 1000).
 * Power: the RAPL package energy counter, power = energy change / time. This is
 *   the counter behind chassiscap's "Energy Meter PKG" on Windows. With power =
 *   none the controller steers on temperature alone.
 */
#ifndef CAPGOVD_SENSOR_H
#define CAPGOVD_SENSOR_H

#define SENSOR_PATH_MAX 256

enum sensor_power_kind {
	POWER_NONE = 0,   /* no meter: the controller steers on temperature alone */
	POWER_RAPL        /* power_dir = /sys/class/powercap/intel-rapl:0 */
};

struct sensor_config {
	char temp_path[SENSOR_PATH_MAX];
	int temp_div;                       /* 1000 for millidegrees */
	enum sensor_power_kind power_kind;
	char power_dir[SENSOR_PATH_MAX];
};

struct sensor {
	struct sensor_config cfg;
	/* RAPL: the last counter value and when it was read */
	int have_energy;
	unsigned long long last_uj;
	double last_t;
	unsigned long long max_uj;          /* the counter wraps to 0 after this */
};

/* Checks that the files can be read. Returns 0, or -1 with a message on stderr. */
int sensor_open(struct sensor *s, const struct sensor_config *cfg);

/* Each returns 0 and fills *out, or -1 if there is no usable value this time. */
int sensor_temp(const struct sensor *s, double *out_c);
int sensor_power(struct sensor *s, double now_s, double *out_w);

#endif
