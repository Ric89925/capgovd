/* control.h - capgovd's controller: pure logic, no file or clock access.
 *
 * Port of chassiscap v3.6's loop. It holds one temperature near a setpoint by
 * moving a CPU frequency cap so that measured power follows a power target:
 *   outer loop (each new temperature reading):
 *     target = learned holding power + gain * (setpoint - temperature predicted ahead)
 *   inner loop (each call): cap down when power is over the target, up when under.
 * The caller reads the sensors, passes the values in, and writes the cap that
 * comes back. Every call is one poll.
 */
#ifndef CAPGOVD_CONTROL_H
#define CAPGOVD_CONTROL_H

/* Settings. Loaded from a profile file; the comments give chassiscap v3.6's values. */
struct ctl_config {
	double setpoint;      /* temperature to hold, C (48.5) */
	double band_high;     /* engage at once at or above this, C (49.0) */
	double emergency;     /* cap straight to the floor while still rising, C (49.6) */
	double release_below; /* release the cap below this, C (46.0) */
	double gain;          /* W of target per C of error (6.0) */
	double integral_s;    /* time for the learned power to absorb an error, s (300) */
	double hot_gain;      /* learning speeds up this much above band_high (3.0) */
	double lookahead_s;   /* how far ahead the temperature is predicted, s (20) */
	double start_w;       /* first guess of the holding power, W (30) */
	double target_min_w;  /* power target limits, W (6, 60) */
	double target_max_w;
	double learned_min_w; /* learned holding power limits, W (8, 55) */
	double learned_max_w;
	int floor_mhz;        /* lowest cap (1600) */
	int max_mhz;          /* highest cap; reaching it means "no real limit" (4400) */
	int engage_mhz;       /* first cap when the controller engages (3200) */
	int allcore_mhz;      /* top all-core speed, used to estimate a jump (3500) */
	double slow_from;     /* "slow climb" test: from this temperature, C (47.0) */
	double slow_slope;    /*   rising at least this fast, C/s (0.012) */
	double slow_ahead_s;  /*   predicted this far ahead, s (90) */
	double slow_mark;     /*   reaches this, C (49.5) */
};

/* One poll's measurements. A sensor that could not be read this time has ok = 0. */
struct ctl_input {
	double now_s;   /* monotonic time, s */
	int temp_ok;
	double temp_c;
	int watts_ok;
	double watts;   /* CPU package power (RAPL), W */
};

/* What happened in this call, for the log. Bit flags: one call can report
 * more than one (for example the meter coming back in the same poll as a release). */
#define CTL_ENGAGE     0x01u /* reason names the test that started it */
#define CTL_RELEASE    0x02u
#define CTL_EMERGENCY  0x04u /* cap dropped to the floor */
#define CTL_METER_LOST 0x08u /* no power reading for 5 s: steering on temperature alone */
#define CTL_METER_BACK 0x10u
#define CTL_ERROR      0x20u /* no usable temperature; see ctl_step() */

struct ctl_output {
	int cap_mhz;          /* 0 = no cap (release all limits) */
	int cap_changed;      /* 1 = the caller must write cap_mhz now */
	unsigned events;      /* CTL_* flags */
	const char *reason;   /* engage test name, or NULL */
	int sleep_ms;         /* how long to wait before the next poll */
};

/* Everything the controller remembers between polls. Start it with ctl_init(). */
struct ctl_state {
	int throttling;       /* 1 while a cap is in force */
	int cap_mhz;
	int have_temp;        /* 0 until the first valid temperature */
	double temp;          /* last valid temperature, C */
	int have_last;        /* 0 until last_temp holds a value */
	double last_temp;     /* value at the last "fresh" reading */
	double last_temp_t;
	double slope;         /* smoothed C/s */
	double gap_s;         /* seconds between the last two fresh readings */
	double fast_w;        /* power averaged over ~1.5 s */
	double slow_w;        /* power averaged over ~10 s */
	double target_w;
	double learned_w;
	double last_tick_t;
	double last_temp_ok_t;
	double last_watts_ok_t;
	double last_move_t;
	double last_release_t;
	int meter_lost;
	int started;          /* 0 = the next call restarts the timers */
	int fail_count;       /* errors since the last real temperature reading */
};

void ctl_init(struct ctl_state *s, const struct ctl_config *c);

/* One poll. Returns 0, or -1 with CTL_ERROR set when there is no usable
 * temperature (none yet, or none for 20 s). As in chassiscap v3.1: while capping,
 * the cap stays and the next try comes in 3 s; after 5 errors in a row, or when
 * not capping, the cap is released and the next try comes in 30 s. Unlike v3.6,
 * only a real temperature reading clears the error count. */
int ctl_step(struct ctl_state *s, const struct ctl_config *c,
	     const struct ctl_input *in, struct ctl_output *out);

#endif
