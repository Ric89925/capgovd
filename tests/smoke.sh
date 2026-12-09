#!/bin/sh
# smoke.sh - runs the real capgovd binary in dry-run mode against a fake sysfs
# tree, then stops it with SIGTERM. Passes if it engages, stops cleanly (exit 0,
# "limits put back"), and the fake cpufreq file was never written.
# Linux only: it needs real signals.
set -eu

bin=${1:-./capgovd}
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT

mkdir -p "$dir/rapl" "$dir/cpufreq/policy0"
echo 49200        > "$dir/temp"                          # 49.2 C: at the band
echo 262143328850 > "$dir/rapl/max_energy_range_uj"
echo 1000000      > "$dir/rapl/energy_uj"
echo 400000       > "$dir/cpufreq/policy0/cpuinfo_min_freq"
echo 3300000      > "$dir/cpufreq/policy0/cpuinfo_max_freq"
echo 3300000      > "$dir/cpufreq/policy0/scaling_max_freq"

# chassiscap v3.6's values, with the fake paths.
cat > "$dir/profile.conf" <<EOF
setpoint = 48.5
band_high = 49.0
emergency = 49.6
release_below = 46.0
gain = 6.0
integral_s = 300
hot_gain = 3.0
lookahead_s = 20
start_w = 30
target_min_w = 6
target_max_w = 60
learned_min_w = 8
learned_max_w = 55
floor_mhz = 1600
max_mhz = 4400
engage_mhz = 3200
allcore_mhz = 3500
slow_from = 47.0
slow_slope = 0.012
slow_ahead_s = 90
slow_mark = 49.5
temp_path = $dir/temp
temp_div = 1000
power = rapl
power_dir = $dir/rapl
cpufreq_dir = $dir/cpufreq
EOF

"$bin" --dry-run "$dir/profile.conf" > "$dir/log" 2>&1 &
pid=$!
sleep 1
echo 41000000 > "$dir/rapl/energy_uj"                   # +40 J in ~1 s: about 40 W
sleep 2
kill -TERM "$pid"
status=0
wait "$pid" || status=$?
cat "$dir/log"

fail=0
[ "$status" -eq 0 ] || { echo "FAIL: exit status $status"; fail=1; }
grep -q "engage at 49.2 C" "$dir/log" || { echo "FAIL: no engage line"; fail=1; }
grep -q "stop: limits put back" "$dir/log" || { echo "FAIL: no clean stop"; fail=1; }
[ "$(cat "$dir/cpufreq/policy0/scaling_max_freq")" = 3300000 ] ||
	{ echo "FAIL: dry run wrote scaling_max_freq"; fail=1; }
[ "$fail" -eq 0 ] && echo "smoke: PASS"
exit "$fail"
