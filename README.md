# capgovd

A small user-space thermal governor for the **Surface Pro 9** (Intel i5-1235U) under
Linux, in C99. When the Surface's skin (chassis) sensor tz04 reaches about 50 °C, the
embedded controller pulls BD PROCHOT and the CPU drops to 400 MHz at once (all four
clamps I logged came at tz04 49.8-50.0 °C). No setting in Windows or ThrottleStop switches
it off. capgovd holds tz04 at 48-49 °C by moving the CPU frequency cap
(`scaling_max_freq`) so that the clamp never fires. Below 46 °C it does nothing. The
clamp itself is never touched.

It is a port of **chassiscap v3.6**, the PowerShell governor I wrote for the Surface Pro 9
on Windows, to Linux sysfs.

**Status: v1.0.** Unit tests and a smoke test run in CI. It has not been run on the
Surface yet, so no results are claimed.

**Version numbers.** capgovd itself starts at v1.0. The v3.6 in this README is chassiscap's
version, numbered across the builds I made for my own Surface before publishing it in
[surface-pro-9-windows-tuning](https://github.com/Ric89925/surface-pro-9-windows-tuning).

## How it works

Two loops, as in chassiscap v3.6:

- **Outer loop**, once per new temperature reading:
  `target = learned holding power + gain x (setpoint - temperature predicted ahead)`.
  The slope is smoothed (0.6 old, 0.4 new). The learned power drifts toward whatever
  power holds the setpoint; it only learns while the temperature is over the setpoint
  or the cap is really limiting (anti-windup).
- **Inner loop**, every poll: package power more than 5 % over the target lowers the
  cap 100 MHz; more than 30 % over jumps to `cap x (target / power)^0.35` (power rises
  roughly with frequency cubed). Below the target it raises the cap 100 or 300 MHz. At the
  emergency temperature, still rising, the cap drops to the floor.
- **Engage** on any of five tests (at the band, predicted ahead, power well above the
  learned value, 45 s ahead, slow climb); **release** below the release temperature.
- **Faults:** a failed read keeps the last good value. Without a power reading it
  steers on temperature alone. Without a temperature reading for 20 s it retries,
  keeping the cap, and releases after five errors. On SIGTERM or SIGINT the limits
  found at start are put back.
- The E-cores get the same share of their top speed as the cap is of the P-cores'
  (v3.6 gave the E-cores 75 % of the P-core cap, because their top is 75 % of the P-cores').

| File | Content |
|---|---|
| `src/control.c` | the controller: pure logic, no I/O, unit tested |
| `src/sensor.c` | tz04 (surface_thermal temp4); package power from the RAPL energy counter |
| `src/actuator.c` | `cpufreq/policy*/scaling_max_freq`, saved and restored |
| `src/config.c` | `key = value` profile, parsed and checked, never executed |
| `src/main.c` | the loop, logging, signals, `--dry-run` |

## Differences from chassiscap v3.6

- **Error count:** only a real temperature reading clears it. In v3.6 every poll that
  did not fail cleared it, so a dead sensor (one error every ~20 s) never reached
  five errors and the cap was never released. Found by `test_errors_while_capping`.
- **Not ported in v1.0:** the max-state lever and its "cap not holding" switch, the
  battery EPP boost, the process rule, Best-performance detection, clamp logging,
  AC/DC switching and the low-battery rule. These use Windows power-plan settings in
  v3.6.
- Temperatures hard-coded in v3.6 (for example 47.5 °C for the lookahead test)
  are written as offsets from the setpoint.
- No single-instance lock: start it from one service only.

## Build and test

```
make                 # ./capgovd
make test            # controller unit tests
make smoke           # the real binary on a fake sysfs tree, stopped with SIGTERM (Linux)
make CC=<NDK clang>  # Android-x86 (x86_64); see .github/workflows/ci.yml
```

CI builds with gcc and clang under `-std=c99 -Wall -Wextra -Wpedantic -Wshadow
-Wconversion -Werror`, runs both tests, and builds the Android-x86 (x86_64) binary with the NDK.

## Run

```
capgovd [--dry-run] profiles/surface-pro-9.conf
```

Needs root (it writes cpufreq files). `--dry-run` reads the sensors and prints the
writes instead of making them. The log goes to stdout.

The profile holds v3.6's values. Under Linux tz04 is `temp4_input` (label I_RTS4) of
the `surface_thermal` hwmon device; the Surface Pro 9 has no ACPI thermal zones. The
hwmon number can change between boots, so the profile ships with `hwmonN` in `temp_path`
and capgovd refuses to start until you put the real number there.

## License

GPL-3.0, see [LICENSE](LICENSE).
