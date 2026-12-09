# Makefile - capgovd.
#   make            build ./capgovd
#   make test       build and run the controller unit tests
#   make smoke      run the real binary on a fake sysfs tree (Linux only)
# Pick the compiler with CC=..., e.g. an Android NDK clang (see .github/workflows/ci.yml).

WARN   = -std=c99 -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror
CFLAGS = -O2
LDLIBS = -lm
SRC    = src/control.c src/sensor.c src/actuator.c src/config.c src/main.c
HDR    = src/control.h src/sensor.h src/actuator.h src/config.h

all: capgovd

capgovd: $(SRC) $(HDR)
	$(CC) $(WARN) $(CFLAGS) -o $@ $(SRC) $(LDLIBS)

tests/test_control: tests/test_control.c src/control.c src/control.h
	$(CC) $(WARN) $(CFLAGS) -Isrc -o $@ tests/test_control.c src/control.c $(LDLIBS)

test: tests/test_control
	./tests/test_control

smoke: capgovd
	sh tests/smoke.sh ./capgovd

clean:
	rm -f capgovd capgovd.exe tests/test_control tests/test_control.exe

.PHONY: all test smoke clean
