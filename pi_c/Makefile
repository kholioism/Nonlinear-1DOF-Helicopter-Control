# heli_ctl - Raspberry Pi controller of the 1-DOF helicopter, in C (POSIX threads).
# Build on the Pi:   make            -> build/heli_ctl
# Run:               ./build/heli_ctl --sim            (no hardware)
#                    sudo ./build/heli_ctl -c ../pi/config/local.yaml
# Test:              make test       (protocol + controller checks against the Python code)
CC      ?= gcc
CFLAGS  ?= -O2 -g
CFLAGS  += -std=gnu11 -Wall -Wextra -Wshadow -Wno-unused-parameter -Wno-format-truncation -pthread -MMD -MP \
           -Iinclude -I../firmware/include
LDLIBS  += -lm -pthread

SRC := $(wildcard src/*.c)
OBJ := $(SRC:src/%.c=build/%.o)

build/heli_ctl: $(OBJ)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

build/%.o: src/%.c | build
	$(CC) $(CFLAGS) -c -o $@ $<

build:
	mkdir -p build

build/parity: tests/parity.c src/smc.c src/reference.c src/config.c src/util.c | build
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

test: build/heli_ctl build/parity
	cd ../pi && python3 -m pytest -q ../pi_c/tests

clean:
	rm -rf build

.PHONY: test clean
-include $(OBJ:.o=.d)
