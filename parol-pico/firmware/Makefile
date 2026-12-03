# Host builds (PC/Linux): unit tests and simulator. The Pico build uses CMake in pico/.
CC ?= gcc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -g
CORE = core/motion.c core/protocol.c

.PHONY: test sim clean
test: build/test_motion
	./build/test_motion

sim: build/parol_sim

build/test_motion: test/test_motion.c $(CORE) core/*.h | build
	$(CC) $(CFLAGS) -fsanitize=address,undefined -o $@ test/test_motion.c $(CORE)

build/parol_sim: sim/sim.c $(CORE) core/*.h | build
	$(CC) $(CFLAGS) -D_DEFAULT_SOURCE -o $@ sim/sim.c $(CORE) -lutil

build:
	mkdir -p build

clean:
	rm -rf build
