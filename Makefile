CC      ?= gcc
BUILD_VER ?= $(shell date -u +"%Y.%m.%d-%H:%M")
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Werror -MMD -MP -Iinclude -DUWB_BUILD_VERSION=\"$(BUILD_VER)\"
LDFLAGS := -lm -lpthread -lutil

CORE_SRCS := src/uwb_proto.c src/uwb_math.c src/uwb_io.c
UI_SRCS   := $(CORE_SRCS) src/uwb_term.c src/uwb_ui.c

CORE_OBJS := $(patsubst src/%.c,build/obj/%.o,$(CORE_SRCS))
UI_OBJS   := $(patsubst src/%.c,build/obj/%.o,$(UI_SRCS))
ALL_DEPS  := $(wildcard build/obj/*.d)

.PHONY: all test sim host drone clean

all: test sim drone

build/obj/%.o: src/%.c | build/obj
	$(CC) $(CFLAGS) -c $< -o $@

build/obj/test_uwb.o: tests/test_uwb.c | build/obj
	$(CC) $(CFLAGS) -c $< -o $@

build/obj/main_ground.o: src/main_ground.c | build/obj
	$(CC) $(CFLAGS) $$(pkg-config --cflags libdrm 2>/dev/null || echo -I/usr/include/libdrm) -c $< -o $@

build/obj/main_drone.o: src/main_drone.c | build/obj
	$(CC) $(CFLAGS) -c $< -o $@

build/obj/main_sim.o: src/main_sim.c | build/obj
	$(CC) $(CFLAGS) -c $< -o $@

test: build/test_uwb
	./build/test_uwb

build/test_uwb: $(UI_OBJS) build/obj/test_uwb.o | build
	$(CC) $^ -o $@ $(LDFLAGS)

sim: build/uwb_sim
	./build/uwb_sim /tmp/uwb_lite_preview.ppm

build/uwb_sim: $(UI_OBJS) build/obj/main_sim.o | build
	$(CC) $^ -o $@ $(LDFLAGS)

host: build/uwb_lab

build/uwb_lab: $(UI_OBJS) build/obj/main_ground.o | build
	$(CC) $^ $$(pkg-config --libs libdrm 2>/dev/null || echo -ldrm) $(LDFLAGS) -o $@

drone: build/uwb_drone

build/uwb_drone: $(CORE_OBJS) build/obj/main_drone.o | build
	$(CC) $^ -o $@ $(LDFLAGS)

build:
	mkdir -p build

build/obj: | build
	mkdir -p build/obj

clean:
	rm -rf build /tmp/uwb_lite_preview.ppm

-include $(ALL_DEPS)
