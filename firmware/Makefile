CC      ?= gcc
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer
COMMON  := $(wildcard common/*.c)
MOCK    := tests/mock_hal.c

all: test

build/test_main: $(COMMON) $(MOCK) tests/test_main.c
	@mkdir -p build && $(CC) $(CFLAGS) $^ -o $@
build/sim_node: $(COMMON) $(MOCK) tests/sim_node.c
	@mkdir -p build && $(CC) $(CFLAGS) $^ -o $@

test: build/test_main build/sim_node
	./build/test_main
	python3 ../tools/test_gl_ground.py

clean:
	rm -rf build
.PHONY: all test clean
