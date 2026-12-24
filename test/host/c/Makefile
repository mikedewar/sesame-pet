# Build the host-side C test binary against the same .c sources the
# firmware links. No ESP-IDF toolchain involved — plain gcc on the Pi.

CC      ?= gcc
CFLAGS  ?= -O0 -g -Wall -Wextra -std=c11
LDFLAGS ?= -lm

ROOT    := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../../..)
COMP    := $(ROOT)/components
OUT     := $(ROOT)/test-results/host-c
BIN     := $(OUT)/test_runner

SRCS := \
  test_runner.c \
  $(COMP)/audio_utils/audio_utils.c \
  $(COMP)/diag_proto/diag_proto.c

INCS := \
  -I$(COMP)/audio_utils/include \
  -I$(COMP)/diag_proto/include

$(BIN): $(SRCS) | $(OUT)
	$(CC) $(CFLAGS) $(INCS) $(SRCS) -o $(BIN) $(LDFLAGS)

$(OUT):
	mkdir -p $(OUT)

.PHONY: run clean
run: $(BIN)
	$(BIN)

clean:
	rm -rf $(OUT)
