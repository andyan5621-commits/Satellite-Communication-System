# Build all modules against an installed libpynq (TU/e 5EWC0 release).
#
#   make                      # build everything into ./build
#   make firmware             # build only the deployed firmware
#   make tracking_module      # build a single target
#   make run-tracking_module  # build and run a single target
#   make LIBPYNQ=/path/to/libpynq
#
# Run on the PYNQ board itself (native armv7 gcc).

LIBPYNQ ?= $(HOME)/libpynq-5EWC0-2023-v0.2.6

CC       ?= gcc
CFLAGS   ?= -O2 -g
CFLAGS   += -std=c99 -D_POSIX_C_SOURCE=200809L -Wall -Wextra
CPPFLAGS += -I$(LIBPYNQ)/library -I$(LIBPYNQ)/platform -I$(LIBPYNQ)/external
CPPFLAGS += -DLIBPYNQ_FONTS='"$(LIBPYNQ)/fonts"'
LDLIBS   += $(LIBPYNQ)/build/lib/libpynq.a -lm

BUILD := build

FIRMWARE := message_module tracking_module laser_module decoding_module
TOOLS    := servo_calibration coordinate_simulator
ALGOS    := mirror_geometry_tracking configurable_mapping_tracking direct_pulse_width_tracking \
            message_module_diagnostics json_trajectory_generator
BRINGUP  := uart_hello uart_rx_lcd uart_tx_loop coordinate_frame_v0 servo_sweep
TARGETS  := $(FIRMWARE) $(TOOLS) $(ALGOS) $(BRINGUP)

# Source directory for each target
src_of = $(firstword $(wildcard firmware/$(1)/main.c tools/$(1)/main.c algorithms/$(1)/main.c bringup/$(1)/main.c))

.PHONY: all firmware tools algorithms bringup clean $(TARGETS) $(addprefix run-,$(TARGETS))

all: $(addprefix $(BUILD)/,$(TARGETS))
firmware: $(addprefix $(BUILD)/,$(FIRMWARE))
tools:    $(addprefix $(BUILD)/,$(TOOLS))
algorithms: $(addprefix $(BUILD)/,$(ALGOS))
bringup:  $(addprefix $(BUILD)/,$(BRINGUP))

$(TARGETS): %: $(BUILD)/%

.SECONDEXPANSION:
$(BUILD)/%: $$(call src_of,$$*) $(LIBPYNQ)/build/lib/libpynq.a | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(LDLIBS) -o $@

$(LIBPYNQ)/build/lib/libpynq.a:
	$(MAKE) -C $(LIBPYNQ)

$(BUILD):
	mkdir -p $@

# libpynq needs raw I/O access to the PL registers
run-%: $(BUILD)/%
	sudo ./$<

clean:
	rm -rf $(BUILD)
