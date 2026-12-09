# Host-side tests: build and run with a native C compiler (gcc or clang).
#   make -C test          build and run all tests
#   make -C test csv      also write waveforms to test/out/*.csv
#
# The simulations are built for each control mode and for each board's
# configuration (the boards differ in voltage limits and DC-link voltage).

CC      ?= cc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Wno-unknown-pragmas -D_DEFAULT_SOURCE
LDLIBS  = -lm

SRC_CTRL = ../src/control/ctrl.c ../src/control/droop.c
SRC_APP  = ../src/app/app_buck.c ../src/app/app_inverter.c
HDRS     = ../src/config.h ../src/app/app.h ../src/control/ctrl.h \
           ../src/control/droop.h test_util.h
OUT      = build

# Three boards in parallel with droop: the bench hardware (F280049C +
# DRV8323RS), closed loop.
DEFS_parallel = -DCONTROL_MODE=1 -DBOARD_SELECT=2

# name : -D flags
SIMS = ol_f28379d cl_f28379d ol_drv8323rs cl_drv8323rs
DEFS_ol_f28379d    = -DCONTROL_MODE=0 -DBOARD_SELECT=1
DEFS_cl_f28379d    = -DCONTROL_MODE=1 -DBOARD_SELECT=1
DEFS_ol_drv8323rs  = -DCONTROL_MODE=0 -DBOARD_SELECT=2
DEFS_cl_drv8323rs  = -DCONTROL_MODE=1 -DBOARD_SELECT=2

.PHONY: all run csv clean

all: run

$(OUT):
	mkdir -p $(OUT)

$(OUT)/test_ctrl: test_ctrl.c $(SRC_CTRL) $(HDRS) | $(OUT)
	$(CC) $(CFLAGS) -o $@ $(filter %.c,$^) $(LDLIBS)

$(OUT)/test_droop: test_droop.c $(SRC_CTRL) $(HDRS) | $(OUT)
	$(CC) $(CFLAGS) -o $@ $(filter %.c,$^) $(LDLIBS)

$(OUT)/sim_parallel: sim_parallel.c ../src/app/app_inverter.c $(SRC_CTRL) $(HDRS) | $(OUT)
	$(CC) $(CFLAGS) $(DEFS_parallel) -o $@ $(filter %.c,$^) $(LDLIBS)

$(OUT)/sim_%: sim.c $(SRC_APP) $(SRC_CTRL) $(HDRS) | $(OUT)
	$(CC) $(CFLAGS) $(DEFS_$*) -o $@ $(filter %.c,$^) $(LDLIBS)

# Run every binary even if an earlier one fails, then fail if any did.
run: $(OUT)/test_ctrl $(OUT)/test_droop $(addprefix $(OUT)/sim_,$(SIMS)) $(OUT)/sim_parallel
	@rc=0; \
	echo "=== control blocks ==="; ./$(OUT)/test_ctrl || rc=1; \
	echo "=== droop blocks ==="; ./$(OUT)/test_droop || rc=1; \
	for s in $(SIMS); do \
	  echo "=== simulation: $$s ==="; ./$(OUT)/sim_$$s || rc=1; \
	done; \
	echo "=== simulation: three boards in parallel ==="; ./$(OUT)/sim_parallel || rc=1; \
	if [ $$rc -ne 0 ]; then echo "SOME TESTS FAILED"; else echo "ALL TESTS PASSED"; fi; \
	exit $$rc

csv: $(addprefix $(OUT)/sim_,$(SIMS)) $(OUT)/sim_parallel
	@for s in $(SIMS); do mkdir -p out/$$s; ./$(OUT)/sim_$$s out/$$s > /dev/null; done
	@mkdir -p out/parallel; ./$(OUT)/sim_parallel out/parallel > /dev/null
	@echo "waveforms written to test/out/<build>/*.csv"

clean:
	rm -rf $(OUT) out
