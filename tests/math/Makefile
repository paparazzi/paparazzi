# Copyright (C) 2014 Piotr Esden-Tempski
#
# This file is part of paparazzi.
#
# paparazzi is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2, or (at your option)
# any later version.
#
# paparazzi is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with paparazzi; see the file COPYING.  If not, see
# <http://www.gnu.org/licenses/>.

# The default is to produce a quiet echo of compilation commands
# Launch with "make Q=''" to get full echo

# Make sure all our environment is set properly in case we run make not from toplevel director.
Q ?= @

PAPARAZZI_SRC ?= $(shell pwd)/../..
ifeq ($(PAPARAZZI_HOME),)
PAPARAZZI_HOME=$(PAPARAZZI_SRC)
endif

# export the PAPARAZZI environment to sub-make
export PAPARAZZI_SRC
export PAPARAZZI_HOME

MATHSRC_PATH=$(PAPARAZZI_SRC)/sw/airborne/math
MATHLIB_PATH=$(PAPARAZZI_SRC)/var/build/math

#####################################################
# All test_*.c files are built and run; add extra sources or flags per test below
# test_airspeed_sensors.c is built once per MS45xx configuration (see below)
TESTS = $(patsubst %.c,%.run,$(filter-out test_airspeed_sensors.c,$(wildcard test_*.c)))
TESTS += test_airspeed_sensors_a.run test_airspeed_sensors_b.run test_airspeed_sensors_gauge.run

###################################################
# You should not need to touch the rest of the file

TEST_VERBOSE ?= 0
ifneq ($(TEST_VERBOSE), 0)
VERBOSE = --verbose
endif

all: test

math_shlib:
	$(Q)cd $(MATHSRC_PATH); make shared_lib

build_tests: math_shlib $(TESTS)

test: build_tests
	LD_LIBRARY_PATH=$(MATHLIB_PATH):$$LD_LIBRARY_PATH prove $(VERBOSE) --exec '' $(addprefix ./,$(TESTS))

# test_state_interface also depends on state.c
test_state_interface.run: $(PAPARAZZI_SRC)/sw/airborne/state.c

# test_wls_alloc also depends on the WLS solver (not in the math library)
test_wls_alloc.run: $(MATHSRC_PATH)/wls/wls_alloc.c $(MATHSRC_PATH)/qr_solve/r8lib_min.c $(MATHSRC_PATH)/qr_solve/qr_solve.c
test_wls_alloc.run: USER_CFLAGS += -O2 -DTEST_ALLOC -DWLS_N_U_MAX=8 -DWLS_N_V_MAX=4

# airspeed drivers, one build per MS45xx configuration
test_airspeed_sensors_a.run: USER_CFLAGS += -DMS45XX_CFG=0
test_airspeed_sensors_b.run: USER_CFLAGS += -DMS45XX_CFG=1
test_airspeed_sensors_gauge.run: USER_CFLAGS += -DMS45XX_CFG=2
test_airspeed_sensors_%.run: test_airspeed_sensors.c | math_shlib
	@echo BUILD $@
	$(Q)$(CC) -I$(PAPARAZZI_SRC)/sw/airborne -I$(PAPARAZZI_SRC)/sw/include -I$(PAPARAZZI_SRC)/tests/common $(USER_CFLAGS) $(PAPARAZZI_SRC)/tests/common/tap.c $^ -lm -o $@

%.run: %.c | math_shlib
	@echo BUILD $@
	$(Q)$(CC) -L$(MATHLIB_PATH) -I$(PAPARAZZI_SRC)/sw/airborne -I$(PAPARAZZI_SRC)/sw/include -I$(PAPARAZZI_SRC)/tests/common $(USER_CFLAGS) $(PAPARAZZI_SRC)/tests/common/tap.c $^ -lpprzmath -lm -o $@

clean:
	$(Q)rm -f $(MATHLIB_PATH)/*.o $(MATHLIB_PATH)/libpprzmath.so
	$(Q)rm -f $(TESTS)


.PHONY: math_shlib build_tests test clean all
