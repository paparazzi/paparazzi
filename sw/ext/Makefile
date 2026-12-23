# Hey Emacs, this is a -*- makefile -*-
#
#   Copyright (C) 2012 The Paparazzi Team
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
# along with paparazzi; see the file COPYING.  If not, write to
# the Free Software Foundation, 59 Temple Place - Suite 330,
# Boston, MA 02111-1307, USA.

# The default is to produce a quiet echo of compilation commands
# Launch with "make Q=''" to get full echo

Q=@

PAPARAZZI_SRC=../..
EXT_DIR=$(PAPARAZZI_SRC)/sw/ext

#
# find compiler toolchain
#
include $(PAPARAZZI_SRC)/conf/Makefile.arm-embedded-toolchain

MY_PYTHON := $(shell echo `which python3`)
# the MAVLink generator (pymavlink) needs Python 3.10 or newer (Ubuntu 22.04 or newer)
MY_MAVLINKTOOLS := $(shell $(MY_PYTHON) -c 'import sys; print(sys.version_info >= (3, 10))')
MY_DRONECANTOOLS := $(shell $(MY_PYTHON) -c 'import em, pexpect' 2>&1)
CMAKE_INSTALLED := $(shell command -v cmake 2>/dev/null)

all: chibios fatfs libsbp TRICAL hacl-c key_generator rustlink mavlink dronecan unifiedmocaprouter

# update (and init if needed) all submodules
update_submodules:
	$(Q)if [ -d $(PAPARAZZI_SRC)/.git ]; then \
		cd $(PAPARAZZI_SRC) && git submodule update --init --recursive; \
	fi

# update (and init if needed) a specific submodule, preserving any explicitly checked-out branch
%.update:
	$(Q)if [ -d $(PAPARAZZI_SRC)/.git ]; then \
		if [ -e $(PAPARAZZI_SRC)/sw/ext/$*/.git ] && git -C $(PAPARAZZI_SRC)/sw/ext/$* symbolic-ref -q HEAD >/dev/null 2>&1; then \
			echo "sw/ext/$* is on branch $$(git -C $(PAPARAZZI_SRC)/sw/ext/$* symbolic-ref --short HEAD), keeping branch state"; \
		else \
			cd $(PAPARAZZI_SRC) && git submodule update --init --recursive sw/ext/$*; \
		fi; \
	fi

# sync a specific submodule
%.sync:
	$(Q)if [ -d $(PAPARAZZI_SRC)/.git ]; then \
		cd $(PAPARAZZI_SRC) && git submodule sync --recursive sw/ext/$*; \
	fi

hacl-c: hacl-c.update

key_generator: key_generator.update

rustlink: rustlink.update

chibios: chibios.sync chibios.update

TRICAL: TRICAL.update

fatfs: fatfs.sync fatfs.update

mavlink: mavlink.update mavlink.build

mavlink.build:
ifeq ($(MY_MAVLINKTOOLS),True)
	@echo GENERATE $(PAPARAZZI_SRC)/var/include/mavlink
	$(Q)PYTHONPATH=$(EXT_DIR)/mavlink $(MY_PYTHON) $(EXT_DIR)/mavlink/pymavlink/tools/mavgen.py --output $(PAPARAZZI_SRC)/var/include/mavlink --lang C $(EXT_DIR)/mavlink/message_definitions/v1.0/ardupilotmega.xml --wire-protocol 2.0 --no-validate > /dev/null
	$(Q)PYTHONPATH=$(EXT_DIR)/mavlink $(MY_PYTHON) $(EXT_DIR)/mavlink/pymavlink/tools/mavgen.py --output $(PAPARAZZI_SRC)/var/include/mavlink --lang C $(EXT_DIR)/mavlink/message_definitions/v1.0/paparazzi.xml --wire-protocol 2.0 --no-validate > /dev/null
else
	@echo MAVLink code not generated: the generator needs Python 3.10 or newer \(Ubuntu 22.04 or newer\)
	$(Q)rm -rf $(PAPARAZZI_SRC)/var/include/mavlink # old generated code does not match the airborne code
endif

libsbp: libsbp.update

pprzlink: pprzlink.update pprzlink.build

pprzlink.build:
	$(Q)$(MAKE) -C pprzlink

opencv_bebop: opencv_bebop.update opencv_bebop.build

opencv_bebop.build:
	$(Q)$(MAKE) -C opencv_bebop

dronecan:
ifneq ($(findstring ModuleNotFoundError, $(MY_DRONECANTOOLS)),ModuleNotFoundError)
	$(Q)$(MAKE) -C dronecan
else
	@echo "dronecan code not generated, missing Python package empy or pexpect (Ubuntu: sudo apt install python3-empy python3-pexpect)"
endif

unifiedmocaprouter: unifiedmocaprouter.update unifiedmocaprouter.build

unifiedmocaprouter.build:
ifeq ($(CMAKE_INSTALLED),)
	@echo "cmake is not installed. Please install cmake to build unifiedmocaprouter."
else
	+$(Q)$(MAKE) --no-print-directory -C $(EXT_DIR)/unifiedmocaprouter
endif

clean:
	$(Q)if [ -f unifiedmocaprouter/Makefile ]; then \
		$(MAKE) -C unifiedmocaprouter clean; \
	fi


clean_opencv_bebop:
	$(Q)if [ -f opencv_bebop/Makefile ]; then \
		$(MAKE) -C opencv_bebop clean; \
	fi

.NOTPARALLEL: 
.PHONY: all clean update_submodules \
		chibios fatfs \
		mavlink.build libsbp pprzlink pprzlink.build opencv_bebop \
		opencv_bebop.build clean_opencv_bebop unifiedmocaprouter TRICAL dronecan
