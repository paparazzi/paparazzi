# Hey Emacs, this is a -*- makefile -*-
#
#   Copyright (C) 2004 Pascal Brisset, Antoine Drouin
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
#

# Quiet compilation
Q=@
PLAY_BUILD_DIR := ../../var/build/play
CMAKE ?= cmake
PLAY_BACKEND ?= auto
.DEFAULT_GOAL := all
GOALS := $(or $(MAKECMDGOALS),all)
OCAML_GOALS := $(filter-out play play-qt sd2log clean,$(GOALS))

ifneq ($(OCAML_GOALS),)
LOCAL_ROOT := $(abspath ../..)
# Only the player pins both paths. Other OCaml tools may use a separate home.
ifneq ($(filter play play-ocaml play.ocaml.tmp,$(GOALS)),)
override PAPARAZZI_SRC := $(LOCAL_ROOT)
override PAPARAZZI_HOME := $(LOCAL_ROOT)
else
override PAPARAZZI_SRC := $(or $(PAPARAZZI_SRC),$(LOCAL_ROOT))
override PAPARAZZI_HOME := $(or $(PAPARAZZI_HOME),$(PAPARAZZI_SRC))
endif
include ../Makefile.ocaml
INCLUDES=
PKG = -package glibivy,pprz,$(USE_LABELGTK)
LINKPKG = $(PKG) -linkpkg -dllpath-pkg pprz,pprzlink,$(USE_LABELGTK)

ifeq ($(USE_LABELGTK),lablgtk2)
GTK_TOOLS = plotter
XPKG = -package lablgtk2,pprz.xlib
LABLGTK2GLADE = $(shell ocamlfind query -p-format lablgtk2.glade 2>/dev/null)
ifneq ($(LABLGTK2GLADE),)
GTK_TOOLS += logplotter
XPKG = -package lablgtk2,pprz.xlib,lablgtk2.glade
endif
XLINKPKG = $(XPKG) -linkpkg -dllpath-pkg pprz.xlib,pprzlink,$(USE_LABELGTK)
endif

all: sd2log $(GTK_TOOLS) play
OCAML_GOALS := $(patsubst all,$(GTK_TOOLS),$(OCAML_GOALS))

# Bootstrap before the sub-make scans OCaml dependencies.
play-ocaml:
ifeq ($(USE_LABELGTK),)
	$(error OCaml play needs ocamlfind and lablgtk2 or lablgtk3)
endif
	$(Q)if [ ! -f "$(LIBPPRZCMA)" ] || [ ! -f "$(LIBPPRZLINKCMA)" ]; then \
	  $(MAKE) -C ../.. libpprz PAPARAZZI_SRC="$(LOCAL_ROOT)" PAPARAZZI_HOME="$(LOCAL_ROOT)"; \
	fi
	$(Q)$(MAKE) play.ocaml.tmp
	$(Q)mv -f play.ocaml.tmp play

# Wait only for objects shared with other requested tools before the fallback sub-make.
ifneq ($(filter play-nox,$(OCAML_GOALS)),)
play: | play_core.cmo
endif
ifneq ($(filter logplotter,$(OCAML_GOALS)),)
play: | log_file.cmo
endif

# PprzLink and Env capture paths at module initialization, before play.ml runs.
play.ocaml.tmp: play_paths.cmo log_file.cmo play_core.cmo play.cmo $(LIBPPRZCMA) $(LIBPPRZLINKCMA)
	@echo "OL play ($(USE_LABELGTK))"
	$(Q)$(OCAMLC) $(INCLUDES) -o $@ -dontlink unix -passopt unix.cma -passopt $< \
	  $(LINKPKG) $(filter-out $<,$^)

play-nox : play_core.cmo play-nox.cmo $(LIBPPRZCMA) $(LIBPPRZLINKCMA)
	@echo OL $@
	$(Q)$(OCAMLC) $(INCLUDES) -o $@ $(LINKPKG) $^

plotter : plotter.cmo $(LIBPPRZCMA) $(LIBPPRZLINKCMA) $(XLIBPPRZCMA)
	@echo OL $@
	$(Q)$(OCAMLC) $(INCLUDES) -o $@ $(XLINKPKG) gtkInit.cmo $^

logplotter : log_file.cmo gtk_export.cmo export.cmo logplotter.cmo $(LIBPPRZCMA) $(LIBPPRZLINKCMA) $(XLIBPPRZCMA)
	@echo OL $@
	$(Q)$(OCAMLC) $(INCLUDES) -o $@ $(XLINKPKG) gtkInit.cmo $^

# Target for bytecode executable (if ocamlopt is not available)
# plot : log_file.cmo gtk_export.cmo export.cmo plot.cmo
#	@echo OL $@
#	$(Q)$(OCAMLC) $(INCLUDES) -o $@ unix.cma str.cma xml-light.cma glibivy-ocaml.cma lablgtk.cma lib-pprz.cma lablglade.cma gtkInit.cmo  $^

%.cmo: %.ml
	@echo OC $<
	$(Q)$(OCAMLC) $(OCAMLCFLAGS) $(INCLUDES) -c $(PKG) $<
%.cmi: %.mli
	@echo OCI $<
	$(Q)$(OCAMLC) $(OCAMLCFLAGS) $(INCLUDES) -c $(PKG) $<
%.cmx: %.ml
	@echo OOC $<
	$(Q)$(OCAMLOPT) $(OCAMLCFLAGS) $(INCLUDES) -c $(PKG) $<

export.cmo : gtk_export.cmo
export.cmx : gtk_export.cmx

UNAME = $(shell uname -s)
ifeq ("$(UNAME)","Darwin")
	MKTEMP = gmktemp
else
	MKTEMP = mktemp
endif

gtk_export.ml : export.glade
	@echo GLADE $@
	$(eval $@_TMP := $(shell $(MKTEMP)))
	$(Q)grep -v invisible_char $< > $($@_TMP)
	$(Q)lablgladecc2 -root export -hide-default $($@_TMP) | grep -B 1000000 "  end" > $@
	$(Q)rm -f $($@_TMP)

ifneq ($(filter-out play-ocaml,$(OCAML_GOALS)),)
# GTK2 and GTK3 objects are not interchangeable. Invalidate them on a switch.
GTK_DEPS := $(USE_LABELGTK).depend
log_file.cmo play_core.cmo play.cmo: $(GTK_DEPS)
$(GTK_DEPS): Makefile
	@echo DEPEND $@
	$(Q)$(OCAMLDEP) -I $(LIBPPRZDIR) *.ml* > .depend.tmp
	$(Q)rm -f lablgtk2.depend lablgtk3.depend
	$(Q)mv -f .depend.tmp $@

include $(GTK_DEPS)
endif
endif

CC = gcc
CFLAGS=-g -O2 -Wall

sd2log: sd2log.c
	@echo CC $@
	$(Q)$(CC) $(CFLAGS) -o $@ $^ -lz

.PHONY: all clean play play-qt play-ocaml play.ocaml.tmp
ifeq ($(PLAY_BACKEND),auto)
play:
# Without GTK, the player remains optional for the aggregate build only.
ifeq ($(or $(filter play,$(GOALS)),$(USE_LABELGTK)),)
	$(Q)$(MAKE) play-qt || echo "WARNING: Qt build failed and no OCaml GTK bindings found; skipping play." >&2
else
	$(Q)$(MAKE) play-qt || { \
	  echo "WARNING: Qt build failed; falling back to OCaml play." >&2; \
	  $(MAKE) play-ocaml; \
	}
endif
else ifeq ($(PLAY_BACKEND),qt)
play: play-qt
else ifeq ($(PLAY_BACKEND),ocaml)
play:
	$(Q)$(MAKE) play-ocaml
else
play:
	$(error PLAY_BACKEND must be auto, qt or ocaml)
endif

play-qt:
	$(Q)$(CMAKE) -S . -B "$(PLAY_BUILD_DIR)" -DCMAKE_BUILD_TYPE=Release
	$(Q)$(CMAKE) --build "$(PLAY_BUILD_DIR)" --config Release --target play
	$(Q)cp "$(PLAY_BUILD_DIR)/bin/play" play.qt.tmp
	$(Q)mv -f play.qt.tmp play

clean:
	$(Q)rm -f *.opt *.out *~ core *.o *.bak .depend .depend.tmp lablgtk2.depend lablgtk3.depend *.cm* \
	  play play.qt.tmp play.ocaml.tmp logplotter plotter gtk_export.ml sd2log
	$(Q)rm -rf "$(PLAY_BUILD_DIR)"
