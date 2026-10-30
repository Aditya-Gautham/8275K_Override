# Independent, sensor-only firmware. Never writes the competition build's bin/.
ROOT=.
FWDIR=../../firmware
BINDIR=./bin
SRCDIR=./src
INCDIR=../../include
EXTRA_INCDIR=./include
CEXTS=c
ASMEXTS=s S
CXXEXTS=cpp c++ cc
WARNFLAGS+=-Wno-deprecated-declarations
EXCLUDE_SRCDIRS+=$(SRCDIR)/recorder_r4.cpp
USE_PACKAGE=0
IS_LIBRARY=0
.DEFAULT_GOAL=quick
include ../../common.mk
