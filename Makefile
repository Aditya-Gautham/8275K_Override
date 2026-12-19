################################################################################
######################### User configurable parameters #########################
# filename extensions
CEXTS:=c
ASMEXTS:=s S
CXXEXTS:=cpp c++ cc

# probably shouldn't modify these, but you may need them below
ROOT=.
FWDIR:=$(ROOT)/firmware
BINDIR=$(ROOT)/bin
SRCDIR=$(ROOT)/src
INCDIR=$(ROOT)/include

# pros/llemu.hpp deprecates its own namespace when liblvgl is absent (we draw with
# pros::screen instead), which spams every file that includes main.h.
WARNFLAGS+=-Wno-deprecated-declarations
EXTRA_CFLAGS=
EXTRA_CXXFLAGS=

# Team application + rebuilt hardware. Deferred experiments and legacy lift
# owners remain excluded. Only the dedicated adapter commands cascade motors.
EXCLUDE_SRCDIRS+=$(filter-out $(SRCDIR)/main.cpp $(SRCDIR)/autons.cpp $(SRCDIR)/robot $(SRCDIR)/lemlib $(SRCDIR)/subsystems $(SRCDIR)/cascade,$(wildcard $(SRCDIR)/*))
EXCLUDE_SRCDIRS+=$(filter-out $(SRCDIR)/subsystems/cascade.cpp $(SRCDIR)/subsystems/ratchet_claw.cpp $(SRCDIR)/subsystems/active_toggle.cpp,$(wildcard $(SRCDIR)/subsystems/*))
EXCLUDE_SRCDIRS+=$(filter-out $(SRCDIR)/cascade/estimator.cpp,$(wildcard $(SRCDIR)/cascade/*))
EXCLUDE_SRCDIRS+=$(filter-out $(SRCDIR)/robot/distance_odom.cpp $(SRCDIR)/robot/wall_localizer.cpp $(SRCDIR)/robot/screen_ui.cpp $(SRCDIR)/robot/telemetry.cpp $(SRCDIR)/robot/motion_runner.cpp $(SRCDIR)/robot/motion_log.cpp $(SRCDIR)/robot/cascade_capture.cpp $(SRCDIR)/robot/superstructure.cpp,$(wildcard $(SRCDIR)/robot/*))

# Set to 1 to enable hot/cold linking
USE_PACKAGE:=1

# Add libraries you do not wish to include in the cold image here
# EXCLUDE_COLD_LIBRARIES:= $(FWDIR)/your_library.a
EXCLUDE_COLD_LIBRARIES:= 

# Set this to 1 to add additional rules to compile your project as a PROS library template
IS_LIBRARY:=0
LIBNAME:=Barc
VERSION:=0.0.1

# EXCLUDE_SRC_FROM_LIB= $(SRCDIR)/unpublishedfile.c
# this line excludes opcontrol.c and similar files
EXCLUDE_SRC_FROM_LIB+=$(foreach file, $(SRCDIR)/main,$(foreach cext,$(CEXTS),$(file).$(cext)) $(foreach cxxext,$(CXXEXTS),$(file).$(cxxext)))

# files that get distributed to every user (beyond your source archive) - add
# whatever files you want here. This line is configured to add all header files
# that are in the the include directory get exported

TEMPLATE_FILES=$(INCDIR)/lemlib/*.hpp $(INCDIR)/lemlib/logger/*.hpp $(INCDIR)/lemlib/chassis/*.hpp $(INCDIR)/fmt/*.h $(INCDIR)/fmt/LICENSE $(FWDIR)/hot-cold-asset.mk $(ROOT)/static/example.txt $(INCDIR)/lemlib/LICENSE $(INCDIR)/lemlib/README.md $(INCDIR)/lemlib/VERSION

.DEFAULT_GOAL=quick

################################################################################
################################################################################
########## Nothing below this line should be edited by typical users ###########
-include ./common.mk

.PHONY: print-drive-sources
print-drive-sources:
	@$(foreach source,$(call CXXSRC,$(EXCLUDE_SRCDIRS)),printf '%s\n' '$(source)';)
