# Makefile for the PolyWave 2 cocotb testbench (cocotb 2.1, Icarus Verilog).
# See https://docs.cocotb.org/en/stable/quickstart.html for more info.
#
#   make                          RTL simulation, all tests
#   make WAVES=1                  also write sim_build/rtl/tb.fst
#   make COCOTB_TEST_FILTER=test_reset_state     run one test
#   make GATES=yes                gate-level simulation of gate_level_netlist.v
#   make GATES=yes GL_POWER_PINS=no GL_NETLIST=<file>
#                                 same, for a netlist without cell power pins
#                                 (for example the Yosys netlist written by
#                                 checks/synth.sh)
#
# cocotb-config must be on PATH (for example: source ../.venv/bin/activate).
# In the GF180 container add ICARUS_BIN_DIR=/usr/local/bin: the Nix build of
# vvp cannot load the system libpython that cocotb needs.

# defaults
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v pw2_core.v

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD        = sim_build/rtl
export PW2_NETLIST = RTL
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate-level simulation (netlist of the hardened top, gf180mcu 7-track cells):
SIM_BUILD        ?= sim_build/gl
export PW2_NETLIST = gate-level ($(notdir $(GL_NETLIST)))
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
COMPILE_ARGS    += -DUNIT_DELAY=\#1
ifneq ($(GL_POWER_PINS),no)
COMPILE_ARGS    += -DUSE_POWER_PINS
endif
VERILOG_SOURCES += $(PDK_ROOT)/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/verilog/primitives.v
VERILOG_SOURCES += $(PDK_ROOT)/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/verilog/gf180mcu_fd_sc_mcu7t5v0.v

# this gets copied in by the hardening flow
GL_NETLIST ?= $(PWD)/gate_level_netlist.v
VERILOG_SOURCES += $(GL_NETLIST)

endif

# The four DAC macros are simulated with the behavioural model, in RTL and
# at gate level. Never add src/pw2_dac_bb.v here (same module name).
VERILOG_SOURCES += $(SRC_DIR)/pw2_dac_model.v

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS += -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
COCOTB_TOPLEVEL = tb

# Python test module (test.py)
COCOTB_TEST_MODULES = test

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim
