# Makefile for CHRONOS-4 cocotb RTL & Gate-Level Simulation
SIM ?= icarus
FST ?= -fst
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(CURDIR)/../src

PROJECT_SOURCES = \
	sram_bb.v \
	fifo_sync.v \
	crc_stuffer.v \
	pin_crossbar.v \
	chronos4_core.v \
	shared_bus_trace.v \
	host_spi.v \
	project.v

SRAM_MODELS = \
	$(CURDIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
	$(CURDIR)/sram_model/RM_IHPSG13_1P_256x32_c2_bm_bist.v \
	$(CURDIR)/sram_model/RM_IHPSG13_1P_512x32_c2_bm_bist.v

COMPILE_ARGS += -DSIM -DFUNCTIONAL

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(SRAM_MODELS)
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD = sim_build/gl
COMPILE_ARGS += -DGL_TEST
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(SRAM_MODELS)
VERILOG_SOURCES += $(CURDIR)/gate_level_netlist.v

endif

COMPILE_ARGS += -I$(SRC_DIR)
VERILOG_SOURCES += $(CURDIR)/tb.v
TOPLEVEL = tb
COCOTB_TEST_MODULES ?= test,test_rtl_defects

include $(shell cocotb-config --makefiles)/Makefile.sim
