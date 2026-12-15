# 阶段1独立 C 实现构建与测试入口

CC ?= cc
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Wpedantic -Werror

SPOOLES_DIR ?= ../../../SPOOLES.2.2
SPOOLES_LIB = $(SPOOLES_DIR)/spooles.a
ARPACK_DIR ?= ../../../ARPACK
ARPACK_LIB = $(ARPACK_DIR)/libarpack_INTEL.a

CPPFLAGS += -Iinclude -isystem $(SPOOLES_DIR)
LDLIBS = $(SPOOLES_LIB) $(ARPACK_LIB) -lgfortran -lpthread -lm

BIN = ccx_c
BUILD_DIR = build
OBJ_DIR = $(BUILD_DIR)/obj
TEST_DIR = $(BUILD_DIR)/tests

COMMON_SOURCES = \
	src/core/common.c \
	src/model/model.c \
	src/model/model_material.c \
	src/model/model_elastic.c \
	src/model/model_section.c \
	src/model/model_load.c \
	src/model/model_contact.c \
	src/model/model_rigid.c \
	src/elements/element_types.c \
	src/materials/material.c \
	src/materials/material_nl.c \
	src/materials/material_plane_stress.c \
	src/materials/hyperelastic.c \
	src/elements/element.c \
	src/elements/solid_geometry.c \
	src/elements/solid_stiffness.c \
	src/elements/solid_loads.c \
	src/elements/solid_results.c \
	src/elements/solid_data.c \
	src/elements/beam.c \
	src/elements/beam_loads.c \
	src/elements/beam_section.c \
	src/elements/shell.c \
	src/elements/shell_loads.c \
	src/elements/shell_data.c \
	src/elements/connection.c \
	src/elements/mass.c \
	src/contact/contact.c \
	src/contact/contact_geometry.c \
	src/analysis/dynamics.c \
	src/analysis/dynamics_system.c \
	src/analysis/dynamics_state.c \
	src/solver/solver_spooles.c \
	src/solver/solver_arpack.c \
	src/analysis/analysis.c \
	src/analysis/analysis_results.c \
	src/analysis/analysis_static.c \
	src/analysis/analysis_eigen.c \
	src/analysis/nlgeom.c \
	src/analysis/nlgeom_assembly.c \
	src/analysis/nlgeom_kinematics.c \
	src/analysis/nlgeom_solid.c \
	src/analysis/nlgeom_beam_shell.c \
	src/analysis/nlgeom_results.c \
	src/input/input.c \
	src/input/input_mesh.c \
	src/input/input_material.c \
	src/input/input_section.c \
	src/input/input_load.c \
	src/input/input_contact.c \
	src/input/input_rigid.c \
	src/input/input_step.c \
	src/input/input_output.c \
	src/output/output.c \
	src/output/output_frd.c \
	src/output/output_dat.c \
	src/output/output_dynamic.c

LIB_OBJECTS = $(patsubst src/%.c,$(OBJ_DIR)/%.o,$(COMMON_SOURCES))
MAIN_SOURCE = src/core/main.c
MAIN_OBJECT = $(patsubst src/%.c,$(OBJ_DIR)/%.o,$(MAIN_SOURCE))
DEPENDENCIES = $(LIB_OBJECTS:.o=.d) $(MAIN_OBJECT:.o=.d)

TEST_SOURCE = tests/test_core.c
TEST_BIN = $(TEST_DIR)/test_core
SOLID_TEST_SOURCE = tests/test_solids.c
SOLID_TEST_BIN = $(TEST_DIR)/test_solids
STRUCT_TEST_SOURCE = tests/test_structures.c
STRUCT_TEST_BIN = $(TEST_DIR)/test_structures
EIGEN_TEST_SOURCE = tests/test_eigen.c
EIGEN_TEST_BIN = $(TEST_DIR)/test_eigen
NLGEOM_TEST_SOURCE = tests/test_nlgeom.c
NLGEOM_TEST_BIN = $(TEST_DIR)/test_nlgeom
MATERIAL_TEST_SOURCE = tests/test_material.c
MATERIAL_TEST_BIN = $(TEST_DIR)/test_material
CONTACT_TEST_SOURCE = tests/test_contact.c
CONTACT_TEST_BIN = $(TEST_DIR)/test_contact
DYNAMICS_TEST_SOURCE = tests/test_dynamics.c
DYNAMICS_TEST_BIN = $(TEST_DIR)/test_dynamics
BEAM_SECTION_TEST_SOURCE = tests/test_beam_section.c
BEAM_SECTION_TEST_BIN = $(TEST_DIR)/test_beam_section
HYPERELASTIC_TEST_SOURCE = tests/test_hyperelastic.c
HYPERELASTIC_TEST_BIN = $(TEST_DIR)/test_hyperelastic

.PHONY: all test clean

all: $(BIN)

$(SPOOLES_LIB):
	$(MAKE) -C $(SPOOLES_DIR) lib

$(OBJ_DIR):
	mkdir -p $@

$(TEST_DIR):
	mkdir -p $@

$(OBJ_DIR)/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c $< -o $@

$(BIN): $(LIB_OBJECTS) $(MAIN_OBJECT) $(SPOOLES_LIB) $(ARPACK_LIB)
	$(CC) $(CFLAGS) -o $@ $(LIB_OBJECTS) $(MAIN_OBJECT) $(LDLIBS)

$(TEST_BIN): $(TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(SOLID_TEST_BIN): $(SOLID_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(SOLID_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(STRUCT_TEST_BIN): $(STRUCT_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(STRUCT_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(EIGEN_TEST_BIN): $(EIGEN_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(EIGEN_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(NLGEOM_TEST_BIN): $(NLGEOM_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(NLGEOM_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(MATERIAL_TEST_BIN): $(MATERIAL_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(MATERIAL_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(CONTACT_TEST_BIN): $(CONTACT_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(CONTACT_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(DYNAMICS_TEST_BIN): $(DYNAMICS_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(DYNAMICS_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(BEAM_SECTION_TEST_BIN): $(BEAM_SECTION_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(BEAM_SECTION_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

$(HYPERELASTIC_TEST_BIN): $(HYPERELASTIC_TEST_SOURCE) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(HYPERELASTIC_TEST_SOURCE) $(LIB_OBJECTS) $(LDLIBS)

test: $(BIN) $(TEST_BIN) $(SOLID_TEST_BIN) $(STRUCT_TEST_BIN) $(EIGEN_TEST_BIN) $(NLGEOM_TEST_BIN) $(MATERIAL_TEST_BIN) $(CONTACT_TEST_BIN) $(DYNAMICS_TEST_BIN) $(BEAM_SECTION_TEST_BIN) $(HYPERELASTIC_TEST_BIN)
	mkdir -p $(BUILD_DIR)/test-work
	./$(TEST_BIN) $(BUILD_DIR)/test-work
	./$(SOLID_TEST_BIN) $(BUILD_DIR)/test-work
	./$(STRUCT_TEST_BIN) $(BUILD_DIR)/test-work
	./$(EIGEN_TEST_BIN) $(BUILD_DIR)/test-work
	./$(NLGEOM_TEST_BIN) $(BUILD_DIR)/test-work
	./$(MATERIAL_TEST_BIN) $(BUILD_DIR)/test-work
	./$(CONTACT_TEST_BIN) $(BUILD_DIR)/test-work
	./$(DYNAMICS_TEST_BIN) $(BUILD_DIR)/test-work
	./$(BEAM_SECTION_TEST_BIN)
	./$(HYPERELASTIC_TEST_BIN)
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_truss.sh
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_solids.sh
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_structures.sh
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_eigen.sh
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_nlgeom.sh
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_dynamics.sh
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_pipe.sh
	python3 tests/check_phase9_integration.py "$(CURDIR)/$(BIN)" "$(CURDIR)"

clean:
	rm -rf $(BUILD_DIR) $(BIN) tests/output

-include $(DEPENDENCIES)
