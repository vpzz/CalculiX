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
	src/common.c \
	src/model.c \
	src/element_types.c \
	src/material.c \
	src/material_nl.c \
	src/hyperelastic.c \
	src/element.c \
	src/solid.c \
	src/beam.c \
	src/beam_section.c \
	src/shell.c \
	src/connection.c \
	src/contact.c \
	src/dynamics.c \
	src/solver_spooles.c \
	src/solver_arpack.c \
	src/analysis.c \
	src/nlgeom.c \
	src/input.c \
	src/output.c

LIB_OBJECTS = $(patsubst src/%.c,$(OBJ_DIR)/%.o,$(COMMON_SOURCES))
MAIN_OBJECT = $(OBJ_DIR)/main.o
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

$(OBJ_DIR)/%.o: src/%.c | $(OBJ_DIR)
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
