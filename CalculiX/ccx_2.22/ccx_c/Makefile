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
	src/model/model_spring.c \
	src/model/model_gap.c \
	src/model/model_dashpot.c \
	src/model/model_section.c \
	src/model/model_composite.c \
	src/model/model_load.c \
	src/model/model_initial_strain.c \
	src/model/model_initial_stress.c \
	src/model/model_heat.c \
	src/model/model_contact.c \
	src/model/model_gap_conductance.c \
	src/model/model_pretension.c \
	src/model/model_rigid.c \
	src/model/model_mpc.c \
	src/model/model_coupling.c \
	src/model/model_transform.c \
	src/elements/element_types.c \
	src/materials/material.c \
	src/materials/material_nl.c \
	src/materials/material_anisotropic_plastic.c \
	src/materials/material_viscoplastic.c \
	src/materials/material_johnson_cook.c \
	src/materials/material_mohr_coulomb.c \
	src/materials/material_plane_stress.c \
	src/materials/hyperelastic.c \
	src/elements/element.c \
	src/elements/solid_geometry.c \
	src/elements/solid_orientation.c \
	src/elements/solid_stiffness.c \
	src/elements/solid_loads.c \
	src/elements/solid_results.c \
	src/elements/solid_data.c \
	src/elements/solid_face.c \
	src/elements/truss3.c \
	src/elements/beam.c \
	src/elements/beam_loads.c \
	src/elements/beam_section.c \
	src/elements/shell.c \
	src/elements/membrane.c \
	src/elements/shell_orientation.c \
	src/elements/shell_composite.c \
	src/elements/shell_loads.c \
	src/elements/shell_data.c \
	src/elements/connection.c \
	src/elements/mass.c \
	src/contact/contact.c \
	src/contact/contact_geometry.c \
	src/contact/contact_area.c \
	src/contact/contact_geometry_dim.c \
	src/contact/contact_surface.c \
	src/contact/contact_mortar.c \
	src/contact/contact_state.c \
	src/analysis/dynamics.c \
	src/analysis/dynamics_system.c \
	src/analysis/dynamics_contact.c \
	src/analysis/dynamics_state.c \
	src/analysis/dynamics_newton.c \
	src/analysis/dynamics_nlgeom.c \
	src/analysis/dynamics_massless.c \
	src/analysis/dynamics_massless_validate.c \
	src/analysis/dynamics_penalty.c \
	src/solver/solver_spooles.c \
	src/solver/solver_arpack.c \
	src/analysis/analysis.c \
	src/analysis/heat.c \
	src/analysis/heat_data.c \
	src/analysis/heat_transient.c \
	src/analysis/heat_contact.c \
	src/analysis/coupled.c \
	src/analysis/coupled_thermal.c \
	src/analysis/coupled_steady.c \
	src/analysis/analysis_timepoints.c \
	src/analysis/analysis_coupling.c \
	src/analysis/analysis_energy.c \
	src/analysis/analysis_results.c \
	src/analysis/analysis_static.c \
	src/analysis/analysis_transform.c \
	src/analysis/analysis_pretension_mpc.c \
	src/analysis/analysis_eigen.c \
	src/analysis/analysis_eigen_preload.c \
	src/analysis/analysis_eigen_contact.c \
	src/analysis/analysis_modal.c \
	src/analysis/analysis_modal_adaptive.c \
	src/analysis/analysis_modal_dashpot.c \
	src/analysis/analysis_modal_base.c \
	src/analysis/analysis_steady.c \
	src/analysis/analysis_steady_boundary.c \
	src/analysis/analysis_steady_nonharmonic.c \
	src/analysis/nlgeom.c \
	src/analysis/nlgeom_assembly.c \
	src/analysis/nlgeom_mpc.c \
	src/analysis/nlgeom_kinematics.c \
	src/analysis/nlgeom_gap.c \
	src/analysis/nlgeom_solid.c \
	src/analysis/nlgeom_truss.c \
	src/analysis/nlgeom_beam_shell.c \
	src/analysis/nlgeom_membrane.c \
	src/analysis/nlgeom_results.c \
	src/analysis/nlgeom_two_step.c \
	src/analysis/nlgeom_three_step.c \
	src/analysis/nlgeom_multi_step.c \
	src/analysis/nlgeom_initial_strain.c \
	src/analysis/contact_change.c \
	src/input/input.c \
	src/input/input_mesh.c \
	src/input/input_material.c \
	src/input/input_heat.c \
	src/input/input_gap_conductance.c \
	src/input/input_section.c \
	src/input/input_change_section.c \
	src/input/input_controls.c \
	src/input/input_dashpot.c \
	src/input/input_gap.c \
	src/input/input_load.c \
	src/input/input_initial_strain.c \
	src/input/input_initial_stress.c \
	src/input/input_physical.c \
	src/input/input_equation.c \
	src/input/input_mpc.c \
	src/input/input_contact.c \
	src/input/input_contact_change.c \
	src/input/input_model_change.c \
	src/input/input_coupling.c \
	src/input/input_rigid.c \
	src/input/input_step.c \
	src/input/input_time_points.c \
	src/input/input_steady.c \
	src/input/input_output.c \
	src/input/input_section_print.c \
	src/input/input_pretension.c \
	src/input/input_transform.c \
	src/output/output.c \
	src/output/output_frd.c \
	src/output/output_frd_select.c \
	src/output/output_frd_steady.c \
	src/output/output_dat.c \
	src/output/output_section_print.c \
	src/output/output_contact.c \
	src/output/output_dynamic.c \
	src/output/output_steady.c \
	src/output/output_heat.c \
	src/output/output_coupled.c \
	src/output/output_nlgeom_multi_step.c

LIB_OBJECTS = $(patsubst src/%.c,$(OBJ_DIR)/%.o,$(COMMON_SOURCES))
MAIN_SOURCE = src/core/main.c
MAIN_OBJECT = $(patsubst src/%.c,$(OBJ_DIR)/%.o,$(MAIN_SOURCE))
DEPENDENCIES = $(LIB_OBJECTS:.o=.d) $(MAIN_OBJECT:.o=.d)

CORE_TEST_HEADER = tests/core/test_core_common.h
CORE_TEST_SOURCES = \
	tests/core/test_core_support.c \
	tests/core/test_core_truss_input.c \
	tests/core/test_core_centrifugal_output.c \
	tests/core/test_core_parsers.c \
	tests/core/test_core_advanced_parsers.c \
	tests/core/test_core_2d_anisotropic.c \
	tests/core/test_core_2d_orientation.c \
	tests/core/test_core_spring_nonlinear.c \
	tests/core/test_core_empty_print_zero_free.c \
	tests/core/test_core_modal_dynamic.c \
	tests/core/test_core_modal_adaptive.c \
	tests/core/test_core_steady_state.c \
	tests/core/test_core_steady_file.c \
	tests/core/test_core_steady_phs.c \
	tests/core/test_core_anisotropic_expansion.c \
	tests/core/test_core_dashpot.c \
	tests/core/test_core_load_case.c \
	tests/core/test_core_steady_boundary.c \
	tests/core/test_core_steady_harmonic_no.c \
	tests/core/test_core_base_motion.c \
	tests/core/test_core_modal_base_motion.c \
	tests/core/test_core_contact_print.c \
	tests/core/test_core_contact_totals_cels.c \
	tests/core/test_core_section_print.c \
	tests/core/test_core_distributing.c \
	tests/core/test_core_perturbation.c \
	tests/core/test_core_stage90.c \
	tests/core/test_core_stage91.c \
	tests/core/test_core_equation_remove.c \
	tests/core/test_core_boundary_op.c \
	tests/core/test_core_modal_multistep.c \
	tests/core/test_core_plane8r.c \
	tests/core/test_core_stage96.c \
	tests/core/test_core_stage97.c \
	tests/core/test_core_stage98.c \
	tests/core/test_core_stage101.c \
	tests/core/test_core_stage103.c \
	tests/core/test_core_stage104.c \
	tests/core/test_core_stage107.c \
	tests/core/test_core_pretension.c \
	tests/core/test_core_pretension_beam.c \
	tests/core/test_core_stage110.c \
	tests/core/test_core_stage114.c \
	tests/core/test_core_stage115.c \
	tests/core/test_core_stage117.c \
	tests/core/test_core_stage119.c \
	tests/core/test_core_stage120.c \
	tests/core/test_core_stage121.c \
	tests/core/test_core_stage123.c \
	tests/core/test_core_stage124.c \
	tests/core/test_core_stage129.c \
	tests/core/test_core_stage130.c \
	tests/core/test_core_stage131.c \
	tests/core/test_core_stage132.c \
	tests/core/test_core_stage133.c \
	tests/core/test_core_stage134.c \
	tests/core/test_core_stage135.c \
	tests/core/test_core_stage137.c \
	tests/core/test_core_stage138.c \
	tests/core/test_core_stage139.c \
	tests/core/test_core_stage140.c \
	tests/core/test_core_stage141.c \
	tests/core/test_core_stage142.c \
	tests/core/test_core_stage143.c \
	tests/core/test_core_stage144.c \
	tests/core/test_core_stage145.c \
	tests/core/test_core_stage146.c \
	tests/core/test_core_stage147.c \
	tests/core/test_core_stage148.c \
	tests/core/test_core_stage149.c \
	tests/core/test_core_stage150.c \
	tests/core/test_core_stage151.c \
	tests/core/test_core_stage152.c \
	tests/core/test_core_stage153.c \
	tests/core/test_core_stage154.c \
	tests/core/test_core_stage155.c \
	tests/core/test_core_stage156.c \
	tests/core/test_core_stage157.c \
	tests/core/test_core_stage158.c \
	tests/core/test_core_stage159.c \
	tests/core/test_core_stage163.c \
	tests/core/test_core_main.c
TEST_BIN = $(TEST_DIR)/test_core
SOLID_TEST_HEADER = tests/solids/test_solids_common.h
SOLID_TEST_SOURCES = \
	tests/solids/test_solids_support.c \
	tests/solids/test_solids_axisym.c \
	tests/solids/test_solids_elements.c \
	tests/solids/test_solids_inputs.c \
	tests/solids/test_solids_axisym_reduced.c \
	tests/solids/test_solids_anisotropic_orientation.c \
	tests/solids/test_solids_cylindrical.c \
	tests/solids/test_solids_distribution_engineering.c \
	tests/solids/test_solids_2d_anisotropic.c \
	tests/solids/test_solids_2d_orientation.c \
	tests/solids/test_solids_anisotropic_expansion.c \
	tests/solids/test_solids_anisotropic_expansion_2d.c \
	tests/solids/test_solids_section_print.c \
	tests/solids/test_solids_plane8r.c \
	tests/solids/test_solids_nodal_thickness.c \
	tests/solids/test_solids_stage98.c \
	tests/solids/test_solids_follower_pressure.c \
	tests/solids/test_solids_stage115.c \
	tests/solids/test_solids_stage123.c \
	tests/solids/test_solids_stage126.c \
	tests/solids/test_solids_stage127.c \
	tests/solids/test_solids_stage134.c \
	tests/solids/test_solids_stage137.c \
	tests/solids/test_solids_stage138.c \
	tests/solids/test_solids_stage139.c \
	tests/solids/test_solids_stage142.c \
	tests/solids/test_solids_stage143.c \
	tests/solids/test_solids_stage144.c \
	tests/solids/test_solids_stage149.c \
	tests/solids/test_solids_stage153.c \
	tests/solids/test_solids_stage155.c \
	tests/solids/test_solids_stage156.c \
	tests/solids/test_solids_stage161.c \
	tests/solids/test_solids_main.c
SOLID_TEST_BIN = $(TEST_DIR)/test_solids
STRUCT_TEST_HEADER = tests/structures/test_structures_common.h
STRUCT_TEST_SOURCES = \
	tests/structures/test_structures_support.c \
	tests/structures/test_structures_modules.c \
	tests/structures/test_structures_thermal.c \
	tests/structures/test_structures_nodal_thickness.c \
	tests/structures/test_structures_shell_offset_modules.c \
	tests/structures/test_structures_shell_offset_overall.c \
	tests/structures/test_structures_beam_offset.c \
	tests/structures/test_structures_rigid_input.c \
	tests/structures/test_structures_rigid_overall.c \
	tests/structures/test_structures_kinematic_mass.c \
	tests/structures/test_structures_spring_nonlinear.c \
	tests/structures/test_structures_zero_free.c \
	tests/structures/test_structures_shell_anisotropic.c \
	tests/structures/test_structures_shell_orientation.c \
	tests/structures/test_structures_shell_composite.c \
	tests/structures/test_structures_shell_composite_layers.c \
	tests/structures/test_structures_perturbation.c \
	tests/structures/test_structures_stage90.c \
	tests/structures/test_structures_membrane.c \
	tests/structures/test_structures_shell_follower.c \
	tests/structures/test_structures_stage107.c \
	tests/structures/test_structures_pretension.c \
	tests/structures/test_structures_pretension_beam.c \
	tests/structures/test_structures_stage110.c \
	tests/structures/test_structures_stage125.c \
	tests/structures/test_structures_stage129.c \
	tests/structures/test_structures_main.c
STRUCT_TEST_BIN = $(TEST_DIR)/test_structures
EIGEN_TEST_HEADER = tests/eigen/test_eigen_common.h
EIGEN_TEST_SOURCES = \
	tests/eigen/test_eigen_support.c \
	tests/eigen/test_eigen_basic.c \
	tests/eigen/test_eigen_output.c \
	tests/eigen/test_eigen_geometry.c \
	tests/eigen/test_eigen_rotational_anisotropic.c \
	tests/eigen/test_eigen_2d_anisotropic.c \
	tests/eigen/test_eigen_spring_nonlinear.c \
	tests/eigen/test_eigen_stage56.c \
	tests/eigen/test_eigen_modal_storage.c \
	tests/eigen/test_eigen_perturbation.c \
	tests/eigen/test_eigen_equation_remove.c \
	tests/eigen/test_eigen_boundary_op.c \
	tests/eigen/test_eigen_stage115.c \
	tests/eigen/test_eigen_stage117.c \
	tests/eigen/test_eigen_stage162.c \
	tests/eigen/test_eigen_main.c
EIGEN_TEST_BIN = $(TEST_DIR)/test_eigen
NLGEOM_TEST_HEADER = tests/nlgeom/test_nlgeom_common.h
NLGEOM_TEST_SOURCES = \
	tests/nlgeom/test_nlgeom_support.c \
	tests/nlgeom/test_nlgeom_helpers.c \
	tests/nlgeom/test_nlgeom_basic.c \
	tests/nlgeom/test_nlgeom_temperature.c \
	tests/nlgeom/test_nlgeom_nonsolid_temperature.c \
	tests/nlgeom/test_nlgeom_2d.c \
	tests/nlgeom/test_nlgeom_2d_loads.c \
	tests/nlgeom/test_nlgeom_2d_reduced.c \
	tests/nlgeom/test_nlgeom_2d_hyperelastic.c \
	tests/nlgeom/test_nlgeom_2d_hyperelastic_cases.c \
	tests/nlgeom/test_nlgeom_2d_reduced_hyperelastic.c \
	tests/nlgeom/test_nlgeom_2d_reduced_hyperelastic_analytical.c \
	tests/nlgeom/test_nlgeom_spring_nonlinear.c \
	tests/nlgeom/test_nlgeom_zero_free.c \
	tests/nlgeom/test_nlgeom_anisotropic_expansion.c \
	tests/nlgeom/test_nlgeom_plane8r.c \
	tests/nlgeom/test_nlgeom_follower_pressure.c \
	tests/nlgeom/test_nlgeom_membrane.c \
	tests/nlgeom/test_nlgeom_2d_thermal.c \
	tests/nlgeom/test_nlgeom_shell_follower.c \
	tests/nlgeom/test_nlgeom_stage114.c \
	tests/nlgeom/test_nlgeom_stage115.c \
	tests/nlgeom/test_nlgeom_stage126.c \
	tests/nlgeom/test_nlgeom_stage127.c \
	tests/nlgeom/test_nlgeom_stage132.c \
	tests/nlgeom/test_nlgeom_stage136.c \
	tests/nlgeom/test_nlgeom_stage140.c \
	tests/nlgeom/test_nlgeom_stage141.c \
	tests/nlgeom/test_nlgeom_stage145.c \
	tests/nlgeom/test_nlgeom_stage146.c \
	tests/nlgeom/test_nlgeom_stage147.c \
	tests/nlgeom/test_nlgeom_stage148.c \
	tests/nlgeom/test_nlgeom_stage150.c \
	tests/nlgeom/test_nlgeom_stage151.c \
	tests/nlgeom/test_nlgeom_stage154.c \
	tests/nlgeom/test_nlgeom_main.c
NLGEOM_TEST_BIN = $(TEST_DIR)/test_nlgeom
MATERIAL_TEST_HEADER = tests/material/test_material_common.h
MATERIAL_TEST_SOURCES = \
	tests/material/test_material_support.c \
	tests/material/test_material_helpers.c \
	tests/material/test_material_points.c \
	tests/material/test_material_parser.c \
	tests/material/test_material_temperature_creep.c \
	tests/material/test_material_2d_plastic.c \
	tests/material/test_material_plane_stress.c \
	tests/material/test_material_2d_reduced.c \
	tests/material/test_material_2d_reduced_axisym.c \
	tests/material/test_material_2d_creep.c \
	tests/material/test_material_2d_creep_output.c \
	tests/material/test_material_anisotropic.c \
	tests/material/test_material_2d_anisotropic.c \
	tests/material/test_material_anisotropic_expansion.c \
	tests/material/test_material_johnson_cook.c \
	tests/material/test_material_stage88.c \
	tests/material/test_material_stage114.c \
	tests/material/test_material_stage126.c \
	tests/material/test_material_stage127.c \
	tests/material/test_material_stage133.c \
	tests/material/test_material_main.c
MATERIAL_TEST_BIN = $(TEST_DIR)/test_material
CONTACT_TEST_HEADER = tests/contact/test_contact_common.h
CONTACT_TEST_SOURCES = \
	tests/contact/test_contact_support.c \
	tests/contact/test_contact_parser.c \
	tests/contact/test_contact_blocks_laws.c \
	tests/contact/test_contact_output.c \
	tests/contact/test_contact_energy_force.c \
	tests/contact/test_contact_output_totals_cels.c \
	tests/contact/test_contact_2d.c \
	tests/contact/test_contact_2d_nlgeom.c \
	tests/contact/test_contact_stage103.c \
	tests/contact/test_contact_2d_material.c \
	tests/contact/test_contact_s2s.c \
	tests/contact/test_contact_2d_s2s.c \
	tests/contact/test_contact_2d_tie.c \
	tests/contact/test_contact_2d_thermal.c \
	tests/contact/test_contact_stage116.c \
	tests/contact/test_contact_stage119.c \
	tests/contact/test_contact_stage128.c \
	tests/contact/test_contact_stage131.c \
	tests/contact/test_contact_stage163.c \
	tests/contact/test_contact_main.c
CONTACT_TEST_BIN = $(TEST_DIR)/test_contact
DYNAMICS_TEST_HEADER = tests/dynamics/test_dynamics_common.h
DYNAMICS_TEST_SOURCES = \
	tests/dynamics/test_dynamics_support.c \
	tests/dynamics/test_dynamics_basic.c \
	tests/dynamics/test_dynamics_output.c \
	tests/dynamics/test_dynamics_centrifugal.c \
	tests/dynamics/test_dynamics_geometry.c \
	tests/dynamics/test_dynamics_advanced.c \
	tests/dynamics/test_dynamics_2d_anisotropic.c \
	tests/dynamics/test_dynamics_spring_nonlinear.c \
	tests/dynamics/test_dynamics_modal.c \
	tests/dynamics/test_dynamics_modal_adaptive.c \
	tests/dynamics/test_dynamics_steady.c \
	tests/dynamics/test_dynamics_steady_structural.c \
	tests/dynamics/test_dynamics_steady_dashpot.c \
	tests/dynamics/test_dynamics_steady_complex_loads.c \
	tests/dynamics/test_dynamics_steady_boundary.c \
	tests/dynamics/test_dynamics_steady_frd.c \
	tests/dynamics/test_dynamics_steady_phs.c \
	tests/dynamics/test_dynamics_steady_base_motion.c \
	tests/dynamics/test_dynamics_steady_harmonic_no.c \
	tests/dynamics/test_dynamics_modal_base_motion.c \
	tests/dynamics/test_dynamics_equation_remove.c \
	tests/dynamics/test_dynamics_boundary_op.c \
	tests/dynamics/test_dynamics_modal_multistep.c \
	tests/dynamics/test_dynamics_stage117.c \
	tests/dynamics/test_dynamics_stage120.c \
	tests/dynamics/test_dynamics_stage121.c \
	tests/dynamics/test_dynamics_stage122.c \
	tests/dynamics/test_dynamics_stage130.c \
	tests/dynamics/test_dynamics_stage135.c \
	tests/dynamics/test_dynamics_stage157.c \
	tests/dynamics/test_dynamics_stage158.c \
	tests/dynamics/test_dynamics_stage159.c \
	tests/dynamics/test_dynamics_main.c
DYNAMICS_TEST_BIN = $(TEST_DIR)/test_dynamics
BEAM_SECTION_TEST_SOURCE = tests/beam_section/test_beam_section.c
BEAM_SECTION_TEST_BIN = $(TEST_DIR)/test_beam_section
HYPERELASTIC_TEST_SOURCE = tests/hyperelastic/test_hyperelastic.c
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

$(TEST_BIN): $(CORE_TEST_SOURCES) $(CORE_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(CORE_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

$(SOLID_TEST_BIN): $(SOLID_TEST_SOURCES) $(SOLID_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(SOLID_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

$(STRUCT_TEST_BIN): $(STRUCT_TEST_SOURCES) $(STRUCT_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(STRUCT_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

$(EIGEN_TEST_BIN): $(EIGEN_TEST_SOURCES) $(EIGEN_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(EIGEN_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

$(NLGEOM_TEST_BIN): $(NLGEOM_TEST_SOURCES) $(NLGEOM_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(NLGEOM_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

$(MATERIAL_TEST_BIN): $(MATERIAL_TEST_SOURCES) $(MATERIAL_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(MATERIAL_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

$(CONTACT_TEST_BIN): $(CONTACT_TEST_SOURCES) $(CONTACT_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(CONTACT_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

$(DYNAMICS_TEST_BIN): $(DYNAMICS_TEST_SOURCES) $(DYNAMICS_TEST_HEADER) $(LIB_OBJECTS) $(SPOOLES_LIB) $(ARPACK_LIB) | $(TEST_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(DYNAMICS_TEST_SOURCES) $(LIB_OBJECTS) $(LDLIBS)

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
	CCX_C="$(CURDIR)/$(BIN)" sh tests/run_official_heat.sh
	python3 tests/check_phase9_integration.py "$(CURDIR)/$(BIN)" "$(CURDIR)"

clean:
	rm -rf $(BUILD_DIR) $(BIN) tests/output

-include $(DEPENDENCIES)
