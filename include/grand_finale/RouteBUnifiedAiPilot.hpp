#pragma once

#include "Swarm.hpp"
#include "grand_finale/FullStateCheckpoint.hpp"
#include "grand_finale/GrandFinaleSwarmAdapter.hpp"
#include "grand_finale/RouteBClosedLoopAudit.hpp"
#include "grand_finale/RouteBMissionRunner.hpp"
#include "grand_finale/RouteBPipelinedExecutor.hpp"
#include "grand_finale/RouteBPlanner.hpp"
#include "grand_finale/RouteBUnifiedAiSearch.hpp"
#include "grand_finale/RouteBWave9Validations.hpp"
#include "grand_finale/SearchPolygonDomain.hpp"
#include "grand_finale/Task10p10CompletionFixture.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace gf {

enum class UnifiedPilotTriggerMode {
    Regime2ImmediateT0,
    Regime2CausalRateWindow,
    Regime1ReachableExhausted
};

struct UnifiedPilotScenarioSpec {
    std::string name;
    std::string description;
    UnifiedPilotTriggerMode trigger_mode = UnifiedPilotTriggerMode::Regime2CausalRateWindow;
    double causal_rate_window_s = 60.0;
    double max_mission_s = 2400.0;
    double min_search_stall_timeout_s = 0.0;
    std::size_t required_passes = 1;
    double n_units_src = 1.0;
    double n_units_dst = 2.0;
    std::vector<Eigen::Vector2d> vertices;
    RouteBTriangulation initial_tri;
    RouteBTriangulation target_tri;
    bool use_direct_matched = true;
};

struct UnifiedPilotMissionConfig {
    std::string scenario_name = "pilot_small_belt_14_k7";
    std::string channel_group = "nominal";
    double cell_size_m = 10.0;
    double dt_s = 0.1;
    // Unified physical-aligned parameters across all scenarios
    double v_axis_mps = 23.0;
    double d_pipe_m = 60.0;
    double accel_mps2 = 3.85;
    double t_settle_s = 1.0;
    double d_clear_m = 32.0;
    double a_max_mps2 = 5.5;
    double max_yaw_rate_radps = 1.0;
    double kp = 0.8;
    double kd = 1.8;
    double collision_lambda1 = 0.2;
    double collision_lambda2 = 1.0;
    bool direct_corridor_port = true;
    bool fly_through_waypoints = true;
    bool relaxed_same_dir_funnel = true;
    double d_safe_m = 10.0;
    double d_dep_m = 850.0;
    double d_plan_m = 780.0;
    StaggeredFormationGeom formation_geom = StaggeredFormationGeom::SmoothC;
    bool fully_adaptive = true;
    bool direct_hocbf_qp = true;
    bool disable_adaptive_deff = false;
    bool allow_emergency_fallback = false;
    bool serial_reconfig = false;
    double max_mission_override_s = 0.0;
    double ref_lambda1 = 0.2;
    double ref_lambda2 = 1.0;
    double cone_margin_m = 25.0;
    double track_margin_m = 12.0;
    double focus_distance_m = 400.0;
    double sensor_radius_m = 400.0;
    double delta_res_m = 40.0;
    double y_min_m = 60.0;
    double d_sep_min_m = 30.0;
    double entry_timeout_s = 180.0;
    double search_stall_timeout_s = 180.0;
    double reconfig_stall_timeout_s = 180.0;
    double maximum_range_aoi_s = 3.5;
    double uwb_d_r_m = 850.0;
    double uwb_sigma0_m = 0.5;
    double uwb_d_max_m = 1200.0;
    unsigned int link_seed = 20261123;
    EstimatorMode estimator_mode = EstimatorMode::LocalSecondOrderSci;
    bool sci_use_active_dag_only = false;
    SciObjective sci_objective = SciObjective::Determinant4D;
    bool skip_stay_arm = false;
    bool skip_legacy_swarm_ground_truth_grid = true;
    std::size_t required_passes = 0;  // 0 = use scenario spec default
    double curve_sample_interval_s = 10.0;
    std::string draw_output_dir;
    double draw_sample_interval_s = 0.5;
    bool draw_include_qp = false;
};

struct UnifiedPilotComparison {
    std::string scenario_name;
    std::string channel_group;
    std::string trigger_mode;
    int valid_cells = 0;
    double area_m2 = 0.0;
    std::size_t required_passes = 1;
    double src_ai_reachable_frac = 0.0;
    double dst_ai_reachable_frac = 0.0;
    double union_ai_reachable_frac = 0.0;
    double fork_time_s = 0.0;
    bool checkpoint_byte_identical = false;
    double fork_truth_coverage = 0.0;
    double fork_certified_coverage = 0.0;
    double r0_causal_m2ps = 0.0;
    double r0_post_stay_m2ps = 0.0;
    double r1_post_switch_m2ps = 0.0;
    double entry_duration_s = 0.0;
    double reconfig_duration_s = 0.0;
    double total_transit_duration_s = 0.0;
    double a_trans_m2 = 0.0;
    double a_rem_fork_m2 = 0.0;
    std::optional<double> a_crit_causal_m2;
    std::optional<double> a_crit_offline_m2;
    bool decision_should_switch_causal = false;
    RouteBMissionArmResult stay;
    RouteBMissionArmResult switch_arm;
};

struct UnifiedAiSmokeResult {
    bool all_steps_advanced = true;
    bool settled_to_nominal = false;
    double settle_elapsed_s = 0.0;
    double certified_coverage = 0.0;
    double max_actual_speed_mps = 0.0;
    std::size_t collision_violations = 0;
    std::size_t reference_violations = 0;
    std::size_t axis_speed_violations = 0;
};

inline UnifiedPilotScenarioSpec buildUnifiedPilotScenarioSpec(
    const std::string& name,
    StaggeredFormationGeom geom = StaggeredFormationGeom::SmoothC) {
    const std::vector<double> b6 = {0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0};
    const std::vector<double> b8 = {0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0, 2400.0, 2800.0};
    const std::vector<double> b4 = {0.0, 400.0, 800.0, 1200.0};
    constexpr double h1 = 240.0;
    constexpr double dy = 155.0;

    if (name == "pilot_small_belt_14_k7") {
        UnifiedPilotScenarioSpec s;
        s.name = name;
        s.description = "3.56 km2 Regime-2 subcritical belt (14 -> 7+7, K=7 retained, t=0 decision)";
        s.trigger_mode = UnifiedPilotTriggerMode::Regime2ImmediateT0;
        s.causal_rate_window_s = 0.0;
        s.max_mission_s = 2200.0;
        s.n_units_src = 1.0;
        s.n_units_dst = 2.0;
        s.vertices = {{-250.0, 220.0}, {2250.0, 220.0}, {2000.0, 1800.0}, {0.0, 1800.0}};
        s.initial_tri = buildStaggeredTriangulation(
            b6, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}, {}},
            h1, dy, 100.0, 140.0, 60.0, {}, geom);
        s.target_tri = buildStaggeredTriangulation(
            b6, {{}, {1, 2, 3, 4, 5, 6, 7}, {}, {8, 9, 10, 11, 12, 13, 14}, {}},
            h1, dy, 100.0, 140.0, 60.0, {false, false, false, true, false}, geom);
        s.use_direct_matched = true;
        return s;
    }
    if (name == "pilot_super_belt_14_k7") {
        UnifiedPilotScenarioSpec s;
        s.name = name;
        s.description = "~8.93 km2 Regime-2 supercritical wide coastal belt (14 -> 7+7, K=7 retained, t=0 decision)";
        s.trigger_mode = UnifiedPilotTriggerMode::Regime2ImmediateT0;
        s.causal_rate_window_s = 0.0;
        s.max_mission_s = 2800.0;
        s.n_units_src = 1.0;
        s.n_units_dst = 2.0;
        s.vertices = {
            {-1250.0, 220.0}, {2350.0, 220.0}, {4310.0, 1330.0}, {3760.0, 1880.0},
            {2960.0, 2260.0}, {600.0, 2260.0}, {-500.0, 1950.0}, {-1150.0, 1100.0}};
        s.initial_tri = buildStaggeredTriangulation(
            b8, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}, {}, {}, {}},
            h1, dy, 100.0, 140.0, 60.0, {}, geom);
        s.target_tri = buildStaggeredTriangulation(
            b8, {{}, {1, 2, 3, 4, 5, 6, 7}, {}, {}, {}, {8, 9, 10, 11, 12, 13, 14}, {}},
            h1, dy, 100.0, 140.0, 60.0, {}, geom);
        s.use_direct_matched = true;
        return s;
    }
    if (name == "pilot_large_belt_14_k7") {
        UnifiedPilotScenarioSpec s;
        s.name = name;
        s.description = "~7.58 km2 Regime-2 large belt (14 -> 7+7, K=7 retained)";
        s.trigger_mode = UnifiedPilotTriggerMode::Regime2CausalRateWindow;
        s.causal_rate_window_s = 60.0;
        s.max_mission_s = 2600.0;
        s.n_units_src = 1.0;
        s.n_units_dst = 2.0;
        s.vertices = {
            {-1100.0, 320.0}, {2950.0, 320.0}, {2750.0, 1500.0},
            {2050.0, 2480.0}, {-50.0, 2480.0}, {-800.0, 1500.0}};
        s.initial_tri = buildStaggeredTriangulation(
            b6, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}, {}},
            h1, dy, 100.0, 140.0, 60.0, {}, geom);
        s.target_tri = buildStaggeredTriangulation(
            b6, {{}, {1, 2, 3, 4, 5, 6, 7}, {}, {8, 9, 10, 11, 12, 13, 14}, {}},
            h1, dy, 100.0, 140.0, 60.0, {false, false, false, true, false}, geom);
        s.use_direct_matched = true;
        return s;
    }
    if (name == "pilot_large_belt_14_k0") {
        UnifiedPilotScenarioSpec s;
        s.name = name;
        s.description = "~8.91 km2 Regime-2 symmetric K=0 control (14 -> 7+7, all 14 move)";
        s.trigger_mode = UnifiedPilotTriggerMode::Regime2CausalRateWindow;
        s.causal_rate_window_s = 60.0;
        s.max_mission_s = 2800.0;
        s.n_units_src = 1.0;
        s.n_units_dst = 2.0;
        s.vertices = {
            {-1350.0, 320.0}, {3350.0, 320.0}, {3000.0, 1550.0},
            {2200.0, 2450.0}, {-200.0, 2450.0}, {-1000.0, 1550.0}};
        s.initial_tri = buildStaggeredTriangulation(
            b6, {{}, {}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}},
            h1, dy, 100.0, 140.0, 60.0, {}, geom);
        s.target_tri = buildStaggeredTriangulation(
            b6, {{1, 2, 3, 4, 5, 6, 7}, {}, {}, {}, {8, 9, 10, 11, 12, 13, 14}},
            h1, dy, 100.0, 140.0, 60.0, {false, false, false, false, true}, geom);
        s.use_direct_matched = true;
        return s;
    }
    if (name == "pilot_deep_offshore_77_to_14") {
        UnifiedPilotScenarioSpec s;
        s.name = name;
        s.description = "5.18 km2 Regime-1 deep offshore corridor (7+7 -> 14, event-triggered)";
        s.trigger_mode = UnifiedPilotTriggerMode::Regime1ReachableExhausted;
        s.causal_rate_window_s = 60.0;
        s.max_mission_s = 2400.0;
        s.n_units_src = 2.0;
        s.n_units_dst = 1.0;
        s.vertices = {{-200.0, 200.0}, {1400.0, 200.0}, {1200.0, 3900.0}, {0.0, 3900.0}};
        s.initial_tri = buildStaggeredTriangulation(
            b4, {{1, 2, 3, 4, 5, 6, 7}, {}, {8, 9, 10, 11, 12, 13, 14}},
            h1, dy, 100.0, 140.0, 60.0, {true, false, false}, geom);
        s.target_tri = buildStaggeredTriangulation(
            b4, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}},
            h1, dy, 100.0, 140.0, 60.0, {}, geom);
        s.use_direct_matched = true;
        return s;
    }
    if (name == "pilot_wide_4x4_16_k4") {
        const std::vector<double> b12 = {
            0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0,
            2400.0, 2800.0, 3200.0, 3600.0, 4000.0, 4400.0};
        UnifiedPilotScenarioSpec s;
        s.name = name;
        s.description = "~8.33 km2 Regime-2 wide shallow belt (1x16 -> 4x4, K=4 retained, t=0 decision)";
        s.trigger_mode = UnifiedPilotTriggerMode::Regime2ImmediateT0;
        s.causal_rate_window_s = 0.0;
        s.max_mission_s = 1500.0;
        // 6.47 km belt width: legitimate 1x16 cross-wing transit takes ~179-185 s; keep watchdog above single transit.
        s.min_search_stall_timeout_s = 260.0;
        s.n_units_src = 1.0;
        s.n_units_dst = 4.0;
        s.vertices = {
            {-120.0, 100.0}, {3820.0, 100.0}, {4840.0, 400.0}, {5040.0, 800.0},
            {4900.0, 1200.0}, {4420.0, 1550.0}, {-820.0, 1550.0}, {-1300.0, 1200.0},
            {-1430.0, 880.0}, {-680.0, 400.0}};
        const std::vector<bool> mirror_src = {
            false, false, false, true, false, false, false, false, false, false, false};
        const std::vector<bool> mirror_dst = {
            true, false, false, true, false, false, true, false, false, false, false};
        s.initial_tri = buildStaggeredTriangulation(
            b12,
            {{}, {}, {}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16},
             {}, {}, {}, {}, {}, {}, {}},
            h1, dy, 100.0, 140.0, 60.0, mirror_src, geom);
        s.target_tri = buildStaggeredTriangulation(
            b12,
            {{5, 6, 7, 8}, {}, {}, {1, 2, 3, 4}, {}, {},
             {9, 10, 11, 12}, {}, {13, 14, 15, 16}, {}, {}},
            h1, dy, 100.0, 140.0, 60.0, mirror_dst, geom);
        s.use_direct_matched = true;
        return s;
    }
    if (name == "pilot_parallel_2x12_to_6x4") {
        const std::vector<double> b17 = {
            0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0, 2400.0, 2800.0, 3200.0,
            3600.0, 4000.0, 4400.0, 4800.0, 5200.0, 5600.0, 6000.0, 6400.0};
        UnifiedPilotScenarioSpec s;
        s.name = name;
        s.description = "10.03 km2 symmetric parallel 2x12->6x4 belt (N=24, depth=12, K=8, t=0)";
        s.trigger_mode = UnifiedPilotTriggerMode::Regime2ImmediateT0;
        s.causal_rate_window_s = 0.0;
        s.max_mission_s = 1800.0;
        s.min_search_stall_timeout_s = 260.0;
        s.n_units_src = 2.0;
        s.n_units_dst = 6.0;
        s.vertices = {
            {-420.0, 110.0}, {6920.0, 160.0}, {7260.0, 650.0}, {7230.0, 980.0}, {6930.0, 1310.0},
            {6780.0, 1430.0}, {-350.0, 1410.0}, {-660.0, 1210.0}, {-880.0, 870.0}, {-860.0, 630.0}};
        const std::vector<bool> mirror_src = {
            false, false, false, false, false, false, false, false,
            false, false, false, false, true, false, false, false};
        const std::vector<bool> mirror_dst = {
            true, false, false, false, false, false, false, false,
            false, true, false, false, true, false, false, false};
        s.initial_tri = buildStaggeredTriangulation(
            b17,
            {{}, {}, {}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12},
             {}, {}, {}, {}, {}, {}, {}, {},
             {13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24}, {}, {}, {}},
            h1, dy, 100.0, 140.0, 60.0, mirror_src, geom);
        s.target_tri = buildStaggeredTriangulation(
            b17,
            {{5, 7, 9, 11}, {}, {}, {1, 2, 3, 4}, {}, {}, {6, 8, 10, 12}, {}, {},
             {17, 19, 21, 23}, {}, {}, {13, 14, 15, 16}, {}, {}, {18, 20, 22, 24}},
            h1, dy, 100.0, 140.0, 60.0, mirror_dst, geom);
        s.use_direct_matched = true;
        return s;
    }
    throw std::invalid_argument("unknown unified pilot scenario: " + name);
}

inline double computeExactAiReachableFractionForSpec(
    const UnifiedPilotScenarioSpec& spec,
    bool initial_formation,
    double sensor_radius_m = 400.0,
    double delta_res_m = 40.0,
    double d_plan_m = 780.0,
    double y_min_m = 60.0,
    double d_sep_min_m = 30.0,
    double cell_size_m = 10.0) {
    const RouteBTriangulation& tri = initial_formation ? spec.initial_tri : spec.target_tri;
    return computeExactAiMultiFormationReachableFraction(
        {&tri}, spec.vertices, sensor_radius_m, delta_res_m, d_plan_m, y_min_m, d_sep_min_m, cell_size_m);
}

namespace unified_pilot_detail {

inline void buildPilotAdapterSetup(
    const UnifiedPilotScenarioSpec& spec,
    const UnifiedPilotMissionConfig& mcfg,
    json& out_settings,
    GrandFinaleSwarmAdapterConfig& out_acfg,
    Task10p10Scenario& out_scen) {
    out_scen.id = "route_b_unified_pilot_" + spec.name;
    out_scen.width_m = 1600.0;
    out_scen.height_m = 1600.0;
    for (const auto& v : spec.vertices) {
        out_scen.width_m = std::max(out_scen.width_m, v.x() + 200.0);
        out_scen.height_m = std::max(out_scen.height_m, v.y() + 200.0);
    }
    out_scen.mobile_ids = spec.initial_tri.mobile_ids;
    for (NodeId id : out_scen.mobile_ids) {
        out_scen.mobile_positions.push_back(spec.initial_tri.positions.at(id));
    }
    out_scen.fixed_positions = spec.initial_tri.beacons;
    out_scen.initial_topology = spec.initial_tri.initialTopologyEdges();

    out_settings = task10p10SwarmSettings(out_scen, SolverProfile::OpenSource);
    std::vector<int> base_indices;
    for (std::size_t i = 0; i < spec.initial_tri.beacon_ids.size(); ++i) {
        base_indices.push_back(static_cast<int>(i));
    }
    out_settings["formation"]["bases-id"] = {base_indices};
    out_settings["execute"]["time-total"] = spec.max_mission_s + 200.0;
    out_settings["execute"]["time-step"] = mcfg.dt_s;
    out_settings["searching"]["front-sector"]["outer-radius"] = mcfg.sensor_radius_m;

    json site = {
        {"schema", "gf-search-polygon-v1"},
        {"id", spec.name},
        {"vertices_m", json::array()},
        {"cell_size_m", mcfg.cell_size_m},
    };
    for (const auto& v : spec.vertices) {
        site["vertices_m"].push_back({v.x(), v.y()});
    }
    out_settings = searchPolygonSettings(out_settings, site);

    out_acfg.solver_profile = SolverProfile::OpenSource;
    out_acfg.dt_s = mcfg.dt_s;
    out_acfg.minimum_dwell_s = mcfg.dt_s;
    out_acfg.acceleration_half_box = mcfg.a_max_mps2;
    out_acfg.collision_distance_m = mcfg.d_safe_m;
    out_acfg.collision_lambda1 = mcfg.collision_lambda1;
    out_acfg.collision_lambda2 = mcfg.collision_lambda2;
    out_acfg.reference_lambda1 = mcfg.ref_lambda1;
    out_acfg.reference_lambda2 = mcfg.ref_lambda2;
    out_acfg.direct_hocbf_qp = mcfg.direct_hocbf_qp;
    out_acfg.allow_emergency_fallback = mcfg.allow_emergency_fallback;
    out_acfg.reference_distance_m = mcfg.d_dep_m;
    out_acfg.add_reference_distance_m = mcfg.d_dep_m - 1.0;
    out_acfg.reference_uncertainty_m = 0.0;
    out_acfg.uncertainty_sigma = 3.0;
    out_acfg.uncertainty_scale_mode = UncertaintyScaleMode::TraceRoot;
    out_acfg.axis_velocity_limit_mps = mcfg.v_axis_mps;
    out_acfg.axis_velocity_cbf_gain = 5.0;
    out_acfg.estimator_acceleration_variance = 0.25 * 0.25;
    out_acfg.initial_position_variance_m2 = 0.04;
    out_acfg.initial_velocity_variance_m2 = 0.01;
    out_acfg.maximum_range_aoi_s = mcfg.maximum_range_aoi_s;
    out_acfg.normalized_range_innovation_gate_sigma = 4.0;
    out_acfg.minimal_runtime_gating = true;
    out_acfg.tau_margin_gate_enabled = true;
    out_acfg.tau_analytic_first_order = true;
    out_acfg.cbf2026_uwb_channel.enabled = true;
    out_acfg.cbf2026_uwb_channel.d_r_m = mcfg.uwb_d_r_m;
    out_acfg.cbf2026_uwb_channel.sigma0_m = mcfg.uwb_sigma0_m;
    out_acfg.cbf2026_uwb_channel.d_max_m = mcfg.uwb_d_max_m;
    out_acfg.cbf2026_uwb_channel.link_seed = mcfg.link_seed;
    out_acfg.estimator_mode = mcfg.estimator_mode;
    out_acfg.sci_use_active_dag_only = mcfg.sci_use_active_dag_only;
    out_acfg.sci_objective = mcfg.sci_objective;
    out_acfg.skip_legacy_swarm_ground_truth_grid = mcfg.skip_legacy_swarm_ground_truth_grid;
    out_acfg.sensor_radius_m = mcfg.sensor_radius_m;
    out_acfg.coverage_footprint_kind = CoverageFootprintKind::ForwardSector;
    out_acfg.coverage_half_angle_rad = M_PI / 3.0;
    out_acfg.maximum_yaw_rate_radps = mcfg.max_yaw_rate_radps;
}

inline void resolveChannelGroupParameters(UnifiedPilotMissionConfig& mcfg) {
    if (mcfg.channel_group == "degraded") {
        mcfg.uwb_d_r_m = 600.0;
        mcfg.uwb_sigma0_m = 1.0;
    } else if (mcfg.channel_group == "custom") {
        // Preserve caller-supplied uwb_d_r_m and uwb_sigma0_m verbatim.
    } else {
        mcfg.uwb_d_r_m = 850.0;
        mcfg.uwb_sigma0_m = 0.5;
    }
}

inline UnifiedAiSearchConfig toSearchConfig(const UnifiedPilotMissionConfig& mcfg) {
    UnifiedAiSearchConfig scfg;
    scfg.v_axis_mps = mcfg.v_axis_mps;
    scfg.dt_s = mcfg.dt_s;
    scfg.focus_distance_m = mcfg.focus_distance_m;
    scfg.kp = mcfg.kp;
    scfg.kd = mcfg.kd;
    scfg.a_max_mps2 = mcfg.a_max_mps2;
    scfg.return_accel_mps2 = mcfg.accel_mps2;
    scfg.max_yaw_rate_radps = mcfg.max_yaw_rate_radps;
    scfg.sensor_radius_m = mcfg.sensor_radius_m;
    scfg.delta_res_m = mcfg.delta_res_m;
    scfg.d_plan_m = mcfg.d_plan_m;
    scfg.y_min_m = mcfg.y_min_m;
    scfg.d_sep_min_m = mcfg.d_sep_min_m;
    scfg.d_pipe_m = mcfg.d_pipe_m;
    scfg.collision_lambda1 = mcfg.collision_lambda1;
    scfg.fully_adaptive = mcfg.fully_adaptive;
    scfg.d_dep_m = mcfg.d_dep_m;
    scfg.ref_lambda1 = mcfg.ref_lambda1;
    scfg.ref_lambda2 = mcfg.ref_lambda2;
    scfg.cone_margin_m = mcfg.cone_margin_m;
    scfg.track_margin_m = mcfg.track_margin_m;
    scfg.disable_adaptive_deff = mcfg.disable_adaptive_deff;
    return scfg;
}

inline std::string formatStepAbortDiagnostic(
    const GrandFinaleSwarmStep& step,
    const Swarm& swarm,
    const RouteBTriangulation& tri) {
    std::map<NodeId, Eigen::Vector2d> pos, vel;
    for (const auto& r : swarm.robots) {
        const NodeId id = static_cast<NodeId>(r->id);
        const Point p = r->model->xy();
        const Eigen::VectorXd v = r->model->getVelocity();
        pos[id] = Eigen::Vector2d(p.x, p.y);
        vel[id] = Eigen::Vector2d(v(0), v(1));
    }

    NodeId worst_owner = 0;
    double worst_gamma = std::numeric_limits<double>::infinity();
    std::string worst_reason;
    for (const auto& [nid, gf] : step.gamma_feedback) {
        if (gf.current_gamma < worst_gamma) {
            worst_gamma = gf.current_gamma;
            worst_owner = nid;
            worst_reason = gf.dominant_row + ":" + gf.fallback_reason;
        }
    }

    double min_pair_d = std::numeric_limits<double>::infinity();
    NodeId ci = 0, cj = 0;
    double c_vclose = 0.0, c_vi = 0.0, c_vj = 0.0;
    for (auto it1 = pos.begin(); it1 != pos.end(); ++it1) {
        for (auto it2 = std::next(it1); it2 != pos.end(); ++it2) {
            const Eigen::Vector2d dp = it2->second - it1->second;
            const double d = dp.norm();
            if (d < min_pair_d) {
                min_pair_d = d;
                ci = it1->first;
                cj = it2->first;
                const Eigen::Vector2d dv = vel.at(cj) - vel.at(ci);
                c_vclose = (d > 1.0e-9) ? -(dp / d).dot(dv) : 0.0;
                c_vi = vel.at(ci).norm();
                c_vj = vel.at(cj).norm();
            }
        }
    }

    double max_ref_d = 0.0;
    NodeId ref_owner = 0, ref_parent = 0;
    double ref_vout = 0.0;
    for (const auto& [id, ps] : tri.parents) {
        if (pos.count(id) == 0) continue;
        for (NodeId p : {ps.first, ps.second}) {
            const Eigen::Vector2d pp = tri.isBeacon(p) ? tri.beacons.at(p) : pos.at(p);
            const Eigen::Vector2d vp = tri.isBeacon(p) ? Eigen::Vector2d::Zero() : vel.at(p);
            const Eigen::Vector2d dp = pos.at(id) - pp;
            const double d = dp.norm();
            if (d > max_ref_d) {
                max_ref_d = d;
                ref_owner = id;
                ref_parent = p;
                ref_vout = (d > 1.0e-9) ? (dp / d).dot(vel.at(id) - vp) : 0.0;
            }
        }
    }

    double max_v = 0.0, max_axis = 0.0;
    NodeId vmax_id = 0;
    for (const auto& [id, v] : vel) {
        const double sp = v.norm();
        const double ax = v.cwiseAbs().maxCoeff();
        if (sp > max_v) {
            max_v = sp;
            max_axis = ax;
            vmax_id = id;
        }
    }

    std::ostringstream oss;
    oss << step.reason;
    if (!step.failure_detail.empty()) {
        oss << " (" << step.failure_detail << ")";
    }
    if (!step.gamma_feedback.empty()) {
        oss << " | owner=" << worst_owner << " gamma=" << worst_gamma << " g_reason=" << worst_reason;
    } else {
        oss << " | gamma_feedback=bypassed";
    }
    oss << " | min_col_h=" << step.minimum_collision_h << " psi1=" << step.minimum_collision_psi1
        << " | min_ref_h=" << step.minimum_reference_h << " psi1=" << step.minimum_reference_psi1
        << " | closest=(" << ci << "," << cj << ") d=" << min_pair_d
        << " v_close=" << c_vclose << " |vi|=" << c_vi << " |vj|=" << c_vj
        << " | max_ref=(" << ref_parent << "->" << ref_owner << ") d=" << max_ref_d << " v_out=" << ref_vout
        << " | vmax_id=" << vmax_id << " |v|=" << max_v << " v_axis=" << max_axis;
    return oss.str();
}

inline std::string canonicalHardRowKindName(CanonicalHardRowKind kind) {
    switch (kind) {
        case CanonicalHardRowKind::ReferenceDistance: return "ReferenceDistance";
        case CanonicalHardRowKind::Collision: return "Collision";
        case CanonicalHardRowKind::Workspace: return "Workspace";
        case CanonicalHardRowKind::SpeedLimit: return "SpeedLimit";
        case CanonicalHardRowKind::PlantSpeedAppliedControl: return "PlantSpeedAppliedControl";
        case CanonicalHardRowKind::AxisVelocityLimit: return "AxisVelocityLimit";
        case CanonicalHardRowKind::InputBox: return "InputBox";
        case CanonicalHardRowKind::Auxiliary: return "Auxiliary";
    }
    return "Auxiliary";
}

class DrawFrameworkRecorder {
public:
    DrawFrameworkRecorder(
        const UnifiedPilotScenarioSpec& spec,
        const UnifiedPilotMissionConfig& mcfg,
        const GridWorld& init_grid)
        : spec_(spec),
          mcfg_(mcfg),
          x_lim_(init_grid.xLim),
          y_lim_(init_grid.yLim),
          x_num_(init_grid.xNum),
          y_num_(init_grid.yNum),
          prev_cert_vis_(init_grid.vis.size(), false),
          states_(json::array()) {
        for (std::size_t i = 0; i < spec_.initial_tri.beacon_ids.size(); ++i) {
            beacon_index_by_id_[spec_.initial_tri.beacon_ids[i]] = static_cast<int>(i);
        }
        valid_rows_ = json::array();
        for (int iy = 0; iy < y_num_; ++iy) {
            json row = json::array();
            for (int ix = 0; ix < x_num_; ++ix) {
                row.push_back(static_cast<bool>(init_grid.valid[static_cast<std::size_t>(init_grid.getIndex(ix, iy))]));
            }
            valid_rows_.push_back(std::move(row));
        }
        for (const auto& v : spec_.vertices) {
            x_min_ = std::min(x_min_, v.x());
            x_max_ = std::max(x_max_, v.x());
            y_min_ = std::min(y_min_, v.y());
            y_max_ = std::max(y_max_, v.y());
        }
        for (NodeId bid : spec_.initial_tri.beacon_ids) {
            const auto& bp = spec_.initial_tri.beacons.at(bid);
            x_min_ = std::min(x_min_, bp.x());
            x_max_ = std::max(x_max_, bp.x());
            y_min_ = std::min(y_min_, bp.y());
            y_max_ = std::max(y_max_, bp.y());
        }
    }

    void observeFrame(
        double runtime_s,
        const Swarm& swarm,
        const GrandFinaleSwarmAdapter& adapter,
        bool is_abort_frame = false) {
        const bool same_runtime_as_last =
            !states_.empty() &&
            std::abs(states_.back().at("runtime").get<double>() - runtime_s) <= 1.0e-9;
        if (same_runtime_as_last && !is_abort_frame) {
            return;
        }
        const GridWorld& cert = adapter.coverage().certifiedGrid();
        json updates = (same_runtime_as_last && states_.back().contains("update"))
            ? states_.back().at("update")
            : json::array();
        for (int ix = 0; ix < x_num_; ++ix) {
            for (int iy = 0; iy < y_num_; ++iy) {
                const std::size_t uidx = static_cast<std::size_t>(cert.getIndex(ix, iy));
                if (cert.valid[uidx] && cert.vis[uidx] && !prev_cert_vis_[uidx]) {
                    prev_cert_vis_[uidx] = true;
                    updates.push_back(json::array({ix, iy}));
                }
            }
        }

        const auto snap = adapter.runtimeSnapshot();
        std::map<NodeId, std::size_t> est_idx_by_id;
        for (std::size_t i = 0; i < snap.estimate.mobile_ids.size(); ++i) {
            est_idx_by_id[snap.estimate.mobile_ids[i]] = i;
        }

        std::vector<std::pair<int, std::size_t>> ordered_robots;
        ordered_robots.reserve(swarm.robots.size());
        for (std::size_t i = 0; i < swarm.robots.size(); ++i) {
            ordered_robots.emplace_back(swarm.robots[i]->id, i);
        }
        std::sort(ordered_robots.begin(), ordered_robots.end());

        json robots_json = json::array();
        for (const auto& [rid, ridx] : ordered_robots) {
            const auto& robot = *swarm.robots[ridx];
            const Point pt = robot.model->xy();
            const double yaw = robot.model->getStateVariable("yawRad");
            x_min_ = std::min(x_min_, pt.x);
            x_max_ = std::max(x_max_, pt.x);
            y_min_ = std::min(y_min_, pt.y);
            y_max_ = std::max(y_max_, pt.y);

            const NodeId id = static_cast<NodeId>(rid);
            const std::size_t eidx = est_idx_by_id.at(id);
            const Eigen::Matrix2d cov =
                snap.estimate.covariance.block<2, 2>(4 * static_cast<Eigen::Index>(eidx),
                                                     4 * static_cast<Eigen::Index>(eidx));
            json rob_j = {
                {"id", rid},
                {"state", {{"x", pt.x}, {"y", pt.y}, {"yawRad", yaw}}},
                {"position_covariance", {
                    {"cov_xx", cov(0, 0)},
                    {"cov_xy", cov(0, 1)},
                    {"cov_yy", cov(1, 1)},
                }},
            };
            if (mcfg_.draw_include_qp) {
                const Eigen::Vector2d vel_est =
                    snap.estimate.mean.segment<2>(4 * static_cast<Eigen::Index>(eidx) + 2);
                const double eps_m = detail::positionScaleRadius(
                    snap.estimate, id, 3.0, UncertaintyScaleMode::TraceRoot);
                const double rho_mps = detail::velocityScaleRadius(
                    snap.estimate, id, 3.0, UncertaintyScaleMode::TraceRoot);
                rob_j["vx"] = vel_est.x();
                rob_j["vy"] = vel_est.y();
                rob_j["eps_m"] = eps_m;
                rob_j["rho_mps"] = rho_mps;
            }
            robots_json.push_back(std::move(rob_j));
        }

        std::map<NodeId, std::vector<NodeId>> mobile_refs;
        std::map<NodeId, std::vector<int>> beacon_refs;
        for (const auto& [rid, _] : ordered_robots) {
            (void)_;
            mobile_refs[static_cast<NodeId>(rid)];
            beacon_refs[static_cast<NodeId>(rid)];
        }
        for (const auto& edge : adapter.supervisor().topology()) {
            const auto bit = beacon_index_by_id_.find(edge.reference);
            if (bit != beacon_index_by_id_.end()) {
                beacon_refs[edge.owner].push_back(bit->second);
            } else {
                mobile_refs[edge.owner].push_back(edge.reference);
            }
        }
        json cov_form = json::array();
        for (const auto& [rid, _] : ordered_robots) {
            (void)_;
            const NodeId id = static_cast<NodeId>(rid);
            cov_form.push_back({
                {"id", rid},
                {"anchorIds", mobile_refs[id]},
                {"baseIds", beacon_refs[id]},
            });
        }

        json frame_j = {
            {"runtime", runtime_s},
            {"robots", std::move(robots_json)},
            {"covariance_formation", std::move(cov_form)},
            {"update", std::move(updates)},
        };
        if (mcfg_.draw_include_qp) {
            frame_j["is_abort_frame"] = is_abort_frame;
            json qp_rows_j = json::object();
            json qp_gamma_j = json::object();
            std::vector<CanonicalHardRow> hard_rows;
            bool rows_ok = true;
            try {
                hard_rows = adapter.currentCanonicalHardRows();
            } catch (...) {
                rows_ok = false;
            }
            auto finite_or_null = [](double v) -> json {
                return std::isfinite(v) ? json(v) : json(nullptr);
            };
            for (const auto& [rid, _] : ordered_robots) {
                (void)_;
                const NodeId owner = static_cast<NodeId>(rid);
                const std::string key = std::to_string(owner);
                json owner_rows = json::array();
                if (rows_ok) {
                    for (const auto& r : hard_rows) {
                        if (r.owner != owner || r.kind == CanonicalHardRowKind::InputBox) {
                            continue;
                        }
                        owner_rows.push_back({
                            {"id", r.id},
                            {"kind", canonicalHardRowKindName(r.kind)},
                            {"ax", r.control_coefficient.x()},
                            {"ay", r.control_coefficient.y()},
                            {"c", r.constant},
                            {"h", finite_or_null(r.barrier_h)},
                            {"psi1", finite_or_null(r.barrier_psi1)},
                            {"rho_v", finite_or_null(r.velocity_uncertainty_reserve_mps)},
                        });
                    }
                    const auto g = solveCanonicalGammaStar(
                        hard_rows, owner, mcfg_.a_max_mps2);
                    qp_gamma_j[key] = {
                        {"gamma", finite_or_null(g.gamma)},
                        {"ux", finite_or_null(g.accelX)},
                        {"uy", finite_or_null(g.accelY)},
                    };
                } else {
                    qp_gamma_j[key] = {
                        {"gamma", nullptr},
                        {"ux", nullptr},
                        {"uy", nullptr},
                    };
                }
                qp_rows_j[key] = std::move(owner_rows);
            }
            frame_j["qp_rows"] = std::move(qp_rows_j);
            frame_j["qp_gamma"] = std::move(qp_gamma_j);
        }
        if (same_runtime_as_last) {
            states_.back() = std::move(frame_j);
        } else {
            states_.push_back(std::move(frame_j));
        }
    }

    void writeToFile(const std::filesystem::path& path, double total_time_s) const {
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path());
        }
        json bases_json = json::array();
        for (NodeId bid : spec_.initial_tri.beacon_ids) {
            const auto& bp = spec_.initial_tri.beacons.at(bid);
            bases_json.push_back(json::array({bp.x(), bp.y()}));
        }
        json boundary_json = json::array();
        for (const auto& v : spec_.vertices) {
            boundary_json.push_back(json::array({v.x(), v.y()}));
        }
        if (!spec_.vertices.empty()) {
            boundary_json.push_back(json::array({spec_.vertices.front().x(), spec_.vertices.front().y()}));
        }

        json out_states = states_;
        if (out_states.size() == 1) {
            json dup = out_states[0];
            dup["runtime"] = out_states[0].at("runtime").get<double>() + 0.1;
            dup["update"] = json::array();
            out_states.push_back(std::move(dup));
        }

        const double total_t = std::max(total_time_s, out_states.empty() ? 0.1 : out_states.back().at("runtime").get<double>());
        json doc = {
            {"config", {
                {"num", static_cast<int>(spec_.initial_tri.mobile_ids.size())},
                {"bases", std::move(bases_json)},
                {"execute", {{"time-total", total_t}}},
                {"searching", {
                    {"method", "front-sector"},
                    {"front-sector", {
                        {"inner-radius", 0.0},
                        {"outer-radius", mcfg_.sensor_radius_m},
                        {"half-angle-deg", 60.0},
                    }},
                }},
                {"cbfs", {{"with-slack", {{"cvt", {{"on", false}}}}}}},
                {"position_covariance", {{"enable", true}}},
            }},
            {"para", {
                {"world", {
                    {"boundary", std::move(boundary_json)},
                    {"lim", json::array({
                        json::array({x_min_ - 450.0, x_max_ + 450.0}),
                        json::array({std::min(y_min_, 0.0) - 200.0, y_max_ + 450.0}),
                    })},
                }},
                {"gridWorld", {
                    {"xLim", json::array({x_lim_.first, x_lim_.second})},
                    {"yLim", json::array({y_lim_.first, y_lim_.second})},
                    {"xNum", x_num_},
                    {"yNum", y_num_},
                    {"valid", valid_rows_},
                }},
            }},
            {"state", std::move(out_states)},
        };
        if (mcfg_.draw_include_qp) {
            doc["qp_meta"] = {
                {"a_max_mps2", mcfg_.a_max_mps2},
                {"v_axis_mps", mcfg_.v_axis_mps},
                {"inequality_convention", "ax * ux + ay * uy + c >= 0"},
            };
        }
        std::ofstream os(path);
        os << doc.dump() << '\n';
    }

private:
    UnifiedPilotScenarioSpec spec_;
    UnifiedPilotMissionConfig mcfg_;
    std::pair<double, double> x_lim_;
    std::pair<double, double> y_lim_;
    int x_num_ = 0;
    int y_num_ = 0;
    std::map<NodeId, int> beacon_index_by_id_;
    json valid_rows_;
    std::vector<bool> prev_cert_vis_;
    double x_min_ = std::numeric_limits<double>::infinity();
    double x_max_ = -std::numeric_limits<double>::infinity();
    double y_min_ = std::numeric_limits<double>::infinity();
    double y_max_ = -std::numeric_limits<double>::infinity();
    json states_;
};

class OnboardTimingAndCommCollector {
public:
    OnboardTimingAndCommCollector(
        std::size_t mobile_count,
        double dt_s,
        EstimatorMode estimator_mode)
        : mobile_count_(mobile_count),
          dt_s_(dt_s),
          estimator_mode_(estimator_mode) {}

    void observeTick(
        const GrandFinaleSwarmStep& step,
        double guidance_yaw_wall_s,
        double sim_tick_wall_s) {
        if (!step.advanced || mobile_count_ == 0) return;
        const double inv_n = 1.0 / static_cast<double>(mobile_count_);
        const double guid_per_uav = guidance_yaw_wall_s * inv_n;
        const double est_total = step.estimator_wall_s;
        const double est_per_uav = est_total * inv_n;
        const double onboard_est_i =
            (estimator_mode_ == EstimatorMode::LocalSecondOrderSci)
                ? est_per_uav
                : est_total;

        ++ticks_;
        total_accepted_range_updates_ += step.accepted_range_packet_count;
        estimator_step_total_s_.push_back(est_total);
        estimator_per_uav_s_.push_back(est_per_uav);
        guidance_yaw_per_uav_s_.push_back(guid_per_uav);
        sim_tick_wall_s_.push_back(sim_tick_wall_s);

        for (std::size_t i = 0; i < mobile_count_; ++i) {
            const double obs_i =
                (i < step.per_uav_observe_sector_s.size())
                    ? step.per_uav_observe_sector_s[i]
                    : 0.0;
            const double qp_i =
                (i < step.per_uav_qp_total_s.size())
                    ? step.per_uav_qp_total_s[i]
                    : (step.qp_wall_s * inv_n);
            const double qp_solve_i =
                (i < step.per_uav_qp_solve_s.size())
                    ? step.per_uav_qp_solve_s[i]
                    : (step.qp_solve_only_wall_s * inv_n);
            observe_sector_per_uav_s_.push_back(obs_i);
            hocbf_piqp_per_uav_s_.push_back(qp_i);
            hocbf_piqp_solve_only_per_uav_s_.push_back(qp_solve_i);
            onboard_total_per_uav_s_.push_back(obs_i + guid_per_uav + onboard_est_i + qp_i);
        }
    }

    RouteBOnboardTimingAndCommSummary summarize() const {
        auto stats_ms = [](std::vector<double> vals) {
            RouteBTimingPercentilesMs out;
            if (vals.empty()) return out;
            out.samples = vals.size();
            double sum = 0.0;
            for (double v : vals) sum += v;
            out.mean_ms = 1.0e3 * (sum / static_cast<double>(vals.size()));
            std::sort(vals.begin(), vals.end());
            auto pct = [&](double q) {
                const std::size_t idx = std::min(
                    vals.size() - 1,
                    static_cast<std::size_t>(std::floor(q * static_cast<double>(vals.size() - 1))));
                return 1.0e3 * vals[idx];
            };
            out.p95_ms = pct(0.95);
            out.p99_ms = pct(0.99);
            out.max_ms = 1.0e3 * vals.back();
            return out;
        };

        RouteBOnboardTimingAndCommSummary s;
        const bool is_sci = (estimator_mode_ == EstimatorMode::LocalSecondOrderSci);
        s.estimator_mode = is_sci ? "local_second_order_sci" : "dekf";
        s.onboard_estimator_accounting = is_sci
            ? "distributed_per_uav_amortized"
            : "interim_master_joint_step";
        s.mobile_count = mobile_count_;
        s.ticks = ticks_;
        s.observe_sector_per_uav_ms = stats_ms(observe_sector_per_uav_s_);
        s.guidance_yaw_per_uav_ms = stats_ms(guidance_yaw_per_uav_s_);
        s.estimator_step_total_ms = stats_ms(estimator_step_total_s_);
        s.estimator_per_uav_ms = stats_ms(estimator_per_uav_s_);
        s.hocbf_piqp_per_uav_ms = stats_ms(hocbf_piqp_per_uav_s_);
        s.hocbf_piqp_solve_only_per_uav_ms = stats_ms(hocbf_piqp_solve_only_per_uav_s_);
        s.onboard_total_per_uav_ms = stats_ms(onboard_total_per_uav_s_);
        s.sim_tick_wall_ms = stats_ms(sim_tick_wall_s_);

        if (ticks_ > 0 && mobile_count_ > 0 && dt_s_ > 1.0e-9) {
            const double n = static_cast<double>(mobile_count_);
            s.accepted_range_updates_per_tick =
                static_cast<double>(total_accepted_range_updates_) / static_cast<double>(ticks_);
            if (is_sci) {
                s.packets_per_tick = n;
                s.packets_per_uav_per_tick = 1.0;
                s.bytes_per_s = (n * 64.0) / dt_s_;
                s.bytes_per_uav_per_s = 64.0 / dt_s_;
            } else {
                const double k_acq = s.accepted_range_updates_per_tick;
                s.packets_per_tick = k_acq + 2.0 * n;
                s.packets_per_uav_per_tick = s.packets_per_tick / n;
                s.bytes_per_s = (k_acq * 48.0 + n * (32.0 + 64.0)) / dt_s_;
                s.bytes_per_uav_per_s = s.bytes_per_s / n;
            }
        }
        return s;
    }

private:
    std::size_t mobile_count_ = 0;
    double dt_s_ = 0.1;
    EstimatorMode estimator_mode_ = EstimatorMode::InterimMasterDekf;
    std::size_t ticks_ = 0;
    std::size_t total_accepted_range_updates_ = 0;
    std::vector<double> observe_sector_per_uav_s_;
    std::vector<double> guidance_yaw_per_uav_s_;
    std::vector<double> estimator_step_total_s_;
    std::vector<double> estimator_per_uav_s_;
    std::vector<double> hocbf_piqp_per_uav_s_;
    std::vector<double> hocbf_piqp_solve_only_per_uav_s_;
    std::vector<double> onboard_total_per_uav_s_;
    std::vector<double> sim_tick_wall_s_;
};

}  // namespace unified_pilot_detail

inline UnifiedAiSmokeResult runUnifiedAiSearchAndReturnSmoke(
    const UnifiedPilotScenarioSpec& spec,
    const UnifiedAiSearchConfig& scfg,
    double search_s = 15.0,
    double return_timeout_s = 60.0) {
    UnifiedPilotMissionConfig mcfg;
    mcfg.v_axis_mps = scfg.v_axis_mps;
    mcfg.kp = scfg.kp;
    mcfg.kd = scfg.kd;
    mcfg.d_plan_m = scfg.d_plan_m;
    mcfg.focus_distance_m = scfg.focus_distance_m;

    json settings;
    GrandFinaleSwarmAdapterConfig acfg;
    Task10p10Scenario scen;
    unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, settings, acfg, scen);
    Swarm swarm(settings);
    GrandFinaleSwarmAdapter adapter(
        swarm, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    if (!adapter.initializeStageZero().initialized) {
        throw std::runtime_error("UnifiedAiSmoke stage0 failed");
    }

    RouteBClosedLoopAuditor auditor(
        scen.mobile_ids, scen.fixed_positions, mcfg.d_safe_m, mcfg.d_dep_m, mcfg.v_axis_mps,
        3.0, UncertaintyScaleMode::TraceRoot, mcfg.dt_s);
    UnifiedAiSearchPolicy policy(spec.initial_tri, scfg);
    policy.preinitializeGrid(adapter.coverage().certifiedGrid());

    UnifiedAiSmokeResult res;
    const std::size_t search_ticks = static_cast<std::size_t>(std::llround(search_s / mcfg.dt_s));
    const std::size_t ret_ticks = static_cast<std::size_t>(std::llround(return_timeout_s / mcfg.dt_s));

    for (std::size_t tick = 0; tick < search_ticks; ++tick) {
        const auto snap = adapter.runtimeSnapshot();
        std::map<NodeId, Eigen::Vector2d> nom;
        std::map<NodeId, double> yaw;
        policy.computeCommands(swarm, adapter, snap.estimate, tick, nom, yaw);
        const auto st = adapter.stepWithNominalAndYawRates(nom, yaw);
        if (!st.advanced) {
            res.all_steps_advanced = false;
            return res;
        }
        auditor.observe(swarm, adapter.runtimeSnapshot());
        for (const auto& r : swarm.robots) {
            res.max_actual_speed_mps = std::max(res.max_actual_speed_mps, r->model->getVelocity().norm());
        }
    }

    policy.setReturnToNominalMode(true);
    for (std::size_t k = 0; k < ret_ticks; ++k) {
        const auto snap = adapter.runtimeSnapshot();
        if (policy.nominalSettled(snap.estimate, 4.0, 0.8)) {
            res.settled_to_nominal = true;
            res.settle_elapsed_s = static_cast<double>(k) * mcfg.dt_s;
            break;
        }
        std::map<NodeId, Eigen::Vector2d> nom;
        std::map<NodeId, double> yaw;
        policy.computeCommands(swarm, adapter, snap.estimate, search_ticks + k, nom, yaw);
        const auto st = adapter.stepWithNominalAndYawRates(nom, yaw);
        if (!st.advanced) {
            res.all_steps_advanced = false;
            return res;
        }
        auditor.observe(swarm, adapter.runtimeSnapshot());
        for (const auto& r : swarm.robots) {
            res.max_actual_speed_mps = std::max(res.max_actual_speed_mps, r->model->getVelocity().norm());
        }
        res.settle_elapsed_s = static_cast<double>(k + 1) * mcfg.dt_s;
        if (policy.nominalSettled(adapter.runtimeSnapshot().estimate, 4.0, 0.8)) {
            res.settled_to_nominal = true;
            break;
        }
    }

    const auto sum = auditor.summarize();
    res.collision_violations = sum.collision_violations;
    res.reference_violations = sum.reference_violations;
    res.axis_speed_violations = sum.axis_speed_violations;
    res.certified_coverage = adapter.coverage().certifiedFraction();
    return res;
}

inline UnifiedPilotComparison runUnifiedAiPilotMissionWithSpec(
    UnifiedPilotMissionConfig mcfg,
    const UnifiedPilotScenarioSpec& spec) {
    unified_pilot_detail::resolveChannelGroupParameters(mcfg);
    const std::size_t req_passes = (mcfg.required_passes > 0)
        ? mcfg.required_passes
        : std::max<std::size_t>(1, spec.required_passes);
    double effective_max_mission_s = (req_passes > 1)
        ? std::max(spec.max_mission_s, 750.0 * static_cast<double>(req_passes))
        : spec.max_mission_s;
    if (mcfg.max_mission_override_s > 0.0) {
        effective_max_mission_s = std::max(effective_max_mission_s, mcfg.max_mission_override_s);
    }
    const auto scfg = unified_pilot_detail::toSearchConfig(mcfg);

    json base_settings;
    GrandFinaleSwarmAdapterConfig acfg;
    Task10p10Scenario scen;
    unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, base_settings, acfg, scen);
    base_settings["execute"]["time-total"] = effective_max_mission_s + 200.0;

    // 1. Common prefix up to causal/event trigger
    json settings_prefix = base_settings;
    Swarm swarm_prefix(settings_prefix);
    GrandFinaleSwarmAdapter adapter_prefix(
        swarm_prefix, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    if (!adapter_prefix.initializeStageZero().initialized) {
        throw std::runtime_error("unified pilot prefix stage0 failed");
    }

    UnifiedPilotComparison out;
    out.scenario_name = spec.name;
    out.channel_group = mcfg.channel_group;
    out.trigger_mode = (spec.trigger_mode == UnifiedPilotTriggerMode::Regime2ImmediateT0)
        ? "regime2_immediate_t0"
        : ((spec.trigger_mode == UnifiedPilotTriggerMode::Regime2CausalRateWindow)
               ? "regime2_causal_rate_window"
               : "regime1_reachable_exhausted");
    out.valid_cells = adapter_prefix.coverage().truthGrid().validCount;
    out.area_m2 = static_cast<double>(out.valid_cells) * mcfg.cell_size_m * mcfg.cell_size_m;
    out.required_passes = req_passes;
    const double reach_d_m = mcfg.fully_adaptive
        ? std::max(mcfg.d_sep_min_m + 10.0, mcfg.d_dep_m - mcfg.cone_margin_m)
        : mcfg.d_plan_m;
    out.src_ai_reachable_frac = computeExactAiMultiFormationReachableFraction(
        {&spec.initial_tri}, spec.vertices, mcfg.sensor_radius_m, mcfg.delta_res_m,
        reach_d_m, mcfg.y_min_m, mcfg.d_sep_min_m, mcfg.cell_size_m);
    out.dst_ai_reachable_frac = computeExactAiMultiFormationReachableFraction(
        {&spec.target_tri}, spec.vertices, mcfg.sensor_radius_m, mcfg.delta_res_m,
        reach_d_m, mcfg.y_min_m, mcfg.d_sep_min_m, mcfg.cell_size_m);
    out.union_ai_reachable_frac = computeExactAiMultiFormationReachableFraction(
        {&spec.initial_tri, &spec.target_tri}, spec.vertices, mcfg.sensor_radius_m, mcfg.delta_res_m,
        reach_d_m, mcfg.y_min_m, mcfg.d_sep_min_m, mcfg.cell_size_m);

    UnifiedAiSearchPolicy prefix_policy(spec.initial_tri, scfg);
    prefix_policy.preinitializeGrid(adapter_prefix.coverage().certifiedGrid());
    route_b_mission_detail::StageSpeedCollector prefix_speed_col;
    unified_pilot_detail::OnboardTimingAndCommCollector prefix_timing_col(
        scen.mobile_ids.size(), mcfg.dt_s, mcfg.estimator_mode);
    struct GammaTelemetryCollector {
        std::vector<double> samples;
        double min_gamma = std::numeric_limits<double>::infinity();
        std::size_t neg_count = 0;
        std::size_t emergency_count = 0;
        std::optional<double> first_neg_t;
        void observe(const GrandFinaleSwarmStep& st, double t_s) {
            for (double g : st.per_uav_gamma_star) {
                samples.push_back(g);
                if (g < min_gamma) min_gamma = g;
            }
            if (st.step_gamma_negative_count > 0) {
                neg_count += st.step_gamma_negative_count;
                if (!first_neg_t.has_value()) first_neg_t = t_s;
            }
            emergency_count += st.step_emergency_fallback_count;
        }
        void applyTo(RouteBMissionArmResult& arm) const {
            arm.gamma_star_samples = samples.size();
            arm.gamma_negative_samples = neg_count;
            arm.emergency_fallback_count = emergency_count;
            arm.first_negative_gamma_time_s = first_neg_t;
            if (!samples.empty()) {
                arm.min_gamma_star_mps2 = min_gamma;
                std::vector<double> s = samples;
                std::sort(s.begin(), s.end());
                const std::size_t p05_i = std::min(
                    s.size() - 1,
                    static_cast<std::size_t>(std::floor(0.05 * static_cast<double>(s.size() - 1))));
                const std::size_t p50_i = s.size() / 2;
                arm.p05_gamma_star_mps2 = s[p05_i];
                arm.median_gamma_star_mps2 = s[p50_i];
            }
        }
    };
    GammaTelemetryCollector prefix_gamma_col;
    RouteBClosedLoopAuditor prefix_auditor(
        scen.mobile_ids, scen.fixed_positions, mcfg.d_safe_m, mcfg.d_dep_m, mcfg.v_axis_mps,
        3.0, UncertaintyScaleMode::TraceRoot, mcfg.dt_s);

    const std::size_t sample_every = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::llround(mcfg.curve_sample_interval_s / mcfg.dt_s)));
    const std::size_t draw_every = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::llround(mcfg.draw_sample_interval_s / mcfg.dt_s)));
    std::optional<unified_pilot_detail::DrawFrameworkRecorder> prefix_draw;
    if (!mcfg.draw_output_dir.empty()) {
        prefix_draw.emplace(spec, mcfg, adapter_prefix.coverage().certifiedGrid());
        prefix_draw->observeFrame(0.0, swarm_prefix, adapter_prefix);
    }
    const std::size_t max_ticks = static_cast<std::size_t>(
        std::llround(effective_max_mission_s / mcfg.dt_s));

    auto compute_eff_cov = [&](std::size_t comp_passes, double cur_frac) -> double {
        if (comp_passes >= req_passes) {
            return (static_cast<double>(req_passes - 1) + cur_frac) / static_cast<double>(req_passes);
        }
        return (static_cast<double>(comp_passes) + cur_frac) / static_cast<double>(req_passes);
    };
    const double progress_eps = 1.0e-4 / static_cast<double>(req_passes);

    std::size_t prefix_completed_passes = 0;
    std::vector<double> prefix_pass_times;
    int prefix_acc_false_cert = 0;
    std::vector<RouteBCoverageSample> prefix_curve;
    prefix_curve.push_back({
        0.0,
        compute_eff_cov(0, adapter_prefix.coverage().truthFraction()),
        compute_eff_cov(0, adapter_prefix.coverage().certifiedFraction())});
    const double initial_cert_cov = adapter_prefix.coverage().certifiedFraction();

    std::size_t fork_ticks = 0;
    double prefix_t_s = 0.0;
    std::string prefix_abort;
    const double search_stall_limit_s = (mcfg.search_stall_timeout_s > 0.0)
        ? std::max(mcfg.search_stall_timeout_s, spec.min_search_stall_timeout_s)
        : 0.0;
    double prefix_last_progress_t_s = 0.0;
    double prefix_last_progress_eff_cov = compute_eff_cov(0, initial_cert_cov);
    for (std::size_t tick = 0; tick < max_ticks; ++tick) {
        if (spec.trigger_mode == UnifiedPilotTriggerMode::Regime2ImmediateT0) {
            fork_ticks = 0;
            break;
        } else if (spec.trigger_mode == UnifiedPilotTriggerMode::Regime2CausalRateWindow) {
            if (prefix_t_s >= spec.causal_rate_window_s - 1.0e-9) {
                fork_ticks = tick;
                break;
            }
        } else {
            bool trigger_fork = adapter_prefix.coverage().reachedCertifiedT100();
            if (!trigger_fork) {
                if (mcfg.fully_adaptive) {
                    if (prefix_t_s >= 10.0 - 1.0e-9) {
                        const auto rt = prefix_policy.evaluateRealtimeReachability(
                            adapter_prefix.coverage().certifiedGrid(),
                            adapter_prefix.runtimeSnapshot().estimate,
                            adapter_prefix.coverage().certifiedCoveredCount());
                        const bool stall_with_unreachable =
                            (prefix_t_s >= 40.0 - 1.0e-9 &&
                             (prefix_t_s - prefix_last_progress_t_s) >= 35.0 - 1.0e-9 &&
                             rt.unreachable_uncertified > 0);
                        trigger_fork = (rt.reachable_uncertified == 0 || stall_with_unreachable);
                    }
                } else {
                    trigger_fork = (prefix_policy.remainingReachableUncertifiedCount(
                                        adapter_prefix.coverage().certifiedGrid(),
                                        adapter_prefix.coverage().certifiedCoveredCount()) == 0);
                }
            }
            if (trigger_fork) {
                fork_ticks = tick;
                break;
            }
        }

        const auto sim_tick_t0 = std::chrono::steady_clock::now();
        const auto snap = adapter_prefix.runtimeSnapshot();
        std::map<NodeId, Eigen::Vector2d> nom;
        std::map<NodeId, double> yaw;
        const auto guid_t0 = std::chrono::steady_clock::now();
        prefix_policy.computeCommands(swarm_prefix, adapter_prefix, snap.estimate, tick, nom, yaw);
        const double guid_wall_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - guid_t0).count();
        const auto step = adapter_prefix.stepWithNominalAndYawRates(nom, yaw);
        prefix_gamma_col.observe(step, static_cast<double>(tick + 1) * mcfg.dt_s);
        if (!step.advanced) {
            prefix_abort = "prefix_aborted:" +
                unified_pilot_detail::formatStepAbortDiagnostic(step, swarm_prefix, spec.initial_tri);
            fork_ticks = tick + 1;
            prefix_t_s = static_cast<double>(tick + 1) * mcfg.dt_s;
            if (prefix_draw.has_value()) {
                prefix_draw->observeFrame(prefix_t_s, swarm_prefix, adapter_prefix, /*is_abort_frame=*/true);
            }
            break;
        }
        prefix_auditor.observe(swarm_prefix, adapter_prefix.runtimeSnapshot());
        prefix_speed_col.observe(
            swarm_prefix, &prefix_policy.lastDesiredSpeeds(), &prefix_policy.lastDesiredClipped());

        prefix_t_s = static_cast<double>(tick + 1) * mcfg.dt_s;
        fork_ticks = tick + 1;
        if (prefix_draw.has_value() && ((tick + 1) % draw_every == 0)) {
            prefix_draw->observeFrame(prefix_t_s, swarm_prefix, adapter_prefix);
        }
        if (adapter_prefix.coverage().reachedCertifiedT100() && prefix_completed_passes < req_passes) {
            ++prefix_completed_passes;
            prefix_pass_times.push_back(prefix_t_s);
            if (prefix_completed_passes < req_passes) {
                prefix_acc_false_cert += adapter_prefix.coverage().falseCertifiedCount();
                adapter_prefix.resetCoverageForNextPass();
                prefix_policy.resetUncertifiedForNextPass();
            }
        }
        if ((tick + 1) % sample_every == 0) {
            prefix_curve.push_back({
                prefix_t_s,
                compute_eff_cov(prefix_completed_passes, adapter_prefix.coverage().truthFraction()),
                compute_eff_cov(prefix_completed_passes, adapter_prefix.coverage().certifiedFraction())});
        }
        const double sim_tick_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - sim_tick_t0).count();
        prefix_timing_col.observeTick(step, guid_wall_s, sim_tick_s);
        if (prefix_completed_passes >= req_passes) {
            break;
        }
        const double cur_prefix_eff_cov =
            compute_eff_cov(prefix_completed_passes, adapter_prefix.coverage().certifiedFraction());
        if (cur_prefix_eff_cov >= prefix_last_progress_eff_cov + progress_eps) {
            prefix_last_progress_eff_cov = cur_prefix_eff_cov;
            prefix_last_progress_t_s = prefix_t_s;
        } else if (search_stall_limit_s > 0.0 &&
                   (prefix_t_s - prefix_last_progress_t_s) >= search_stall_limit_s - 1.0e-9) {
            prefix_abort = "search_stalled_no_progress";
            if (prefix_draw.has_value()) {
                prefix_draw->observeFrame(prefix_t_s, swarm_prefix, adapter_prefix, /*is_abort_frame=*/true);
            }
            break;
        }
    }
    if (prefix_draw.has_value() && prefix_abort.empty() && fork_ticks > 0) {
        prefix_draw->observeFrame(prefix_t_s, swarm_prefix, adapter_prefix);
    }
    if (prefix_curve.empty() || std::abs(prefix_curve.back().time_s - prefix_t_s) > 1.0e-9) {
        prefix_curve.push_back({
            prefix_t_s,
            compute_eff_cov(prefix_completed_passes, adapter_prefix.coverage().truthFraction()),
            compute_eff_cov(prefix_completed_passes, adapter_prefix.coverage().certifiedFraction())});
    }

    const double total_mission_area_m2 = static_cast<double>(req_passes) * out.area_m2;
    out.fork_time_s = prefix_t_s;
    out.fork_truth_coverage = adapter_prefix.coverage().truthFraction();
    out.fork_certified_coverage = adapter_prefix.coverage().certifiedFraction();
    const double fork_total_cov = (prefix_completed_passes >= req_passes)
        ? (static_cast<double>(req_passes - 1) + out.fork_certified_coverage)
        : (static_cast<double>(prefix_completed_passes) + out.fork_certified_coverage);
    out.a_rem_fork_m2 = std::max(0.0, total_mission_area_m2 - fork_total_cov * out.area_m2);
    if (out.fork_time_s > 1.0e-9) {
        out.r0_causal_m2ps =
            ((fork_total_cov - initial_cert_cov) * out.area_m2) / out.fork_time_s;
    }

    const auto prefix_speed_sum = prefix_speed_col.summarize();

    if (!prefix_abort.empty()) {
        if (prefix_draw.has_value()) {
            prefix_draw->writeToFile(
                std::filesystem::path(mcfg.draw_output_dir) / "prefix_abort" / "data.json",
                prefix_t_s);
        }
        out.stay.arm_name = "stay";
        out.stay.status_reason = prefix_abort;
        out.stay.final_time_s = prefix_t_s;
        out.stay.final_truth_coverage = out.fork_truth_coverage;
        out.stay.final_certified_coverage = out.fork_certified_coverage;
        out.stay.required_passes = req_passes;
        out.stay.completed_passes = prefix_completed_passes;
        out.stay.pass_completion_times_s = prefix_pass_times;
        out.stay.effective_certified_coverage =
            compute_eff_cov(prefix_completed_passes, out.fork_certified_coverage);
        out.stay.false_certified_count =
            prefix_acc_false_cert + adapter_prefix.coverage().falseCertifiedCount();
        out.stay.certified_subset_of_truth = (out.stay.false_certified_count == 0);
        out.stay.coverage_curve = prefix_curve;
        out.stay.speed_stats.prefix = prefix_speed_sum;
        out.stay.onboard_timing_and_comm = prefix_timing_col.summarize();
        out.stay.audit = prefix_auditor.summarize();
        out.switch_arm = out.stay;
        out.switch_arm.arm_name = "switch";
        return out;
    }

    const json identity = {{"scenario", spec.name}, {"t_fork_s", prefix_t_s}};
    const json saved_ckpt =
        FullStateCheckpoint::captureRouteB(swarm_prefix, adapter_prefix, identity);

    json settings_stay = base_settings;
    json settings_sw = base_settings;
    Swarm swarm_stay(settings_stay), swarm_sw(settings_sw);
    GrandFinaleSwarmAdapter adapter_stay(
        swarm_stay, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    GrandFinaleSwarmAdapter adapter_sw(
        swarm_sw, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    FullStateCheckpoint::restoreRouteB(swarm_stay, adapter_stay, saved_ckpt, identity);
    FullStateCheckpoint::restoreRouteB(swarm_sw, adapter_sw, saved_ckpt, identity);

    out.checkpoint_byte_identical =
        (FullStateCheckpoint::captureRouteB(swarm_stay, adapter_stay, identity).dump() ==
             saved_ckpt.dump() &&
         FullStateCheckpoint::captureRouteB(swarm_sw, adapter_sw, identity).dump() ==
             saved_ckpt.dump());

    auto update_milestones = [&](RouteBMissionArmResult& arm,
                                 GrandFinaleSwarmAdapter& adapter,
                                 UnifiedAiSearchPolicy* active_policy,
                                 int& acc_false_cert,
                                 double t_s,
                                 std::size_t tick_idx) {
        if (adapter.coverage().reachedCertifiedT100() && arm.completed_passes < req_passes) {
            ++arm.completed_passes;
            arm.pass_completion_times_s.push_back(t_s);
            if (arm.completed_passes < req_passes) {
                acc_false_cert += adapter.coverage().falseCertifiedCount();
                adapter.resetCoverageForNextPass();
                if (active_policy != nullptr) {
                    active_policy->resetUncertifiedForNextPass();
                }
            }
        }
        const double cf = compute_eff_cov(arm.completed_passes, adapter.coverage().certifiedFraction());
        const double tf = compute_eff_cov(arm.completed_passes, adapter.coverage().truthFraction());
        if (!arm.reached_t95 && cf >= 0.95 - 1.0e-12) {
            arm.reached_t95 = true;
            arm.t95_certified_s = t_s;
        }
        if (!arm.reached_t100 && arm.completed_passes >= req_passes) {
            arm.reached_t100 = true;
            arm.t100_certified_s = t_s;
        }
        if (tick_idx % sample_every == 0) {
            arm.coverage_curve.push_back({t_s, tf, cf});
        }
    };

    // 2. Arm Stay
    if (!mcfg.skip_stay_arm) {
        const auto wt0 = std::chrono::steady_clock::now();
        std::vector<double> stay_est_samples_s;
        out.stay.arm_name = "stay";
        out.stay.reconfig_completed = true;
        out.stay.required_passes = req_passes;
        out.stay.completed_passes = prefix_completed_passes;
        out.stay.pass_completion_times_s = prefix_pass_times;
        int stay_acc_false_cert = prefix_acc_false_cert;
        out.stay.coverage_curve = prefix_curve;
        out.stay.speed_stats.prefix = prefix_speed_sum;
        for (const auto& s : prefix_curve) {
            if (!out.stay.reached_t95 && s.certified_coverage >= 0.95 - 1.0e-12) {
                out.stay.reached_t95 = true;
                out.stay.t95_certified_s = s.time_s;
            }
            if (!out.stay.reached_t100 && s.certified_coverage >= 1.0 - 1.0e-12) {
                out.stay.reached_t100 = true;
                out.stay.t100_certified_s = s.time_s;
            }
        }
        route_b_mission_detail::StageSpeedCollector stay_speed_col;
        auto stay_timing_col = prefix_timing_col;
        auto stay_gamma_col = prefix_gamma_col;
        RouteBClosedLoopAuditor auditor = prefix_auditor;
        UnifiedAiSearchPolicy stay_policy = prefix_policy;
        auto stay_draw = prefix_draw;

        out.stay.final_time_s = prefix_t_s;
        if (out.stay.completed_passes < req_passes) {
            double stay_last_progress_t_s = prefix_t_s;
            double stay_last_progress_eff_cov =
                compute_eff_cov(out.stay.completed_passes, adapter_stay.coverage().certifiedFraction());
            for (std::size_t tick = fork_ticks; tick < max_ticks; ++tick) {
                const auto sim_tick_t0 = std::chrono::steady_clock::now();
                const double t_s = static_cast<double>(tick + 1) * mcfg.dt_s;
                const auto snap = adapter_stay.runtimeSnapshot();
                std::map<NodeId, Eigen::Vector2d> nom;
                std::map<NodeId, double> yaw;
                const auto guid_t0 = std::chrono::steady_clock::now();
                stay_policy.computeCommands(swarm_stay, adapter_stay, snap.estimate, tick, nom, yaw);
                const double guid_wall_s = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - guid_t0).count();
                const auto step = adapter_stay.stepWithNominalAndYawRates(nom, yaw);
                stay_gamma_col.observe(step, t_s);
                if (!step.advanced) {
                    out.stay.status_reason = "stay_aborted:" +
                        unified_pilot_detail::formatStepAbortDiagnostic(step, swarm_stay, spec.initial_tri);
                    out.stay.final_time_s = t_s;
                    if (stay_draw.has_value()) {
                        stay_draw->observeFrame(t_s, swarm_stay, adapter_stay, /*is_abort_frame=*/true);
                    }
                    break;
                }
                stay_est_samples_s.push_back(step.estimator_wall_s);
                auditor.observe(swarm_stay, adapter_stay.runtimeSnapshot());
                stay_speed_col.observe(
                    swarm_stay, &stay_policy.lastDesiredSpeeds(), &stay_policy.lastDesiredClipped());
                if (stay_draw.has_value() && ((tick + 1) % draw_every == 0)) {
                    stay_draw->observeFrame(t_s, swarm_stay, adapter_stay);
                }
                update_milestones(
                    out.stay, adapter_stay, &stay_policy, stay_acc_false_cert, t_s, tick + 1);
                out.stay.final_time_s = t_s;
                const double sim_tick_s = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - sim_tick_t0).count();
                stay_timing_col.observeTick(step, guid_wall_s, sim_tick_s);
                if (out.stay.reached_t100) {
                    if (stay_draw.has_value()) {
                        stay_draw->observeFrame(t_s, swarm_stay, adapter_stay, /*is_abort_frame=*/true);
                    }
                    if (out.stay.coverage_curve.empty() ||
                        std::abs(out.stay.coverage_curve.back().time_s - t_s) > 1.0e-9) {
                        out.stay.coverage_curve.push_back({
                            t_s,
                            compute_eff_cov(out.stay.completed_passes, adapter_stay.coverage().truthFraction()),
                            compute_eff_cov(out.stay.completed_passes, adapter_stay.coverage().certifiedFraction())});
                    }
                    out.stay.status_reason = "reached_t100";
                    break;
                }
                const double cur_stay_eff_cov =
                    compute_eff_cov(out.stay.completed_passes, adapter_stay.coverage().certifiedFraction());
                if (cur_stay_eff_cov >= stay_last_progress_eff_cov + progress_eps) {
                    stay_last_progress_eff_cov = cur_stay_eff_cov;
                    stay_last_progress_t_s = t_s;
                } else if (search_stall_limit_s > 0.0 &&
                           (t_s - stay_last_progress_t_s) >= search_stall_limit_s - 1.0e-9) {
                    if (out.stay.coverage_curve.empty() ||
                        std::abs(out.stay.coverage_curve.back().time_s - t_s) > 1.0e-9) {
                        out.stay.coverage_curve.push_back({
                            t_s,
                            compute_eff_cov(out.stay.completed_passes, adapter_stay.coverage().truthFraction()),
                            cur_stay_eff_cov});
                    }
                    out.stay.status_reason = "search_stalled_no_progress";
                    break;
                }
            }
        } else {
            out.stay.reached_t100 = true;
            out.stay.t100_certified_s = prefix_t_s;
            out.stay.status_reason = "reached_t100";
        }
        if (stay_draw.has_value()) {
            stay_draw->observeFrame(out.stay.final_time_s, swarm_stay, adapter_stay);
            stay_draw->writeToFile(
                std::filesystem::path(mcfg.draw_output_dir) / "stay" / "data.json",
                out.stay.final_time_s);
        }
        if (out.stay.status_reason.empty()) {
            out.stay.status_reason = out.stay.reached_t100 ? "reached_t100" : "horizon_reached";
        }
        out.stay.final_truth_coverage = adapter_stay.coverage().truthFraction();
        out.stay.final_certified_coverage = adapter_stay.coverage().certifiedFraction();
        out.stay.effective_certified_coverage =
            compute_eff_cov(out.stay.completed_passes, out.stay.final_certified_coverage);
        out.stay.false_certified_count =
            stay_acc_false_cert + adapter_stay.coverage().falseCertifiedCount();
        out.stay.certified_subset_of_truth = (out.stay.false_certified_count == 0);
        stay_gamma_col.applyTo(out.stay);
        out.stay.audit = auditor.summarize();
        out.stay.speed_stats.search = stay_speed_col.summarize();
        out.stay.onboard_timing_and_comm = stay_timing_col.summarize();
        if (!stay_est_samples_s.empty()) {
            double sum = 0.0;
            for (double v : stay_est_samples_s) sum += v;
            std::sort(stay_est_samples_s.begin(), stay_est_samples_s.end());
            const std::size_t p99_i = std::min(
                stay_est_samples_s.size() - 1,
                static_cast<std::size_t>(std::floor(0.99 * static_cast<double>(stay_est_samples_s.size() - 1))));
            out.stay.estimator_wall_samples = stay_est_samples_s.size();
            out.stay.estimator_wall_mean_ms = 1000.0 * (sum / static_cast<double>(stay_est_samples_s.size()));
            out.stay.estimator_wall_p99_ms = 1000.0 * stay_est_samples_s[p99_i];
        }
        out.stay.wall_clock_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - wt0).count();
    } else {
        out.stay.arm_name = "stay";
        out.stay.required_passes = req_passes;
        out.stay.status_reason = "skipped";
    }

    // 3. Arm Switch: ReturnToNominal -> Pipelined Reconfig (v_cruise = 25) -> UnifiedAiSearchPolicy
    std::size_t sw_passes_at_reconf_end = prefix_completed_passes;
    {
        const auto wt0 = std::chrono::steady_clock::now();
        out.switch_arm.arm_name = "switch";
        out.switch_arm.reconfig_completed = false;
        out.switch_arm.reconfig_entry_s = prefix_t_s;
        out.switch_arm.required_passes = req_passes;
        out.switch_arm.completed_passes = prefix_completed_passes;
        out.switch_arm.pass_completion_times_s = prefix_pass_times;
        int sw_acc_false_cert = prefix_acc_false_cert;
        out.switch_arm.coverage_curve = prefix_curve;
        out.switch_arm.speed_stats.prefix = prefix_speed_sum;
        for (const auto& s : prefix_curve) {
            if (!out.switch_arm.reached_t95 && s.certified_coverage >= 0.95 - 1.0e-12) {
                out.switch_arm.reached_t95 = true;
                out.switch_arm.t95_certified_s = s.time_s;
            }
            if (!out.switch_arm.reached_t100 && s.certified_coverage >= 1.0 - 1.0e-12) {
                out.switch_arm.reached_t100 = true;
                out.switch_arm.t100_certified_s = s.time_s;
            }
        }

        route_b_mission_detail::StageSpeedCollector entry_speed_col;
        route_b_mission_detail::StageSpeedCollector reconfig_speed_col;
        route_b_mission_detail::StageSpeedCollector post_speed_col;
        auto sw_timing_col = prefix_timing_col;
        auto sw_gamma_col = prefix_gamma_col;
        RouteBClosedLoopAuditor auditor = prefix_auditor;
        UnifiedAiSearchPolicy entry_policy = prefix_policy;
        entry_policy.setReturnToNominalMode(true);
        auto sw_draw = prefix_draw;

        std::vector<RouteBMove> sw_moves;
        RouteBTriangulation resolved_target = spec.target_tri;
        if (spec.use_direct_matched) {
            std::tie(sw_moves, resolved_target) =
                planDirectMatchedTransfer(spec.initial_tri, spec.target_tri, mcfg.direct_corridor_port);
        } else {
            sw_moves = planLabelledTransfer(spec.initial_tri, spec.target_tri, mcfg.direct_corridor_port);
        }

        RouteBPipelinedConfig pipe_cfg;
        pipe_cfg.serial_mode = mcfg.serial_reconfig;
        pipe_cfg.dt_s = mcfg.dt_s;
        pipe_cfg.v_cruise_mps = mcfg.v_axis_mps;
        pipe_cfg.accel_mps2 = mcfg.accel_mps2;
        pipe_cfg.a_max_mps2 = mcfg.a_max_mps2;
        pipe_cfg.kp = mcfg.kp;
        pipe_cfg.kd = mcfg.kd;
        pipe_cfg.fly_through_waypoints = mcfg.fly_through_waypoints;
        pipe_cfg.relaxed_same_dir_funnel = mcfg.relaxed_same_dir_funnel;
        pipe_cfg.collision_lambda1 = mcfg.collision_lambda1;
        pipe_cfg.collision_lambda2 = mcfg.collision_lambda2;
        pipe_cfg.fully_adaptive = mcfg.fully_adaptive;
        pipe_cfg.disable_adaptive_deff = mcfg.disable_adaptive_deff;
        pipe_cfg.reference_lambda1 = mcfg.ref_lambda1;
        pipe_cfg.reference_lambda2 = mcfg.ref_lambda2;
        pipe_cfg.v_axis_mps = mcfg.v_axis_mps;
        pipe_cfg.d_safe_m = mcfg.d_safe_m;
        pipe_cfg.d_dep_m = mcfg.d_dep_m;
        pipe_cfg.d_pipe_m = mcfg.d_pipe_m;
        pipe_cfg.d_clear_m = mcfg.d_clear_m;
        pipe_cfg.t_settle_s = mcfg.t_settle_s;
        pipe_cfg.uwb_d_r_m = mcfg.uwb_d_r_m;
        pipe_cfg.uwb_sigma0_m = mcfg.uwb_sigma0_m;
        pipe_cfg.uwb_d_max_m = mcfg.uwb_d_max_m;
        pipe_cfg.link_seed = mcfg.link_seed;
        pipe_cfg.maximum_range_aoi_s = mcfg.maximum_range_aoi_s;
        pipe_cfg.estimator_mode = mcfg.estimator_mode;
        pipe_cfg.sci_use_active_dag_only = mcfg.sci_use_active_dag_only;
        pipe_cfg.sci_objective = mcfg.sci_objective;
        pipe_cfg.record_timing_stats = true;

        std::vector<double> sw_est_samples_s;

        std::optional<RouteBPipelinedSession> pipe_session;
        std::optional<UnifiedAiSearchPolicy> post_policy;

        auto vel_yaws = [&](const GrandFinaleRuntimeSnapshot& snap) {
            std::map<NodeId, double> cur_yaw;
            for (const auto& robot : swarm_sw.robots) {
                cur_yaw[static_cast<NodeId>(robot->id)] = robot->model->getStateVariable("yawRad");
            }
            std::map<NodeId, double> yaw;
            for (std::size_t i = 0; i < snap.estimate.mobile_ids.size(); ++i) {
                const NodeId id = snap.estimate.mobile_ids[i];
                const Eigen::Vector2d v_est =
                    snap.estimate.mean.segment<2>(4 * static_cast<Eigen::Index>(i) + 2);
                yaw[id] = computeVelocityAlignedYawRate(
                    v_est, cur_yaw.at(id), mcfg.max_yaw_rate_radps);
            }
            return yaw;
        };

        enum class SwStage { ReturnToNominal, Reconfig, Sweep };
        SwStage stage = SwStage::ReturnToNominal;
        double entry_elapsed_s = 0.0;
        double entry_done_s = prefix_t_s;
        double reconfig_last_progress_t_s = prefix_t_s;
        std::size_t reconfig_last_mbb_swaps = 0;
        std::size_t reconfig_last_completed_legs = 0;
        double sweep_last_progress_t_s = prefix_t_s;
        double sweep_last_progress_eff_cov =
            compute_eff_cov(out.switch_arm.completed_passes, adapter_sw.coverage().certifiedFraction());
        out.switch_arm.final_time_s = prefix_t_s;

        if (out.switch_arm.completed_passes >= req_passes) {
            out.switch_arm.reached_t100 = true;
            out.switch_arm.t100_certified_s = prefix_t_s;
            out.switch_arm.status_reason = "reached_t100";
        } else {
            for (std::size_t tick = fork_ticks; tick < max_ticks; ++tick) {
                const double t_s = static_cast<double>(tick + 1) * mcfg.dt_s;
                out.switch_arm.final_time_s = t_s;

                if (stage == SwStage::ReturnToNominal) {
                    if (entry_policy.nominalSettled(adapter_sw.runtimeSnapshot().estimate, 4.0, 0.8)) {
                        entry_done_s = static_cast<double>(tick) * mcfg.dt_s;
                        out.switch_arm.reconfig_start_certified_coverage =
                            adapter_sw.coverage().certifiedFraction();
                        pipe_session.emplace(
                            swarm_sw, adapter_sw, spec.initial_tri, resolved_target,
                            sw_moves, pipe_cfg, &auditor);
                        reconfig_last_progress_t_s = entry_done_s;
                        reconfig_last_mbb_swaps = pipe_session->totalMbbSwaps();
                        reconfig_last_completed_legs = pipe_session->totalCompletedLegs();
                        stage = SwStage::Reconfig;
                    }
                }

                const auto sim_tick_t0 = std::chrono::steady_clock::now();
                if (stage == SwStage::ReturnToNominal) {
                    const auto snap = adapter_sw.runtimeSnapshot();
                    std::map<NodeId, Eigen::Vector2d> nom;
                    std::map<NodeId, double> yaw;
                    const auto guid_t0 = std::chrono::steady_clock::now();
                    entry_policy.computeCommands(swarm_sw, adapter_sw, snap.estimate, tick, nom, yaw);
                    const double guid_wall_s = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - guid_t0).count();
                    const auto step = adapter_sw.stepWithNominalAndYawRates(nom, yaw);
                    sw_gamma_col.observe(step, t_s);
                    if (!step.advanced) {
                        out.switch_arm.status_reason = "entry_aborted:" +
                            unified_pilot_detail::formatStepAbortDiagnostic(step, swarm_sw, spec.initial_tri);
                        if (sw_draw.has_value()) {
                            sw_draw->observeFrame(t_s, swarm_sw, adapter_sw, /*is_abort_frame=*/true);
                        }
                        break;
                    }
                    sw_est_samples_s.push_back(step.estimator_wall_s);
                    auditor.observe(swarm_sw, adapter_sw.runtimeSnapshot());
                    entry_speed_col.observe(
                        swarm_sw, &entry_policy.lastDesiredSpeeds(), &entry_policy.lastDesiredClipped());
                    entry_elapsed_s += mcfg.dt_s;
                    if (sw_draw.has_value() && ((tick + 1) % draw_every == 0)) {
                        sw_draw->observeFrame(t_s, swarm_sw, adapter_sw);
                    }
                    update_milestones(
                        out.switch_arm, adapter_sw, &entry_policy, sw_acc_false_cert, t_s, tick + 1);
                    const double sim_tick_s = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - sim_tick_t0).count();
                    sw_timing_col.observeTick(step, guid_wall_s, sim_tick_s);
                    if (entry_policy.nominalSettled(adapter_sw.runtimeSnapshot().estimate, 4.0, 0.8)) {
                        entry_done_s = t_s;
                        out.switch_arm.reconfig_start_certified_coverage =
                            adapter_sw.coverage().certifiedFraction();
                        pipe_session.emplace(
                            swarm_sw, adapter_sw, spec.initial_tri, resolved_target,
                            sw_moves, pipe_cfg, &auditor);
                        reconfig_last_progress_t_s = entry_done_s;
                        reconfig_last_mbb_swaps = pipe_session->totalMbbSwaps();
                        reconfig_last_completed_legs = pipe_session->totalCompletedLegs();
                        stage = SwStage::Reconfig;
                    } else if (entry_elapsed_s >= mcfg.entry_timeout_s) {
                        out.switch_arm.status_reason = "entry_timeout";
                        break;
                    }
                } else if (stage == SwStage::Reconfig) {
                    const auto yaw_t0 = std::chrono::steady_clock::now();
                    auto yaw = vel_yaws(adapter_sw.runtimeSnapshot());
                    const double yaw_wall_s = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - yaw_t0).count();
                    const bool done = pipe_session->stepOnce(&yaw);
                    if (!done) {
                        sw_gamma_col.observe(pipe_session->lastStepMetrics(), t_s);
                    }
                    reconfig_speed_col.observe(swarm_sw);
                    if (pipe_session->finished() && !pipe_session->completed()) {
                        out.switch_arm.status_reason = "reconfig_failed:" + pipe_session->reason();
                        if (sw_draw.has_value()) {
                            sw_draw->observeFrame(t_s, swarm_sw, adapter_sw, /*is_abort_frame=*/true);
                        }
                        break;
                    }
                    if (sw_draw.has_value() && (((tick + 1) % draw_every == 0) || done)) {
                        sw_draw->observeFrame(t_s, swarm_sw, adapter_sw);
                    }
                    update_milestones(
                        out.switch_arm, adapter_sw, nullptr, sw_acc_false_cert, t_s, tick + 1);
                    const double sim_tick_s = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - sim_tick_t0).count();
                    if (!done && pipe_session->lastStepMetrics().advanced) {
                        sw_timing_col.observeTick(
                            pipe_session->lastStepMetrics(),
                            yaw_wall_s + pipe_session->lastStepGuidanceWallS(),
                            sim_tick_s);
                    }
                    if (done) {
                        out.switch_arm.reconfig_completed = true;
                        out.switch_arm.reconfig_complete_s = t_s;
                        sw_passes_at_reconf_end = out.switch_arm.completed_passes;
                        out.switch_arm.reconfig_end_certified_coverage =
                            adapter_sw.coverage().certifiedFraction();
                        out.switch_arm.static_parent_violations = pipe_session->staticParentViolations();
                        out.switch_arm.dag_violations = pipe_session->dagViolations();
                        out.switch_arm.total_mbb_swaps = pipe_session->totalMbbSwaps();
                        out.switch_arm.max_concurrent_moving = pipe_session->maxConcurrentMoving();
                        post_policy.emplace(resolved_target, scfg);
                        post_policy->preinitializeGrid(adapter_sw.coverage().certifiedGrid());
                        sweep_last_progress_t_s = t_s;
                        sweep_last_progress_eff_cov = compute_eff_cov(
                            out.switch_arm.completed_passes, adapter_sw.coverage().certifiedFraction());
                        stage = SwStage::Sweep;
                        if (out.switch_arm.reached_t100) {
                            out.switch_arm.status_reason = "reached_t100";
                            break;
                        }
                    } else {
                        const std::size_t cur_mbb = pipe_session->totalMbbSwaps();
                        const std::size_t cur_legs = pipe_session->totalCompletedLegs();
                        if (cur_mbb > reconfig_last_mbb_swaps || cur_legs > reconfig_last_completed_legs) {
                            reconfig_last_mbb_swaps = cur_mbb;
                            reconfig_last_completed_legs = cur_legs;
                            reconfig_last_progress_t_s = t_s;
                        } else if (mcfg.reconfig_stall_timeout_s > 0.0 &&
                                   (t_s - reconfig_last_progress_t_s) >= mcfg.reconfig_stall_timeout_s - 1.0e-9) {
                            if (out.switch_arm.coverage_curve.empty() ||
                                std::abs(out.switch_arm.coverage_curve.back().time_s - t_s) > 1.0e-9) {
                                out.switch_arm.coverage_curve.push_back({
                                    t_s,
                                    compute_eff_cov(out.switch_arm.completed_passes, adapter_sw.coverage().truthFraction()),
                                    compute_eff_cov(out.switch_arm.completed_passes, adapter_sw.coverage().certifiedFraction())});
                            }
                            out.switch_arm.status_reason = "reconfig_stalled_deadlock";
                            break;
                        }
                    }
                } else {
                    const auto snap = adapter_sw.runtimeSnapshot();
                    std::map<NodeId, Eigen::Vector2d> nom;
                    std::map<NodeId, double> yaw;
                    const auto guid_t0 = std::chrono::steady_clock::now();
                    post_policy->computeCommands(swarm_sw, adapter_sw, snap.estimate, tick, nom, yaw);
                    const double guid_wall_s = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - guid_t0).count();
                    const auto step = adapter_sw.stepWithNominalAndYawRates(nom, yaw);
                    sw_gamma_col.observe(step, t_s);
                    if (!step.advanced) {
                        out.switch_arm.status_reason = "post_sweep_aborted:" +
                            unified_pilot_detail::formatStepAbortDiagnostic(step, swarm_sw, resolved_target);
                        if (sw_draw.has_value()) {
                            sw_draw->observeFrame(t_s, swarm_sw, adapter_sw, /*is_abort_frame=*/true);
                        }
                        break;
                    }
                    sw_est_samples_s.push_back(step.estimator_wall_s);
                    auditor.observe(swarm_sw, adapter_sw.runtimeSnapshot());
                    post_speed_col.observe(
                        swarm_sw, &post_policy->lastDesiredSpeeds(), &post_policy->lastDesiredClipped());
                    if (sw_draw.has_value() && ((tick + 1) % draw_every == 0)) {
                        sw_draw->observeFrame(t_s, swarm_sw, adapter_sw);
                    }
                    update_milestones(
                        out.switch_arm, adapter_sw, &(*post_policy), sw_acc_false_cert, t_s, tick + 1);
                    const double sim_tick_s = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - sim_tick_t0).count();
                    sw_timing_col.observeTick(step, guid_wall_s, sim_tick_s);
                    if (out.switch_arm.reached_t100) {
                        if (sw_draw.has_value()) {
                            sw_draw->observeFrame(t_s, swarm_sw, adapter_sw);
                        }
                        if (out.switch_arm.coverage_curve.empty() ||
                            std::abs(out.switch_arm.coverage_curve.back().time_s - t_s) > 1.0e-9) {
                            out.switch_arm.coverage_curve.push_back({
                                t_s,
                                compute_eff_cov(out.switch_arm.completed_passes, adapter_sw.coverage().truthFraction()),
                                compute_eff_cov(out.switch_arm.completed_passes, adapter_sw.coverage().certifiedFraction())});
                        }
                        out.switch_arm.status_reason = "reached_t100";
                        break;
                    }
                    const double cur_sw_eff_cov = compute_eff_cov(
                        out.switch_arm.completed_passes, adapter_sw.coverage().certifiedFraction());
                    if (cur_sw_eff_cov >= sweep_last_progress_eff_cov + progress_eps) {
                        sweep_last_progress_eff_cov = cur_sw_eff_cov;
                        sweep_last_progress_t_s = t_s;
                    } else if (search_stall_limit_s > 0.0 &&
                               (t_s - sweep_last_progress_t_s) >= search_stall_limit_s - 1.0e-9) {
                        if (out.switch_arm.coverage_curve.empty() ||
                            std::abs(out.switch_arm.coverage_curve.back().time_s - t_s) > 1.0e-9) {
                            out.switch_arm.coverage_curve.push_back({
                                t_s,
                                compute_eff_cov(out.switch_arm.completed_passes, adapter_sw.coverage().truthFraction()),
                                cur_sw_eff_cov});
                        }
                        out.switch_arm.status_reason = "search_stalled_no_progress";
                        break;
                    }
                }
            }
        }
        if (sw_draw.has_value()) {
            sw_draw->observeFrame(out.switch_arm.final_time_s, swarm_sw, adapter_sw);
            sw_draw->writeToFile(
                std::filesystem::path(mcfg.draw_output_dir) / "switch" / "data.json",
                out.switch_arm.final_time_s);
        }
        if (out.switch_arm.status_reason.empty()) {
            out.switch_arm.status_reason = out.switch_arm.reached_t100 ? "reached_t100" : "horizon_reached";
        }
        if (pipe_session.has_value() && !out.switch_arm.reconfig_completed) {
            out.switch_arm.static_parent_violations = pipe_session->staticParentViolations();
            out.switch_arm.dag_violations = pipe_session->dagViolations();
            out.switch_arm.total_mbb_swaps = pipe_session->totalMbbSwaps();
            out.switch_arm.max_concurrent_moving = pipe_session->maxConcurrentMoving();
        }
        out.switch_arm.final_truth_coverage = adapter_sw.coverage().truthFraction();
        out.switch_arm.final_certified_coverage = adapter_sw.coverage().certifiedFraction();
        out.switch_arm.effective_certified_coverage =
            compute_eff_cov(out.switch_arm.completed_passes, out.switch_arm.final_certified_coverage);
        out.switch_arm.false_certified_count =
            sw_acc_false_cert + adapter_sw.coverage().falseCertifiedCount();
        out.switch_arm.certified_subset_of_truth = (out.switch_arm.false_certified_count == 0);
        if (pipe_session.has_value()) {
            const auto& ps_est = pipe_session->estimatorSamplesS();
            sw_est_samples_s.insert(sw_est_samples_s.end(), ps_est.begin(), ps_est.end());
        }
        if (!sw_est_samples_s.empty()) {
            double sum = 0.0;
            for (double v : sw_est_samples_s) sum += v;
            std::sort(sw_est_samples_s.begin(), sw_est_samples_s.end());
            const std::size_t p99_i = std::min(
                sw_est_samples_s.size() - 1,
                static_cast<std::size_t>(std::floor(0.99 * static_cast<double>(sw_est_samples_s.size() - 1))));
            out.switch_arm.estimator_wall_samples = sw_est_samples_s.size();
            out.switch_arm.estimator_wall_mean_ms = 1000.0 * (sum / static_cast<double>(sw_est_samples_s.size()));
            out.switch_arm.estimator_wall_p99_ms = 1000.0 * sw_est_samples_s[p99_i];
        }
        sw_gamma_col.applyTo(out.switch_arm);
        out.switch_arm.audit = auditor.summarize();
        out.switch_arm.onboard_timing_and_comm = sw_timing_col.summarize();
        out.switch_arm.speed_stats.entry = entry_speed_col.summarize();
        out.switch_arm.speed_stats.reconfig = reconfig_speed_col.summarize();
        out.switch_arm.speed_stats.search = post_speed_col.summarize();
        out.switch_arm.wall_clock_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - wt0).count();

        out.entry_duration_s = entry_done_s - prefix_t_s;
        if (out.switch_arm.reconfig_completed) {
            out.reconfig_duration_s = out.switch_arm.reconfig_complete_s - entry_done_s;
            out.total_transit_duration_s = out.switch_arm.reconfig_complete_s - prefix_t_s;
            const double reconf_end_total_cov = (sw_passes_at_reconf_end >= req_passes)
                ? (static_cast<double>(req_passes - 1) + out.switch_arm.reconfig_end_certified_coverage)
                : (static_cast<double>(sw_passes_at_reconf_end) + out.switch_arm.reconfig_end_certified_coverage);
            out.a_trans_m2 =
                std::max(0.0, (reconf_end_total_cov - fork_total_cov)) * out.area_m2;
        }
    }

    // 4. Compute post-fork rates & A_crit diagnostics (offline + causal)
    if (out.stay.t100_certified_s.has_value() && *out.stay.t100_certified_s > out.fork_time_s + 1.0e-9) {
        out.r0_post_stay_m2ps =
            out.a_rem_fork_m2 / (*out.stay.t100_certified_s - out.fork_time_s);
    }
    if (out.switch_arm.reconfig_completed && out.switch_arm.t100_certified_s.has_value() &&
        *out.switch_arm.t100_certified_s > out.switch_arm.reconfig_complete_s + 1.0e-9) {
        const double reconf_end_total_cov = (sw_passes_at_reconf_end >= req_passes)
            ? (static_cast<double>(req_passes - 1) + out.switch_arm.reconfig_end_certified_coverage)
            : (static_cast<double>(sw_passes_at_reconf_end) + out.switch_arm.reconfig_end_certified_coverage);
        const double post_rem_m2 =
            std::max(0.0, total_mission_area_m2 - reconf_end_total_cov * out.area_m2);
        out.r1_post_switch_m2ps =
            post_rem_m2 / (*out.switch_arm.t100_certified_s - out.switch_arm.reconfig_complete_s);
    }
    if (spec.trigger_mode == UnifiedPilotTriggerMode::Regime2CausalRateWindow &&
        out.switch_arm.reconfig_completed && out.r0_causal_m2ps > 1.0e-9 &&
        spec.n_units_dst > spec.n_units_src) {
        const double r1_causal = out.r0_causal_m2ps * (spec.n_units_dst / spec.n_units_src);
        const double dr_c = r1_causal - out.r0_causal_m2ps;
        out.a_crit_causal_m2 =
            (out.r0_causal_m2ps * r1_causal / dr_c) * out.total_transit_duration_s -
            (out.r0_causal_m2ps / dr_c) * out.a_trans_m2;
        out.decision_should_switch_causal = (out.a_rem_fork_m2 > *out.a_crit_causal_m2);
    }
    if (out.switch_arm.reconfig_completed &&
        out.r1_post_switch_m2ps > out.r0_post_stay_m2ps + 1.0e-9 &&
        out.r0_post_stay_m2ps > 1.0e-9) {
        const double dr_off = out.r1_post_switch_m2ps - out.r0_post_stay_m2ps;
        out.a_crit_offline_m2 =
            (out.r0_post_stay_m2ps * out.r1_post_switch_m2ps / dr_off) * out.total_transit_duration_s -
            (out.r0_post_stay_m2ps / dr_off) * out.a_trans_m2;
    }

    return out;
}

inline UnifiedPilotComparison runUnifiedAiPilotMission(UnifiedPilotMissionConfig mcfg) {
    const auto spec = buildUnifiedPilotScenarioSpec(mcfg.scenario_name, mcfg.formation_geom);
    return runUnifiedAiPilotMissionWithSpec(std::move(mcfg), spec);
}

}  // namespace gf
