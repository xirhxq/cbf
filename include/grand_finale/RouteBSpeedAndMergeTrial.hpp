#pragma once

#include "Swarm.hpp"
#include "grand_finale/GrandFinaleSwarmAdapter.hpp"
#include "grand_finale/RouteBClosedLoopAudit.hpp"
#include "grand_finale/RouteBMissionRunner.hpp"
#include "grand_finale/RouteBPipelinedExecutor.hpp"
#include "grand_finale/RouteBPlanner.hpp"
#include "grand_finale/RouteBWave9Validations.hpp"
#include "grand_finale/Task10p10CompletionFixture.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace gf {

struct DirectMergeTickSample {
    double time_s = 0.0;
    std::map<NodeId, Eigen::Vector2d> truth_positions;
    std::map<NodeId, Eigen::Vector2d> truth_velocities;
    std::map<NodeId, std::vector<NodeId>> active_parents;
};

struct DirectMergeEvent {
    double time_s = 0.0;
    NodeId node = 0;
    std::string kind;  // "parent_release", "parent_acquire", "wait_start", "wait_end", "launch", "arrival"
    NodeId ref_id = 0;
    Eigen::Vector2d truth_pos = Eigen::Vector2d::Zero();
    double truth_speed_mps = 0.0;
    std::string detail;
};

struct DirectMergeWaitInterval {
    NodeId node = 0;
    double start_s = 0.0;
    double end_s = 0.0;
    double duration_s = 0.0;
    Eigen::Vector2d start_pos = Eigen::Vector2d::Zero();
    Eigen::Vector2d end_pos = Eigen::Vector2d::Zero();
};

struct SixUavDirectMergeFlightTimingResult {
    bool completed = false;
    std::string reason;
    double makespan_s = 0.0;
    double wall_clock_s = 0.0;
    std::size_t ticks = 0;
    bool final_topology_matched = false;
    double final_position_error_m = 0.0;
    std::size_t static_parent_violations = 0;
    std::size_t dag_violations = 0;
    std::size_t max_concurrent_moving = 0;
    std::size_t total_mbb_swaps = 0;
    std::size_t mbb_retries = 0;
    double min_inter_moving_distance_m = std::numeric_limits<double>::infinity();
    std::size_t collision_violations = 0;
    std::size_t reference_violations = 0;
    std::size_t axis_speed_violations = 0;
    std::map<NodeId, Eigen::Vector2d> beacons;
    std::map<NodeId, Eigen::Vector2d> source_positions;
    std::map<NodeId, std::pair<NodeId, NodeId>> source_parents;
    std::map<NodeId, Eigen::Vector2d> target_positions;
    std::map<NodeId, std::pair<NodeId, NodeId>> target_parents;
    std::vector<NodeId> common_stationary_ids;
    std::vector<NodeId> moving_ids;
    std::map<NodeId, double> stationary_max_displacement_m;
    std::map<NodeId, double> final_slot_errors_m;
    std::vector<RouteBGanttEntry> gantt;
    std::vector<DirectMergeEvent> events;
    std::map<NodeId, std::vector<DirectMergeWaitInterval>> wait_intervals;
    std::vector<DirectMergeTickSample> tick_samples;
    RouteBClosedLoopAuditSummary audit;
};

/**
 * Runs closed-loop execution for the 6-UAV direct-matched coastal merge matching
 * paper/evidence/formation-plots-20261126/direct-merge/export.cpp and route.txt
 * (1,2,3 stationary; 6,5,4 moving), exporting ground-truth per-tick samples and
 * reference-release / entrance-wait / arrival events.
 */
inline SixUavDirectMergeFlightTimingResult runSixUavDirectMergeFlightTiming() {
    const auto wall_t0 = std::chrono::steady_clock::now();

    const std::vector<double> b3 = {0.0, 400.0, 800.0};
    const auto src = buildStaggeredTriangulation(
        b3, {{1, 2, 3}, {4, 5, 6}}, 380.0, 90.0, 100.0, 140.0);
    const auto dst = buildStaggeredTriangulation(
        b3, {{6, 5, 4, 3, 2, 1}, {}}, 380.0, 90.0, 100.0, 140.0);
    const auto [moves, matched_dst] = planDirectMatchedTransfer(src, dst);

    RouteBPipelinedConfig exec_cfg;
    exec_cfg.serial_mode = false;
    exec_cfg.v_cruise_mps = 14.0;
    exec_cfg.accel_mps2 = 2.0;
    exec_cfg.d_pipe_m = 60.0;
    exec_cfg.d_clear_m = 32.0;
    exec_cfg.t_settle_s = 1.0;
    exec_cfg.uwb_d_r_m = 850.0;
    exec_cfg.uwb_sigma0_m = 0.5;
    exec_cfg.uwb_d_max_m = 1200.0;
    exec_cfg.link_seed = 20261123;
    exec_cfg.range_measurement_scope = RangeMeasurementScope::ActiveTopologyAndAuxiliary;
    exec_cfg.max_sim_time_s = 1200.0;

    SixUavDirectMergeFlightTimingResult out;
    out.beacons = src.beacons;
    out.source_positions = src.positions;
    out.source_parents = src.parents;
    out.target_positions = matched_dst.positions;
    out.target_parents = matched_dst.parents;
    for (NodeId id : src.mobile_ids) {
        if ((src.positions.at(id) - matched_dst.positions.at(id)).norm() < 1.0e-6 &&
            src.parents.at(id) == matched_dst.parents.at(id)) {
            out.common_stationary_ids.push_back(id);
            out.stationary_max_displacement_m[id] = 0.0;
        }
    }
    for (const auto& mv : moves) {
        out.moving_ids.push_back(mv.node);
    }

    double max_x = 1600.0;
    double max_y = 1600.0;
    for (const auto& [id, p] : src.beacons) {
        (void)id;
        max_x = std::max(max_x, p.x() + 200.0);
    }
    for (const auto& [id, p] : src.positions) {
        (void)id;
        max_x = std::max(max_x, p.x() + 200.0);
        max_y = std::max(max_y, p.y() + 200.0);
    }
    for (const auto& [id, p] : matched_dst.positions) {
        (void)id;
        max_x = std::max(max_x, p.x() + 200.0);
        max_y = std::max(max_y, p.y() + 200.0);
    }

    Task10p10Scenario scenario;
    scenario.id = "route_b_direct_merge_6uav_20261127";
    scenario.width_m = max_x;
    scenario.height_m = max_y;
    scenario.mobile_ids = src.mobile_ids;
    for (NodeId id : scenario.mobile_ids) {
        scenario.mobile_positions.push_back(src.positions.at(id));
    }
    scenario.fixed_positions = src.beacons;
    scenario.initial_topology = src.initialTopologyEdges();

    json settings = task10p10SwarmSettings(scenario, SolverProfile::OpenSource);
    std::vector<int> base_indices;
    for (std::size_t i = 0; i < src.beacon_ids.size(); ++i) {
        base_indices.push_back(static_cast<int>(i));
    }
    settings["formation"]["bases-id"] = {base_indices};
    settings["world"]["spacing"] = 200.0;
    settings["execute"]["time-total"] = exec_cfg.max_sim_time_s + 10.0;
    settings["execute"]["time-step"] = exec_cfg.dt_s;

    Swarm swarm(settings);

    GrandFinaleSwarmAdapterConfig cfg;
    cfg.solver_profile = SolverProfile::OpenSource;
    cfg.dt_s = exec_cfg.dt_s;
    cfg.minimum_dwell_s = exec_cfg.dt_s;
    cfg.acceleration_half_box = exec_cfg.a_max_mps2;
    cfg.collision_distance_m = exec_cfg.d_safe_m;
    cfg.reference_distance_m = exec_cfg.d_dep_m;
    cfg.add_reference_distance_m = exec_cfg.d_dep_m - 1.0;
    cfg.reference_uncertainty_m = 0.0;
    cfg.uncertainty_sigma = 3.0;
    cfg.uncertainty_scale_mode = UncertaintyScaleMode::TraceRoot;
    cfg.axis_velocity_limit_mps = 25.0;
    cfg.axis_velocity_cbf_gain = 5.0;
    cfg.estimator_acceleration_variance = 0.25 * 0.25;
    cfg.initial_position_variance_m2 = 0.04;
    cfg.initial_velocity_variance_m2 = 0.01;
    cfg.maximum_range_aoi_s = exec_cfg.maximum_range_aoi_s;
    cfg.normalized_range_innovation_gate_sigma = 4.0;
    cfg.minimal_runtime_gating = true;
    cfg.tau_margin_gate_enabled = true;
    cfg.tau_analytic_first_order = true;
    cfg.cbf2026_uwb_channel.enabled = true;
    cfg.cbf2026_uwb_channel.d_r_m = exec_cfg.uwb_d_r_m;
    cfg.cbf2026_uwb_channel.sigma0_m = exec_cfg.uwb_sigma0_m;
    cfg.cbf2026_uwb_channel.d_max_m = exec_cfg.uwb_d_max_m;
    cfg.cbf2026_uwb_channel.link_seed = exec_cfg.link_seed;
    cfg.range_measurement_scope = exec_cfg.range_measurement_scope;
    cfg.sensor_radius_m = 400.0;
    cfg.coverage_footprint_kind = CoverageFootprintKind::ForwardSector;
    cfg.coverage_half_angle_rad = M_PI / 3.0;

    GrandFinaleSwarmAdapter adapter(
        swarm, scenario.mobile_ids, scenario.fixed_positions,
        scenario.initial_topology, cfg);
    if (!adapter.initializeStageZero().initialized) {
        out.reason = "stage_zero_init_failed";
        return out;
    }

    RouteBClosedLoopAuditor auditor(
        scenario.mobile_ids, scenario.fixed_positions,
        exec_cfg.d_safe_m, exec_cfg.d_dep_m, 25.0, 3.0);

    RouteBPipelinedSession session(
        swarm, adapter, src, matched_dst, moves, exec_cfg, &auditor);

    auto extract_parents_map = [&](const std::vector<DirectedEdge>& edges) {
        std::map<NodeId, std::vector<NodeId>> pm;
        for (NodeId id : scenario.mobile_ids) pm[id] = {};
        for (const auto& e : edges) {
            pm[e.owner].push_back(e.reference);
        }
        for (auto& [id, refs] : pm) {
            (void)id;
            std::sort(refs.begin(), refs.end());
        }
        return pm;
    };

    auto capture_sample = [&](double t_s, const GrandFinaleRuntimeSnapshot& snap) {
        DirectMergeTickSample ts;
        ts.time_s = t_s;
        for (std::size_t i = 0; i < scenario.mobile_ids.size(); ++i) {
            const NodeId id = scenario.mobile_ids[i];
            const Point pt = swarm.robots[i]->model->xy();
            const Eigen::VectorXd vel = swarm.robots[i]->model->getVelocity();
            ts.truth_positions[id] = Eigen::Vector2d(pt.x, pt.y);
            ts.truth_velocities[id] = Eigen::Vector2d(vel(0), vel(1));
        }
        ts.active_parents = extract_parents_map(snap.topology);
        out.tick_samples.push_back(std::move(ts));
    };

    const auto init_snap = adapter.runtimeSnapshot();
    capture_sample(0.0, init_snap);
    auto prev_parents = out.tick_samples.back().active_parents;

    const std::size_t max_ticks = static_cast<std::size_t>(
        std::llround(exec_cfg.max_sim_time_s / exec_cfg.dt_s));

    for (std::size_t tick = 0; tick < max_ticks; ++tick) {
        const bool done = session.stepOnce();
        const double t_s = static_cast<double>(session.ticks()) * exec_cfg.dt_s;
        const auto snap = adapter.runtimeSnapshot();
        capture_sample(t_s, snap);
        const auto& sample = out.tick_samples.back();

        for (NodeId sid : out.common_stationary_ids) {
            const double disp = (sample.truth_positions.at(sid) - src.positions.at(sid)).norm();
            out.stationary_max_displacement_m[sid] =
                std::max(out.stationary_max_displacement_m[sid], disp);
        }

        for (NodeId mid : out.moving_ids) {
            const auto& prev_refs = prev_parents.at(mid);
            const auto& cur_refs = sample.active_parents.at(mid);
            const Eigen::Vector2d& p_now = sample.truth_positions.at(mid);
            const double sp_now = sample.truth_velocities.at(mid).norm();
            for (NodeId r : prev_refs) {
                if (std::find(cur_refs.begin(), cur_refs.end(), r) == cur_refs.end()) {
                    out.events.push_back({t_s, mid, "parent_release", r, p_now, sp_now, ""});
                }
            }
            for (NodeId r : cur_refs) {
                if (std::find(prev_refs.begin(), prev_refs.end(), r) == prev_refs.end()) {
                    out.events.push_back({t_s, mid, "parent_acquire", r, p_now, sp_now, ""});
                }
            }
        }
        prev_parents = sample.active_parents;

        if (done || session.finished()) break;
    }

    out.completed = session.completed();
    out.reason = session.reason();
    out.makespan_s = session.completed() ? session.makespanS() : exec_cfg.max_sim_time_s;
    if (!out.completed && out.reason.empty()) out.reason = "timeout";
    out.ticks = session.ticks();
    out.static_parent_violations = session.staticParentViolations();
    out.dag_violations = session.dagViolations();
    out.max_concurrent_moving = session.maxConcurrentMoving();
    out.total_mbb_swaps = session.totalMbbSwaps();
    out.mbb_retries = session.mbbRetries();
    out.min_inter_moving_distance_m = session.minInterMovingDistanceM();
    out.audit = auditor.summarize();
    out.collision_violations = out.audit.collision_violations;
    out.reference_violations = out.audit.reference_violations;
    out.axis_speed_violations = out.audit.axis_speed_violations;
    out.gantt = session.gantt();

    for (std::size_t i = 0; i < scenario.mobile_ids.size(); ++i) {
        const NodeId nid = scenario.mobile_ids[i];
        const Point pt = swarm.robots[i]->model->xy();
        const double err = (Eigen::Vector2d(pt.x, pt.y) - matched_dst.positions.at(nid)).norm();
        out.final_slot_errors_m[nid] = err;
        out.final_position_error_m = std::max(out.final_position_error_m, err);
    }

    const auto final_snap = adapter.runtimeSnapshot();
    std::set<std::string> actual_edges, target_edges;
    for (const auto& e : final_snap.topology) actual_edges.insert(e.id());
    for (const auto& e : matched_dst.initialTopologyEdges()) target_edges.insert(e.id());
    out.final_topology_matched = (actual_edges == target_edges);

    // Derive launch, wait/hold intervals, and arrival events per moving UAV from truth ticks + gantt
    for (const auto& g : out.gantt) {
        Eigen::Vector2d p_launch = src.positions.at(g.node);
        double sp_launch = 0.0;
        Eigen::Vector2d p_arr = matched_dst.positions.at(g.node);
        double sp_arr = 0.0;
        for (const auto& s : out.tick_samples) {
            if (std::abs(s.time_s - g.start_s) < 0.05) {
                p_launch = s.truth_positions.at(g.node);
                sp_launch = s.truth_velocities.at(g.node).norm();
            }
            if (std::abs(s.time_s - g.finish_s) < 0.05) {
                p_arr = s.truth_positions.at(g.node);
                sp_arr = s.truth_velocities.at(g.node).norm();
            }
        }
        out.events.push_back({g.start_s, g.node, "launch", 0, p_launch, sp_launch, ""});
        out.events.push_back({g.finish_s, g.node, "arrival", 0, p_arr, sp_arr, ""});

        // Wait intervals between launch + 2s (skip initial acceleration ramp) and arrival - 2s (skip final settle)
        bool in_wait = false;
        double wait_t0 = 0.0;
        Eigen::Vector2d wait_p0 = Eigen::Vector2d::Zero();
        Eigen::Vector2d wait_p1 = Eigen::Vector2d::Zero();
        for (const auto& s : out.tick_samples) {
            if (s.time_s <= g.start_s + 2.0 || s.time_s >= g.finish_s - 2.0) continue;
            const double sp = s.truth_velocities.at(g.node).norm();
            const bool holding = (sp < 0.5);
            if (holding && !in_wait) {
                in_wait = true;
                wait_t0 = s.time_s;
                wait_p0 = s.truth_positions.at(g.node);
                wait_p1 = wait_p0;
                out.events.push_back({s.time_s, g.node, "wait_start", 0, wait_p0, sp, ""});
            } else if (holding && in_wait) {
                wait_p1 = s.truth_positions.at(g.node);
            } else if (!holding && in_wait) {
                in_wait = false;
                const double dur = s.time_s - wait_t0;
                if (dur >= 0.3) {
                    out.wait_intervals[g.node].push_back({g.node, wait_t0, s.time_s, dur, wait_p0, wait_p1});
                }
                out.events.push_back({s.time_s, g.node, "wait_end", 0, s.truth_positions.at(g.node), sp, ""});
            }
        }
        if (in_wait) {
            const double end_t = g.finish_s;
            out.wait_intervals[g.node].push_back({g.node, wait_t0, end_t, end_t - wait_t0, wait_p0, wait_p1});
        }
    }

    std::sort(out.events.begin(), out.events.end(), [](const DirectMergeEvent& a, const DirectMergeEvent& b) {
        if (std::abs(a.time_s - b.time_s) > 1.0e-9) return a.time_s < b.time_s;
        if (a.node != b.node) return a.node < b.node;
        return a.kind < b.kind;
    });

    out.wall_clock_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_t0).count();
    return out;
}

}  // namespace gf
