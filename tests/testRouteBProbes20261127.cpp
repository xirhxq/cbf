#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "grand_finale/FullStateCheckpoint.hpp"
#include "grand_finale/GrandFinaleSwarmAdapter.hpp"
#include "grand_finale/LocalSecondOrderSciEstimator.hpp"
#include "grand_finale/RouteBPipelinedExecutor.hpp"
#include "grand_finale/RouteBPlanner.hpp"
#include "grand_finale/RouteBUnifiedAiPilot.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <iostream>
#include <map>
#include <vector>

namespace {

double polygonAreaM2(const std::vector<Eigen::Vector2d>& verts) {
    double acc = 0.0;
    for (std::size_t i = 0; i < verts.size(); ++i) {
        const auto& a = verts[i];
        const auto& b = verts[(i + 1) % verts.size()];
        acc += a.x() * b.y() - b.x() * a.y();
    }
    return 0.5 * std::abs(acc);
}

bool isStrictlyConvexCCW(const std::vector<Eigen::Vector2d>& verts) {
    if (verts.size() < 3) return false;
    for (std::size_t i = 0; i < verts.size(); ++i) {
        const auto& a = verts[i];
        const auto& b = verts[(i + 1) % verts.size()];
        const auto& c = verts[(i + 2) % verts.size()];
        const Eigen::Vector2d ab = b - a;
        const Eigen::Vector2d bc = c - b;
        const double cross = ab.x() * bc.y() - ab.y() * bc.x();
        if (cross <= 1.0e-6) return false;
    }
    return true;
}

}  // namespace

TEST_CASE("LocalSecondOrderSciEstimator matches 4D Joseph Kalman on fixed beacons (b=0)") {
    std::vector<gf::MobileEstimate> mobiles;
    Eigen::Vector4d m1;
    m1 << 100.0, 200.0, 3.0, -2.0;
    Eigen::Matrix4d p1 = Eigen::Matrix4d::Identity();
    p1(0, 0) = 4.0;
    p1(1, 1) = 9.0;
    p1(0, 2) = 0.5;
    p1(2, 0) = 0.5;
    p1(2, 2) = 1.0;
    p1(3, 3) = 1.0;
    mobiles.push_back({1, m1, p1});

    std::map<gf::NodeId, Eigen::Vector2d> beacons{{100, {0.0, 0.0}}, {101, {400.0, 0.0}}};
    gf::LocalSecondOrderSciEstimator sci(mobiles, beacons);

    const Eigen::Vector2d delta = m1.head<2>() - beacons.at(100);
    const double d_pred = delta.norm();
    const Eigen::Vector2d n = delta / d_pred;
    const double z = d_pred + 1.2;
    const double r = 0.25;

    const auto upd = sci.applyLocalRangeUpdate(1, 100, z, r, 4.0);
    CHECK(upd.passed_gate);
    CHECK(upd.applied);

    // Exact 4D Joseph Kalman reference
    Eigen::RowVector4d h;
    h << n.x(), n.y(), 0.0, 0.0;
    const double s = (h * p1 * h.transpose())(0, 0) + r;
    const Eigen::Vector4d k = (p1 * h.transpose()) / s;
    const Eigen::Vector4d m_ref = m1 + k * (z - d_pred);
    const Eigen::Matrix4d i_kh = Eigen::Matrix4d::Identity() - k * h;
    Eigen::Matrix4d p_ref = i_kh * p1 * i_kh.transpose() + r * (k * k.transpose());
    p_ref = 0.5 * (p_ref + p_ref.transpose());

    const auto marg = sci.marginal(1);
    CHECK((marg.mean - m_ref).norm() < 1.0e-12);
    CHECK((marg.covariance - p_ref).norm() < 1.0e-12);
    CHECK(marg.covariance.block<2, 2>(0, 0).trace() < p1.block<2, 2>(0, 0).trace());
}

TEST_CASE("LocalSecondOrderSciEstimator is unidirectional, non-inflating, gated, and block-diagonal") {
    Eigen::Vector4d m1;
    m1 << 200.0, 240.0, 1.0, 0.0;
    Eigen::Matrix4d p1 = Eigen::Matrix4d::Identity();
    p1(0, 0) = 1.0;
    p1(1, 1) = 1.0;
    p1(2, 2) = 0.2;
    p1(3, 3) = 0.2;

    Eigen::Vector4d m2;
    m2 << 400.0, 395.0, -1.0, 2.0;
    Eigen::Matrix4d p2 = Eigen::Matrix4d::Identity();
    p2(0, 0) = 16.0;
    p2(1, 1) = 16.0;
    p2(2, 2) = 0.5;
    p2(3, 3) = 0.5;

    std::map<gf::NodeId, Eigen::Vector2d> beacons{{100, {0.0, 0.0}}};
    gf::LocalSecondOrderSciEstimator sci({{1, m1, p1}, {2, m2, p2}}, beacons);

    const Eigen::Vector2d delta = m2.head<2>() - m1.head<2>();
    const double d_pred = delta.norm();
    const double r = 0.25;
    // Bounded gate: (sqrt(16) + sqrt(1))^2 + 0.25 = 25.25, std = 5.0249
    const double gate_bound = 3.0 * std::sqrt(std::pow(std::sqrt(16.0) + std::sqrt(1.0), 2) + r);

    // 1. Innovation outside gate is rejected without touching owner or ref
    const auto rej = sci.applyLocalRangeUpdate(2, 1, d_pred + gate_bound + 0.5, r, 3.0);
    CHECK_FALSE(rej.passed_gate);
    CHECK_FALSE(rej.applied);
    CHECK((sci.marginal(2).mean - m2).norm() == 0.0);
    CHECK((sci.marginal(1).mean - m1).norm() == 0.0);

    // 2. Innovation inside gate updates owner (node 2) and leaves ref (node 1) bit-identical
    const auto acc = sci.applyLocalRangeUpdate(2, 1, d_pred + 2.0, r, 3.0);
    CHECK(acc.passed_gate);
    CHECK(acc.applied);
    CHECK(acc.omega > 1.0e-3 - 1.0e-9);
    CHECK(acc.omega < 1.0 - 1.0e-3 + 1.0e-9);
    CHECK((sci.marginal(1).mean - m1).norm() == 0.0);
    CHECK((sci.marginal(1).covariance - p1).norm() == 0.0);
    const auto m2_after = sci.marginal(2);
    CHECK(m2_after.covariance.block<2, 2>(0, 0).trace() < p2.block<2, 2>(0, 0).trace());
    CHECK(m2_after.covariance.isApprox(m2_after.covariance.transpose(), 1.0e-12));
    CHECK(Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d>(m2_after.covariance).eigenvalues().minCoeff() > 0.0);

    // 3. Updating tight node 1 from noisy node 2 (b >> a) must retain prior (non-inflating)
    const auto m1_before = sci.marginal(1);
    const auto retained = sci.applyLocalRangeUpdate(1, 2, d_pred + 0.5, r, 3.0);
    CHECK(retained.passed_gate);
    CHECK_FALSE(retained.applied);
    CHECK((sci.marginal(1).mean - m1_before.mean).norm() == 0.0);
    CHECK((sci.marginal(1).covariance - m1_before.covariance).norm() == 0.0);

    // 4. reconstructForAudit is strictly block-diagonal
    const auto snap = sci.reconstructForAudit();
    REQUIRE(snap.covariance.rows() == 8);
    REQUIRE(snap.covariance.cols() == 8);
    CHECK((snap.covariance.block<4, 4>(0, 4).norm() == 0.0));
    CHECK((snap.covariance.block<4, 4>(4, 0).norm() == 0.0));
    CHECK(((snap.covariance.block<4, 4>(0, 0) - sci.marginal(1).covariance).norm() < 1.0e-12));
    CHECK(((snap.covariance.block<4, 4>(4, 4) - sci.marginal(2).covariance).norm() < 1.0e-12));

    // 5. Determinant4D objective reduces 4D volume and remains strictly unidirectional & SPD
    gf::LocalSecondOrderSciEstimator sci_det({{1, m1, p1}, {2, m2, p2}}, beacons);
    const double det_before = sci_det.marginal(2).covariance.determinant();
    const auto acc_det = sci_det.applyLocalRangeUpdate(
        2, 1, d_pred + 2.0, r, 3.0, gf::SciObjective::Determinant4D);
    CHECK(acc_det.passed_gate);
    CHECK(acc_det.applied);
    CHECK((sci_det.marginal(1).mean - m1).norm() == 0.0);
    CHECK((sci_det.marginal(1).covariance - p1).norm() == 0.0);
    CHECK(sci_det.marginal(2).covariance.determinant() < det_before);
    CHECK(Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d>(
              sci_det.marginal(2).covariance).eigenvalues().minCoeff() > 0.0);

    // 6. Propagation and restart state round-trip
    sci.propagateLocal(1, Eigen::Vector2d(1.0, -0.5), 0.1, 0.0625);
    const auto rs = sci.restartState();
    gf::LocalSecondOrderSciEstimator sci2({{1, m1, p1}, {2, m2, p2}}, beacons);
    sci2.restoreRestartState(rs);
    CHECK(sci2.version() == sci.version());
    CHECK((sci2.marginal(1).mean - sci.marginal(1).mean).norm() == 0.0);
    CHECK((sci2.marginal(2).covariance - sci.marginal(2).covariance).norm() == 0.0);
}

TEST_CASE("GrandFinaleSwarmAdapter supports EstimatorMode::LocalSecondOrderSci with FullStateCheckpoint") {
    const std::vector<double> b3 = {0.0, 400.0, 800.0};
    const auto tri = gf::buildStaggeredTriangulation(b3, {{1, 2, 3, 4}, {}}, 240.0, 155.0, 100.0, 140.0, 60.0);

    for (bool dag_only : {true, false}) {
        gf::Task10p10Scenario scen;
        scen.id = dag_only ? "sci_adapter_dag" : "sci_adapter_all";
        scen.width_m = 1200.0;
        scen.height_m = 1200.0;
        scen.mobile_ids = tri.mobile_ids;
        for (gf::NodeId id : scen.mobile_ids) scen.mobile_positions.push_back(tri.positions.at(id));
        scen.fixed_positions = tri.beacons;
        scen.initial_topology = tri.initialTopologyEdges();

        json settings = gf::task10p10SwarmSettings(scen, gf::SolverProfile::OpenSource);
        settings["formation"]["bases-id"] = {{0, 1, 2}};
        settings["execute"]["time-total"] = 50.0;
        settings["execute"]["time-step"] = 0.1;

        gf::GrandFinaleSwarmAdapterConfig acfg;
        acfg.solver_profile = gf::SolverProfile::OpenSource;
        acfg.dt_s = 0.1;
        acfg.minimum_dwell_s = 0.1;
        acfg.acceleration_half_box = 4.0;
        acfg.collision_distance_m = 10.0;
        acfg.reference_distance_m = 850.0;
        acfg.add_reference_distance_m = 849.0;
        acfg.reference_uncertainty_m = 0.0;
        acfg.uncertainty_sigma = 3.0;
        acfg.uncertainty_scale_mode = gf::UncertaintyScaleMode::TraceRoot;
        acfg.axis_velocity_limit_mps = 25.0;
        acfg.axis_velocity_cbf_gain = 5.0;
        acfg.estimator_acceleration_variance = 0.25 * 0.25;
        acfg.initial_position_variance_m2 = 0.04;
        acfg.initial_velocity_variance_m2 = 0.01;
        acfg.maximum_range_aoi_s = 3.5;
        acfg.normalized_range_innovation_gate_sigma = 4.0;
        acfg.minimal_runtime_gating = true;
        acfg.tau_margin_gate_enabled = true;
        acfg.tau_analytic_first_order = true;
        acfg.cbf2026_uwb_channel.enabled = true;
        acfg.cbf2026_uwb_channel.d_r_m = 850.0;
        acfg.cbf2026_uwb_channel.sigma0_m = 0.5;
        acfg.cbf2026_uwb_channel.d_max_m = 1200.0;
        acfg.cbf2026_uwb_channel.link_seed = 20261123;
        acfg.estimator_mode = gf::EstimatorMode::LocalSecondOrderSci;
        acfg.sci_use_active_dag_only = dag_only;

        json s1_cfg = settings;
        json s2_cfg = settings;
        Swarm s1(s1_cfg);
        gf::GrandFinaleSwarmAdapter a1(
            s1, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
        REQUIRE(a1.initializeStageZero().initialized);

        std::map<gf::NodeId, Eigen::Vector2d> zero_u;
        for (gf::NodeId id : scen.mobile_ids) zero_u[id] = Eigen::Vector2d::Zero();
        for (int k = 0; k < 10; ++k) {
            const auto st = a1.stepWithNominal(zero_u);
            REQUIRE(st.advanced);
        }

        const auto snap = a1.runtimeSnapshot();
        CHECK((snap.estimate.covariance.block<4, 4>(0, 4).norm() == 0.0));
        CHECK((snap.estimate.covariance.block<4, 4>(8, 12).norm() == 0.0));

        const json ident = {{"test", "sci_ckpt"}, {"dag_only", dag_only}};
        const json saved = gf::FullStateCheckpoint::captureRouteB(s1, a1, ident);

        Swarm s2(s2_cfg);
        gf::GrandFinaleSwarmAdapter a2(
            s2, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
        gf::FullStateCheckpoint::restoreRouteB(s2, a2, saved, ident);
        CHECK(gf::FullStateCheckpoint::captureRouteB(s2, a2, ident).dump() == saved.dump());

        for (int k = 0; k < 5; ++k) {
            REQUIRE(a1.stepWithNominal(zero_u).advanced);
            REQUIRE(a2.stepWithNominal(zero_u).advanced);
        }
        CHECK(gf::FullStateCheckpoint::captureRouteB(s1, a1, ident).dump() ==
              gf::FullStateCheckpoint::captureRouteB(s2, a2, ident).dump());
    }
}

TEST_CASE("pilot_wide_4x4_16_k4 satisfies 1x16->4x4 K=4 transfer and exact 1.0 Ai reachability") {
    const auto spec = gf::buildUnifiedPilotScenarioSpec(
        "pilot_wide_4x4_16_k4", gf::StaggeredFormationGeom::ClassicA);
    CHECK(spec.trigger_mode == gf::UnifiedPilotTriggerMode::Regime2ImmediateT0);
    CHECK(spec.max_mission_s == doctest::Approx(1500.0));
    CHECK(spec.initial_tri.mobile_ids.size() == 16);
    CHECK(spec.target_tri.mobile_ids.size() == 16);
    CHECK(isStrictlyConvexCCW(spec.vertices));

    const double area_km2 = polygonAreaM2(spec.vertices) / 1.0e6;
    std::cout << "[Wide 4x4] polygon area_km2=" << area_km2 << std::endl;
    CHECK(area_km2 >= 8.2);
    CHECK(area_km2 <= 10.5);

    const auto shared = gf::maximalSharedPrefix(spec.initial_tri, spec.target_tri);
    CHECK(shared.size() == 4);

    const auto [moves, resolved] =
        gf::planDirectMatchedTransfer(spec.initial_tri, spec.target_tri, /*direct_corridor_port=*/true);
    CHECK(moves.size() == 12);
    CHECK(resolved.mobile_ids.size() == 16);

    const double src_f = gf::computeExactAiReachableFractionForSpec(
        spec, true, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    const double dst_f = gf::computeExactAiReachableFractionForSpec(
        spec, false, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    std::cout << "[Wide 4x4] src_reach=" << src_f << " dst_reach=" << dst_f << std::endl;
    CHECK(src_f == doctest::Approx(1.0).epsilon(1.0e-12));
    CHECK(dst_f == doctest::Approx(1.0).epsilon(1.0e-12));
}

TEST_CASE("pilot_wide_4x4_16_k4 closed-loop 1x16->4x4 reconfiguration completes with zero violations") {
    const auto spec = gf::buildUnifiedPilotScenarioSpec("pilot_wide_4x4_16_k4");
    const auto [moves, resolved] =
        gf::planDirectMatchedTransfer(spec.initial_tri, spec.target_tri, /*direct_corridor_port=*/true);

    gf::RouteBPipelinedConfig pcfg;
    pcfg.dt_s = 0.1;
    pcfg.v_cruise_mps = 25.0;
    pcfg.accel_mps2 = 2.8;
    pcfg.d_pipe_m = 60.0;
    pcfg.d_clear_m = 32.0;
    pcfg.t_settle_s = 1.0;
    pcfg.uwb_d_r_m = 850.0;
    pcfg.uwb_sigma0_m = 0.5;
    pcfg.uwb_d_max_m = 1200.0;
    pcfg.link_seed = 20261123;
    pcfg.fly_through_waypoints = true;
    pcfg.relaxed_same_dir_funnel = true;
    pcfg.collision_lambda1 = 0.2;
    pcfg.collision_lambda2 = 1.0;
    pcfg.max_sim_time_s = 900.0;

    const auto res = gf::runClosedLoopReconfiguration(spec.initial_tri, resolved, moves, pcfg);
    std::cout << "[Wide 4x4 Reconfig] ok=" << res.completed
              << " reason=" << res.reason
              << " makespan=" << res.makespan_s
              << " mbb=" << res.total_mbb_swaps
              << " col=" << res.audit.collision_violations
              << " ref=" << res.audit.reference_violations
              << " spd=" << res.audit.axis_speed_violations
              << " dag=" << res.dag_violations
              << " sp=" << res.static_parent_violations << std::endl;
    CHECK(res.completed);
    CHECK(res.final_topology_matched);
    CHECK(res.audit.collision_violations == 0);
    CHECK(res.audit.reference_violations == 0);
    CHECK(res.audit.axis_speed_violations == 0);
    CHECK(res.static_parent_violations == 0);
    CHECK(res.dag_violations == 0);
}

TEST_CASE("Unified pilot search and reconfig stall watchdogs terminate cleanly and retain audits") {
    gf::UnifiedPilotMissionConfig defaults;
    CHECK(defaults.search_stall_timeout_s == doctest::Approx(180.0));
    CHECK(defaults.reconfig_stall_timeout_s == doctest::Approx(180.0));

    // 1. Search-phase stall watchdog: 2-UAV pocket with unreachable search polygon -> delta C_cert == 0
    {
        gf::UnifiedPilotScenarioSpec spec;
        spec.name = "tdd_search_stall_watchdog";
        spec.description = "2-UAV unreachable polygon for search stall watchdog TDD";
        spec.trigger_mode = gf::UnifiedPilotTriggerMode::Regime2ImmediateT0;
        spec.causal_rate_window_s = 0.0;
        spec.max_mission_s = 12.0;
        spec.n_units_src = 1.0;
        spec.n_units_dst = 1.0;
        spec.vertices = {{2200.0, 2200.0}, {2600.0, 2200.0}, {2600.0, 2600.0}, {2200.0, 2600.0}};
        const std::vector<double> b2 = {0.0, 400.0};
        spec.initial_tri = gf::buildStaggeredTriangulation(b2, {{1, 2}}, 240.0, 155.0, 100.0, 140.0, 60.0);
        spec.target_tri = spec.initial_tri;
        spec.use_direct_matched = true;

        gf::UnifiedPilotMissionConfig mcfg;
        mcfg.scenario_name = spec.name;
        mcfg.channel_group = "nominal";
        mcfg.search_stall_timeout_s = 2.0;
        mcfg.reconfig_stall_timeout_s = 180.0;

        const auto res = gf::runUnifiedAiPilotMissionWithSpec(mcfg, spec);
        CHECK(res.stay.status_reason == "search_stalled_no_progress");
        CHECK(!res.stay.reached_t100);
        CHECK(res.stay.final_time_s == doctest::Approx(2.0).epsilon(0.05));
        CHECK(res.stay.audit.observation_count >= 19);
        CHECK(res.stay.audit.collision_violations == 0);
        CHECK(res.stay.audit.reference_violations == 0);
        // Switch arm also finishes empty reconfig at t=0 and hits the same search stall watchdog in Sweep
        CHECK(res.switch_arm.reconfig_completed);
        CHECK(res.switch_arm.status_reason == "search_stalled_no_progress");
        CHECK(res.switch_arm.final_time_s <= 3.0);
        CHECK(res.switch_arm.audit.observation_count >= 19);
    }

    // 2. Reconfig-phase stall watchdog: 2-UAV transfer with sub-leg stall timeout triggers reconfig_stalled_deadlock
    {
        gf::UnifiedPilotScenarioSpec spec;
        spec.name = "tdd_reconfig_stall_watchdog";
        spec.description = "2-UAV transfer for reconfig stall watchdog TDD";
        spec.trigger_mode = gf::UnifiedPilotTriggerMode::Regime2ImmediateT0;
        spec.causal_rate_window_s = 0.0;
        spec.max_mission_s = 15.0;
        spec.n_units_src = 1.0;
        spec.n_units_dst = 1.0;
        spec.vertices = {{-100.0, 150.0}, {900.0, 150.0}, {900.0, 650.0}, {-100.0, 650.0}};
        const std::vector<double> b3 = {0.0, 400.0, 800.0};
        spec.initial_tri = gf::buildStaggeredTriangulation(b3, {{1, 2}, {}}, 240.0, 155.0, 100.0, 140.0, 60.0);
        spec.target_tri = gf::buildStaggeredTriangulation(b3, {{}, {1, 2}}, 240.0, 155.0, 100.0, 140.0, 60.0);
        spec.use_direct_matched = true;

        gf::UnifiedPilotMissionConfig mcfg;
        mcfg.scenario_name = spec.name;
        mcfg.channel_group = "nominal";
        mcfg.skip_stay_arm = true;
        mcfg.search_stall_timeout_s = 180.0;
        mcfg.reconfig_stall_timeout_s = 0.6;

        const auto res = gf::runUnifiedAiPilotMissionWithSpec(mcfg, spec);
        CHECK(res.switch_arm.status_reason == "reconfig_stalled_deadlock");
        CHECK(!res.switch_arm.reconfig_completed);
        CHECK(res.switch_arm.final_time_s == doctest::Approx(0.6).epsilon(0.15));
        CHECK(res.switch_arm.audit.observation_count >= 5);
        CHECK(res.switch_arm.audit.collision_violations == 0);
        CHECK(res.switch_arm.audit.reference_violations == 0);
    }
}

TEST_CASE("Phase 2A: search-grid compaction caches unchanged counts and local aim window matches global") {
    gf::UnifiedPilotScenarioSpec spec;
    spec.name = "tdd_phase2a_grid_speedup";
    spec.trigger_mode = gf::UnifiedPilotTriggerMode::Regime2ImmediateT0;
    spec.max_mission_s = 10.0;
    spec.vertices = {{-100.0, 150.0}, {900.0, 150.0}, {900.0, 950.0}, {-100.0, 950.0}};
    const std::vector<double> b3 = {0.0, 400.0, 800.0};
    spec.initial_tri = gf::buildStaggeredTriangulation(b3, {{1, 2}, {}}, 240.0, 155.0, 100.0, 140.0, 60.0);
    spec.target_tri = spec.initial_tri;

    gf::UnifiedPilotMissionConfig mcfg;
    mcfg.scenario_name = spec.name;
    json settings;
    gf::GrandFinaleSwarmAdapterConfig acfg;
    gf::Task10p10Scenario scen;
    gf::unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, settings, acfg, scen);
    Swarm swarm(settings);
    gf::GrandFinaleSwarmAdapter adapter(
        swarm, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    REQUIRE(adapter.initializeStageZero().initialized);

    gf::UnifiedAiSearchPolicy policy(spec.initial_tri, gf::unified_pilot_detail::toSearchConfig(mcfg));
    // Run 15 ticks without stepping adapter (certified count stays constant after tick 0)
    const auto snap = adapter.runtimeSnapshot();
    for (std::size_t tick = 0; tick < 15; ++tick) {
        std::map<gf::NodeId, Eigen::Vector2d> nom;
        std::map<gf::NodeId, double> yaw;
        policy.computeCommands(swarm, adapter, snap.estimate, tick, nom, yaw);
    }
    CHECK(policy.compactionCount() == 1);
    CHECK(policy.aimWindowHitCount() >= 1);
}

TEST_CASE("Phase 2B: uniform parameter-free nominal rho_i governor and SB14 SCI det4d diagnostic") {
    // 1. Uniform constraint-consistent formula: max(min(2.0, max(0, v-rho)), v - rho - a_max*dt)
    CHECK(gf::computeEffectiveNominalSpeedCap(25.0, 0.0, 4.0, 0.1) == doctest::Approx(25.0));
    CHECK(gf::computeEffectiveNominalSpeedCap(25.0, 0.6, 4.0, 0.1) == doctest::Approx(24.0));
    CHECK(gf::computeEffectiveNominalSpeedCap(25.0, 3.0, 4.0, 0.1) == doctest::Approx(21.6));
    CHECK(gf::computeEffectiveNominalSpeedCap(25.0, 22.0, 4.0, 0.1) == doctest::Approx(2.6));
    CHECK(gf::computeEffectiveNominalSpeedCap(25.0, 23.0, 4.0, 0.1) == doctest::Approx(2.0));
    CHECK(gf::computeEffectiveNominalSpeedCap(25.0, 25.0, 4.0, 0.1) == doctest::Approx(0.0));

    // 2. Closed-loop SB14 14-hop reconfig under sci_det4d_all (aborted at t=77.3s before 2B)
    const auto spec = gf::buildUnifiedPilotScenarioSpec("pilot_small_belt_14_k7");
    const auto [moves, resolved] =
        gf::planDirectMatchedTransfer(spec.initial_tri, spec.target_tri, /*direct_corridor_port=*/true);

    gf::RouteBPipelinedConfig pcfg;
    pcfg.dt_s = 0.1;
    pcfg.v_cruise_mps = 25.0;
    pcfg.accel_mps2 = 2.8;
    pcfg.d_pipe_m = 60.0;
    pcfg.d_clear_m = 32.0;
    pcfg.t_settle_s = 1.0;
    pcfg.uwb_d_r_m = 850.0;
    pcfg.uwb_sigma0_m = 0.5;
    pcfg.uwb_d_max_m = 1200.0;
    pcfg.link_seed = 20261123;
    pcfg.fly_through_waypoints = true;
    pcfg.relaxed_same_dir_funnel = true;
    pcfg.collision_lambda1 = 0.2;
    pcfg.collision_lambda2 = 1.0;
    pcfg.estimator_mode = gf::EstimatorMode::LocalSecondOrderSci;
    pcfg.sci_use_active_dag_only = false;
    pcfg.sci_objective = gf::SciObjective::Determinant4D;
    pcfg.max_sim_time_s = 900.0;

    const auto res = gf::runClosedLoopReconfiguration(spec.initial_tri, resolved, moves, pcfg);
    std::cout << "[Phase 2B SB14 SCI det4d Reconfig] ok=" << res.completed
              << " reason=" << res.reason
              << " makespan=" << res.makespan_s
              << " mbb=" << res.total_mbb_swaps
              << " max_rho=" << res.audit.peak_velocity_scale_radius_mps
              << " col=" << res.audit.collision_violations
              << " ref=" << res.audit.reference_violations
              << " spd=" << res.audit.axis_speed_violations
              << " dag=" << res.dag_violations
              << " sp=" << res.static_parent_violations << std::endl;
    CHECK(res.completed);
    CHECK(res.final_topology_matched);
    CHECK(res.audit.collision_violations == 0);
    CHECK(res.audit.reference_violations == 0);
    CHECK(res.audit.axis_speed_violations == 0);
    CHECK(res.dag_violations == 0);
    CHECK(res.static_parent_violations == 0);
}

TEST_CASE("Phase 2C: unified pilot records per-UAV onboard timing and DEKF vs SCI comm contrast") {
    gf::UnifiedPilotScenarioSpec spec;
    spec.name = "tdd_phase2c_timing_comm";
    spec.trigger_mode = gf::UnifiedPilotTriggerMode::Regime2ImmediateT0;
    spec.max_mission_s = 3.0;
    spec.n_units_src = 1.0;
    spec.n_units_dst = 1.0;
    spec.vertices = {{-100.0, 150.0}, {1300.0, 150.0}, {1300.0, 1150.0}, {-100.0, 1150.0}};
    const std::vector<double> b4 = {0.0, 400.0, 800.0, 1200.0};
    spec.initial_tri = gf::buildStaggeredTriangulation(b4, {{}, {1, 2, 3, 4}, {}}, 240.0, 155.0, 100.0, 140.0, 60.0);
    spec.target_tri = spec.initial_tri;

    gf::UnifiedPilotMissionConfig mcfg_dekf;
    mcfg_dekf.scenario_name = spec.name;
    mcfg_dekf.channel_group = "nominal";
    mcfg_dekf.estimator_mode = gf::EstimatorMode::InterimMasterDekf;
    mcfg_dekf.skip_stay_arm = false;
    const auto r_dekf = gf::runUnifiedAiPilotMissionWithSpec(mcfg_dekf, spec);

    gf::UnifiedPilotMissionConfig mcfg_sci = mcfg_dekf;
    mcfg_sci.estimator_mode = gf::EstimatorMode::LocalSecondOrderSci;
    mcfg_sci.sci_use_active_dag_only = false;
    mcfg_sci.sci_objective = gf::SciObjective::Determinant4D;
    const auto r_sci = gf::runUnifiedAiPilotMissionWithSpec(mcfg_sci, spec);

    const auto& td = r_dekf.stay.onboard_timing_and_comm;
    const auto& ts = r_sci.stay.onboard_timing_and_comm;
    CHECK(td.mobile_count == 4);
    CHECK(ts.mobile_count == 4);
    CHECK(td.ticks >= 25);
    CHECK(ts.ticks >= 25);
    CHECK(td.observe_sector_per_uav_ms.mean_ms > 0.0);
    CHECK(td.guidance_yaw_per_uav_ms.mean_ms > 0.0);
    CHECK(td.estimator_step_total_ms.mean_ms > 0.0);
    CHECK(td.estimator_per_uav_ms.mean_ms == doctest::Approx(td.estimator_step_total_ms.mean_ms / 4.0).epsilon(1.0e-6));
    CHECK(td.hocbf_piqp_per_uav_ms.mean_ms > 0.0);
    CHECK(td.onboard_total_per_uav_ms.mean_ms > 0.0);
    CHECK(td.onboard_total_per_uav_ms.p95_ms <= td.onboard_total_per_uav_ms.p99_ms + 1.0e-9);
    CHECK(td.onboard_total_per_uav_ms.p99_ms <= td.onboard_total_per_uav_ms.max_ms + 1.0e-9);
    CHECK(td.sim_tick_wall_ms.mean_ms > 0.0);

    CHECK(ts.estimator_mode == "local_second_order_sci");
    CHECK(td.estimator_mode == "dekf");
    CHECK(ts.packets_per_uav_per_tick == doctest::Approx(1.0));
    CHECK(ts.bytes_per_uav_per_s == doctest::Approx(640.0));
    CHECK(ts.packets_per_tick < td.packets_per_tick);
    CHECK(ts.bytes_per_s < td.bytes_per_s);
}

TEST_CASE("Phase 2D: skip_legacy_swarm_ground_truth_grid is opt-in and bit-exact on unified pilot") {
    gf::GrandFinaleSwarmAdapterConfig def_acfg;
    CHECK(!def_acfg.skip_legacy_swarm_ground_truth_grid);
    gf::UnifiedPilotMissionConfig def_mcfg;
    CHECK(def_mcfg.skip_legacy_swarm_ground_truth_grid);

    gf::UnifiedPilotScenarioSpec spec;
    spec.name = "tdd_phase2d_legacy_grid_skip";
    spec.trigger_mode = gf::UnifiedPilotTriggerMode::Regime2ImmediateT0;
    spec.max_mission_s = 10.0;
    spec.n_units_src = 1.0;
    spec.n_units_dst = 1.0;
    spec.vertices = {{-100.0, 150.0}, {1300.0, 150.0}, {1300.0, 1150.0}, {-100.0, 1150.0}};
    const std::vector<double> b4 = {0.0, 400.0, 800.0, 1200.0};
    spec.initial_tri = gf::buildStaggeredTriangulation(b4, {{}, {1, 2, 3, 4}, {}}, 240.0, 155.0, 100.0, 140.0, 60.0);
    spec.target_tri = spec.initial_tri;

    gf::UnifiedPilotMissionConfig cfg_base;
    cfg_base.scenario_name = spec.name;
    cfg_base.channel_group = "nominal";
    cfg_base.skip_legacy_swarm_ground_truth_grid = false;
    const auto r_base = gf::runUnifiedAiPilotMissionWithSpec(cfg_base, spec);

    gf::UnifiedPilotMissionConfig cfg_fast = cfg_base;
    cfg_fast.skip_legacy_swarm_ground_truth_grid = true;
    const auto r_fast = gf::runUnifiedAiPilotMissionWithSpec(cfg_fast, spec);

    CHECK(r_base.checkpoint_byte_identical);
    CHECK(r_fast.checkpoint_byte_identical);
    CHECK(r_fast.stay.final_certified_coverage == r_base.stay.final_certified_coverage);
    CHECK(r_fast.stay.final_truth_coverage == r_base.stay.final_truth_coverage);
    CHECK(r_fast.stay.t95_certified_s == r_base.stay.t95_certified_s);
    CHECK(r_fast.stay.t100_certified_s == r_base.stay.t100_certified_s);
    CHECK(r_fast.stay.audit.min_inter_node_distance_m == r_base.stay.audit.min_inter_node_distance_m);
    CHECK(r_fast.stay.audit.max_active_reference_distance_m == r_base.stay.audit.max_active_reference_distance_m);
    CHECK(r_fast.stay.audit.position_rmse_m == r_base.stay.audit.position_rmse_m);
    CHECK(r_fast.stay.audit.overall_envelope_coverage == r_base.stay.audit.overall_envelope_coverage);
    CHECK(r_fast.switch_arm.final_certified_coverage == r_base.switch_arm.final_certified_coverage);
    CHECK(r_fast.switch_arm.final_truth_coverage == r_base.switch_arm.final_truth_coverage);
    CHECK(r_fast.switch_arm.audit.position_rmse_m == r_base.switch_arm.audit.position_rmse_m);
    CHECK(r_fast.switch_arm.audit.overall_envelope_coverage == r_base.switch_arm.audit.overall_envelope_coverage);

    const double base_ms = r_base.stay.onboard_timing_and_comm.sim_tick_wall_ms.mean_ms;
    const double fast_ms = r_fast.stay.onboard_timing_and_comm.sim_tick_wall_ms.mean_ms;
    std::cout << "[Phase 2D Bit-Exact] sim_tick base=" << base_ms << "ms fast=" << fast_ms
              << "ms speedup=" << (base_ms / std::max(1e-6, fast_ms)) << "x\n";
    CHECK(fast_ms < 0.5 * base_ms);
}

TEST_CASE("Phase 3A: pilot_parallel_2x12_to_6x4 satisfies N=24 K=8 transfer and exact 1.0 reachability") {
    const auto spec = gf::buildUnifiedPilotScenarioSpec(
        "pilot_parallel_2x12_to_6x4", gf::StaggeredFormationGeom::ClassicA);
    CHECK(spec.trigger_mode == gf::UnifiedPilotTriggerMode::Regime2ImmediateT0);
    CHECK(spec.required_passes == 1);
    CHECK(spec.initial_tri.mobile_ids.size() == 24);
    CHECK(spec.target_tri.mobile_ids.size() == 24);
    CHECK(spec.initial_tri.beacon_ids.size() == 17);
    CHECK(isStrictlyConvexCCW(spec.vertices));

    const double area_km2 = polygonAreaM2(spec.vertices) / 1.0e6;
    std::cout << "[Parallel 2x12->6x4] polygon area_km2=" << area_km2 << std::endl;
    CHECK(area_km2 >= 9.9);
    CHECK(area_km2 <= 10.2);

    const auto shared = gf::maximalSharedPrefix(spec.initial_tri, spec.target_tri);
    CHECK(shared.size() == 8);

    const auto [moves, resolved] =
        gf::planDirectMatchedTransfer(spec.initial_tri, spec.target_tri, /*direct_corridor_port=*/true);
    CHECK(moves.size() == 16);
    CHECK(resolved.mobile_ids.size() == 24);

    const double src_f = gf::computeExactAiReachableFractionForSpec(
        spec, true, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    const double dst_f = gf::computeExactAiReachableFractionForSpec(
        spec, false, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    std::cout << "[Parallel 2x12->6x4] src_reach=" << src_f << " dst_reach=" << dst_f << std::endl;
    CHECK(src_f == doctest::Approx(1.0).epsilon(1.0e-12));
    CHECK(dst_f == doctest::Approx(1.0).epsilon(1.0e-12));
}

TEST_CASE("Phase 3A: multi-pass persistent patrol required_passes=2 completes 2 continuous passes with 0 violations") {
    gf::UnifiedPilotScenarioSpec spec;
    spec.name = "tdd_phase3a_multipass";
    spec.trigger_mode = gf::UnifiedPilotTriggerMode::Regime2ImmediateT0;
    spec.max_mission_s = 120.0;
    spec.required_passes = 2;
    spec.n_units_src = 1.0;
    spec.n_units_dst = 1.0;
    spec.vertices = {{0.0, 160.0}, {800.0, 160.0}, {800.0, 660.0}, {0.0, 660.0}};
    const std::vector<double> b3 = {0.0, 400.0, 800.0};
    spec.initial_tri = gf::buildStaggeredTriangulation(b3, {{1, 2, 3, 4}, {}}, 240.0, 155.0, 100.0, 140.0, 60.0);
    spec.target_tri = spec.initial_tri;

    gf::UnifiedPilotMissionConfig mcfg;
    mcfg.scenario_name = spec.name;
    mcfg.channel_group = "nominal";
    mcfg.required_passes = 2;
    const auto res = gf::runUnifiedAiPilotMissionWithSpec(mcfg, spec);

    CHECK(res.checkpoint_byte_identical);
    CHECK(res.stay.reached_t100);
    CHECK(res.stay.status_reason == "reached_t100");
    CHECK(res.stay.required_passes == 2);
    CHECK(res.stay.completed_passes == 2);
    REQUIRE(res.stay.pass_completion_times_s.size() == 2);
    CHECK(res.stay.pass_completion_times_s[0] > 0.0);
    CHECK(res.stay.pass_completion_times_s[1] > res.stay.pass_completion_times_s[0]);
    CHECK(res.stay.t100_certified_s.value_or(-1.0) == doctest::Approx(res.stay.pass_completion_times_s[1]));
    CHECK(res.stay.effective_certified_coverage == doctest::Approx(1.0));
    CHECK(res.stay.false_certified_count == 0);
    CHECK(res.stay.certified_subset_of_truth);
    CHECK(res.stay.audit.collision_violations == 0);
    CHECK(res.stay.audit.reference_violations == 0);
    CHECK(res.stay.audit.axis_speed_violations == 0);

    CHECK(res.switch_arm.reached_t100);
    CHECK(res.switch_arm.completed_passes == 2);
    REQUIRE(res.switch_arm.pass_completion_times_s.size() == 2);
    CHECK(res.switch_arm.pass_completion_times_s[1] > res.switch_arm.pass_completion_times_s[0]);
    CHECK(res.switch_arm.audit.collision_violations == 0);
    CHECK(res.switch_arm.audit.reference_violations == 0);
}

TEST_CASE("Phase 3B: parameter-free inter-unit nominal clearance holds under DEKF and SCI covariances") {
    const auto spec = gf::buildUnifiedPilotScenarioSpec("pilot_parallel_2x12_to_6x4");
    gf::UnifiedPilotMissionConfig mcfg;
    mcfg.scenario_name = spec.name;
    mcfg.channel_group = "nominal";

    json settings;
    gf::GrandFinaleSwarmAdapterConfig acfg;
    gf::Task10p10Scenario scen;
    gf::unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, settings, acfg, scen);
    Swarm swarm(settings);
    gf::GrandFinaleSwarmAdapter adapter(
        swarm, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    REQUIRE(adapter.initializeStageZero().initialized);

    auto scfg = gf::unified_pilot_detail::toSearchConfig(mcfg);
    CHECK(scfg.d_pipe_m == doctest::Approx(60.0));
    CHECK(scfg.collision_lambda1 == doctest::Approx(0.2));

    for (const bool high_sci_cov : {false, true}) {
        gf::UnifiedAiSearchPolicy policy(spec.initial_tri, scfg);
        REQUIRE(policy.units().size() == 2);

        // Synthetic covariance snapshot: DEKF-scale vs SCI-scale uncertainty tubes
        auto snap = adapter.runtimeSnapshot();
        const double p_var = high_sci_cov ? 16.0 : 0.64;
        const double v_var = high_sci_cov ? 0.64 : 0.04;
        snap.estimate.covariance.setZero();
        for (std::size_t i = 0; i < snap.estimate.mobile_ids.size(); ++i) {
            const Eigen::Index b = 4 * static_cast<Eigen::Index>(i);
            snap.estimate.covariance(b + 0, b + 0) = p_var;
            snap.estimate.covariance(b + 1, b + 1) = p_var;
            snap.estimate.covariance(b + 2, b + 2) = v_var;
            snap.estimate.covariance(b + 3, b + 3) = v_var;
        }

        // Drive both 12-hop units aggressively toward the shared midline for 400 ticks
        double worst_margin = std::numeric_limits<double>::infinity();
        for (std::size_t tick = 0; tick < 400; ++tick) {
            std::map<gf::NodeId, Eigen::Vector2d> nom;
            std::map<gf::NodeId, double> yaw;
            policy.computeCommands(swarm, adapter, snap.estimate, tick, nom, yaw);

            const auto& gs = policy.currentVirtualTargets();
            REQUIRE(gs.size() == 2);
            const auto q0 = policy.units()[0].liftMembers(gs[0]);
            const auto q1 = policy.units()[1].liftMembers(gs[1]);
            for (gf::NodeId i : policy.units()[0].members) {
                const double ei = gf::detail::positionScaleRadius(
                    snap.estimate, i, 3.0, gf::UncertaintyScaleMode::TraceRoot);
                const double ri = gf::detail::velocityScaleRadius(
                    snap.estimate, i, 3.0, gf::UncertaintyScaleMode::TraceRoot);
                for (gf::NodeId j : policy.units()[1].members) {
                    const double ej = gf::detail::positionScaleRadius(
                        snap.estimate, j, 3.0, gf::UncertaintyScaleMode::TraceRoot);
                    const double rj = gf::detail::velocityScaleRadius(
                        snap.estimate, j, 3.0, gf::UncertaintyScaleMode::TraceRoot);
                    const double d_clr = scfg.d_pipe_m + (ei + ej) + (ri + rj) / scfg.collision_lambda1;
                    worst_margin = std::min(worst_margin, (q0.at(i) - q1.at(j)).norm() - d_clr);
                }
            }
            // Advance estimated positions smoothly along lifted targets so units try to converge
            for (std::size_t ui = 0; ui < 2; ++ui) {
                const auto& qu = (ui == 0) ? q0 : q1;
                for (gf::NodeId id : policy.units()[ui].members) {
                    const auto it = std::find(
                        snap.estimate.mobile_ids.begin(), snap.estimate.mobile_ids.end(), id);
                    const Eigen::Index idx = static_cast<Eigen::Index>(
                        std::distance(snap.estimate.mobile_ids.begin(), it));
                    const Eigen::Vector2d cur = snap.estimate.mean.segment<2>(4 * idx);
                    snap.estimate.mean.segment<2>(4 * idx) = cur + 0.25 * (qu.at(id) - cur);
                }
            }
        }
        CHECK(worst_margin >= -1.0e-3);
    }
}

TEST_CASE("Phase 3B: parallel 2x12 Stay under Local 4D SCI advances smoothly past v1 t=100.5s collision window") {
    auto spec = gf::buildUnifiedPilotScenarioSpec("pilot_parallel_2x12_to_6x4");
    spec.max_mission_s = 130.0;
    gf::UnifiedPilotMissionConfig mcfg;
    mcfg.scenario_name = spec.name;
    mcfg.channel_group = "nominal";
    mcfg.estimator_mode = gf::EstimatorMode::LocalSecondOrderSci;
    mcfg.sci_use_active_dag_only = false;
    mcfg.sci_objective = gf::SciObjective::Determinant4D;

    json settings;
    gf::GrandFinaleSwarmAdapterConfig acfg;
    gf::Task10p10Scenario scen;
    gf::unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, settings, acfg, scen);
    Swarm swarm(settings);
    gf::GrandFinaleSwarmAdapter adapter(
        swarm, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    REQUIRE(adapter.initializeStageZero().initialized);

    gf::RouteBClosedLoopAuditor auditor(
        scen.mobile_ids, scen.fixed_positions, mcfg.d_safe_m, mcfg.d_dep_m, mcfg.v_axis_mps,
        3.0, gf::UncertaintyScaleMode::TraceRoot, mcfg.dt_s);
    gf::UnifiedAiSearchPolicy policy(spec.initial_tri, gf::unified_pilot_detail::toSearchConfig(mcfg));

    bool all_advanced = true;
    double stop_t_s = 0.0;
    double cov_at_100s = 0.0;
    std::string fail_reason;
    for (std::size_t tick = 0; tick < 1600; ++tick) {
        const auto snap = adapter.runtimeSnapshot();
        std::map<gf::NodeId, Eigen::Vector2d> nom;
        std::map<gf::NodeId, double> yaw;
        policy.computeCommands(swarm, adapter, snap.estimate, tick, nom, yaw);
        const auto st = adapter.stepWithNominalAndYawRates(nom, yaw);
        stop_t_s = static_cast<double>(tick + 1) * mcfg.dt_s;
        if (!st.advanced) {
            all_advanced = false;
            fail_reason = gf::unified_pilot_detail::formatStepAbortDiagnostic(st, swarm, spec.initial_tri);
            break;
        }
        auditor.observe(swarm, adapter.runtimeSnapshot());
        if (tick == 999) {
            cov_at_100s = adapter.coverage().certifiedFraction();
        }
    }
    const auto au = auditor.summarize();
    const double cov_end = adapter.coverage().certifiedFraction();
    std::cout << "[Phase 3B 2x12 SCI 160s] ok=" << all_advanced
              << " t=" << stop_t_s
              << " cov100=" << cov_at_100s
              << " cov160=" << cov_end
              << " col/ref/spd=" << au.collision_violations << "/"
              << au.reference_violations << "/"
              << au.axis_speed_violations
              << " reason=" << fail_reason << std::endl;
    CHECK(all_advanced);
    CHECK(stop_t_s >= 159.9);
    CHECK(cov_end > cov_at_100s + 0.005);
    CHECK(cov_end > 0.54);
    CHECK(au.collision_violations == 0);
    CHECK(au.reference_violations == 0);
    CHECK(au.axis_speed_violations == 0);
    CHECK(adapter.coverage().falseCertifiedCount() == 0);
}

TEST_CASE("Phase 3C: preinitializing search grid before timed loop is bit-exact and removes t=0 guidance spike") {
    auto spec = gf::buildUnifiedPilotScenarioSpec("pilot_small_belt_14_k7");
    gf::UnifiedPilotMissionConfig mcfg;
    mcfg.scenario_name = spec.name;
    mcfg.channel_group = "nominal";
    mcfg.estimator_mode = gf::EstimatorMode::LocalSecondOrderSci;
    mcfg.sci_use_active_dag_only = false;
    mcfg.sci_objective = gf::SciObjective::Determinant4D;

    // 1. Direct bit-exactness + tick=0 latency check between lazy vs preinitialized policy
    json settings_a, settings_b;
    gf::GrandFinaleSwarmAdapterConfig acfg_a, acfg_b;
    gf::Task10p10Scenario scen_a, scen_b;
    gf::unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, settings_a, acfg_a, scen_a);
    gf::unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, settings_b, acfg_b, scen_b);
    Swarm swarm_a(settings_a), swarm_b(settings_b);
    gf::GrandFinaleSwarmAdapter adapter_a(
        swarm_a, scen_a.mobile_ids, scen_a.fixed_positions, scen_a.initial_topology, acfg_a);
    gf::GrandFinaleSwarmAdapter adapter_b(
        swarm_b, scen_b.mobile_ids, scen_b.fixed_positions, scen_b.initial_topology, acfg_b);
    REQUIRE(adapter_a.initializeStageZero().initialized);
    REQUIRE(adapter_b.initializeStageZero().initialized);

    const auto scfg = gf::unified_pilot_detail::toSearchConfig(mcfg);
    gf::UnifiedAiSearchPolicy lazy_policy(spec.initial_tri, scfg);
    gf::UnifiedAiSearchPolicy pre_policy(spec.initial_tri, scfg);
    CHECK(!lazy_policy.isGridInitialized());
    CHECK(!pre_policy.isGridInitialized());
    pre_policy.preinitializeGrid(adapter_b.coverage().certifiedGrid());
    CHECK(pre_policy.isGridInitialized());

    double lazy_tick0_per_uav_ms = 0.0;
    double pre_tick0_per_uav_ms = 0.0;
    const double inv_n = 1.0 / static_cast<double>(scen_a.mobile_ids.size());
    for (std::size_t tick = 0; tick < 20; ++tick) {
        const auto snap_a = adapter_a.runtimeSnapshot();
        const auto snap_b = adapter_b.runtimeSnapshot();
        std::map<gf::NodeId, Eigen::Vector2d> nom_a, nom_b;
        std::map<gf::NodeId, double> yaw_a, yaw_b;

        const auto ta0 = std::chrono::steady_clock::now();
        lazy_policy.computeCommands(swarm_a, adapter_a, snap_a.estimate, tick, nom_a, yaw_a);
        const double dt_a_ms = 1.0e3 * std::chrono::duration<double>(
            std::chrono::steady_clock::now() - ta0).count() * inv_n;

        const auto tb0 = std::chrono::steady_clock::now();
        pre_policy.computeCommands(swarm_b, adapter_b, snap_b.estimate, tick, nom_b, yaw_b);
        const double dt_b_ms = 1.0e3 * std::chrono::duration<double>(
            std::chrono::steady_clock::now() - tb0).count() * inv_n;

        if (tick == 0) {
            lazy_tick0_per_uav_ms = dt_a_ms;
            pre_tick0_per_uav_ms = dt_b_ms;
        }
        REQUIRE(nom_a.size() == nom_b.size());
        REQUIRE(yaw_a.size() == yaw_b.size());
        for (gf::NodeId id : scen_a.mobile_ids) {
            CHECK(nom_a.at(id).x() == nom_b.at(id).x());
            CHECK(nom_a.at(id).y() == nom_b.at(id).y());
            CHECK(yaw_a.at(id) == yaw_b.at(id));
        }
        const auto st_a = adapter_a.stepWithNominalAndYawRates(nom_a, yaw_a);
        const auto st_b = adapter_b.stepWithNominalAndYawRates(nom_b, yaw_b);
        REQUIRE(st_a.advanced);
        REQUIRE(st_b.advanced);
    }
    CHECK(adapter_a.coverage().certifiedCoveredCount() == adapter_b.coverage().certifiedCoveredCount());
    CHECK(adapter_a.coverage().truthCoveredCount() == adapter_b.coverage().truthCoveredCount());
    std::cout << "[Phase 3C Preinit] tick0 per-UAV lazy=" << lazy_tick0_per_uav_ms
              << "ms pre=" << pre_tick0_per_uav_ms << "ms\n";
    CHECK(pre_tick0_per_uav_ms < 0.25 * lazy_tick0_per_uav_ms);
    CHECK(pre_tick0_per_uav_ms < 0.5);

    // 2. End-to-end UnifiedAiPilot check: both Stay (t=0) and post-reconfig Sweep exclude lazy grid init
    spec.max_mission_s = 5.0;
    spec.target_tri = spec.initial_tri;
    const auto res = gf::runUnifiedAiPilotMissionWithSpec(mcfg, spec);
    std::cout << "[Phase 3C Pilot 5s] stay guid_max="
              << res.stay.onboard_timing_and_comm.guidance_yaw_per_uav_ms.max_ms
              << "ms switch guid_max="
              << res.switch_arm.onboard_timing_and_comm.guidance_yaw_per_uav_ms.max_ms << "ms\n";
    CHECK(res.stay.onboard_timing_and_comm.guidance_yaw_per_uav_ms.max_ms < 1.0);
    CHECK(res.switch_arm.onboard_timing_and_comm.guidance_yaw_per_uav_ms.max_ms < 1.0);
}
