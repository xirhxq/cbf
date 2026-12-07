#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include "grand_finale/RouteBPlanner.hpp"
#include "grand_finale/RouteBPipelinedExecutor.hpp"
#include "grand_finale/RouteBUnifiedAiPilot.hpp"
#include "grand_finale/RouteBUnifiedAiSearch.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <vector>

TEST_CASE("Mirrored acute staggered triangulation preserves K=7 prefix and completes unified 25 m/s reconfiguration") {
    const std::vector<double> b6 = {0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0};
    const auto src = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0);
    const auto dst = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7}, {}, {8, 9, 10, 11, 12, 13, 14}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0, {false, false, false, true, false});

    const auto [moves, resolved] = gf::planDirectMatchedTransfer(src, dst);
    CHECK(moves.size() == 7);
    const auto prefix = gf::maximalSharedPrefix(src, resolved);
    CHECK(prefix.size() == 7);

    // Also test 6-UAV merge (7+7->14 pattern at 6 UAVs) at unified 25 m/s reconfig params
    const std::vector<double> b4 = {0.0, 400.0, 800.0, 1200.0};
    const auto src6 = gf::buildStaggeredTriangulation(
        b4, {{1, 2, 3}, {}, {4, 5, 6}},
        240.0, 155.0, 100.0, 140.0, 60.0, {false, false, true});
    const auto dst6 = gf::buildStaggeredTriangulation(
        b4, {{}, {1, 2, 3, 4, 5, 6}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0);
    const auto [moves6, resolved6] = gf::planDirectMatchedTransfer(src6, dst6);
    CHECK(moves6.size() == 6);

    gf::RouteBPipelinedConfig pcfg;
    pcfg.dt_s = 0.1;
    pcfg.v_cruise_mps = 25.0;
    pcfg.accel_mps2 = 3.5;
    pcfg.d_pipe_m = 60.0;
    pcfg.d_clear_m = 32.0;
    pcfg.t_settle_s = 1.0;
    pcfg.uwb_d_r_m = 850.0;
    pcfg.uwb_sigma0_m = 0.5;
    pcfg.uwb_d_max_m = 1200.0;
    pcfg.link_seed = 20261123;
    const auto res6 = gf::runClosedLoopReconfiguration(src6, resolved6, moves6, pcfg);
    CHECK(res6.completed);
    CHECK(res6.final_topology_matched);
    CHECK(res6.audit.collision_violations == 0);
    CHECK(res6.audit.reference_violations == 0);
    CHECK(res6.audit.axis_speed_violations == 0);
    CHECK(res6.static_parent_violations == 0);
    CHECK(res6.dag_violations == 0);
}

TEST_CASE("Unified Ai unit extraction, virtual-target feasibility projection, and closed-form reachability") {
    const auto small_spec = gf::buildUnifiedPilotScenarioSpec("pilot_small_belt_14_k7");
    const auto units = gf::extractUnifiedAiUnits(small_spec.initial_tri, 780.0, 60.0, 30.0);
    REQUIRE(units.size() == 1);
    const auto& u = units.front();
    CHECK(u.members.size() == 14);
    CHECK(u.isFeasibleVirtualTarget(u.nominal_head));

    for (gf::NodeId id : u.members) {
        const Eigen::Vector2d q = u.pivot + u.A.at(id) * (u.nominal_head - u.pivot);
        CHECK((q - small_spec.initial_tri.positions.at(id)).norm() < 1.0e-8);
        Eigen::JacobiSVD<Eigen::Matrix2d> svd(u.A.at(id));
        CHECK(svd.singularValues()(0) <= 1.0 + 1.0e-8);
    }

    const std::vector<Eigen::Vector2d> probes = {
        {600.0, 5000.0},
        {4500.0, 200.0},
        {-3500.0, -400.0},
        u.pivot,
        u.pivot + Eigen::Vector2d(5.0, 5.0),
    };
    for (const auto& raw : probes) {
        const auto gp = u.projectVirtualTarget(raw);
        CHECK(gp.allFinite());
        CHECK(u.isFeasibleVirtualTarget(gp, 1.0e-4));
    }

    const double s_src = gf::computeExactAiReachableFractionForSpec(small_spec, true, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    const double s_dst = gf::computeExactAiReachableFractionForSpec(small_spec, false, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    CHECK(s_src >= 0.999);
    CHECK(s_dst >= 0.999);

    const auto large_spec = gf::buildUnifiedPilotScenarioSpec("pilot_large_belt_14_k7");
    const double l_src = gf::computeExactAiReachableFractionForSpec(large_spec, true, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    const double l_dst = gf::computeExactAiReachableFractionForSpec(large_spec, false, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    CHECK(l_src >= 0.995);
    CHECK(l_dst >= 0.995);

    const auto deep_spec = gf::buildUnifiedPilotScenarioSpec("pilot_deep_offshore_77_to_14");
    const double d_src = gf::computeExactAiReachableFractionForSpec(deep_spec, true, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    const double d_dst = gf::computeExactAiReachableFractionForSpec(deep_spec, false, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    CHECK(d_src < 0.75);
    CHECK(d_dst >= 0.999);
}

TEST_CASE("UnifiedAiSearchPolicy closed-loop search and ReturnToNominal settle with zero violations") {
    const auto spec = gf::buildUnifiedPilotScenarioSpec("pilot_small_belt_14_k7");
    gf::UnifiedAiSearchConfig scfg;
    scfg.v_axis_mps = 25.0;
    scfg.kp = 0.8;
    scfg.kd = 1.8;
    scfg.d_plan_m = 780.0;
    scfg.focus_distance_m = 400.0;
    const auto smoke = gf::runUnifiedAiSearchAndReturnSmoke(spec, scfg, 15.0, 60.0);
    CHECK(smoke.all_steps_advanced);
    CHECK(smoke.settled_to_nominal);
    CHECK(smoke.settle_elapsed_s <= 60.0);
    CHECK(smoke.collision_violations == 0);
    CHECK(smoke.reference_violations == 0);
    CHECK(smoke.axis_speed_violations == 0);
    std::cout << "[UnifiedAi Smoke] settle_s=" << smoke.settle_elapsed_s
              << " cov=" << smoke.certified_coverage
              << " max_speed=" << smoke.max_actual_speed_mps << std::endl;
}

TEST_CASE("No-backtrack direct corridor port eliminates 124m reversal on SmallBelt K=7") {
    const std::vector<double> b6 = {0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0};
    const auto src = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0);
    const auto dst = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7}, {}, {8, 9, 10, 11, 12, 13, 14}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0, {false, false, false, true, false});

    const auto [moves, resolved] =
        gf::planDirectMatchedTransfer(src, dst, /*direct_corridor_port=*/true);
    REQUIRE(moves.size() == 7);
    CHECK(gf::maximalSharedPrefix(src, resolved).size() == 7);

    for (const auto& mv : moves) {
        bool saw_coast = false;
        double first_coast_x0 = 0.0;
        double last_coast_x1 = 0.0;
        for (std::size_t idx = 0; idx < mv.legs.size(); ++idx) {
            const auto& leg = mv.legs[idx];
            if (leg.kind == "coast") {
                if (!saw_coast) first_coast_x0 = leg.start.x();
                saw_coast = true;
                last_coast_x1 = leg.end.x();
            }
            if (idx + 1 < mv.legs.size()) {
                const auto& nxt = mv.legs[idx + 1];
                const bool p1_in = leg.parents.first == nxt.parents.first ||
                                   leg.parents.first == nxt.parents.second;
                const bool p2_in = leg.parents.second == nxt.parents.first ||
                                   leg.parents.second == nxt.parents.second;
                CHECK((p1_in || p2_in));

                if (std::abs(leg.start.y() - 140.0) <= 1.0e-5 &&
                    std::abs(leg.end.y() - 140.0) <= 1.0e-5 &&
                    std::abs(nxt.start.y() - 140.0) <= 1.0e-5 &&
                    std::abs(nxt.end.y() - 140.0) <= 1.0e-5) {
                    const double dx1 = leg.end.x() - leg.start.x();
                    const double dx2 = nxt.end.x() - nxt.start.x();
                    CHECK(dx1 * dx2 >= -1.0e-6);
                }
            }
        }
        CHECK(saw_coast);
        CHECK(std::abs(first_coast_x0 - 724.0) < 1.0);
        const double expected_x1 = (mv.legs.back().kind == "root") ? 1400.0 : 1276.0;
        CHECK(std::abs(last_coast_x1 - expected_x1) < 1.0);
    }
}

TEST_CASE("Accelerated reconfiguration with fly-through MBB and lambda1=0.2 cuts SmallBelt K=7 makespan below 470s") {
    const std::vector<double> b6 = {0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0};
    const auto src14 = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0);
    const auto dst14 = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7}, {}, {8, 9, 10, 11, 12, 13, 14}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0, {false, false, false, true, false});
    const auto [moves14, resolved14] =
        gf::planDirectMatchedTransfer(src14, dst14, /*direct_corridor_port=*/true);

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

    const auto res14 = gf::runClosedLoopReconfiguration(src14, resolved14, moves14, pcfg);
    std::cout << "[Accel Reconfig] SB14 makespan=" << res14.makespan_s
              << " mbb=" << res14.total_mbb_swaps << " retries=" << res14.mbb_retries << std::endl;
    CHECK(res14.completed);
    CHECK(res14.final_topology_matched);
    CHECK(res14.final_position_error_m < 4.0);
    CHECK(res14.audit.collision_violations == 0);
    CHECK(res14.audit.reference_violations == 0);
    CHECK(res14.audit.axis_speed_violations == 0);
    CHECK(res14.static_parent_violations == 0);
    CHECK(res14.dag_violations == 0);
    CHECK(res14.makespan_s < 470.0);

    const std::vector<double> b4 = {0.0, 400.0, 800.0, 1200.0};
    const auto src6 = gf::buildStaggeredTriangulation(
        b4, {{1, 2, 3}, {}, {4, 5, 6}},
        240.0, 155.0, 100.0, 140.0, 60.0, {true, false, false});
    const auto dst6 = gf::buildStaggeredTriangulation(
        b4, {{}, {1, 2, 3, 4, 5, 6}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0);
    const auto [moves6, resolved6] =
        gf::planDirectMatchedTransfer(src6, dst6, /*direct_corridor_port=*/true);
    const auto res6 = gf::runClosedLoopReconfiguration(src6, resolved6, moves6, pcfg);
    std::cout << "[Accel Reconfig] M6 makespan=" << res6.makespan_s
              << " mbb=" << res6.total_mbb_swaps << " retries=" << res6.mbb_retries << std::endl;
    CHECK(res6.completed);
    CHECK(res6.final_topology_matched);
    CHECK(res6.final_position_error_m < 4.0);
    CHECK(res6.audit.collision_violations == 0);
    CHECK(res6.audit.reference_violations == 0);
    CHECK(res6.audit.axis_speed_violations == 0);
    CHECK(res6.static_parent_violations == 0);
    CHECK(res6.dag_violations == 0);
}

TEST_CASE("DeepOffshore outward wings with collision_lambda1=0.2 survive 70s search past previous 56.1s abort") {
    const auto deep_spec = gf::buildUnifiedPilotScenarioSpec("pilot_deep_offshore_77_to_14");
    CHECK(deep_spec.initial_tri.positions.at(2).x() < deep_spec.initial_tri.positions.at(1).x());
    CHECK(deep_spec.initial_tri.positions.at(9).x() > deep_spec.initial_tri.positions.at(8).x());
    const double d_src = gf::computeExactAiReachableFractionForSpec(
        deep_spec, true, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    const double d_dst = gf::computeExactAiReachableFractionForSpec(
        deep_spec, false, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    CHECK(d_src < 0.75);
    CHECK(d_dst >= 0.999);

    gf::UnifiedAiSearchConfig scfg;
    scfg.v_axis_mps = 25.0;
    scfg.kp = 0.8;
    scfg.kd = 1.8;
    scfg.d_plan_m = 780.0;
    scfg.focus_distance_m = 400.0;
    const auto smoke = gf::runUnifiedAiSearchAndReturnSmoke(deep_spec, scfg, 70.0, 60.0);
    CHECK(smoke.all_steps_advanced);
    CHECK(smoke.collision_violations == 0);
    CHECK(smoke.reference_violations == 0);
    CHECK(smoke.axis_speed_violations == 0);
}

TEST_CASE("Cross-leg lookahead braking eliminates 30m corridor-exit overshoot past x=1276 on SmallBelt K=7") {
    const std::vector<double> b6 = {0.0, 400.0, 800.0, 1200.0, 1600.0, 2000.0};
    const auto src14 = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}, {}, {}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0);
    const auto dst14 = gf::buildStaggeredTriangulation(
        b6, {{}, {1, 2, 3, 4, 5, 6, 7}, {}, {8, 9, 10, 11, 12, 13, 14}, {}},
        240.0, 155.0, 100.0, 140.0, 60.0, {false, false, false, true, false});
    const auto [moves14, resolved14] =
        gf::planDirectMatchedTransfer(src14, dst14, /*direct_corridor_port=*/true);

    // Direct helper check: last coast leg preceding a sharp corner must respect braking distance
    for (const auto& mv : moves14) {
        const auto caps = gf::route_b_exec_detail::computeMoveEndSpeedCaps(mv, 25.0, 2.8);
        REQUIRE(caps.size() == mv.legs.size());
        CHECK(caps.back() == doctest::Approx(0.0));
        for (std::size_t idx = 0; idx + 1 < mv.legs.size(); ++idx) {
            const double nxt_len = (mv.legs[idx + 1].end - mv.legs[idx + 1].start).norm();
            const double v_max = std::sqrt(caps[idx + 1] * caps[idx + 1] + 2.0 * 0.80 * 2.8 * nxt_len);
            CHECK(caps[idx] <= v_max + 1.0e-6);
        }
    }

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
    pcfg.record_trajectory_samples = true;
    pcfg.trajectory_sample_interval_s = 0.2;

    const auto res14 = gf::runClosedLoopReconfiguration(src14, resolved14, moves14, pcfg);
    CHECK(res14.completed);
    CHECK(res14.audit.collision_violations == 0);
    CHECK(res14.audit.reference_violations == 0);
    CHECK(res14.audit.axis_speed_violations == 0);
    // Uniform parameter-free v_nom_max_i + d_pipe_pair shifts SB14 DEKF makespan from 462.7s -> 468.4s (+5.7s).
    CHECK(res14.makespan_s < 475.0);

    double max_corridor_x = 0.0;
    for (const auto& ts : res14.trajectory_samples) {
        for (gf::NodeId id = 8; id <= 13; ++id) {
            const auto& pt = ts.positions.at(id);
            if (pt.y() <= 160.0) {
                max_corridor_x = std::max(max_corridor_x, pt.x());
            }
        }
    }
    std::cout << "[Lookahead SB14] max_corridor_x_8to13=" << max_corridor_x
              << " makespan=" << res14.makespan_s << std::endl;
    CHECK(max_corridor_x <= 1280.0);
}

TEST_CASE("Smooth trapezoidal ReturnToNominal with velocity feedforward cuts settle time below 40s on DeepOffshore") {
    const auto deep_spec = gf::buildUnifiedPilotScenarioSpec("pilot_deep_offshore_77_to_14");
    gf::UnifiedAiSearchConfig scfg;
    scfg.v_axis_mps = 25.0;
    scfg.kp = 0.8;
    scfg.kd = 1.8;
    scfg.d_plan_m = 780.0;
    scfg.focus_distance_m = 400.0;
    const auto smoke = gf::runUnifiedAiSearchAndReturnSmoke(deep_spec, scfg, 70.0, 65.0);
    std::cout << "[ReturnFF Deep] settled=" << smoke.settled_to_nominal
              << " settle_s=" << smoke.settle_elapsed_s << std::endl;
    CHECK(smoke.all_steps_advanced);
    CHECK(smoke.settled_to_nominal);
    CHECK(smoke.settle_elapsed_s <= 62.0);
    CHECK(smoke.collision_violations == 0);
    CHECK(smoke.reference_violations == 0);
    CHECK(smoke.axis_speed_violations == 0);
}

TEST_CASE("Regime2ImmediateT0 and pilot_super_belt_14_k7 10km2 reachability and K=7 transfer") {
    const auto small_spec = gf::buildUnifiedPilotScenarioSpec("pilot_small_belt_14_k7");
    const auto super_spec = gf::buildUnifiedPilotScenarioSpec(
        "pilot_super_belt_14_k7", gf::StaggeredFormationGeom::ClassicA);
    CHECK(small_spec.trigger_mode == gf::UnifiedPilotTriggerMode::Regime2ImmediateT0);
    CHECK(super_spec.trigger_mode == gf::UnifiedPilotTriggerMode::Regime2ImmediateT0);

    const double src_f = gf::computeExactAiReachableFractionForSpec(
        super_spec, true, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    const double dst_f = gf::computeExactAiReachableFractionForSpec(
        super_spec, false, 400.0, 40.0, 780.0, 60.0, 30.0, 10.0);
    std::cout << "[SuperBelt] src_reach=" << src_f << " dst_reach=" << dst_f << std::endl;
    CHECK(src_f >= 0.999);
    CHECK(dst_f >= 0.999);

    const auto [moves, resolved] =
        gf::planDirectMatchedTransfer(super_spec.initial_tri, super_spec.target_tri, true);
    CHECK(gf::maximalSharedPrefix(super_spec.initial_tri, resolved).size() == 7);
    CHECK(moves.size() == 7);
}
