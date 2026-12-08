#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include "grand_finale/RouteBPlanner.hpp"
#include "grand_finale/RouteBPipelinedExecutor.hpp"
#include "grand_finale/RouteBUnifiedAiPilot.hpp"
#include "grand_finale/RouteBUnifiedAiSearch.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;

double triangleMaxAngleDeg(
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b,
    const Eigen::Vector2d& c) {
    const double ab = (b - a).norm();
    const double bc = (c - b).norm();
    const double ca = (a - c).norm();
    auto angle_deg = [](double x, double y, double opp) {
        const double cosv = std::clamp((x * x + y * y - opp * opp) / (2.0 * x * y), -1.0, 1.0);
        return std::acos(cosv) * kRadToDeg;
    };
    return std::max({angle_deg(ab, ca, bc), angle_deg(ab, bc, ca), angle_deg(bc, ca, ab)});
}

double triangleMaxEdgeM(
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b,
    const Eigen::Vector2d& c) {
    return std::max({(b - a).norm(), (c - b).norm(), (a - c).norm()});
}

}  // namespace

TEST_CASE("ProductionDefaultsReflectFinalUnifiedMethodOnly") {
    gf::UnifiedPilotMissionConfig mcfg;
    CHECK(mcfg.formation_geom == gf::StaggeredFormationGeom::SmoothC);
    CHECK(mcfg.fully_adaptive);
    CHECK(mcfg.direct_hocbf_qp);
    CHECK(mcfg.ref_lambda1 == doctest::Approx(0.2));
    CHECK(mcfg.ref_lambda2 == doctest::Approx(1.0));
    CHECK(mcfg.collision_lambda1 == doctest::Approx(0.2));
    CHECK(mcfg.collision_lambda2 == doctest::Approx(1.0));
    CHECK(mcfg.a_max_mps2 == doctest::Approx(5.5));
    CHECK(mcfg.v_axis_mps == doctest::Approx(23.0));
    CHECK(mcfg.accel_mps2 == doctest::Approx(3.85));
    CHECK(mcfg.estimator_mode == gf::EstimatorMode::LocalSecondOrderSci);
    CHECK(mcfg.sci_objective == gf::SciObjective::Determinant4D);
    CHECK_FALSE(mcfg.sci_use_active_dag_only);

    // Dead experimental geometries must be rejected cleanly
    CHECK(gf::parseStaggeredFormationGeom("c_smooth") == gf::StaggeredFormationGeom::SmoothC);
    CHECK(gf::parseStaggeredFormationGeom("smooth") == gf::StaggeredFormationGeom::SmoothC);
    CHECK(gf::staggeredFormationGeomName(gf::StaggeredFormationGeom::SmoothC) == "c_smooth");
    for (const std::string& obsolete : {"b", "c", "c1", "c2", "full_span_b", "hop_flaring_c"}) {
        CHECK_THROWS_AS(gf::parseStaggeredFormationGeom(obsolete), std::invalid_argument);
    }
}

TEST_CASE("SmoothCClosedFormGeometryStrictlyAcuteAndAllScenariosFeasible") {
    const std::vector<double> b2 = {400.0, 800.0};
    std::vector<gf::NodeId> chain14;
    for (gf::NodeId id = 1; id <= 14; ++id) chain14.push_back(id);

    for (const bool mirror : {false, true}) {
        const auto tri = gf::buildStaggeredTriangulation(
            b2, {chain14}, 225.0, 165.0, 100.0, 140.0, 60.0, {mirror},
            gf::StaggeredFormationGeom::SmoothC);
        REQUIRE(tri.mobile_ids.size() == 14);
        double max_ang = 0.0;
        double max_edge = 0.0;
        double max_y = 0.0;
        for (const auto& f : tri.faces) {
            max_ang = std::max(
                max_ang, triangleMaxAngleDeg(tri.coord(f[0]), tri.coord(f[1]), tri.coord(f[2])));
            max_edge = std::max(
                max_edge, triangleMaxEdgeM(tri.coord(f[0]), tri.coord(f[1]), tri.coord(f[2])));
        }
        for (gf::NodeId id : tri.mobile_ids) {
            const auto& p = tri.positions.at(id);
            CHECK(p.x() >= 410.0 - 1.0e-6);
            CHECK(p.x() <= 790.0 + 1.0e-6);
            max_y = std::max(max_y, p.y());
        }
        CHECK(max_ang < 87.0);
        CHECK(max_edge <= 415.0);
        CHECK(max_y <= 2305.0);
    }

    struct ScenarioCheck {
        std::string name;
        std::size_t expected_retained_k;
    };
    const std::vector<ScenarioCheck> scenarios = {
        {"pilot_small_belt_14_k7", 7},
        {"pilot_super_belt_14_k7", 7},
        {"pilot_deep_offshore_77_to_14", 0},
        {"pilot_parallel_2x12_to_6x4", 8},
    };
    for (const auto& sc : scenarios) {
        const auto spec_def = gf::buildUnifiedPilotScenarioSpec(sc.name);
        const auto spec_sc = gf::buildUnifiedPilotScenarioSpec(
            sc.name, gf::StaggeredFormationGeom::SmoothC);
        for (const auto& [id, p] : spec_def.initial_tri.positions) {
            CHECK((p - spec_sc.initial_tri.positions.at(id)).norm() < 1.0e-12);
        }
        const auto prefix = gf::maximalSharedPrefix(spec_sc.initial_tri, spec_sc.target_tri);
        CHECK(prefix.size() == sc.expected_retained_k);
        const auto [moves, resolved_dst] = gf::planDirectMatchedTransfer(
            spec_sc.initial_tri, spec_sc.target_tri, /*direct_corridor_port=*/true);
        CHECK(moves.size() == spec_sc.initial_tri.mobile_ids.size() - sc.expected_retained_k);
        CHECK(resolved_dst.mobile_ids.size() == spec_sc.initial_tri.mobile_ids.size());
    }
}

TEST_CASE("AdaptiveSearchRemovesStatic780ClampAndBypassesGammaStar") {
    const std::vector<double> b4 = {0.0, 400.0, 800.0, 1200.0};
    const auto tri = gf::buildStaggeredTriangulation(
        b4, {{}, {1, 2, 3, 4, 5, 6, 7}, {}},
        225.0, 165.0, 100.0, 140.0, 60.0, {}, gf::StaggeredFormationGeom::SmoothC);

    gf::UnifiedAiSearchConfig cfg;
    cfg.fully_adaptive = true;
    cfg.d_dep_m = 850.0;
    cfg.ref_lambda1 = 0.2;
    cfg.ref_lambda2 = 1.0;
    cfg.track_margin_m = 12.0;
    cfg.a_max_mps2 = 5.5;
    cfg.v_axis_mps = 23.0;
    cfg.d_sep_min_m = 30.0;

    gf::UnifiedAiSearchPolicy policy(tri, cfg);
    REQUIRE(policy.units().size() == 1);

    std::map<gf::NodeId, double> small_eps, small_rho;
    for (gf::NodeId id : tri.mobile_ids) {
        small_eps[id] = 0.5;
        small_rho[id] = 0.1;
    }
    auto unit = policy.units().front();
    unit.updateAdaptiveEdgeLimits(
        small_eps, small_rho, cfg.d_dep_m, cfg.ref_lambda1, cfg.track_margin_m,
        cfg.ref_lambda2, cfg.a_max_mps2);

    double max_nom_edge = 0.0;
    for (gf::NodeId id : unit.members) {
        const auto ps = unit.parents.at(id);
        for (gf::NodeId p : {ps.first, ps.second}) {
            if (!unit.beacons.count(p)) {
                max_nom_edge = std::max(
                    max_nom_edge, (unit.nominal_slots.at(id) - unit.nominal_slots.at(p)).norm());
            }
        }
    }
    const double stretch_alpha = 805.0 / max_nom_edge;
    const Eigen::Vector2d g_stretch =
        unit.pivot + stretch_alpha * (unit.nominal_head - unit.pivot);
    const Eigen::Vector2d g_proj = unit.projectVirtualTarget(g_stretch);
    const auto q_small = unit.liftMembers(g_proj);
    double achieved_max_edge = 0.0;
    for (gf::NodeId id : unit.members) {
        const auto ps = unit.parents.at(id);
        for (gf::NodeId p : {ps.first, ps.second}) {
            const Eigen::Vector2d pp = unit.beacons.count(p) ? unit.beacons.at(p) : q_small.at(p);
            achieved_max_edge = std::max(achieved_max_edge, (q_small.at(id) - pp).norm());
        }
    }
    CHECK(achieved_max_edge > 795.0);
    CHECK(achieved_max_edge < 840.0);

    // Direct HOCBF-QP execution check without gamma*
    gf::UnifiedPilotScenarioSpec spec;
    spec.name = "unit_direct_hocbf_qp_20261206";
    spec.vertices = {{-200.0, 100.0}, {600.0, 100.0}, {600.0, 900.0}, {-200.0, 900.0}};
    spec.initial_tri = gf::buildStaggeredTriangulation(
        {0.0, 400.0}, {{1, 2}}, 225.0, 165.0, 100.0, 140.0, 60.0, {},
        gf::StaggeredFormationGeom::SmoothC);
    spec.target_tri = spec.initial_tri;

    gf::UnifiedPilotMissionConfig mcfg;
    mcfg.scenario_name = spec.name;
    json settings;
    gf::GrandFinaleSwarmAdapterConfig acfg;
    gf::Task10p10Scenario scen;
    gf::unified_pilot_detail::buildPilotAdapterSetup(spec, mcfg, settings, acfg, scen);
    CHECK(acfg.direct_hocbf_qp);
    CHECK(acfg.reference_lambda1 == doctest::Approx(0.2));
    CHECK(acfg.reference_lambda2 == doctest::Approx(1.0));
    CHECK(acfg.acceleration_half_box == doctest::Approx(5.5));
    CHECK(acfg.axis_velocity_limit_mps == doctest::Approx(23.0));

    Swarm swarm(settings);
    gf::GrandFinaleSwarmAdapter ad(
        swarm, scen.mobile_ids, scen.fixed_positions, scen.initial_topology, acfg);
    REQUIRE(ad.initializeStageZero().initialized);
    const std::map<gf::NodeId, Eigen::Vector2d> nom = {
        {1, Eigen::Vector2d(0.4, 0.5)},
        {2, Eigen::Vector2d(-0.3, 0.7)},
    };
    const std::map<gf::NodeId, double> yaw = {{1, 0.0}, {2, 0.0}};
    const auto st = ad.stepWithNominalAndYawRates(nom, yaw);
    CHECK(st.advanced);
    CHECK(st.gamma_feedback.empty());
}
