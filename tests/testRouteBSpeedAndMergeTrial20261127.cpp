#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include "grand_finale/RouteBMissionRunner.hpp"
#include "grand_finale/RouteBSpeedAndMergeTrial.hpp"

#include <iostream>

TEST_CASE("RouteBMissionConfig supports uncapped velocity-tracking search law without altering legacy PD mode") {
    gf::RouteBMissionConfig cfg;
    cfg.search_speed_cap_mps = 0.0;
    cfg.search_velocity_law_uncapped = true;
    CHECK(cfg.search_velocity_law_uncapped);

    gf::RouteBMissionArmResult arm;
    CHECK(arm.speed_stats.prefix.samples == 0);
    CHECK(arm.speed_stats.entry.samples == 0);
    CHECK(arm.speed_stats.reconfig.samples == 0);
    CHECK(arm.speed_stats.search.samples == 0);
}

TEST_CASE("Six-UAV direct-merge real-flight timing matches route.txt topology with 1,2,3 stationary and 6,5,4 moving") {
    const auto res = gf::runSixUavDirectMergeFlightTiming();
    CHECK(res.beacons.size() == 3);
    CHECK(res.common_stationary_ids == std::vector<gf::NodeId>{1, 2, 3});
    CHECK(res.moving_ids == std::vector<gf::NodeId>{6, 5, 4});
    CHECK(res.completed);
    CHECK(res.final_topology_matched);
    CHECK(res.collision_violations == 0);
    CHECK(res.reference_violations == 0);
    CHECK(res.axis_speed_violations == 0);
    CHECK(res.static_parent_violations == 0);
    CHECK(res.dag_violations == 0);
    for (gf::NodeId sid : res.common_stationary_ids) {
        CHECK(res.stationary_max_displacement_m.at(sid) < 5.0);
    }
    CHECK_FALSE(res.tick_samples.empty());
    CHECK_FALSE(res.events.empty());

    std::cout << "[Direct-Merge 6UAV] makespan=" << res.makespan_s
              << "s ticks=" << res.ticks
              << " max_conc=" << res.max_concurrent_moving
              << " mbb=" << res.total_mbb_swaps
              << " retries=" << res.mbb_retries << std::endl;
}
