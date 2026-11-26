#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include "grand_finale/RouteBWave11Validations.hpp"

#include <iostream>

TEST_CASE("RouteBMissionConfig forwards combined perturbations to fixed-formation controls") {
    const auto res = gf::runPerturbedReversibleFixedControls();
    for (const auto* arm : {&res.fixed_dual, &res.fixed_single}) {
        INFO("arm=" << arm->arm_name << " status=" << arm->status_reason);
        CHECK(arm->reconfig_completed);
        CHECK(arm->status_reason.empty());
        CHECK(arm->audit.collision_violations == 0);
        CHECK(arm->audit.reference_violations == 0);
        CHECK(arm->audit.axis_speed_violations == 0);
        CHECK(arm->static_parent_violations == 0);
        CHECK(arm->dag_violations == 0);
        CHECK(arm->false_certified_count == 0);
        CHECK(arm->certified_subset_of_truth);
        CHECK(arm->final_certified_coverage > 0.80);
        CHECK(arm->final_certified_coverage < 1.0);

        double worst_env = 1.0;
        for (const auto& [nid, cv] : arm->audit.per_agent_envelope_coverage) {
            (void)nid;
            if (cv < worst_env) worst_env = cv;
        }
        std::cout << "[Pending Perturbed Fixed " << arm->arm_name << "] "
                  << "cert_cov=" << arm->final_certified_coverage
                  << " truth_cov=" << arm->final_truth_coverage
                  << " rmse=" << arm->audit.position_rmse_m
                  << " env_cov=" << arm->audit.overall_envelope_coverage
                  << " worst_env=" << worst_env
                  << " wall=" << arm->wall_clock_s << "s" << std::endl;
    }
}

TEST_CASE("Converging <-> Dual N=6 serial comparisons complete safely under nominal and degraded UWB") {
    const auto groups = gf::runConvergingDualSerialComparisons();
    REQUIRE(groups.size() == 2);
    for (const auto& grp : groups) {
        for (const auto& [label, run] :
             {std::pair{"p6_to_dl3", &grp.p6_to_dl3_serial},
              std::pair{"dl3_to_p6", &grp.dl3_to_p6_serial}}) {
            INFO("channel=" << grp.channel_group << " transfer=" << label
                            << " reason=" << run->reason);
            CHECK(run->completed);
            CHECK(run->final_topology_matched);
            CHECK(run->static_parent_violations == 0);
            CHECK(run->dag_violations == 0);
            CHECK(run->audit.collision_violations == 0);
            CHECK(run->audit.reference_violations == 0);
            CHECK(run->audit.axis_speed_violations == 0);
            CHECK(run->makespan_s > 548.8);
            std::cout << "[Pending Serial " << grp.channel_group << " " << label << "] "
                      << "makespan=" << run->makespan_s
                      << "s wall=" << run->wall_clock_s
                      << "s mbb=" << run->total_mbb_swaps
                      << " rmse=" << run->audit.position_rmse_m << std::endl;
        }
    }
}
