#pragma once

#include "Swarm.hpp"
#include "grand_finale/CanonicalHocbfQpController.hpp"
#include "grand_finale/CanonicalGammaStarFeedback.hpp"
#include "grand_finale/DynamicPairCertifiedControl.hpp"
#include "grand_finale/DevelopmentFullPairCertifiedControl.hpp"
#include "grand_finale/BoundaryPolicy.hpp"
#include "grand_finale/BoundarySoftNominalSelector.hpp"
#include "grand_finale/CertifiedCoverageTracker.hpp"
#include "grand_finale/InterimMasterDekf.hpp"
#include "grand_finale/LocalSecondOrderSciEstimator.hpp"
#include "grand_finale/GurobiTopologySolver.hpp"
#include "grand_finale/HighsTopologySolver.hpp"
#include "grand_finale/InformationGateDiagnostic.hpp"
#include "grand_finale/Task16CoverageTypes.hpp"
#include "grand_finale/Task17PeriodicCoveragePolicy.hpp"
#include "grand_finale/DistanceRangeAvailability.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <vector>

namespace gf {

enum class Task18YawObjective {
    IndividualFormationTarget,
    SharedTask,
    ActualVelocity,
    VelocityTaskCone,
    LegacyCvtSoftCbf,
    SourceCvtSoftCbfSecondOrder
};

inline bool referenceEdgeInitialSetAudited(
    const std::vector<CanonicalHardRow>& rows,
    const DirectedEdge& edge,
    const std::vector<NodeId>& mobile_ids,
    double tolerance = 1.0e-12) {
    if (!std::isfinite(tolerance) || tolerance < 0.0)
        throw std::invalid_argument("invalid initial-set audit tolerance");
    std::vector<NodeId> required_owners{edge.owner};
    if (std::find(mobile_ids.begin(), mobile_ids.end(), edge.reference) !=
        mobile_ids.end()) {
        required_owners.push_back(edge.reference);
    }
    for (NodeId owner : required_owners) {
        const std::string id =
            "reference:" + edge.id() + ":owner:" +
            std::to_string(owner);
        const auto row = std::find_if(
            rows.begin(), rows.end(), [&](const CanonicalHardRow& candidate) {
                return candidate.id == id &&
                       candidate.kind ==
                           CanonicalHardRowKind::ReferenceDistance;
            });
        if (row == rows.end() || !std::isfinite(row->barrier_h) ||
            !std::isfinite(row->barrier_psi1) ||
            row->barrier_h < -tolerance ||
            row->barrier_psi1 < -tolerance) {
            return false;
        }
    }
    return true;
}

inline double posteriorPairPositionTube(
    const JointEstimateSnapshot& snapshot,
    const DirectedEdge& edge,
    double uncertainty_sigma,
    UncertaintyScaleMode scale_mode = UncertaintyScaleMode::MaxEigenvalue) {
    if (!std::isfinite(uncertainty_sigma) || uncertainty_sigma < 0.0)
        throw std::invalid_argument("uncertainty sigma must be non-negative");
    const double owner = detail::positionScaleRadius(
        snapshot, edge.owner, uncertainty_sigma, scale_mode);
    const double reference = detail::positionScaleRadius(
        snapshot, edge.reference, uncertainty_sigma, scale_mode);
    return owner + reference;
}

enum class RangeMeasurementScope {
    AllWithinCutoff,
    ActiveTopologyAndAuxiliary
};

enum class EstimatorMode {
    InterimMasterDekf,
    LocalSecondOrderSci
};

struct GrandFinaleSwarmAdapterConfig {
    SolverProfile solver_profile = SolverProfile::OpenSource;
    double dt_s = 0.1;
    double minimum_dwell_s = 0.1;
    double acceleration_half_box = 0.4;
    // A non-positive value disables the plant-speed domain. Formal V1 uses
    // the 64-facet exact-ZOH applied-control path; speed_cbf_gain remains only
    // for explicitly constructed historical SpeedLimit fixtures.
    double speed_limit_mps = 0.0;
    double speed_cbf_gain = 1.0;
    std::size_t plant_speed_facet_count = 64;
    // Task 11b S1 (prereg v1.1): retire the 64-facet applied-control speed
    // domain in favour of the nominal single-row speed HOCBF (no tube
    // reserve).  The exact-ZOH interval guarantee is demoted to monitoring.
    bool speed_row_nominal = false;
    // Task 11b S1-v3 (researcher-frozen): the nominal single row uses a
    // reduced execution limit (29.97 m/s: tube + ZOH/discretization
    // derivation); the preflight is demoted to telemetry with a 31 m/s
    // coarse fuse.  Successor/token/full-pair audits untouched.
    double speed_row_nominal_limit_mps = 29.97;
    double speed_preflight_fuse_mps = 31.0;
    bool speed_preflight_demoted = false;
    // Task 11b V-b (prereg v1.1 section 11.1): skip predictive rollouts when
    // current gamma clears the frozen 1.0 m/s^2 threshold.
    bool tau_margin_gate_enabled = false;
    // Task 11b V-c (prereg): restrict the predicted gamma* solve to the
    // limiting row family recorded on the previous tick.
    bool tau_family_predict = false;
    // Task 11b V-a (prereg): first-order analytic prediction instead of
    // per-candidate rollout.
    bool tau_analytic_first_order = false;
    // Task 12 Phase 1: margin-aware nominal throttle (soft task only).
    bool nominal_throttle_enabled = false;
    double throttle_gamma_th_mps2 = 2.0;
    double throttle_gamma_floor_mps2 = 0.5;
    // Task 12 Phase 1 v2.2: endpoint in-flight margin signal.
    bool throttle_v2_enabled = false;
    // Frozen endpoints from Phase 0 derivation (phase1-v2-endpoint-derivation.json)
    std::map<NodeId,std::string> throttle_v2_endpoint_family={
        {2,"reference:101->2"},{4,"reference:2->4"}};
    // Task 11b S1-v4 (researcher-approved ladder): remove speed rows
    // entirely; saturate the nominal so projected speed stays <= 29.9 m/s;
    // speed becomes telemetry with a 31 m/s preflight fuse.
    bool speed_rows_removed = false;
    double nominal_speed_saturation_mps = 0.0;  // opt-in (S1-v4: 29.9)
    // Task 11b rung B' (researcher-approved, post-adjudication): keep the
    // single nominal speed row at the full 30 m/s limit with an unsaturated
    // nominal; the QP-side estimate SpeedLimit initial-set precheck is
    // bypassed (it trips on boundary numerics) and the initial-set
    // judgment is carried by truth telemetry in the runner.
    bool speed_initial_set_truth_gate = false;
    // Task 13 Phase B0-a (researcher-approved): target policy v2 -
    // Voronoi demand field with low-frequency/event-driven recompute,
    // per-owner reachability projection, target-lock contract, and the
    // speed-tracking nominal.  All parameters are read from config; the
    // default path (flag off) is byte-identical to the classic policy.
    bool target_policy_v2 = false;
    // Task 13 Phase B0-a v3 (researcher-approved): CBF2026 leader-CVT
    // design restored - leader target = centroid of the uncovered CVT
    // share (nearest cell only as the near-empty closing degradation),
    // follower ladder retained, target-lock contract on leaders and
    // followers, low-frequency/event-driven partition recompute.
    bool target_policy_v3 = false;
    // Task 13 B0-a v5: original hard candidate reachability filter and
    // direction score.  Kept separate from v7 so replaying policy="v5"
    // cannot silently execute the later v7 selector.
    bool leader_reachability_filter = false;
    // Task 13 Phase B0-a v7 (researcher directive): the R_eff filter is
    // removed (safety = vaug rows, pacing = nearest-cell ordering); the
    // centroid direction only breaks ties between near-equal candidates.
    double leader_tie_break_tolerance_m = 25.0;
    // Task 13 Phase B0-a v6 (researcher-approved restoration): per-drone
    // chase-cell targeting for leaders AND followers - target = nearest
    // uncovered cell within the neighborhood radius of the drone's
    // ladder position (branch-share restricted); covered targets auto-
    // switch.  The ladder degrades to formation structure.
    bool target_policy_v6 = false;
    // Task 13 unified coverage campaign: fixed-topology, event-driven
    // two-squad allocation using the closed-form tapered triangular lift.
    // This is deliberately independent of the historical v2/v3/v5/v6
    // policy flags so old evidence cannot silently execute the new path.
    bool target_policy_unified_h2 = false;
    double unified_h2_minimum_half_width_m = 7.0;
    double unified_h2_fan_ratio = 0.0075;
    std::size_t unified_h2_shortlist_per_squad = 64;
    double unified_h2_service_standoff_m = 350.0;
    bool unified_h2_cbf2026_wide_virtual_formation = false;
    // Task 15 research-only forward CBF2026 endpoint policy.  It remains
    // independent from Task 13/14 and disabled unless a runner opts in.
    bool target_policy_task15_forward = false;
    std::size_t task15_forward_shortlist_capacity = 32;
    std::size_t task15_forward_update_period_cycles = 10;
    double task15_forward_endpoint_standoff_m = 250.0;
    // Task 16 research-only CBF2026 second-order comparison.  Disabled by
    // default so no historical or production path silently changes policy.
    bool target_policy_task16_cbf2026 = false;
    Task16CoverageArm task16_coverage_arm =
        Task16CoverageArm::HistoricalClipped;
    std::size_t task16_cvt_update_period_cycles = 5;
    double task16_reference_damping_reserve_multiples = 1.0;
    bool task16_tracking_envelope_enabled = false;
    // Task 17 research-only periodic rolling planners.  Independent and
    // default-off so production and Task 16 evidence keep their semantics.
    bool target_policy_task17_periodic = false;
    Task17PeriodicArm task17_periodic_arm = Task17PeriodicArm::Voronoi;
    std::size_t task17_update_period_cycles = 5;
    bool task17_common_governor_enabled = true;
    bool task17_reference_compatible_formation = false;
    bool task17_member_aware_wide_formation = false;
    bool task17_coherent_service_wide_formation = false;
    // Task 18 research-only primary-source CBF2026 outer loop.  It is
    // independent and default-off so older evidence cannot dispatch here.
    bool target_policy_task18_cbf2026_outer = false;
    bool task18_collision_only_vaug = false;
    std::size_t task18_update_period_cycles = 5;
    bool task18_common_governor_enabled = false;
    Task18YawObjective task18_yaw_objective =
        Task18YawObjective::IndividualFormationTarget;
    // Task 20 DAG-conditioned lattice research path.  Default-off and
    // represented by stable integer enum codes to keep the safety adapter
    // independent of the planner header.
    bool target_policy_task20_dag_lattice = false;
    int task20_lattice_mode = 0;
    int task20_target_policy = 0;
    std::size_t task20_update_period_cycles = 5;
    // Research-only: 0 legacy, 1 empty-share inactive, 2 continuous front.
    int task32_target_mechanism = 0;
    double task32_front_rate_mps = 29.9;
    double task20_wavefront_band_width_m = 190.0;
    // Task 21 P4 consumes a scenario-provided coordinate field.  Defaults
    // describe the canonical coastal entry, but the online policy never
    // inspects Cartesian axis names.
    double task21_progress_axis_x = 0.0;
    double task21_progress_axis_y = 1.0;
    double task21_cross_axis_x = 1.0;
    double task21_cross_axis_y = 0.0;
    std::size_t task21_local_window_cells = 1024;
    double v6_neighborhood_radius_m = 450.0;
    double demand_recompute_interval_s = 5.0;
    double target_lock_epsilon_m = 30.0;
    std::size_t target_lock_dwell_cycles = 100;
    double target_lock_progress_epsilon_m = 5.0;
    double reachability_hysteresis_m = 25.0;
    int projection_passes = 2;
    double speed_tracking_gain = 1.0;
    double speed_tracking_blend_m = 60.0;
    // Task 13 Phase B0-b (researcher-approved): velocity-augmented
    // braking-slack reference/collision rows
    // sqrt(2*share*a*(max(h,0)+eps)) - v_closing >= 0, affine in u,
    // gamma* machinery untouched.
    bool velocity_augmented_rows = false;
    double row_slack_epsilon_m = 0.5;
    // Task 14 experimental workspace-only class-K family.  Defaults retain
    // the historical alpha1(h)=h, alpha2(psi1)=psi1 exactly.
    WorkspaceClassK workspace_class_k=WorkspaceClassK::Linear;
    double workspace_alpha1_gain=1.0;
    double workspace_alpha2_gain=1.0;
    double workspace_braking_acceleration_mps2=4.0;
    double workspace_braking_regularization_m=1.0;
    // Task 14 research-only nominal target homotopy.  Disabled by default;
    // hard rows and committed target identities are unchanged.
    bool target_homotopy_enabled=false;
    double target_homotopy_braking_acceleration_mps2=4.0;
    double target_homotopy_rate_gain=1.0;
    double target_homotopy_workspace_guard_m=1.5;
    double maximum_yaw_rate_radps = 0.0;
    double position_gain = 0.4;
    double velocity_gain = 0.8;
    double estimator_acceleration_variance = 0.0;
    double initial_position_variance_m2 = 1.0e-4;
    double initial_velocity_variance_m2 = 1.0e-4;
    double certified_error_bound_m = 0.05;
    double certified_shadow_single_position_support_m = 0.0;
    double certified_shadow_single_velocity_support_mps = 0.0;
    double certified_shadow_relative_position_support_m = 0.0;
    double certified_shadow_relative_velocity_support_mps = 0.0;
    double maximum_accepted_range_innovation_m = 1.0;
    unsigned int range_random_seed = 2027;
    double range_noise_std_m = 0.0;
    double range_dropout_probability = 0.0;
    DistanceRangeAvailability distance_range_availability;
    Cbf2026UwbChannelConfig cbf2026_uwb_channel;
    UncertaintyScaleMode uncertainty_scale_mode =
        UncertaintyScaleMode::MaxEigenvalue;
    double axis_velocity_limit_mps = 0.0;
    double axis_velocity_cbf_gain = 5.0;
    double normalized_range_innovation_gate_sigma = 0.0;
    bool minimal_runtime_gating = false;
    RangeMeasurementScope range_measurement_scope =
        RangeMeasurementScope::AllWithinCutoff;
    EstimatorMode estimator_mode = EstimatorMode::InterimMasterDekf;
    bool sci_use_active_dag_only = false;
    SciObjective sci_objective = SciObjective::PositionTrace2D;
    bool skip_legacy_swarm_ground_truth_grid = false;
    double sensor_radius_m = 1.6;
    CoverageFootprintKind coverage_footprint_kind =
        CoverageFootprintKind::Circular;
    double coverage_inner_radius_m = 0.0;
    double coverage_half_angle_rad = M_PI;
    double reference_distance_m = 850.0;
    double add_reference_distance_m = 849.0;
    double reference_uncertainty_m = 0.02;
    double uncertainty_sigma = 3.0;
    double maximum_reference_position_eigenvalue_m2 = 0.1;
    double maximum_posterior_eigenvalue_m2 = 0.1;
    double maximum_range_aoi_s = 1.0;
    double minimum_range_quality = 0.5;
    // Formal callers must state the operational reference-point separation.
    // Historical toy fixtures may still opt in to their explicit old value.
    double collision_distance_m =
        std::numeric_limits<double>::quiet_NaN();
    double collision_lambda1 = 1.0;
    double collision_lambda2 = 1.0;
    double reference_lambda1 = 1.0;
    double reference_lambda2 = 1.0;
    bool direct_hocbf_qp = false;
    bool allow_emergency_fallback = false;
    double residual_tolerance = 1.0e-7;
    double qp_oracle_tolerance = 1.0e-5;
    BoundaryPolicyConfig boundary;
    GammaFeedbackSelectionMode gamma_feedback_selection =
        GammaFeedbackSelectionMode::DiagnosticsOnly;
    std::optional<double> predictive_gamma_tau_mps2;
    std::size_t gamma_feedback_homotopy_segments = 8;
    double gamma_feedback_tolerance = 1.0e-10;
    ProgressCompatibilityConfig progress_compatibility{
        0.8, 0.0, 1.0e-9, true};
    double range_positive_bias_m = 0.0;
    Eigen::Vector2d plant_wind_disturbance_mps2 = Eigen::Vector2d::Zero();
    std::map<NodeId, Eigen::Vector2d> beacon_truth_offsets_m;
};

struct GrandFinaleGammaFeedbackDiagnostic {
    double current_gamma = -std::numeric_limits<double>::infinity();
    double nominal_predicted_gamma =
        -std::numeric_limits<double>::infinity();
    double maximum_margin_candidate_predicted_gamma =
        -std::numeric_limits<double>::infinity();
    double selected_predicted_gamma =
        -std::numeric_limits<double>::infinity();
    double controllable_predicted_gamma_range = 0.0;
    Eigen::Vector2d current_hard_projection = Eigen::Vector2d::Zero();
    Eigen::Vector2d maximum_margin_control = Eigen::Vector2d::Zero();
    Eigen::Vector2d selected_nominal = Eigen::Vector2d::Zero();
    bool intervened = false;
    std::size_t selected_candidate_index = 0;
    bool tau_attainment_valid = false;
    bool tau_attained = false;
    std::string dominant_row;
    std::string fallback_reason;
};

struct GrandFinaleDynamicPairDiagnostic {
    bool attempted = false;
    bool applied = false;
    std::string reason;
    std::string pair_base_id;
    NodeId first_owner = 0;
    NodeId second_owner = 0;
    double transfer_interval_lower_mps2 =
        std::numeric_limits<double>::quiet_NaN();
    double transfer_interval_upper_mps2 =
        std::numeric_limits<double>::quiet_NaN();
    double selected_transfer_mps2 =
        std::numeric_limits<double>::quiet_NaN();
    double minimum_local_residual_mps2 =
        std::numeric_limits<double>::quiet_NaN();
    NodeId limiting_owner = 0;
    std::string limiting_row_id;
    double dynamic_pair_local_sum_residual_mps2 =
        std::numeric_limits<double>::quiet_NaN();
    double once_reserve_full_pair_residual_mps2 =
        std::numeric_limits<double>::quiet_NaN();
};

struct GrandFinaleSwarmStep {
    bool advanced = false;
    std::string reason;
    std::string failure_detail;
    SupervisorMode mode = SupervisorMode::Search;
    std::uint64_t estimator_version_before = 0;
    std::uint64_t estimator_version_after = 0;
    std::uint64_t topology_version = 0;
    double minimum_hard_residual =
        std::numeric_limits<double>::infinity();
    double minimum_plant_speed_applied_control_residual =
        std::numeric_limits<double>::infinity();
    double minimum_collision_h=std::numeric_limits<double>::infinity();
    double minimum_collision_psi1=std::numeric_limits<double>::infinity();
    double minimum_collision_residual=
        std::numeric_limits<double>::infinity();
    double minimum_reference_h=std::numeric_limits<double>::infinity();
    double minimum_reference_psi1=std::numeric_limits<double>::infinity();
    double minimum_reference_residual=
        std::numeric_limits<double>::infinity();
    double step_min_gamma_star = std::numeric_limits<double>::infinity();
    std::vector<double> per_uav_gamma_star;
    std::size_t step_gamma_negative_count = 0;
    std::size_t step_emergency_fallback_count = 0;
    std::size_t certified_control_count = 0;
    std::size_t updated_truth_cells = 0;
    std::size_t outside_observer_new_truth_cells = 0;
    double truth_coverage = 0.0;
    double certified_coverage = 0.0;
    double qp_wall_s = 0.0;
    double qp_solve_only_wall_s = 0.0;
    double estimator_wall_s = 0.0;
    double observe_truth_wall_s = 0.0;
    double tick_wall_s = 0.0;
    std::size_t scheduled_range_packet_count = 0;
    std::size_t accepted_range_packet_count = 0;
    std::vector<double> per_uav_qp_solve_s;
    std::vector<double> per_uav_qp_total_s;
    std::vector<double> per_uav_observe_sector_s;
    CanonicalGammaFeedbackWork gamma_policy_work;
    std::map<NodeId, Eigen::Vector2d> applied_controls;
    std::map<NodeId,BoundarySoftQpResult> boundary_soft_nominal;
    std::map<NodeId, double> applied_yaw_rates_radps;
    std::map<NodeId, GrandFinaleGammaFeedbackDiagnostic> gamma_feedback;
    GrandFinaleDynamicPairDiagnostic dynamic_pair;
    Task10p11ComputeProfile compute_profile;
};

struct GrandFinaleStageZero {
    bool initialized = false;
    std::string reason;
    std::uint64_t estimator_version = 0;
    double truth_coverage = 0.0;
    double certified_coverage = 0.0;
};

// Unsafe-by-design causal diagnostic.  Only input and plant-speed applied-
// control rows
// authorize the applied acceleration; collision/reference/workspace rows are
// rebuilt and audited but intentionally do not constrain the control.  This
// type cannot be substituted for GrandFinaleSwarmStep in the formal path.
struct GrandFinaleNominalOnlyDiagnosticStep {
    bool advanced=false;
    bool safety_authorized=false;
    std::string reason;
    std::size_t restricted_row_count=0;
    std::size_t full_hard_row_count=0;
    double minimum_restricted_residual=
        std::numeric_limits<double>::infinity();
    double minimum_plant_speed_applied_control_residual=
        std::numeric_limits<double>::infinity();
    double minimum_full_hard_residual=
        std::numeric_limits<double>::infinity();
    double truth_coverage=0.0;
    double certified_coverage=0.0;
    std::map<NodeId,Eigen::Vector2d> applied_controls;
    std::map<NodeId,double> current_gamma;
    std::map<NodeId,double> local_maximum_predicted_gamma;
};

struct GrandFinaleProposalResult {
    bool transition_started = false;
    std::size_t no_good_rejections = 0;
    std::string reason;
    std::vector<DirectedEdge> selected_topology;
    std::vector<std::string> rejection_reasons;
};

struct CurrentReferenceAudit {
    std::size_t minimum_effective_reference_count = 0;
    NodeId minimum_effective_reference_owner = 0;
    // FIM fields below use the qualified accepted ranging-information graph,
    // not the directed reference-control DAG.  The reference-only values are
    // retained explicitly as diagnostics so the two graph semantics cannot be
    // silently conflated again.
    std::size_t minimum_information_edge_count = 0;
    NodeId minimum_information_edge_owner = 0;
    double minimum_fim_eigenvalue =
        std::numeric_limits<double>::infinity();
    NodeId minimum_fim_owner = 0;
    double maximum_posterior_eigenvalue = 0.0;
    NodeId maximum_posterior_owner = 0;
    double minimum_robust_fim_cone_lower_bound =
        std::numeric_limits<double>::infinity();
    NodeId minimum_robust_fim_owner = 0;
    double minimum_reference_only_fim_eigenvalue =
        std::numeric_limits<double>::infinity();
    NodeId minimum_reference_only_fim_owner = 0;
    double minimum_reference_only_robust_fim_cone_lower_bound =
        std::numeric_limits<double>::infinity();
    NodeId minimum_reference_only_robust_fim_owner = 0;
    double minimum_range_aoi_margin_s =
        std::numeric_limits<double>::infinity();
    NodeId minimum_range_aoi_owner = 0;
    std::string minimum_range_aoi_edge;
};

enum class FreshnessRelation {
    NoPending,
    PendingCurrent,
    UnionRequiresFreshBreak
};

struct RuntimeRangeLinkState {
    double age_s = 0.0;
    double quality = 0.0;
    double variance_m2 = 0.0;
};

struct GrandFinaleRuntimeSnapshot {
    double runtime_s = 0.0;
    JointEstimateSnapshot estimate;
    DekfInternalAudit dekf;
    std::vector<DirectedEdge> topology;
    SupervisorMode mode = SupervisorMode::Search;
    std::uint64_t estimator_token = 0;
    std::uint64_t topology_token = 0;
    FreshnessRelation freshness = FreshnessRelation::NoPending;
    double timer_since_supervisor_transition_s = 0.0;
    bool supervisor_transition_pending = false;
    bool adapter_transition_pending = false;
    bool pending_is_retreat = false;
    std::size_t transition_stack_size = 0;
    std::size_t union_control_cycles = 0;
    std::map<std::string, RuntimeRangeLinkState> range_links;
};

struct GrandFinaleFixedRestartState {
    DekfRestartState estimator;
    CertifiedCoverageRestartState coverage;
    std::vector<DirectedEdge> topology;
    SupervisorMode mode=SupervisorMode::Search;
    std::uint64_t topology_version=0;
    double supervisor_last_transition_s=0.0;
    bool stage_zero_initialized=false;
    std::map<std::string,double> range_last_observation_s;
    std::map<std::string,double> range_quality;
    std::map<std::string,double> range_variance_m2;
    std::size_t range_batch_count=0;
    std::string last_certification_reason;
};

struct AcceptedRangeUpdateAudit {
    RangeMeasurement measurement;
    NodeId master=0;
    double innovation=0.0;
    double innovation_variance=0.0;
};

struct RangeGenerationAudit {
    std::size_t batch=0;
    UndirectedEdge edge;
    double true_distance_m=0,probability=1,uniform=0;
    bool acquired=true;
};

namespace range_noise_detail {

inline std::uint64_t splitmix64(std::uint64_t value) {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

inline std::uint64_t keyedBits(
    unsigned int seed,std::size_t tick,UndirectedEdge edge,
    std::uint64_t lane) {
    edge=UndirectedEdge::canonical(edge.first,edge.second);
    std::uint64_t key=splitmix64(static_cast<std::uint64_t>(seed));
    key=splitmix64(key^static_cast<std::uint64_t>(tick));
    key=splitmix64(key^static_cast<std::uint64_t>(edge.first));
    key=splitmix64(key^static_cast<std::uint64_t>(edge.second));
    return splitmix64(key^lane);
}

inline double openUnit(std::uint64_t bits) {
    constexpr double inverse_two_pow_53=1.0/9007199254740992.0;
    return (static_cast<double>(bits>>11U)+0.5)*inverse_two_pow_53;
}

struct RangeFieldSample {
    bool dropped=false;
    double standard_normal=0.0;
};

inline RangeFieldSample sample(
    unsigned int seed,std::size_t tick,UndirectedEdge edge,
    double dropout_probability) {
    const double dropout_uniform=openUnit(keyedBits(
        seed,tick,edge,0x6a09e667f3bcc909ULL));
    const double normal_u1=openUnit(keyedBits(
        seed,tick,edge,0xbb67ae8584caa73bULL));
    const double normal_u2=openUnit(keyedBits(
        seed,tick,edge,0x3c6ef372fe94f82bULL));
    return {tick>0&&dropout_uniform<dropout_probability,
        std::sqrt(-2.0*std::log(normal_u1))*
            std::cos(2.0*M_PI*normal_u2)};
}

}  // namespace range_noise_detail

class GrandFinaleSwarmAdapter {
    friend class FullStateCheckpoint;
public:
    GrandFinaleSwarmAdapter(
        Swarm& swarm,
        std::vector<NodeId> mobile_ids,
        std::map<NodeId, Eigen::Vector2d> fixed_positions,
        std::vector<DirectedEdge> initial_topology,
        GrandFinaleSwarmAdapterConfig config)
        : swarm_(swarm),
          mobile_ids_(std::move(mobile_ids)),
          fixed_positions_(std::move(fixed_positions)),
          config_(config),
          estimator_(initialEstimates(), fixed_positions_),
          sci_estimator_(initialEstimates(), fixed_positions_),
          coverage_(swarm.gridWorldGroundTruth),
          supervisor_({config_.minimum_dwell_s, 0.05, 0.1}) {
        if (mobile_ids_.size() != swarm_.robots.size())
            throw std::invalid_argument("mobile ids must match Swarm robots");
        for (std::size_t index = 0; index < mobile_ids_.size(); ++index) {
            if (mobile_ids_[index] != swarm_.robots[index]->id) {
                throw std::invalid_argument(
                    "mobile id order must match Swarm robot order");
            }
        }
        if (!std::isfinite(config_.dt_s) || config_.dt_s <= 0.0)
            throw std::invalid_argument("adapter dt must be positive");
        if (!std::isfinite(config_.minimum_dwell_s) ||
            config_.minimum_dwell_s < config_.dt_s) {
            throw std::invalid_argument(
                "supervisor dwell must span at least one control period");
        }
        if (!std::isfinite(config_.acceleration_half_box) ||
            config_.acceleration_half_box <= 0.0 ||
            !std::isfinite(config_.speed_limit_mps) ||
            config_.speed_limit_mps < 0.0 ||
            !std::isfinite(config_.speed_cbf_gain) ||
            config_.speed_cbf_gain <= 0.0 ||
            (config_.speed_limit_mps>0.0 &&
             config_.plant_speed_facet_count!=64 &&
             !config_.speed_row_nominal) ||
            !std::isfinite(config_.maximum_yaw_rate_radps) ||
            config_.maximum_yaw_rate_radps < 0.0 ||
            !std::isfinite(config_.collision_distance_m) ||
            config_.collision_distance_m <= 0.0 ||
            !std::isfinite(config_.collision_lambda1) ||
            config_.collision_lambda1 <= 0.0 ||
            !std::isfinite(config_.collision_lambda2) ||
            config_.collision_lambda2 <= 0.0 ||
            !std::isfinite(config_.reference_lambda1) ||
            config_.reference_lambda1 <= 0.0 ||
            !std::isfinite(config_.reference_lambda2) ||
            config_.reference_lambda2 <= 0.0 ||
            !std::isfinite(config_.workspace_alpha1_gain) ||
            config_.workspace_alpha1_gain<=0.0 ||
            !std::isfinite(config_.workspace_alpha2_gain) ||
            config_.workspace_alpha2_gain<=0.0 ||
            !std::isfinite(
                config_.workspace_braking_acceleration_mps2) ||
            config_.workspace_braking_acceleration_mps2<=0.0 ||
            !std::isfinite(config_.workspace_braking_regularization_m) ||
            config_.workspace_braking_regularization_m<=0.0 ||
            !std::isfinite(
                config_.target_homotopy_braking_acceleration_mps2) ||
            config_.target_homotopy_braking_acceleration_mps2<=0.0 ||
            !std::isfinite(config_.target_homotopy_rate_gain) ||
            config_.target_homotopy_rate_gain<=0.0 ||
            !std::isfinite(config_.target_homotopy_workspace_guard_m) ||
            config_.target_homotopy_workspace_guard_m<0.0 ||
            config_.task15_forward_shortlist_capacity==0 ||
            config_.task15_forward_update_period_cycles==0 ||
            config_.task16_cvt_update_period_cycles==0 ||
            config_.task17_update_period_cycles==0 ||
            config_.task18_update_period_cycles==0 ||
            config_.task20_update_period_cycles==0 ||
            config_.task32_target_mechanism<0||config_.task32_target_mechanism>2||
            !std::isfinite(config_.task32_front_rate_mps)||
            config_.task32_front_rate_mps<=0.0||
            (config_.task32_target_mechanism!=0&&
             (!config_.target_policy_task20_dag_lattice||config_.task20_target_policy!=0))||
            config_.task20_lattice_mode<0||config_.task20_lattice_mode>13||
            config_.task20_target_policy<0||config_.task20_target_policy>6||
            !std::isfinite(config_.task20_wavefront_band_width_m)||
            config_.task20_wavefront_band_width_m<=0.0 ||
            config_.task21_local_window_cells==0 ||
            !std::isfinite(config_.task21_progress_axis_x) ||
            !std::isfinite(config_.task21_progress_axis_y) ||
            !std::isfinite(config_.task21_cross_axis_x) ||
            !std::isfinite(config_.task21_cross_axis_y) ||
            std::hypot(config_.task21_progress_axis_x,
                config_.task21_progress_axis_y)<=1.0e-12 ||
            std::hypot(config_.task21_cross_axis_x,
                config_.task21_cross_axis_y)<=1.0e-12 ||
            !std::isfinite(
                config_.task16_reference_damping_reserve_multiples) ||
            config_.task16_reference_damping_reserve_multiples<=0.0 ||
            !std::isfinite(config_.task15_forward_endpoint_standoff_m) ||
            config_.task15_forward_endpoint_standoff_m<0.0 ||
            !std::isfinite(config_.residual_tolerance) ||
            config_.residual_tolerance < 0.0 ||
            !std::isfinite(config_.qp_oracle_tolerance) ||
            config_.qp_oracle_tolerance < 0.0 ||
            !std::isfinite(config_.uncertainty_sigma) ||
            config_.uncertainty_sigma < 0.0 ||
            !std::isfinite(config_.add_reference_distance_m) ||
            config_.add_reference_distance_m <= 0.0 ||
            !std::isfinite(config_.reference_distance_m) ||
            config_.reference_distance_m < config_.add_reference_distance_m ||
            !std::isfinite(config_.initial_position_variance_m2) ||
            config_.initial_position_variance_m2 < 0.0 ||
            !std::isfinite(config_.initial_velocity_variance_m2) ||
            config_.initial_velocity_variance_m2 < 0.0 ||
            !std::isfinite(config_.maximum_range_aoi_s) ||
            config_.maximum_range_aoi_s < 0.0 ||
            !std::isfinite(
                config_.maximum_reference_position_eigenvalue_m2) ||
            config_.maximum_reference_position_eigenvalue_m2 < 0.0 ||
            !std::isfinite(config_.maximum_posterior_eigenvalue_m2) ||
            config_.maximum_posterior_eigenvalue_m2 < 0.0 ||
            !std::isfinite(config_.minimum_range_quality) ||
            config_.minimum_range_quality < 0.0 ||
            !std::isfinite(config_.estimator_acceleration_variance) ||
            config_.estimator_acceleration_variance < 0.0 ||
            !std::isfinite(config_.sensor_radius_m) ||
            config_.sensor_radius_m <= 0.0 ||
            !std::isfinite(config_.coverage_inner_radius_m) ||
            config_.coverage_inner_radius_m < 0.0 ||
            config_.coverage_inner_radius_m >= config_.sensor_radius_m ||
            !std::isfinite(config_.coverage_half_angle_rad) ||
            config_.coverage_half_angle_rad <= 0.0 ||
            config_.coverage_half_angle_rad > M_PI ||
            !std::isfinite(config_.certified_error_bound_m) ||
            config_.certified_error_bound_m < 0.0 ||
            !std::isfinite(
                config_.certified_shadow_single_position_support_m) ||
            config_.certified_shadow_single_position_support_m < 0.0 ||
            !std::isfinite(
                config_.certified_shadow_single_velocity_support_mps) ||
            config_.certified_shadow_single_velocity_support_mps < 0.0 ||
            !std::isfinite(
                config_.certified_shadow_relative_position_support_m) ||
            config_.certified_shadow_relative_position_support_m < 0.0 ||
            !std::isfinite(
                config_.certified_shadow_relative_velocity_support_mps) ||
            config_.certified_shadow_relative_velocity_support_mps < 0.0 ||
            !std::isfinite(
                config_.maximum_accepted_range_innovation_m) ||
            config_.maximum_accepted_range_innovation_m <= 0.0 ||
            !std::isfinite(config_.range_noise_std_m) ||
            config_.range_noise_std_m < 0.0 ||
            !std::isfinite(config_.range_dropout_probability) ||
            config_.range_dropout_probability < 0.0 ||
            config_.range_dropout_probability > 1.0 ||
            (config_.distance_range_availability.enabled &&
             config_.range_dropout_probability != 0.0) ||
            (config_.cbf2026_uwb_channel.enabled &&
             config_.range_dropout_probability != 0.0) ||
            (config_.distance_range_availability.enabled &&
             config_.cbf2026_uwb_channel.enabled) ||
            !std::isfinite(config_.axis_velocity_limit_mps) ||
            config_.axis_velocity_limit_mps < 0.0 ||
            !std::isfinite(config_.axis_velocity_cbf_gain) ||
            config_.axis_velocity_cbf_gain <= 0.0 ||
            !std::isfinite(config_.normalized_range_innovation_gate_sigma) ||
            config_.normalized_range_innovation_gate_sigma < 0.0 ||
            !std::isfinite(config_.position_gain) ||
            config_.position_gain < 0.0 ||
            !std::isfinite(config_.velocity_gain) ||
            config_.velocity_gain < 0.0 ||
            config_.gamma_feedback_homotopy_segments == 0 ||
            !std::isfinite(config_.gamma_feedback_tolerance) ||
            config_.gamma_feedback_tolerance < 0.0 ||
            (config_.predictive_gamma_tau_mps2.has_value() &&
             (!std::isfinite(*config_.predictive_gamma_tau_mps2) ||
              *config_.predictive_gamma_tau_mps2 < 0.0)) ||
            (config_.gamma_feedback_selection ==
                 GammaFeedbackSelectionMode::LeastIntervention &&
             !config_.predictive_gamma_tau_mps2.has_value())) {
            throw std::invalid_argument("invalid GrandFinale safety configuration");
        }
        config_.cbf2026_uwb_channel.validate();
        supervisor_.initializeTopology(std::move(initial_topology), 1);
    }

    GrandFinaleStageZero initializeStageZero() {
        GrandFinaleStageZero result;
        if (stage_zero_initialized_) {
            result.reason = "stage_zero_already_initialized";
            return result;
        }
        swarm_.prepareCertifiedControlStep(
            config_.boundary.policy!=BoundaryPolicy::None);
        applyDeterministicRangeBatch();
        const JointEstimateSnapshot snapshot = reconstructEstimateForAudit();
        observeCoverageSnapshot(snapshot);
        if (!config_.skip_legacy_swarm_ground_truth_grid) {
            swarm_.observeGridWorldAtCurrentState();
        }
        stage_zero_initialized_ = true;
        result.initialized = true;
        result.reason = "initialized";
        result.estimator_version = estimatorVersion();
        result.truth_coverage = coverage_.truthFraction();
        result.certified_coverage = coverage_.certifiedFraction();
        return result;
    }

    GrandFinaleSwarmStep step() {
        const auto step_wall_started = std::chrono::steady_clock::now();
        GrandFinaleSwarmStep metrics;
        metrics.mode = supervisor_.mode();
        metrics.topology_version = supervisor_.topologyVersion();
        metrics.estimator_version_before = estimatorVersion();
        swarm_.prepareCertifiedControlStep(
            config_.boundary.policy!=BoundaryPolicy::None);
        const JointEstimateSnapshot snapshot = reconstructEstimateForAudit();
        const std::uint64_t snapshot_version = estimatorVersion();
        auto task_nominal = nominal_override_.has_value()
            ? *nominal_override_
            : nominalControls(metrics.mode, snapshot);
        if (config_.boundary.policy==BoundaryPolicy::SoftSearchRetention) {
            const auto soft_rows=boundarySoftRows(snapshot);
            for (NodeId owner : mobile_ids_) {
                const auto selected=boundary_soft_selector_.solve({
                    config_.solver_profile,owner,task_nominal.at(owner),
                    config_.acceleration_half_box,
                    config_.boundary.soft_slack_weight,soft_rows,
                    config_.residual_tolerance});
                metrics.boundary_soft_nominal.emplace(owner,selected);
                if (selected.nominal_available)
                    task_nominal[owner]=selected.selected_nominal;
            }
        }
        std::vector<CanonicalHardRow> direct_rows;
        std::optional<CanonicalGammaFeedbackBatchResult> feedback_batch_holder;
        const std::vector<CanonicalHardRow>* rows_ptr = nullptr;
        const std::map<NodeId, Eigen::Vector2d>* selected_nominal_ptr = nullptr;
        if (config_.direct_hocbf_qp) {
            try {
                direct_rows = buildCanonicalHardRows(
                    hardRowRequest(snapshot, supervisor_.topology()));
            } catch (...) {
                metrics.reason = "snapshot_robust_hard_row_invalid";
                return metrics;
            }
            rows_ptr = &direct_rows;
            selected_nominal_ptr = &task_nominal;
        } else {
            const CanonicalGammaFeedbackConfig feedback_config{
                config_.acceleration_half_box,
                config_.gamma_feedback_homotopy_segments,
                config_.gamma_feedback_selection,
                config_.predictive_gamma_tau_mps2,
                config_.gamma_feedback_tolerance,
                config_.tau_margin_gate_enabled,
                1.0,
                config_.tau_family_predict?&limiting_family_memory_:nullptr,
                config_.tau_analytic_first_order,
                config_.nominal_throttle_enabled,
                config_.throttle_gamma_th_mps2,
                config_.throttle_gamma_floor_mps2,
                config_.nominal_speed_saturation_mps,
                config_.throttle_v2_enabled,
                config_.throttle_v2_endpoint_family};
            if (config_.tau_family_predict)
                limiting_family_memory_.clear();
            CanonicalGammaFeedbackEvaluationContext feedback_context;
            auto feedback_batch=evaluateCanonicalGammaFeedbackBatch(
                snapshot,task_nominal,feedback_config,config_.dt_s,
                config_.estimator_acceleration_variance,
                [&](const JointEstimateSnapshot& value) {
                    return hardRowRequest(value,supervisor_.topology());
                },feedback_context);
            throttle_telemetry_active=feedback_batch.throttle_active;
            throttle_telemetry_s=feedback_batch.throttle_s;
            throttle_telemetry_min_gamma=feedback_batch.throttle_min_gamma;
            throttle_telemetry_owner=feedback_batch.throttle_limiting_owner;
            throttle_telemetry_v2_active=feedback_batch.throttle_v2_active;
            throttle_telemetry_v2_endpoint_s=
                feedback_batch.throttle_v2_endpoint_s;
            throttle_telemetry_v2_endpoint_signal=
                feedback_batch.throttle_v2_endpoint_signal;
            if (config_.tau_family_predict)
                for (const auto& [owner,selection]:feedback_batch.selections)
                    if (!selection.dominant_row.empty())
                        limiting_family_memory_[owner]=task11bRowFamilyBase(
                            selection.dominant_row);
            metrics.gamma_policy_work=feedback_batch.work;
            metrics.compute_profile.merge(feedback_batch.compute_profile);
            if (!feedback_batch.valid) {
                std::ostringstream detail_os;
                for (NodeId owner : mobile_ids_) {
                    if (feedback_batch.stages.count(owner) != 0) continue;
                    const auto cur = solveCanonicalGammaStar(
                        feedback_batch.current_rows, owner, config_.acceleration_half_box);
                    detail_os << "failed_owner=" << owner << " gamma=" << cur.gamma
                              << " u_mm=(" << cur.accelX << "," << cur.accelY << ")";
                    const Eigen::Vector2d u_mm(cur.accelX, cur.accelY);
                    for (const auto& r : feedback_batch.current_rows) {
                        if (r.owner != owner) continue;
                        const double m = r.margin(u_mm);
                        if (m <= cur.gamma + 0.5) {
                            detail_os << " [row=" << r.id << " m=" << m
                                      << " h=" << r.barrier_h << " psi1=" << r.barrier_psi1
                                      << " rho_v=" << r.velocity_uncertainty_reserve_mps << "]";
                        }
                    }
                    break;
                }
                metrics.failure_detail = detail_os.str();
                metrics.reason=feedback_batch.reason==
                        "current_canonical_row_rebuild_failed"
                    ? "snapshot_robust_hard_row_invalid"
                    : feedback_batch.reason;
                return metrics;
            }
            for (NodeId owner : mobile_ids_) {
                const auto& stage=feedback_batch.stages.at(owner);
                const auto& selected=feedback_batch.selections.at(owner);
                metrics.gamma_feedback.emplace(owner,
                    GrandFinaleGammaFeedbackDiagnostic{
                        stage.current_gamma,
                        selected.nominal_predicted_gamma,
                        selected.maximum_margin_candidate_predicted_gamma,
                        selected.selected_predicted_gamma,
                        selected.controllable_predicted_gamma_range,
                        stage.task_projection,
                        stage.maximum_margin_control,
                        selected.selected_control,
                        selected.intervened,
                        selected.selected_candidate_index,
                        selected.tau_attainment_valid,
                        selected.tau_attained,
                        selected.dominant_row,
                        selected.fallback_reason});
            }
            feedback_batch_holder.emplace(std::move(feedback_batch));
            rows_ptr = &feedback_batch_holder->current_rows;
            selected_nominal_ptr = &feedback_batch_holder->selected_controls;
        }
        const auto& rows = *rows_ptr;
        const auto& selected_nominal = *selected_nominal_ptr;
        std::map<int, Eigen::Vector2d> applied;

        // Evaluate gamma_i* telemetry OUTSIDE QP timing in direct HOCBF-QP mode
        // using 100% lossless exact interval pruning over U_a = [-a_max, a_max]^2.
        if (config_.direct_hocbf_qp) {
            const double a_box = config_.acceleration_half_box;
            metrics.per_uav_gamma_star.reserve(mobile_ids_.size());
            for (NodeId owner : mobile_ids_) {
                double min_upper = std::numeric_limits<double>::infinity();
                for (const auto& r : rows) {
                    if (r.owner != owner || !r.participates_in_gamma) continue;
                    const double rad = a_box * (std::abs(r.control_coefficient.x()) + std::abs(r.control_coefficient.y()));
                    min_upper = std::min(min_upper, r.constant + rad);
                }
                std::vector<CanonicalHardRow> pruned;
                pruned.reserve(16);
                for (const auto& r : rows) {
                    if (r.owner != owner || !r.participates_in_gamma) continue;
                    const double rad = a_box * (std::abs(r.control_coefficient.x()) + std::abs(r.control_coefficient.y()));
                    if (r.constant - rad <= min_upper + 1.0e-9) {
                        pruned.push_back(r);
                    }
                }
                const auto g = solveCanonicalGammaStar(pruned, owner, a_box);
                if (g.valid && std::isfinite(g.gamma)) {
                    metrics.per_uav_gamma_star.push_back(g.gamma);
                    metrics.step_min_gamma_star = std::min(
                        metrics.step_min_gamma_star, g.gamma);
                    if (g.gamma < 0.0) {
                        ++metrics.step_gamma_negative_count;
                    }
                }
            }
        }

        const auto build_controls = [&]()
            -> std::optional<Swarm::CertifiedControlBatch> {
                for (NodeId owner : mobile_ids_) {
                    const auto qp_start = std::chrono::steady_clock::now();
                    const CanonicalQpResult result = controller_.solve(
                        CanonicalQpRequest{
                            config_.solver_profile, owner,
                            snapshot_version, supervisor_.topologyVersion(),
                            supervisor_.mode(), selected_nominal.at(owner),
                            config_.acceleration_half_box, rows,
                            config_.residual_tolerance,
                            config_.speed_initial_set_truth_gate});
                    const double uav_qp_wall = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - qp_start).count();
                    metrics.qp_wall_s += uav_qp_wall;
                    metrics.qp_solve_only_wall_s += result.solver_solve_wall_s;
                    metrics.per_uav_qp_solve_s.push_back(result.solver_solve_wall_s);
                    metrics.per_uav_qp_total_s.push_back(uav_qp_wall);
                    const bool steady=result.solver_instance_reused;
                    metrics.compute_profile.record(
                        Task10p11ComputePhase::FinalQp,
                        uav_qp_wall,
                        steady);
                    metrics.compute_profile.record(
                        Task10p11ComputePhase::ExactHardProjection,
                        result.exact_projection_wall_s,steady);
                    metrics.compute_profile.record(
                        Task10p11ComputePhase::SolverInitialization,
                        result.solver_initialization_wall_s,steady);
                    metrics.compute_profile.record(
                        Task10p11ComputePhase::SolverModelUpdate,
                        result.solver_model_update_wall_s,steady);
                    metrics.compute_profile.record(
                        Task10p11ComputePhase::RobustQpSolve,
                        result.solver_solve_wall_s,steady);
                    metrics.compute_profile.record(
                        Task10p11ComputePhase::ResidualTokenAudit,
                        result.residual_token_audit_wall_s,steady);
                    if (!controlMayBeApplied(
                            result, snapshot_version,
                            supervisor_.topologyVersion(), supervisor_.mode())) {
                        if (config_.direct_hocbf_qp &&
                            result.failure_reason == "hard_polytope_empty" &&
                            config_.allow_emergency_fallback) {
                            const auto cur = solveCanonicalGammaStar(
                                rows, owner, config_.acceleration_half_box);
                            if (cur.valid && std::isfinite(cur.accelX) && std::isfinite(cur.accelY)) {
                                applied[static_cast<int>(owner)] = Eigen::Vector2d(cur.accelX, cur.accelY);
                                ++metrics.step_emergency_fallback_count;
                                continue;
                            }
                        }
                        if (config_.direct_hocbf_qp) {
                            metrics.reason = "qp_infeasible:" + result.failure_reason;
                            std::ostringstream detail_os;
                            const auto cur = solveCanonicalGammaStar(
                                rows, owner, config_.acceleration_half_box);
                            detail_os << "failed_owner=" << owner
                                      << " qp_reason=" << result.failure_reason
                                      << " gamma=" << cur.gamma
                                      << " u_mm=(" << cur.accelX << "," << cur.accelY << ")";
                            const Eigen::Vector2d u_ref =
                                (cur.valid && std::isfinite(cur.accelX) && std::isfinite(cur.accelY))
                                    ? Eigen::Vector2d(cur.accelX, cur.accelY)
                                    : selected_nominal.at(owner);
                            const double thresh = (cur.valid && std::isfinite(cur.gamma))
                                ? (cur.gamma + 0.5)
                                : 0.5;
                            std::vector<std::pair<double, const CanonicalHardRow*>> tight;
                            for (const auto& r : rows) {
                                if (r.owner != owner) continue;
                                tight.push_back({r.margin(u_ref), &r});
                            }
                            std::sort(
                                tight.begin(), tight.end(),
                                [](const auto& a, const auto& b) { return a.first < b.first; });
                            std::size_t shown = 0;
                            for (const auto& [m, rp] : tight) {
                                if (m <= thresh || shown < 3) {
                                    detail_os << " [row=" << rp->id << " m=" << m
                                              << " h=" << rp->barrier_h
                                              << " psi1=" << rp->barrier_psi1
                                              << " rho_v=" << rp->velocity_uncertainty_reserve_mps
                                              << "]";
                                    if (++shown >= 6) break;
                                }
                            }
                            metrics.failure_detail = detail_os.str();
                        } else {
                            metrics.reason = result.failure_reason;
                        }
                        return std::nullopt;
                    }
                    if (result.exact_oracle_error >
                        config_.qp_oracle_tolerance) {
                        metrics.reason = "exact_qp_oracle_mismatch";
                        return std::nullopt;
                    }
                    applied[static_cast<int>(owner)] = result.control;
                    metrics.minimum_hard_residual = std::min(
                        metrics.minimum_hard_residual,
                        result.minimum_hard_residual);
                    for (const auto& row:rows) {
                        if (row.owner!=owner) continue;
                        if (row.kind==CanonicalHardRowKind::
                                PlantSpeedAppliedControl) {
                            metrics.minimum_plant_speed_applied_control_residual=
                                std::min(
                                    metrics.minimum_plant_speed_applied_control_residual,
                                    row.margin(result.control));
                        } else if (row.kind==CanonicalHardRowKind::Collision) {
                            metrics.minimum_collision_h=std::min(
                                metrics.minimum_collision_h,row.barrier_h);
                            metrics.minimum_collision_psi1=std::min(
                                metrics.minimum_collision_psi1,row.barrier_psi1);
                            metrics.minimum_collision_residual=std::min(
                                metrics.minimum_collision_residual,
                                row.margin(result.control));
                        } else if (row.kind==
                                CanonicalHardRowKind::ReferenceDistance) {
                            metrics.minimum_reference_h=std::min(
                                metrics.minimum_reference_h,row.barrier_h);
                            metrics.minimum_reference_psi1=std::min(
                                metrics.minimum_reference_psi1,row.barrier_psi1);
                            metrics.minimum_reference_residual=std::min(
                                metrics.minimum_reference_residual,
                                row.margin(result.control));
                        }
                    }
                }
                return applied;
            };
        auto certified_controls = build_controls();
        if (certified_controls.has_value() &&
            config_.plant_wind_disturbance_mps2.squaredNorm() > 0.0) {
            for (auto& [cid, acc] : *certified_controls) {
                (void)cid;
                acc += config_.plant_wind_disturbance_mps2;
            }
        }
        const auto physical_started=std::chrono::steady_clock::now();
        const auto physical = swarm_.applyCertifiedControlsAndAdvance(
            config_.dt_s, certified_controls, yaw_rate_override_,
            config_.speed_limit_mps>0.0
                ?std::optional<double>(config_.speed_limit_mps)
                :std::nullopt,(config_.speed_preflight_demoted||config_.speed_rows_removed)?std::optional<double>(config_.speed_preflight_fuse_mps):std::nullopt,
            !config_.skip_legacy_swarm_ground_truth_grid);
        metrics.compute_profile.record(
            Task10p11ComputePhase::PlantPreflightZoh,
            std::chrono::duration<double>(
                std::chrono::steady_clock::now()-physical_started).count(),true);
        metrics.advanced = physical.advanced;
        metrics.updated_truth_cells = physical.updated_truth_cells;
        if (!physical.advanced) {
            if (metrics.reason.empty()) metrics.reason = physical.reason;
            return metrics;
        }

        const auto estimator_started=std::chrono::steady_clock::now();
        for (NodeId owner : mobile_ids_) {
            propagateEstimatorLocal(
                owner, applied.at(static_cast<int>(owner)), config_.dt_s,
                config_.estimator_acceleration_variance);
        }
        applyDeterministicRangeBatch();
        const double estimator_elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now()-estimator_started).count();
        metrics.estimator_wall_s = estimator_elapsed;
        metrics.scheduled_range_packet_count = last_scheduled_range_count_;
        metrics.accepted_range_packet_count = last_accepted_range_batch_audit_.size();
        metrics.compute_profile.record(
            Task10p11ComputePhase::OnlineEstimator,
            estimator_elapsed, true);
        const JointEstimateSnapshot after = reconstructEstimateForAudit();
        metrics.outside_observer_new_truth_cells = observeCoverageSnapshot(
            after, &metrics.per_uav_observe_sector_s, &metrics.observe_truth_wall_s);
        metrics.certified_control_count = applied.size();
        for (const auto& [id, control] : applied)
            metrics.applied_controls[static_cast<NodeId>(id)] = control;
        if (yaw_rate_override_.has_value()) {
            for (const auto& [id,rate] : *yaw_rate_override_)
                metrics.applied_yaw_rates_radps[static_cast<NodeId>(id)]=rate;
        }
        metrics.estimator_version_after = estimatorVersion();
        metrics.truth_coverage = coverage_.truthFraction();
        metrics.certified_coverage = coverage_.certifiedFraction();
        metrics.reason = "advanced";
        if (metrics.mode == SupervisorMode::Union &&
            pending_proposal_.has_value()) {
            ++union_control_cycles_;
        }
        metrics.tick_wall_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - step_wall_started).count();
        return metrics;
    }

    GrandFinaleSwarmStep stepWithNominal(
        const std::map<NodeId, Eigen::Vector2d>& nominal) {
        GrandFinaleSwarmStep rejected;
        rejected.mode = supervisor_.mode();
        rejected.topology_version = supervisor_.topologyVersion();
        rejected.estimator_version_before = estimatorVersion();
        if (nominal.size() != mobile_ids_.size()) {
            rejected.reason = "primitive_nominal_incomplete";
            return rejected;
        }
        for (const auto& [id, control] : nominal) {
            if (std::find(mobile_ids_.begin(), mobile_ids_.end(), id) ==
                    mobile_ids_.end() ||
                !control.allFinite() ||
                control.cwiseAbs().maxCoeff() >
                    config_.acceleration_half_box + 1.0e-12) {
                rejected.reason = "primitive_nominal_invalid";
                return rejected;
            }
        }
        nominal_override_ = nominal;
        try {
            GrandFinaleSwarmStep result = step();
            nominal_override_.reset();
            return result;
        } catch (...) {
            nominal_override_.reset();
            throw;
        }
    }

    GrandFinaleNominalOnlyDiagnosticStep stepNominalOnlyCausalDiagnostic(
        const std::map<NodeId,Eigen::Vector2d>& nominal,
        const std::map<NodeId,double>& yaw_rates) {
        GrandFinaleNominalOnlyDiagnosticStep result;
        if (!stage_zero_initialized_) {
            result.reason="stage_zero_not_initialized";
            return result;
        }
        if (nominal.size()!=mobile_ids_.size() ||
            yaw_rates.size()!=mobile_ids_.size()) {
            result.reason="nominal_only_incomplete";
            return result;
        }
        for (NodeId owner:mobile_ids_) {
            const auto control=nominal.find(owner);
            const auto yaw=yaw_rates.find(owner);
            if (control==nominal.end() || yaw==yaw_rates.end() ||
                !control->second.allFinite() || !std::isfinite(yaw->second) ||
                std::abs(yaw->second)>config_.maximum_yaw_rate_radps+1e-12) {
                result.reason="nominal_only_invalid";
                return result;
            }
        }

        swarm_.prepareCertifiedControlStep(
            config_.boundary.policy!=BoundaryPolicy::None);
        const JointEstimateSnapshot snapshot=reconstructEstimateForAudit();
        const std::uint64_t snapshot_version=estimatorVersion();
        std::vector<CanonicalHardRow> full_rows;
        try {
            full_rows=buildCanonicalHardRows(
                hardRowRequest(snapshot,supervisor_.topology()));
        } catch (...) {
            result.reason="snapshot_robust_hard_row_invalid";
            return result;
        }
        result.full_hard_row_count=full_rows.size();
        std::vector<CanonicalHardRow> restricted_rows;
        for (const auto& row:full_rows)
            if (row.kind==CanonicalHardRowKind::PlantSpeedAppliedControl ||
                row.kind==CanonicalHardRowKind::InputBox)
                restricted_rows.push_back(row);
        result.restricted_row_count=restricted_rows.size();

        for (NodeId owner:mobile_ids_) {
            const auto gamma=solveCanonicalGammaStar(
                full_rows,owner,config_.acceleration_half_box);
            result.current_gamma[owner]=gamma.valid
                ?gamma.gamma:-std::numeric_limits<double>::infinity();
        }
        const CanonicalGammaFeedbackConfig maximum_config{
            config_.acceleration_half_box,
            config_.gamma_feedback_homotopy_segments,
            GammaFeedbackSelectionMode::MaximumPredictedMargin,
            std::nullopt,config_.gamma_feedback_tolerance};
        CanonicalGammaFeedbackEvaluationContext feedback_context;
        const auto predicted=evaluateCanonicalGammaFeedbackBatch(
            snapshot,nominal,maximum_config,config_.dt_s,
            config_.estimator_acceleration_variance,
            [&](const JointEstimateSnapshot& value) {
                return hardRowRequest(value,supervisor_.topology());
            },feedback_context);
        for (NodeId owner:mobile_ids_) {
            const auto found=predicted.selections.find(owner);
            result.local_maximum_predicted_gamma[owner]=
                predicted.valid && found!=predicted.selections.end()
                ?found->second.selected_predicted_gamma
                :std::numeric_limits<double>::quiet_NaN();
        }

        Swarm::CertifiedControlBatch applied;
        for (NodeId owner:mobile_ids_) {
            const auto qp=controller_.solve({
                config_.solver_profile,owner,snapshot_version,
                supervisor_.topologyVersion(),supervisor_.mode(),
                nominal.at(owner),config_.acceleration_half_box,
                restricted_rows,config_.residual_tolerance});
            if (!controlMayBeApplied(qp,snapshot_version,
                    supervisor_.topologyVersion(),supervisor_.mode()) ||
                qp.exact_oracle_error>config_.qp_oracle_tolerance) {
                result.reason=qp.failure_reason.empty()
                    ?"nominal_only_restricted_qp_failed":qp.failure_reason;
                return result;
            }
            applied[static_cast<int>(owner)]=qp.control;
            result.applied_controls[owner]=qp.control;
            result.minimum_restricted_residual=std::min(
                result.minimum_restricted_residual,
                minimumCanonicalOwnerResidual(
                    restricted_rows,owner,qp.control));
            for (const auto& row:restricted_rows)
                if (row.owner==owner &&
                    row.kind==CanonicalHardRowKind::PlantSpeedAppliedControl)
                    result.minimum_plant_speed_applied_control_residual=std::min(
                        result.minimum_plant_speed_applied_control_residual,
                        row.margin(qp.control));
            result.minimum_full_hard_residual=std::min(
                result.minimum_full_hard_residual,
                minimumCanonicalOwnerResidual(full_rows,owner,qp.control));
        }
        std::map<int,double> yaw_batch;
        for (const auto& [owner,rate]:yaw_rates)
            yaw_batch[static_cast<int>(owner)]=rate;
        const auto physical=swarm_.applyCertifiedControlsAndAdvance(
            config_.dt_s,applied,yaw_batch,
            config_.speed_limit_mps>0.0
                ?std::optional<double>(config_.speed_limit_mps)
                :std::nullopt,(config_.speed_preflight_demoted||config_.speed_rows_removed)?std::optional<double>(config_.speed_preflight_fuse_mps):std::nullopt,
            !config_.skip_legacy_swarm_ground_truth_grid);
        if (!physical.advanced) {
            result.reason=physical.reason;
            return result;
        }
        for (NodeId owner:mobile_ids_)
            propagateEstimatorLocal(owner,
                applied.at(static_cast<int>(owner)),config_.dt_s,
                config_.estimator_acceleration_variance);
        applyDeterministicRangeBatch();
        const auto after=reconstructEstimateForAudit();
        observeCoverageSnapshot(after);
        result.truth_coverage=coverage_.truthFraction();
        result.certified_coverage=coverage_.certifiedFraction();
        result.advanced=true;
        result.reason="nominal_only_causal_advanced";
        return result;
    }

    GrandFinaleSwarmStep stepWithNominalAndYawRates(
        const std::map<NodeId, Eigen::Vector2d>& nominal,
        const std::map<NodeId, double>& yaw_rates) {
        GrandFinaleSwarmStep rejected;
        rejected.mode = supervisor_.mode();
        rejected.topology_version = supervisor_.topologyVersion();
        rejected.estimator_version_before = estimatorVersion();
        if (yaw_rates.size()!=mobile_ids_.size()) {
            rejected.reason="yaw_rate_batch_incomplete";
            return rejected;
        }
        for (const auto& [id,rate] : yaw_rates) {
            if (std::find(mobile_ids_.begin(),mobile_ids_.end(),id)==
                    mobile_ids_.end() || !std::isfinite(rate) ||
                std::abs(rate)>config_.maximum_yaw_rate_radps+1.0e-12) {
                rejected.reason="yaw_rate_batch_invalid";
                return rejected;
            }
        }
        yaw_rate_override_=std::map<int,double>{};
        for (const auto& [id,rate] : yaw_rates)
            (*yaw_rate_override_)[static_cast<int>(id)]=rate;
        try {
            GrandFinaleSwarmStep result=stepWithNominal(nominal);
            yaw_rate_override_.reset();
            return result;
        } catch (...) {
            yaw_rate_override_.reset();
            throw;
        }
    }

    GrandFinaleSwarmStep stepWithDynamicPairCertifiedControls(
        const DynamicPairCertifiedControlRequest& request,
        const std::map<NodeId, double>& yaw_rates,
        std::uint64_t expected_estimator_version,
        std::uint64_t expected_topology_version) {
        GrandFinaleSwarmStep metrics;
        metrics.mode = supervisor_.mode();
        metrics.topology_version = supervisor_.topologyVersion();
        metrics.estimator_version_before = estimatorVersion();
        metrics.dynamic_pair.attempted = true;
        metrics.dynamic_pair.pair_base_id = request.pair_base_id;
        metrics.dynamic_pair.first_owner = request.first_owner;
        metrics.dynamic_pair.second_owner = request.second_owner;
        metrics.dynamic_pair.transfer_interval_lower_mps2 =
            request.transfer_interval_lower_mps2;
        metrics.dynamic_pair.transfer_interval_upper_mps2 =
            request.transfer_interval_upper_mps2;
        metrics.dynamic_pair.selected_transfer_mps2 = request.transfer_mps2;
        if (yaw_rates.size() != mobile_ids_.size()) {
            metrics.reason = "yaw_rate_batch_incomplete";
            metrics.dynamic_pair.reason = metrics.reason;
            return metrics;
        }
        for (const auto& [id, rate] : yaw_rates) {
            if (std::find(mobile_ids_.begin(), mobile_ids_.end(), id) ==
                    mobile_ids_.end() || !std::isfinite(rate) ||
                std::abs(rate) > config_.maximum_yaw_rate_radps + 1e-12) {
                metrics.reason = "yaw_rate_batch_invalid";
                metrics.dynamic_pair.reason = metrics.reason;
                return metrics;
            }
        }

        swarm_.prepareCertifiedControlStep(
            config_.boundary.policy!=BoundaryPolicy::None);
        const JointEstimateSnapshot snapshot = reconstructEstimateForAudit();
        const std::uint64_t snapshot_version = estimatorVersion();
        if (snapshot_version != expected_estimator_version ||
            supervisor_.topologyVersion() != expected_topology_version ||
            supervisor_.mode() != SupervisorMode::Search ||
            pending_proposal_.has_value() || supervisor_.transitionPending()) {
            metrics.reason = "dynamic_pair_control_epoch_stale";
            metrics.dynamic_pair.reason = metrics.reason;
            return metrics;
        }
        std::vector<CanonicalHardRow> rows;
        try {
            rows = buildCanonicalHardRows(
                hardRowRequest(snapshot, supervisor_.topology()));
        } catch (...) {
            metrics.reason = "snapshot_robust_hard_row_invalid";
            metrics.dynamic_pair.reason = metrics.reason;
            return metrics;
        }
        const auto audit = auditDynamicPairCertifiedControls(
            rows, mobile_ids_, config_.acceleration_half_box,
            config_.residual_tolerance, request);
        metrics.dynamic_pair.reason = audit.reason;
        metrics.dynamic_pair.minimum_local_residual_mps2 =
            audit.minimum_local_residual_mps2;
        metrics.dynamic_pair.limiting_owner = audit.limiting_owner;
        metrics.dynamic_pair.limiting_row_id = audit.limiting_row_id;
        metrics.dynamic_pair.dynamic_pair_local_sum_residual_mps2 =
            audit.dynamic_pair_local_sum_residual_mps2;
        metrics.dynamic_pair.once_reserve_full_pair_residual_mps2 =
            audit.once_reserve_full_pair_residual_mps2;
        if (!audit.valid) {
            metrics.reason = audit.reason;
            return metrics;
        }

        Swarm::CertifiedControlBatch applied;
        for (const auto& [owner, control] : request.controls)
            applied[static_cast<int>(owner)] = control;
        metrics.minimum_hard_residual = audit.minimum_local_residual_mps2;
        std::vector<const CanonicalHardRow*> selected_pair_rows;
        for (const CanonicalHardRow& row : rows) {
            if (dynamicPairBaseId(row.id) == request.pair_base_id)
                selected_pair_rows.push_back(&row);
        }
        std::sort(selected_pair_rows.begin(), selected_pair_rows.end(),
            [](const auto* left, const auto* right) {
                return left->owner < right->owner;
            });
        for (const CanonicalHardRow& row : rows) {
            const auto control = request.controls.find(row.owner);
            double residual = row.margin(control->second);
            if (selected_pair_rows.size() == 2 &&
                row.id == selected_pair_rows[0]->id)
                residual += request.transfer_mps2;
            if (selected_pair_rows.size() == 2 &&
                row.id == selected_pair_rows[1]->id)
                residual -= request.transfer_mps2;
            if (row.kind == CanonicalHardRowKind::PlantSpeedAppliedControl) {
                metrics.minimum_plant_speed_applied_control_residual = std::min(
                    metrics.minimum_plant_speed_applied_control_residual,
                    residual);
            } else if (row.kind == CanonicalHardRowKind::Collision) {
                metrics.minimum_collision_h = std::min(
                    metrics.minimum_collision_h, row.barrier_h);
                metrics.minimum_collision_psi1 = std::min(
                    metrics.minimum_collision_psi1, row.barrier_psi1);
                metrics.minimum_collision_residual = std::min(
                    metrics.minimum_collision_residual, residual);
            } else if (row.kind == CanonicalHardRowKind::ReferenceDistance) {
                metrics.minimum_reference_h = std::min(
                    metrics.minimum_reference_h, row.barrier_h);
                metrics.minimum_reference_psi1 = std::min(
                    metrics.minimum_reference_psi1, row.barrier_psi1);
                metrics.minimum_reference_residual = std::min(
                    metrics.minimum_reference_residual, residual);
            }
        }
        std::map<int, double> yaw_batch;
        for (const auto& [owner, rate] : yaw_rates)
            yaw_batch[static_cast<int>(owner)] = rate;
        const auto physical_started = std::chrono::steady_clock::now();
        const auto physical = swarm_.applyCertifiedControlsAndAdvance(
            config_.dt_s, applied, yaw_batch,
            config_.speed_limit_mps > 0.0
                ? std::optional<double>(config_.speed_limit_mps)
                : std::nullopt,(config_.speed_preflight_demoted||config_.speed_rows_removed)?std::optional<double>(config_.speed_preflight_fuse_mps):std::nullopt,
            !config_.skip_legacy_swarm_ground_truth_grid);
        metrics.compute_profile.record(
            Task10p11ComputePhase::PlantPreflightZoh,
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - physical_started).count(),
            true);
        metrics.advanced = physical.advanced;
        metrics.updated_truth_cells = physical.updated_truth_cells;
        if (!physical.advanced) {
            metrics.reason = physical.reason;
            metrics.dynamic_pair.reason = physical.reason;
            return metrics;
        }

        const auto estimator_started = std::chrono::steady_clock::now();
        for (NodeId owner : mobile_ids_) {
            propagateEstimatorLocal(
                owner, request.controls.at(owner), config_.dt_s,
                config_.estimator_acceleration_variance);
        }
        applyDeterministicRangeBatch();
        metrics.compute_profile.record(
            Task10p11ComputePhase::OnlineEstimator,
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - estimator_started).count(),
            true);
        const JointEstimateSnapshot after = reconstructEstimateForAudit();
        metrics.outside_observer_new_truth_cells = observeCoverageSnapshot(after);
        metrics.certified_control_count = request.controls.size();
        metrics.applied_controls = request.controls;
        metrics.applied_yaw_rates_radps = yaw_rates;
        metrics.estimator_version_after = estimatorVersion();
        metrics.truth_coverage = coverage_.truthFraction();
        metrics.certified_coverage = coverage_.certifiedFraction();
        metrics.reason = "advanced";
        metrics.dynamic_pair.applied = true;
        metrics.dynamic_pair.reason = "dynamic_pair_control_batch_applied";
        return metrics;
    }

    // Development-campaign-only atomic application path.  It accepts no
    // centralized optimizer object: the caller supplies a 14-owner batch in
    // which only the preregistered conflict component may differ from the
    // independently solved local controls.  This method rebuilds and audits
    // every once-reserve full-pair row before the physical ZOH advance.
    GrandFinaleSwarmStep stepWithDevelopmentFullPairCertifiedControls(
        const std::map<NodeId,Eigen::Vector2d>& controls,
        const std::map<NodeId,double>& yaw_rates,
        std::uint64_t expected_estimator_version,
        std::uint64_t expected_topology_version,
        bool successor_full_pair_verified,
        double successor_minimum_full_row_residual_mps2) {
        GrandFinaleSwarmStep metrics;
        metrics.mode=supervisor_.mode();
        metrics.topology_version=supervisor_.topologyVersion();
        metrics.estimator_version_before=estimatorVersion();
        if (!stage_zero_initialized_ || yaw_rates.size()!=mobile_ids_.size() ||
            !successor_full_pair_verified ||
            !std::isfinite(successor_minimum_full_row_residual_mps2) ||
            successor_minimum_full_row_residual_mps2<
                -config_.residual_tolerance) {
            metrics.reason="development_full_pair_preflight_invalid";
            return metrics;
        }
        for (NodeId owner:mobile_ids_) {
            const auto yaw=yaw_rates.find(owner);
            if (yaw==yaw_rates.end() || !std::isfinite(yaw->second) ||
                std::abs(yaw->second)>
                    config_.maximum_yaw_rate_radps+1.0e-12) {
                metrics.reason="yaw_rate_batch_invalid";
                return metrics;
            }
        }
        swarm_.prepareCertifiedControlStep(
            config_.boundary.policy!=BoundaryPolicy::None);
        const auto snapshot=reconstructEstimateForAudit();
        const auto snapshot_version=estimatorVersion();
        if (snapshot_version!=expected_estimator_version ||
            supervisor_.topologyVersion()!=expected_topology_version ||
            supervisor_.mode()!=SupervisorMode::Search ||
            pending_proposal_.has_value() || supervisor_.transitionPending()) {
            metrics.reason="development_full_pair_control_epoch_stale";
            return metrics;
        }
        std::vector<CanonicalHardRow> rows;
        try {
            rows=buildCanonicalHardRows(
                hardRowRequest(snapshot,supervisor_.topology()));
        } catch (...) {
            metrics.reason="snapshot_robust_hard_row_invalid";
            return metrics;
        }
        const auto audit=auditDevelopmentFullPairCertifiedControls(
            rows,mobile_ids_,config_.acceleration_half_box,
            config_.residual_tolerance,controls);
        if (!audit.valid) {
            metrics.reason=audit.reason;
            return metrics;
        }
        metrics.minimum_hard_residual=audit.minimum_residual_mps2;
        for (const auto& row:rows) {
            if (row.kind==CanonicalHardRowKind::PlantSpeedAppliedControl)
                metrics.minimum_plant_speed_applied_control_residual=std::min(
                    metrics.minimum_plant_speed_applied_control_residual,
                    row.margin(controls.at(row.owner)));
            else if (row.kind==CanonicalHardRowKind::Collision) {
                metrics.minimum_collision_h=std::min(
                    metrics.minimum_collision_h,row.barrier_h);
                metrics.minimum_collision_psi1=std::min(
                    metrics.minimum_collision_psi1,row.barrier_psi1);
            } else if (row.kind==CanonicalHardRowKind::ReferenceDistance) {
                metrics.minimum_reference_h=std::min(
                    metrics.minimum_reference_h,row.barrier_h);
                metrics.minimum_reference_psi1=std::min(
                    metrics.minimum_reference_psi1,row.barrier_psi1);
            }
        }
        Swarm::CertifiedControlBatch applied;
        std::map<int,double> yaw_batch;
        for (const auto& [owner,control]:controls)
            applied[static_cast<int>(owner)]=control;
        for (const auto& [owner,rate]:yaw_rates)
            yaw_batch[static_cast<int>(owner)]=rate;
        const auto physical=swarm_.applyCertifiedControlsAndAdvance(
            config_.dt_s,applied,yaw_batch,
            config_.speed_limit_mps>0.0
                ?std::optional<double>(config_.speed_limit_mps)
                :std::nullopt,(config_.speed_preflight_demoted||config_.speed_rows_removed)?std::optional<double>(config_.speed_preflight_fuse_mps):std::nullopt,
            !config_.skip_legacy_swarm_ground_truth_grid);
        metrics.advanced=physical.advanced;
        metrics.updated_truth_cells=physical.updated_truth_cells;
        if (!physical.advanced) {
            metrics.reason=physical.reason;
            return metrics;
        }
        for (NodeId owner:mobile_ids_)
            propagateEstimatorLocal(owner,controls.at(owner),config_.dt_s,
                config_.estimator_acceleration_variance);
        applyDeterministicRangeBatch();
        const auto after=reconstructEstimateForAudit();
        metrics.outside_observer_new_truth_cells=observeCoverageSnapshot(after);
        metrics.certified_control_count=controls.size();
        metrics.applied_controls=controls;
        metrics.applied_yaw_rates_radps=yaw_rates;
        metrics.estimator_version_after=estimatorVersion();
        metrics.truth_coverage=coverage_.truthFraction();
        metrics.certified_coverage=coverage_.certifiedFraction();
        metrics.reason="development_full_pair_control_batch_applied";
        return metrics;
    }

    bool beginReplacement(
        const DirectedEdge& new_edge,
        const DirectedEdge& old_edge,
        bool update_supervisor_on_rejection = true) {
        if (pending_proposal_.has_value()) return false;
        const TransitionCertificate certificate=auditReplacement(
            new_edge,old_edge);
        last_certification_reason_ = certificate.reason;
        if (!certificate.old_state.valid)
            last_certification_reason_ += ":old:" + certificate.old_state.reason;
        else if (!certificate.union_state.valid)
            last_certification_reason_ += ":union:" + certificate.union_state.reason;
        else if (!certificate.successor_state.valid)
            last_certification_reason_ +=
                ":successor:" + certificate.successor_state.reason;
        if (!certificate.valid) {
            if (update_supervisor_on_rejection) {
                supervisor_.requestReformation(
                    swarm_.robots.front()->runtime, false,
                    certificate.reverse_valid);
            }
            return false;
        }
        supervisor_.requestReformation(
            swarm_.robots.front()->runtime, true,
            certificate.reverse_valid);
        if (!supervisor_.beginMakeBeforeBreak(
                certificate, supervisor_.topologyVersion(),
                estimatorVersion(), swarm_.robots.front()->runtime)) {
            last_certification_reason_ =
                "supervisor_begin_rejected:mode=" +
                std::to_string(static_cast<int>(supervisor_.mode())) +
                ":cert_topology=" +
                std::to_string(certificate.topology_version) +
                ":current_topology=" +
                std::to_string(supervisor_.topologyVersion()) +
                ":cert_estimator=" +
                std::to_string(certificate.estimator_version) +
                ":current_estimator=" +
                std::to_string(estimatorVersion());
            return false;
        }
        pending_proposal_ = TransitionProposal{
            certificate.old_edges,new_edge,old_edge,
            certificate.topology_version,certificate.estimator_version};
        pending_certificate_ = certificate;
        union_control_cycles_ = 0;
        return true;
    }

    TransitionCertificate auditReplacement(
        const DirectedEdge& new_edge,const DirectedEdge& old_edge) {
        const JointEstimateSnapshot snapshot=reconstructEstimateForAudit();
        const TransitionProposal proposal{
            supervisor_.topology(),new_edge,old_edge,
            supervisor_.topologyVersion(),estimatorVersion()};
        return TransitionCertifier{}.certify(
            proposal,certificationContext(snapshot,{new_edge}),
            !config_.minimal_runtime_gating);
    }

    // Read-only necessary admission test for a finite conversion plan at ONE
    // estimate. It does not predict motion or admit any edge. The executor must
    // still re-certify each make and each post-union break with a fresh state.
    std::vector<TransitionCertificate> auditReplacementPlan(
        const std::vector<std::pair<DirectedEdge,DirectedEdge>>& replacements) {
        const auto snapshot=reconstructEstimateForAudit();
        std::vector<DirectedEdge> additions;
        for (const auto& pair:replacements) additions.push_back(pair.first);
        const auto context=certificationContext(snapshot,additions);
        auto edges=supervisor_.topology();
        std::vector<TransitionCertificate> result;
        for (const auto& pair:replacements) {
            result.push_back(TransitionCertifier{}.certify(
                {edges,pair.first,pair.second,context.topology_version,
                 context.estimator_version},context,
                !config_.minimal_runtime_gating));
            if (!result.back().valid) break;
            edges=result.back().successor_edges;
        }
        return result;
    }

    GrandFinaleProposalResult proposeAndBegin(TopologyRequest request) {
        GrandFinaleProposalResult result;
        request.old_edges = supervisor_.topology();
        const std::size_t attempt_limit =
            std::size_t{1} << std::min<std::size_t>(
                request.eligible_edges.size(), 20);
        for (std::size_t attempt = 0; attempt < attempt_limit; ++attempt) {
            std::unique_ptr<TopologySolver> solver;
            if (config_.solver_profile == SolverProfile::Gurobi) {
#ifdef ENABLE_GUROBI
                solver = std::make_unique<GurobiTopologySolver>();
#else
                result.reason = "gurobi_unavailable";
                return result;
#endif
            } else {
                solver = std::make_unique<HighsTopologySolver>();
            }
            const TopologySolution proposal = solver->solve(TopologyModel(request));
            if (proposal.status != TopologySolveStatus::Optimal) {
                if (result.no_good_rejections == 0) {
                    result.reason = proposal.status == TopologySolveStatus::Infeasible
                        ? "candidate_exhausted:" + proposal.detail
                        : "topology_solver_failure:" + proposal.detail;
                }
                supervisor_.requestReformation(
                    swarm_.robots.front()->runtime, false,
                    !transition_stack_.empty());
                return result;
            }
            result.selected_topology = proposal.edges;
            const auto additions = edgeDifference(
                proposal.edges, supervisor_.topology());
            const auto removals = edgeDifference(
                supervisor_.topology(), proposal.edges);
            if (additions.size() == 1 && removals.size() == 1 &&
                beginReplacement(
                    additions.front(), removals.front(), false)) {
                result.transition_started = true;
                result.reason = "certified";
                return result;
            }
            if (additions.size() != 1 || removals.size() != 1) {
                last_certification_reason_ =
                    "not_single_replacement:additions=" +
                    std::to_string(additions.size()) +
                    ":removals=" + std::to_string(removals.size());
            }
            request.forbidden_topologies.push_back(proposal.edges);
            ++result.no_good_rejections;
            result.reason = "certifier_rejected:" + last_certification_reason_;
            result.rejection_reasons.push_back(last_certification_reason_);
        }
        if (result.reason.empty()) result.reason = "candidate_exhausted";
        supervisor_.requestReformation(
            swarm_.robots.front()->runtime, false,
            !transition_stack_.empty());
        return result;
    }

    bool finishReplacementAfterFreshCycle(bool defer_invalid_certificate=false) {
        if (!pending_proposal_.has_value() || union_control_cycles_ < 1 ||
            supervisor_.mode() != SupervisorMode::Union) {
            return false;
        }
        TransitionProposal refreshed = *pending_proposal_;
        refreshed.expected_topology_version = supervisor_.topologyVersion();
        refreshed.expected_estimator_version = estimatorVersion();
        const JointEstimateSnapshot snapshot = reconstructEstimateForAudit();
        const TransitionCertificate certificate = TransitionCertifier{}.certify(
            refreshed, certificationContext(snapshot, {refreshed.new_edge}),
            !config_.minimal_runtime_gating);
        last_certification_reason_ = certificate.reason;
        if (defer_invalid_certificate&&!certificate.valid) return false;
        if (!supervisor_.finishMakeBeforeBreak(
                certificate, supervisor_.topologyVersion(),
                estimatorVersion(), swarm_.robots.front()->runtime)) {
            return false;
        }
        if (pending_is_retreat_) {
            if (!transition_stack_.empty()) transition_stack_.pop_back();
        } else {
            transition_stack_.push_back(*pending_certificate_);
        }
        pending_proposal_.reset();
        pending_certificate_.reset();
        union_control_cycles_ = 0;
        pending_is_retreat_ = false;
        return true;
    }

    bool requestCertifiedRetreat() {
        const bool available = !transition_stack_.empty() &&
            !pending_proposal_.has_value();
        supervisor_.requestRetreat(
            swarm_.robots.front()->runtime, available);
        return available;
    }

    bool beginRetreatReplacement() {
        if (supervisor_.mode() != SupervisorMode::Retreat ||
            transition_stack_.empty() || pending_proposal_.has_value()) {
            return false;
        }
        const TransitionCertificate& previous = transition_stack_.back();
        if (!previous.new_edge.has_value() || !previous.old_edge.has_value())
            return false;
        const JointEstimateSnapshot snapshot = reconstructEstimateForAudit();
        TransitionProposal reverse{
            supervisor_.topology(), *previous.old_edge, *previous.new_edge,
            supervisor_.topologyVersion(), estimatorVersion()};
        const TransitionCertificate certificate = TransitionCertifier{}.certify(
            reverse, certificationContext(snapshot, {reverse.new_edge}),
            !config_.minimal_runtime_gating);
        if (!certificate.valid ||
            !supervisor_.beginMakeBeforeBreak(
                certificate, supervisor_.topologyVersion(),
                estimatorVersion(), swarm_.robots.front()->runtime)) {
            return false;
        }
        pending_proposal_ = reverse;
        pending_certificate_ = certificate;
        pending_is_retreat_ = true;
        union_control_cycles_ = 0;
        return true;
    }

    std::size_t unionControlCycles() const { return union_control_cycles_; }
    std::size_t transitionStackSize() const { return transition_stack_.size(); }

    HybridSupervisor& supervisor() { return supervisor_; }
    const HybridSupervisor& supervisor() const { return supervisor_; }
    InterimMasterDekf& estimator() { return estimator_; }
    const InterimMasterDekf& estimator() const { return estimator_; }
    LocalSecondOrderSciEstimator& sciEstimator() { return sci_estimator_; }
    const LocalSecondOrderSciEstimator& sciEstimator() const { return sci_estimator_; }
    const CertifiedCoverageTracker& coverage() const { return coverage_; }
    void resetCoverageForNextPass() { coverage_.resetCoverageForNextPass(); }

    struct Task12ThrottleTelemetry {
        bool active=false;
        double s=1.0;
        double min_gamma_mps2=0.0;
        NodeId owner=0;
    };
    Task12ThrottleTelemetry lastThrottleTelemetry() const {
        return {throttle_telemetry_active,throttle_telemetry_s,
            throttle_telemetry_min_gamma,throttle_telemetry_owner};
    }
    const GrandFinaleSwarmAdapterConfig& config() const { return config_; }
    std::vector<AcceptedRangeUpdateAudit> lastAcceptedRangeBatchAudit() const {
        return last_accepted_range_batch_audit_;
    }
    std::vector<RangeGenerationAudit> lastRangeGenerationAudit() const {
        return last_range_generation_audit_;
    }
    std::vector<Eigen::Vector2d> searchPolygonVertices() const {
        return searchPolygon();
    }
    std::map<NodeId, Eigen::Vector2d> currentNominalControls() {
        return nominalControls(
            supervisor_.mode(), reconstructEstimateForAudit());
    }
    const std::string& lastCertificationReason() const {
        return last_certification_reason_;
    }
    void setAuxiliaryRangeEdges(std::vector<DirectedEdge> edges) {
        auxiliary_range_edges_ = std::move(edges);
    }
    void clearAuxiliaryRangeEdges() {
        auxiliary_range_edges_.clear();
    }
    const std::vector<DirectedEdge>& auxiliaryRangeEdges() const {
        return auxiliary_range_edges_;
    }
    GrandFinaleFixedRestartState fixedRestartState() const {
        if (supervisor_.mode()!=SupervisorMode::Search ||
            supervisor_.transitionPending() || pending_proposal_.has_value() ||
            pending_certificate_.has_value() || !transition_stack_.empty() ||
            pending_is_retreat_ || union_control_cycles_!=0 ||
            nominal_override_.has_value() || yaw_rate_override_.has_value())
            throw std::logic_error(
                "adapter is not in fixed-search checkpoint state");
        return {estimator_.restartState(),coverage_.restartState(),
            supervisor_.topology(),supervisor_.mode(),
            supervisor_.topologyVersion(),supervisor_.lastTransitionS(),
            stage_zero_initialized_,range_last_observation_s_,range_quality_,
            range_variance_m2_,range_batch_count_,last_certification_reason_};
    }
    void restoreFixedRestartState(
        const GrandFinaleFixedRestartState& state) {
        if (config_.range_noise_std_m!=0.0 ||
            config_.range_dropout_probability!=0.0 ||
            config_.distance_range_availability.enabled ||
            config_.cbf2026_uwb_channel.enabled ||
            !state.stage_zero_initialized ||
            state.mode!=SupervisorMode::Search ||
            supervisor_.mode()!=SupervisorMode::Search ||
            supervisor_.transitionPending() ||
            transition_certifier_detail::canonicalEdges(state.topology)!=
                transition_certifier_detail::canonicalEdges(
                    supervisor_.topology()) ||
            state.topology_version!=supervisor_.topologyVersion() ||
            std::abs(state.supervisor_last_transition_s-
                supervisor_.lastTransitionS())>1e-12)
            throw std::invalid_argument(
                "fixed adapter restart contract mismatch");
        estimator_.restoreRestartState(state.estimator);
        coverage_.restoreRestartState(state.coverage);
        stage_zero_initialized_=true;
        range_last_observation_s_=state.range_last_observation_s;
        range_quality_=state.range_quality;
        range_variance_m2_=state.range_variance_m2;
        range_batch_count_=state.range_batch_count;
        last_certification_reason_=state.last_certification_reason;
        last_accepted_range_batch_audit_.clear();
        pending_proposal_.reset();
        pending_certificate_.reset();
        transition_stack_.clear();
        pending_is_retreat_=false;
        union_control_cycles_=0;
        nominal_override_.reset();
        yaw_rate_override_.reset();
    }
    GrandFinaleRuntimeSnapshot runtimeSnapshot() const {
        GrandFinaleRuntimeSnapshot snapshot;
        snapshot.runtime_s = swarm_.robots.front()->runtime;
        snapshot.estimate = reconstructEstimateForAudit();
        snapshot.dekf = (config_.estimator_mode == EstimatorMode::InterimMasterDekf)
            ? estimator_.internalAudit()
            : DekfInternalAudit{};
        snapshot.topology = supervisor_.topology();
        snapshot.mode = supervisor_.mode();
        snapshot.estimator_token = estimatorVersion();
        snapshot.topology_token = supervisor_.topologyVersion();
        snapshot.timer_since_supervisor_transition_s = std::max(
            0.0, snapshot.runtime_s - supervisor_.lastTransitionS());
        snapshot.supervisor_transition_pending =
            supervisor_.transitionPending();
        snapshot.adapter_transition_pending = pending_proposal_.has_value();
        snapshot.pending_is_retreat = pending_is_retreat_;
        snapshot.transition_stack_size = transition_stack_.size();
        snapshot.union_control_cycles = union_control_cycles_;
        if (pending_proposal_.has_value()) {
            snapshot.freshness = supervisor_.mode() == SupervisorMode::Union
                ? FreshnessRelation::UnionRequiresFreshBreak
                : FreshnessRelation::PendingCurrent;
        }
        for (const auto& [id, observed_s] : range_last_observation_s_) {
            const auto quality = range_quality_.find(id);
            const auto variance = range_variance_m2_.find(id);
            if (quality == range_quality_.end() ||
                variance == range_variance_m2_.end())
                continue;
            snapshot.range_links[id] = {
                std::max(0.0, snapshot.runtime_s - observed_s),
                quality->second, variance->second};
        }
        return snapshot;
    }
    std::vector<CanonicalHardRow> currentSnapshotHardRows(
        const std::vector<DirectedEdge>& topology) const {
        return buildCanonicalHardRows(hardRowRequest(
            reconstructEstimateForAudit(), topology));
    }
    std::vector<CanonicalHardRow> currentCanonicalHardRows() const {
        return currentSnapshotHardRows(supervisor_.topology());
    }
    CanonicalHardRowRequest currentSnapshotHardRowRequest(
        const std::vector<DirectedEdge>& topology) const {
        return hardRowRequest(reconstructEstimateForAudit(),topology);
    }
    CanonicalHardRowRequest snapshotHardRowRequest(
        const JointEstimateSnapshot& snapshot,
        const std::vector<DirectedEdge>& topology) const {
        return hardRowRequest(snapshot,topology);
    }
    CurrentReferenceAudit currentReferenceAudit() {
        const JointEstimateSnapshot snapshot = reconstructEstimateForAudit();
        const auto topology = supervisor_.topology();
        const TransitionCertificationContext context =
            certificationContext(snapshot, {});
        const auto hard_rows = buildCanonicalHardRows(
            hardRowRequest(snapshot, topology));
        CurrentReferenceAudit audit;
        audit.minimum_effective_reference_count =
            std::numeric_limits<std::size_t>::max();
        audit.minimum_information_edge_count =
            std::numeric_limits<std::size_t>::max();
        for (NodeId owner : mobile_ids_) {
            std::vector<DirectedEdge> effective_edges;
            for (const DirectedEdge& edge : topology) {
                if (edge.owner != owner) continue;
                const auto gate = context.edge_gates.find(edge.id());
                const bool hocbf_audited = referenceEdgeInitialSetAudited(
                    hard_rows, edge, mobile_ids_);
                if (gate != context.edge_gates.end() &&
                    gate->second.keep_valid && hocbf_audited) {
                    effective_edges.push_back(edge);
                }
            }
            if (effective_edges.size()<
                audit.minimum_effective_reference_count) {
                audit.minimum_effective_reference_count=
                    effective_edges.size();
                audit.minimum_effective_reference_owner=owner;
            }
            const double reference_only_fim = effective_edges.size() < 2
                ? -std::numeric_limits<double>::infinity()
                : Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(
                    referenceFim(
                        owner, effective_edges, snapshot,
                        context.range_variances_m2))
                    .eigenvalues().minCoeff();
            if (reference_only_fim<
                audit.minimum_reference_only_fim_eigenvalue) {
                audit.minimum_reference_only_fim_eigenvalue=reference_only_fim;
                audit.minimum_reference_only_fim_owner=owner;
            }
            const double reference_only_robust_fim = effective_edges.size()<2
                ?-std::numeric_limits<double>::infinity()
                :robustReferenceFimConeLowerBound(owner,effective_edges,snapshot,
                    context.range_variances_m2,config_.uncertainty_sigma);
            if (reference_only_robust_fim<
                audit.minimum_reference_only_robust_fim_cone_lower_bound) {
                audit.minimum_reference_only_robust_fim_cone_lower_bound=
                    reference_only_robust_fim;
                audit.minimum_reference_only_robust_fim_owner=owner;
            }

            std::vector<DirectedEdge> information_edges;
            std::map<std::string,double> information_variances;
            std::vector<NodeId> information_references=mobile_ids_;
            for (const auto& [id,position]:fixed_positions_) {
                (void)position;
                information_references.push_back(id);
            }
            const double now_s=swarm_.robots.front()->runtime;
            const Eigen::Vector2d owner_position=
                detail::nodePosition(snapshot,owner);
            for (const NodeId reference:information_references) {
                if (reference==owner) continue;
                const std::string id=UndirectedEdge::canonical(
                    owner,reference).id();
                const auto observed=range_last_observation_s_.find(id);
                const auto quality=range_quality_.find(id);
                const auto variance=range_variance_m2_.find(id);
                if (observed==range_last_observation_s_.end() ||
                    quality==range_quality_.end() ||
                    variance==range_variance_m2_.end() ||
                    !std::isfinite(observed->second) ||
                    !std::isfinite(quality->second) ||
                    !std::isfinite(variance->second) || variance->second<=0.0 ||
                    std::max(0.0,now_s-observed->second)>
                        config_.maximum_range_aoi_s+1.0e-12 ||
                    quality->second+1.0e-12<config_.minimum_range_quality)
                    continue;
                const double distance=(owner_position-
                    detail::nodePosition(snapshot,reference)).norm();
                if (!std::isfinite(distance) || distance<=1.0e-12) continue;
                information_edges.emplace_back(reference,owner);
                information_variances.emplace(id,variance->second);
            }
            if (information_edges.size()<audit.minimum_information_edge_count) {
                audit.minimum_information_edge_count=information_edges.size();
                audit.minimum_information_edge_owner=owner;
            }
            const double fim = information_edges.size() < 2
                ? -std::numeric_limits<double>::infinity()
                : Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(
                    referenceFim(owner,information_edges,snapshot,
                        information_variances)).eigenvalues().minCoeff();
            if (fim<audit.minimum_fim_eigenvalue) {
                audit.minimum_fim_eigenvalue=fim;
                audit.minimum_fim_owner=owner;
            }
            const double robust_fim = information_edges.size() < 2
                ? -std::numeric_limits<double>::infinity()
                : robustReferenceFimConeLowerBound(
                    owner,information_edges,snapshot,
                    information_variances,config_.uncertainty_sigma);
            if (robust_fim<audit.minimum_robust_fim_cone_lower_bound) {
                audit.minimum_robust_fim_cone_lower_bound=robust_fim;
                audit.minimum_robust_fim_owner=owner;
            }
            for (const auto& edge : effective_edges) {
                const std::string id=UndirectedEdge::canonical(
                    edge.owner,edge.reference).id();
                const auto observed=range_last_observation_s_.find(id);
                if (observed==range_last_observation_s_.end()) {
                    audit.minimum_range_aoi_margin_s=
                        -std::numeric_limits<double>::infinity();
                    audit.minimum_range_aoi_owner=owner;
                    audit.minimum_range_aoi_edge=id;
                    continue;
                }
                const double margin=config_.maximum_range_aoi_s-
                    std::max(0.0,now_s-observed->second);
                if (margin<audit.minimum_range_aoi_margin_s) {
                    audit.minimum_range_aoi_margin_s=margin;
                    audit.minimum_range_aoi_owner=owner;
                    audit.minimum_range_aoi_edge=id;
                }
            }
            const double posterior =
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(
                    marginalPositionCovariance(snapshot, owner))
                    .eigenvalues().maxCoeff();
            if (posterior>audit.maximum_posterior_eigenvalue) {
                audit.maximum_posterior_eigenvalue=posterior;
                audit.maximum_posterior_owner=owner;
            }
        }
        return audit;
    }

private:
    std::size_t observeCoverageSnapshot(
        const JointEstimateSnapshot& snapshot,
        std::vector<double>* out_per_uav_cert_wall_s = nullptr,
        double* out_truth_wall_s = nullptr) {
        std::size_t outside_observer_new_truth_cells=0;
        const auto polygon=searchPolygon();
        if (out_per_uav_cert_wall_s != nullptr) {
            out_per_uav_cert_wall_s->clear();
            out_per_uav_cert_wall_s->reserve(mobile_ids_.size());
        }
        double total_truth_wall_s = 0.0;
        for (std::size_t index=0; index<mobile_ids_.size(); ++index) {
            const Point truth = swarm_.robots.at(index)->model->xy();
            const bool outside=distanceOutsidePolygon(
                Eigen::Vector2d(truth.x,truth.y),polygon)>1e-12;
            const int before=coverage_.truthCoveredCount();
            const Eigen::Vector2d estimate = snapshot.mean.segment<2>(4*index);
            const double coverage_error = std::max(
                config_.certified_shadow_single_position_support_m,
                std::max(config_.certified_error_bound_m,
                    detail::positionScaleRadius(
                        snapshot,mobile_ids_[index],config_.uncertainty_sigma,
                        config_.uncertainty_scale_mode)));
            double cert_wall_s = 0.0;
            double truth_wall_s = 0.0;
            if (config_.coverage_footprint_kind ==
                CoverageFootprintKind::ForwardSector) {
                coverage_.observeSector(
                    truth,Point(estimate.x(),estimate.y()),coverage_error,
                    config_.coverage_inner_radius_m,config_.sensor_radius_m,
                    config_.coverage_half_angle_rad,
                    swarm_.robots.at(index)->model->getStateVariable("yawRad"),
                    out_per_uav_cert_wall_s != nullptr ? &cert_wall_s : nullptr,
                    out_truth_wall_s != nullptr ? &truth_wall_s : nullptr);
            } else {
                coverage_.observe(
                    truth,Point(estimate.x(),estimate.y()),coverage_error,
                    config_.sensor_radius_m,
                    out_per_uav_cert_wall_s != nullptr ? &cert_wall_s : nullptr,
                    out_truth_wall_s != nullptr ? &truth_wall_s : nullptr);
            }
            if (out_per_uav_cert_wall_s != nullptr) {
                out_per_uav_cert_wall_s->push_back(cert_wall_s);
            }
            total_truth_wall_s += truth_wall_s;
            if (outside)
                outside_observer_new_truth_cells+=static_cast<std::size_t>(
                    coverage_.truthCoveredCount()-before);
        }
        if (out_truth_wall_s != nullptr) {
            *out_truth_wall_s = total_truth_wall_s;
        }
        return outside_observer_new_truth_cells;
    }

    std::vector<MobileEstimate> initialEstimates() const {
        std::vector<MobileEstimate> estimates;
        for (std::size_t index = 0; index < mobile_ids_.size(); ++index) {
            const auto& robot = swarm_.robots.at(index);
            Eigen::Vector4d mean;
            mean << robot->model->xy().x, robot->model->xy().y,
                    robot->model->getVelocity().x(),
                    robot->model->getVelocity().y();
            estimates.push_back(MobileEstimate{
                mobile_ids_[index], mean,
                (Eigen::Vector4d(
                    config_.initial_position_variance_m2,
                    config_.initial_position_variance_m2,
                    config_.initial_velocity_variance_m2,
                    config_.initial_velocity_variance_m2)).asDiagonal()});
        }
        return estimates;
    }

    std::map<NodeId, Eigen::Vector2d> nominalControls(
        SupervisorMode mode,const JointEstimateSnapshot& snapshot) {
        std::map<NodeId, Eigen::Vector2d> result;
        for (std::size_t index = 0; index < mobile_ids_.size(); ++index) {
            const auto& robot = swarm_.robots.at(index);
            const Eigen::Vector4d estimated =
                snapshot.mean.segment<4>(4*index);
            if (mode == SupervisorMode::Hold ||
                mode == SupervisorMode::Retreat) {
                Eigen::Vector2d braking =
                    -config_.velocity_gain * estimated.tail<2>();
                braking.x() = std::max(-config_.acceleration_half_box,
                    std::min(config_.acceleration_half_box, braking.x()));
                braking.y() = std::max(-config_.acceleration_half_box,
                    std::min(config_.acceleration_half_box, braking.y()));
                result[mobile_ids_[index]] = braking;
            } else {
                const Point estimate(estimated.x(),estimated.y());
                result[mobile_ids_[index]] =
                    robot->coverageNominalAcceleration(
                        estimate,estimated.tail<2>(),config_.position_gain,
                        config_.velocity_gain,config_.acceleration_half_box);
            }
        }
        return result;
    }

    CanonicalHardRowRequest hardRowRequest(
        const JointEstimateSnapshot& snapshot,
        const std::vector<DirectedEdge>& topology) const {
        CanonicalHardRowRequest request;
        request.mobile_ids = mobile_ids_;
        for (const auto& [id, point] : fixed_positions_) {
            request.fixed_ids.push_back(id);
            request.states[id] = {Point(point.x(), point.y()),
                                  Eigen::Vector2d::Zero(),
                                  Eigen::Vector2d::Zero()};
        }
        request.reference_edges = topology;
        for (std::size_t index = 0; index < mobile_ids_.size(); ++index) {
            const Eigen::Vector4d state = snapshot.mean.segment<4>(4 * index);
            request.states[mobile_ids_[index]] = {
                Point(state.x(), state.y()), state.tail<2>(),
                Eigen::Vector2d::Zero()};
            for (std::size_t second = index + 1;
                 second < mobile_ids_.size(); ++second) {
                request.collision_pairs.push_back(UndirectedEdge::canonical(
                    mobile_ids_[index], mobile_ids_[second]));
            }
            for (const auto& [fixed, point] : fixed_positions_) {
                (void)point;
                request.collision_pairs.push_back(UndirectedEdge::canonical(
                    mobile_ids_[index], fixed));
            }
        }
        request.reference_spec = {
            PairwiseSecondOrderBarrierKind::CommunicationUpper,
            config_.reference_distance_m,
            config_.reference_uncertainty_m,
            1.0, config_.reference_lambda1, config_.reference_lambda2, 0.0};
        request.collision_spec = {
            PairwiseSecondOrderBarrierKind::CollisionLower,
            config_.collision_distance_m,
            0.0,
            1.0, config_.collision_lambda1,
            config_.collision_lambda2, 0.0};
        request.acceleration_half_box = config_.acceleration_half_box;
        request.speed_limit_mps = config_.speed_rows_removed
            ?0.0
            :(config_.speed_row_nominal
                ?config_.speed_row_nominal_limit_mps
                :config_.speed_limit_mps);
        request.speed_cbf_gain = config_.speed_cbf_gain;
        request.plant_speed_facet_count =
            config_.speed_limit_mps>0.0&&!config_.speed_rows_removed&&
            (!config_.speed_row_nominal||
             (config_.target_policy_task16_cbf2026&&
              config_.plant_speed_facet_count!=0))
                ?config_.plant_speed_facet_count:0;
        request.plant_speed_dt_s = config_.dt_s;
        request.require_snapshot_robust_rows = true;
        request.velocity_augmented_rows = config_.velocity_augmented_rows;
        request.velocity_augmented_reference_rows =
            !config_.task18_collision_only_vaug;
        request.velocity_augmented_collision_rows = true;
        request.row_slack_epsilon_m = config_.row_slack_epsilon_m;
        request.workspace_class_k=config_.workspace_class_k;
        request.workspace_alpha1_gain=config_.workspace_alpha1_gain;
        request.workspace_alpha2_gain=config_.workspace_alpha2_gain;
        request.workspace_braking_acceleration_mps2=
            config_.workspace_braking_acceleration_mps2;
        request.workspace_braking_regularization_m=
            config_.workspace_braking_regularization_m;
        request.axis_velocity_limit_mps = config_.axis_velocity_limit_mps;
        request.axis_velocity_cbf_gain = config_.axis_velocity_cbf_gain;
        if (config_.speed_limit_mps > 0.0 && config_.speed_row_nominal &&
            !config_.speed_rows_removed) {
            for (NodeId id : mobile_ids_) {
                request.speed_snapshot_tubes[id] = {
                    0.0,0.0,
                    SnapshotTubeProvenance::CovarianceSigmaDevelopment};
            }
        } else if (config_.axis_velocity_limit_mps > 0.0) {
            for (NodeId id : mobile_ids_) {
                request.speed_snapshot_tubes[id] = {
                    0.0,
                    detail::velocityScaleRadius(
                        snapshot,id,config_.uncertainty_sigma,
                        config_.uncertainty_scale_mode)+
                        config_.certified_shadow_single_velocity_support_mps,
                    SnapshotTubeProvenance::CovarianceSigmaDevelopment};
            }
        }
        if (config_.speed_limit_mps > 0.0) {
            for (NodeId id : mobile_ids_) {
                request.plant_speed_snapshot_tubes[id] = {
                    0.0,
                    detail::velocityScaleRadius(
                        snapshot,id,config_.uncertainty_sigma,
                        config_.uncertainty_scale_mode)+
                        config_.certified_shadow_single_velocity_support_mps,
                    SnapshotTubeProvenance::CovarianceSigmaDevelopment};
            }
        }
        const BoundaryBlueprint boundary=buildBoundaryBlueprint(
            config_.boundary,searchPolygon(),
            config_.boundary.explicit_flight_polygon);
        if (!boundary.hard_facets.empty()) {
            request.workspace_facets=boundary.hard_facets;
            for (NodeId id : mobile_ids_) {
                request.workspace_snapshot_tubes[id] = {
                    detail::positionScaleRadius(
                        snapshot,id,config_.uncertainty_sigma,
                        config_.uncertainty_scale_mode)+
                        config_.certified_shadow_single_position_support_m,
                    detail::velocityScaleRadius(
                        snapshot,id,config_.uncertainty_sigma,
                        config_.uncertainty_scale_mode),
                    SnapshotTubeProvenance::CovarianceSigmaDevelopment};
            }
        }
        for (const DirectedEdge& edge : request.reference_edges) {
            request.reference_snapshot_tubes.emplace(
                edge.id(), snapshotPairTube(snapshot, edge.owner, edge.reference));
        }
        for (const UndirectedEdge& edge : request.collision_pairs) {
            request.collision_snapshot_tubes.emplace(
                edge.id(), snapshotPairTube(snapshot, edge.first, edge.second));
        }
        return request;
    }

    std::vector<Eigen::Vector2d> searchPolygon() const {
        const auto& boundary=swarm_.config.at("world").at("boundary");
        if (!boundary.is_array())
            throw std::invalid_argument("search boundary is not polygonal");
        std::vector<Eigen::Vector2d> points;
        for (const auto& raw : boundary)
            points.emplace_back(
                raw.at(0).get<double>(),raw.at(1).get<double>());
        return points;
    }

    std::vector<BoundarySoftRow> boundarySoftRows(
        const JointEstimateSnapshot& snapshot) const {
        const BoundaryBlueprint blueprint=buildBoundaryBlueprint(
            config_.boundary,searchPolygon(),
            config_.boundary.explicit_flight_polygon);
        if (blueprint.soft_facets.empty()) return {};
        const auto canonical=hardRowRequest(snapshot,supervisor_.topology());
        BoundarySoftRowRequest request;
        request.mobile_ids=mobile_ids_;
        request.states=canonical.states;
        request.facets=blueprint.soft_facets;
        for (NodeId id : mobile_ids_)
            request.snapshot_tubes[id]={
                detail::positionScaleRadius(
                    snapshot,id,config_.uncertainty_sigma,
                    config_.uncertainty_scale_mode)+
                    config_.certified_shadow_single_position_support_m,
                detail::velocityScaleRadius(
                    snapshot,id,config_.uncertainty_sigma,
                    config_.uncertainty_scale_mode)+
                    config_.certified_shadow_single_velocity_support_mps,
                SnapshotTubeProvenance::CovarianceSigmaDevelopment};
        return buildBoundarySoftRows(request);
    }

    TransitionCertificationContext certificationContext(
        const JointEstimateSnapshot& snapshot,
        const std::vector<DirectedEdge>& additions) {
        TransitionCertificationContext context;
        context.topology_version = supervisor_.topologyVersion();
        context.estimator_version = estimatorVersion();
        context.mobile_ids = mobile_ids_;
        for (const auto& [id, point] : fixed_positions_) {
            (void)point;
            context.fixed_ids.push_back(id);
        }
        context.r_max = 2;
        context.max_reference_distance_m = config_.reference_distance_m;
        context.min_fim_eigenvalue = 1.0e-6;
        context.max_posterior_eigenvalue_m2 =
            config_.maximum_posterior_eigenvalue_m2;
        context.gamma_accept = 0.05;
        context.estimate = snapshot;
        context.disable_fim_and_posterior_gates = config_.minimal_runtime_gating;
        std::vector<NodeId> information_references=mobile_ids_;
        for (const auto& [id,position]:fixed_positions_) {
            (void)position;
            information_references.push_back(id);
        }
        const double now_s=swarm_.robots.front()->runtime;
        for (const NodeId owner:mobile_ids_) {
            const Eigen::Vector2d owner_position=
                detail::nodePosition(snapshot,owner);
            for (const NodeId reference:information_references) {
                if (reference==owner) continue;
                const std::string id=UndirectedEdge::canonical(
                    owner,reference).id();
                const auto observed=range_last_observation_s_.find(id);
                const auto quality=range_quality_.find(id);
                const auto variance=range_variance_m2_.find(id);
                if (observed==range_last_observation_s_.end() ||
                    quality==range_quality_.end() ||
                    variance==range_variance_m2_.end() ||
                    !std::isfinite(observed->second) ||
                    !std::isfinite(quality->second) ||
                    !std::isfinite(variance->second) || variance->second<=0.0 ||
                    std::max(0.0,now_s-observed->second)>
                        config_.maximum_range_aoi_s+1.0e-12 ||
                    quality->second+1.0e-12<config_.minimum_range_quality)
                    continue;
                const double distance=(owner_position-
                    detail::nodePosition(snapshot,reference)).norm();
                if (!std::isfinite(distance) || distance<=1.0e-12) continue;
                context.information_edges.emplace_back(reference,owner);
                context.information_range_variances_m2.emplace(
                    id,variance->second);
            }
        }
        std::vector<DirectedEdge> edges = supervisor_.topology();
        edges.insert(edges.end(), additions.begin(), additions.end());
        edges = transition_certifier_detail::canonicalEdges(std::move(edges));
        std::map<std::string, RangeLinkState> links;
        for (const auto& [id, observed_s] : range_last_observation_s_) {
            links[id] = {
                std::max(0.0, now_s - observed_s),
                range_quality_.at(id)};
        }
        const EligibilityThresholds thresholds{
            config_.add_reference_distance_m,
            config_.reference_distance_m,
            config_.maximum_range_aoi_s,
            config_.maximum_reference_position_eigenvalue_m2,
            config_.minimum_range_quality,
            config_.uncertainty_sigma,
            config_.uncertainty_scale_mode,
            config_.minimal_runtime_gating};
        const EligibilitySnapshot keep_eligibility = buildEligibility(
            snapshot, links, thresholds, supervisor_.topology());
        const EligibilitySnapshot add_eligibility = buildEligibility(
            snapshot, links, thresholds, {});
        std::map<std::string, ReferenceCandidate> keep_candidates;
        std::map<std::string, ReferenceCandidate> add_candidates;
        for (const ReferenceCandidate& candidate : keep_eligibility.candidates)
            keep_candidates.emplace(candidate.edge.id(), candidate);
        for (const ReferenceCandidate& candidate : add_eligibility.candidates)
            add_candidates.emplace(candidate.edge.id(), candidate);
        for (const DirectedEdge& edge : edges) {
            const auto keep_candidate = keep_candidates.find(edge.id());
            const auto add_candidate = add_candidates.find(edge.id());
            const bool keep_valid = keep_candidate != keep_candidates.end() &&
                                    keep_candidate->second.eligible;
            const bool add_valid = add_candidate != add_candidates.end() &&
                                   add_candidate->second.eligible;
            context.edge_gates[edge.id()] = {
                add_valid, keep_valid,
                keep_candidate == keep_candidates.end()
                    ? std::numeric_limits<double>::infinity()
                    : keep_candidate->second.robust_distance_m};
            const std::string range_id = UndirectedEdge::canonical(
                edge.reference, edge.owner).id();
            const auto variance = range_variance_m2_.find(range_id);
            if (variance != range_variance_m2_.end())
                context.range_variances_m2[range_id] = variance->second;
        }
        context.hard_row_request = hardRowRequest(snapshot, edges);
        if (!config_.minimal_runtime_gating) {
            context.nominal_controls = nominalControls(supervisor_.mode(), snapshot);
        }
        context.progress_compatibility = config_.progress_compatibility;
        return context;
    }

    Eigen::Vector2d truthPosition(NodeId id) const {
        const auto mobile = std::find(
            mobile_ids_.begin(), mobile_ids_.end(), id);
        if (mobile != mobile_ids_.end()) {
            const Point point = swarm_.robots.at(
                static_cast<std::size_t>(mobile - mobile_ids_.begin()))->model->xy();
            return {point.x, point.y};
        }
        if (!config_.beacon_truth_offsets_m.empty()) {
            const auto off_it = config_.beacon_truth_offsets_m.find(id);
            if (off_it != config_.beacon_truth_offsets_m.end()) {
                return fixed_positions_.at(id) + off_it->second;
            }
        }
        return fixed_positions_.at(id);
    }

    double maximumPairPositionTube(
        const JointEstimateSnapshot& snapshot,
        const std::vector<DirectedEdge>& edges) const {
        double maximum = 0.0;
        for (const DirectedEdge& edge : edges) {
            maximum = std::max(
                maximum, posteriorPairPositionTube(
                    snapshot, edge, config_.uncertainty_sigma,
                    config_.uncertainty_scale_mode));
        }
        return maximum;
    }

    PairwiseSnapshotTube snapshotPairTube(
        const JointEstimateSnapshot& snapshot,
        NodeId first,
        NodeId second) const {
        const double first_position = detail::positionScaleRadius(
            snapshot, first, config_.uncertainty_sigma,
            config_.uncertainty_scale_mode);
        const double second_position = detail::positionScaleRadius(
            snapshot, second, config_.uncertainty_sigma,
            config_.uncertainty_scale_mode);
        const double first_velocity = detail::velocityScaleRadius(
            snapshot, first, config_.uncertainty_sigma,
            config_.uncertainty_scale_mode);
        const double second_velocity = detail::velocityScaleRadius(
            snapshot, second, config_.uncertainty_sigma,
            config_.uncertainty_scale_mode);
        return PairwiseSnapshotTube{
            first_position + second_position +
                config_.certified_shadow_relative_position_support_m,
            first_velocity + second_velocity +
                config_.certified_shadow_relative_velocity_support_mps,
            SnapshotTubeProvenance::CovarianceSigmaDevelopment};
    }

    double maximumCollisionPositionTube(
        const JointEstimateSnapshot& snapshot) const {
        double maximum = 0.0;
        for (std::size_t first = 0; first < mobile_ids_.size(); ++first) {
            const double first_tube = detail::positionScaleRadius(
                snapshot, mobile_ids_[first], config_.uncertainty_sigma,
                config_.uncertainty_scale_mode);
            for (std::size_t second = first + 1;
                 second < mobile_ids_.size(); ++second) {
                const double second_tube = detail::positionScaleRadius(
                    snapshot, mobile_ids_[second], config_.uncertainty_sigma,
                    config_.uncertainty_scale_mode);
                maximum = std::max(maximum, first_tube + second_tube);
            }
            maximum = std::max(maximum, first_tube);
        }
        return maximum;
    }

    static std::vector<DirectedEdge> edgeDifference(
        const std::vector<DirectedEdge>& first,
        const std::vector<DirectedEdge>& second) {
        std::set<std::string> second_ids;
        for (const DirectedEdge& edge : second) second_ids.insert(edge.id());
        std::vector<DirectedEdge> result;
        for (const DirectedEdge& edge : first)
            if (second_ids.count(edge.id()) == 0) result.push_back(edge);
        return result;
    }

    void propagateEstimatorLocal(
        NodeId owner,
        const Eigen::Vector2d& accel,
        double dt_s,
        double accel_var) {
        if (config_.estimator_mode == EstimatorMode::LocalSecondOrderSci) {
            sci_estimator_.propagateLocal(owner, accel, dt_s, accel_var);
        } else {
            estimator_.propagateLocal(owner, accel, dt_s, accel_var);
        }
    }

    JointEstimateSnapshot reconstructEstimateForAudit() const {
        if (config_.estimator_mode == EstimatorMode::LocalSecondOrderSci) {
            return sci_estimator_.reconstructForAudit();
        }
        return estimator_.reconstructForAudit();
    }

    std::uint64_t estimatorVersion() const {
        if (config_.estimator_mode == EstimatorMode::LocalSecondOrderSci) {
            return sci_estimator_.version();
        }
        return estimator_.version();
    }

    std::map<NodeId, std::size_t> computeTopologyDepths() const {
        std::map<NodeId, std::size_t> depth;
        for (const auto& [bid, pt] : fixed_positions_) {
            (void)pt;
            depth[bid] = 0;
        }
        std::map<NodeId, std::vector<NodeId>> children;
        std::map<NodeId, std::vector<NodeId>> parents;
        std::map<NodeId, int> indeg;
        for (NodeId nid : mobile_ids_) {
            indeg[nid] = 0;
        }
        for (const DirectedEdge& e : supervisor_.topology()) {
            if (indeg.count(e.owner) == 0) continue;
            parents[e.owner].push_back(e.reference);
            if (fixed_positions_.count(e.reference) == 0 &&
                indeg.count(e.reference) != 0) {
                children[e.reference].push_back(e.owner);
                ++indeg[e.owner];
            }
        }
        std::deque<NodeId> q;
        for (NodeId nid : mobile_ids_) {
            if (indeg[nid] == 0) q.push_back(nid);
        }
        std::size_t max_depth = 0;
        while (!q.empty()) {
            const NodeId u = q.front();
            q.pop_front();
            std::size_t d = 1;
            for (NodeId p : parents[u]) {
                const auto it = depth.find(p);
                if (it != depth.end()) d = std::max(d, it->second + 1);
            }
            depth[u] = d;
            max_depth = std::max(max_depth, d);
            for (NodeId ch : children[u]) {
                if (--indeg[ch] == 0) q.push_back(ch);
            }
        }
        for (NodeId nid : mobile_ids_) {
            if (depth.count(nid) == 0) depth[nid] = max_depth + 1;
        }
        return depth;
    }

    void applyDeterministicRangeBatch() {
        last_accepted_range_batch_audit_.clear();
        last_range_generation_audit_.clear();
        std::vector<RangeMeasurement> measurements;
        const std::int64_t timestamp = static_cast<std::int64_t>(
            std::llround(swarm_.robots.front()->runtime * 1.0e9));
        if (config_.range_measurement_scope ==
            RangeMeasurementScope::ActiveTopologyAndAuxiliary) {
            std::set<std::pair<NodeId, NodeId>> scheduled;
            for (const DirectedEdge& edge : supervisor_.topology()) {
                const auto ue =
                    UndirectedEdge::canonical(edge.owner, edge.reference);
                scheduled.insert({ue.first, ue.second});
            }
            for (const DirectedEdge& edge : auxiliary_range_edges_) {
                if (edge.owner == edge.reference) continue;
                const auto ue =
                    UndirectedEdge::canonical(edge.owner, edge.reference);
                scheduled.insert({ue.first, ue.second});
            }
            for (const auto& [first_id, second_id] : scheduled) {
                const auto edge = UndirectedEdge::canonical(first_id, second_id);
                measurements.push_back({
                    timestamp, edge,
                    (truthPosition(edge.first) - truthPosition(edge.second)).norm(),
                    1.0});
            }
        } else {
            for (std::size_t first = 0; first < mobile_ids_.size(); ++first) {
                for (std::size_t second = first + 1;
                     second < mobile_ids_.size(); ++second) {
                    const auto edge = UndirectedEdge::canonical(
                        mobile_ids_[first], mobile_ids_[second]);
                    measurements.push_back({
                        timestamp, edge,
                        (truthPosition(edge.first) - truthPosition(edge.second)).norm(),
                        1.0});
                }
                for (const auto& [fixed, point] : fixed_positions_) {
                    (void)point;
                    const auto edge = UndirectedEdge::canonical(
                        mobile_ids_[first], fixed);
                    measurements.push_back({
                        timestamp, edge,
                        (truthPosition(edge.first) - truthPosition(edge.second)).norm(),
                        1.0});
                }
            }
        }
        last_scheduled_range_count_ = measurements.size();
        const auto canonical_batch = canonicalizeRangeBatch(std::move(measurements));

        if (config_.estimator_mode == EstimatorMode::LocalSecondOrderSci) {
            std::vector<RangeMeasurement> acquired_packets;
            acquired_packets.reserve(canonical_batch.size());
            for (const RangeMeasurement& measurement : canonical_batch) {
                const auto field = range_noise_detail::sample(
                    config_.range_random_seed, range_batch_count_,
                    measurement.edge, config_.range_dropout_probability);
                bool dropped = field.dropped;
                if (config_.distance_range_availability.enabled) {
                    const auto& model = config_.distance_range_availability;
                    const double uniform = range_noise_detail::openUnit(
                        range_noise_detail::keyedBits(
                            model.link_seed, range_batch_count_,
                            measurement.edge, 0x6a09e667f3bcc909ULL));
                    const bool acquired = model.acquired(measurement.range_m, uniform);
                    last_range_generation_audit_.push_back({
                        range_batch_count_, measurement.edge, measurement.range_m,
                        model.acquisitionProbability(measurement.range_m), uniform,
                        acquired});
                    dropped = !acquired;
                } else if (config_.cbf2026_uwb_channel.enabled) {
                    const auto& model = config_.cbf2026_uwb_channel;
                    const double uniform = range_noise_detail::openUnit(
                        range_noise_detail::keyedBits(
                            model.link_seed, range_batch_count_,
                            measurement.edge, 0x6a09e667f3bcc909ULL));
                    const bool acquired = model.acquired(measurement.range_m, uniform);
                    last_range_generation_audit_.push_back({
                        range_batch_count_, measurement.edge, measurement.range_m,
                        model.acquisitionProbability(measurement.range_m), uniform,
                        acquired});
                    dropped = !acquired;
                }
                if (dropped) continue;
                RangeMeasurement accepted = measurement;
                if (config_.cbf2026_uwb_channel.enabled) {
                    const double true_sigma =
                        config_.cbf2026_uwb_channel.rangingStdM(measurement.range_m);
                    accepted.range_m +=
                        true_sigma * field.standard_normal + config_.range_positive_bias_m;
                    const double causal_range_m = std::max(0.0, accepted.range_m);
                    const double causal_sigma =
                        config_.cbf2026_uwb_channel.rangingStdM(causal_range_m);
                    accepted.variance_m2 = causal_sigma * causal_sigma;
                } else if (config_.range_noise_std_m > 0.0) {
                    accepted.range_m +=
                        config_.range_noise_std_m * field.standard_normal;
                    accepted.variance_m2 = std::max(
                        accepted.variance_m2,
                        config_.range_noise_std_m * config_.range_noise_std_m);
                }
                acquired_packets.push_back(accepted);
            }

            std::set<std::pair<NodeId, NodeId>> allowed_directed;
            if (config_.sci_use_active_dag_only) {
                for (const DirectedEdge& e : supervisor_.topology()) {
                    allowed_directed.insert({e.owner, e.reference});
                }
                for (const DirectedEdge& e : auxiliary_range_edges_) {
                    if (e.owner != e.reference) {
                        allowed_directed.insert({e.owner, e.reference});
                    }
                }
            }

            std::set<NodeId> mobile_set(mobile_ids_.begin(), mobile_ids_.end());
            std::map<NodeId, std::vector<std::pair<NodeId, const RangeMeasurement*>>> incoming;
            for (const RangeMeasurement& pkt : acquired_packets) {
                const NodeId u = pkt.edge.first;
                const NodeId v = pkt.edge.second;
                const bool u_mob = mobile_set.count(u) != 0;
                const bool v_mob = mobile_set.count(v) != 0;
                if (u_mob && (!config_.sci_use_active_dag_only ||
                              !v_mob || allowed_directed.count({u, v}) != 0)) {
                    incoming[u].emplace_back(v, &pkt);
                }
                if (v_mob && (!config_.sci_use_active_dag_only ||
                              !u_mob || allowed_directed.count({v, u}) != 0)) {
                    incoming[v].emplace_back(u, &pkt);
                }
            }

            const auto depths = computeTopologyDepths();
            std::vector<NodeId> ordered_owners = mobile_ids_;
            std::sort(ordered_owners.begin(), ordered_owners.end(),
                      [&](NodeId a, NodeId b) {
                          const std::size_t da = depths.at(a);
                          const std::size_t db = depths.at(b);
                          if (da != db) return da < db;
                          return a < b;
                      });

            const double now_s = swarm_.robots.front()->runtime;
            for (NodeId owner : ordered_owners) {
                auto it = incoming.find(owner);
                if (it == incoming.end()) continue;
                auto& refs = it->second;
                std::sort(refs.begin(), refs.end(),
                          [&](const auto& lhs, const auto& rhs) {
                              const bool l_fix = fixed_positions_.count(lhs.first) != 0;
                              const bool r_fix = fixed_positions_.count(rhs.first) != 0;
                              if (l_fix != r_fix) return l_fix;
                              const std::size_t dl = depths.at(lhs.first);
                              const std::size_t dr = depths.at(rhs.first);
                              if (dl != dr) return dl < dr;
                              return lhs.first < rhs.first;
                          });
                for (const auto& [ref, pkt_ptr] : refs) {
                    const double gate_sigma =
                        config_.normalized_range_innovation_gate_sigma;
                    const auto upd = sci_estimator_.applyLocalRangeUpdate(
                        owner, ref, pkt_ptr->range_m, pkt_ptr->variance_m2,
                        gate_sigma, config_.sci_objective);
                    if (!upd.passed_gate) continue;
                    const std::string range_id = pkt_ptr->edge.id();
                    range_last_observation_s_[range_id] = now_s;
                    range_quality_[range_id] = 1.0;
                    range_variance_m2_[range_id] = pkt_ptr->variance_m2;
                    last_accepted_range_batch_audit_.push_back({
                        *pkt_ptr, owner, upd.innovation,
                        upd.bounded_innovation_variance});
                }
            }
            ++range_batch_count_;
            return;
        }

        for (const RangeMeasurement& measurement : canonical_batch) {
            const auto field=range_noise_detail::sample(
                config_.range_random_seed,range_batch_count_,
                measurement.edge,config_.range_dropout_probability);
            bool dropped=field.dropped;
            if(config_.distance_range_availability.enabled) {
                const auto& model=config_.distance_range_availability;
                const double uniform=range_noise_detail::openUnit(
                    range_noise_detail::keyedBits(model.link_seed,range_batch_count_,
                        measurement.edge,0x6a09e667f3bcc909ULL));
                const bool acquired=model.acquired(measurement.range_m,uniform);
                last_range_generation_audit_.push_back({range_batch_count_,measurement.edge,
                    measurement.range_m,model.acquisitionProbability(measurement.range_m),uniform,acquired});
                dropped=!acquired;
            } else if (config_.cbf2026_uwb_channel.enabled) {
                const auto& model = config_.cbf2026_uwb_channel;
                const double uniform = range_noise_detail::openUnit(
                    range_noise_detail::keyedBits(model.link_seed, range_batch_count_,
                        measurement.edge, 0x6a09e667f3bcc909ULL));
                const bool acquired = model.acquired(measurement.range_m, uniform);
                last_range_generation_audit_.push_back({
                    range_batch_count_, measurement.edge, measurement.range_m,
                    model.acquisitionProbability(measurement.range_m), uniform, acquired});
                dropped = !acquired;
            }
            if (dropped) {
                continue;
            }
            RangeMeasurement accepted = measurement;
            if (config_.cbf2026_uwb_channel.enabled) {
                const double true_sigma =
                    config_.cbf2026_uwb_channel.rangingStdM(measurement.range_m);
                accepted.range_m +=
                    true_sigma * field.standard_normal + config_.range_positive_bias_m;
                const double causal_range_m = std::max(0.0, accepted.range_m);
                const double causal_sigma =
                    config_.cbf2026_uwb_channel.rangingStdM(causal_range_m);
                accepted.variance_m2 = causal_sigma * causal_sigma;
            } else if (config_.range_noise_std_m > 0.0) {
                accepted.range_m += config_.range_noise_std_m *
                    field.standard_normal;
                accepted.variance_m2 = std::max(
                    accepted.variance_m2,
                    config_.range_noise_std_m * config_.range_noise_std_m);
            }
            const std::string range_id = measurement.edge.id();
            const NodeId master = std::find(
                mobile_ids_.begin(), mobile_ids_.end(),
                measurement.edge.first) != mobile_ids_.end()
                ? measurement.edge.first : measurement.edge.second;
            const InterimMasterMessage update =
                estimator_.makeUpdate(master, accepted);
            if (config_.normalized_range_innovation_gate_sigma > 0.0) {
                if (!std::isfinite(update.innovation_variance) ||
                    update.innovation_variance <= 0.0 ||
                    std::abs(update.innovation) >
                        config_.normalized_range_innovation_gate_sigma *
                            std::sqrt(update.innovation_variance)) {
                    continue;
                }
            } else if (std::abs(update.innovation) >
                config_.maximum_accepted_range_innovation_m) {
                continue;
            }
            range_last_observation_s_[range_id] =
                swarm_.robots.front()->runtime;
            range_quality_[range_id] = 1.0;
            range_variance_m2_[range_id] = accepted.variance_m2;
            last_accepted_range_batch_audit_.push_back({
                accepted,master,update.innovation,update.innovation_variance});
            estimator_.applyUpdate(update);
        }
        ++range_batch_count_;
    }

    Swarm& swarm_;
    std::vector<NodeId> mobile_ids_;
    std::map<NodeId, Eigen::Vector2d> fixed_positions_;
    GrandFinaleSwarmAdapterConfig config_;
    std::map<NodeId,std::string> limiting_family_memory_;
    // Task 12 Phase 1 throttle telemetry (last feedback batch).
    bool throttle_telemetry_active=false;
    double throttle_telemetry_s=1.0;
    double throttle_telemetry_min_gamma=0.0;
    NodeId throttle_telemetry_owner=0;
    bool throttle_telemetry_v2_active=false;
    std::map<NodeId,double> throttle_telemetry_v2_endpoint_s;
    std::map<NodeId,double> throttle_telemetry_v2_endpoint_signal;
    InterimMasterDekf estimator_;
    LocalSecondOrderSciEstimator sci_estimator_;
    CertifiedCoverageTracker coverage_;
    HybridSupervisor supervisor_;
    CanonicalHocbfQpController controller_;
    BoundarySoftNominalSelector boundary_soft_selector_;
    std::optional<TransitionProposal> pending_proposal_;
    std::optional<TransitionCertificate> pending_certificate_;
    std::size_t union_control_cycles_ = 0;
    bool stage_zero_initialized_ = false;
    std::vector<TransitionCertificate> transition_stack_;
    bool pending_is_retreat_ = false;
    std::string last_certification_reason_;
    std::map<std::string, double> range_last_observation_s_;
    std::map<std::string, double> range_quality_;
    std::map<std::string, double> range_variance_m2_;
    std::vector<AcceptedRangeUpdateAudit> last_accepted_range_batch_audit_;
    std::vector<RangeGenerationAudit> last_range_generation_audit_;
    std::vector<DirectedEdge> auxiliary_range_edges_;
    std::optional<std::map<NodeId, Eigen::Vector2d>> nominal_override_;
    std::optional<Swarm::CertifiedYawRateBatch> yaw_rate_override_;
    std::size_t range_batch_count_ = 0;
    std::size_t last_scheduled_range_count_ = 0;
};

}  // namespace gf
