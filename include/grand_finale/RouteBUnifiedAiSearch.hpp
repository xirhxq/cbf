#pragma once

#include "Swarm.hpp"
#include "grand_finale/GrandFinaleSwarmAdapter.hpp"
#include "grand_finale/RouteBMissionRunner.hpp"
#include "grand_finale/RouteBPlanner.hpp"
#include "grand_finale/Types.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace gf {

struct UnifiedAiSearchConfig {
    double v_axis_mps = 25.0;
    double dt_s = 0.1;
    std::size_t target_update_ticks = 10;
    double focus_distance_m = 400.0;
    double kp = 0.8;
    double kd = 1.8;
    double a_max_mps2 = 4.0;
    double return_accel_mps2 = 2.8;
    double max_yaw_rate_radps = 1.0;
    double sensor_radius_m = 400.0;
    double delta_res_m = 40.0;
    double preferred_standoff_m = 130.0;
    double min_cert_standoff_m = 55.0;
    double d_plan_m = 780.0;
    double y_min_m = 60.0;
    double d_sep_min_m = 30.0;
    double d_pipe_m = 60.0;
    double collision_lambda1 = 0.2;
    bool fully_adaptive = false;
    double d_dep_m = 850.0;
    double ref_lambda1 = 0.2;
    double ref_lambda2 = 1.0;
    double cone_margin_m = 25.0;
    double track_margin_m = 12.0;
    bool disable_adaptive_deff = false;
};

struct UnifiedAiDiskConstraint {
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    double radius_m = 0.0;
};

struct UnifiedAiHalfspaceConstraint {
    // a.dot(g) <= b
    Eigen::Vector2d a = Eigen::Vector2d::Zero();
    double b = 0.0;
};

struct UnifiedAiUnit {
    std::string id;
    std::vector<NodeId> members;
    std::vector<NodeId> head_ids;
    std::vector<NodeId> direct_beacon_ids;
    Eigen::Vector2d pivot = Eigen::Vector2d::Zero();
    Eigen::Vector2d nominal_head = Eigen::Vector2d::Zero();
    std::map<NodeId, Eigen::Vector2d> nominal_slots;
    std::map<NodeId, Eigen::Vector2d> beacons;
    std::map<NodeId, std::pair<NodeId, NodeId>> parents;
    std::map<NodeId, Eigen::Matrix2d> A;
    std::map<NodeId, Eigen::Matrix2d> A_inv;
    std::vector<UnifiedAiDiskConstraint> outer_disks;
    std::vector<UnifiedAiHalfspaceConstraint> outer_halfspaces;
    double r_min_m = 30.0;
    double r_max_bound_m = std::numeric_limits<double>::infinity();
    double d_plan_m = 780.0;
    double y_min_m = 60.0;
    double d_sep_min_m = 30.0;
    bool use_per_edge_d_max = false;
    std::map<std::pair<NodeId, NodeId>, double> edge_d_max;

    double edgeLimit(NodeId id, NodeId p) const {
        if (!use_per_edge_d_max) return d_plan_m;
        const auto it = edge_d_max.find({id, p});
        return (it != edge_d_max.end()) ? it->second : d_plan_m;
    }

    void updateAdaptiveEdgeLimits(
        const std::map<NodeId, double>& est_eps,
        const std::map<NodeId, double>& est_rho,
        double d_dep_m = 850.0,
        double ref_lambda1 = 0.2,
        double track_margin_m = 12.0,
        double ref_lambda2 = 1.0,
        double a_max_mps2 = 5.5,
        const std::map<NodeId, Eigen::Vector2d>* cur_positions = nullptr,
        bool disable_adaptive_deff = false) {
        (void)cur_positions;
        use_per_edge_d_max = true;
        edge_d_max.clear();
        outer_disks.clear();
        r_max_bound_m = std::numeric_limits<double>::infinity();
        const double l1 = std::max(1.0e-6, ref_lambda1);
        const double l2 = std::max(1.0e-6, ref_lambda2);
        const double inv_rate_sum = (1.0 / l1) + (1.0 / l2);

        const double d_floor = d_sep_min_m + 10.0;
        for (NodeId id : members) {
            const auto& ps = parents.at(id);
            const Eigen::Matrix2d& ai = A.at(id);
            const double norm_ai = simMatrixNorm(ai);
            const double ei = est_eps.count(id) ? est_eps.at(id) : 0.0;
            const double ri = est_rho.count(id) ? est_rho.at(id) : 0.0;
            for (NodeId p : {ps.first, ps.second}) {
                const bool p_is_beacon = (beacons.count(p) != 0);
                double d_eff = d_dep_m;
                if (!disable_adaptive_deff) {
                    const double ep = p_is_beacon ? 0.0 : (est_eps.count(p) ? est_eps.at(p) : 0.0);
                    const double rp = p_is_beacon ? 0.0 : (est_rho.count(p) ? est_rho.at(p) : 0.0);
                    const double eps_sum = ei + ep;
                    const double rho_sum = ri + rp;
                    const double c_share = p_is_beacon ? 1.0 : 2.0; // = 1 / s_ij
                    // Strictly-sufficient closed-form zero-singularity adaptive reference bound from squared HOCBF:
                    const double rad_sq = d_dep_m * d_dep_m
                        - (2.0 * c_share * std::sqrt(2.0) * a_max_mps2 * eps_sum) / (l1 * l2);
                    d_eff = std::max(
                        d_floor,
                        std::sqrt(std::max(0.0, rad_sq)) - eps_sum - inv_rate_sum * rho_sum - track_margin_m);
                }
                edge_d_max[{id, p}] = d_eff;
                if (p_is_beacon) {
                    const Eigen::Vector2d c = pivot + A_inv.at(id) * (beacons.at(p) - pivot);
                    const double rad = d_eff / norm_ai;
                    outer_disks.push_back({c, rad});
                    r_max_bound_m = std::min(r_max_bound_m, (c - pivot).norm() + rad);
                } else {
                    const Eigen::Matrix2d diff_a = ai - A.at(p);
                    const double n_diff = simMatrixNorm(diff_a);
                    if (n_diff > 1.0e-12) {
                        const double rad = d_eff / n_diff;
                        outer_disks.push_back({pivot, rad});
                        r_max_bound_m = std::min(r_max_bound_m, rad);
                    }
                }
            }
        }
    }

    std::optional<Eigen::Vector2d> feasibleAnchor(
        const std::vector<UnifiedAiHalfspaceConstraint>* extra_halfspaces = nullptr) const {
        if (isFeasibleVirtualTarget(nominal_head, 1.0e-6, extra_halfspaces)) {
            return nominal_head;
        }
        if (!use_per_edge_d_max) {
            return std::nullopt;
        }
        const Eigen::Vector2d nom_vec = nominal_head - pivot;
        const double nom_norm = nom_vec.norm();
        if (nom_norm <= 1.0e-9) return std::nullopt;
        double alpha_upper = 1.0;
        for (NodeId id : members) {
            const auto& ps = parents.at(id);
            for (NodeId p : {ps.first, ps.second}) {
                if (beacons.count(p) == 0) {
                    const double nom_e = (nominal_slots.at(id) - nominal_slots.at(p)).norm();
                    if (nom_e > 1.0e-9) {
                        alpha_upper = std::min(alpha_upper, edgeLimit(id, p) / nom_e);
                    }
                }
            }
        }
        const double alpha_min = r_min_m / nom_norm;
        if (alpha_upper < alpha_min) return std::nullopt;
        for (const double frac : {0.999, 0.98, 0.92, 0.85, 0.75, 0.65, 0.55, 0.45, 0.35}) {
            const double a = alpha_upper * frac;
            if (a < alpha_min) continue;
            const Eigen::Vector2d cand = pivot + a * nom_vec;
            if (isFeasibleVirtualTarget(cand, 1.0e-6, extra_halfspaces)) {
                return cand;
            }
        }
        return std::nullopt;
    }

    static double simMatrixNorm(const Eigen::Matrix2d& m) {
        return std::hypot(m(0, 0), m(1, 0));
    }

    static Eigen::Matrix2d simMatrixInverse(const Eigen::Matrix2d& m) {
        const double a = m(0, 0);
        const double b = m(1, 0);
        const double det = a * a + b * b;
        if (det <= 1.0e-18) {
            throw std::invalid_argument("singular similarity matrix in UnifiedAiUnit");
        }
        Eigen::Matrix2d inv;
        inv << a / det, b / det, -b / det, a / det;
        return inv;
    }

    std::map<NodeId, Eigen::Vector2d> liftMembers(const Eigen::Vector2d& g) const {
        std::map<NodeId, Eigen::Vector2d> q;
        const Eigen::Vector2d dg = g - pivot;
        for (NodeId id : members) {
            q[id] = pivot + A.at(id) * dg;
        }
        return q;
    }

    bool isOuterFeasible(
        const Eigen::Vector2d& g,
        double tol = 1.0e-6,
        const std::vector<UnifiedAiHalfspaceConstraint>* extra_halfspaces = nullptr) const {
        if (!g.allFinite()) return false;
        for (const auto& d : outer_disks) {
            if ((g - d.center).norm() > d.radius_m + tol) return false;
        }
        for (const auto& hs : outer_halfspaces) {
            if (hs.a.dot(g) > hs.b + tol) return false;
        }
        if (extra_halfspaces != nullptr) {
            for (const auto& hs : *extra_halfspaces) {
                if (hs.a.dot(g) > hs.b + tol) return false;
            }
        }
        return true;
    }

    bool isFeasibleVirtualTarget(
        const Eigen::Vector2d& g,
        double tol = 1.0e-6,
        const std::vector<UnifiedAiHalfspaceConstraint>* extra_halfspaces = nullptr) const {
        if (!g.allFinite()) return false;
        if ((g - pivot).norm() + tol < r_min_m) return false;
        if (extra_halfspaces != nullptr) {
            for (const auto& hs : *extra_halfspaces) {
                if (hs.a.dot(g) > hs.b + tol) return false;
            }
        }
        const auto q = liftMembers(g);
        for (NodeId id : members) {
            if (q.at(id).y() < y_min_m - tol) return false;
            const auto& ps = parents.at(id);
            for (NodeId p : {ps.first, ps.second}) {
                const Eigen::Vector2d ppos = beacons.count(p) ? beacons.at(p) : q.at(p);
                const double lim = edgeLimit(id, p);
                if ((q.at(id) - ppos).norm() > lim + tol) return false;
            }
            for (NodeId bid : direct_beacon_ids) {
                if ((q.at(id) - beacons.at(bid)).norm() < d_sep_min_m - tol) return false;
            }
        }
        for (std::size_t i = 0; i < members.size(); ++i) {
            for (std::size_t j = i + 1; j < members.size(); ++j) {
                if ((q.at(members[i]) - q.at(members[j])).norm() < d_sep_min_m - tol) {
                    return false;
                }
            }
        }
        return true;
    }

    Eigen::Vector2d projectVirtualTarget(
        const Eigen::Vector2d& raw,
        const std::vector<UnifiedAiHalfspaceConstraint>* extra_halfspaces = nullptr) const {
        if (!raw.allFinite()) {
            const auto anc = feasibleAnchor(extra_halfspaces);
            return anc.has_value() ? *anc : nominal_head;
        }
        if (isFeasibleVirtualTarget(raw, 1.0e-6, extra_halfspaces)) return raw;

        auto bisect_toward_anchor = [&](const Eigen::Vector2d& pt, const Eigen::Vector2d& anchor) -> Eigen::Vector2d {
            if (isFeasibleVirtualTarget(pt, 1.0e-6, extra_halfspaces)) return pt;
            double lo = 0.0;
            double hi = 1.0;
            for (int it = 0; it < 36; ++it) {
                const double mid = 0.5 * (lo + hi);
                const Eigen::Vector2d cand = (1.0 - mid) * anchor + mid * pt;
                if (isFeasibleVirtualTarget(cand, 1.0e-6, extra_halfspaces)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return ((1.0 - lo) * anchor + lo * pt).eval();
        };

        // Dykstra-style cyclic projection onto convex outer constraints (disks + halfspaces)
        Eigen::Vector2d cur = raw;
        const std::size_t extra_n = extra_halfspaces ? extra_halfspaces->size() : 0;
        const std::size_t num_c = outer_disks.size() + outer_halfspaces.size() + extra_n;
        if (!isOuterFeasible(cur, 1.0e-7, extra_halfspaces)) {
            std::vector<Eigen::Vector2d> inc(num_c, Eigen::Vector2d::Zero());
            for (int iter = 0; iter < 48; ++iter) {
                std::size_t ci = 0;
                for (const auto& d : outer_disks) {
                    const Eigen::Vector2d y = cur + inc[ci];
                    const Eigen::Vector2d diff = y - d.center;
                    const double n = diff.norm();
                    const Eigen::Vector2d p = (n > d.radius_m && n > 1.0e-12)
                        ? (d.center + diff * (d.radius_m / n)).eval()
                        : y;
                    inc[ci] = y - p;
                    cur = p;
                    ++ci;
                }
                for (const auto& hs : outer_halfspaces) {
                    const Eigen::Vector2d y = cur + inc[ci];
                    const double viol = hs.a.dot(y) - hs.b;
                    const double a2 = hs.a.squaredNorm();
                    const Eigen::Vector2d p = (viol > 0.0 && a2 > 1.0e-18)
                        ? (y - (viol / a2) * hs.a).eval()
                        : y;
                    inc[ci] = y - p;
                    cur = p;
                    ++ci;
                }
                if (extra_halfspaces != nullptr) {
                    for (const auto& hs : *extra_halfspaces) {
                        const Eigen::Vector2d y = cur + inc[ci];
                        const double viol = hs.a.dot(y) - hs.b;
                        const double a2 = hs.a.squaredNorm();
                        const Eigen::Vector2d p = (viol > 0.0 && a2 > 1.0e-18)
                            ? (y - (viol / a2) * hs.a).eval()
                            : y;
                        inc[ci] = y - p;
                        cur = p;
                        ++ci;
                    }
                }
                if (isOuterFeasible(cur, 1.0e-6, extra_halfspaces)) break;
            }
        }

        // Enforce inner minimum separation radius around pivot
        const Eigen::Vector2d rel = cur - pivot;
        const double r = rel.norm();
        if (r < r_min_m) {
            const Eigen::Vector2d nom_dir = (nominal_head - pivot).normalized();
            const Eigen::Vector2d dir = (r > 1.0e-6) ? (rel / r).eval() : nom_dir;
            cur = pivot + dir * (r_min_m + 1.0e-4);
        }

        if (!isFeasibleVirtualTarget(cur, 1.0e-5, extra_halfspaces)) {
            if (!use_per_edge_d_max) {
                cur = bisect_toward_anchor(cur, nominal_head);
            } else {
                const auto anc = feasibleAnchor(extra_halfspaces);
                if (anc.has_value()) {
                    cur = bisect_toward_anchor(cur, *anc);
                }
            }
        }
        return cur;
    }

    /**
     * Checks whether any feasible virtual target lets a member cover `cell`
     * within `effective_sensor_radius_m` (without requiring full distance ranking).
     */
    bool isCellReachable(
        const Eigen::Vector2d& cell,
        double effective_sensor_radius_m,
        const std::map<NodeId, double>* member_eff_r = nullptr) const {
        if ((cell - pivot).norm() > r_max_bound_m + effective_sensor_radius_m + 1.0e-3) {
            return false;
        }
        const double r2 = effective_sensor_radius_m * effective_sensor_radius_m;
        auto covers = [&](const Eigen::Vector2d& g) {
            if (use_per_edge_d_max && !isFeasibleVirtualTarget(g, 1.0e-3)) {
                return false;
            }
            const Eigen::Vector2d dg = g - pivot;
            for (NodeId id : members) {
                double lim2 = r2;
                if (member_eff_r != nullptr) {
                    const auto it = member_eff_r->find(id);
                    if (it != member_eff_r->end()) lim2 = it->second * it->second;
                }
                if ((pivot + A.at(id) * dg - cell).squaredNorm() <= lim2) {
                    return true;
                }
            }
            return false;
        };

        const Eigen::Vector2d gh = projectVirtualTarget(cell);
        if (covers(gh)) return true;

        for (NodeId id : members) {
            const Eigen::Vector2d g_raw = pivot + A_inv.at(id) * (cell - pivot);
            const Eigen::Vector2d gp = projectVirtualTarget(g_raw);
            if (covers(gp)) return true;
        }
        return false;
    }

    /**
     * Picks the nearest feasible virtual target to `current_g` that brings a
     * unit member within `effective_sensor_radius_m` of `cell`, placing the
     * member at a preferred certification standoff when feasible so the
     * forward sector angular containment margin holds cleanly.
     */
    std::optional<Eigen::Vector2d> bestFeasibleVirtualTargetForCell(
        const Eigen::Vector2d& cell,
        const Eigen::Vector2d& current_g,
        double effective_sensor_radius_m,
        double preferred_standoff_m = 130.0,
        const std::vector<UnifiedAiHalfspaceConstraint>* extra_halfspaces = nullptr,
        const std::map<NodeId, double>* member_eff_r = nullptr) const {
        if ((cell - pivot).norm() > r_max_bound_m + effective_sensor_radius_m + 1.0e-3) {
            return std::nullopt;
        }
        const double r2 = effective_sensor_radius_m * effective_sensor_radius_m;
        auto covers = [&](const Eigen::Vector2d& g) {
            if (use_per_edge_d_max && !isFeasibleVirtualTarget(g, 1.0e-3, extra_halfspaces)) {
                return false;
            }
            const Eigen::Vector2d dg = g - pivot;
            for (NodeId id : members) {
                double lim2 = r2;
                if (member_eff_r != nullptr) {
                    const auto it = member_eff_r->find(id);
                    if (it != member_eff_r->end()) lim2 = it->second * it->second;
                }
                if ((pivot + A.at(id) * dg - cell).squaredNorm() <= lim2) {
                    return true;
                }
            }
            return false;
        };

        std::optional<Eigen::Vector2d> best_g;
        double best_cost = std::numeric_limits<double>::infinity();

        auto consider_member_aim = [&](NodeId id, bool allow_zero_standoff) {
            const Eigen::Vector2d direct_q = cell;
            const Eigen::Vector2d g_direct = projectVirtualTarget(
                pivot + A_inv.at(id) * (direct_q - pivot), extra_halfspaces);
            const double direct_err = ((pivot + A.at(id) * (g_direct - pivot)) - cell).norm();

            std::vector<Eigen::Vector2d> cands;
            const Eigen::Vector2d q_cur = pivot + A.at(id) * (current_g - pivot);
            const Eigen::Vector2d from_cell_to_cur = q_cur - cell;
            const Eigen::Vector2d from_cell_to_piv = pivot - cell;
            if (from_cell_to_cur.norm() > 1.0e-3 && direct_err < 1.0) {
                cands.push_back(cell + from_cell_to_cur.normalized() * preferred_standoff_m);
            }
            if (from_cell_to_piv.norm() > 1.0e-3 && direct_err < 1.0) {
                cands.push_back(cell + from_cell_to_piv.normalized() * preferred_standoff_m);
            }
            if (allow_zero_standoff || cands.empty() || direct_err >= 1.0) {
                cands.push_back(direct_q);
            }

            for (const auto& q_want : cands) {
                const Eigen::Vector2d g_cand = projectVirtualTarget(
                    pivot + A_inv.at(id) * (q_want - pivot), extra_halfspaces);
                if (!covers(g_cand)) continue;
                const double d_q = ((pivot + A.at(id) * (g_cand - pivot)) - cell).norm();
                // Penalize landing inside the blind close-range cone (< 55 m) when avoidable
                const double close_pen = (d_q < 55.0) ? 250.0 : 0.0;
                const bool is_head = (std::find(head_ids.begin(), head_ids.end(), id) != head_ids.end());
                const double head_bonus = is_head ? 0.0 : 40.0;
                const double cost = (g_cand - current_g).norm() + close_pen + head_bonus;
                if (cost < best_cost) {
                    best_cost = cost;
                    best_g = g_cand;
                }
            }
        };

        for (NodeId hid : head_ids) {
            consider_member_aim(hid, true);
        }
        if (!best_g.has_value()) {
            for (NodeId id : members) {
                consider_member_aim(id, true);
            }
        } else if (best_cost > 400.0) {
            // Also check if another member reaches this cell much closer to current_g
            for (NodeId id : members) {
                consider_member_aim(id, true);
            }
        }
        return best_g;
    }
};

inline std::vector<UnifiedAiUnit> extractUnifiedAiUnits(
    const RouteBTriangulation& tri,
    double d_plan_m = 780.0,
    double y_min_m = 60.0,
    double d_sep_min_m = 30.0) {
    if (tri.mobile_ids.empty()) {
        throw std::invalid_argument("extractUnifiedAiUnits: empty mobile_ids");
    }

    // Connected components over mobile-mobile reference edges
    std::map<NodeId, std::vector<NodeId>> undirected;
    for (NodeId id : tri.mobile_ids) undirected[id];
    for (NodeId id : tri.mobile_ids) {
        const auto& ps = tri.parents.at(id);
        for (NodeId p : {ps.first, ps.second}) {
            if (!tri.isBeacon(p)) {
                undirected[id].push_back(p);
                undirected[p].push_back(id);
            }
        }
    }

    std::set<NodeId> seen;
    std::vector<std::vector<NodeId>> comps;
    for (NodeId seed : tri.mobile_ids) {
        if (!seen.insert(seed).second) continue;
        std::vector<NodeId> comp;
        std::deque<NodeId> q{seed};
        while (!q.empty()) {
            const NodeId cur = q.front();
            q.pop_front();
            comp.push_back(cur);
            for (NodeId nb : undirected[cur]) {
                if (seen.insert(nb).second) q.push_back(nb);
            }
        }
        std::sort(comp.begin(), comp.end());
        comps.push_back(std::move(comp));
    }

    std::vector<UnifiedAiUnit> units;
    units.reserve(comps.size());
    Eigen::Matrix2d j_mat;
    j_mat << 0.0, -1.0, 1.0, 0.0;

    for (std::size_t ui = 0; ui < comps.size(); ++ui) {
        UnifiedAiUnit u;
        u.id = "U" + std::to_string(ui);
        u.members = comps[ui];
        u.d_plan_m = d_plan_m;
        u.y_min_m = y_min_m;
        u.d_sep_min_m = d_sep_min_m;

        std::set<NodeId> direct_b;
        for (NodeId id : u.members) {
            u.nominal_slots[id] = tri.positions.at(id);
            const auto& ps = tri.parents.at(id);
            u.parents[id] = ps;
            for (NodeId p : {ps.first, ps.second}) {
                if (tri.isBeacon(p)) direct_b.insert(p);
            }
        }
        if (direct_b.empty()) {
            throw std::runtime_error("UnifiedAiUnit has no direct coastal beacon");
        }
        u.pivot = Eigen::Vector2d::Zero();
        for (NodeId bid : direct_b) {
            u.direct_beacon_ids.push_back(bid);
            u.beacons[bid] = tri.beacons.at(bid);
            u.pivot += tri.beacons.at(bid);
        }
        u.pivot /= static_cast<double>(u.direct_beacon_ids.size());

        double max_r = -1.0;
        for (NodeId id : u.members) {
            max_r = std::max(max_r, (u.nominal_slots.at(id) - u.pivot).norm());
        }
        for (NodeId id : u.members) {
            if ((u.nominal_slots.at(id) - u.pivot).norm() >= max_r - 1.0e-3) {
                u.head_ids.push_back(id);
            }
        }
        u.nominal_head = Eigen::Vector2d::Zero();
        for (NodeId hid : u.head_ids) {
            u.nominal_head += u.nominal_slots.at(hid);
        }
        u.nominal_head /= static_cast<double>(u.head_ids.size());

        const Eigen::Vector2d w = u.nominal_head - u.pivot;
        const double w2 = w.squaredNorm();
        if (w2 <= 1.0e-9) {
            throw std::runtime_error("degenerate zero nominal_head vector");
        }
        const Eigen::Vector2d jw = j_mat * w;
        for (NodeId id : u.members) {
            const Eigen::Vector2d z = u.nominal_slots.at(id) - u.pivot;
            const Eigen::Matrix2d ai =
                ((z.dot(w) * Eigen::Matrix2d::Identity()) + (z.dot(jw) * j_mat)) / w2;
            u.A[id] = ai;
            u.A_inv[id] = UnifiedAiUnit::simMatrixInverse(ai);
        }

        // Exact convex outer constraints in g-space
        for (NodeId id : u.members) {
            const auto& ps = u.parents.at(id);
            const Eigen::Matrix2d& ai = u.A.at(id);
            const double norm_ai = UnifiedAiUnit::simMatrixNorm(ai);
            for (NodeId p : {ps.first, ps.second}) {
                if (u.beacons.count(p)) {
                    const Eigen::Vector2d c =
                        u.pivot + u.A_inv.at(id) * (u.beacons.at(p) - u.pivot);
                    const double rad = d_plan_m / norm_ai;
                    u.outer_disks.push_back({c, rad});
                    u.r_max_bound_m = std::min(u.r_max_bound_m, (c - u.pivot).norm() + rad);
                } else {
                    const Eigen::Matrix2d diff_a = ai - u.A.at(p);
                    const double n_diff = UnifiedAiUnit::simMatrixNorm(diff_a);
                    if (n_diff > 1.0e-12) {
                        const double rad = d_plan_m / n_diff;
                        u.outer_disks.push_back({u.pivot, rad});
                        u.r_max_bound_m = std::min(u.r_max_bound_m, rad);
                    }
                }
            }
            const Eigen::RowVector2d r1 = ai.row(1);
            const Eigen::Vector2d hs_a = -r1.transpose();
            const double hs_b = u.pivot.y() - y_min_m - r1.dot(u.pivot);
            u.outer_halfspaces.push_back({hs_a, hs_b});
        }

        u.r_min_m = d_sep_min_m;
        for (std::size_t i = 0; i < u.members.size(); ++i) {
            for (std::size_t j = i + 1; j < u.members.size(); ++j) {
                const double n_diff = UnifiedAiUnit::simMatrixNorm(
                    u.A.at(u.members[i]) - u.A.at(u.members[j]));
                if (n_diff > 1.0e-12) {
                    u.r_min_m = std::max(u.r_min_m, d_sep_min_m / n_diff);
                }
            }
        }

        if (!u.isFeasibleVirtualTarget(u.nominal_head)) {
            throw std::runtime_error(
                "UnifiedAiUnit " + u.id + " nominal_head violates d_plan/y_min/d_sep");
        }
        units.push_back(std::move(u));
    }
    return units;
}

inline double gridCellCenterX(const GridWorld& grid, int ix) {
    const double r = (static_cast<double>(ix) + 0.5) / static_cast<double>(grid.xNum);
    return grid.xLim.first * (1.0 - r) + grid.xLim.second * r;
}

inline double gridCellCenterY(const GridWorld& grid, int iy) {
    const double r = (static_cast<double>(iy) + 0.5) / static_cast<double>(grid.yNum);
    return grid.yLim.first * (1.0 - r) + grid.yLim.second * r;
}

inline std::vector<bool> computeExactAiUnitReachableMask(
    const UnifiedAiUnit& unit,
    const GridWorld& grid,
    double effective_sensor_radius_m) {
    std::vector<bool> mask(grid.valid.size(), false);
    for (int ix = 0; ix < grid.xNum; ++ix) {
        const double cx = gridCellCenterX(grid, ix);
        for (int iy = 0; iy < grid.yNum; ++iy) {
            const int idx = grid.getIndex(ix, iy);
            if (!grid.valid[static_cast<std::size_t>(idx)]) continue;
            const double cy = gridCellCenterY(grid, iy);
            if (unit.isCellReachable(Eigen::Vector2d(cx, cy), effective_sensor_radius_m)) {
                mask[static_cast<std::size_t>(idx)] = true;
            }
        }
    }
    return mask;
}

inline GridWorld buildGridWorldForConvexPolygon(
    const std::vector<Eigen::Vector2d>& vertices,
    double cell_size_m = 10.0) {
    double x_min = std::numeric_limits<double>::infinity();
    double x_max = -std::numeric_limits<double>::infinity();
    double y_min = std::numeric_limits<double>::infinity();
    double y_max = -std::numeric_limits<double>::infinity();
    for (const auto& v : vertices) {
        x_min = std::min(x_min, v.x());
        x_max = std::max(x_max, v.x());
        y_min = std::min(y_min, v.y());
        y_max = std::max(y_max, v.y());
    }
    const int x_num = static_cast<int>(std::llround((x_max - x_min) / cell_size_m));
    const int y_num = static_cast<int>(std::llround((y_max - y_min) / cell_size_m));
    GridWorld grid({x_min, x_max}, x_num, {y_min, y_max}, y_num);
    Polygon poly;
    poly.n = static_cast<int>(vertices.size());
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        poly.p[i + 1] = Point(vertices[i].x(), vertices[i].y());
    }
    grid.initializeValidCellCenters(poly);
    grid.reset(false);
    return grid;
}

inline double computeExactAiMultiFormationReachableFraction(
    const std::vector<const RouteBTriangulation*>& tris,
    const std::vector<Eigen::Vector2d>& vertices,
    double sensor_radius_m = 400.0,
    double delta_res_m = 40.0,
    double d_plan_m = 780.0,
    double y_min_m = 60.0,
    double d_sep_min_m = 30.0,
    double cell_size_m = 10.0) {
    const GridWorld grid = buildGridWorldForConvexPolygon(vertices, cell_size_m);
    const double eff_r = std::max(10.0, sensor_radius_m - delta_res_m);
    std::vector<bool> uni(grid.valid.size(), false);
    for (const auto* tri : tris) {
        const auto units = extractUnifiedAiUnits(*tri, d_plan_m, y_min_m, d_sep_min_m);
        for (const auto& u : units) {
            const auto umask = computeExactAiUnitReachableMask(u, grid, eff_r);
            for (std::size_t k = 0; k < uni.size(); ++k) {
                if (umask[k]) uni[k] = true;
            }
        }
    }
    std::size_t cnt = 0;
    for (std::size_t k = 0; k < uni.size(); ++k) {
        if (grid.valid[k] && uni[k]) ++cnt;
    }
    return grid.validCount > 0
        ? static_cast<double>(cnt) / static_cast<double>(grid.validCount)
        : 0.0;
}

namespace unified_ai_detail {

inline double pointToSegmentDist2D(
    const Eigen::Vector2d& p,
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b) {
    const Eigen::Vector2d ab = b - a;
    const double ab2 = ab.squaredNorm();
    if (ab2 <= 1.0e-18) return (p - a).norm();
    const double t = std::clamp((p - a).dot(ab) / ab2, 0.0, 1.0);
    return (p - (a + t * ab)).norm();
}

inline double segmentToSegmentDist2D(
    const Eigen::Vector2d& a1,
    const Eigen::Vector2d& a2,
    const Eigen::Vector2d& b1,
    const Eigen::Vector2d& b2) {
    auto cross2 = [](const Eigen::Vector2d& u, const Eigen::Vector2d& v) {
        return u.x() * v.y() - u.y() * v.x();
    };
    const Eigen::Vector2d r = a2 - a1;
    const Eigen::Vector2d s = b2 - b1;
    const double rxs = cross2(r, s);
    const Eigen::Vector2d qp = b1 - a1;
    if (std::abs(rxs) > 1.0e-12) {
        const double t = cross2(qp, s) / rxs;
        const double u = cross2(qp, r) / rxs;
        if (t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0) {
            return 0.0;
        }
    }
    return std::min({
        pointToSegmentDist2D(a1, b1, b2),
        pointToSegmentDist2D(a2, b1, b2),
        pointToSegmentDist2D(b1, a1, a2),
        pointToSegmentDist2D(b2, a1, a2),
    });
}

}  // namespace unified_ai_detail

class UnifiedAiSearchPolicy {
public:
    UnifiedAiSearchPolicy(
        const RouteBTriangulation& active_tri,
        const UnifiedAiSearchConfig& cfg = {})
        : tri_(active_tri),
          cfg_(cfg),
          units_(extractUnifiedAiUnits(
              active_tri,
              cfg.fully_adaptive
                  ? std::max(cfg.d_sep_min_m + 10.0, cfg.d_dep_m - cfg.cone_margin_m)
                  : cfg.d_plan_m,
              cfg.y_min_m,
              cfg.d_sep_min_m)) {
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            g_cur_.push_back(units_[ui].nominal_head);
            g_goal_.push_back(units_[ui].nominal_head);
            aim_points_.push_back(units_[ui].nominal_head + Eigen::Vector2d(0.0, 200.0));
        }
        inter_unit_blocked_.assign(units_.size(), false);
        for (NodeId id : tri_.mobile_ids) {
            aim_cell_indices_[id] = -1;
            node_aim_points_[id] = tri_.positions.at(id) + Eigen::Vector2d(0.0, 200.0);
            last_desired_speeds_[id] = 0.0;
            last_desired_clipped_[id] = false;
        }
    }

    const std::vector<UnifiedAiUnit>& units() const { return units_; }
    const std::vector<Eigen::Vector2d>& currentVirtualTargets() const { return g_cur_; }

    void setReturnToNominalMode(bool enabled) {
        return_to_nominal_ = enabled;
        if (enabled) {
            for (std::size_t ui = 0; ui < units_.size(); ++ui) {
                g_goal_[ui] = units_[ui].nominal_head;
            }
        }
    }

    bool returnToNominalMode() const { return return_to_nominal_; }

    bool nominalSettled(
        const JointEstimateSnapshot& estimate,
        double pos_tol_m = 4.0,
        double vel_tol_mps = 0.8) const {
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            if ((g_cur_[ui] - units_[ui].nominal_head).norm() > 1.0e-3) {
                return false;
            }
        }
        for (std::size_t i = 0; i < estimate.mobile_ids.size(); ++i) {
            const NodeId id = estimate.mobile_ids[i];
            const Eigen::Vector2d p = estimate.mean.segment<2>(4 * static_cast<Eigen::Index>(i));
            const Eigen::Vector2d v = estimate.mean.segment<2>(4 * static_cast<Eigen::Index>(i) + 2);
            if ((p - tri_.positions.at(id)).norm() > pos_tol_m || v.norm() > vel_tol_mps) {
                return false;
            }
        }
        return true;
    }

    std::size_t remainingReachableUncertifiedCount(
        const GridWorld& cert_grid,
        int cert_covered_count = -1) {
        ensureGridInitialized(cert_grid);
        compactUncertifiedLists(cert_grid, cert_covered_count);
        return uncertified_reachable_indices_.size();
    }

    struct RealtimeReachabilityStatus {
        std::size_t reachable_uncertified = 0;
        std::size_t unreachable_uncertified = 0;
    };

    RealtimeReachabilityStatus evaluateRealtimeReachability(
        const GridWorld& cert_grid,
        const JointEstimateSnapshot& estimate,
        int cert_covered_count = -1) {
        ensureGridInitialized(cert_grid);
        compactUncertifiedLists(cert_grid, cert_covered_count);
        if (!cfg_.fully_adaptive) {
            const std::size_t unreach =
                (uncertified_valid_indices_.size() > uncertified_reachable_indices_.size())
                    ? (uncertified_valid_indices_.size() - uncertified_reachable_indices_.size())
                    : 0;
            return {uncertified_reachable_indices_.size(), unreach};
        }
        if (uncertified_valid_indices_.empty()) return {0, 0};

        std::map<NodeId, Eigen::Vector2d> est_pos_map;
        std::map<NodeId, double> est_eps, est_rho;
        for (std::size_t i = 0; i < estimate.mobile_ids.size(); ++i) {
            const NodeId id = estimate.mobile_ids[i];
            est_pos_map[id] = estimate.mean.segment<2>(4 * static_cast<Eigen::Index>(i));
            const double raw_eps = detail::positionScaleRadius(
                estimate, id, 3.0, UncertaintyScaleMode::TraceRoot);
            const double raw_rho = detail::velocityScaleRadius(
                estimate, id, 3.0, UncertaintyScaleMode::TraceRoot);
            const auto eit = reach_eps_envelope_.find(id);
            const auto rit = reach_rho_envelope_.find(id);
            est_eps[id] = (eit != reach_eps_envelope_.end()) ? std::max(raw_eps, eit->second) : raw_eps;
            est_rho[id] = (rit != reach_rho_envelope_.end()) ? std::max(raw_rho, rit->second) : raw_rho;
        }
        std::vector<UnifiedAiUnit> eval_units = units_;
        std::vector<std::map<NodeId, double>> unit_member_eff_r(eval_units.size());
        std::vector<double> unit_max_eff_r(eval_units.size(), 10.0);
        for (std::size_t ui = 0; ui < eval_units.size(); ++ui) {
            eval_units[ui].updateAdaptiveEdgeLimits(
                est_eps, est_rho, cfg_.d_dep_m, cfg_.ref_lambda1, cfg_.track_margin_m,
                cfg_.ref_lambda2, cfg_.a_max_mps2, &est_pos_map);
            double max_r = 10.0;
            for (NodeId id : eval_units[ui].members) {
                const double eff_id = std::max(
                    10.0,
                    cfg_.sensor_radius_m - std::max(cfg_.delta_res_m, est_eps.at(id)));
                unit_member_eff_r[ui][id] = eff_id;
                max_r = std::max(max_r, eff_id);
            }
            unit_max_eff_r[ui] = max_r;
        }

        std::size_t unreachable_count =
            (uncertified_valid_indices_.size() > uncertified_reachable_indices_.size())
                ? (uncertified_valid_indices_.size() - uncertified_reachable_indices_.size())
                : 0;
        if (unreachable_count == 0) {
            for (int idx : uncertified_reachable_indices_) {
                const std::size_t uidx = static_cast<std::size_t>(idx);
                if (cert_grid.vis[uidx]) continue;
                const Eigen::Vector2d& c = cell_centers_[uidx];
                bool within_any_bound = false;
                for (std::size_t ui = 0; ui < eval_units.size(); ++ui) {
                    if (!unit_reachable_masks_[ui][uidx]) continue;
                    if ((c - eval_units[ui].pivot).norm() <=
                        eval_units[ui].r_max_bound_m + unit_max_eff_r[ui] + 1.0e-3) {
                        within_any_bound = true;
                        break;
                    }
                }
                if (!within_any_bound) {
                    unreachable_count = 1;
                    break;
                }
            }
        }

        // O(1) fast path: check current assigned task cells first
        for (std::size_t ui = 0; ui < eval_units.size(); ++ui) {
            const int tidx = (ui < task_cell_idx_.size()) ? task_cell_idx_[ui] : -1;
            if (tidx >= 0 && !cert_grid.vis[static_cast<std::size_t>(tidx)]) {
                if (eval_units[ui].isCellReachable(
                        cell_centers_[static_cast<std::size_t>(tidx)],
                        unit_max_eff_r[ui],
                        &unit_member_eff_r[ui])) {
                    return {1, unreachable_count};
                }
            }
        }
        for (int idx : uncertified_reachable_indices_) {
            const std::size_t uidx = static_cast<std::size_t>(idx);
            if (cert_grid.vis[uidx]) continue;
            const Eigen::Vector2d& c = cell_centers_[uidx];
            for (std::size_t ui = 0; ui < eval_units.size(); ++ui) {
                if (!unit_reachable_masks_[ui][uidx]) continue;
                if ((c - eval_units[ui].pivot).norm() >
                    eval_units[ui].r_max_bound_m + unit_max_eff_r[ui] + 1.0e-3) {
                    continue;
                }
                if (eval_units[ui].isCellReachable(c, unit_max_eff_r[ui], &unit_member_eff_r[ui])) {
                    return {1, unreachable_count};
                }
            }
        }
        return {0, std::max<std::size_t>(1, unreachable_count)};
    }

    std::size_t remainingRealtimeReachableUncertifiedCount(
        const GridWorld& cert_grid,
        const JointEstimateSnapshot& estimate,
        int cert_covered_count = -1) {
        return evaluateRealtimeReachability(cert_grid, estimate, cert_covered_count)
            .reachable_uncertified;
    }

    void updateUnitAdaptiveLimitsForTest(
        std::size_t ui,
        const std::map<NodeId, double>& est_eps,
        const std::map<NodeId, double>& est_rho,
        const std::map<NodeId, Eigen::Vector2d>* cur_positions = nullptr) {
        units_.at(ui).updateAdaptiveEdgeLimits(
            est_eps, est_rho, cfg_.d_dep_m, cfg_.ref_lambda1, cfg_.track_margin_m,
            cfg_.ref_lambda2, cfg_.a_max_mps2, cur_positions);
    }

    Eigen::Vector2d computeAdaptiveVirtualTargetStep(
        std::size_t ui,
        const Eigen::Vector2d& g_cur,
        const Eigen::Vector2d& raw_target_g,
        const std::map<NodeId, double>& est_rho,
        bool return_to_nominal) const {
        double v_unit_cap = cfg_.v_axis_mps;
        for (NodeId id : units_[ui].members) {
            const double v_id_cap = computeEffectiveNominalSpeedCap(
                cfg_.v_axis_mps, est_rho.at(id), cfg_.a_max_mps2, cfg_.dt_s);
            const double norm_a = cfg_.fully_adaptive
                ? std::max(1.0, UnifiedAiUnit::simMatrixNorm(units_[ui].A.at(id)))
                : 1.0;
            v_unit_cap = std::min(v_unit_cap, v_id_cap / norm_a);
        }
        const Eigen::Vector2d target_g =
            (cfg_.fully_adaptive && !units_[ui].isFeasibleVirtualTarget(raw_target_g))
                ? units_[ui].projectVirtualTarget(raw_target_g)
                : raw_target_g;
        const Eigen::Vector2d d = target_g - g_cur;
        const double dnorm = d.norm();
        double step_lim = v_unit_cap * cfg_.dt_s;
        if (return_to_nominal) {
            const double a_ret = std::max(0.5, cfg_.return_accel_mps2);
            const double v_g_cap = std::min(v_unit_cap, std::sqrt(2.0 * a_ret * dnorm));
            step_lim = std::max(0.05, v_g_cap * cfg_.dt_s);
        }
        Eigen::Vector2d g_next = (dnorm <= step_lim || dnorm <= 1.0e-12)
            ? target_g
            : (g_cur + d * (step_lim / dnorm)).eval();
        if (!units_[ui].isFeasibleVirtualTarget(g_next)) {
            g_next = units_[ui].projectVirtualTarget(g_next);
        }
        if (cfg_.fully_adaptive && units_[ui].isFeasibleVirtualTarget(g_cur)) {
            const auto q_cur = units_[ui].liftMembers(g_cur);
            auto q_nxt = units_[ui].liftMembers(g_next);
            double max_ratio = 1.0;
            for (NodeId id : units_[ui].members) {
                const double v_id_cap = computeEffectiveNominalSpeedCap(
                    cfg_.v_axis_mps, est_rho.at(id), cfg_.a_max_mps2, cfg_.dt_s);
                const double max_disp = std::max(1.0e-6, v_id_cap * cfg_.dt_s);
                const double disp = (q_nxt.at(id) - q_cur.at(id)).norm();
                max_ratio = std::max(max_ratio, disp / max_disp);
            }
            if (max_ratio > 1.0 + 1.0e-9) {
                const Eigen::Vector2d g_scaled =
                    (g_cur + (g_next - g_cur) / max_ratio).eval();
                if (units_[ui].isFeasibleVirtualTarget(g_scaled)) {
                    g_next = g_scaled;
                    q_nxt = units_[ui].liftMembers(g_next);
                }
            }
            // Sufficient outward-rate taper for squared HOCBF as reference distance approaches d_eff.
            if (!cfg_.disable_adaptive_deff) {
                const double l1 = std::max(1.0e-6, cfg_.ref_lambda1);
                const double l2 = std::max(1.0e-6, cfg_.ref_lambda2);
                const double k_out = 0.70 * (l1 * l2) / (l1 + l2);
                double alpha_out = 1.0;
                for (NodeId id : units_[ui].members) {
                    const auto& ps = units_[ui].parents.at(id);
                    for (NodeId p : {ps.first, ps.second}) {
                        const bool p_is_beacon = (units_[ui].beacons.count(p) != 0);
                        const Eigen::Vector2d& p_cur =
                            p_is_beacon ? units_[ui].beacons.at(p) : q_cur.at(p);
                        const Eigen::Vector2d& p_cand =
                            p_is_beacon ? units_[ui].beacons.at(p) : q_nxt.at(p);
                        const double d_cur = (q_cur.at(id) - p_cur).norm();
                        const double d_cand = (q_nxt.at(id) - p_cand).norm();
                        if (d_cand > d_cur + 1.0e-9) {
                            const double d_lim = units_[ui].edgeLimit(id, p);
                            const double v_out_max = k_out * std::max(0.0, d_lim - d_cur);
                            const double v_out_step = (d_cand - d_cur) / cfg_.dt_s;
                            if (v_out_step > v_out_max + 1.0e-9) {
                                alpha_out = std::min(alpha_out, v_out_max / v_out_step);
                            }
                        }
                    }
                }
                if (alpha_out < 1.0 - 1.0e-9) {
                    const Eigen::Vector2d g_tapered =
                        (g_cur + std::clamp(alpha_out, 0.0, 1.0) * (g_next - g_cur)).eval();
                    if (units_[ui].isFeasibleVirtualTarget(g_tapered)) {
                        g_next = g_tapered;
                    }
                }
            }
        }
        return g_next;
    }

    std::size_t compactionCount() const { return compaction_count_; }
    std::size_t aimWindowHitCount() const { return aim_window_hits_; }
    std::size_t aimWindowFallbackCount() const { return aim_window_fallbacks_; }
    bool isGridInitialized() const { return grid_initialized_; }
    void preinitializeGrid(const GridWorld& cert_grid) {
        ensureGridInitialized(cert_grid);
    }

    void resetUncertifiedForNextPass() {
        uncertified_valid_indices_ = valid_indices_;
        uncertified_reachable_indices_ = any_reachable_indices_;
        cooldown_until_tick_.clear();
        last_aim_refresh_tick_.clear();
        task_cell_idx_.assign(units_.size(), -1);
        stall_ticks_.assign(units_.size(), 0);
        inter_unit_blocked_.assign(units_.size(), false);
        for (auto& [id, idx] : aim_cell_indices_) {
            (void)id;
            idx = -1;
        }
        targets_initialized_ = false;
        last_compact_cert_count_ = -1;
        reach_eps_envelope_.clear();
        reach_rho_envelope_.clear();
    }

    void computeCommands(
        const Swarm& swarm,
        const GrandFinaleSwarmAdapter& adapter,
        const JointEstimateSnapshot& estimate,
        std::size_t tick,
        std::map<NodeId, Eigen::Vector2d>& out_nominal,
        std::map<NodeId, double>& out_yaw_rates) {
        const GridWorld& cert_grid = adapter.coverage().certifiedGrid();
        ensureGridInitialized(cert_grid);
        compactUncertifiedLists(cert_grid, adapter.coverage().certifiedCoveredCount());

        std::map<NodeId, Eigen::Vector2d> est_pos, est_vel;
        std::map<NodeId, double> est_eps, est_rho, cur_yaw;
        for (std::size_t i = 0; i < estimate.mobile_ids.size(); ++i) {
            const NodeId id = estimate.mobile_ids[i];
            est_pos[id] = estimate.mean.segment<2>(4 * static_cast<Eigen::Index>(i));
            est_vel[id] = estimate.mean.segment<2>(4 * static_cast<Eigen::Index>(i) + 2);
            est_eps[id] = detail::positionScaleRadius(
                estimate, id, 3.0, UncertaintyScaleMode::TraceRoot);
            est_rho[id] = detail::velocityScaleRadius(
                estimate, id, 3.0, UncertaintyScaleMode::TraceRoot);
        }
        for (const auto& robot : swarm.robots) {
            cur_yaw[static_cast<NodeId>(robot->id)] = robot->model->getStateVariable("yawRad");
        }

        if (cfg_.fully_adaptive) {
            constexpr double kDecayKeep = 0.995;
            for (const auto& [id, eps_now] : est_eps) {
                auto it = reach_eps_envelope_.find(id);
                if (it == reach_eps_envelope_.end() || eps_now >= it->second) {
                    reach_eps_envelope_[id] = eps_now;
                } else {
                    it->second = kDecayKeep * it->second + (1.0 - kDecayKeep) * eps_now;
                }
            }
            for (const auto& [id, rho_now] : est_rho) {
                auto it = reach_rho_envelope_.find(id);
                if (it == reach_rho_envelope_.end() || rho_now >= it->second) {
                    reach_rho_envelope_[id] = rho_now;
                } else {
                    it->second = kDecayKeep * it->second + (1.0 - kDecayKeep) * rho_now;
                }
            }
            for (std::size_t ui = 0; ui < units_.size(); ++ui) {
                units_[ui].updateAdaptiveEdgeLimits(
                    est_eps, est_rho, cfg_.d_dep_m, cfg_.ref_lambda1, cfg_.track_margin_m,
                    cfg_.ref_lambda2, cfg_.a_max_mps2, &est_pos, cfg_.disable_adaptive_deff);
            }
        }

        const double inv_col_lambda1 = 1.0 / std::max(1.0e-6, cfg_.collision_lambda1);
        std::vector<Eigen::Vector2d> est_heads(units_.size(), Eigen::Vector2d::Zero());
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            for (NodeId hid : units_[ui].head_ids) {
                est_heads[ui] += est_pos.at(hid);
            }
            est_heads[ui] /= static_cast<double>(units_[ui].head_ids.size());
        }

        // Pairwise max HOCBF clearance between any two units (parameter-free)
        std::vector<std::vector<double>> unit_pair_d_clear(
            units_.size(), std::vector<double>(units_.size(), cfg_.d_pipe_m));
        if (units_.size() > 1) {
            for (std::size_t ui = 0; ui < units_.size(); ++ui) {
                for (std::size_t uj = ui + 1; uj < units_.size(); ++uj) {
                    double d_max = cfg_.d_pipe_m;
                    for (NodeId k : units_[ui].members) {
                        const double ek = est_eps.at(k);
                        const double rk = est_rho.at(k);
                        for (NodeId l : units_[uj].members) {
                            const double d_kl = cfg_.d_pipe_m +
                                (ek + est_eps.at(l)) +
                                (rk + est_rho.at(l)) * inv_col_lambda1;
                            d_max = std::max(d_max, d_kl);
                        }
                    }
                    unit_pair_d_clear[ui][uj] = d_max;
                    unit_pair_d_clear[uj][ui] = d_max;
                }
            }
        }

        if (!return_to_nominal_) {
            bool any_task_certified = !targets_initialized_;
            if (targets_initialized_) {
                for (std::size_t ui = 0; ui < units_.size(); ++ui) {
                    if (task_cell_idx_[ui] >= 0 &&
                        cert_grid.vis[static_cast<std::size_t>(task_cell_idx_[ui])]) {
                        any_task_certified = true;
                        break;
                    }
                    // Anti-stall detector: if g_cur arrived at g_goal or is blocked by inter-unit clearance > 4 s
                    const bool near_goal = (g_cur_[ui] - g_goal_[ui]).norm() <= 1.0;
                    const bool blocked =
                        (ui < inter_unit_blocked_.size() && inter_unit_blocked_[ui]);
                    if ((near_goal || blocked) && task_cell_idx_[ui] >= 0) {
                        stall_ticks_[ui] += 1;
                        if (stall_ticks_[ui] >= 40) {
                            cooldown_until_tick_[task_cell_idx_[ui]] = tick + 120;
                            stall_ticks_[ui] = 0;
                            any_task_certified = true;
                        }
                    } else {
                        stall_ticks_[ui] = 0;
                    }
                }
            }
            if (any_task_certified || tick % cfg_.target_update_ticks == 0) {
                updateUnitGoals(
                    cert_grid, est_pos, est_eps, est_rho, cur_yaw,
                    est_heads, unit_pair_d_clear, tick);
                targets_initialized_ = true;
            }
        }

        std::vector<std::map<NodeId, Eigen::Vector2d>> cur_lifted(units_.size());
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            cur_lifted[ui] = units_[ui].liftMembers(g_cur_[ui]);
        }

        auto inter_unit_min_margin = [&](std::size_t ui, const Eigen::Vector2d& g_cand) -> double {
            double min_m = std::numeric_limits<double>::infinity();
            const auto q_cand = units_[ui].liftMembers(g_cand);
            for (std::size_t uj = 0; uj < units_.size(); ++uj) {
                if (uj == ui) continue;
                const double d_spine = unit_pair_d_clear[ui][uj];
                const double m_sp_nom = unified_ai_detail::segmentToSegmentDist2D(
                    units_[ui].pivot, g_cand, units_[uj].pivot, g_cur_[uj]) - d_spine;
                const double m_sp_est = unified_ai_detail::segmentToSegmentDist2D(
                    units_[ui].pivot, g_cand, units_[uj].pivot, est_heads[uj]) - d_spine;
                min_m = std::min(min_m, std::min(m_sp_nom, m_sp_est));

                const auto& q_other = cur_lifted[uj];
                for (NodeId i : units_[ui].members) {
                    const Eigen::Vector2d& qi = q_cand.at(i);
                    const double ei = est_eps.at(i);
                    const double ri = est_rho.at(i);
                    for (NodeId j : units_[uj].members) {
                        const double d_clr = cfg_.d_pipe_m +
                            (ei + est_eps.at(j)) +
                            (ri + est_rho.at(j)) * inv_col_lambda1;
                        const double m_nom = (qi - q_other.at(j)).norm() - d_clr;
                        const double m_est = (qi - est_pos.at(j)).norm() - d_clr;
                        min_m = std::min(min_m, std::min(m_nom, m_est));
                    }
                }
            }
            return min_m;
        };

        auto blocking_neighbor_pivot = [&](std::size_t ui, const Eigen::Vector2d& g_cand) -> Eigen::Vector2d {
            std::size_t best_uj = ui;
            double best_m = std::numeric_limits<double>::infinity();
            double best_pd2 = std::numeric_limits<double>::infinity();
            const auto q_cand = units_[ui].liftMembers(g_cand);
            for (std::size_t uj = 0; uj < units_.size(); ++uj) {
                if (uj == ui) continue;
                const double d_spine = unit_pair_d_clear[ui][uj];
                double m_uj = std::min(
                    unified_ai_detail::segmentToSegmentDist2D(
                        units_[ui].pivot, g_cand, units_[uj].pivot, g_cur_[uj]) - d_spine,
                    unified_ai_detail::segmentToSegmentDist2D(
                        units_[ui].pivot, g_cand, units_[uj].pivot, est_heads[uj]) - d_spine);
                const auto& q_other = cur_lifted[uj];
                for (NodeId i : units_[ui].members) {
                    const Eigen::Vector2d& qi = q_cand.at(i);
                    const double ei = est_eps.at(i);
                    const double ri = est_rho.at(i);
                    for (NodeId j : units_[uj].members) {
                        const double d_clr = cfg_.d_pipe_m +
                            (ei + est_eps.at(j)) +
                            (ri + est_rho.at(j)) * inv_col_lambda1;
                        m_uj = std::min(m_uj, std::min(
                            (qi - q_other.at(j)).norm() - d_clr,
                            (qi - est_pos.at(j)).norm() - d_clr));
                    }
                }
                const double pd2 = (units_[uj].pivot - units_[ui].pivot).squaredNorm();
                if (m_uj < best_m - 1.0e-9 ||
                    (std::abs(m_uj - best_m) <= 1.0e-9 && pd2 < best_pd2)) {
                    best_m = m_uj;
                    best_pd2 = pd2;
                    best_uj = uj;
                }
            }
            return (best_uj != ui) ? units_[best_uj].pivot : units_[ui].pivot;
        };

        // Advance each unit's virtual target continuously at speed <= v_unit_cap (eq:continuous-front),
        // enforcing HOCBF-consistent inter-unit nominal separation when multiple units search concurrently.
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            double v_unit_cap = cfg_.v_axis_mps;
            for (NodeId id : units_[ui].members) {
                const double v_id_cap = computeEffectiveNominalSpeedCap(
                    cfg_.v_axis_mps, est_rho.at(id), cfg_.a_max_mps2, cfg_.dt_s);
                const double norm_a = cfg_.fully_adaptive
                    ? std::max(1.0, UnifiedAiUnit::simMatrixNorm(units_[ui].A.at(id)))
                    : 1.0;
                v_unit_cap = std::min(v_unit_cap, v_id_cap / norm_a);
            }
            const Eigen::Vector2d raw_target_g = return_to_nominal_ ? units_[ui].nominal_head : g_goal_[ui];
            const Eigen::Vector2d target_g =
                (cfg_.fully_adaptive && !units_[ui].isFeasibleVirtualTarget(raw_target_g))
                    ? units_[ui].projectVirtualTarget(raw_target_g)
                    : raw_target_g;
            const double dnorm = (target_g - g_cur_[ui]).norm();
            double step_lim = v_unit_cap * cfg_.dt_s;
            if (return_to_nominal_) {
                const double a_ret = std::max(0.5, cfg_.return_accel_mps2);
                const double v_g_cap = std::min(v_unit_cap, std::sqrt(2.0 * a_ret * dnorm));
                step_lim = std::max(0.05, v_g_cap * cfg_.dt_s);
            }
            Eigen::Vector2d g_next = computeAdaptiveVirtualTargetStep(
                ui, g_cur_[ui], raw_target_g, est_rho, return_to_nominal_);

            bool blocked_now = false;
            if (units_.size() > 1 && !return_to_nominal_) {
                const double m_next = inter_unit_min_margin(ui, g_next);
                if (m_next < 0.0) {
                    const double m_cur = inter_unit_min_margin(ui, g_cur_[ui]);
                    if (m_cur >= 0.0) {
                        double lo = 0.0;
                        double hi = 1.0;
                        Eigen::Vector2d g_best = g_cur_[ui];
                        for (int it = 0; it < 16; ++it) {
                            const double mid = 0.5 * (lo + hi);
                            const Eigen::Vector2d g_try =
                                ((1.0 - mid) * g_cur_[ui] + mid * g_next).eval();
                            if (units_[ui].isFeasibleVirtualTarget(g_try) &&
                                inter_unit_min_margin(ui, g_try) >= 0.0) {
                                lo = mid;
                                g_best = g_try;
                            } else {
                                hi = mid;
                            }
                        }
                        g_next = g_best;
                    } else if (m_next <= m_cur + 1.0e-6) {
                        const Eigen::Vector2d other_piv = blocking_neighbor_pivot(ui, g_cur_[ui]);
                        const Eigen::Vector2d g_yield = computeYieldTarget(ui, other_piv);
                        const Eigen::Vector2d d_ret = g_yield - g_cur_[ui];
                        const double d_ret_n = d_ret.norm();
                        Eigen::Vector2d g_ret = (d_ret_n <= step_lim || d_ret_n <= 1.0e-12)
                            ? g_yield
                            : (g_cur_[ui] + d_ret * (step_lim / d_ret_n)).eval();
                        if (!units_[ui].isFeasibleVirtualTarget(g_ret)) {
                            g_ret = units_[ui].projectVirtualTarget(g_ret);
                        }
                        if (inter_unit_min_margin(ui, g_ret) > m_cur + 1.0e-6) {
                            g_next = g_ret;
                        } else {
                            g_next = g_cur_[ui];
                        }
                    }
                    const bool stalled_step =
                        (dnorm > 1.0 &&
                         (g_next - g_cur_[ui]).norm() < 0.25 * std::min(dnorm, step_lim));
                    if (stalled_step || (m_cur < 0.0 && inter_unit_min_margin(ui, g_next) <= m_cur + 1.0e-6)) {
                        constexpr double kPi = 3.14159265358979323846;
                        std::vector<Eigen::Vector2d> esc_targets;
                        esc_targets.reserve(10);
                        for (int k = 0; k < 8; ++k) {
                            const double ang = static_cast<double>(k) * (kPi / 4.0);
                            esc_targets.emplace_back(
                                g_cur_[ui].x() + step_lim * std::cos(ang),
                                g_cur_[ui].y() + step_lim * std::sin(ang));
                        }
                        const Eigen::Vector2d to_piv = units_[ui].pivot - g_cur_[ui];
                        const double to_piv_n = to_piv.norm();
                        if (to_piv_n > 1.0e-6) {
                            esc_targets.push_back(g_cur_[ui] + step_lim * (to_piv / to_piv_n));
                        }
                        esc_targets.push_back(units_[ui].nominal_head);

                        bool found_esc = false;
                        double best_esc_m = m_cur + 1.0e-3;
                        Eigen::Vector2d g_best_esc = g_next;
                        for (const Eigen::Vector2d& g_raw : esc_targets) {
                            const Eigen::Vector2d g_cand = computeAdaptiveVirtualTargetStep(
                                ui, g_cur_[ui], g_raw, est_rho, /*return_to_nominal=*/false);
                            if (!units_[ui].isFeasibleVirtualTarget(g_cand)) continue;
                            if ((g_cand - g_cur_[ui]).norm() <= 1.0e-4) continue;
                            const double m_cand = inter_unit_min_margin(ui, g_cand);
                            if (m_cur >= 0.0 && m_cand < 0.0) continue;
                            if (m_cand > best_esc_m) {
                                best_esc_m = m_cand;
                                g_best_esc = g_cand;
                                found_esc = true;
                            }
                        }
                        if (found_esc) {
                            g_next = g_best_esc;
                        }
                    }
                    blocked_now = stalled_step;
                }
            }
            if (ui < inter_unit_blocked_.size()) {
                inter_unit_blocked_[ui] = blocked_now;
            }

            Eigen::Vector2d v_g = return_to_nominal_
                ? ((g_next - g_cur_[ui]) / cfg_.dt_s).eval()
                : Eigen::Vector2d::Zero();
            if (cfg_.fully_adaptive && return_to_nominal_ && v_g.norm() > v_unit_cap) {
                v_g *= (v_unit_cap / v_g.norm());
            }
            g_cur_[ui] = g_next;
            cur_lifted[ui] = units_[ui].liftMembers(g_cur_[ui]);

            const auto& q_map = cur_lifted[ui];
            for (NodeId id : units_[ui].members) {
                const Eigen::Vector2d& q = q_map.at(id);
                const Eigen::Vector2d& p = est_pos.at(id);
                const Eigen::Vector2d& v = est_vel.at(id);
                const Eigen::Vector2d v_q = return_to_nominal_
                    ? (units_[ui].A.at(id) * v_g).eval()
                    : Eigen::Vector2d::Zero();
                const Eigen::Vector2d u_pd = (cfg_.kp * (q - p) + cfg_.kd * (v_q - v))
                    .cwiseMax(-cfg_.a_max_mps2)
                    .cwiseMin(cfg_.a_max_mps2);
                out_nominal[id] = shapeNominalAccelerationForVelocityCap(
                    u_pd, v, cfg_.v_axis_mps, est_rho.at(id), cfg_.a_max_mps2, cfg_.dt_s);

                const double vnorm = v.norm();
                last_desired_speeds_[id] = vnorm;
                last_desired_clipped_[id] = false;

                // Yaw control: member closest to unit's assigned task cell aims directly at it;
                // others aim at nearest uncertified cell >= 30 m away (or along motion when returning).
                Eigen::Vector2d aim_vec;
                if (return_to_nominal_) {
                    aim_vec = (vnorm >= 2.0) ? v : (q - p);
                } else {
                    aim_vec = selectMemberAimVector(ui, id, p, cert_grid, est_pos, tick);
                }
                out_yaw_rates[id] = route_b_mission_detail::computeTargetAlignedYawRate(
                    aim_vec, cur_yaw.at(id), cfg_.max_yaw_rate_radps,
                    5.0, 1.8, 0.05);
            }
        }
    }

    const std::map<NodeId, double>& lastDesiredSpeeds() const { return last_desired_speeds_; }
    const std::map<NodeId, bool>& lastDesiredClipped() const { return last_desired_clipped_; }

private:
    void ensureGridInitialized(const GridWorld& cert_grid) {
        if (grid_initialized_) return;
        const std::size_t n_cells = cert_grid.valid.size();
        cell_centers_.resize(n_cells);
        for (int ix = 0; ix < cert_grid.xNum; ++ix) {
            const double cx = gridCellCenterX(cert_grid, ix);
            for (int iy = 0; iy < cert_grid.yNum; ++iy) {
                const int idx = cert_grid.getIndex(ix, iy);
                const std::size_t uidx = static_cast<std::size_t>(idx);
                const double cy = gridCellCenterY(cert_grid, iy);
                cell_centers_[uidx] = Eigen::Vector2d(cx, cy);
                if (cert_grid.valid[uidx]) {
                    valid_indices_.push_back(idx);
                }
            }
        }
        const double eff_r = std::max(10.0, cfg_.sensor_radius_m - cfg_.delta_res_m);
        unit_reachable_masks_.resize(units_.size());
        std::vector<bool> any_mask(n_cells, false);
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            unit_reachable_masks_[ui] = computeExactAiUnitReachableMask(units_[ui], cert_grid, eff_r);
            for (int idx : valid_indices_) {
                if (unit_reachable_masks_[ui][static_cast<std::size_t>(idx)]) {
                    any_mask[static_cast<std::size_t>(idx)] = true;
                }
            }
        }
        any_reachable_indices_.clear();
        for (int idx : valid_indices_) {
            if (any_mask[static_cast<std::size_t>(idx)]) {
                any_reachable_indices_.push_back(idx);
            }
        }
        uncertified_valid_indices_ = valid_indices_;
        uncertified_reachable_indices_ = any_reachable_indices_;
        task_cell_idx_.assign(units_.size(), -1);
        stall_ticks_.assign(units_.size(), 0);
        grid_initialized_ = true;
    }

    void compactUncertifiedLists(const GridWorld& cert_grid, int cert_covered_count = -1) {
        if (cert_covered_count >= 0 && last_compact_cert_count_ == cert_covered_count) {
            return;
        }
        auto compact_vec = [&](std::vector<int>& vec) {
            std::size_t write = 0;
            for (std::size_t read = 0; read < vec.size(); ++read) {
                const int idx = vec[read];
                if (!cert_grid.vis[static_cast<std::size_t>(idx)]) {
                    vec[write++] = idx;
                }
            }
            vec.resize(write);
        };
        compact_vec(uncertified_valid_indices_);
        compact_vec(uncertified_reachable_indices_);
        last_compact_cert_count_ = cert_covered_count;
        ++compaction_count_;
    }

    Eigen::Vector2d computeYieldTarget(
        std::size_t ui,
        const Eigen::Vector2d& away_from) const {
        const Eigen::Vector2d nom_vec = units_[ui].nominal_head - units_[ui].pivot;
        const double h_nom = nom_vec.norm();
        Eigen::Vector2d away = units_[ui].pivot - away_from;
        away.y() = 0.0;
        if (away.norm() <= 1.0e-6) {
            return cfg_.fully_adaptive
                ? units_[ui].projectVirtualTarget(units_[ui].nominal_head)
                : units_[ui].nominal_head;
        }
        away.normalize();
        const Eigen::Vector2d raw =
            units_[ui].pivot + 0.5 * nom_vec + 0.5 * h_nom * away;
        return units_[ui].projectVirtualTarget(raw);
    }

    void updateUnitGoals(
        const GridWorld& cert_grid,
        const std::map<NodeId, Eigen::Vector2d>& est_pos,
        const std::map<NodeId, double>& est_eps,
        const std::map<NodeId, double>& est_rho,
        const std::map<NodeId, double>& cur_yaw,
        const std::vector<Eigen::Vector2d>& est_heads,
        const std::vector<std::vector<double>>& unit_pair_d_clear,
        std::size_t tick) {
        // Recompute head centroids & headings per unit (control.tex Section 3B)
        std::vector<Eigen::Vector2d> head_pos = est_heads;
        std::vector<Eigen::Vector2d> focus_pos(units_.size(), Eigen::Vector2d::Zero());
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            Eigen::Vector2d hdir = Eigen::Vector2d::Zero();
            for (NodeId hid : units_[ui].head_ids) {
                const double yw = cur_yaw.at(hid);
                hdir += Eigen::Vector2d(std::cos(yw), std::sin(yw));
            }
            if (hdir.norm() <= 1.0e-9) {
                hdir = (units_[ui].nominal_head - units_[ui].pivot).normalized();
            } else {
                hdir.normalize();
            }
            focus_pos[ui] = head_pos[ui] + cfg_.focus_distance_m * hdir;
        }

        // Partition uncertified reachable cells among units (eq:voronoi), preferring
        // cells reachable by unit ui.
        const double eff_r = std::max(10.0, cfg_.sensor_radius_m - cfg_.delta_res_m);
        std::vector<std::map<NodeId, double>> unit_member_eff_r;
        std::vector<double> unit_max_eff_r(units_.size(), eff_r);
        if (cfg_.fully_adaptive) {
            unit_member_eff_r.resize(units_.size());
            for (std::size_t ui = 0; ui < units_.size(); ++ui) {
                double max_r = 10.0;
                for (NodeId id : units_[ui].members) {
                    const double r_id = std::max(
                        10.0,
                        cfg_.sensor_radius_m - std::max(cfg_.delta_res_m, est_eps.at(id)));
                    unit_member_eff_r[ui][id] = r_id;
                    max_r = std::max(max_r, r_id);
                }
                unit_max_eff_r[ui] = max_r;
            }
        }

        std::vector<std::vector<int>> voronoi_share(units_.size());
        std::vector<std::vector<int>> all_reach_uncert(units_.size());
        for (int idx : uncertified_reachable_indices_) {
            const std::size_t uidx = static_cast<std::size_t>(idx);
            if (cert_grid.vis[uidx]) continue;
            const auto cit = cooldown_until_tick_.find(idx);
            const bool cooled = (cit != cooldown_until_tick_.end() && tick < cit->second);
            if (cooled) continue;

            const Eigen::Vector2d& c = cell_centers_[uidx];
            std::size_t best_u = units_.size();
            double best_d2 = std::numeric_limits<double>::infinity();
            for (std::size_t ui = 0; ui < units_.size(); ++ui) {
                if (!unit_reachable_masks_[ui][uidx]) continue;
                if (cfg_.fully_adaptive &&
                    (c - units_[ui].pivot).norm() >
                        units_[ui].r_max_bound_m + unit_max_eff_r[ui] + 1.0e-3) {
                    continue;
                }
                all_reach_uncert[ui].push_back(idx);
                const double d2 = (units_.size() > 1)
                    ? (c - units_[ui].pivot).squaredNorm()
                    : (c - head_pos[ui]).squaredNorm();
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_u = ui;
                }
            }
            if (best_u < units_.size()) {
                voronoi_share[best_u].push_back(idx);
            }
        }

        // Also allow cooled cells as last-resort fallback so completion never drops anything
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            if (all_reach_uncert[ui].empty()) {
                for (int idx : uncertified_reachable_indices_) {
                    const std::size_t uidx = static_cast<std::size_t>(idx);
                    if (!cert_grid.vis[uidx] && unit_reachable_masks_[ui][uidx]) {
                        if (cfg_.fully_adaptive &&
                            (cell_centers_[uidx] - units_[ui].pivot).norm() >
                                units_[ui].r_max_bound_m + unit_max_eff_r[ui] + 1.0e-3) {
                            continue;
                        }
                        all_reach_uncert[ui].push_back(idx);
                    }
                }
            }
        }

        const double inv_col_lambda1 = 1.0 / std::max(1.0e-6, cfg_.collision_lambda1);
        std::vector<Eigen::Vector2d> planned_g = g_cur_;
        std::vector<std::map<NodeId, Eigen::Vector2d>> planned_lifted(units_.size());
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            planned_lifted[ui] = units_[ui].liftMembers(planned_g[ui]);
        }

        auto is_goal_path_clear = [&](std::size_t ui, const Eigen::Vector2d& g_cand) -> bool {
            if (units_.size() <= 1) return true;
            for (const double alpha : {0.35, 0.70, 1.0}) {
                const Eigen::Vector2d g_pt = ((1.0 - alpha) * g_cur_[ui] + alpha * g_cand).eval();
                const auto q_pt = units_[ui].liftMembers(g_pt);
                for (std::size_t uj = 0; uj < units_.size(); ++uj) {
                    if (uj == ui) continue;
                    const double d_sp = unit_pair_d_clear[ui][uj];
                    if (unified_ai_detail::segmentToSegmentDist2D(
                            units_[ui].pivot, g_pt, units_[uj].pivot, g_cur_[uj]) < d_sp) {
                        return false;
                    }
                    if (unified_ai_detail::segmentToSegmentDist2D(
                            units_[ui].pivot, g_pt, units_[uj].pivot, est_heads[uj]) < d_sp) {
                        return false;
                    }
                    if (uj < ui &&
                        unified_ai_detail::segmentToSegmentDist2D(
                            units_[ui].pivot, g_pt, units_[uj].pivot, planned_g[uj]) < d_sp) {
                        return false;
                    }
                    for (NodeId k : units_[ui].members) {
                        const Eigen::Vector2d& qk = q_pt.at(k);
                        const double ek = est_eps.at(k);
                        const double rk = est_rho.at(k);
                        for (NodeId l : units_[uj].members) {
                            const double d_clr = cfg_.d_pipe_m +
                                (ek + est_eps.at(l)) +
                                (rk + est_rho.at(l)) * inv_col_lambda1;
                            if ((qk - est_pos.at(l)).norm() < d_clr) return false;
                            if (uj < ui && (qk - planned_lifted[uj].at(l)).norm() < d_clr) {
                                return false;
                            }
                        }
                    }
                }
            }
            return true;
        };

        std::set<int> used_cells;
        for (std::size_t ui = 0; ui < units_.size(); ++ui) {
            Eigen::Vector2d blocking_piv = units_[ui].pivot;
            if (units_.size() > 1) {
                std::size_t best_uj = ui;
                double best_m = std::numeric_limits<double>::infinity();
                double best_pd2 = std::numeric_limits<double>::infinity();
                for (std::size_t uj = 0; uj < units_.size(); ++uj) {
                    if (uj == ui) continue;
                    const double d_spine = unit_pair_d_clear[ui][uj];
                    double m_uj = std::min(
                        unified_ai_detail::segmentToSegmentDist2D(
                            units_[ui].pivot, g_cur_[ui], units_[uj].pivot, g_cur_[uj]) - d_spine,
                        unified_ai_detail::segmentToSegmentDist2D(
                            units_[ui].pivot, g_cur_[ui], units_[uj].pivot, est_heads[uj]) - d_spine);
                    for (NodeId i : units_[ui].members) {
                        const Eigen::Vector2d& qi = planned_lifted[ui].at(i);
                        const double ei = est_eps.at(i);
                        const double ri = est_rho.at(i);
                        for (NodeId j : units_[uj].members) {
                            const double d_clr = cfg_.d_pipe_m +
                                (ei + est_eps.at(j)) +
                                (ri + est_rho.at(j)) * inv_col_lambda1;
                            m_uj = std::min(m_uj, std::min(
                                (qi - planned_lifted[uj].at(j)).norm() - d_clr,
                                (qi - est_pos.at(j)).norm() - d_clr));
                        }
                    }
                    const double pd2 = (units_[uj].pivot - units_[ui].pivot).squaredNorm();
                    if (m_uj < best_m - 1.0e-9 ||
                        (std::abs(m_uj - best_m) <= 1.0e-9 && pd2 < best_pd2)) {
                        best_m = m_uj;
                        best_pd2 = pd2;
                        best_uj = uj;
                    }
                }
                if (best_uj != ui) blocking_piv = units_[best_uj].pivot;
            }
            const Eigen::Vector2d yield_g = (units_.size() > 1)
                ? computeYieldTarget(ui, blocking_piv)
                : (cfg_.fully_adaptive
                       ? units_[ui].projectVirtualTarget(g_cur_[ui])
                       : g_cur_[ui]);

            const std::vector<int>* pool = !voronoi_share[ui].empty()
                ? &voronoi_share[ui]
                : &all_reach_uncert[ui];
            if (pool->empty()) {
                task_cell_idx_[ui] = -1;
                g_goal_[ui] = yield_g;
                planned_g[ui] = g_goal_[ui];
                planned_lifted[ui] = units_[ui].liftMembers(planned_g[ui]);
                continue;
            }
            auto pick_nearest_in = [&](const std::vector<int>& vec) {
                int best_idx = -1;
                double best_d2 = std::numeric_limits<double>::infinity();
                for (int idx : vec) {
                    if (used_cells.count(idx)) continue;
                    const double d2 = (cell_centers_[static_cast<std::size_t>(idx)] - focus_pos[ui]).squaredNorm();
                    if (d2 < best_d2) {
                        best_d2 = d2;
                        best_idx = idx;
                    }
                }
                return best_idx;
            };

            auto try_solve_goal = [&](int cell_idx) -> std::optional<Eigen::Vector2d> {
                const Eigen::Vector2d& c = cell_centers_[static_cast<std::size_t>(cell_idx)];
                if (cfg_.fully_adaptive) {
                    return units_[ui].bestFeasibleVirtualTargetForCell(
                        c, g_cur_[ui], unit_max_eff_r[ui], cfg_.preferred_standoff_m,
                        nullptr, &unit_member_eff_r[ui]);
                }
                const auto cand = units_[ui].bestFeasibleVirtualTargetForCell(
                    c, g_cur_[ui], eff_r, cfg_.preferred_standoff_m);
                return cand.has_value() ? *cand : units_[ui].projectVirtualTarget(c);
            };

            int chosen = pick_nearest_in(*pool);
            if (chosen < 0) chosen = pick_nearest_in(all_reach_uncert[ui]);
            if (chosen < 0) chosen = pool->front();

            Eigen::Vector2d chosen_g = yield_g;
            if (!cfg_.fully_adaptive) {
                chosen_g = *try_solve_goal(chosen);
            } else {
                auto cand = try_solve_goal(chosen);
                if (cand.has_value()) {
                    chosen_g = *cand;
                } else {
                    int found_cell = -1;
                    Eigen::Vector2d found_g = yield_g;
                    double found_d2 = std::numeric_limits<double>::infinity();
                    auto scan_realtime_reachable = [&](const std::vector<int>& vec) {
                        if (vec.empty()) return;
                        const std::size_t max_probes = 32;
                        const std::size_t stride = std::max<std::size_t>(1, vec.size() / max_probes);
                        std::vector<int> probes;
                        probes.reserve(max_probes + 4);
                        int min_piv_i = vec.front();
                        double min_piv_d2 =
                            (cell_centers_[static_cast<std::size_t>(min_piv_i)] - units_[ui].pivot).squaredNorm();
                        for (std::size_t k = 0; k < vec.size(); ++k) {
                            const int idx = vec[k];
                            const double pd2 =
                                (cell_centers_[static_cast<std::size_t>(idx)] - units_[ui].pivot).squaredNorm();
                            if (pd2 < min_piv_d2) {
                                min_piv_d2 = pd2;
                                min_piv_i = idx;
                            }
                            if (k % stride == 0) probes.push_back(idx);
                        }
                        probes.push_back(min_piv_i);
                        for (int idx : probes) {
                            if (used_cells.count(idx)) continue;
                            const double d2 =
                                (cell_centers_[static_cast<std::size_t>(idx)] - focus_pos[ui]).squaredNorm();
                            if (d2 >= found_d2) continue;
                            const auto g_opt = try_solve_goal(idx);
                            if (g_opt.has_value()) {
                                found_d2 = d2;
                                found_cell = idx;
                                found_g = *g_opt;
                            }
                        }
                    };
                    scan_realtime_reachable(*pool);
                    if (found_cell < 0 && pool != &all_reach_uncert[ui]) {
                        scan_realtime_reachable(all_reach_uncert[ui]);
                    }
                    chosen = found_cell;
                    chosen_g = found_g;
                }
            }

            if (chosen >= 0 && units_.size() > 1 && !is_goal_path_clear(ui, chosen_g)) {
                int best_clear_cell = -1;
                Eigen::Vector2d best_clear_g = yield_g;
                double best_clear_d2 = std::numeric_limits<double>::infinity();

                auto scan_pool_for_clear = [&](const std::vector<int>& vec) {
                    if (vec.empty()) return;
                    const std::size_t max_probes = 32;
                    const std::size_t stride = std::max<std::size_t>(1, vec.size() / max_probes);
                    std::vector<int> probes;
                    probes.reserve(max_probes + 4);
                    // Include spatial extrema (min/max x, min/max y) + uniform stride
                    int min_x_i = vec.front(), max_x_i = vec.front();
                    int min_y_i = vec.front(), max_y_i = vec.front();
                    for (std::size_t k = 0; k < vec.size(); ++k) {
                        const int idx = vec[k];
                        const auto& c = cell_centers_[static_cast<std::size_t>(idx)];
                        if (c.x() < cell_centers_[static_cast<std::size_t>(min_x_i)].x()) min_x_i = idx;
                        if (c.x() > cell_centers_[static_cast<std::size_t>(max_x_i)].x()) max_x_i = idx;
                        if (c.y() < cell_centers_[static_cast<std::size_t>(min_y_i)].y()) min_y_i = idx;
                        if (c.y() > cell_centers_[static_cast<std::size_t>(max_y_i)].y()) max_y_i = idx;
                        if (k % stride == 0) probes.push_back(idx);
                    }
                    probes.push_back(min_x_i);
                    probes.push_back(max_x_i);
                    probes.push_back(min_y_i);
                    probes.push_back(max_y_i);
                    for (int idx : probes) {
                        if (used_cells.count(idx)) continue;
                        const double d2 = (cell_centers_[static_cast<std::size_t>(idx)] - focus_pos[ui]).squaredNorm();
                        if (d2 >= best_clear_d2) continue;
                        const auto g_opt = try_solve_goal(idx);
                        if (!g_opt.has_value()) continue;
                        if (is_goal_path_clear(ui, *g_opt)) {
                            best_clear_d2 = d2;
                            best_clear_cell = idx;
                            best_clear_g = *g_opt;
                        }
                    }
                };
                scan_pool_for_clear(*pool);
                if (best_clear_cell < 0 && pool != &all_reach_uncert[ui]) {
                    scan_pool_for_clear(all_reach_uncert[ui]);
                }
                if (best_clear_cell >= 0) {
                    chosen = best_clear_cell;
                    chosen_g = best_clear_g;
                } else {
                    // Yield outward away from neighboring units so the active unit gets unobstructed corridor access
                    chosen = -1;
                    chosen_g = yield_g;
                }
            }

            if (chosen >= 0) {
                used_cells.insert(chosen);
                if (chosen != task_cell_idx_[ui]) {
                    stall_ticks_[ui] = 0;
                }
            } else {
                stall_ticks_[ui] = 0;
            }
            task_cell_idx_[ui] = chosen;
            g_goal_[ui] = chosen_g;
            planned_g[ui] = chosen_g;
            planned_lifted[ui] = units_[ui].liftMembers(chosen_g);
        }
    }

    Eigen::Vector2d selectMemberAimVector(
        std::size_t ui,
        NodeId id,
        const Eigen::Vector2d& cur,
        const GridWorld& cert_grid,
        const std::map<NodeId, Eigen::Vector2d>& est_pos,
        std::size_t tick) {
        const double look_r2 = (cfg_.sensor_radius_m + 180.0) * (cfg_.sensor_radius_m + 180.0);
        const int t_idx = task_cell_idx_[ui];
        if (t_idx >= 0 && !cert_grid.vis[static_cast<std::size_t>(t_idx)]) {
            const Eigen::Vector2d& tc = cell_centers_[static_cast<std::size_t>(t_idx)];
            NodeId closest_member = units_[ui].members.front();
            double best_md2 = std::numeric_limits<double>::infinity();
            for (NodeId mid : units_[ui].members) {
                const double d2 = (est_pos.at(mid) - tc).squaredNorm();
                if (d2 < best_md2) {
                    best_md2 = d2;
                    closest_member = mid;
                }
            }
            if (id == closest_member && (cur - tc).norm() >= cfg_.min_cert_standoff_m) {
                return tc - cur;
            }
        }

        // Hysteresis on previous cell
        const int prev_idx = aim_cell_indices_[id];
        if (prev_idx >= 0 &&
            static_cast<std::size_t>(prev_idx) < cert_grid.vis.size() &&
            cert_grid.valid[static_cast<std::size_t>(prev_idx)] &&
            !cert_grid.vis[static_cast<std::size_t>(prev_idx)]) {
            const Eigen::Vector2d diff = cell_centers_[static_cast<std::size_t>(prev_idx)] - cur;
            const double d = diff.norm();
            if (d >= cfg_.min_cert_standoff_m && d * d <= look_r2) {
                return diff;
            }
            // Throttle full-grid aim refresh to once per target_update_ticks while transiting
            const auto rit = last_aim_refresh_tick_.find(id);
            if (rit != last_aim_refresh_tick_.end() &&
                tick < rit->second + cfg_.target_update_ticks &&
                d >= cfg_.min_cert_standoff_m) {
                return diff;
            }
        }

        last_aim_refresh_tick_[id] = tick;
        int best_midx = -1;
        double best_md2 = std::numeric_limits<double>::infinity();
        const double min_stand2 = cfg_.min_cert_standoff_m * cfg_.min_cert_standoff_m;
        const double look_r = cfg_.sensor_radius_m + 180.0;

        // Phase 2A: scan local [-look_r, +look_r] grid-index bounding box FIRST in exact
        // (ix, iy) order. Any cell found with min_stand2 <= d2 <= look_r2 is mathematically
        // guaranteed to be the exact global nearest valid uncertified cell (preserving bit-exact behavior).
        if (cert_grid.xNum > 0 && cert_grid.yNum > 0) {
            const double dx_cell =
                (cert_grid.xLim.second - cert_grid.xLim.first) / static_cast<double>(cert_grid.xNum);
            const double dy_cell =
                (cert_grid.yLim.second - cert_grid.yLim.first) / static_cast<double>(cert_grid.yNum);
            if (dx_cell > 0.0 && dy_cell > 0.0) {
                const int ix_lo = std::max(
                    0, static_cast<int>(std::floor((cur.x() - look_r - cert_grid.xLim.first) / dx_cell)));
                const int ix_hi = std::min(
                    cert_grid.xNum - 1,
                    static_cast<int>(std::floor((cur.x() + look_r - cert_grid.xLim.first) / dx_cell)));
                const int iy_lo = std::max(
                    0, static_cast<int>(std::floor((cur.y() - look_r - cert_grid.yLim.first) / dy_cell)));
                const int iy_hi = std::min(
                    cert_grid.yNum - 1,
                    static_cast<int>(std::floor((cur.y() + look_r - cert_grid.yLim.first) / dy_cell)));
                for (int ix = ix_lo; ix <= ix_hi; ++ix) {
                    const double dx = gridCellCenterX(cert_grid, ix) - cur.x();
                    const double dx2 = dx * dx;
                    if (dx2 > look_r2) continue;
                    const int col_base = ix * cert_grid.yNum;
                    for (int iy = iy_lo; iy <= iy_hi; ++iy) {
                        const int idx = col_base + iy;
                        const std::size_t uidx = static_cast<std::size_t>(idx);
                        if (!cert_grid.valid[uidx] || cert_grid.vis[uidx]) continue;
                        const double dy = gridCellCenterY(cert_grid, iy) - cur.y();
                        const double d2 = dx2 + dy * dy;
                        if (d2 >= min_stand2 && d2 <= look_r2 && d2 < best_md2) {
                            best_md2 = d2;
                            best_midx = idx;
                        }
                    }
                }
            }
        }
        if (best_midx >= 0) {
            ++aim_window_hits_;
            aim_cell_indices_[id] = best_midx;
            return cell_centers_[static_cast<std::size_t>(best_midx)] - cur;
        }
        ++aim_window_fallbacks_;
        for (int idx : uncertified_valid_indices_) {
            const std::size_t uidx = static_cast<std::size_t>(idx);
            if (cert_grid.vis[uidx]) continue;
            const double d2 = (cell_centers_[uidx] - cur).squaredNorm();
            if (d2 >= min_stand2 && d2 < best_md2) {
                best_md2 = d2;
                best_midx = idx;
            }
        }
        if (best_midx < 0) {
            for (int idx : uncertified_valid_indices_) {
                const std::size_t uidx = static_cast<std::size_t>(idx);
                if (cert_grid.vis[uidx]) continue;
                const double d2 = (cell_centers_[uidx] - cur).squaredNorm();
                if (d2 < best_md2) {
                    best_md2 = d2;
                    best_midx = idx;
                }
            }
        }
        if (best_midx >= 0) {
            aim_cell_indices_[id] = best_midx;
            return cell_centers_[static_cast<std::size_t>(best_midx)] - cur;
        }
        return Eigen::Vector2d(0.0, 200.0);
    }

    RouteBTriangulation tri_;
    UnifiedAiSearchConfig cfg_;
    std::vector<UnifiedAiUnit> units_;
    std::vector<Eigen::Vector2d> g_cur_;
    std::vector<Eigen::Vector2d> g_goal_;
    std::vector<Eigen::Vector2d> aim_points_;
    std::vector<int> task_cell_idx_;
    std::vector<int> stall_ticks_;
    std::vector<bool> inter_unit_blocked_;
    std::map<int, std::size_t> cooldown_until_tick_;
    std::map<NodeId, int> aim_cell_indices_;
    std::map<NodeId, std::size_t> last_aim_refresh_tick_;
    std::map<NodeId, Eigen::Vector2d> node_aim_points_;
    std::map<NodeId, double> last_desired_speeds_;
    std::map<NodeId, bool> last_desired_clipped_;
    bool return_to_nominal_ = false;
    bool targets_initialized_ = false;
    bool grid_initialized_ = false;
    int last_compact_cert_count_ = -1;
    std::size_t compaction_count_ = 0;
    std::size_t aim_window_hits_ = 0;
    std::size_t aim_window_fallbacks_ = 0;
    std::vector<Eigen::Vector2d> cell_centers_;
    std::vector<int> valid_indices_;
    std::vector<int> uncertified_valid_indices_;
    std::vector<std::vector<bool>> unit_reachable_masks_;
    std::vector<int> any_reachable_indices_;
    std::vector<int> uncertified_reachable_indices_;
    std::map<NodeId, double> reach_eps_envelope_;
    std::map<NodeId, double> reach_rho_envelope_;
};

}  // namespace gf
