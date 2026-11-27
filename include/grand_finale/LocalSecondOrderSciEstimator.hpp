#pragma once

#include "grand_finale/CentralizedEkfOracle.hpp"
#include "grand_finale/InterimMasterDekf.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gf {

enum class SciObjective {
    PositionTrace2D,
    Determinant4D
};

struct LocalSciRangeUpdateResult {
    bool passed_gate = false;
    bool applied = false;
    double innovation = 0.0;
    double bounded_innovation_variance = 0.0;
    double omega = 0.0;
    double trace_before = 0.0;
    double trace_after = 0.0;
};

struct LocalSciRestartState {
    std::vector<NodeId> mobile_ids;
    std::vector<Eigen::Vector4d> means;
    std::vector<Eigen::Matrix4d> covariances;
    std::map<NodeId, Eigen::Vector2d> fixed_positions;
    std::uint64_t version = 0;
};

// Strictly local 1-hop 4D Split Covariance Intersection (SCI) estimator aligned
// with CBF2026 Eqs. (eq:sci_update)-(eq:sci_joseph). Each mobile sUAV maintains
// only its own 4D mean and 4x4 covariance (O(1) storage and compute per node;
// no cross-covariance table and no swarm-wide broadcast). Range updates modify
// only the receiving owner and never modify the referenced peer.
class LocalSecondOrderSciEstimator {
public:
    LocalSecondOrderSciEstimator(
        std::vector<MobileEstimate> mobile_estimates,
        std::map<NodeId, Eigen::Vector2d> fixed_positions)
        : fixed_positions_(std::move(fixed_positions)) {
        std::sort(
            mobile_estimates.begin(), mobile_estimates.end(),
            [](const MobileEstimate& lhs, const MobileEstimate& rhs) {
                return lhs.id < rhs.id;
            });

        for (std::size_t index = 0; index < mobile_estimates.size(); ++index) {
            const MobileEstimate& estimate = mobile_estimates[index];
            if (index > 0 && mobile_estimates[index - 1].id == estimate.id) {
                throw std::invalid_argument("duplicate mobile node id");
            }
            if (fixed_positions_.count(estimate.id) != 0) {
                throw std::invalid_argument("node cannot be mobile and fixed");
            }
            if (!estimate.mean.allFinite() || !estimate.covariance.allFinite() ||
                !estimate.covariance.isApprox(estimate.covariance.transpose(), 1e-12) ||
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d>(estimate.covariance)
                        .eigenvalues()
                        .minCoeff() < -1e-12) {
                throw std::invalid_argument(
                    "mobile estimate covariance must be symmetric positive semidefinite");
            }

            mobile_ids_.push_back(estimate.id);
            means_.push_back(estimate.mean);
            covariances_.push_back(
                0.5 * (estimate.covariance + estimate.covariance.transpose()));
        }

        for (const auto& [id, position] : fixed_positions_) {
            (void)id;
            if (!position.allFinite()) {
                throw std::invalid_argument("fixed anchor position must be finite");
            }
        }
    }

    void propagateLocal(
        NodeId agent,
        const Eigen::Vector2d& acceleration,
        double dt_s,
        double acceleration_variance) {
        const std::size_t index = mobileIndex(agent);
        if (!acceleration.allFinite()) {
            throw std::invalid_argument("acceleration must be finite");
        }
        if (!std::isfinite(dt_s) || dt_s <= 0.0) {
            throw std::invalid_argument("dt_s must be positive and finite");
        }
        if (!std::isfinite(acceleration_variance) || acceleration_variance < 0.0) {
            throw std::invalid_argument(
                "acceleration_variance must be non-negative and finite");
        }

        Eigen::Matrix4d transition = Eigen::Matrix4d::Identity();
        transition(0, 2) = dt_s;
        transition(1, 3) = dt_s;
        Eigen::Matrix<double, 4, 2> input;
        input << 0.5 * dt_s * dt_s, 0.0,
                 0.0, 0.5 * dt_s * dt_s,
                 dt_s, 0.0,
                 0.0, dt_s;

        means_[index] = transition * means_[index] + input * acceleration;
        Eigen::Matrix4d next_cov =
            transition * covariances_[index] * transition.transpose() +
            acceleration_variance * input * input.transpose();
        covariances_[index] = 0.5 * (next_cov + next_cov.transpose());
        ++version_;
    }

    LocalSciRangeUpdateResult applyLocalRangeUpdate(
        NodeId owner,
        NodeId ref,
        double range_m,
        double variance_m2,
        double gate_sigma,
        SciObjective objective = SciObjective::PositionTrace2D) {
        if (owner == ref) {
            throw std::invalid_argument("SCI range update requires distinct endpoints");
        }
        if (!std::isfinite(range_m) || !std::isfinite(variance_m2) ||
            variance_m2 <= 0.0 || !std::isfinite(gate_sigma) || gate_sigma < 0.0) {
            throw std::invalid_argument("invalid SCI range update inputs");
        }

        const std::size_t owner_idx = mobileIndex(owner);
        const std::optional<std::size_t> ref_mobile_idx = findMobileIndex(ref);
        Eigen::Vector2d ref_pos;
        Eigen::Matrix2d ref_pos_cov = Eigen::Matrix2d::Zero();
        if (ref_mobile_idx.has_value()) {
            ref_pos = means_[*ref_mobile_idx].head<2>();
            ref_pos_cov = covariances_[*ref_mobile_idx].block<2, 2>(0, 0);
        } else {
            requireFixed(ref);
            ref_pos = fixed_positions_.at(ref);
        }

        const Eigen::Matrix4d& p_i = covariances_[owner_idx];
        const Eigen::Matrix2d p_i_pos = p_i.block<2, 2>(0, 0);
        const double tr_before = p_i_pos.trace();

        const Eigen::Vector2d delta = means_[owner_idx].head<2>() - ref_pos;
        const double d_pred = delta.norm();
        if (!std::isfinite(d_pred) || d_pred <= 1.0e-12) {
            return {false, false, 0.0, 0.0, 0.0, tr_before, tr_before};
        }

        const Eigen::Vector2d n = delta / d_pred;
        const double nu = range_m - d_pred;
        const double a = std::max(0.0, (n.transpose() * p_i_pos * n)(0, 0));
        const double b = ref_mobile_idx.has_value()
            ? std::max(0.0, (n.transpose() * ref_pos_cov * n)(0, 0))
            : 0.0;
        const double r = variance_m2;
        const double root_sum = std::sqrt(a) + std::sqrt(b);
        const double s_bound = root_sum * root_sum + r;

        LocalSciRangeUpdateResult res;
        res.innovation = nu;
        res.bounded_innovation_variance = s_bound;
        res.trace_before = tr_before;
        res.trace_after = tr_before;

        if (!std::isfinite(s_bound) || s_bound <= 0.0) {
            return res;
        }
        if (gate_sigma > 0.0 && std::abs(nu) > gate_sigma * std::sqrt(s_bound)) {
            return res;
        }
        res.passed_gate = true;

        Eigen::RowVector4d h = Eigen::RowVector4d::Zero();
        h.head<2>() = n.transpose();
        const Eigen::Vector4d p_ht = p_i * h.transpose();

        // Fixed beacon (or zero-covariance reference): exact 4D Joseph Kalman update
        if (b <= 1.0e-15) {
            const double s = a + r;
            if (!std::isfinite(s) || s <= 0.0) {
                return res;
            }
            const Eigen::Vector4d k = p_ht / s;
            const Eigen::Matrix4d i_kh = Eigen::Matrix4d::Identity() - k * h;
            Eigen::Matrix4d p_post =
                i_kh * p_i * i_kh.transpose() + r * (k * k.transpose());
            p_post = 0.5 * (p_post + p_post.transpose());
            const double tr_after = p_post(0, 0) + p_post(1, 1);
            if (!std::isfinite(tr_after) || tr_after > tr_before + 1.0e-12) {
                return res;
            }
            means_[owner_idx] += k * nu;
            covariances_[owner_idx] = p_post;
            ++version_;
            res.applied = true;
            res.omega = 0.0;
            res.trace_after = tr_after;
            return res;
        }

        // Mobile peer (b > 1e-15): 1D optimization over omega in [1e-3, 1 - 1e-3]
        const Eigen::Vector2d q = p_i_pos * n;
        const double q_norm2 = q.squaredNorm();
        auto eval_objective = [&](double omega) -> double {
            const double one_minus = 1.0 - omega;
            const double d = omega * a + one_minus * (b + omega * r);
            if (!(d > 0.0) || !(one_minus > 0.0)) {
                return std::numeric_limits<double>::infinity();
            }
            if (objective == SciObjective::Determinant4D) {
                return (b + omega * r) / (one_minus * one_minus * one_minus * d);
            }
            return (tr_before - (omega * q_norm2) / d) / one_minus;
        };

        constexpr double kOmegaMin = 1.0e-3;
        constexpr double kOmegaMax = 1.0 - 1.0e-3;
        constexpr int kLogPts = 16;
        constexpr int kLinPts = 25;
        std::array<double, kLogPts + kLinPts> grid{};
        const double log_lo = std::log(kOmegaMin);
        const double log_hi = std::log(0.1);
        for (int i = 0; i < kLogPts; ++i) {
            const double frac = static_cast<double>(i) / static_cast<double>(kLogPts);
            grid[static_cast<std::size_t>(i)] =
                std::exp(log_lo + frac * (log_hi - log_lo));
        }
        for (int i = 0; i < kLinPts; ++i) {
            const double frac =
                static_cast<double>(i) / static_cast<double>(kLinPts - 1);
            grid[static_cast<std::size_t>(kLogPts + i)] =
                0.1 + frac * (kOmegaMax - 0.1);
        }

        std::size_t best_idx = 0;
        double best_val = eval_objective(grid[0]);
        for (std::size_t i = 1; i < grid.size(); ++i) {
            const double val = eval_objective(grid[i]);
            if (val < best_val) {
                best_val = val;
                best_idx = i;
            }
        }

        double lo = (best_idx > 0) ? grid[best_idx - 1] : kOmegaMin;
        double hi = (best_idx + 1 < grid.size()) ? grid[best_idx + 1] : kOmegaMax;
        constexpr double kInvPhi = 0.6180339887498948482;
        double c = hi - kInvPhi * (hi - lo);
        double d_pt = lo + kInvPhi * (hi - lo);
        double fc = eval_objective(c);
        double fd = eval_objective(d_pt);
        for (int iter = 0; iter < 25; ++iter) {
            if (fc < fd) {
                hi = d_pt;
                d_pt = c;
                fd = fc;
                c = hi - kInvPhi * (hi - lo);
                fc = eval_objective(c);
            } else {
                lo = c;
                c = d_pt;
                fc = fd;
                d_pt = lo + kInvPhi * (hi - lo);
                fd = eval_objective(d_pt);
            }
        }

        double omega_star = 0.5 * (lo + hi);
        if (eval_objective(grid[best_idx]) < eval_objective(omega_star)) {
            omega_star = grid[best_idx];
        }
        omega_star = std::clamp(omega_star, kOmegaMin, kOmegaMax);
        res.omega = omega_star;

        const double denom =
            omega_star * a + (1.0 - omega_star) * (b + omega_star * r);
        if (!std::isfinite(denom) || denom <= 0.0) {
            return res;
        }
        const Eigen::Vector4d k = (omega_star / denom) * p_ht;
        const Eigen::Matrix4d i_kh = Eigen::Matrix4d::Identity() - k * h;
        Eigen::Matrix4d p_post =
            (i_kh * p_i * i_kh.transpose()) / (1.0 - omega_star) +
            (b / omega_star + r) * (k * k.transpose());
        p_post = 0.5 * (p_post + p_post.transpose());
        const double tr_after = p_post(0, 0) + p_post(1, 1);

        // Retain prior if correlated neighbor uncertainty outweighs ranging info
        if (objective == SciObjective::Determinant4D) {
            const double det_ratio = eval_objective(omega_star);
            if (!std::isfinite(det_ratio) || !(det_ratio < 1.0) || !p_post.allFinite()) {
                return res;
            }
        } else {
            if (!std::isfinite(tr_after) || !(tr_after < tr_before)) {
                return res;
            }
        }

        means_[owner_idx] += k * nu;
        covariances_[owner_idx] = p_post;
        ++version_;
        res.applied = true;
        res.trace_after = tr_after;
        return res;
    }

    MarginalEstimate marginal(NodeId agent) const {
        const std::size_t index = mobileIndex(agent);
        return MarginalEstimate{agent, means_[index], covariances_[index]};
    }

    JointEstimateSnapshot reconstructForAudit() const {
        const Eigen::Index dimension =
            static_cast<Eigen::Index>(4 * mobile_ids_.size());
        Eigen::VectorXd joint_mean = Eigen::VectorXd::Zero(dimension);
        Eigen::MatrixXd joint_covariance =
            Eigen::MatrixXd::Zero(dimension, dimension);
        for (std::size_t row = 0; row < mobile_ids_.size(); ++row) {
            const Eigen::Index offset = static_cast<Eigen::Index>(4 * row);
            joint_mean.segment<4>(offset) = means_[row];
            joint_covariance.block<4, 4>(offset, offset) = covariances_[row];
        }
        return JointEstimateSnapshot{
            mobile_ids_, joint_mean, joint_covariance, fixed_positions_};
    }

    std::uint64_t version() const { return version_; }

    LocalSciRestartState restartState() const {
        return {mobile_ids_, means_, covariances_, fixed_positions_, version_};
    }

    void restoreRestartState(const LocalSciRestartState& state) {
        const std::size_t count = mobile_ids_.size();
        if (state.mobile_ids != mobile_ids_ ||
            state.fixed_positions.size() != fixed_positions_.size() ||
            state.means.size() != count ||
            state.covariances.size() != count) {
            throw std::invalid_argument("LocalSCI restart dimension mismatch");
        }
        for (const auto& [id, position] : fixed_positions_) {
            const auto found = state.fixed_positions.find(id);
            if (found == state.fixed_positions.end() ||
                !found->second.isApprox(position, 1e-12)) {
                throw std::invalid_argument("LocalSCI restart fixed-node mismatch");
            }
        }
        for (std::size_t row = 0; row < count; ++row) {
            if (!state.means[row].allFinite() ||
                !state.covariances[row].allFinite()) {
                throw std::invalid_argument("LocalSCI restart state is invalid");
            }
        }
        mobile_ids_ = state.mobile_ids;
        means_ = state.means;
        covariances_ = state.covariances;
        version_ = state.version;
    }

private:
    std::optional<std::size_t> findMobileIndex(NodeId id) const {
        const auto iterator =
            std::lower_bound(mobile_ids_.begin(), mobile_ids_.end(), id);
        if (iterator == mobile_ids_.end() || *iterator != id) {
            return std::nullopt;
        }
        return static_cast<std::size_t>(
            std::distance(mobile_ids_.begin(), iterator));
    }

    std::size_t mobileIndex(NodeId id) const {
        const std::optional<std::size_t> index = findMobileIndex(id);
        if (!index.has_value()) {
            throw std::invalid_argument("unknown mobile node");
        }
        return *index;
    }

    void requireFixed(NodeId id) const {
        if (fixed_positions_.count(id) == 0) {
            throw std::invalid_argument("range sample contains unknown node");
        }
    }

    std::vector<NodeId> mobile_ids_;
    std::vector<Eigen::Vector4d> means_;
    std::vector<Eigen::Matrix4d> covariances_;
    std::map<NodeId, Eigen::Vector2d> fixed_positions_;
    std::uint64_t version_ = 0;
};

}  // namespace gf
