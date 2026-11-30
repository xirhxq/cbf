#pragma once

#include "world/world"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace gf {

enum class CoverageFootprintKind { Circular, ForwardSector };

struct CertifiedCoverageRestartState {
    std::vector<bool> truth;
    std::vector<bool> certified;
};

class CertifiedCoverageTracker {
public:
    // The task-domain mask is fixed before observations. History is not copied:
    // certified and truth history still comes from the frozen sensing rules.
    explicit CertifiedCoverageTracker(const GridWorld& domain)
        : CertifiedCoverageTracker(domain.xLim,domain.xNum,
                                   domain.yLim,domain.yNum) {
        if (domain.valid.size()!=truth_.valid.size() || domain.validCount<=0 ||
            domain.validCount!=std::count(domain.valid.begin(),domain.valid.end(),true))
            throw std::invalid_argument("invalid coverage task-domain mask");
        truth_.valid=domain.valid;certified_.valid=domain.valid;
        truth_.validCount=domain.validCount;certified_.validCount=domain.validCount;
        recomputeCoveredCounts();
    }

    CertifiedCoverageTracker(
        std::pair<double, double> x_limits,
        int x_cells,
        std::pair<double, double> y_limits,
        int y_cells)
        : truth_(x_limits, x_cells, y_limits, y_cells),
          certified_(x_limits, x_cells, y_limits, y_cells) {
        if (!(x_limits.second > x_limits.first) ||
            !(y_limits.second > y_limits.first) ||
            x_cells <= 0 || y_cells <= 0) {
            throw std::invalid_argument("coverage grid must be finite and nonempty");
        }
        const double cell_width =
            (x_limits.second - x_limits.first) / x_cells;
        const double cell_height =
            (y_limits.second - y_limits.first) / y_cells;
        cell_half_diagonal_ = 0.5 * std::hypot(cell_width, cell_height);
        truth_covered_count_ = 0;
        certified_covered_count_ = 0;
    }

    void observe(
        const Point& truth_position,
        const Point& estimated_position,
        double error_bound_m,
        double sensor_radius_m,
        double* out_certified_wall_s = nullptr,
        double* out_truth_wall_s = nullptr) {
        if (!std::isfinite(truth_position.x) ||
            !std::isfinite(truth_position.y) ||
            !std::isfinite(estimated_position.x) ||
            !std::isfinite(estimated_position.y) ||
            !std::isfinite(error_bound_m) || error_bound_m < 0.0 ||
            !std::isfinite(sensor_radius_m) || sensor_radius_m <= 0.0) {
            throw std::invalid_argument("invalid coverage observation");
        }
        const double r_bound = sensor_radius_m + 1.0e-6;
        const double r_bound_2 = (sensor_radius_m + 1.0e-12) * (sensor_radius_m + 1.0e-12);

        // 1. Simulator-only truth grid update
        {
            const auto t0 = std::chrono::steady_clock::now();
            const auto [ix_min, ix_max, iy_min, iy_max] = clampedIndexBox(
                truth_position.x - r_bound, truth_position.x + r_bound,
                truth_position.y - r_bound, truth_position.y + r_bound);
            for (int x = ix_min; x <= ix_max; ++x) {
                const double cx = truth_.getCellCenterX(x);
                const double tdx = cx - truth_position.x;
                const double tdx2 = tdx * tdx;
                if (tdx2 > r_bound_2) continue;
                for (int y = iy_min; y <= iy_max; ++y) {
                    const int idx = truth_.getIndex(x, y);
                    if (truth_.vis[idx]) continue;
                    const double tdy = truth_.getCellCenterY(y) - truth_position.y;
                    if (tdx2 + tdy * tdy <= r_bound_2 && std::hypot(tdx, tdy) <= sensor_radius_m) {
                        truth_.vis[idx] = true;
                        if (truth_.valid[idx]) ++truth_covered_count_;
                    }
                }
            }
            if (out_truth_wall_s != nullptr) {
                *out_truth_wall_s = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - t0).count();
            }
        }

        // 2. Onboard per-UAV certified grid update
        {
            const auto t0 = std::chrono::steady_clock::now();
            const double max_est = sensor_radius_m - error_bound_m - cell_half_diagonal_;
            if (max_est >= 0.0) {
                const auto [ix_min, ix_max, iy_min, iy_max] = clampedIndexBox(
                    estimated_position.x - (max_est + 1.0e-6),
                    estimated_position.x + (max_est + 1.0e-6),
                    estimated_position.y - (max_est + 1.0e-6),
                    estimated_position.y + (max_est + 1.0e-6));
                for (int x = ix_min; x <= ix_max; ++x) {
                    const double cx = certified_.getCellCenterX(x);
                    const double edx = cx - estimated_position.x;
                    const double edx2 = edx * edx;
                    if (edx2 > r_bound_2) continue;
                    for (int y = iy_min; y <= iy_max; ++y) {
                        const int idx = certified_.getIndex(x, y);
                        if (certified_.vis[idx]) continue;
                        const double edy = certified_.getCellCenterY(y) - estimated_position.y;
                        if (edx2 + edy * edy <= r_bound_2 &&
                            std::hypot(edx, edy) + error_bound_m + cell_half_diagonal_ <= sensor_radius_m) {
                            certified_.vis[idx] = true;
                            if (certified_.valid[idx]) ++certified_covered_count_;
                        }
                    }
                }
            }
            if (out_certified_wall_s != nullptr) {
                *out_certified_wall_s = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - t0).count();
            }
        }
    }

    void observeSector(
        const Point& truth_position,
        const Point& estimated_position,
        double error_bound_m,
        double inner_radius_m,
        double outer_radius_m,
        double half_angle_rad,
        double heading_rad,
        double* out_certified_wall_s = nullptr,
        double* out_truth_wall_s = nullptr) {
        if (!std::isfinite(truth_position.x) ||
            !std::isfinite(truth_position.y) ||
            !std::isfinite(estimated_position.x) ||
            !std::isfinite(estimated_position.y) ||
            !std::isfinite(error_bound_m) || error_bound_m < 0.0 ||
            !std::isfinite(inner_radius_m) || inner_radius_m < 0.0 ||
            !std::isfinite(outer_radius_m) ||
            outer_radius_m <= inner_radius_m ||
            !std::isfinite(half_angle_rad) || half_angle_rad <= 0.0 ||
            half_angle_rad > M_PI || !std::isfinite(heading_rad)) {
            throw std::invalid_argument("invalid sector coverage observation");
        }
        const double reserve = error_bound_m + cell_half_diagonal_;
        const auto angular_error = [heading_rad](double dy, double dx) {
            const double bearing = std::atan2(dy,dx);
            return std::abs(std::atan2(
                std::sin(bearing-heading_rad),
                std::cos(bearing-heading_rad)));
        };
        const double r_bound = outer_radius_m + 1.0e-6;
        const double max_truth_r = outer_radius_m + 1e-12;
        const double max_truth_r2 = max_truth_r * max_truth_r;
        const double max_est = outer_radius_m + 1e-12 - reserve;
        const double max_est_2 = max_est >= 0.0 ? max_est * max_est : -1.0;

        // 1. Simulator-only truth sector update
        {
            const auto t0 = std::chrono::steady_clock::now();
            const double tx_min = truth_position.x - r_bound;
            const double tx_max = truth_position.x + r_bound;
            const double ty_min = truth_position.y - r_bound;
            const double ty_max = truth_position.y + r_bound;
            const auto [ix_min, ix_max, iy_min, iy_max] =
                clampedIndexBox(tx_min, tx_max, ty_min, ty_max);
            for (int x = ix_min; x <= ix_max; ++x) {
                const double cx = truth_.getCellCenterX(x);
                const double truth_dx = cx - truth_position.x;
                const double tdx2 = truth_dx * truth_dx;
                if (tdx2 > max_truth_r2) continue;
                for (int y = iy_min; y <= iy_max; ++y) {
                    const int idx = truth_.getIndex(x, y);
                    if (!truth_.valid[idx] || truth_.vis[idx]) continue;
                    const double truth_dy = truth_.getCellCenterY(y) - truth_position.y;
                    const double truth_d2 = tdx2 + truth_dy * truth_dy;
                    if (truth_d2 > max_truth_r2) continue;
                    const double truth_distance = std::sqrt(truth_d2);
                    if (truth_distance >= inner_radius_m - 1e-12 &&
                        truth_distance <= outer_radius_m + 1e-12) {
                        const bool truth_angle = truth_distance <= 1e-12 ||
                            angular_error(truth_dy, truth_dx) <= half_angle_rad + 1e-12;
                        if (truth_angle) {
                            truth_.vis[idx] = true;
                            ++truth_covered_count_;
                        }
                    }
                }
            }
            if (out_truth_wall_s != nullptr) {
                *out_truth_wall_s = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - t0).count();
            }
        }

        // 2. Onboard per-UAV certified sector update (strictly R = outer_radius_m local box)
        {
            const auto t0 = std::chrono::steady_clock::now();
            if (max_est >= 0.0) {
                const double est_box_r = max_est + 1.0e-6;
                const auto [ix_min, ix_max, iy_min, iy_max] = clampedIndexBox(
                    estimated_position.x - est_box_r, estimated_position.x + est_box_r,
                    estimated_position.y - est_box_r, estimated_position.y + est_box_r);
                for (int x = ix_min; x <= ix_max; ++x) {
                    const double cx = certified_.getCellCenterX(x);
                    const double estimated_dx = cx - estimated_position.x;
                    const double edx2 = estimated_dx * estimated_dx;
                    if (edx2 > max_est_2) continue;
                    for (int y = iy_min; y <= iy_max; ++y) {
                        const int idx = certified_.getIndex(x, y);
                        if (!certified_.valid[idx] || certified_.vis[idx]) continue;
                        const double estimated_dy = certified_.getCellCenterY(y) - estimated_position.y;
                        const double est_d2 = edx2 + estimated_dy * estimated_dy;
                        if (est_d2 > max_est_2) continue;
                        const double estimated_distance = std::hypot(estimated_dx, estimated_dy);
                        const bool radial_containment =
                            estimated_distance + reserve <= outer_radius_m + 1e-12 &&
                            (inner_radius_m <= 1e-12 ||
                             estimated_distance - reserve >= inner_radius_m - 1e-12);
                        if (radial_containment) {
                            bool angular_containment = half_angle_rad >= M_PI - 1e-12;
                            if (!angular_containment && estimated_distance > reserve) {
                                const double angular_reserve = std::asin(std::min(
                                    1.0, reserve / estimated_distance));
                                angular_containment =
                                    angular_error(estimated_dy, estimated_dx) + angular_reserve
                                    <= half_angle_rad + 1e-12;
                            }
                            if (angular_containment) {
                                certified_.vis[idx] = true;
                                ++certified_covered_count_;
                            }
                        }
                    }
                }
            }
            if (out_certified_wall_s != nullptr) {
                *out_certified_wall_s = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - t0).count();
            }
        }
    }

    int truthCoveredCount() const { return truth_covered_count_; }
    int certifiedCoveredCount() const { return certified_covered_count_; }
    double truthFraction() const {
        return truth_.validCount == 0
            ? 0.0
            : static_cast<double>(truth_covered_count_) / truth_.validCount;
    }
    double certifiedFraction() const {
        return certified_.validCount == 0
            ? 0.0
            : static_cast<double>(certified_covered_count_) /
                certified_.validCount;
    }
    bool reachedCertifiedT100() const {
        return certified_.validCount > 0 &&
            certified_covered_count_ == certified_.validCount;
    }
    int falseCertifiedCount() const {
        int count = 0;
        for (std::size_t index = 0; index < certified_.vis.size(); ++index) {
            if (certified_.valid[index] && certified_.vis[index] &&
                !truth_.vis[index]) {
                ++count;
            }
        }
        return count;
    }
    bool certifiedSubsetOfTruth() const {
        return falseCertifiedCount() == 0;
    }
    bool truthCovered(int x, int y) { return truth_.getValue(x, y); }
    bool certifiedCovered(int x, int y) {
        return certified_.getValue(x, y);
    }
    const GridWorld& truthGrid() const { return truth_; }
    const GridWorld& certifiedGrid() const { return certified_; }
    CertifiedCoverageRestartState restartState() const {
        return {truth_.vis,certified_.vis};
    }
    void restoreRestartState(const CertifiedCoverageRestartState& state) {
        if (state.truth.size()!=truth_.vis.size() ||
            state.certified.size()!=certified_.vis.size())
            throw std::invalid_argument("coverage restart dimension mismatch");
        truth_.vis=state.truth;
        certified_.vis=state.certified;
        recomputeCoveredCounts();
    }
    void resetCoverageForNextPass() {
        std::fill(truth_.vis.begin(), truth_.vis.end(), false);
        std::fill(certified_.vis.begin(), certified_.vis.end(), false);
        truth_covered_count_ = 0;
        certified_covered_count_ = 0;
    }

private:
    struct IndexBox {
        int ix_min = 0;
        int ix_max = -1;
        int iy_min = 0;
        int iy_max = -1;
    };

    IndexBox clampedIndexBox(
        double x_min_box,
        double x_max_box,
        double y_min_box,
        double y_max_box) const {
        const double cell_dx =
            (truth_.xLim.second - truth_.xLim.first) / static_cast<double>(truth_.xNum);
        const double cell_dy =
            (truth_.yLim.second - truth_.yLim.first) / static_cast<double>(truth_.yNum);
        const int ix_min = std::max(
            0, static_cast<int>(std::floor((x_min_box - truth_.xLim.first) / cell_dx - 0.5)) - 1);
        const int ix_max = std::min(
            truth_.xNum - 1,
            static_cast<int>(std::ceil((x_max_box - truth_.xLim.first) / cell_dx - 0.5)) + 1);
        const int iy_min = std::max(
            0, static_cast<int>(std::floor((y_min_box - truth_.yLim.first) / cell_dy - 0.5)) - 1);
        const int iy_max = std::min(
            truth_.yNum - 1,
            static_cast<int>(std::ceil((y_max_box - truth_.yLim.first) / cell_dy - 0.5)) + 1);
        return {ix_min, ix_max, iy_min, iy_max};
    }

    void recomputeCoveredCounts() {
        truth_covered_count_ = coveredCount(truth_);
        certified_covered_count_ = coveredCount(certified_);
    }

    static int coveredCount(const GridWorld& grid) {
        int count = 0;
        for (std::size_t index = 0; index < grid.vis.size(); ++index)
            if (grid.valid[index] && grid.vis[index]) ++count;
        return count;
    }

    GridWorld truth_;
    GridWorld certified_;
    double cell_half_diagonal_ = 0.0;
    int truth_covered_count_ = 0;
    int certified_covered_count_ = 0;
};

}  // namespace gf
