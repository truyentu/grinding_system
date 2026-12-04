#include "path_optimizer.h"
#include <cmath>
#include <algorithm>

namespace grinding {

namespace {
    double distance(const PathPoint& a, const PathPoint& b) {
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double dz = b.z - a.z;
        return std::sqrt(dx*dx + dy*dy + dz*dz);
    }

    bool points_equal(const PathPoint& a, const PathPoint& b, double tol) {
        return distance(a, b) < tol && std::abs(a.a - b.a) < tol;
    }
}

std::vector<PathPoint> PathOptimizer::remove_redundant_moves(
    const std::vector<PathPoint>& path,
    double tolerance)
{
    if (path.size() < 2) return path;

    std::vector<PathPoint> result;
    result.push_back(path[0]);

    for (size_t i = 1; i < path.size(); ++i) {
        if (!points_equal(path[i], result.back(), tolerance)) {
            result.push_back(path[i]);
        }
    }

    return result;
}

std::vector<PathPoint> PathOptimizer::optimize_rapids(
    const std::vector<PathPoint>& path)
{
    // For now, just return the original path
    // Future: implement traveling salesman optimization for rapid moves
    return path;
}

std::vector<PathPoint> PathOptimizer::smooth_path(
    const std::vector<PathPoint>& path,
    double max_deviation)
{
    // Simple implementation: remove points that are nearly collinear
    if (path.size() < 3) return path;

    std::vector<PathPoint> result;
    result.push_back(path[0]);

    for (size_t i = 1; i < path.size() - 1; ++i) {
        // Check if this point is needed
        const auto& prev = result.back();
        const auto& curr = path[i];
        const auto& next = path[i + 1];

        // Calculate deviation from line prev-next
        Eigen::Vector3d p0(prev.x, prev.y, prev.z);
        Eigen::Vector3d p1(curr.x, curr.y, curr.z);
        Eigen::Vector3d p2(next.x, next.y, next.z);

        Eigen::Vector3d line_dir = (p2 - p0).normalized();
        Eigen::Vector3d to_point = p1 - p0;
        Eigen::Vector3d projection = p0 + line_dir * to_point.dot(line_dir);
        double deviation = (p1 - projection).norm();

        if (deviation > max_deviation || !curr.is_rapid) {
            result.push_back(curr);
        }
    }

    result.push_back(path.back());
    return result;
}

double PathOptimizer::calculate_path_length(const std::vector<PathPoint>& path) {
    double total = 0.0;
    for (size_t i = 1; i < path.size(); ++i) {
        total += distance(path[i-1], path[i]);
    }
    return total;
}

double PathOptimizer::estimate_time(const std::vector<PathPoint>& path,
                                   double rapid_rate) {
    double total_seconds = 0.0;

    for (size_t i = 1; i < path.size(); ++i) {
        double dist = distance(path[i-1], path[i]);
        double rate = path[i].is_rapid ? rapid_rate : path[i].feed_rate;

        if (rate > 0) {
            total_seconds += (dist / rate) * 60.0;  // Convert from mm/min to seconds
        }
    }

    return total_seconds;
}

} // namespace grinding
