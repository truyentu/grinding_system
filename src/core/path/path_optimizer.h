#pragma once

#include <vector>
#include "endface_path.h"

namespace grinding {

/**
 * @brief Path optimization utilities
 */
class PathOptimizer {
public:
    /**
     * @brief Remove redundant moves from path
     * @param path Input path
     * @param tolerance Position tolerance for considering points identical
     * @return Optimized path
     */
    static std::vector<PathPoint> remove_redundant_moves(
        const std::vector<PathPoint>& path,
        double tolerance = 0.001);

    /**
     * @brief Optimize rapid moves to minimize travel distance
     * @param path Input path
     * @return Path with optimized rapids
     */
    static std::vector<PathPoint> optimize_rapids(
        const std::vector<PathPoint>& path);

    /**
     * @brief Smooth feed moves for better surface finish
     * @param path Input path
     * @param max_deviation Maximum allowed deviation from original path
     * @return Smoothed path
     */
    static std::vector<PathPoint> smooth_path(
        const std::vector<PathPoint>& path,
        double max_deviation = 0.01);

    /**
     * @brief Calculate total path length
     * @param path Path to measure
     * @return Total length in mm
     */
    static double calculate_path_length(const std::vector<PathPoint>& path);

    /**
     * @brief Estimate machining time
     * @param path Path to estimate
     * @param rapid_rate Rapid traverse rate (mm/min)
     * @return Estimated time in seconds
     */
    static double estimate_time(const std::vector<PathPoint>& path,
                               double rapid_rate = 5000.0);
};

} // namespace grinding
