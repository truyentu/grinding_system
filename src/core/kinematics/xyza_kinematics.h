#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace grinding {

/**
 * @brief XYZA 4-axis machine kinematics
 *
 * Machine configuration:
 * - X: Wheel left/right movement
 * - Y: Wheel in/out movement
 * - Z: Wheel up/down movement
 * - A: Workpiece rotation (around Z axis)
 */
class XYZAKinematics {
public:
    struct MachinePosition {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double a = 0.0;  // degrees
    };

    struct AxisLimits {
        double x_min = -150.0, x_max = 150.0;
        double y_min = -100.0, y_max = 100.0;
        double z_min = -100.0, z_max = 100.0;
        double a_min = 0.0, a_max = 360.0;
    };

    XYZAKinematics();
    explicit XYZAKinematics(const AxisLimits& limits);

    /**
     * @brief Forward kinematics: machine coords -> world coords
     * @param machine Machine position (X, Y, Z, A)
     * @return Position in world coordinate system
     */
    Eigen::Vector3d forward(const MachinePosition& machine) const;

    /**
     * @brief Inverse kinematics: world coords + A angle -> machine coords
     * @param world_pos Position in world coordinate system
     * @param a_angle Desired A axis angle (degrees)
     * @return Machine position
     */
    MachinePosition inverse(const Eigen::Vector3d& world_pos, double a_angle) const;

    /**
     * @brief Check if position is within axis limits
     * @param pos Machine position to check
     * @return True if within limits
     */
    bool is_within_limits(const MachinePosition& pos) const;

    /**
     * @brief Get axis limits
     */
    const AxisLimits& limits() const { return limits_; }

private:
    AxisLimits limits_;
};

} // namespace grinding
