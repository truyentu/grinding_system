#pragma once

#include <Eigen/Core>

namespace grinding {

/**
 * @brief Grinding wheel parameters
 */
struct WheelParams {
    double diameter = 125.0;      // mm
    double width = 15.0;          // mm
    int spindle_speed = 3500;     // RPM
    int grit = 120;               // mesh

    double radius() const { return diameter / 2.0; }
};

/**
 * @brief Grinding wheel geometry and positioning
 */
class GrindingWheel {
public:
    GrindingWheel();
    explicit GrindingWheel(const WheelParams& params);

    // Getters
    const WheelParams& params() const { return params_; }
    double diameter() const { return params_.diameter; }
    double radius() const { return params_.radius(); }
    double width() const { return params_.width; }

    /**
     * @brief Get contact point on wheel edge given wheel center position
     * @param center Wheel center position
     * @param contact_direction Direction from center to contact point
     * @return Contact point in world coordinates
     */
    Eigen::Vector3d contact_point(const Eigen::Vector3d& center,
                                  const Eigen::Vector3d& contact_direction) const;

    /**
     * @brief Calculate wheel center position for grinding a clearance angle
     * @param tool_radius Radius of the end mill
     * @param clearance_angle Desired clearance angle in degrees
     * @param flute_angle Angular position of the flute in degrees
     * @param z_depth Depth from tool end face
     * @return Wheel center position (X, Y, Z)
     */
    Eigen::Vector3d calculate_position_for_clearance(
        double tool_radius,
        double clearance_angle,
        double flute_angle,
        double z_depth) const;

private:
    WheelParams params_;
};

} // namespace grinding
