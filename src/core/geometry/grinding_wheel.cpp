#include "grinding_wheel.h"
#include <cmath>

namespace grinding {

namespace {
    constexpr double DEG_TO_RAD = M_PI / 180.0;
}

GrindingWheel::GrindingWheel() : params_() {}

GrindingWheel::GrindingWheel(const WheelParams& params) : params_(params) {}

Eigen::Vector3d GrindingWheel::contact_point(
    const Eigen::Vector3d& center,
    const Eigen::Vector3d& contact_direction) const
{
    Eigen::Vector3d dir = contact_direction.normalized();
    return center + dir * radius();
}

Eigen::Vector3d GrindingWheel::calculate_position_for_clearance(
    double tool_radius,
    double clearance_angle,
    double flute_angle,
    double z_depth) const
{
    double alpha_rad = clearance_angle * DEG_TO_RAD;
    double flute_rad = flute_angle * DEG_TO_RAD;

    // Contact point on tool (at the cutting edge)
    double contact_x = tool_radius * std::cos(flute_rad);
    double contact_y = tool_radius * std::sin(flute_rad);

    // Wheel center needs to be positioned such that:
    // 1. Wheel edge touches the contact point
    // 2. Wheel surface makes the desired clearance angle with horizontal

    // The wheel center is offset from the contact point by the wheel radius
    // in a direction determined by the clearance angle

    // Direction from contact point to wheel center
    // This is perpendicular to the clearance face
    double offset_z = radius() * std::cos(alpha_rad);
    double offset_radial = radius() * std::sin(alpha_rad);

    // Calculate wheel center position
    double wheel_x = contact_x + offset_radial * std::cos(flute_rad);
    double wheel_y = contact_y + offset_radial * std::sin(flute_rad);
    double wheel_z = z_depth + offset_z;

    return Eigen::Vector3d(wheel_x, wheel_y, wheel_z);
}

} // namespace grinding
