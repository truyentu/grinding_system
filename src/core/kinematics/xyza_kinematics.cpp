#include "xyza_kinematics.h"
#include <cmath>

namespace grinding {

namespace {
    constexpr double DEG_TO_RAD = M_PI / 180.0;
}

XYZAKinematics::XYZAKinematics() : limits_() {}

XYZAKinematics::XYZAKinematics(const AxisLimits& limits) : limits_(limits) {}

Eigen::Vector3d XYZAKinematics::forward(const MachinePosition& machine) const {
    // The wheel position in world coordinates
    // A axis rotates the workpiece, which effectively rotates the coordinate
    // system from the wheel's perspective

    double a_rad = machine.a * DEG_TO_RAD;

    // Wheel is at fixed world position (X, Y, Z)
    // The workpiece rotates, so from wheel's view, the contact point rotates
    // For simplicity, we return the wheel position directly
    // The A rotation is applied to the workpiece, not the wheel

    return Eigen::Vector3d(machine.x, machine.y, machine.z);
}

XYZAKinematics::MachinePosition XYZAKinematics::inverse(
    const Eigen::Vector3d& world_pos,
    double a_angle) const
{
    // For XYZA configuration where wheel moves and workpiece rotates:
    // - X, Y, Z are direct mappings
    // - A is the workpiece rotation angle

    MachinePosition pos;
    pos.x = world_pos.x();
    pos.y = world_pos.y();
    pos.z = world_pos.z();
    pos.a = a_angle;

    // Normalize A to 0-360 range
    while (pos.a < 0) pos.a += 360.0;
    while (pos.a >= 360.0) pos.a -= 360.0;

    return pos;
}

bool XYZAKinematics::is_within_limits(const MachinePosition& pos) const {
    if (pos.x < limits_.x_min || pos.x > limits_.x_max) return false;
    if (pos.y < limits_.y_min || pos.y > limits_.y_max) return false;
    if (pos.z < limits_.z_min || pos.z > limits_.z_max) return false;
    if (pos.a < limits_.a_min || pos.a > limits_.a_max) return false;
    return true;
}

} // namespace grinding
