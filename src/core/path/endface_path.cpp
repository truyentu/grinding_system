#include "endface_path.h"
#include <cmath>

namespace grinding {

EndFacePath::EndFacePath(const EndMill& tool,
                         const GrindingWheel& wheel,
                         const XYZAKinematics& kinematics)
    : tool_(tool), wheel_(wheel), kinematics_(kinematics) {}

std::vector<PathPoint> EndFacePath::generate(const EndFaceGrindingParams& params) {
    std::vector<PathPoint> path;

    // Initial safe position
    path.push_back(PathPoint::rapid(0, 0, params.safe_z, 0, "Move to safe Z"));

    // Generate path for each flute
    for (int flute = 0; flute < tool_.num_flutes(); ++flute) {
        auto flute_path = generate_flute_path(flute, params);
        path.insert(path.end(), flute_path.begin(), flute_path.end());
    }

    // Return to safe position
    path.push_back(PathPoint::rapid(0, 0, params.safe_z, 0, "Return to safe Z"));

    return path;
}

std::vector<PathPoint> EndFacePath::generate_flute_path(
    int flute_index,
    const EndFaceGrindingParams& params)
{
    std::vector<PathPoint> path;

    double flute_angle = tool_.flute_position(flute_index);

    // Comment for this flute
    path.push_back(PathPoint::rapid(0, 0, params.safe_z, flute_angle,
                  "Flute " + std::to_string(flute_index + 1)));

    // Primary clearance
    auto primary_path = generate_primary_clearance(flute_index, params);
    path.insert(path.end(), primary_path.begin(), primary_path.end());

    // Secondary clearance
    auto secondary_path = generate_secondary_clearance(flute_index, params);
    path.insert(path.end(), secondary_path.begin(), secondary_path.end());

    // Retract
    path.push_back(PathPoint::rapid(path.back().x, path.back().y,
                                   params.safe_z, flute_angle, "Retract"));

    return path;
}

std::vector<PathPoint> EndFacePath::generate_primary_clearance(
    int flute_index,
    const EndFaceGrindingParams& params)
{
    std::vector<PathPoint> path;

    double flute_angle = tool_.flute_position(flute_index);
    double primary_angle = tool_.params().primary_clearance;

    // Calculate wheel position for primary clearance
    Eigen::Vector3d wheel_pos = wheel_.calculate_position_for_clearance(
        tool_.params().radius(),
        primary_angle,
        flute_angle,
        0.0  // At end face
    );

    // Convert to machine coordinates
    auto machine_pos = kinematics_.inverse(wheel_pos, flute_angle);

    // Approach from safe Z
    path.push_back(PathPoint::rapid(
        machine_pos.x, machine_pos.y, params.safe_z, machine_pos.a,
        "Approach primary clearance"));

    // Plunge to grinding depth
    path.push_back(PathPoint::feed(
        machine_pos.x, machine_pos.y, machine_pos.z, machine_pos.a,
        params.plunge_rate, "Plunge for primary"));

    // Grind across primary land width
    double land_width = tool_.params().primary_land_width;
    double end_x = machine_pos.x + land_width;

    path.push_back(PathPoint::feed(
        end_x, machine_pos.y, machine_pos.z, machine_pos.a,
        params.feed_rate, "Grind primary clearance"));

    // Spark-out passes
    for (int i = 0; i < params.spark_out_passes; ++i) {
        path.push_back(PathPoint::feed(
            machine_pos.x, machine_pos.y, machine_pos.z, machine_pos.a,
            params.feed_rate, "Spark-out pass"));
        path.push_back(PathPoint::feed(
            end_x, machine_pos.y, machine_pos.z, machine_pos.a,
            params.feed_rate));
    }

    return path;
}

std::vector<PathPoint> EndFacePath::generate_secondary_clearance(
    int flute_index,
    const EndFaceGrindingParams& params)
{
    std::vector<PathPoint> path;

    double flute_angle = tool_.flute_position(flute_index);
    double secondary_angle = tool_.params().secondary_clearance;
    double primary_land = tool_.params().primary_land_width;

    // Calculate wheel position for secondary clearance
    // Secondary starts after primary land
    Eigen::Vector3d wheel_pos = wheel_.calculate_position_for_clearance(
        tool_.params().radius(),
        secondary_angle,
        flute_angle,
        primary_land * std::tan(tool_.params().primary_clearance * M_PI / 180.0)
    );

    // Convert to machine coordinates
    auto machine_pos = kinematics_.inverse(wheel_pos, flute_angle);

    // Move to secondary position
    path.push_back(PathPoint::rapid(
        machine_pos.x, machine_pos.y, params.safe_z, machine_pos.a,
        "Move to secondary clearance"));

    path.push_back(PathPoint::feed(
        machine_pos.x, machine_pos.y, machine_pos.z, machine_pos.a,
        params.plunge_rate, "Plunge for secondary"));

    // Grind secondary (to edge of tool)
    double tool_radius = tool_.params().radius();
    double sweep_distance = tool_radius - primary_land;

    path.push_back(PathPoint::feed(
        machine_pos.x + sweep_distance, machine_pos.y, machine_pos.z, machine_pos.a,
        params.feed_rate, "Grind secondary clearance"));

    return path;
}

} // namespace grinding
