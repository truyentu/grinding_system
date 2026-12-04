#pragma once

#include <Eigen/Core>
#include <optional>

namespace grinding {

/**
 * @brief Geometric intersection calculations
 */
class Intersection {
public:
    /**
     * @brief Calculate intersection of line with cylinder
     * @param line_origin Origin point of the line
     * @param line_direction Direction vector of the line
     * @param cylinder_radius Radius of the cylinder (axis along Z)
     * @return Intersection point if exists
     */
    static std::optional<Eigen::Vector3d> line_cylinder(
        const Eigen::Vector3d& line_origin,
        const Eigen::Vector3d& line_direction,
        double cylinder_radius);

    /**
     * @brief Calculate intersection of line with plane
     * @param line_origin Origin point of the line
     * @param line_direction Direction vector of the line
     * @param plane_point A point on the plane
     * @param plane_normal Normal vector of the plane
     * @return Intersection point if exists
     */
    static std::optional<Eigen::Vector3d> line_plane(
        const Eigen::Vector3d& line_origin,
        const Eigen::Vector3d& line_direction,
        const Eigen::Vector3d& plane_point,
        const Eigen::Vector3d& plane_normal);

    /**
     * @brief Calculate distance from point to line
     * @param point The point
     * @param line_origin Origin of the line
     * @param line_direction Direction of the line
     * @return Distance
     */
    static double point_to_line_distance(
        const Eigen::Vector3d& point,
        const Eigen::Vector3d& line_origin,
        const Eigen::Vector3d& line_direction);
};

} // namespace grinding
