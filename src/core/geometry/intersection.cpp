#include "intersection.h"
#include <cmath>

namespace grinding {

std::optional<Eigen::Vector3d> Intersection::line_cylinder(
    const Eigen::Vector3d& line_origin,
    const Eigen::Vector3d& line_direction,
    double cylinder_radius)
{
    // Cylinder axis is along Z, so we solve in XY plane
    double ox = line_origin.x();
    double oy = line_origin.y();
    double dx = line_direction.x();
    double dy = line_direction.y();

    // Quadratic equation: (ox + t*dx)^2 + (oy + t*dy)^2 = r^2
    double a = dx * dx + dy * dy;
    double b = 2.0 * (ox * dx + oy * dy);
    double c = ox * ox + oy * oy - cylinder_radius * cylinder_radius;

    double discriminant = b * b - 4.0 * a * c;

    if (discriminant < 0) {
        return std::nullopt;
    }

    double t1 = (-b - std::sqrt(discriminant)) / (2.0 * a);
    double t2 = (-b + std::sqrt(discriminant)) / (2.0 * a);

    // Return the nearest positive intersection
    double t = (t1 > 0) ? t1 : t2;
    if (t < 0) {
        return std::nullopt;
    }

    return line_origin + t * line_direction;
}

std::optional<Eigen::Vector3d> Intersection::line_plane(
    const Eigen::Vector3d& line_origin,
    const Eigen::Vector3d& line_direction,
    const Eigen::Vector3d& plane_point,
    const Eigen::Vector3d& plane_normal)
{
    double denom = plane_normal.dot(line_direction);

    if (std::abs(denom) < 1e-10) {
        // Line is parallel to plane
        return std::nullopt;
    }

    double t = plane_normal.dot(plane_point - line_origin) / denom;

    return line_origin + t * line_direction;
}

double Intersection::point_to_line_distance(
    const Eigen::Vector3d& point,
    const Eigen::Vector3d& line_origin,
    const Eigen::Vector3d& line_direction)
{
    Eigen::Vector3d dir = line_direction.normalized();
    Eigen::Vector3d v = point - line_origin;
    Eigen::Vector3d projection = line_origin + dir * v.dot(dir);

    return (point - projection).norm();
}

} // namespace grinding
