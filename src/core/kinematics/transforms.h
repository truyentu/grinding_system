#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace grinding {

/**
 * @brief Transformation utilities for coordinate systems
 */
class Transforms {
public:
    /**
     * @brief Create rotation matrix around Z axis
     * @param angle_deg Angle in degrees
     * @return 3x3 rotation matrix
     */
    static Eigen::Matrix3d rotation_z(double angle_deg);

    /**
     * @brief Create rotation matrix around X axis
     * @param angle_deg Angle in degrees
     * @return 3x3 rotation matrix
     */
    static Eigen::Matrix3d rotation_x(double angle_deg);

    /**
     * @brief Create rotation matrix around Y axis
     * @param angle_deg Angle in degrees
     * @return 3x3 rotation matrix
     */
    static Eigen::Matrix3d rotation_y(double angle_deg);

    /**
     * @brief Create 4x4 homogeneous transformation matrix
     * @param rotation 3x3 rotation matrix
     * @param translation Translation vector
     * @return 4x4 transformation matrix
     */
    static Eigen::Matrix4d homogeneous(const Eigen::Matrix3d& rotation,
                                       const Eigen::Vector3d& translation);

    /**
     * @brief Transform point using homogeneous matrix
     * @param transform 4x4 transformation matrix
     * @param point 3D point
     * @return Transformed point
     */
    static Eigen::Vector3d transform_point(const Eigen::Matrix4d& transform,
                                           const Eigen::Vector3d& point);

    /**
     * @brief Transform direction vector using rotation only
     * @param transform 4x4 transformation matrix
     * @param direction 3D direction vector
     * @return Transformed direction (normalized)
     */
    static Eigen::Vector3d transform_direction(const Eigen::Matrix4d& transform,
                                               const Eigen::Vector3d& direction);
};

} // namespace grinding
