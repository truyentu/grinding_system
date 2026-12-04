#include "transforms.h"
#include <cmath>

namespace grinding {

namespace {
    constexpr double DEG_TO_RAD = M_PI / 180.0;
}

Eigen::Matrix3d Transforms::rotation_z(double angle_deg) {
    double rad = angle_deg * DEG_TO_RAD;
    double c = std::cos(rad);
    double s = std::sin(rad);

    Eigen::Matrix3d R;
    R << c, -s, 0,
         s,  c, 0,
         0,  0, 1;
    return R;
}

Eigen::Matrix3d Transforms::rotation_x(double angle_deg) {
    double rad = angle_deg * DEG_TO_RAD;
    double c = std::cos(rad);
    double s = std::sin(rad);

    Eigen::Matrix3d R;
    R << 1, 0,  0,
         0, c, -s,
         0, s,  c;
    return R;
}

Eigen::Matrix3d Transforms::rotation_y(double angle_deg) {
    double rad = angle_deg * DEG_TO_RAD;
    double c = std::cos(rad);
    double s = std::sin(rad);

    Eigen::Matrix3d R;
    R <<  c, 0, s,
          0, 1, 0,
         -s, 0, c;
    return R;
}

Eigen::Matrix4d Transforms::homogeneous(const Eigen::Matrix3d& rotation,
                                        const Eigen::Vector3d& translation) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = rotation;
    T.block<3, 1>(0, 3) = translation;
    return T;
}

Eigen::Vector3d Transforms::transform_point(const Eigen::Matrix4d& transform,
                                            const Eigen::Vector3d& point) {
    Eigen::Vector4d p(point.x(), point.y(), point.z(), 1.0);
    Eigen::Vector4d result = transform * p;
    return result.head<3>();
}

Eigen::Vector3d Transforms::transform_direction(const Eigen::Matrix4d& transform,
                                                const Eigen::Vector3d& direction) {
    Eigen::Matrix3d R = transform.block<3, 3>(0, 0);
    return (R * direction).normalized();
}

} // namespace grinding
