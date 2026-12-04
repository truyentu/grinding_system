#include "endmill.h"
#include <cmath>
#include <stdexcept>

namespace grinding {

namespace {
    constexpr double DEG_TO_RAD = M_PI / 180.0;
    constexpr double RAD_TO_DEG = 180.0 / M_PI;
}

EndMill::EndMill() : params_() {}

EndMill::EndMill(const EndMillParams& params) : params_(params) {
    if (params.diameter <= 0) {
        throw std::invalid_argument("Diameter must be positive");
    }
    if (params.num_flutes < 2 || params.num_flutes > 6) {
        throw std::invalid_argument("Number of flutes must be between 2 and 6");
    }
}

double EndMill::flute_position(int flute_index) const {
    if (flute_index < 0 || flute_index >= params_.num_flutes) {
        throw std::out_of_range("Invalid flute index");
    }

    // If measured positions are available, use them
    if (!measured_flute_positions_.empty() &&
        flute_index < static_cast<int>(measured_flute_positions_.size())) {
        return measured_flute_positions_[flute_index];
    }

    // Otherwise, calculate theoretical position (evenly spaced)
    return flute_index * params_.flute_spacing();
}

Eigen::Vector3d EndMill::cutting_edge_point(int flute_index, double z_height) const {
    double base_angle = flute_position(flute_index) * DEG_TO_RAD;

    // Account for helix angle
    // As we go up in Z, the cutting edge rotates
    double helix_rad = params_.helix_angle * DEG_TO_RAD;
    double circumference = M_PI * params_.diameter;
    double rotation_per_mm = (2.0 * M_PI) / (circumference / std::tan(helix_rad));
    double helix_rotation = z_height * rotation_per_mm;

    double angle = base_angle + helix_rotation;
    double r = params_.radius();

    return Eigen::Vector3d(
        r * std::cos(angle),
        r * std::sin(angle),
        z_height
    );
}

Eigen::Vector3d EndMill::clearance_normal(int flute_index, bool is_primary) const {
    double flute_angle = flute_position(flute_index) * DEG_TO_RAD;
    double clearance_angle = (is_primary ? params_.primary_clearance
                                         : params_.secondary_clearance) * DEG_TO_RAD;

    // The clearance face normal points away from the cutting edge
    // rotated down by the clearance angle
    Eigen::Vector3d radial(std::cos(flute_angle), std::sin(flute_angle), 0.0);
    Eigen::Vector3d axial(0.0, 0.0, -1.0);

    // Rotate radial vector around tangent by clearance angle
    Eigen::Vector3d normal = std::cos(clearance_angle) * axial +
                             std::sin(clearance_angle) * radial;

    return normal.normalized();
}

} // namespace grinding
