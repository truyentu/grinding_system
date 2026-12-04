#pragma once

#include <vector>
#include <cmath>
#include <Eigen/Core>

namespace grinding {

/**
 * @brief End mill tool parameters
 */
struct EndMillParams {
    // Basic dimensions (mm)
    double diameter = 10.0;
    int num_flutes = 4;
    double flute_length = 25.0;
    double overall_length = 75.0;
    double shank_diameter = 10.0;

    // Angles (degrees)
    double helix_angle = 30.0;
    double primary_clearance = 8.0;
    double secondary_clearance = 20.0;

    // Land widths (mm)
    double primary_land_width = 1.0;

    // Computed properties
    double radius() const { return diameter / 2.0; }
    double flute_spacing() const { return 360.0 / num_flutes; }
};

/**
 * @brief End mill geometry representation
 */
class EndMill {
public:
    EndMill();
    explicit EndMill(const EndMillParams& params);

    // Getters
    const EndMillParams& params() const { return params_; }
    double diameter() const { return params_.diameter; }
    int num_flutes() const { return params_.num_flutes; }

    // Geometry queries
    /**
     * @brief Get the angular position of a specific flute
     * @param flute_index Flute index (0 to num_flutes-1)
     * @return Angular position in degrees
     */
    double flute_position(int flute_index) const;

    /**
     * @brief Get 3D point on cutting edge at given height
     * @param flute_index Flute index
     * @param z_height Height from tool tip (mm)
     * @return Point in tool coordinate system
     */
    Eigen::Vector3d cutting_edge_point(int flute_index, double z_height) const;

    /**
     * @brief Get normal vector of clearance face
     * @param flute_index Flute index
     * @param is_primary True for primary clearance, false for secondary
     * @return Unit normal vector
     */
    Eigen::Vector3d clearance_normal(int flute_index, bool is_primary) const;

    // Setters for measured values
    void set_measured_diameter(double d) { measured_diameter_ = d; }
    void set_measured_length(double l) { measured_length_ = l; }
    void set_flute_positions(const std::vector<double>& positions) {
        measured_flute_positions_ = positions;
    }

private:
    EndMillParams params_;

    // Measured values (optional)
    double measured_diameter_ = -1.0;
    double measured_length_ = -1.0;
    std::vector<double> measured_flute_positions_;
};

} // namespace grinding
