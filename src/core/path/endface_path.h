#pragma once

#include <vector>
#include <string>
#include "geometry/endmill.h"
#include "geometry/grinding_wheel.h"
#include "kinematics/xyza_kinematics.h"

namespace grinding {

/**
 * @brief Single point in a toolpath
 */
struct PathPoint {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double a = 0.0;
    double feed_rate = 0.0;  // 0 = rapid
    bool is_rapid = false;
    std::string comment;

    static PathPoint rapid(double x, double y, double z, double a,
                          const std::string& comment = "") {
        PathPoint p;
        p.x = x; p.y = y; p.z = z; p.a = a;
        p.is_rapid = true;
        p.comment = comment;
        return p;
    }

    static PathPoint feed(double x, double y, double z, double a, double f,
                         const std::string& comment = "") {
        PathPoint p;
        p.x = x; p.y = y; p.z = z; p.a = a;
        p.feed_rate = f;
        p.is_rapid = false;
        p.comment = comment;
        return p;
    }
};

/**
 * @brief Parameters for end face grinding operation
 */
struct EndFaceGrindingParams {
    double depth_of_cut = 0.05;        // mm per pass
    double feed_rate = 200.0;          // mm/min
    double plunge_rate = 50.0;         // mm/min
    double safe_z = 50.0;              // mm
    int spark_out_passes = 2;          // passes without infeed
};

/**
 * @brief End face grinding path generator
 */
class EndFacePath {
public:
    EndFacePath(const EndMill& tool,
                const GrindingWheel& wheel,
                const XYZAKinematics& kinematics);

    /**
     * @brief Generate complete path for end face grinding
     * @param params Grinding parameters
     * @return Vector of path points
     */
    std::vector<PathPoint> generate(const EndFaceGrindingParams& params);

    /**
     * @brief Generate path for a single flute
     * @param flute_index Index of the flute (0-based)
     * @param params Grinding parameters
     * @return Vector of path points for this flute
     */
    std::vector<PathPoint> generate_flute_path(int flute_index,
                                               const EndFaceGrindingParams& params);

private:
    const EndMill& tool_;
    const GrindingWheel& wheel_;
    const XYZAKinematics& kinematics_;

    /**
     * @brief Generate path for primary clearance
     */
    std::vector<PathPoint> generate_primary_clearance(int flute_index,
                                                      const EndFaceGrindingParams& params);

    /**
     * @brief Generate path for secondary clearance
     */
    std::vector<PathPoint> generate_secondary_clearance(int flute_index,
                                                        const EndFaceGrindingParams& params);
};

} // namespace grinding
