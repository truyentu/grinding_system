/**
 * @file test_path.cpp
 * @brief Unit tests for path generation classes
 */

#include <gtest/gtest.h>
#include "geometry/endmill.h"
#include "geometry/grinding_wheel.h"
#include "kinematics/xyza_kinematics.h"
#include "path/endface_path.h"
#include "path/path_optimizer.h"

using namespace grinding;

// ============ EndFacePath Tests ============

TEST(EndFacePathTest, GeneratePath) {
    EndMillParams tool_params;
    tool_params.diameter = 10.0;
    tool_params.num_flutes = 4;
    EndMill tool(tool_params);

    WheelParams wheel_params;
    wheel_params.diameter = 125.0;
    GrindingWheel wheel(wheel_params);

    XYZAKinematics kin;

    EndFacePath path_gen(tool, wheel, kin);

    EndFaceGrindingParams grind_params;
    grind_params.safe_z = 50.0;

    auto path = path_gen.generate(grind_params);

    // Should have some path points
    EXPECT_GT(path.size(), 0);

    // First point should be at safe Z
    EXPECT_DOUBLE_EQ(path[0].z, 50.0);
    EXPECT_TRUE(path[0].is_rapid);

    // Last point should also be at safe Z
    EXPECT_DOUBLE_EQ(path.back().z, 50.0);
}

TEST(EndFacePathTest, GenerateFlutePathCount) {
    EndMillParams tool_params;
    tool_params.num_flutes = 2;
    EndMill tool(tool_params);

    GrindingWheel wheel;
    XYZAKinematics kin;

    EndFacePath path_gen(tool, wheel, kin);
    EndFaceGrindingParams params;

    auto path = path_gen.generate(params);

    // Count flute index commands (look for comments)
    int flute_count = 0;
    for (const auto& pt : path) {
        if (pt.comment.find("Flute") != std::string::npos) {
            flute_count++;
        }
    }

    EXPECT_EQ(flute_count, 2);
}

// ============ PathOptimizer Tests ============

TEST(PathOptimizerTest, RemoveRedundantMoves) {
    std::vector<PathPoint> path;
    path.push_back(PathPoint::rapid(0, 0, 0, 0));
    path.push_back(PathPoint::rapid(0, 0, 0, 0));  // Duplicate
    path.push_back(PathPoint::rapid(10, 0, 0, 0));
    path.push_back(PathPoint::rapid(10, 0, 0, 0));  // Duplicate

    auto optimized = PathOptimizer::remove_redundant_moves(path);

    EXPECT_EQ(optimized.size(), 2);
}

TEST(PathOptimizerTest, CalculatePathLength) {
    std::vector<PathPoint> path;
    path.push_back(PathPoint::rapid(0, 0, 0, 0));
    path.push_back(PathPoint::rapid(10, 0, 0, 0));
    path.push_back(PathPoint::rapid(10, 10, 0, 0));

    double length = PathOptimizer::calculate_path_length(path);

    EXPECT_NEAR(length, 20.0, 0.001);
}

TEST(PathOptimizerTest, EstimateTime) {
    std::vector<PathPoint> path;
    path.push_back(PathPoint::rapid(0, 0, 0, 0));
    path.push_back(PathPoint::feed(100, 0, 0, 0, 1000));  // 100mm at 1000mm/min

    double time = PathOptimizer::estimate_time(path, 5000.0);

    // 100mm / 1000mm/min = 0.1 min = 6 seconds
    EXPECT_NEAR(time, 6.0, 0.1);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
