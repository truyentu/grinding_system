/**
 * @file test_geometry.cpp
 * @brief Unit tests for geometry classes
 */

#include <gtest/gtest.h>
#include "geometry/endmill.h"
#include "geometry/grinding_wheel.h"
#include "geometry/intersection.h"

using namespace grinding;

// ============ EndMill Tests ============

TEST(EndMillTest, DefaultConstruction) {
    EndMill tool;
    EXPECT_EQ(tool.diameter(), 10.0);
    EXPECT_EQ(tool.num_flutes(), 4);
}

TEST(EndMillTest, ParameterizedConstruction) {
    EndMillParams params;
    params.diameter = 12.0;
    params.num_flutes = 3;
    params.helix_angle = 35.0;

    EndMill tool(params);
    EXPECT_EQ(tool.diameter(), 12.0);
    EXPECT_EQ(tool.num_flutes(), 3);
    EXPECT_DOUBLE_EQ(tool.params().helix_angle, 35.0);
}

TEST(EndMillTest, InvalidDiameter) {
    EndMillParams params;
    params.diameter = -5.0;

    EXPECT_THROW(EndMill tool(params), std::invalid_argument);
}

TEST(EndMillTest, InvalidFlutes) {
    EndMillParams params;
    params.num_flutes = 10;

    EXPECT_THROW(EndMill tool(params), std::invalid_argument);
}

TEST(EndMillTest, FlutePosition) {
    EndMillParams params;
    params.num_flutes = 4;
    EndMill tool(params);

    EXPECT_DOUBLE_EQ(tool.flute_position(0), 0.0);
    EXPECT_DOUBLE_EQ(tool.flute_position(1), 90.0);
    EXPECT_DOUBLE_EQ(tool.flute_position(2), 180.0);
    EXPECT_DOUBLE_EQ(tool.flute_position(3), 270.0);
}

TEST(EndMillTest, FlutePositionOutOfRange) {
    EndMill tool;
    EXPECT_THROW(tool.flute_position(5), std::out_of_range);
    EXPECT_THROW(tool.flute_position(-1), std::out_of_range);
}

TEST(EndMillTest, CuttingEdgePoint) {
    EndMillParams params;
    params.diameter = 10.0;
    params.helix_angle = 30.0;
    EndMill tool(params);

    auto point = tool.cutting_edge_point(0, 0.0);

    // At z=0 and flute 0, point should be at (radius, 0, 0)
    EXPECT_NEAR(point.x(), 5.0, 0.001);
    EXPECT_NEAR(point.y(), 0.0, 0.001);
    EXPECT_NEAR(point.z(), 0.0, 0.001);
}

// ============ GrindingWheel Tests ============

TEST(GrindingWheelTest, DefaultConstruction) {
    GrindingWheel wheel;
    EXPECT_EQ(wheel.diameter(), 125.0);
    EXPECT_EQ(wheel.radius(), 62.5);
    EXPECT_EQ(wheel.width(), 15.0);
}

TEST(GrindingWheelTest, PositionForClearance) {
    WheelParams params;
    params.diameter = 100.0;
    GrindingWheel wheel(params);

    auto pos = wheel.calculate_position_for_clearance(
        5.0,    // tool radius
        10.0,   // clearance angle
        0.0,    // flute angle
        0.0     // z depth
    );

    // Position should be offset from tool edge
    EXPECT_GT(pos.x(), 5.0);  // Beyond tool radius
    EXPECT_NEAR(pos.y(), 0.0, 0.001);  // On X axis
    EXPECT_GT(pos.z(), 0.0);  // Above tool
}

// ============ Intersection Tests ============

TEST(IntersectionTest, LinePlane) {
    Eigen::Vector3d line_origin(0, 0, 10);
    Eigen::Vector3d line_direction(0, 0, -1);
    Eigen::Vector3d plane_point(0, 0, 0);
    Eigen::Vector3d plane_normal(0, 0, 1);

    auto result = Intersection::line_plane(
        line_origin, line_direction, plane_point, plane_normal);

    ASSERT_TRUE(result.has_value());
    EXPECT_NEAR(result->x(), 0.0, 0.001);
    EXPECT_NEAR(result->y(), 0.0, 0.001);
    EXPECT_NEAR(result->z(), 0.0, 0.001);
}

TEST(IntersectionTest, LinePlaneParallel) {
    Eigen::Vector3d line_origin(0, 0, 10);
    Eigen::Vector3d line_direction(1, 0, 0);  // Parallel to plane
    Eigen::Vector3d plane_point(0, 0, 0);
    Eigen::Vector3d plane_normal(0, 0, 1);

    auto result = Intersection::line_plane(
        line_origin, line_direction, plane_point, plane_normal);

    EXPECT_FALSE(result.has_value());
}

TEST(IntersectionTest, PointToLineDistance) {
    Eigen::Vector3d point(5, 5, 0);
    Eigen::Vector3d line_origin(0, 0, 0);
    Eigen::Vector3d line_direction(1, 0, 0);

    double dist = Intersection::point_to_line_distance(
        point, line_origin, line_direction);

    EXPECT_NEAR(dist, 5.0, 0.001);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
