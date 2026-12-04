/**
 * @file test_kinematics.cpp
 * @brief Unit tests for kinematics classes
 */

#include <gtest/gtest.h>
#include "kinematics/xyza_kinematics.h"
#include "kinematics/transforms.h"

using namespace grinding;

// ============ XYZAKinematics Tests ============

TEST(XYZAKinematicsTest, DefaultConstruction) {
    XYZAKinematics kin;
    auto limits = kin.limits();

    EXPECT_EQ(limits.x_min, -150.0);
    EXPECT_EQ(limits.x_max, 150.0);
}

TEST(XYZAKinematicsTest, InverseKinematics) {
    XYZAKinematics kin;

    Eigen::Vector3d world_pos(10.0, 20.0, 30.0);
    auto machine = kin.inverse(world_pos, 45.0);

    EXPECT_DOUBLE_EQ(machine.x, 10.0);
    EXPECT_DOUBLE_EQ(machine.y, 20.0);
    EXPECT_DOUBLE_EQ(machine.z, 30.0);
    EXPECT_DOUBLE_EQ(machine.a, 45.0);
}

TEST(XYZAKinematicsTest, AngleNormalization) {
    XYZAKinematics kin;

    Eigen::Vector3d pos(0, 0, 0);

    // Negative angle should be normalized to positive
    auto machine1 = kin.inverse(pos, -45.0);
    EXPECT_GE(machine1.a, 0.0);
    EXPECT_LT(machine1.a, 360.0);

    // Angle > 360 should be normalized
    auto machine2 = kin.inverse(pos, 400.0);
    EXPECT_GE(machine2.a, 0.0);
    EXPECT_LT(machine2.a, 360.0);
}

TEST(XYZAKinematicsTest, WithinLimits) {
    XYZAKinematics kin;

    XYZAKinematics::MachinePosition valid;
    valid.x = 0; valid.y = 0; valid.z = 0; valid.a = 180;
    EXPECT_TRUE(kin.is_within_limits(valid));

    XYZAKinematics::MachinePosition invalid_x;
    invalid_x.x = 200; invalid_x.y = 0; invalid_x.z = 0; invalid_x.a = 0;
    EXPECT_FALSE(kin.is_within_limits(invalid_x));
}

// ============ Transforms Tests ============

TEST(TransformsTest, RotationZ) {
    auto R = Transforms::rotation_z(90.0);

    Eigen::Vector3d v(1, 0, 0);
    Eigen::Vector3d result = R * v;

    EXPECT_NEAR(result.x(), 0.0, 0.001);
    EXPECT_NEAR(result.y(), 1.0, 0.001);
    EXPECT_NEAR(result.z(), 0.0, 0.001);
}

TEST(TransformsTest, RotationX) {
    auto R = Transforms::rotation_x(90.0);

    Eigen::Vector3d v(0, 1, 0);
    Eigen::Vector3d result = R * v;

    EXPECT_NEAR(result.x(), 0.0, 0.001);
    EXPECT_NEAR(result.y(), 0.0, 0.001);
    EXPECT_NEAR(result.z(), 1.0, 0.001);
}

TEST(TransformsTest, HomogeneousTransform) {
    Eigen::Matrix3d R = Transforms::rotation_z(0.0);
    Eigen::Vector3d t(10, 20, 30);

    auto T = Transforms::homogeneous(R, t);

    Eigen::Vector3d p(0, 0, 0);
    auto result = Transforms::transform_point(T, p);

    EXPECT_DOUBLE_EQ(result.x(), 10.0);
    EXPECT_DOUBLE_EQ(result.y(), 20.0);
    EXPECT_DOUBLE_EQ(result.z(), 30.0);
}

TEST(TransformsTest, TransformDirection) {
    Eigen::Matrix3d R = Transforms::rotation_z(90.0);
    Eigen::Vector3d t(100, 100, 100);  // Translation should be ignored

    auto T = Transforms::homogeneous(R, t);

    Eigen::Vector3d dir(1, 0, 0);
    auto result = Transforms::transform_direction(T, dir);

    EXPECT_NEAR(result.x(), 0.0, 0.001);
    EXPECT_NEAR(result.y(), 1.0, 0.001);
    EXPECT_NEAR(result.z(), 0.0, 0.001);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
