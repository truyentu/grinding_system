/**
 * @file py_grinding.cpp
 * @brief Python bindings for grinding core library using pybind11
 */

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/eigen.h>

#include "geometry/endmill.h"
#include "geometry/grinding_wheel.h"
#include "geometry/intersection.h"
#include "kinematics/xyza_kinematics.h"
#include "kinematics/transforms.h"
#include "path/endface_path.h"
#include "path/path_optimizer.h"

namespace py = pybind11;

PYBIND11_MODULE(py_grinding, m) {
    m.doc() = "Grinding Control System - Core Library";

    // ============ Geometry Module ============

    // EndMillParams
    py::class_<grinding::EndMillParams>(m, "EndMillParams")
        .def(py::init<>())
        .def_readwrite("diameter", &grinding::EndMillParams::diameter)
        .def_readwrite("num_flutes", &grinding::EndMillParams::num_flutes)
        .def_readwrite("flute_length", &grinding::EndMillParams::flute_length)
        .def_readwrite("overall_length", &grinding::EndMillParams::overall_length)
        .def_readwrite("shank_diameter", &grinding::EndMillParams::shank_diameter)
        .def_readwrite("helix_angle", &grinding::EndMillParams::helix_angle)
        .def_readwrite("primary_clearance", &grinding::EndMillParams::primary_clearance)
        .def_readwrite("secondary_clearance", &grinding::EndMillParams::secondary_clearance)
        .def_readwrite("primary_land_width", &grinding::EndMillParams::primary_land_width)
        .def("radius", &grinding::EndMillParams::radius)
        .def("flute_spacing", &grinding::EndMillParams::flute_spacing);

    // EndMill
    py::class_<grinding::EndMill>(m, "EndMill")
        .def(py::init<>())
        .def(py::init<const grinding::EndMillParams&>())
        .def("params", &grinding::EndMill::params)
        .def("diameter", &grinding::EndMill::diameter)
        .def("num_flutes", &grinding::EndMill::num_flutes)
        .def("flute_position", &grinding::EndMill::flute_position)
        .def("cutting_edge_point", &grinding::EndMill::cutting_edge_point)
        .def("clearance_normal", &grinding::EndMill::clearance_normal)
        .def("set_measured_diameter", &grinding::EndMill::set_measured_diameter)
        .def("set_measured_length", &grinding::EndMill::set_measured_length)
        .def("set_flute_positions", &grinding::EndMill::set_flute_positions);

    // WheelParams
    py::class_<grinding::WheelParams>(m, "WheelParams")
        .def(py::init<>())
        .def_readwrite("diameter", &grinding::WheelParams::diameter)
        .def_readwrite("width", &grinding::WheelParams::width)
        .def_readwrite("spindle_speed", &grinding::WheelParams::spindle_speed)
        .def_readwrite("grit", &grinding::WheelParams::grit)
        .def("radius", &grinding::WheelParams::radius);

    // GrindingWheel
    py::class_<grinding::GrindingWheel>(m, "GrindingWheel")
        .def(py::init<>())
        .def(py::init<const grinding::WheelParams&>())
        .def("params", &grinding::GrindingWheel::params)
        .def("diameter", &grinding::GrindingWheel::diameter)
        .def("radius", &grinding::GrindingWheel::radius)
        .def("width", &grinding::GrindingWheel::width)
        .def("calculate_position_for_clearance",
             &grinding::GrindingWheel::calculate_position_for_clearance);

    // ============ Kinematics Module ============

    // MachinePosition
    py::class_<grinding::XYZAKinematics::MachinePosition>(m, "MachinePosition")
        .def(py::init<>())
        .def_readwrite("x", &grinding::XYZAKinematics::MachinePosition::x)
        .def_readwrite("y", &grinding::XYZAKinematics::MachinePosition::y)
        .def_readwrite("z", &grinding::XYZAKinematics::MachinePosition::z)
        .def_readwrite("a", &grinding::XYZAKinematics::MachinePosition::a);

    // AxisLimits
    py::class_<grinding::XYZAKinematics::AxisLimits>(m, "AxisLimits")
        .def(py::init<>())
        .def_readwrite("x_min", &grinding::XYZAKinematics::AxisLimits::x_min)
        .def_readwrite("x_max", &grinding::XYZAKinematics::AxisLimits::x_max)
        .def_readwrite("y_min", &grinding::XYZAKinematics::AxisLimits::y_min)
        .def_readwrite("y_max", &grinding::XYZAKinematics::AxisLimits::y_max)
        .def_readwrite("z_min", &grinding::XYZAKinematics::AxisLimits::z_min)
        .def_readwrite("z_max", &grinding::XYZAKinematics::AxisLimits::z_max)
        .def_readwrite("a_min", &grinding::XYZAKinematics::AxisLimits::a_min)
        .def_readwrite("a_max", &grinding::XYZAKinematics::AxisLimits::a_max);

    // XYZAKinematics
    py::class_<grinding::XYZAKinematics>(m, "XYZAKinematics")
        .def(py::init<>())
        .def(py::init<const grinding::XYZAKinematics::AxisLimits&>())
        .def("forward", &grinding::XYZAKinematics::forward)
        .def("inverse", &grinding::XYZAKinematics::inverse)
        .def("is_within_limits", &grinding::XYZAKinematics::is_within_limits)
        .def("limits", &grinding::XYZAKinematics::limits);

    // ============ Path Module ============

    // PathPoint
    py::class_<grinding::PathPoint>(m, "PathPoint")
        .def(py::init<>())
        .def_readwrite("x", &grinding::PathPoint::x)
        .def_readwrite("y", &grinding::PathPoint::y)
        .def_readwrite("z", &grinding::PathPoint::z)
        .def_readwrite("a", &grinding::PathPoint::a)
        .def_readwrite("feed_rate", &grinding::PathPoint::feed_rate)
        .def_readwrite("is_rapid", &grinding::PathPoint::is_rapid)
        .def_readwrite("comment", &grinding::PathPoint::comment)
        .def_static("rapid", &grinding::PathPoint::rapid,
                   py::arg("x"), py::arg("y"), py::arg("z"), py::arg("a"),
                   py::arg("comment") = "")
        .def_static("feed", &grinding::PathPoint::feed,
                   py::arg("x"), py::arg("y"), py::arg("z"), py::arg("a"),
                   py::arg("f"), py::arg("comment") = "");

    // EndFaceGrindingParams
    py::class_<grinding::EndFaceGrindingParams>(m, "EndFaceGrindingParams")
        .def(py::init<>())
        .def_readwrite("depth_of_cut", &grinding::EndFaceGrindingParams::depth_of_cut)
        .def_readwrite("feed_rate", &grinding::EndFaceGrindingParams::feed_rate)
        .def_readwrite("plunge_rate", &grinding::EndFaceGrindingParams::plunge_rate)
        .def_readwrite("safe_z", &grinding::EndFaceGrindingParams::safe_z)
        .def_readwrite("spark_out_passes", &grinding::EndFaceGrindingParams::spark_out_passes);

    // EndFacePath
    py::class_<grinding::EndFacePath>(m, "EndFacePath")
        .def(py::init<const grinding::EndMill&,
                     const grinding::GrindingWheel&,
                     const grinding::XYZAKinematics&>())
        .def("generate", &grinding::EndFacePath::generate)
        .def("generate_flute_path", &grinding::EndFacePath::generate_flute_path);

    // PathOptimizer
    py::class_<grinding::PathOptimizer>(m, "PathOptimizer")
        .def_static("remove_redundant_moves", &grinding::PathOptimizer::remove_redundant_moves,
                   py::arg("path"), py::arg("tolerance") = 0.001)
        .def_static("optimize_rapids", &grinding::PathOptimizer::optimize_rapids)
        .def_static("smooth_path", &grinding::PathOptimizer::smooth_path,
                   py::arg("path"), py::arg("max_deviation") = 0.01)
        .def_static("calculate_path_length", &grinding::PathOptimizer::calculate_path_length)
        .def_static("estimate_time", &grinding::PathOptimizer::estimate_time,
                   py::arg("path"), py::arg("rapid_rate") = 5000.0);
}
