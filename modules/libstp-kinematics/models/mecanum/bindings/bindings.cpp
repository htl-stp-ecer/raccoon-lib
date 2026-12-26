#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <memory>

#include "kinematics/mecanum/mecanum.hpp"
#include "foundation/types.hpp"
#include "hal/Motor.hpp"

namespace py = pybind11;

PYBIND11_MODULE(kinematics_mecanum, m)
{
    m.doc() = "Python bindings for libstp-kinematics_mecanum";

    // Ensure dependent base/types are registered before referencing them
    py::module_::import("raccoon.kinematics");
    py::module_::import("raccoon.hal");
    py::module_::import("raccoon.foundation");

    py::class_<libstp::kinematics::mecanum::MecanumKinematics, libstp::kinematics::IKinematics,
                std::shared_ptr<libstp::kinematics::mecanum::MecanumKinematics>>(m, "MecanumKinematics")
        // Keep motor wrappers alive for at least as long as the kinematics object.
        .def(py::init<libstp::hal::motor::Motor*,
                      libstp::hal::motor::Motor*,
                      libstp::hal::motor::Motor*,
                      libstp::hal::motor::Motor*,
                      double, double, double,
                      libstp::foundation::VelocityCommandGain>(),
             py::arg("front_left_motor"),
             py::arg("front_right_motor"),
             py::arg("back_left_motor"),
             py::arg("back_right_motor"),
             py::arg("wheelbase"),
             py::arg("track_width"),
             py::arg("wheel_radius"),
             py::arg("velocity_command_gain") = libstp::foundation::VelocityCommandGain{},
             py::keep_alive<1, 2>(), py::keep_alive<1, 3>(),
             py::keep_alive<1, 4>(), py::keep_alive<1, 5>())
        .def("wheel_count", &libstp::kinematics::mecanum::MecanumKinematics::wheelCount)
        .def("apply_command", &libstp::kinematics::mecanum::MecanumKinematics::applyCommand,
             py::arg("cmd"), py::arg("dt"))
        .def("estimate_state", &libstp::kinematics::mecanum::MecanumKinematics::estimateState)
        .def("hard_stop", &libstp::kinematics::mecanum::MecanumKinematics::hardStop)
        .def("reset_encoders", &libstp::kinematics::mecanum::MecanumKinematics::resetEncoders,
             "Reset encoder tracking to prevent stale deltas after odometry reset")
        .def("supports_lateral_motion", &libstp::kinematics::mecanum::MecanumKinematics::supportsLateralMotion,
             "Returns True since mecanum drives can strafe")
        .def("get_wheel_radius", &libstp::kinematics::mecanum::MecanumKinematics::getWheelRadius,
             "Get the wheel radius in meters")
        .def("set_max_wheel_speed", &libstp::kinematics::mecanum::MecanumKinematics::setMaxWheelSpeed,
             py::arg("max_wheel_speed"),
             "Set max wheel speed (rad/s) for desaturation. 0 = disabled.")
        .def("get_max_wheel_speed", &libstp::kinematics::mecanum::MecanumKinematics::getMaxWheelSpeed,
             "Get the max wheel speed limit (rad/s). 0 = disabled.")
        .def("set_velocity_command_gains",
             &libstp::kinematics::mecanum::MecanumKinematics::setVelocityCommandGains,
             py::arg("gx"), py::arg("gy"), py::arg("gw"),
             "Set the per-axis velocity-command gain [vx, vy, wz] folded into the "
             "STM32 forward kinematics (drivetrain-efficiency compensation).")
        .def("get_velocity_command_gains",
             &libstp::kinematics::mecanum::MecanumKinematics::getVelocityCommandGains,
             "Get the per-axis velocity-command gain [vx, vy, wz].")
        .def("apply_power_command", &libstp::kinematics::mecanum::MecanumKinematics::applyPowerCommand,
             py::arg("direction"), py::arg("power_percent"),
             "Command motors at raw open-loop power using kinematics for direction")
        .def_property_readonly("motors", &libstp::kinematics::mecanum::MecanumKinematics::getMotors,
             "List of motors managed by this kinematics model");
}
