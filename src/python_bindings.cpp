#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "mujoco_rl.hpp"

PYBIND11_MODULE(mujoco_rl, m) {

    pybind11::class_<Mujoco_RL>(m, "Mujoco_RL")
        .def(pybind11::init<>())
        .def("start", &Mujoco_RL::start)
        .def("frame", &Mujoco_RL::frame)
        .def("write_actuators", &Mujoco_RL::write_actuators)
        .def("read_actuators", &Mujoco_RL::read_actuators);
}