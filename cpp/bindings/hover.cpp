#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>

#include "dronesim_control.hpp"

namespace py = pybind11;

class HoverBinding {
    dronesim::HoverConfig config_{};
    dronesim::Layout layout_{};
public:
    HoverBinding(py::dict cfg, std::array<std::array<float, 3>, 4> positions,
                 std::array<float, 4> signs) {
        config_.hover_thrust = cfg["hover_thrust"].cast<float>();
        config_.altitude_p = cfg["altitude_p"].cast<float>();
        config_.altitude_d = cfg["altitude_d"].cast<float>();
        config_.min_vertical_component = cfg["min_vertical_component"].cast<float>();
        auto p = cfg["attitude_p"].cast<std::array<float, 3>>();
        auto d = cfg["rate_d"].cast<std::array<float, 3>>();
        for (int i=0; i<3; ++i) { config_.attitude_p[i] = p[i]; config_.rate_d[i] = d[i]; }
        for (int i=0; i<4; ++i) {
            for (int j=0; j<3; ++j) layout_.position[i][j] = positions[i][j];
            layout_.reaction_sign[i] = signs[i];
        }
    }
    std::array<float, 4> update(py::object state, py::object target) const {
        dronesim::State s{};
        dronesim::Target t{};
        auto q = state.attr("attitude").cast<std::array<float, 4>>();
        auto rate = state.attr("angular_velocity").cast<std::array<float, 3>>();
        for (int i=0; i<4; ++i) s.attitude[i] = q[i];
        for (int i=0; i<3; ++i) s.angular_velocity[i] = rate[i];
        s.altitude = state.attr("altitude").cast<float>();
        s.vertical_velocity = state.attr("vertical_velocity").cast<float>();
        t.altitude = target.attr("altitude").cast<float>();
        t.roll = target.attr("roll").cast<float>();
        t.pitch = target.attr("pitch").cast<float>();
        t.yaw = target.attr("yaw").cast<float>();
        t.armed = target.attr("armed").cast<bool>();
        std::array<float, 4> result{};
        if (!dronesim::hover_control(s, t, config_, layout_, result.data()))
            throw py::value_error("无效的控制输入或电机布局");
        return result;
    }
};

PYBIND11_MODULE(cpp_control, module) {
    py::class_<HoverBinding>(module, "HoverController")
        .def(py::init<py::dict, std::array<std::array<float, 3>, 4>, std::array<float, 4>>())
        .def("update", &HoverBinding::update);
}
