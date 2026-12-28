#include "dronesim_control.hpp"

#include <algorithm>
#include <cmath>

namespace dronesim {
namespace {
float clip(float value, float low, float high) {
    return std::max(low, std::min(high, value));
}
bool solve(float a[4][5], float out[4]) {
    for (int i = 0; i < 4; ++i) {
        int pivot = i;
        for (int j = i + 1; j < 4; ++j)
            if (std::abs(a[j][i]) > std::abs(a[pivot][i])) pivot = j;
        if (std::abs(a[pivot][i]) < 1e-7f) return false;
        for (int k = i; k < 5; ++k) std::swap(a[i][k], a[pivot][k]);
        float divisor = a[i][i];
        for (int k = i; k < 5; ++k) a[i][k] /= divisor;
        for (int j = 0; j < 4; ++j) if (j != i) {
            float scale = a[j][i];
            for (int k = i; k < 5; ++k) a[j][k] -= scale * a[i][k];
        }
    }
    for (int i = 0; i < 4; ++i) out[i] = a[i][4];
    return true;
}
}

bool hover_control(const State& s, const Target& t, const HoverConfig& c,
                   const Layout& layout, float output[4]) {
    if (!t.armed) {
        for (int i = 0; i < 4; ++i) output[i] = 0;
        return true;
    }
    for (float value : s.attitude) if (!std::isfinite(value)) return false;
    for (float value : s.angular_velocity) if (!std::isfinite(value)) return false;
    if (!std::isfinite(s.altitude) || !std::isfinite(s.vertical_velocity) ||
        !std::isfinite(t.altitude) || !std::isfinite(t.roll) || !std::isfinite(t.pitch) ||
        !std::isfinite(t.yaw) || !std::isfinite(c.hover_thrust) || !std::isfinite(c.altitude_p) ||
        !std::isfinite(c.altitude_d) || !std::isfinite(c.min_vertical_component) ||
        c.min_vertical_component <= 0) return false;
    for (int i=0; i<3; ++i)
        if (!std::isfinite(c.attitude_p[i]) || !std::isfinite(c.rate_d[i])) return false;
    for (int i=0; i<4; ++i) {
        if (layout.reaction_sign[i] != 1 && layout.reaction_sign[i] != -1) return false;
        for (float value : layout.position[i]) if (!std::isfinite(value)) return false;
    }
    // w,x,y,z；机体到世界旋转，右手正方向。
    float w=s.attitude[0], x=s.attitude[1], y=s.attitude[2], z=s.attitude[3];
    float roll = std::atan2(2*(w*x+y*z), 1-2*(x*x+y*y));
    float pitch = std::asin(clip(2*(w*y-z*x), -1, 1));
    float yaw = std::atan2(2*(w*z+x*y), 1-2*(y*y+z*z));
    constexpr float pi = 3.14159265358979323846f;
    float yaw_error = std::fmod(t.yaw-yaw+pi, 2*pi);
    if (yaw_error < 0) yaw_error += 2*pi;
    yaw_error -= pi;
    float tilt = std::max(std::cos(roll)*std::cos(pitch), c.min_vertical_component);
    float command[4] = {
        clip((c.hover_thrust + c.altitude_p*(t.altitude-s.altitude)
              - c.altitude_d*s.vertical_velocity)/tilt, 0, 1),
        clip(c.attitude_p[0]*(t.roll-roll)-c.rate_d[0]*s.angular_velocity[0], -1, 1),
        clip(c.attitude_p[1]*(t.pitch-pitch)-c.rate_d[1]*s.angular_velocity[1], -1, 1),
        clip(c.attitude_p[2]*yaw_error-c.rate_d[2]*s.angular_velocity[2], -1, 1),
    };
    float max_y = 0, max_x = 0;
    for (int i=0; i<4; ++i) {
        max_y = std::max(max_y, std::abs(layout.position[i][1]));
        max_x = std::max(max_x, std::abs(layout.position[i][0]));
    }
    if (max_x <= 0 || max_y <= 0) return false;
    float matrix[4][5] = {};
    for (int i=0; i<4; ++i) {
        matrix[0][i] = 1;
        matrix[1][i] = layout.position[i][1]/max_y;
        matrix[2][i] = -layout.position[i][0]/max_x;
        matrix[3][i] = layout.reaction_sign[i];
        matrix[i][4] = 4*command[i];
    }
    float forces[4];
    if (!solve(matrix, forces)) return false;
    for (int i=0; i<4; ++i) {
        if (!std::isfinite(forces[i])) return false;
        output[i] = std::sqrt(clip(forces[i], 0, 1));
    }
    return true;
}
}
