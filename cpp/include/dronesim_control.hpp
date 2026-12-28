#pragma once

// 纯 C++ 控制接口；固定大小数组、单精度，不分配动态内存。
namespace dronesim {
struct State {
    float attitude[4]; // 机体到世界的四元数 w,x,y,z
    float angular_velocity[3]; // 机体系 rad/s
    float altitude, vertical_velocity;
};
struct Target {
    float altitude, roll, pitch, yaw; // m，rad
    bool armed;
};
struct HoverConfig {
    float hover_thrust, altitude_p, altitude_d;
    float attitude_p[3], rate_d[3], min_vertical_component;
};
struct Layout {
    float position[4][3]; // 机体系相对质心的位置，m；前、左、上
    float reaction_sign[4]; // 机体系 z 轴的反扭矩符号
};

// false 表示几何退化或非有限输入；成功时输出四路 0..1 目标转速。
bool hover_control(const State&, const Target&, const HoverConfig&, const Layout&, float output[4]);
}
