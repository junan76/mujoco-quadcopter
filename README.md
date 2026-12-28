# MuJoCo 无人机仿真（M4）

当前提供固定步长、无界面四旋翼动力学原型以及真值和带噪传感器悬停示例；参数是经验占位值，不代表真机。
目前支持 Linux；已在 Python 3.12、MuJoCo 4.2.0 下验证。参数来自设计文档，
不代表实测数据。电机模型的假设和局限见 `docs/notes/`。

在仓库根目录创建环境并运行：

```bash
uv sync --locked
uv run --locked dronesim --seconds 1 --throttle 0.365
uv run --locked python examples/hover.py --seconds 30
uv run --locked python examples/noisy_hover.py --seconds 30
uv run --locked python -m unittest discover -s tests -v
```

油门指定目标归一化电机转速，四个电机共用该值；程序从电机静止开始，
故即使输入理论悬停油门，启动时也会先下落。可用 `--vehicle` 和 `--scene`
指定机型目录及场景文件。可编辑安装使用仓库内的默认资源；普通安装需要
通过这两个参数指定外部资源，当前尚未提供资源的独立发布方式。

悬停示例明确使用 MuJoCo 真值调试，不能代表真实传感器条件下的控制效果；
控制器只稳定高度和姿态，没有水平位置控制。参数见 `configs/hover.yaml`。
带噪示例的传感器参数为可复现的测试占位值，并非真实硬件规格；没有磁力计时
偏航依赖陀螺仪积分，会长期漂移。见 `docs/notes/m3-sensors.md`。

C++ 控制示例需要 Linux C++17 编译器和可选的 pybind11 依赖：

```bash
uv sync --locked --extra cpp
uv run --locked --extra cpp python tools/build_cpp.py
uv run --locked --extra cpp python examples/cpp_hover.py --seconds 30
uv run --locked --extra cpp python -m unittest discover -s tests -v
```

生成的扩展位于 `build/`，不随 Python 包自动安装。纯 C++ 控制器和混控可直接
使用 `cpp/include/` 接口；示例的 C++ 控制链输入估计状态，输出四路电机转速。

手飞功能正在开发中，尚未通过完整的真实遥控器手飞验收。Linux 遥控器的
四个摇杆通道需暴露为 evdev 绝对轴；解锁和模式开关可为轴或按键。使用独立
交互程序识别并保存绑定，按提示保持指定位置并按回车：

```bash
uv sync --locked --extra input
uv run --locked --extra input python tools/calibrate_rc.py --list
uv run --locked --extra input python tools/calibrate_rc.py /dev/input/eventN configs/rc_custom.yaml
uv run --locked --extra input python tools/calibrate_rc.py --check /dev/input/eventN configs/rc_custom.yaml
uv run --locked --extra input python examples/manual_flight.py --device /dev/input/eventN --mapping configs/rc_custom.yaml
```

启动后先关闭解锁开关、将油门降至最低，再打开开关解锁；`R` 键复位，
`V` 键在跟随和机头视角之间切换，也可用 `--camera fpv` 从机头视角启动。
`--check` 可实时检查绑定，按 Ctrl+C 退出。标定结果可重复使用，程序不会覆盖已有文件；更换设备或发射机通道配置后需
重新标定。手飞默认使用低动力入门机型；设备路径可选择 `/dev/input/by-id/`
下的稳定链接。设备访问可能需要系统授予相应权限。当前已知限制见
`docs/notes/m5-progress.md`。

手飞默认无风；可在 `configs/manual.yaml` 修改世界系恒定风速。机身阻力
使用机型 YAML 中的占位参数，其适用范围见 `docs/notes/aerodynamics.md`。
