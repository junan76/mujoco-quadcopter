# MuJoCo 无人机仿真（M3）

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
