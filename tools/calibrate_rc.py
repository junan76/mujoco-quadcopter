"""独立交互程序：自动识别遥控器输入、标定并保存功能绑定。"""

import argparse
from contextlib import closing
from pathlib import Path
import time

from evdev import InputDevice, ecodes, list_devices
import yaml

from dronesim.input.calibration import bipolar_mapping, detect_axis, switch_mapping, unipolar_mapping


def list_controllers():
    for path in list_devices():
        try:
            with closing(InputDevice(path)) as device:
                axes = device.capabilities().get(ecodes.EV_ABS, [])
                if axes:
                    print(f"{path}: {device.name}（{len(axes)} 个绝对轴）")
        except OSError:
            continue


def main():
    parser = argparse.ArgumentParser(description="识别遥控器通道并保存功能绑定")
    parser.add_argument("device", nargs="?", help="遥控器设备路径，例如 /dev/input/event17")
    parser.add_argument("output", nargs="?", help="保存的 YAML 路径；不会覆盖已有文件")
    parser.add_argument("--list", action="store_true", help="列出可访问且具有绝对轴的输入设备")
    parser.add_argument("--check", action="store_true", help="实时检查已有绑定；按 Ctrl+C 退出")
    args = parser.parse_args()
    if args.list:
        list_controllers()
        return
    if not args.device or not args.output:
        parser.error("请提供设备路径和输出路径，或使用 --list")
    if args.check:
        from dronesim.input.evdev_input import EvdevInput
        with Path(args.output).open(encoding="utf-8") as file:
            mapping = yaml.safe_load(file)
        source = EvdevInput(args.device, mapping)
        print("检查通道，按 Ctrl+C 退出；此模式不改变文件。")
        try:
            while True:
                command = source.read()
                print(f"\r横滚 {command.roll:+.2f} 俯仰 {command.pitch:+.2f} "
                      f"偏航 {command.yaw:+.2f} 油门 {command.throttle:.2f} "
                      f"解锁 {'开' if command.arm else '关'} "
                      f"模式 {'自稳' if command.stabilize else '角速度'}   ", end="", flush=True)
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n检查结束。")
        finally:
            source.close()
        return
    if Path(args.output).exists():
        parser.error("输出文件已存在，请选择其他文件名")

    with closing(InputDevice(args.device)) as device:
        capabilities = device.capabilities(absinfo=True)
        ranges = {code: (info.min, info.max) for code, info in capabilities.get(ecodes.EV_ABS, [])}
        if not ranges:
            raise SystemExit("设备没有可用的绝对轴")
        has_keys = bool(capabilities.get(ecodes.EV_KEY))

        def snapshot():
            axes = {code: device.absinfo(code).value for code in ranges}
            keys = set(device.active_keys()) if has_keys else set()
            return axes, keys

        print(f"设备: {device.name} ({device.path})")
        print("按提示把指定控件保持在要求的位置，再按键盘回车；其他控件尽量不动。")
        used_axes, used_keys, mapping = set(), set(), {}
        for name, label, negative, positive in (
            ("roll", "横滚", "向左", "向右"),
            ("pitch", "俯仰", "向后", "向前"),
            ("yaw", "偏航", "向右", "向左"),
        ):
            while True:
                input(f"{label}摇杆回中，按回车: ")
                center, _ = snapshot()
                input(f"{label}摇杆{negative}拨到底并保持，按回车: ")
                minus, _ = snapshot()
                try:
                    code = detect_axis(center, minus, ranges, used_axes)
                    input(f"{label}摇杆{positive}拨到底并保持，按回车: ")
                    plus, _ = snapshot()
                    mapping[name] = bipolar_mapping(code, center[code], minus[code], plus[code], ranges[code])
                except ValueError as exc:
                    print(f"{exc}，重新识别{label}。")
                    continue
                used_axes.add(code)
                print(f"{label}已绑定轴 {code}。")
                break

        while True:
            input("油门置于最低并保持，按回车: ")
            minimum, _ = snapshot()
            input("油门推到最高并保持，按回车: ")
            maximum, _ = snapshot()
            try:
                code = detect_axis(minimum, maximum, ranges, used_axes)
                mapping["throttle"] = unipolar_mapping(code, minimum[code], maximum[code], ranges[code])
            except ValueError as exc:
                print(f"{exc}，重新识别油门。")
                continue
            used_axes.add(code)
            print(f"油门已绑定轴 {code}，请把油门降至最低。")
            break

        for name, label, active in (("arm", "解锁", "开启"), ("mode", "模式", "自稳")):
            while True:
                input(f"将{label}开关置于{'关闭' if name == 'arm' else '角速度模式'}位置，按回车: ")
                before_axes, before_keys = snapshot()
                input(f"将{label}开关置于{active}位置并保持，按回车: ")
                after_axes, after_keys = snapshot()
                try:
                    config = switch_mapping(before_axes, after_axes, before_keys, after_keys,
                                            ranges, used_axes, used_keys)
                except ValueError as exc:
                    print(f"{exc}，重新识别{label}开关。")
                    continue
                mapping[name] = config
                (used_keys if config.get("type") == "key" else used_axes).add(config["code"])
                print(f"{label}已绑定{'按键' if config.get('type') == 'key' else '轴'} {config['code']}。")
                break
        print("\n识别结果：")
        print(yaml.safe_dump(mapping, allow_unicode=True, sort_keys=False))
        if input("按回车保存，输入 q 取消: ").strip().lower() == "q":
            print("已取消，未保存。")
            return
        with Path(args.output).open("x", encoding="utf-8") as output:
            yaml.safe_dump(mapping, output, allow_unicode=True, sort_keys=False)
        print(f"已保存至 {args.output}。以后可通过 --mapping {args.output} 复用。")


if __name__ == "__main__":
    try:
        main()
    except (OSError, EOFError) as exc:
        raise SystemExit(f"设备或文件访问失败: {exc}") from exc
    except KeyboardInterrupt:
        raise SystemExit("已取消，未保存。") from None
