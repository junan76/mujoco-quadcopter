"""根据遥控器的静态快照识别通道，不依赖 evdev 或交互界面。"""


def detect_axis(before, after, ranges, used):
    candidates = []
    for code, (low, high) in ranges.items():
        if code not in used and high > low:
            change = abs(after[code] - before[code]) / (high - low)
            if change >= 0.2:
                candidates.append((code, change))
    if len(candidates) != 1:
        raise ValueError("未识别到唯一的轴；请只操作指定通道并保持在指定位置")
    return candidates[0][0]


def bipolar_mapping(code, center, negative, positive, axis_range):
    low, high = sorted((negative, positive))
    if not low < center < high or min(center-low, high-center) < (axis_range[1]-axis_range[0])*0.15:
        raise ValueError("轴的中点或端点无效，请重新标定并推到两端")
    return {"code": code, "min": low, "center": center, "max": high, "reverse": positive < negative}


def unipolar_mapping(code, off, on, axis_range):
    low, high = sorted((off, on))
    if high - low < (axis_range[1] - axis_range[0]) * 0.2:
        raise ValueError("轴变化范围过小，请重新标定")
    return {"code": code, "min": low, "center": (low + high) / 2, "max": high, "reverse": on < off}


def switch_mapping(before_axes, after_axes, before_keys, after_keys, ranges, used_axes, used_keys):
    axes = [code for code, (low, high) in ranges.items() if code not in used_axes and high > low
            and abs(after_axes[code] - before_axes[code]) >= (high - low) * 0.2]
    keys = (before_keys ^ after_keys) - used_keys
    if len(axes) == 1:
        code = axes[0]
        return unipolar_mapping(code, before_axes[code], after_axes[code], ranges[code])
    if not axes and len(keys) == 1:
        code = next(iter(keys))
        return {"type": "key", "code": code, "active_value": int(code in after_keys)}
    raise ValueError("未识别到唯一的开关；请保持其他通道不动后重试")
