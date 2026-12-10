"""Competition message parsing, independent of ROS and camera drivers."""
import json
import re

from .task_core import VALID_SAMPLES


def parse_qr(text, lab=0):
    raw = str(text).strip()
    samples = ""
    try:
        value = json.loads(raw)
    except ValueError:
        value = None
    if isinstance(value, dict):
        samples = str(value.get("samples", "")).strip().upper()
        number = value.get("lab", lab)
        if type(number) is int:
            lab = number
        elif isinstance(number, str) and number in ("1", "2", "3", "4"):
            lab = int(number)
        else:
            lab = 0
    else:
        compact = re.sub(r"\s+", "", raw).upper()
        match = re.fullmatch(r"([ABC]{1,3})[-_:]?([1-4])", compact)
        if match and len(set(match[1])) == len(match[1]):
            samples, lab = "".join(sorted(match[1])), int(match[2])
        elif compact in VALID_SAMPLES:
            samples = compact
    recognized = samples in VALID_SAMPLES
    # 样本组合和化验区编号分别校验。只有两项都合法，任务节点才能派发这一单。
    return {
        "raw": raw, "samples": samples,
        "lab": lab if type(lab) is int and lab in range(1, 5) else 0,
        "valid": recognized and type(lab) is int and lab in range(1, 5),
        "interference": not recognized,
    }


def parse_lab_wait(text):
    compact = re.sub(r"\s+", "", text)
    if "空闲" in compact and not any(word in compact for word in ("不空闲", "忙碌", "繁忙")):
        return 0
    if any(word in compact for word in ("忙碌", "繁忙")):
        match = re.search(r"(?<!\d)(10|[5-9])秒", compact)
        if match:
            return int(match[1])
        for number, seconds in (("十", 10), ("九", 9), ("八", 8), ("七", 7), ("六", 6), ("五", 5)):
            if number + "秒" in compact:
                return seconds
    return None
