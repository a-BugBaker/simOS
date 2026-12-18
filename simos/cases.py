"""上位机用例解析。只返回完整、合法的新用例，不接触运行中的场景。"""

import json
from pathlib import Path
from dataclasses import dataclass
from math import isfinite

from scipy.spatial.transform import Rotation

from .kinematics import SPEC_PATH

SIZES = json.loads(SPEC_PATH.read_bytes())["plane"]


@dataclass(frozen=True)
class Plane:
    id: int | str
    t: float
    pose: dict
    length: float
    width: float


@dataclass(frozen=True)
class Case:
    id: int | str
    speed: dict
    planes: tuple[Plane, ...]
    place: dict


def _number(v):
    return type(v) in (float, int) and isfinite(v)


def _pose(obj, label):
    for field in ("pos", "euler"):
        values = obj.get(field) if isinstance(obj, dict) else None
        if (
            not isinstance(values, list)
            or len(values) != 3
            or not all(map(_number, values))
        ):
            raise ValueError(f"{label}.{field} 需要三个有限数")
    rotation = Rotation.from_euler("ZYX", obj["euler"], degrees=True)
    return {"p": list(obj["pos"]), "R": rotation.as_matrix().tolist()}


def parse_case(raw):
    if not isinstance(raw, dict) or type(raw.get("id")) not in (str, int):
        raise ValueError("用例缺少有效 id")
    speed = raw.get("speed")
    keys = ("joint", "cartesian", "angular")
    for key in keys:
        if (
            not isinstance(speed, dict)
            or not _number(speed.get(key))
            or speed[key] <= 0
        ):
            raise ValueError(f"speed.{key} 需要有限正数")
    if not isinstance(raw.get("planes"), list) or not raw["planes"]:
        raise ValueError("planes 需要非空工件数组")
    seen = set()
    planes = []
    errors = []
    for index, item in enumerate(raw["planes"]):
        if not isinstance(item, dict) or type(item.get("id")) not in (str, int):
            raise ValueError(f"planes[{index}] 缺少有效 id")
        key = item["id"]
        if key in seen:
            raise ValueError(f"工件 {key} 重复")
        seen.add(key)
        if not _number(item.get("t")) or item["t"] < 0:
            raise ValueError(f"工件 {key}.t 必须为非负秒数")
        before = len(errors)
        for field in ("length", "width"):
            lo, hi = SIZES[field + "_range"]
            v = item.get(field)
            if not _number(v) or not lo <= v <= hi:
                errors.append(f"工件 {key}.{field}={v}，允许 [{lo:g}, {hi:g}] mm")
        if len(errors) > before:
            continue
        if item["length"] < item["width"]:
            errors.append(
                f"工件 {key}.length={item['length']} 不能小于 width={item['width']}"
            )
        planes.append(
            Plane(key, item["t"], _pose(item, key), item["length"], item["width"])
        )
    if errors:
        raise ValueError("；".join(errors))
    planes.sort(key=lambda p: p.t)
    return Case(
        raw["id"],
        {k: speed[k] for k in keys},
        tuple(planes),
        _pose(raw.get("place"), "place"),
    )


def load_case(path):
    return parse_case(json.loads(Path(path).read_text(encoding="utf-8-sig")))
