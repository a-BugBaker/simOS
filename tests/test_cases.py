"""FR-11，先校验整份用例，再允许替换场景。"""

import json
from pathlib import Path

import pytest
import numpy as np

from simos.cases import parse_case, load_case

ROOT = Path(__file__).resolve().parents[1]
DEMO = ROOT / "examples/demo.json"


def test_valid_demo_and_boundaries():
    case = load_case(DEMO)
    assert [p.id for p in case.planes] == [0, 1, 2]
    np.testing.assert_allclose(case.place["R"], np.diag([1, -1, -1]), atol=1e-12)
    raw = json.loads(DEMO.read_bytes())
    raw["planes"][0].update(length=250, width=200, t=2)
    raw["planes"][1].update(length=500, width=400)
    raw["planes"][2]["t"] = 0
    assert [p.id for p in parse_case(raw).planes] == [2, 0, 1]


def test_original_invalid_sizes_report_all():
    raw = json.loads(
        (ROOT / "Task/README.md")
        .read_text(encoding="utf8")
        .split("```json")[-1]
        .split("```")[0]
    )
    with pytest.raises(ValueError) as error:
        parse_case(raw)
    for field in (
        "0.length=240",
        "0.width=160",
        "1.length=180",
        "2.length=220",
        "2.width=180",
        "250",
        "500",
        "200",
        "400",
    ):
        assert field in str(error.value)


@pytest.mark.parametrize(
    "changes",
    [
        {"length": 500.01},
        {"width": 199.99},
        {"length": 250, "width": 251},
        {"length": float("nan")},
        {"id": 1},
        {"t": -1},
        {"pos": [0, 0]},
        {"euler": [1, "a", 3]},
    ],
)
def test_bad_plane_is_rejected(changes):
    raw = json.loads(DEMO.read_bytes())
    raw["planes"][0].update(changes)
    with pytest.raises(ValueError):
        parse_case(raw)
