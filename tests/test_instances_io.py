"""Tests for gcsplan.instances.io (W2-C4)."""

import json

import pytest

from gcsplan.geometry.types import Instance, Polygon
from gcsplan.instances.io import instance_bytes, load_dir, load_instance, save_instance


def toy(name="toy", **kw):
    base = dict(
        bounds=(0.0, 0.0, 10.0, 10.0),
        obstacles=(Polygon.from_list([[2, 2], [4, 2], [4, 4], [2, 4]]),
                   Polygon.from_list([[6, 6], [9, 6], [9, 7], [7, 7], [7, 9], [6, 9]])),
        start=(0.5, 0.5), goal=(9.5, 9.5), family="custom", seed=None,
        params={"a": [1, 2]}, name=name, meta={"feasible": True},
    )
    base.update(kw)
    return Instance(**base)


def test_round_trip_equality(tmp_path):
    inst = toy(start=(0.1, 1 / 3), goal=(9.123456789012345, 9.5))
    p = save_instance(inst, tmp_path / "a" / "b" / "toy.json")
    assert p.exists()
    assert load_instance(p) == inst


def test_byte_identical_for_equal_instances(tmp_path):
    a = save_instance(toy(), tmp_path / "a.json").read_bytes()
    b = save_instance(Instance.from_dict(toy().to_dict()), tmp_path / "b.json").read_bytes()
    assert a == b == instance_bytes(toy())
    # resave a loaded instance: same bytes
    c = save_instance(load_instance(tmp_path / "a.json"), tmp_path / "c.json").read_bytes()
    assert c == a


def test_file_format_is_compact_canonical(tmp_path):
    data = save_instance(toy(), tmp_path / "t.json").read_bytes()
    assert data.endswith(b"\n") and not data.endswith(b"\n\n")
    text = data.decode("utf-8")[:-1]
    assert "\n" not in text and ", " not in text and ": " not in text
    d = json.loads(text)
    assert list(d) == sorted(d)
    assert d["schema"] == 1


def test_load_dir_sorted_by_name(tmp_path):
    for name in ["c", "a", "b"]:
        save_instance(toy(name=name), tmp_path / f"{name}.json")
    (tmp_path / "notes.txt").write_text("ignore me")
    insts = load_dir(tmp_path)
    assert [i.name for i in insts] == ["a", "b", "c"]


def test_load_dir_missing(tmp_path):
    with pytest.raises(NotADirectoryError):
        load_dir(tmp_path / "nope")


def test_load_rejects_unknown_keys(tmp_path):
    d = toy().to_dict()
    d["oops"] = 1
    p = tmp_path / "bad.json"
    p.write_text(json.dumps(d))
    with pytest.raises(ValueError):
        load_instance(p)
