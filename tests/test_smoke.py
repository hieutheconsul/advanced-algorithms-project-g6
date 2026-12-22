"""Smoke tests: package imports, seeded RNG determinism, environment dump."""

import importlib
import json

import numpy as np
import pytest

SUBPACKAGES = (
    "geometry",
    "instances",
    "visgraph",
    "decomp",
    "gcs",
    "prm",
    "crosscheck",
    "viz",
)

REQUIRED_KEYS = {
    "timestamp",
    "os",
    "cpu",
    "python",
    "libraries",
    "cvxpy_solvers",
    "git",
    "threads",
}


def test_import_package():
    gcsplan = importlib.import_module("gcsplan")
    assert gcsplan.__version__


@pytest.mark.parametrize("name", SUBPACKAGES)
def test_import_subpackage(name):
    importlib.import_module(f"gcsplan.{name}")


def test_default_rng_determinism():
    a = np.random.default_rng(0).random(10)
    b = np.random.default_rng(0).random(10)
    c = np.random.default_rng(1).random(10)
    np.testing.assert_array_equal(a, b)
    assert not np.array_equal(a, c)


def test_collect_keys_and_json():
    from gcsplan.envinfo import collect

    info = collect()
    assert REQUIRED_KEYS <= info.keys()
    assert info["python"]["version"]
    assert info["libraries"]["numpy"] == np.__version__
    json.dumps(info)  # must be serialisable


def test_collect_stable_except_timestamp():
    from gcsplan.envinfo import collect

    a, b = collect(), collect()
    a.pop("timestamp")
    b.pop("timestamp")
    assert a == b


def test_peak_memory():
    from gcsplan.envinfo import peak_memory

    mem = peak_memory()
    assert mem is None or mem > 0
