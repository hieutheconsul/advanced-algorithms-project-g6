"""Summary of the 30-map benchmark: committed outputs are current, failures stay visible."""

import json

from analysis import benchmark30_report as b


def test_committed_outputs_match_raw_data():
    assert b.main(["--check"]) == 0


def test_failed_runs_count_against_success_rate():
    lines = b.read_raw().decode().splitlines()
    i = next(i for i, x in enumerate(lines) if json.loads(x)["method"] == "prmstar")
    r = json.loads(lines[i])
    r.update(status="timeout", metrics=None)
    lines[i] = json.dumps(r)
    df = b.load("\n".join(lines).encode())
    s = b.summarise(df, b.per_map(df))
    row = s[(s.group == r["family"]) & (s.method == "prmstar")].iloc[0]
    assert (row.runs, row.runs_found) == (500, 499)


def test_missing_run_and_too_short_path_are_detected():
    lines = b.read_raw().decode().splitlines()
    i = next(i for i, x in enumerate(lines) if json.loads(x)["method"] == "gcs")
    r = json.loads(lines[i])
    r["metrics"]["length"] *= 0.9
    lines[i] = json.dumps(r)
    c = b.checks(b.load("\n".join(lines[:-1]).encode()))
    assert c["paths shorter than L*"] == 1
    assert c["map/method pairs with a wrong number of runs"] == 1
