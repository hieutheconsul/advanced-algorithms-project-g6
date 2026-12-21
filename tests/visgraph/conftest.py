"""Keep the L* cache of visgraph tests out of the repo's results/ folder."""

import pytest


@pytest.fixture(autouse=True)
def _isolated_oracle_cache(tmp_path_factory, monkeypatch):
    monkeypatch.setenv("GCSPLAN_ORACLE_CACHE", str(tmp_path_factory.mktemp("oracle_cache")))
