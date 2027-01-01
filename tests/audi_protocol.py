"""Require both the historical run and the current source/protocol contract."""

import json

from lab import p0
from scripts import check_frozen_audi as audit


def verify_both(tmp_path):
    expected = audit.check_current()
    audit.check_imports(expected)
    original = json.loads(p0.LOCK.read_bytes())
    current = p0.fingerprint()
    assert current["source_sha256"] == {
        path: expected[path] for path in original["source_sha256"]
    }
    assert {k: v for k, v in current.items() if k != "source_sha256"} == {
        k: v for k, v in original.items() if k != "source_sha256"
    }
    assert set(p0.HASHES) == set(p0.MEMBERS)
    assert {k[:8] for k in p0.HASHES}.isdisjoint(k[:8] for k in p0.ARCHIVES)
    audit.run(tmp_path / "historical")
