"""A2D2 loader tests use generated archives and never contact S3."""

import hashlib
import io
import json
import tarfile

import numpy as np
import pytest

from lab import a2d2_source as source

KEY = "20180810150607"
FILENAME = f"camera_lidar-{KEY}_bus_signals.tar"
MEMBER = f"camera_lidar/20180810_150607/bus/{KEY}_bus_signals.json"


def signals():
    result = {
        name: {"unit": unit, "values": [[1533906414540000, 0], [1533906414550000, 1]]}
        for name, unit in source.UNITS.items()
    }
    result["brake_pressure"]["values"][0][1] = -1.2
    result["vehicle_speed"]["values"][1] = [1533906414560000, 72.25]
    result["unused"] = {"unit": "unknown", "values": [None]}
    return result


def fixture_bytes(monkeypatch, fields, path=MEMBER):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w") as archive:
        content = json.dumps(fields).encode()
        member = tarfile.TarInfo(path)
        member.size = len(content)
        archive.addfile(member, io.BytesIO(content))
    payload = buf.getvalue()
    monkeypatch.setitem(source.ARCHIVES, KEY, hashlib.sha256(payload).hexdigest())
    return payload


@pytest.mark.parametrize("prefix", ["", "./"])
def test_allowlist_native_units_and_clocks(tmp_path, monkeypatch, prefix):
    content = fixture_bytes(monkeypatch, signals(), prefix + MEMBER)
    path = tmp_path / FILENAME
    path.write_bytes(content)
    observed = source.load_recording(tmp_path, KEY)
    assert set(observed) == set(source.UNITS) and len(observed) == 8
    assert all(a.dtype == np.float64 and a.shape == (2, 2) for a in observed.values())
    assert observed["brake_pressure"][0, 1] == -1.2
    assert observed["vehicle_speed"][1].tolist() == [1533906414560000, 72.25]
    assert list(tmp_path.iterdir()) == [path]


@pytest.mark.parametrize(
    "change,message",
    [
        ({"unit": "km/h"}, "unit"),
        ({"values": [[1, 0], [2, None]]}, "Non-finite"),
        ({"values": [[1, 0], [1, 2]]}, "increasing"),
        ({"values": [[1.5, 0], [2, 0]]}, "microseconds"),
        ({"values": [1, 2]}, "pairs"),
    ],
)
def test_invalid_signal(tmp_path, monkeypatch, change, message):
    fields = signals()
    fields["vehicle_speed"].update(change)
    (tmp_path / FILENAME).write_bytes(fixture_bytes(monkeypatch, fields))
    with pytest.raises(ValueError, match=message):
        source.load_recording(tmp_path, KEY)


def test_missing_member_or_signal(tmp_path, monkeypatch):
    fields = signals()
    del fields["acceleration_y"]
    path = tmp_path / FILENAME
    path.write_bytes(fixture_bytes(monkeypatch, fields, "other.json"))
    with pytest.raises(ValueError, match="regular file"):
        source.load_recording(tmp_path, KEY)
    path.write_bytes(fixture_bytes(monkeypatch, fields))
    with pytest.raises(ValueError, match="Missing signal acceleration_y"):
        source.load_recording(tmp_path, KEY)


def test_offline_default_and_bad_cache_never_requests_or_replaces(
    tmp_path, monkeypatch
):
    monkeypatch.setattr(
        source, "urlopen", lambda *a, **kw: pytest.fail("unexpected request")
    )
    with pytest.raises(ValueError, match="Unknown"):
        source.load_recording(tmp_path, "../invalid", download=True)
    with pytest.raises(FileNotFoundError, match="download=True"):
        source.load_recording(tmp_path, KEY)
    path = tmp_path / FILENAME
    path.write_bytes(b"existing user file")
    with pytest.raises(ValueError, match="SHA-256"):
        source.load_recording(tmp_path, KEY, download=True)
    assert path.read_bytes() == b"existing user file"


def test_only_verified_download_is_cached(tmp_path, monkeypatch):
    content = fixture_bytes(monkeypatch, signals())
    replies = iter([b"incomplete", content])

    def respond(url, timeout):
        assert url == f"{source.BASE_URL}/{FILENAME}" and timeout > 0
        return io.BytesIO(next(replies))

    monkeypatch.setattr(source, "urlopen", respond)
    cache = tmp_path / "cache"
    with pytest.raises(ValueError, match="SHA-256"):
        source.load_recording(cache, KEY, download=True)
    assert not list(cache.iterdir())
    source.load_recording(cache, KEY, download=True)
    assert (cache / FILENAME).read_bytes() == content
    source.load_recording(cache, KEY, download=True)


def test_concurrent_file_is_not_overwritten(tmp_path, monkeypatch):
    content = fixture_bytes(monkeypatch, signals())
    target = tmp_path / FILENAME

    def respond(url, timeout):
        target.write_bytes(b"concurrent file")
        return io.BytesIO(content)

    monkeypatch.setattr(source, "urlopen", respond)
    with pytest.raises(FileExistsError):
        source.load_recording(tmp_path, KEY, download=True)
    assert target.read_bytes() == b"concurrent file"
    assert list(tmp_path.iterdir()) == [target]
