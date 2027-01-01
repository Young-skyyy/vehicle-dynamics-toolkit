"""Installed replay CLI must preserve each complete paired-yaw result."""

import json
import shutil
from pathlib import Path

import pytest

from vehicle_dynamics_toolkit.cli import main


@pytest.fixture
def batch(tmp_path):
    source = Path(__file__).resolve().parents[1] / "examples"
    for stem in ("case-0", "case-1"):
        for suffix in (".csv", ".json"):
            shutil.copyfile(
                source / ("paired-yaw" + suffix), tmp_path / (stem + suffix)
            )
    manifest = tmp_path / "manifest.json"
    manifest.write_text(
        json.dumps(
            {
                "record": {
                    "windows": ["case-0", "case-1"],
                    "samples": 501,
                    "excluded": {},
                }
            }
        )
    )
    return manifest, tmp_path / "results"


def run(batch, *extra):
    manifest, out = batch
    return main(["replay", "--manifest", str(manifest), "--output", str(out), *extra])


def reject(batch, *extra):
    with pytest.raises(SystemExit) as err:
        run(batch, *extra)
    assert err.value.code != 0
    assert not (batch[1] / "complete.json").exists()


def test_batch_matches_single_and_cannot_overwrite(batch, tmp_path):
    _, out = batch
    single = tmp_path / "single.json"
    assert (
        main(
            [
                "replay",
                "--controls",
                str(tmp_path / "case-0.csv"),
                "--config",
                str(tmp_path / "case-0.json"),
                "--output",
                str(single),
            ]
        )
        == 0
    )
    assert run(batch) == 0
    assert json.loads((out / "complete.json").read_text())["windows"] == [
        "case-0",
        "case-1",
    ]
    for name in ("case-0.json", "case-1.json"):
        assert (out / name).read_bytes() == single.read_bytes()
    with pytest.raises(SystemExit):
        run(batch)
    assert (out / "case-0.json").read_bytes() == single.read_bytes()


@pytest.mark.parametrize(
    "bad",
    [
        "../case-0",
        "..\\case-0",
        "/case-0",
        "C:case-0",
        "case-0:stream",
        "case-0",
        "CASE-0",
        "missing",
    ],
)
def test_invalid_window(batch, bad):
    manifest, out = batch
    manifest.write_text(
        json.dumps({"a": {"windows": ["case-0"]}, "b": {"windows": [bad]}})
    )
    reject(batch)
    assert not out.exists()


@pytest.mark.parametrize(
    "data",
    [
        "{}",
        '{"r":{"windows":[]}}',
        '{"r":{"windows":["case-0"],"samples":501}}',
        '{"r":{"windows":["case-0"]},"r":{"windows":["case-1"]}}',
    ],
)
def test_bad_manifest(batch, data):
    batch[0].write_text(data)
    reject(batch)


def test_link_escape(batch, tmp_path):
    link = tmp_path / "case-1.csv"
    link.unlink()
    try:
        link.symlink_to(
            Path(__file__).resolve().parents[1] / "examples" / "paired-yaw.csv"
        )
    except OSError:
        pytest.skip("symlink creation unavailable")
    reject(batch)


def test_partial_failure(batch, tmp_path):
    path = tmp_path / "case-1.csv"
    path.write_text(path.read_text().replace("yaw_rate", "wrong"))
    reject(batch)
    assert (batch[1] / "case-0.json").exists()
    assert not (batch[1] / "case-1.json").exists()


def test_truncated_window(batch, tmp_path):
    (tmp_path / "case-0.csv").write_text("t,vx,steer,yaw_rate\n0,10,0,0\n0.02,10,0,0\n")
    reject(batch)


def test_conflicting_inputs(batch):
    reject(batch, "--config", "other.json")
    reject(batch, "--controls", "other.csv")


def test_resolved_escape(batch, tmp_path, monkeypatch):
    original = Path.resolve
    source = tmp_path / "case-1.csv"

    def resolve(path, *args, **kwargs):
        if path == source:
            return tmp_path.parent / source.name
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, "resolve", resolve)
    reject(batch)
    assert not batch[1].exists()
