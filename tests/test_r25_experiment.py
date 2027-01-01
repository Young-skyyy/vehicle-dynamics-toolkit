"""Regression checks for the fixed R25 protocol. No real-vehicle data."""

import json

import pytest

from vehicle_dynamics_toolkit import experiment
from vehicle_dynamics_toolkit.cli import main

CONFIG = {"schema": "r25.v1", "profiles": ["boundary"]}


@pytest.mark.parametrize(
    "patch",
    [
        {"mu": 0.5},
        {"profiles": ["boundary", "boundary"]},
        {"profiles": []},
        {"profiles": ["unknown"]},
        {"schema": "future"},
    ],
)
def test_invalid_config_never_runs(patch, tmp_path):
    with pytest.raises(ValueError):
        experiment.run_experiment(CONFIG | patch, tmp_path / "result")
    assert not (tmp_path / "result").exists()


def test_bad_input_is_machine_readable(tmp_path, capsys):
    request = tmp_path / "input.json"
    request.write_text('{"schema":"r25.v1","profiles":[],"profiles":["boundary"]}')
    assert (
        main(["experiment", "--config", str(request), "--output", str(tmp_path)]) == 2
    )
    assert "duplicate" in json.loads(capsys.readouterr().out)["error"]


def test_boundary_cli(tmp_path, capsys):
    pytest.importorskip("scipy")
    request = tmp_path / "input.json"
    request.write_text(json.dumps(CONFIG))
    out = tmp_path / "results"
    args = ["experiment", "--config", str(request), "--output", str(out)]
    assert main(args) == 0
    report = json.loads(capsys.readouterr().out)
    assert report == json.loads((out / "report.json").read_text(encoding="utf8"))
    assert report["verification_passed"]
    assert report["real_vehicle_accuracy"] == "NOT_VALIDATED"
    r = report["profiles"]["boundary"]
    assert r["observed"]["end_gap_m"] == pytest.approx(2.112838731632497, abs=1e-10)
    assert r["reference"]["end_gap_m"] == pytest.approx(1.8111203679345693, abs=1e-10)
    assert r["legacy_exceeds_limit"]
    assert r["planar"]["peak_use_pct"] == [100.0, 100.0]
    assert main(args) == 2


def test_bad_reference_fails(tmp_path, monkeypatch, capsys):
    pytest.importorskip("scipy")
    from vehicle_dynamics_toolkit.verification import r25_reference

    original = r25_reference.reference

    def shifted(new, commands):
        ref = original(new, commands)
        ref[-1, 0] += 1.0
        return ref

    monkeypatch.setattr(r25_reference, "reference", shifted)
    request = tmp_path / "input.json"
    request.write_text(json.dumps(CONFIG))
    assert (
        main(
            ["experiment", "--config", str(request), "--output", str(tmp_path / "out")]
        )
        == 1
    )
    assert not json.loads(capsys.readouterr().out)["verification_passed"]
