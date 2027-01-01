"""The historical checkout must never mask drift in the live delivery."""

import shutil

import pytest

from scripts import check_frozen_audi as audit


@pytest.mark.parametrize(
    "name",
    [
        "lab/p0.py",
        "lab/blind5.py",
        "lab/data/p0-lock.json",
        "lab/data/blind5-lock.json",
        audit.LOCK,
        *[
            f"{audit.PACKAGE}/{mod}.py"
            for mod in (
                "simulation",
                "vehicle",
                "lateral_dynamics",
                "planar",
                "planar_contact",
            )
        ],
    ],
)
def test_modified_input_is_rejected(tmp_path, name):
    for path in [*audit.check_current(), audit.LOCK]:
        dest = tmp_path / path
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(audit.ROOT / path, dest)
    audit.check_current(tmp_path)
    with (tmp_path / name).open("ab") as stream:
        stream.write(b" ")
    with pytest.raises(ValueError, match="Current source"):
        audit.check_current(tmp_path)


def test_historical_import_in_current_environment_is_rejected(tmp_path, monkeypatch):
    from vehicle_dynamics_toolkit import simulation

    audit.extract(tmp_path, audit.REVISION, [audit.PACKAGE])
    monkeypatch.setattr(
        simulation, "__file__", str(tmp_path / audit.PACKAGE / "simulation.py")
    )
    with pytest.raises(ValueError, match="Imported source mismatch"):
        audit.check_imports(audit.check_current())
