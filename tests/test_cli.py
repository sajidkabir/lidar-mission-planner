"""CLI checks, run in-process against the real parser."""

import json

import pytest

from lidar_mission_planner.cli import main

SPEC = {
    "name": "cli test",
    "scanner": "zenmuse-l2",
    "agl_m": 120.0,
    "speed_mps": 10.0,
    "sidelap": 0.3,
    "area_width_m": 500.0,
    "area_length_m": 300.0,
}


@pytest.fixture
def spec_file(tmp_path):
    path = tmp_path / "mission.json"
    path.write_text(json.dumps(SPEC), encoding="utf-8")
    return str(path)


def test_swath_command(capsys):
    assert main(["swath", "--agl", "120", "--fov", "70"]) == 0
    out = capsys.readouterr().out
    assert "swath width: 168.0 m" in out
    assert "slant range at swath edge: 146.5 m" in out


def test_density_command(capsys):
    assert main(["density", "--prr", "240000", "--speed", "10", "--agl", "120", "--fov", "70"]) == 0
    out = capsys.readouterr().out
    assert "aggregate density: 204.02 pts/m2" in out
    assert "best USGS 3DEP quality level (density only): QL0" in out


def test_density_command_rejects_bad_input(capsys):
    assert main(["density", "--prr", "240000", "--speed", "10", "--agl", "-5", "--fov", "70"]) == 2


def test_plan_command_text(capsys, spec_file):
    assert main(["plan", "--spec", spec_file]) == 0
    out = capsys.readouterr().out
    assert "cli test" in out
    assert "4 lines" in out
    assert "aggregate density 204.02 pts/m2" in out
    assert "best level QL0" in out


def test_plan_command_json(capsys, spec_file):
    assert main(["plan", "--spec", spec_file, "--format", "json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["n_lines"] == 4
    assert data["best_quality_level"] == "QL0"
    assert data["sorties"] == 1


def test_plan_command_missing_file(capsys):
    with pytest.raises(SystemExit) as exc:
        main(["plan", "--spec", "no-such-file.json"])
    assert exc.value.code == 2
    assert "no such file" in capsys.readouterr().err


def test_plan_command_bad_spec(capsys, tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({"scanner": "zenmuse-l2", "agl_m": -1.0}), encoding="utf-8")
    assert main(["plan", "--spec", str(bad)]) == 2


def test_plan_command_invalid_json(capsys, tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text("{not json", encoding="utf-8")
    with pytest.raises(SystemExit) as exc:
        main(["plan", "--spec", str(bad)])
    assert exc.value.code == 2


def test_scanners_command(capsys):
    assert main(["scanners"]) == 0
    out = capsys.readouterr().out
    assert "zenmuse-l2: DJI Zenmuse L2" in out
    assert "240,000 Hz" in out
    assert "zenmuse-l1: DJI Zenmuse L1" in out


def test_quality_command(capsys):
    assert main(["quality", "--density", "8"]) == 0
    out = capsys.readouterr().out
    assert "best USGS 3DEP quality level (density only): QL0" in out
    assert "QL2: meets" in out
    assert main(["quality", "--density", "0.4"]) == 0
    assert "none" in capsys.readouterr().out


def test_export_csv_to_stdout(capsys, spec_file):
    assert main(["export", "--spec", spec_file, "--format", "csv"]) == 0
    out = capsys.readouterr().out
    assert out.startswith("line,start_u_m,start_w_m,end_u_m,end_w_m,length_m")
    assert "1,0.0,84.02,300.0,84.02,300.0" in out


def test_export_geojson_to_file(capsys, spec_file, tmp_path):
    out_path = tmp_path / "lines.geojson"
    assert (
        main(
            [
                "export",
                "--spec",
                spec_file,
                "--format",
                "geojson",
                "--out",
                str(out_path),
                "--origin-lat",
                "23.81",
                "--origin-lon",
                "90.41",
            ]
        )
        == 0
    )
    data = json.loads(out_path.read_text(encoding="utf-8"))
    assert data["type"] == "FeatureCollection"
    assert len(data["features"]) == 5


def test_export_geojson_without_origin_fails(capsys, spec_file):
    assert main(["export", "--spec", spec_file, "--format", "geojson"]) == 2
    assert "origin" in capsys.readouterr().err


def test_export_mission_planner(capsys, spec_file):
    assert (
        main(
            [
                "export",
                "--spec",
                spec_file,
                "--format",
                "mission-planner",
                "--origin-lat",
                "23.81",
                "--origin-lon",
                "90.41",
            ]
        )
        == 0
    )
    data = json.loads(capsys.readouterr().out)
    assert data["name"] == "cli test"
    assert len(data["waypoints"]) == 8
    assert data["waypoints"][0]["action"] == "none"
