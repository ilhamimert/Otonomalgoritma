"""Tarama önizlemesi: süre tahmini, SVG ve komut satırı."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from suyla_autonomy.config import MissionConfig
from suyla_autonomy.planner import plan_scan
from suyla_autonomy.preview import estimate_duration_s, main
from suyla_autonomy.scan_file import load_scan

ROOT = Path(__file__).parents[1]
EXAMPLE = ROOT / "gorevler" / "ornek-alan.yaml"
SVG = "{http://www.w3.org/2000/svg}"


def run(mission: Path, output: Path) -> int:
    return main([str(mission), "--config", str(ROOT / "config.yaml"), "--cikti", str(output)])


def test_duration_is_path_over_speed_plus_overhead() -> None:
    plan = plan_scan(load_scan(EXAMPLE))

    assert estimate_duration_s(plan, MissionConfig(scan_speed_m_s=4.5)) == pytest.approx(
        plan.length_m / 4.5 + 45
    )


def test_preview_writes_a_readable_picture(tmp_path: Path) -> None:
    output = tmp_path / "alt" / "resim.svg"

    assert run(EXAMPLE, output) == 0

    root = ET.parse(output).getroot()
    words = " ".join(t.text or "" for t in root.iter(f"{SVG}text"))
    assert "6 şerit" in words and "Tahmini süre" in words and "uygun" in words
    assert "VARSAYIMI" in words
    assert len(list(root.iter(f"{SVG}polygon"))) == 1


def test_area_outside_the_fence_is_drawn_but_fails(tmp_path: Path) -> None:
    mission = tmp_path / "uzak.yaml"
    mission.write_text(
        "gorus_genisligi_m: 10\nkoseler: [[60, 0], [60, 40], [100, 40], [100, 0]]\n",
        encoding="utf-8",
    )
    output = tmp_path / "uzak.svg"

    assert run(mission, output) == 2
    assert "UYGUN DEĞİL" in output.read_text(encoding="utf-8")


def test_broken_mission_file_writes_nothing(tmp_path: Path) -> None:
    output = tmp_path / "yok.svg"

    assert run(tmp_path / "yok.yaml", output) == 2
    assert not output.exists()


def test_map_area_preview_needs_the_takeoff_point(tmp_path: Path) -> None:
    task = ROOT / "gorevler" / "alanim.yaml"
    output = tmp_path / "harita.svg"
    config = ["--config", str(ROOT / "config.yaml"), "--cikti", str(output)]

    assert main([str(task), *config]) == 2 and not output.exists()
    assert main([str(task), *config, "--kalkis=-35.363261,149.165230"]) == 0
    assert "uygun" in output.read_text("utf-8")
