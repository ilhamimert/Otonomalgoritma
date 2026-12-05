"""Tarama görev dosyası: geçerli dosya okunur, hatalılar açık mesajla reddedilir."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from suyla_autonomy.mission import offset_position
from suyla_autonomy.scan_file import ScanFileError, load_scan, load_source, parse_scan
from suyla_autonomy.vehicle import Position

SQUARE = [[10, 0], [10, 20], [30, 20], [30, 0]]
EXAMPLE = Path(__file__).parents[1] / "gorevler" / "ornek-alan.yaml"


def test_example_file_is_valid() -> None:
    area = load_scan(EXAMPLE)

    assert area.altitude_m == 10 and area.view_width_m == 10 and area.angle_deg is None


def test_optional_values_have_defaults() -> None:
    area = parse_scan({"gorus_genisligi_m": 8, "koseler": SQUARE, "aci_derece": None})

    assert (area.altitude_m, area.overlap, area.angle_deg) == (10.0, 0.2, None)


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"gorus_genisligi_m": None}, "gorus_genisligi_m yazılmalı"),
        ({"koseler": None}, "koseler yazılmalı"),
        ({"hiz": 3}, "bilinmeyen anahtar"),
        ({"gorus_genisligi_m": "10"}, "sayı olmalı"),
        ({"gorus_genisligi_m": 0}, "en az"),
        ({"irtifa_m": -1}, "irtifa_m"),
        ({"ortusme": 0.95}, "ortusme"),
        ({"aci_derece": float("nan")}, "aci_derece"),
        ({"sapma_payi_m": -1}, "sapma_payi_m"),
        ({"sapma_payi_m": 4.8}, "çok büyük"),
        ({"koseler": [[0, 0], [1, 1]]}, "en az 3"),
        ({"koseler": [[0, 0, 0], [0, 10], [10, 0]]}, "çiftlerinden"),
        ({"koseler": [[0, 0], [0, 10], [0, 10], [10, 0]]}, "aynı yerde"),
        ({"koseler": [[0, 0], [0, 10], [0, 20]]}, "dışbükey|küçük"),
        # girinti
        ({"koseler": [[0, 0], [0, 20], [20, 20], [5, 10], [20, 0]]}, "dışbükey"),
        # sırasız köşeler (kenarlar kesişir)
        ({"koseler": [[0, 0], [20, 20], [0, 20], [20, 0]]}, "dışbükey"),
        # beş köşeli yıldız: hep aynı yöne döner ama iki tur atar
        ({"koseler": [[10, 0], [-8, 6], [3, -10], [3, 10], [-8, -6]]}, "dışbükey"),
    ],
)
def test_invalid_files_are_rejected(change: dict[str, Any], message: str) -> None:
    raw = {"gorus_genisligi_m": 10, "koseler": SQUARE, **change}

    with pytest.raises(ScanFileError, match=message):
        parse_scan(raw)


def test_unreadable_or_broken_file_is_reported(tmp_path: Path) -> None:
    with pytest.raises(ScanFileError, match="okunamadı"):
        load_scan(tmp_path / "yok.yaml")
    broken = tmp_path / "bozuk.yaml"
    broken.write_text("koseler: [", encoding="utf-8")
    with pytest.raises(ScanFileError, match="okunamadı"):
        load_scan(broken)
    broken.write_text("- 1", encoding="utf-8")
    with pytest.raises(ScanFileError, match="kökü"):
        load_scan(broken)


# --- haritadan çizilen alan (.poly) ----------------------------------------------------------

HOME = (-35.363261, 149.165230)
# 04.12.2026'da Mission Planner 1.3.83 ile kaydedilen gerçek dosyanın biçimi (CRLF, kapanan köşe).
SAVED = (
    "#saved by Mission Planner 1.3.83\r\n"
    "-35.3631822423221 149.165668487549\r\n"
    "-35.3627054005544 149.165593385696\r\n"
    "-35.3627513349757 149.164893329144\r\n"
    "-35.3632391131706 149.164955019951\r\n"
    "-35.3631822423221 149.165668487549\r\n"
)


def write_map_task(folder: Path, polygon: str = SAVED, extra: str = "") -> Path:
    (folder / "alan.poly").write_bytes(polygon.encode("utf-8"))
    task = folder / "alan.yaml"
    task.write_text(f"gorus_genisligi_m: 10\ncokgen: alan.poly\n{extra}", "utf-8")
    return task


def test_saved_polygon_is_converted_relative_to_the_takeoff_point(tmp_path: Path) -> None:
    source = load_source(write_map_task(tmp_path))

    assert source.polygon is not None and len(source.polygon) == 4  # kapanan köşe atıldı
    area = source.area(HOME)
    assert area.corners[0] == pytest.approx((8.76, 39.76), abs=0.05)
    assert area.corners[2] == pytest.approx((56.67, -30.54), abs=0.05)
    moved = source.area((HOME[0] + 0.0001, HOME[1]))  # ~11 m kuzeyden kalkış
    assert moved.corners[0][0] == pytest.approx(area.corners[0][0] - 11.12, abs=0.05)


def test_conversion_matches_the_target_the_mission_will_send(tmp_path: Path) -> None:
    source = load_source(write_map_task(tmp_path))
    assert source.polygon is not None
    home = Position(HOME[0], HOME[1], 0.0)

    for corner, (north, east) in zip(source.polygon, source.area(HOME).corners, strict=True):
        assert offset_position(home, north, east) == pytest.approx(corner, abs=1e-6)


def test_map_area_needs_a_takeoff_point(tmp_path: Path) -> None:
    with pytest.raises(ScanFileError, match="kalkış noktası"):
        load_scan(write_map_task(tmp_path))


@pytest.mark.parametrize(
    ("polygon", "extra", "message"),
    [
        ("1 2\n3 4\n", "", "en az 3"),
        ("1 2\n3\n4 5\n", "", "2. satır bozuk"),
        ("95 2\n3 4\n4 5\n", "", "geçersiz enlem"),
        ("a b\n3 4\n4 5\n", "", "bozuk"),
        (SAVED, "koseler: [[0, 0], [0, 9], [9, 0]]\n", "birlikte"),
        (SAVED, "sapma_payi_m: 9\n", "çok büyük"),
        # köşeler çapraz sırada
        ("0 0\n0.0002 0.0002\n0 0.0002\n0.0002 0\n", "", "dışbükey"),
    ],
)
def test_invalid_map_tasks_are_rejected(
    tmp_path: Path, polygon: str, extra: str, message: str
) -> None:
    with pytest.raises(ScanFileError, match=message):
        load_source(write_map_task(tmp_path, polygon, extra))


def test_missing_polygon_file_is_reported(tmp_path: Path) -> None:
    task = tmp_path / "alan.yaml"
    task.write_text("gorus_genisligi_m: 10\ncokgen: yok.poly\n", "utf-8")

    with pytest.raises(ScanFileError, match="çokgen dosyası okunamadı"):
        load_source(task)


def test_searched_classes_default_to_person_and_can_be_listed() -> None:
    assert parse_scan({"gorus_genisligi_m": 8, "koseler": SQUARE}).targets == ("person",)
    area = parse_scan({"gorus_genisligi_m": 8, "koseler": SQUARE, "aranan": ["car", "truck"]})
    assert area.targets == ("car", "truck")


@pytest.mark.parametrize(
    ("value", "message"),
    [
        ([], "boş olmayan"),
        (["person", "person"], "tekrarsız"),
        (["insan"], "bilinmeyen sınıf: insan"),
        ("person", "liste"),
        ([1], "liste"),
    ],
)
def test_bad_searched_classes_are_rejected(value: object, message: str) -> None:
    with pytest.raises(ScanFileError, match=message):
        parse_scan({"gorus_genisligi_m": 8, "koseler": SQUARE, "aranan": value})
