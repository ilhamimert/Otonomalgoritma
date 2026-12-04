"""Tarama görev dosyası: geçerli dosya okunur, hatalılar açık mesajla reddedilir."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from suyla_autonomy.scan_file import ScanFileError, load_scan, parse_scan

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
