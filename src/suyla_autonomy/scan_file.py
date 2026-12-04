"""Tarama görev dosyası (YAML): okunur ve açılışta doğrulanır.

Köşeler kalkış noktasına göre `[kuzey, doğu]` metredir. İlk sürüm yalnız **dışbükey** alanı kabul
eder: girintili alanda şeritler arası geçiş alanın dışına taşabilir. Uçuş sınırı ve irtifa tavanı
burada değil, rota üretildikten sonra `mission.check_plan` ile denetlenir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

DEFAULT_ALTITUDE_M = 10.0
DEFAULT_OVERLAP = 0.2
# Aracın yoldan sapmasına karşı pay; simülatörde şeritlerde ~1 m sapma ölçüldü (04.12).
DEFAULT_EDGE_MARGIN_M = 1.5
MAX_OVERLAP = 0.9  # üstünde şerit sayısı anlamsız büyür
MIN_VIEW_WIDTH_M = 1.0
MIN_EDGE_M = 0.5  # bundan yakın köşeler yinelenmiş sayılır
MIN_AREA_M2 = 1.0
TURN_TOLERANCE = 1e-9

Point = tuple[float, float]  # (kuzey_m, doğu_m)


class ScanFileError(ValueError):
    """Görev dosyası okunamadı ya da geçersiz."""


@dataclass(frozen=True)
class ScanArea:
    corners: tuple[Point, ...]
    view_width_m: float  # kameranın yerde gördüğü şerit genişliği
    altitude_m: float = DEFAULT_ALTITUDE_M
    overlap: float = DEFAULT_OVERLAP  # komşu şeritlerin en az üst üste binme oranı
    angle_deg: float | None = None  # şerit yönü (kuzeyden saat yönünde); None: otomatik
    edge_margin_m: float = DEFAULT_EDGE_MARGIN_M  # araç bu kadar saparsa da alan görülür

    def __post_init__(self) -> None:
        if not (math.isfinite(self.view_width_m) and self.view_width_m >= MIN_VIEW_WIDTH_M):
            raise ScanFileError(f"gorus_genisligi_m en az {MIN_VIEW_WIDTH_M:g} olmalı")
        if not (math.isfinite(self.altitude_m) and self.altitude_m > 0):
            raise ScanFileError("irtifa_m sıfırdan büyük olmalı")
        if not 0 <= self.overlap <= MAX_OVERLAP:
            raise ScanFileError(f"ortusme 0 ile {MAX_OVERLAP:g} arasında olmalı")
        if self.angle_deg is not None and not math.isfinite(self.angle_deg):
            raise ScanFileError("aci_derece sonlu bir sayı olmalı")
        margin = self.edge_margin_m
        if not (math.isfinite(margin) and margin >= 0):
            raise ScanFileError("sapma_payi_m sıfır ya da büyük olmalı")
        if self.view_width_m - 2 * margin < MIN_VIEW_WIDTH_M:
            raise ScanFileError(
                f"sapma_payi_m ({margin:g}) görüş genişliğine göre çok büyük: gorus_genisligi_m "
                f"- 2 x sapma_payi_m en az {MIN_VIEW_WIDTH_M:g} olmalı"
            )
        _check_convex(self.corners)


def _check_convex(corners: tuple[Point, ...]) -> None:
    """Köşeler sırayla verilmiş, kendini kesmeyen, dışbükey bir çokgen olmalı."""
    if len(corners) < 3:
        raise ScanFileError("koseler en az 3 köşe içermeli")
    if not all(math.isfinite(value) for corner in corners for value in corner):
        raise ScanFileError("koseler sonlu sayılar olmalı")
    edges = []
    for i, (north, east) in enumerate(corners):
        next_north, next_east = corners[(i + 1) % len(corners)]
        edge = (next_north - north, next_east - east)
        if math.hypot(*edge) < MIN_EDGE_M:
            raise ScanFileError(f"{i + 1}. köşe bir sonrakiyle neredeyse aynı yerde")
        edges.append(edge)
    turns = []
    for i, first in enumerate(edges):
        second = edges[(i + 1) % len(edges)]
        cross = first[0] * second[1] - first[1] * second[0]
        dot = first[0] * second[0] + first[1] * second[1]
        turns.append(math.atan2(cross, dot))
    one_way = all(t >= -TURN_TOLERANCE for t in turns) or all(t <= TURN_TOLERANCE for t in turns)
    # Tek yöne dönen ama toplamı bir tam turu aşan yol yıldız gibi kendini keser.
    if not one_way or not math.isclose(abs(sum(turns)), math.tau, abs_tol=1e-6):
        raise ScanFileError(
            "alan dışbükey olmalı (girinti ve kesişen kenar yok); köşeleri sırayla yazın"
        )
    doubled = sum(
        a[0] * b[1] - b[0] * a[1] for a, b in zip(corners, corners[1:] + corners[:1], strict=True)
    )
    if abs(doubled) / 2 < MIN_AREA_M2:
        raise ScanFileError("alan çok küçük ya da köşeler aynı doğru üzerinde")


def _number(name: str, value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ScanFileError(f"{name} sayı olmalı: {value!r}")
    return float(value)


def parse_scan(raw: Any) -> ScanArea:
    """Ayrıştırılmış YAML verisinden doğrulanmış `ScanArea` üretir."""
    if not isinstance(raw, dict):
        raise ScanFileError("görev dosyasının kökü anahtar-değer listesi olmalı")
    known = {"irtifa_m", "gorus_genisligi_m", "ortusme", "aci_derece", "sapma_payi_m", "koseler"}
    unknown = sorted(str(key) for key in set(raw) - known)
    if unknown:
        raise ScanFileError(f"bilinmeyen anahtar(lar): {', '.join(unknown)}")
    for required in ("gorus_genisligi_m", "koseler"):
        if raw.get(required) is None:
            raise ScanFileError(f"{required} yazılmalı")
    corners = raw["koseler"]
    if not isinstance(corners, list) or not all(
        isinstance(c, list) and len(c) == 2 for c in corners
    ):
        raise ScanFileError("koseler [kuzey, doğu] çiftlerinden oluşan bir liste olmalı")
    altitude = raw.get("irtifa_m")
    overlap = raw.get("ortusme")
    angle = raw.get("aci_derece")
    margin = raw.get("sapma_payi_m")
    return ScanArea(
        corners=tuple((_number("koseler", n), _number("koseler", e)) for n, e in corners),
        view_width_m=_number("gorus_genisligi_m", raw["gorus_genisligi_m"]),
        altitude_m=DEFAULT_ALTITUDE_M if altitude is None else _number("irtifa_m", altitude),
        overlap=DEFAULT_OVERLAP if overlap is None else _number("ortusme", overlap),
        angle_deg=None if angle is None else _number("aci_derece", angle),
        edge_margin_m=(
            DEFAULT_EDGE_MARGIN_M if margin is None else _number("sapma_payi_m", margin)
        ),
    )


def load_scan(path: Path) -> ScanArea:
    """UTF-8 YAML görev dosyasını okur.

    Raises:
        ScanFileError: Dosya okunamadı, YAML bozuk ya da değerler geçersiz.
    """
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise ScanFileError(f"görev dosyası okunamadı: {path} ({exc})") from exc
    return parse_scan(raw)
