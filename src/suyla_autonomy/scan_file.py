"""Tarama görev dosyası (YAML): okunur ve açılışta doğrulanır.

Köşeler iki biçimde verilir: `koseler` (kalkış noktasına göre `[kuzey, doğu]` metre) ya da
`cokgen` (Mission Planner'da çizilip kaydedilen `.poly` dosyası, enlem-boylam). İkincisinde metreye
çevirme **kalkış noktası bilinince** yapılır: haritada çizilen yer taranır. İlk sürüm yalnız
**dışbükey** alanı kabul eder: girintili alanda şeritler arası geçiş alanın dışına taşabilir. Uçuş
sınırı ve irtifa tavanı burada değil, rota üretildikten sonra `mission.check_plan` ile denetlenir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from suyla_autonomy.mission import EARTH_RADIUS_M

DEFAULT_ALTITUDE_M = 10.0
DEFAULT_OVERLAP = 0.2
# Aracın yoldan sapmasına karşı pay; simülatörde şeritlerde ~1 m sapma ölçüldü (04.12).
DEFAULT_EDGE_MARGIN_M = 1.5
MAX_OVERLAP = 0.9  # üstünde şerit sayısı anlamsız büyür
MIN_VIEW_WIDTH_M = 1.0
MIN_EDGE_M = 0.5  # bundan yakın köşeler yinelenmiş sayılır
MIN_AREA_M2 = 1.0
TURN_TOLERANCE = 1e-9

MAX_LATITUDE, MAX_LONGITUDE = 90.0, 180.0
# Görüntü işleme modellerinin sınıf adları (suyla-vision docs/protocol.md). Yazım hatası aranan
# nesneyi sessizce hiç bulunmaz yapacağı için listede olmayan ad reddedilir.
KNOWN_CLASSES = (
    "person", "bicycle", "motorcycle", "car", "bus", "truck",
    "airplane", "drone", "helicopter", "bird",
)  # fmt: skip
DEFAULT_TARGETS = ("person",)

Point = tuple[float, float]  # (kuzey_m, doğu_m)
LatLon = tuple[float, float]  # (enlem, boylam), derece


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
    targets: tuple[str, ...] = DEFAULT_TARGETS  # tespitinde operatöre sorulacak sınıflar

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
        if not self.targets or len(set(self.targets)) != len(self.targets):
            raise ScanFileError("aranan boş olmayan ve tekrarsız bir sınıf listesi olmalı")
        unknown = [name for name in self.targets if name not in KNOWN_CLASSES]
        if unknown:
            raise ScanFileError(
                f"aranan içinde bilinmeyen sınıf: {', '.join(unknown)} "
                f"(bilinenler: {', '.join(KNOWN_CLASSES)})"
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


def to_metres(home: LatLon, point: LatLon) -> Point:
    """`home`a göre (kuzey, doğu) metre; kısa mesafe yaklaşımı (`mission.offset_position` tersi)."""
    north = math.radians(point[0] - home[0]) * EARTH_RADIUS_M
    east = math.radians(point[1] - home[1]) * EARTH_RADIUS_M * math.cos(math.radians(home[0]))
    return north, east


def check_latlon(name: str, point: LatLon) -> LatLon:
    lat, lon = point
    if not (abs(lat) <= MAX_LATITUDE and abs(lon) <= MAX_LONGITUDE):
        raise ScanFileError(f"{name}: geçersiz enlem/boylam: {lat}, {lon}")
    return point


def parse_polygon(text: str) -> tuple[LatLon, ...]:
    """Mission Planner `.poly` metni: her satırda `enlem boylam`, `#` satırları açıklama.

    Mission Planner çokgeni kapatmak için ilk köşeyi sona bir daha yazar; o satır atılır.
    """
    corners: list[LatLon] = []
    for number, line in enumerate(text.splitlines(), start=1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        parts = line.split()
        try:
            if len(parts) != 2:
                raise ValueError
            point = (float(parts[0]), float(parts[1]))
        except ValueError:
            raise ScanFileError(f"çokgen dosyası {number}. satır bozuk: {line!r}") from None
        corners.append(check_latlon(f"çokgen dosyası {number}. satır", point))
    if len(corners) > 1 and corners[0] == corners[-1]:
        corners.pop()
    if len(corners) < 3:
        raise ScanFileError("çokgen dosyasında en az 3 köşe olmalı")
    return tuple(corners)


@dataclass(frozen=True)
class ScanSource:
    """Okunmuş görev dosyası. `polygon` varsa metre köşeler ancak kalkış noktasıyla bulunur."""

    raw: dict[str, Any]
    polygon: tuple[LatLon, ...] | None = None

    @property
    def targets(self) -> tuple[str, ...]:
        """Aranan sınıflar (`load_source` okurken doğruladı)."""
        value = self.raw.get("aranan")
        return DEFAULT_TARGETS if value is None else tuple(value)

    def area(self, home: LatLon | None = None) -> ScanArea:
        if self.polygon is None:
            return parse_scan(self.raw)
        if home is None:
            raise ScanFileError("haritadan çizilen alan için kalkış noktası gerekli")
        check_latlon("kalkış noktası", home)
        corners = [list(to_metres(home, corner)) for corner in self.polygon]
        return parse_scan({**self.raw, "koseler": corners})


def load_source(path: Path) -> ScanSource:
    """UTF-8 YAML görev dosyasını (ve gösterdiği çokgen dosyasını) okur ve doğrular.

    Raises:
        ScanFileError: Dosya okunamadı, YAML bozuk ya da değerler geçersiz.
    """
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise ScanFileError(f"görev dosyası okunamadı: {path} ({exc})") from exc
    if not isinstance(raw, dict) or "cokgen" not in raw:
        parse_scan(raw)
        return ScanSource(raw)
    name = raw.pop("cokgen")
    if "koseler" in raw:
        raise ScanFileError("koseler ve cokgen birlikte yazılamaz")
    if not isinstance(name, str) or not name.strip():
        raise ScanFileError(f"cokgen bir dosya adı olmalı: {name!r}")
    polygon_path = path.parent / name  # görev dosyasının klasörüne göre
    try:
        text = polygon_path.read_text(encoding="utf-8-sig")
    except (OSError, UnicodeDecodeError) as exc:
        raise ScanFileError(f"çokgen dosyası okunamadı: {polygon_path} ({exc})") from exc
    source = ScanSource(raw, parse_polygon(text))
    source.area(source.polygon[0] if source.polygon else None)  # ayarlar ve biçim şimdi denetlenir
    return source


def parse_scan(raw: Any) -> ScanArea:
    """Ayrıştırılmış YAML verisinden doğrulanmış `ScanArea` üretir."""
    if not isinstance(raw, dict):
        raise ScanFileError("görev dosyasının kökü anahtar-değer listesi olmalı")
    known = {
        "irtifa_m", "gorus_genisligi_m", "ortusme", "aci_derece", "sapma_payi_m", "koseler",
        "aranan",
    }  # fmt: skip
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
    targets = raw.get("aranan")
    if targets is not None and (
        not isinstance(targets, list) or not all(isinstance(t, str) for t in targets)
    ):
        raise ScanFileError(f"aranan sınıf adlarından oluşan bir liste olmalı: {targets!r}")
    return ScanArea(
        corners=tuple((_number("koseler", n), _number("koseler", e)) for n, e in corners),
        view_width_m=_number("gorus_genisligi_m", raw["gorus_genisligi_m"]),
        altitude_m=DEFAULT_ALTITUDE_M if altitude is None else _number("irtifa_m", altitude),
        overlap=DEFAULT_OVERLAP if overlap is None else _number("ortusme", overlap),
        angle_deg=None if angle is None else _number("aci_derece", angle),
        edge_margin_m=(
            DEFAULT_EDGE_MARGIN_M if margin is None else _number("sapma_payi_m", margin)
        ),
        targets=DEFAULT_TARGETS if targets is None else tuple(targets),
    )


def load_scan(path: Path, home: LatLon | None = None) -> ScanArea:
    """Görev dosyasını okur; haritadan çizilen alanda `home` (kalkış noktası) gerekir.

    Raises:
        ScanFileError: Dosya okunamadı, değerler geçersiz ya da kalkış noktası verilmedi.
    """
    return load_source(path).area(home)
