"""Alan tarama planlayıcısı: dışbükey alandan gidiş-geliş (biçerdöver) rotası.

Görüş modeli bilerek dardır: helikopter yerde yalnız çapı `view_width_m` olan bir daireyi görür.

- Rota, araç yoldan `edge_margin_m` kadar sapsa da alan görülsün diye dar bir genişlikle
  (`view_width_m - 2 * edge_margin_m`) planlanır.
- Şeritler eşit aralıklıdır; aralık ne `view_width_m * (1 - overlap)` ne de dar genişliği aşar.
- Şerit uçları alanın kenarındadır. Kenar şeride eğik ise uçlarda görülmeyen üçgenler kalır; o
  durumda sona bir **çevre turu** eklenir.
- Bütün noktalar alanın içinde ya da kenarındadır; alan dışbükey olduğu için aralarındaki düz
  yollar da içeride kalır. Kalkıştan ilk noktaya gidiş ve eve dönüş alanın dışından geçebilir.

Planlayıcı noktalara tam varıldığını varsayar; görevin varış yarıçapı bunu bozabilir (Aşama 5,
adım 4-5).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from suyla_autonomy.routes import Route, Waypoint
from suyla_autonomy.scan_file import MIN_EDGE_M, Point, ScanArea, ScanFileError

EPSILON_M = 1e-6


@dataclass(frozen=True)
class ScanPlan:
    points: tuple[Point, ...]  # uçuş sırasıyla (kuzey_m, doğu_m)
    altitude_m: float
    angle_deg: float  # şerit yönü, kuzeyden saat yönünde
    strip_count: int
    spacing_m: float  # komşu şeritler arası; tek şeritte 0
    perimeter_lap: bool
    length_m: float  # kalkış -> noktalar -> kalkış, yatay

    def to_route(self, name: str) -> Route:
        description = (
            f"{self.strip_count} şerit{' ve çevre turu' if self.perimeter_lap else ''}, "
            f"{self.altitude_m:g} m irtifada alan tarama"
        )
        waypoints = tuple(Waypoint(north, east, self.altitude_m) for north, east in self.points)
        return Route(name, description, waypoints, hold_s=0.0)


def longest_edge_angle(corners: tuple[Point, ...]) -> float:
    """En uzun kenarın yönü, 0 (dahil) ile 180 (hariç) derece arasında."""
    pairs = zip(corners, corners[1:] + corners[:1], strict=True)
    a, b = max(pairs, key=lambda pair: math.dist(*pair))
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 180.0


def _clip(polygon: list[Point], limit: float, keep_above: bool) -> list[Point]:
    """Dışbükey çokgeni (u, v) düzleminde `v = limit` doğrusunun bir yanına keser."""
    sign = 1.0 if keep_above else -1.0
    result: list[Point] = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1], strict=True):
        a_in = sign * (a[1] - limit) >= -EPSILON_M
        b_in = sign * (b[1] - limit) >= -EPSILON_M
        if a_in:
            result.append(a)
        if a_in != b_in and abs(b[1] - a[1]) > EPSILON_M:
            t = (limit - a[1]) / (b[1] - a[1])
            result.append((a[0] + t * (b[0] - a[0]), limit))
    return result


def _chord(polygon: list[Point], v: float) -> tuple[float, float]:
    """`v` doğrusunun çokgen içinde kalan parçasının u aralığı."""
    line = _clip(_clip(polygon, v, True), v, False)
    return min(p[0] for p in line), max(p[0] for p in line)


def _strip_centres(low: float, high: float, width: float, spacing: float) -> list[float]:
    """Görüş genişliği `width` olan, aralığı en çok `spacing` olan şeritlerin merkezleri."""
    span = high - low
    if span <= width:
        return [(low + high) / 2]
    count = math.ceil((span - width) / spacing - EPSILON_M) + 1
    step = (span - width) / (count - 1)
    return [low + width / 2 + i * step for i in range(count)]


def _path_length(points: list[Point], origin: Point = (0.0, 0.0)) -> float:
    """`origin`den noktalara, oradan kalkış noktasına (0, 0) yatay yol."""
    path = [origin, *points, (0.0, 0.0)]
    return sum(math.dist(a, b) for a, b in zip(path, path[1:], strict=False))


def _lap(corners: tuple[Point, ...], start: Point) -> list[Point]:
    """Kenar üzerindeki `start` noktasından çevreyi dolaşıp aynı noktaya döner."""

    def off_edge(i: int) -> float:
        a, b = corners[i], corners[(i + 1) % len(corners)]
        return math.dist(a, start) + math.dist(start, b) - math.dist(a, b)

    edge = min(range(len(corners)), key=off_edge)
    ordered = [corners[(edge + 1 + i) % len(corners)] for i in range(len(corners))]
    return [point for point in ordered if math.dist(point, start) > EPSILON_M] + [start]


def plan_scan(area: ScanArea, origin: Point = (0.0, 0.0)) -> ScanPlan:
    """Alanı kaplayan rotayı üretir; `origin`e (varsayılan kalkış) göre en kısa ucu seçer."""
    angle = longest_edge_angle(area.corners) if area.angle_deg is None else area.angle_deg % 180.0
    cos, sin = math.cos(math.radians(angle)), math.sin(math.radians(angle))

    def local(point: Point) -> Point:  # (kuzey, doğu) -> (şerit boyunca u, şeride dik v)
        return point[0] * cos + point[1] * sin, -point[0] * sin + point[1] * cos

    def world(u: float, v: float) -> Point:
        return u * cos - v * sin, u * sin + v * cos

    polygon = [local(corner) for corner in area.corners]
    low, high = min(p[1] for p in polygon), max(p[1] for p in polygon)
    width = area.view_width_m - 2 * area.edge_margin_m
    spacing = min(area.view_width_m * (1 - area.overlap), width)
    centres = _strip_centres(low, high, width, spacing)
    chords = [_chord(polygon, v) for v in centres]

    need_lap = False
    for v, (start, end) in zip(centres, chords, strict=True):
        band = _clip(_clip(polygon, v - width / 2, True), v + width / 2, False)
        if min(p[0] for p in band) < start - EPSILON_M or max(p[0] for p in band) > end + EPSILON_M:
            need_lap = True

    candidates = []
    for reverse_order in (False, True):
        for first_forward in (True, False):
            strips = list(zip(centres, chords, strict=True))
            if reverse_order:
                strips.reverse()
            points: list[Point] = []
            forward = first_forward
            for v, (start, end) in strips:
                ends = (start, end) if forward else (end, start)
                points += [world(u, v) for u in ends]
                forward = not forward
            if need_lap:
                points += _lap(area.corners, points[-1])
            candidates.append(points)
    # Ters yön aynı uzunluktadır: eşitlikte ilk noktası kalkışa yakın olan seçilir.
    best = min(
        candidates, key=lambda c: (round(_path_length(c, origin), 6), math.dist(origin, c[0]))
    )

    return ScanPlan(
        points=tuple(best),
        altitude_m=area.altitude_m,
        angle_deg=angle,
        strip_count=len(centres),
        spacing_m=centres[1] - centres[0] if len(centres) > 1 else 0.0,
        perimeter_lap=need_lap,
        length_m=_path_length(best),
    )


def plan_remaining(
    area: ScanArea,
    plan: ScanPlan,
    target_index: int,
    altitude_m: float,
    view_width_m: float,
    start: Point,
) -> ScanPlan | None:
    """Taramanın henüz görülmemiş kısmını yeni irtifa ve görüş genişliğiyle planlar (Aşama 7).

    `target_index`, helikopterin o an gittiği rota noktasıdır. Üzerinde bulunulan şerit **yeniden**
    taranır (ne kadarının görüldüğü bilinmez): kalan alan, o şeridin geriye bakan kenarından
    itibaren, şeritlerin ilerlediği yöndeki kısımdır. Şerit yönü aynı kalır. Şeritler bitmiş ve
    çevre turundaysa ya da kalan alan çok küçükse None döner.
    """
    strip_points = 2 * plan.strip_count
    if target_index >= strip_points:
        return None
    cos, sin = math.cos(math.radians(plan.angle_deg)), math.sin(math.radians(plan.angle_deg))

    def v_of(point: Point) -> float:
        return -point[0] * sin + point[1] * cos

    def local(point: Point) -> Point:
        return point[0] * cos + point[1] * sin, v_of(point)

    def world(u: float, v: float) -> Point:
        return u * cos - v * sin, u * sin + v * cos

    first, last = v_of(plan.points[0]), v_of(plan.points[strip_points - 1])
    ahead = last >= first  # şeritler v'nin büyüdüğü yönde mi ilerliyor
    current = v_of(plan.points[target_index - target_index % 2])
    old_half = (area.view_width_m - 2 * area.edge_margin_m) / 2
    cut = current - old_half if ahead else current + old_half
    polygon = _clip([local(c) for c in area.corners], cut, keep_above=ahead)
    corners: list[Point] = []
    for point in (world(u, v) for u, v in polygon):
        if not corners or math.dist(point, corners[-1]) >= MIN_EDGE_M:
            corners.append(point)
    if len(corners) > 1 and math.dist(corners[0], corners[-1]) < MIN_EDGE_M:
        corners.pop()
    if len(corners) < 3:
        return None
    try:
        remaining = replace(
            area,
            corners=tuple(corners),
            altitude_m=altitude_m,
            view_width_m=view_width_m,
            angle_deg=plan.angle_deg,
        )
    except ScanFileError:
        return None  # kalan şerit çok ince (alan çok küçük ya da köşeler bozuk)
    return plan_scan(remaining, start)
