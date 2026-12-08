"""Tarama kapsaması ve taşma (yalnız ölçüm): simülatörün gerçek iziyle alanın ne kadarı görüldü.

Görüş modeli planlayıcıyla aynı varsayımdır: aşağı bakan kamera, irtifa `h` iken yerde çapı
`h * gorus_orani` olan bir daire görür (kullanıcının alanında 10 m'de 10 m: oran 1). Kamera ile
ölçülmedi. Taşma, izin alan çokgeninin dışına en çok ne kadar çıktığıdır.

Noktalar (kuzey_m, doğu_m) ya da iz için (kuzey_m, doğu_m, irtifa_m), kalkışa göre.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

Point = tuple[float, float]
TrackPoint = tuple[float, float, float]
GRID_M = 0.5
MIN_SEEING_ALTITUDE_M = 2.0  # kalkış ve iniş anları görüş sayılmaz


def inside(point: Point, corners: Sequence[Point]) -> bool:
    hit = False
    for (n1, e1), (n2, e2) in zip(corners, [*corners[1:], corners[0]], strict=True):
        crosses = (e1 > point[1]) != (e2 > point[1])
        if crosses and point[0] < n1 + (n2 - n1) * (point[1] - e1) / (e2 - e1):
            hit = not hit
    return hit


def _segment_distance(q: Point, a: Point, b: Point) -> float:
    dn, de = b[0] - a[0], b[1] - a[1]
    length = dn * dn + de * de
    t = (
        0.0
        if length == 0
        else max(0.0, min(1.0, ((q[0] - a[0]) * dn + (q[1] - a[1]) * de) / length))
    )
    return math.hypot(q[0] - a[0] - t * dn, q[1] - a[1] - t * de)


def outside_m(point: Point, corners: Sequence[Point]) -> float:
    """Noktanın alan dışına uzaklığı; içerideyse 0."""
    if inside(point, corners):
        return 0.0
    edges = zip(corners, [*corners[1:], corners[0]], strict=True)
    return min(_segment_distance(point, a, b) for a, b in edges)


def overshoot_m(track: Sequence[TrackPoint], corners: Sequence[Point]) -> float:
    """Alana ilk girişten son çıkışa kadar izin alan dışına en büyük uzaklığı (giriş ve dönüş
    yolları sayılmaz)."""
    within = [i for i, p in enumerate(track) if inside((p[0], p[1]), corners)]
    if not within:
        return 0.0
    part = track[within[0] : within[-1] + 1]
    return max(outside_m((p[0], p[1]), corners) for p in part)


def coverage_percent(
    track: Sequence[TrackPoint], corners: Sequence[Point], view_ratio: float = 1.0
) -> float:
    """Alan içindeki ızgara noktalarının iz tarafından görülen yüzdesi."""
    seeing = [p for p in track if p[2] >= MIN_SEEING_ALTITUDE_M]
    norths, easts = [c[0] for c in corners], [c[1] for c in corners]
    total = seen = 0
    for i in range(int((max(norths) - min(norths)) / GRID_M) + 1):
        for j in range(int((max(easts) - min(easts)) / GRID_M) + 1):
            q = (min(norths) + i * GRID_M, min(easts) + j * GRID_M)
            if not inside(q, corners):
                continue
            total += 1
            seen += any(
                math.hypot(q[0] - p[0], q[1] - p[1]) <= p[2] * view_ratio / 2 for p in seeing
            )
    return 100.0 * seen / total if total else 0.0
