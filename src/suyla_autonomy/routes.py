"""Hazır test rotaları (Aşama 4). Rota planlayıcı (alan tarama) Aşama 5'in işidir.

Noktalar kalkış noktasına göre metredir: kuzey, doğu ve irtifa. Eve dönüş her rotanın sonunda
otomatik eklenir, burada yazılmaz.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass


class RouteError(ValueError):
    """İstenen rota yok."""


@dataclass(frozen=True)
class Waypoint:
    north_m: float
    east_m: float
    altitude_m: float


@dataclass(frozen=True)
class Route:
    name: str
    description: str
    waypoints: tuple[Waypoint, ...]
    hold_s: float | None = None  # noktada bekleme; None: ayardaki mission.hold_s
    arrival_radius_m: float | None = None  # rota noktası için; None: mission.arrival_radius_m
    speed_m_s: float | None = None  # rota noktalarına gidiş hızı; None: mission.speed_m_s
    return_altitude_m: float | None = None  # eve dönüş irtifası; None: mission.takeoff_altitude_m


def _route(name: str, description: str, *points: tuple[float, float, float]) -> Route:
    return Route(name, description, tuple(Waypoint(*point) for point in points))


ROUTES: dict[str, Route] = {
    route.name: route
    for route in (
        _route("tek-nokta", "30 m kuzeye, 10 m irtifada", (30, 0, 10)),
        _route("dogu", "40 m doğuya, 15 m irtifada", (0, 40, 15)),
        _route(
            "kare",
            "25 m kenarlı kare: kuzey, doğu, güney yönünde üç köşe, 10 m irtifada",
            (25, 0, 10),
            (25, 25, 10),
            (0, 25, 10),
        ),
        _route("ucgen", "iki köşeli üçgen, 12 m irtifada", (30, 0, 12), (0, 30, 12)),
        _route(
            "merdiven",
            "irtifası değişen rota: 8, 14, 20, 12 m",
            (15, 0, 8),
            (15, 15, 14),
            (30, 15, 20),
            (30, 0, 12),
        ),
    )
}


SHAPE_ALTITUDE_M = 10.0


def _curve(
    point: Callable[[float], tuple[float, float]], start_deg: float, end_deg: float, steps: int
) -> list[Waypoint]:
    """`point(açı_rad) -> (kuzey, doğu)` eğrisini iki uç dahil `steps` eşit adımda örnekler."""
    angles = (math.radians(start_deg + (end_deg - start_deg) * i / steps) for i in range(steps + 1))
    return [Waypoint(*point(angle), SHAPE_ALTITUDE_M) for angle in angles]


def _ellipse(
    north: float, east: float, half_height: float, half_width: float
) -> Callable[[float], tuple[float, float]]:
    """Merkezli elips; açı doğudan kuzeye doğru ölçülür."""
    return lambda a: (north + half_height * math.sin(a), east + half_width * math.cos(a))


def _heart(bottom_north: float, scale: float) -> Callable[[float], tuple[float, float]]:
    """Klasik kalp eğrisi; 180 derece alt uçtur (kalkış noktasının doğu hizasında)."""

    def point(a: float) -> tuple[float, float]:
        y = 13 * math.cos(a) - 5 * math.cos(2 * a) - 2 * math.cos(3 * a) - math.cos(4 * a)
        return bottom_north + scale * (y + 17), scale * 16 * math.sin(a) ** 3

    return point


def _c_heart_s() -> tuple[Waypoint, ...]:
    """Batıdan doğuya C, kalp, S. Harf araları şekillerin altından geçilir."""
    return (
        *_curve(_ellipse(27.5, -33, 12.5, 10), 45, 315, 14),  # C: üst uçtan alt uca
        *_curve(_heart(15, 0.85), 180, 540, 28),  # kalp: alt uçtan tam tur
        *_curve(_ellipse(21.25, 30, 6.25, 8), 225, 450, 8),  # S alt yarısı: kuyruktan ortaya
        *_curve(_ellipse(33.75, 30, 6.25, 8), 270, 45, 8)[1:],  # S üst yarısı
    )


# Gösteri şekilleri. Aşama 4 kabul rotalarından (ROUTES) ayrı tutulur.
SHAPE_ROUTES: dict[str, Route] = {
    "c-kalp-s": Route("c-kalp-s", "haritada C, kalp ve S çizer, 10 m irtifada", _c_heart_s(), 0.0)
}


def get_route(name: str) -> Route:
    """Raises:
    RouteError: Böyle bir rota yok.
    """
    routes = ROUTES | SHAPE_ROUTES
    try:
        return routes[name]
    except KeyError:
        raise RouteError(f"Rota yok: {name!r} (var olanlar: {', '.join(routes)})") from None
