"""Hazır test rotaları (Aşama 4). Rota planlayıcı (alan tarama) Aşama 5'in işidir.

Noktalar kalkış noktasına göre metredir: kuzey, doğu ve irtifa. Eve dönüş her rotanın sonunda
otomatik eklenir, burada yazılmaz.
"""

from __future__ import annotations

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


def get_route(name: str) -> Route:
    """Raises:
    RouteError: Böyle bir rota yok.
    """
    try:
        return ROUTES[name]
    except KeyError:
        raise RouteError(f"Rota yok: {name!r} (var olanlar: {', '.join(ROUTES)})") from None
