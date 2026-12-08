"""GPS kaybında görevin kendi kararı (Aşama 7, kullanıcı kararı 08.12.2026).

Kart üstündeki Lua betiği GPS bozulunca konum kaynağını optik akışa geçirir; bu modül görev
tarafında ne yapılacağına karar verir. Kurallar (sırayla, her turda):

1. Rota gezilirken 3B GPS `gps_loss.confirm_s` boyunca yoksa kayıp kabul edilir.
2. Kayıpta bir kez: kalan alan `gps_loss.altitude_m` irtifada, görüş genişliği irtifayla orantılı
   küçültülerek yeniden planlanır (lidar menzilinde kalmak için) ve görev o rotaya geçer. Rotanın
   ilk noktası **bulunulan yerin tam altıdır**: önce dikey alçalınır, lidar yeri görünce yola
   çıkılır (SITL 08.12: 10 m'de alçalırken uçmak 9 sn'de EKF failsafe'ine yol açtı). Şeritler
   bitmiş, çevre turundaysa kalan noktalar aynı yolla ama alçakta uçulur. Eve dönüş de bu
   irtifada yapılır.
3. GPS'siz geçen süre `gps_loss.max_s`i aşarsa iniş istenir (konum hatası yolla birikir).
4. GPS dönerse kayıt düşülür; alçak rota tamamlanır.

ArduPilot'un kendi EKF failsafe'i (tahmin bozulunca LAND) her durumda geçerlidir; bu modül onun
yerine geçmez. Hiçbir şey doğrudan gönderilmez: karar `Mission` üzerinden ve güvenlik kapısından
geçer.
"""

from __future__ import annotations

import logging
from collections.abc import Callable
from dataclasses import replace
from typing import Protocol

from suyla_autonomy.config import GpsLossConfig
from suyla_autonomy.mission import ROUTE_PHASES, Phase
from suyla_autonomy.routes import Route, Waypoint
from suyla_autonomy.scan_file import to_metres
from suyla_autonomy.vehicle import Position, Snapshot

logger = logging.getLogger(__name__)

# Kalan alanın rotası: (gidilen nokta sırası, konum, kalkış noktası) -> rota; planlanamazsa None.
Replan = Callable[[int, Position, Position], Route | None]


class MissionControl(Protocol):
    phase: Phase
    route: Route

    @property
    def target_index(self) -> int: ...

    @property
    def home(self) -> Position | None: ...

    def replace_route(self, route: Route, now: float) -> bool: ...

    def land(self, reason: str, snapshot: Snapshot, now: float) -> None: ...


class GpsLossPolicy:
    def __init__(self, config: GpsLossConfig, replan: Replan | None) -> None:
        self._config = config
        self._replan = replan
        self.lost_since: float | None = None  # GPS'in ilk kötü görüldüğü an
        self.handled = False  # kayıp için yeniden plan yapıldı mı
        self._landing_requested = False

    def step(self, mission: MissionControl, snapshot: Snapshot, now: float) -> None:
        gps_ok = snapshot.gps is not None and snapshot.gps.has_3d_fix
        if gps_ok:
            if self.lost_since is not None:
                logger.warning("GPS döndü (%.0f sn GPS'siz)", now - self.lost_since)
            self.lost_since = None
            return
        if mission.phase not in ROUTE_PHASES:
            return  # kalkışta, sapmada, eve dönüşte ya da inişte karar verilmez
        if self.lost_since is None:
            self.lost_since = now
        lost_for = now - self.lost_since
        if lost_for >= self._config.max_s and not self._landing_requested:
            self._landing_requested = True
            mission.land(
                f"GPS {lost_for:.0f} sn yok (sınır {self._config.max_s:g} sn)", snapshot, now
            )
            return
        if self.handled or lost_for < self._config.confirm_s:
            return
        self.handled = True
        route = self._lowered_route(mission, snapshot)
        if route is not None:
            route = self._low_return(self._descend_first(route, mission.home, snapshot.position))
        if route is not None and mission.replace_route(route, now):
            logger.warning(
                "GPS yok: %g m'ye alçalıp kalan alan taranıyor (%s)",
                self._config.altitude_m,
                route.description,
            )

    def _descend_first(
        self, route: Route, home: Position | None, position: Position | None
    ) -> Route:
        """Rotanın başına bulunulan yerin altındaki noktayı ekler: önce dikey alçalış."""
        if home is None or position is None:
            return route
        north, east = to_metres((home.lat, home.lon), (position.lat, position.lon))
        below = Waypoint(north, east, self._config.altitude_m)
        return replace(route, waypoints=(below, *route.waypoints))

    def _low_return(self, route: Route) -> Route:
        """Eve dönüş de alçakta: 10 m'de lidar yeri göremez (SITL 08.12: dönüşte EKF failsafe)."""
        return replace(route, return_altitude_m=self._config.altitude_m)

    def _lowered_route(self, mission: MissionControl, snapshot: Snapshot) -> Route | None:
        position, home = snapshot.position, mission.home
        if self._replan is not None and position is not None and home is not None:
            route = self._replan(mission.target_index, position, home)
            if route is not None:
                return route
        # Yeniden planlanamadı (ör. çevre turu): kalan noktalar aynı, yalnız irtifa düşer.
        rest = mission.route.waypoints[mission.target_index :]
        if not rest:
            return None
        lowered = tuple(replace(w, altitude_m=self._config.altitude_m) for w in rest)
        return replace(
            mission.route,
            waypoints=lowered,
            description=f"kalan {len(lowered)} nokta, {self._config.altitude_m:g} m'de",
        )
