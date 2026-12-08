"""Tarama rotasını kurar ve GPS kaybında kalan alanı yeniden planlar (Aşama 5 ve 7).

Görev başlarken kurulan alan ve plan burada saklanır; GPS kaybında `gps_loss` modülü bu nesneyi
çağırarak kalan alanın alçak rotasını ister. Görüş genişliği irtifayla orantılı küçülür (aşağı
bakan kamera: 10 m'de 10 m görüyorsa 6 m'de 6 m görür; bu oran da bir varsayımdır).
"""

from __future__ import annotations

import logging
from dataclasses import replace

from suyla_autonomy.config import AppConfig
from suyla_autonomy.planner import ScanPlan, plan_remaining, plan_scan
from suyla_autonomy.routes import Route
from suyla_autonomy.scan_file import ScanArea, to_metres
from suyla_autonomy.vehicle import Position

logger = logging.getLogger(__name__)


class ScanReplanner:
    def __init__(self, name: str, config: AppConfig) -> None:
        self._name = name
        self._config = config
        self.area: ScanArea | None = None
        self.plan: ScanPlan | None = None

    def route(self, area: ScanArea) -> Route:
        """Alanın tarama rotası; alan ve plan yeniden planlama için saklanır."""
        self.area, self.plan = area, plan_scan(area)
        return self._to_route(self.plan, self._name, self._config.mission.scan_speed_m_s)

    def __call__(self, target_index: int, position: Position, home: Position) -> Route | None:
        """Kalan alanın alçak rotası; kurulmuş plan yoksa ya da planlanamazsa None."""
        if self.area is None or self.plan is None:
            return None
        altitude = self._config.gps_loss.altitude_m
        view = self.area.view_width_m * altitude / self.area.altitude_m
        here = to_metres((home.lat, home.lon), (position.lat, position.lon))
        rest = plan_remaining(self.area, self.plan, target_index, altitude, view, here)
        if rest is None:
            return None
        logger.info(
            "Kalan alan yeniden planlandı: %d şerit, %g m'de, görüş %.1f m",
            rest.strip_count,
            altitude,
            view,
        )
        return self._to_route(rest, f"{self._name}-gpssiz", self._config.gps_loss.speed_m_s)

    def _to_route(self, plan: ScanPlan, name: str, speed_m_s: float) -> Route:
        return replace(
            plan.to_route(name),
            arrival_radius_m=self._config.mission.scan_arrival_radius_m,
            speed_m_s=speed_m_s,
        )
