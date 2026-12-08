"""GPS kaybında görevin kararları: alçal, kalanı tara, süre dolunca in; yalnız rota gezilirken."""

from __future__ import annotations

from dataclasses import replace

import pytest

from suyla_autonomy.config import AppConfig, ConfigError, GpsLossConfig, parse_config
from suyla_autonomy.gps_loss import GpsLossPolicy
from suyla_autonomy.mission import Phase, offset_position
from suyla_autonomy.routes import Route, Waypoint
from suyla_autonomy.scan_file import ScanArea
from suyla_autonomy.scan_replan import ScanReplanner
from suyla_autonomy.vehicle import Battery, Flight, Gps, Position, Snapshot

HOME = Position(-35.3632, 149.1652, 0.0)
CONFIG = GpsLossConfig(altitude_m=6.0, confirm_s=2.0, max_s=60.0)
ROUTE = Route("tarama", "8 şerit", tuple(Waypoint(n, 0.0, 10.0) for n in (10, 20, 30, 40)))


def snapshot(fix: int | None) -> Snapshot:
    return Snapshot(
        Flight("GUIDED", True),
        Position(HOME.lat, HOME.lon, 10.0),
        Battery(8.0, 5.0, 80),
        None if fix is None else Gps(fix, 10),
        0,
        "havada",
    )


class FakeMission:
    def __init__(self, phase: Phase = Phase.GOTO, index: int = 1) -> None:
        self.phase, self.route, self._index = phase, ROUTE, index
        self.home: Position | None = HOME
        self.replaced: list[Route] = []
        self.landed: list[str] = []

    @property
    def target_index(self) -> int:
        return self._index

    def replace_route(self, route: Route, now: float) -> bool:
        self.replaced.append(route)
        return True

    def land(self, reason: str, snapshot: Snapshot, now: float) -> None:
        self.landed.append(reason)


def drive(
    policy: GpsLossPolicy, mission: FakeMission, fix: int | None, start: float, end: float
) -> None:
    now = start
    while now <= end:
        policy.step(mission, snapshot(fix), now)
        now += 0.25


def test_nothing_happens_while_gps_is_good() -> None:
    mission, policy = FakeMission(), GpsLossPolicy(CONFIG, None)

    drive(policy, mission, 3, 0, 100)

    assert mission.replaced == [] and mission.landed == [] and policy.lost_since is None


@pytest.mark.parametrize("fix", [0, 1, 2, None])
def test_lost_gps_is_confirmed_then_the_rest_is_replanned_once(fix: int | None) -> None:
    replanned = Route("kalan", "5 şerit, 6 m", (Waypoint(1, 2, 6.0),))
    calls: list[tuple[int, Position, Position]] = []
    mission = FakeMission(index=3)

    def replan(index: int, position: Position, home: Position) -> Route | None:
        calls.append((index, position, home))
        return replanned

    policy = GpsLossPolicy(CONFIG, replan)
    drive(policy, mission, fix, 0, 1.75)
    assert mission.replaced == []  # henüz onaylanmadı
    drive(policy, mission, fix, 2.0, 30)

    (route,) = mission.replaced
    below, *rest = route.waypoints
    assert rest == list(replanned.waypoints)
    assert (round(below.north_m, 3), round(below.east_m, 3), below.altitude_m) == (0, 0, 6.0)
    assert calls[0][0] == 3 and calls[0][2] == HOME


def test_without_a_plan_the_remaining_points_are_flown_lower() -> None:
    mission = FakeMission(index=2)
    policy = GpsLossPolicy(CONFIG, lambda *_: None)

    drive(policy, mission, 0, 0, 5)

    (route,) = mission.replaced
    assert [(round(w.north_m), w.altitude_m) for w in route.waypoints] == [
        (0, 6.0),  # önce bulunulan yerde dikey alçalış
        (30, 6.0),
        (40, 6.0),
    ]


def test_long_loss_lands_once() -> None:
    mission = FakeMission()
    policy = GpsLossPolicy(CONFIG, None)

    drive(policy, mission, 0, 0, 100)

    assert len(mission.landed) == 1 and "60 sn" in mission.landed[0]


@pytest.mark.parametrize("phase", [Phase.TAKEOFF, Phase.INSPECT, Phase.RETURN, Phase.LANDING])
def test_no_decision_outside_the_route(phase: Phase) -> None:
    mission = FakeMission(phase)
    policy = GpsLossPolicy(CONFIG, None)

    drive(policy, mission, 0, 0, 100)

    assert mission.replaced == [] and mission.landed == [] and policy.lost_since is None


def test_gps_coming_back_resets_the_timer_and_does_not_replan_again() -> None:
    mission = FakeMission()
    policy = GpsLossPolicy(CONFIG, None)
    drive(policy, mission, 0, 0, 50)
    drive(policy, mission, 3, 50.25, 60)
    drive(policy, mission, 0, 60.25, 115)  # toplam GPS'siz 105 sn ama kesintili

    assert len(mission.replaced) == 1 and mission.landed == []


def test_gps_loss_settings_are_validated() -> None:
    assert parse_config({}).gps_loss == GpsLossConfig(6.0, 2.0, 420.0, 3.8)
    for raw in ({"altitude_m": 0}, {"confirm_s": 0}, {"confirm_s": 500}, {"speed_m_s": 0}):
        with pytest.raises(ConfigError, match="gps_loss"):
            parse_config({"gps_loss": raw})


# --- kalan alanın rotası ------------------------------------------------------------------------


def test_replanner_lowers_and_narrows_the_rest_of_the_scan() -> None:
    config = AppConfig()
    replanner = ScanReplanner("alan", config)
    area = ScanArea(((10, -30), (10, 30), (50, 30), (50, -30)), view_width_m=10, altitude_m=10)
    assert replanner(1, HOME, HOME) is None  # plan kurulmadan

    first = replanner.route(area)
    here = Position(
        *offset_position(HOME, first.waypoints[4].north_m, first.waypoints[4].east_m), 10.0
    )
    rest = replanner(5, here, HOME)

    assert rest is not None and rest.name == "alan-gpssiz"
    assert {w.altitude_m for w in rest.waypoints} == {config.gps_loss.altitude_m}
    assert first.speed_m_s == config.mission.scan_speed_m_s
    assert rest.speed_m_s == config.gps_loss.speed_m_s
    slow = ScanReplanner("alan", replace(config, gps_loss=GpsLossConfig(speed_m_s=3.0)))
    slow.route(area)
    assert (slow_rest := slow(5, here, HOME)) is not None and slow_rest.speed_m_s == 3.0
    assert rest.arrival_radius_m == config.mission.scan_arrival_radius_m
    assert len(rest.waypoints) > len(first.waypoints) - 4  # daha sık şeritler


def test_the_way_home_after_gps_loss_is_also_low() -> None:
    mission = FakeMission(index=2)
    policy = GpsLossPolicy(CONFIG, None)

    drive(policy, mission, 0, 0, 5)

    assert mission.replaced[0].return_altitude_m == 6.0
