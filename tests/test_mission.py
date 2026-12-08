"""Görev durum makinesi: komutlara basit fizikle yanıt veren sahte helikopter ve gerçek kapıyla."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace

import pytest
from fakes import HOME, FakeHelicopter

from suyla_autonomy.commands import (
    ChangeSpeed,
    Command,
    FlightMode,
    PositionTarget,
    SetMode,
    Takeoff,
)
from suyla_autonomy.config import ConfigError, MissionConfig, SafetyConfig, parse_config
from suyla_autonomy.mission import (
    Mission,
    Phase,
    PlanError,
    check_plan,
    distance_m,
    offset_position,
)
from suyla_autonomy.planner import plan_scan
from suyla_autonomy.routes import (
    ROUTES,
    SHAPE_ROUTES,
    Route,
    RouteError,
    Waypoint,
    get_route,
)
from suyla_autonomy.safety import Decision, SafetyGate
from suyla_autonomy.scan_file import ScanArea
from suyla_autonomy.vehicle import Position, Snapshot

DT = 0.2
MAX_RADIUS_M = 73.0  # FENCE_RADIUS 80 - FENCE_MARGIN 2 - pay
FAST = MissionConfig(hold_s=1.0)


class Bench:
    """Sahte helikopter, gerçek güvenlik kapısı ve görev; gerçek döngüyle aynı sırada işler."""

    def __init__(self, route: str | Route = "tek-nokta", config: MissionConfig = FAST) -> None:
        self.heli = FakeHelicopter()
        self.gate = SafetyGate(SafetyConfig(), self.heli)
        self.mission = Mission(
            get_route(route) if isinstance(route, str) else route, config, self.gate
        )
        self.now = 100.0
        self.phases: list[Phase] = [Phase.WAITING]

    def tick(self) -> None:
        snapshot = self.heli.snapshot()
        self.gate.observe(snapshot, True)
        self.mission.step(snapshot, self.now)
        if not self.phases or self.phases[-1] is not self.mission.phase:
            self.phases.append(self.mission.phase)
        self.heli.tick(DT)
        self.now += DT

    def run(
        self,
        seconds: float,
        hook: Callable[[Bench], None] | None = None,
        *,
        until_finished: bool = True,
    ) -> None:
        end = self.now + seconds
        while self.now < end and not (until_finished and self.mission.finished):
            if hook is not None:
                hook(self)
            self.tick()

    def cancel(self) -> None:
        self.mission.cancel(self.heli.snapshot(), self.now)


def distinct(commands: list[Command]) -> list[Command]:
    """Art arda yinelenen aynı komutları tek sayar."""
    result: list[Command] = []
    for command in commands:
        if not result or result[-1] != command:
            result.append(command)
    return result


def legs(commands: list[Command]) -> list[PositionTarget]:
    """Gidilen hedefler sırayla; yinelenen ve araya hız komutu giren aynı hedef tek sayılır."""
    return [
        c
        for c in distinct([c for c in commands if isinstance(c, PositionTarget)])
        if isinstance(c, PositionTarget)
    ]


# --- tam uçuş ---------------------------------------------------------------------------------


def test_route_is_flown_in_order_and_ends_with_landing() -> None:
    bench = Bench("tek-nokta")
    bench.run(300)

    assert bench.mission.outcome is not None and bench.mission.outcome.success
    commands = distinct(bench.heli.sent)
    assert commands[0] == SetMode(FlightMode.GUIDED)
    assert commands[1] == Takeoff(10.0)
    assert isinstance(commands[2], PositionTarget)
    assert commands[3] == ChangeSpeed(3.0)  # hedeften sonra: yoksa araç hızı sıfırlar
    targets = legs(bench.heli.sent)
    assert len(targets) == 2  # nokta ve eve dönüş
    assert distance_m(HOME.lat, HOME.lon, targets[0].lat, targets[0].lon) == pytest.approx(
        30, abs=0.1
    )
    assert targets[0].lat > HOME.lat and targets[0].altitude_m == 10
    assert (targets[1].lat, targets[1].lon, targets[1].altitude_m) == (HOME.lat, HOME.lon, 10.0)
    assert commands[-1] == SetMode(FlightMode.LAND)
    assert bench.heli.armed is False


def test_each_waypoint_is_followed_by_a_hold_and_the_vehicle_returns_home() -> None:
    bench = Bench("kare")
    bench.run(600)

    assert bench.mission.outcome is not None and bench.mission.outcome.success
    expected = [Phase.WAITING, Phase.GUIDED, Phase.TAKEOFF]
    expected += [Phase.GOTO, Phase.HOLD] * 3 + [Phase.RETURN, Phase.LANDING, Phase.DONE]
    assert bench.phases == expected
    targets = legs(bench.heli.sent)
    assert len(targets) == 4  # üç köşe ve eve dönüş


def test_the_vehicle_waits_the_configured_time_at_every_point() -> None:
    bench = Bench("kare", MissionConfig(hold_s=4.0))
    entered: dict[int, float] = {}
    held: list[float] = []

    def watch(b: Bench) -> None:
        phase = b.mission.phase
        if phase is Phase.HOLD and not entered:
            entered[0] = b.now
        elif phase is not Phase.HOLD and entered:
            held.append(b.now - entered.pop(0))

    bench.run(600, watch)
    assert len(held) == 3
    assert all(4.0 - 1e-6 <= seconds <= 4.0 + 2 * DT for seconds in held), held


def test_mission_does_not_start_in_the_air_even_if_the_gate_would_allow_it() -> None:
    class OpenGate:
        locked_reason: str | None = None

        def __init__(self) -> None:
            self.requests: list[Command] = []

        def request(self, command: Command, snapshot: Snapshot) -> Decision:
            self.requests.append(command)
            return Decision(True)

        def preflight(self, snapshot: Snapshot) -> list[str]:
            return []

    gate = OpenGate()
    mission = Mission(get_route("tek-nokta"), FAST, gate)
    heli = FakeHelicopter()
    heli.alt = 8.0
    mission.step(heli.snapshot(), 0.0)
    assert gate.requests == [] and mission.phase is Phase.WAITING


def test_only_whitelisted_modes_are_requested_and_rtl_is_never_used() -> None:
    bench = Bench("ucgen")
    bench.run(600)

    modes = {c.mode for c in bench.heli.sent if isinstance(c, SetMode)}
    assert modes == {FlightMode.GUIDED, FlightMode.LAND}


@pytest.mark.parametrize("name", list(ROUTES))
def test_every_built_in_route_is_valid_and_flies_to_the_end(name: str) -> None:
    route = get_route(name)
    assert check_plan(route, FAST, SafetyConfig(), MAX_RADIUS_M) == []
    bench = Bench(route)
    bench.run(900)

    assert bench.mission.outcome is not None, bench.mission.phase
    assert bench.mission.outcome.success, bench.mission.outcome
    assert bench.heli.armed is False


# --- başlama koşulları ------------------------------------------------------------------------


def test_nothing_is_sent_until_the_pilot_has_armed() -> None:
    bench = Bench()
    bench.heli.armed = False
    bench.run(10)
    assert bench.heli.sent == [] and bench.mission.phase is Phase.WAITING

    bench.heli.armed = True
    bench.run(5)
    assert bench.heli.sent and bench.mission.phase is not Phase.WAITING


def test_mission_does_not_start_when_the_vehicle_is_already_in_the_air() -> None:
    bench = Bench()
    bench.heli.alt = 8.0
    bench.run(10)
    assert bench.heli.sent == [] and bench.mission.phase is Phase.WAITING


def test_mission_does_not_start_with_low_battery() -> None:
    bench = Bench()
    bench.heli.voltage = 6.5
    bench.run(10)
    assert bench.heli.sent == [] and bench.mission.phase is Phase.WAITING


# --- pilot üstünlüğü ---------------------------------------------------------------------------


def test_pilot_changing_the_mode_stops_the_mission_and_nothing_more_is_sent() -> None:
    bench = Bench("kare")

    def pilot_takes_over(b: Bench) -> None:
        if b.mission.phase is Phase.GOTO and b.heli.alt > 9:
            b.heli.mode = "LOITER"

    bench.run(100, pilot_takes_over)
    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.PILOT
    sent = len(bench.heli.sent)

    bench.run(60, until_finished=False)
    assert len(bench.heli.sent) == sent, "pilot devraldıktan sonra komut gönderildi"
    assert bench.heli.mode == "LOITER", "görev modu geri almaya çalıştı"


def test_arducopter_failsafe_mode_change_is_treated_like_the_pilot() -> None:
    bench = Bench()

    def failsafe(b: Bench) -> None:
        if b.mission.phase is Phase.HOLD:
            b.heli.mode = "LAND"

    bench.run(100, failsafe)
    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.PILOT
    assert SetMode(FlightMode.LOITER) not in bench.heli.sent


# --- hatalar ---------------------------------------------------------------------------------


def test_guided_that_never_activates_ends_without_trying_to_land() -> None:
    bench = Bench()
    bench.heli.ignored_modes = {"GUIDED"}
    bench.run(60)

    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.FAILED
    assert all(c == SetMode(FlightMode.GUIDED) for c in bench.heli.sent)
    assert len(bench.heli.sent) >= 5  # yinelendi


def test_takeoff_is_repeated_and_then_the_mission_lands_when_the_vehicle_does_not_climb() -> None:
    bench = Bench()
    bench.heli.ignore_takeoff = True
    bench.run(120)

    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.ABORTED
    assert bench.heli.sent.count(Takeoff(10.0)) >= 3
    assert bench.heli.sent[-1] == SetMode(FlightMode.LAND)


def test_vehicle_that_cannot_reach_a_point_is_landed() -> None:
    config = MissionConfig(hold_s=1.0, leg_timeout_s=20.0)
    bench = Bench("tek-nokta", config)

    def freeze(b: Bench) -> None:
        if b.mission.phase is Phase.GOTO:
            b.heli.stuck = True

    bench.run(200, freeze)
    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.ABORTED
    assert "20 sn içinde bitmedi" in bench.mission.outcome.reason
    assert bench.heli.sent[-1] == SetMode(FlightMode.LAND)


def test_battery_that_drops_in_flight_makes_the_gate_refuse_and_the_mission_lands() -> None:
    bench = Bench("kare")

    def drain(b: Bench) -> None:
        if b.mission.phase is Phase.GOTO:
            b.heli.voltage = 6.0

    bench.run(300, drain)
    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.ABORTED
    assert "reddedildi" in bench.mission.outcome.reason
    assert bench.heli.sent[-1] == SetMode(FlightMode.LAND)
    assert bench.heli.armed is False


def test_landing_that_never_finishes_is_reported_as_failed() -> None:
    config = MissionConfig(hold_s=1.0, landing_timeout_s=10.0)
    bench = Bench("tek-nokta", config)

    def ignores_land(b: Bench) -> None:
        if b.mission.phase is Phase.RETURN:
            b.heli.ignored_modes = {"LAND"}  # araç LAND komutunu uygulamıyor

    bench.run(300, ignores_land)
    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.FAILED
    assert "10 sn içinde bitmedi" in bench.mission.outcome.reason
    assert bench.heli.sent.count(SetMode(FlightMode.LAND)) >= 5  # yinelendi


# --- iptal ---------------------------------------------------------------------------------


@pytest.mark.parametrize("mode", ["LOITER", "RTL"])
def test_cancel_switches_to_the_configured_mode_and_stops(mode: str) -> None:
    bench = Bench("kare", MissionConfig(hold_s=1.0, cancel_mode=mode))
    bench.run(300, lambda b: None if b.mission.phase is not Phase.HOLD else b.cancel())

    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.CANCELLED
    assert bench.heli.sent[-1] == SetMode(FlightMode[mode])
    sent = len(bench.heli.sent)
    bench.run(30, until_finished=False)
    assert len(bench.heli.sent) == sent


def test_cancel_before_start_sends_nothing() -> None:
    bench = Bench()
    bench.heli.armed = False
    bench.run(3)
    bench.cancel()
    assert bench.heli.sent == []
    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.CANCELLED


# --- rota ve plan denetimi -------------------------------------------------------------------


def test_offset_and_distance_agree() -> None:
    north = offset_position(HOME, 30, 0)
    east = offset_position(HOME, 0, 40)
    diagonal = offset_position(HOME, 30, 40)
    assert distance_m(HOME.lat, HOME.lon, *north) == pytest.approx(30, abs=0.05)
    assert distance_m(HOME.lat, HOME.lon, *east) == pytest.approx(40, abs=0.05)
    assert distance_m(HOME.lat, HOME.lon, *diagonal) == pytest.approx(50, abs=0.1)
    assert north[0] > HOME.lat and east[1] > HOME.lon


def test_route_with_a_point_above_the_ceiling_is_rejected() -> None:
    route = Route("yuksek", "deneme", (Waypoint(10, 0, 30),))
    problems = check_plan(route, FAST, SafetyConfig(), MAX_RADIUS_M)
    assert any("irtifa" in problem for problem in problems)


def test_route_outside_the_fence_radius_is_rejected() -> None:
    route = Route("uzak", "deneme", (Waypoint(70, 40, 10),))
    problems = check_plan(route, FAST, SafetyConfig(), MAX_RADIUS_M)
    assert any("uzakta" in problem for problem in problems)


def test_empty_route_and_too_fast_or_too_high_settings_are_rejected() -> None:
    config = MissionConfig(takeoff_altitude_m=26.0, speed_m_s=9.0)
    problems = check_plan(Route("bos", "deneme", ()), config, SafetyConfig(), MAX_RADIUS_M)
    assert len(problems) == 3


def test_unknown_route_is_refused_with_the_list_of_known_ones() -> None:
    with pytest.raises(RouteError, match="tek-nokta"):
        get_route("yok")


def test_there_are_five_different_routes_and_all_are_distinct() -> None:
    assert len(ROUTES) == 5
    assert len({route.waypoints for route in ROUTES.values()}) == 5


# --- ayarlar ---------------------------------------------------------------------------------


def test_mission_section_is_read_from_the_configuration() -> None:
    config = parse_config({"mission": {"takeoff_altitude_m": 12, "cancel_mode": "RTL"}})
    assert config.mission.takeoff_altitude_m == 12.0
    assert config.mission.cancel_mode == "RTL"


@pytest.mark.parametrize(
    "values",
    [
        {"cancel_mode": "STABILIZE"},
        {"takeoff_altitude_m": 0},
        {"hold_s": -1},
        {"speed_m_s": float("nan")},
        {"leg_timeout_s": 0},
    ],
)
def test_invalid_mission_settings_are_rejected(values: dict[str, object]) -> None:
    with pytest.raises(ConfigError):
        parse_config({"mission": values})


def test_unknown_mission_key_is_rejected() -> None:
    with pytest.raises(ConfigError, match="bilinmeyen"):
        parse_config({"mission": {"hizli": 1}})


def test_mission_starts_only_after_the_conditions_hold_without_a_break() -> None:
    bench = Bench()  # hazırlık süresi 3 sn
    bench.heli.armed = False
    bench.run(2)
    bench.heli.armed = True
    bench.run(2)
    assert bench.heli.sent == [], "koşullar 3 sn sürmeden başlandı"

    bench.heli.armed = False  # kesinti süreyi sıfırlar
    bench.run(1)
    bench.heli.armed = True
    bench.run(2.5)
    assert bench.heli.sent == [], "kesintiden sonra süre sıfırlanmadı"

    bench.run(1.0)
    assert bench.heli.sent


# --- gösteri şekli ------------------------------------------------------------------------------


def test_shape_route_stays_inside_the_flight_limits() -> None:
    route = get_route("c-kalp-s")

    assert check_plan(route, MissionConfig(), SafetyConfig(), MAX_RADIUS_M) == []
    assert {point.altitude_m for point in route.waypoints} == {10.0}
    assert "c-kalp-s" in SHAPE_ROUTES and "c-kalp-s" not in ROUTES


def test_shape_route_is_flown_completely_without_holding() -> None:
    bench = Bench("c-kalp-s", MissionConfig(hold_s=60.0))  # rota kendi beklemesini (0) kullanır
    bench.run(900)

    assert bench.mission.outcome is not None and bench.mission.outcome.success
    targets = [c for c in distinct(bench.heli.sent) if isinstance(c, PositionTarget)]
    assert len(set(targets)) >= len(get_route("c-kalp-s").waypoints) - 2  # kapalı eğri uçları


# --- alan tarama ----------------------------------------------------------------------------------


def scan_route(arrival_radius_m: float | None) -> Route:
    area = ScanArea(((10, -15), (10, 15), (30, 15), (30, -15)), view_width_m=10)
    return replace(plan_scan(area).to_route("tarama"), arrival_radius_m=arrival_radius_m)


def test_scan_route_is_flown_to_the_end_and_lands() -> None:
    route = scan_route(1.0)
    bench = Bench(route)
    bench.run(900)

    assert bench.mission.outcome is not None and bench.mission.outcome.success
    targets = legs(bench.heli.sent)
    assert len(targets) == len(route.waypoints) + 1  # noktalar ve eve dönüş


@pytest.mark.parametrize(("radius", "limit"), [(1.0, 1.0), (None, 2.0)])
def test_route_radius_decides_when_a_waypoint_is_reached(
    radius: float | None, limit: float
) -> None:
    route = scan_route(radius)
    bench = Bench(route)
    first = route.waypoints[0]
    lat, lon = offset_position(HOME, first.north_m, first.east_m)

    def away() -> float:
        position = bench.heli.snapshot().position
        assert position is not None
        return distance_m(position.lat, position.lon, lat, lon)

    seen = away()
    for _ in range(2000):
        seen = away()  # görevin bu turda göreceği konum
        bench.tick()
        if bench.mission.phase is Phase.HOLD:
            break

    assert bench.mission.phase is Phase.HOLD
    assert limit - 0.7 < seen <= limit  # sahte helikopter bir turda 0,6 m gider


def test_speed_is_requested_after_the_target_on_every_leg() -> None:
    bench = Bench("kare")
    bench.run(600)

    sent = bench.heli.sent
    seen: list[PositionTarget] = []
    for index, command in enumerate(sent):
        if isinstance(command, PositionTarget) and (not seen or seen[-1] != command):
            seen.append(command)
            assert sent[index + 1] == ChangeSpeed(3.0)
    assert len(seen) == 4  # üç köşe ve eve dönüş


# --- kalkış noktasından çıkarılan rota ------------------------------------------------------------


def test_route_is_prepared_from_the_takeoff_point_before_the_first_command() -> None:
    seen: list[tuple[float, float, int]] = []
    bench = Bench(Route("bos", "yer tutucu", ()))

    def prepare(home: Position) -> Route:
        seen.append((home.lat, home.lon, len(bench.heli.sent)))
        return scan_route(1.0)

    bench.mission = Mission(bench.mission.route, FAST, bench.gate, prepare)
    bench.run(900)

    assert bench.mission.outcome is not None and bench.mission.outcome.success
    assert seen == [(HOME.lat, HOME.lon, 0)]  # bir kez ve hiçbir komuttan önce
    assert len(legs(bench.heli.sent)) == len(scan_route(1.0).waypoints) + 1


def test_unsuitable_prepared_route_fails_without_sending_anything() -> None:
    bench = Bench(Route("bos", "yer tutucu", ()))

    def prepare(home: Position) -> Route:
        raise PlanError("alan uzakta")

    bench.mission = Mission(bench.mission.route, FAST, bench.gate, prepare)
    bench.run(60)

    assert bench.mission.outcome is not None
    assert bench.mission.outcome.phase is Phase.FAILED
    assert "alan uzakta" in bench.mission.outcome.reason
    assert bench.heli.sent == []


# --- tespit noktasına dönüş (Aşama 6) -----------------------------------------------------------


def here(bench: Bench) -> tuple[float, float]:
    position = bench.heli.snapshot().position
    assert position is not None
    return position.lat, position.lon


def run_until(bench: Bench, phase: Phase, index: int | None = None, limit_s: float = 600) -> None:
    end = bench.now + limit_s
    while bench.now < end:
        bench.tick()
        if bench.mission.phase is phase and (index is None or bench.mission._index == index):
            return
    raise AssertionError(f"{phase} aşamasına gelinmedi: {bench.mission.phase}")


def revisit(bench: Bench, point: tuple[float, float]) -> bool:
    return bench.mission.revisit(*point, bench.heli.snapshot(), bench.now)


def test_revisit_returns_to_the_detection_holds_then_rejoins_where_it_left() -> None:
    route = scan_route(1.0)
    bench = Bench(route)
    run_until(bench, Phase.GOTO, index=2)
    bench.run(3, until_finished=False)
    detection = here(bench)  # tespit anı
    bench.run(4, until_finished=False)  # operatör düşünürken tarama sürdü
    left = here(bench)
    leg = bench.mission._index
    sent_before = len(bench.heli.sent)

    assert revisit(bench, detection)
    run_until(bench, Phase.INSPECT)
    assert distance_m(*here(bench), *detection) <= 1.0
    assert bench.heli.alt == pytest.approx(route.waypoints[leg].altitude_m, abs=1.0)
    bench.run(10, until_finished=False)  # konum tutar
    assert bench.mission.phase is Phase.INSPECT
    assert distance_m(*here(bench), *detection) <= 1.0

    assert bench.mission.resume(bench.now)
    run_until(bench, Phase.GOTO)
    assert distance_m(*here(bench), *left) <= 1.0  # önce ayrıldığı yere döndü
    assert bench.mission._index == leg  # aynı rota noktasına devam
    bench.run(900)
    assert bench.mission.outcome is not None and bench.mission.outcome.success
    detour = bench.heli.sent[sent_before:]
    assert {type(c) for c in detour} <= {PositionTarget, ChangeSpeed, SetMode}
    first, second = legs(detour)[:2]
    assert (first.lat, first.lon) == detection and (second.lat, second.lon) == left


def test_holding_at_the_detection_ends_by_itself_after_the_time_limit() -> None:
    bench = Bench(scan_route(1.0), replace(FAST, inspect_timeout_s=5.0))
    run_until(bench, Phase.GOTO, index=1)
    bench.run(2, until_finished=False)
    assert revisit(bench, here(bench))
    run_until(bench, Phase.INSPECT)
    start = bench.now

    run_until(bench, Phase.REJOIN)

    assert bench.now - start == pytest.approx(5.0, abs=DT * 2)
    bench.run(900)
    assert bench.mission.outcome is not None and bench.mission.outcome.success


def test_second_revisit_keeps_the_first_place_left_on_the_scan() -> None:
    bench = Bench(scan_route(1.0))
    run_until(bench, Phase.GOTO, index=1)
    bench.run(3, until_finished=False)
    first = here(bench)
    bench.run(3, until_finished=False)
    left = here(bench)
    assert revisit(bench, first)
    bench.run(1, until_finished=False)
    assert revisit(bench, here(bench))  # sapmadayken yeni nokta

    run_until(bench, Phase.INSPECT)
    bench.mission.resume(bench.now)
    run_until(bench, Phase.GOTO)

    assert distance_m(*here(bench), *left) <= 1.0


@pytest.mark.parametrize("phase", [Phase.WAITING, Phase.TAKEOFF, Phase.RETURN])
def test_revisit_is_refused_outside_the_route(phase: Phase) -> None:
    bench = Bench(scan_route(1.0))
    if phase is not Phase.WAITING:
        run_until(bench, phase, limit_s=900)
    before = bench.mission.phase

    assert not revisit(bench, (HOME.lat, HOME.lon))
    assert bench.mission.phase is before


def test_resume_is_refused_when_not_at_a_detection() -> None:
    bench = Bench(scan_route(1.0))
    run_until(bench, Phase.GOTO)

    assert not bench.mission.resume(bench.now)
    assert bench.mission.phase is Phase.GOTO


def test_pilot_taking_over_while_holding_at_a_detection_stops_everything() -> None:
    bench = Bench(scan_route(1.0))
    run_until(bench, Phase.GOTO, index=1)
    assert revisit(bench, here(bench))
    run_until(bench, Phase.INSPECT)

    bench.heli.mode = "LOITER"  # pilot kumandadan mod değiştirdi
    bench.run(2)
    sent = len(bench.heli.sent)
    bench.run(10, until_finished=False)

    assert bench.mission.outcome is not None and bench.mission.outcome.phase is Phase.PILOT
    assert len(bench.heli.sent) == sent


def test_revisit_that_cannot_be_reached_lands_like_any_other_leg() -> None:
    bench = Bench(scan_route(1.0), replace(FAST, leg_timeout_s=10.0))
    run_until(bench, Phase.GOTO, index=1)
    bench.heli.stuck = True
    lat, lon = offset_position(HOME, 20, 0)

    assert revisit(bench, (lat, lon))
    bench.run(30)

    assert bench.mission.phase in (Phase.ABORTING, Phase.ABORTED)


# --- tarama hızı (pil, 08.12) --------------------------------------------------------------------


def test_scan_legs_use_the_route_speed_and_the_way_home_uses_the_normal_speed() -> None:
    route = replace(scan_route(3.0), speed_m_s=4.5)
    bench = Bench(route)
    bench.run(900)

    assert bench.mission.outcome is not None and bench.mission.outcome.success
    speeds = [c.speed_m_s for c in bench.heli.sent if isinstance(c, ChangeSpeed)]
    assert speeds[: len(route.waypoints)] == [4.5] * len(route.waypoints)
    assert speeds[-1] == 3.0  # eve dönüş


def test_route_faster_than_the_safety_limit_is_rejected() -> None:
    route = replace(scan_route(3.0), speed_m_s=5.5)

    problems = check_plan(route, FAST, SafetyConfig(), MAX_RADIUS_M)

    assert any("rota hızı" in p for p in problems)


def test_scan_settings_have_pilot_friendly_defaults() -> None:
    config = parse_config({}).mission
    assert (config.scan_speed_m_s, config.scan_arrival_radius_m) == (4.0, 3.0)
    with pytest.raises(ConfigError, match="scan_speed_m_s"):
        parse_config({"mission": {"scan_speed_m_s": 0}})


def test_route_can_return_home_at_its_own_altitude() -> None:
    bench = Bench(replace(scan_route(3.0), return_altitude_m=6.0))
    bench.run(900)

    assert bench.mission.outcome is not None and bench.mission.outcome.success
    home_leg = legs(bench.heli.sent)[-1]
    assert (home_leg.lat, home_leg.lon, home_leg.altitude_m) == (HOME.lat, HOME.lon, 6.0)
