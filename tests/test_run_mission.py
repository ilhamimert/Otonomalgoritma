"""`run` döngüsü ve komut satırı: sahte helikopter gerçek `Link` ve güvenlik kapısının arkasında."""

from __future__ import annotations

import logging
from collections.abc import Callable
from pathlib import Path

import pytest
from fakes import Clock, Factory, FakeHelicopter, HelicopterTransport

from suyla_autonomy.__main__ import format_status, main, map_scan, run
from suyla_autonomy.commands import FlightMode, PositionTarget, SetMode
from suyla_autonomy.config import AppConfig, MissionConfig, load_config
from suyla_autonomy.link import LinkState
from suyla_autonomy.mission import Phase, PlanError, fence_radius_limit
from suyla_autonomy.routes import get_route
from suyla_autonomy.safety import load_expected_params
from suyla_autonomy.scan_file import load_source
from suyla_autonomy.vehicle import Position, Snapshot

ROOT = Path(__file__).resolve().parent.parent
CONFIG = AppConfig(mission=MissionConfig(hold_s=1.0))
ROUTE = get_route("tek-nokta")


def fly(
    heli: FakeHelicopter,
    seconds: float = 400.0,
    *,
    expected: dict[str, float] | None = None,
    params: dict[str, float] | None = None,
    route: bool = True,
    exit_when_done: bool = True,
    sleep: Callable[[Clock], Callable[[float], None]] | None = None,
) -> tuple[int, HelicopterTransport, Clock]:
    clock = Clock()
    transport = HelicopterTransport(heli)
    transport.params = params or {}
    code = run(
        CONFIG,
        seconds,
        Factory(transport),
        clock,
        clock.sleep if sleep is None else sleep(clock),
        expected,
        ROUTE if route else None,
        exit_when_done,
    )
    return code, transport, clock


def test_run_flies_the_route_lands_and_exits_zero() -> None:
    heli = FakeHelicopter()
    code, transport, _ = fly(heli)

    assert code == 0
    assert heli.armed is False and heli.alt == 0.0
    assert transport.sent[0] == SetMode(FlightMode.GUIDED)
    assert transport.sent[-1] == SetMode(FlightMode.LAND)
    assert transport.closed


def test_without_a_route_nothing_is_ever_sent() -> None:
    heli = FakeHelicopter()
    code, transport, _ = fly(heli, 30.0, route=False)

    assert code == 0
    assert transport.sent == []


def test_mission_waits_for_the_safety_settings_to_be_verified() -> None:
    wrong = FakeHelicopter()
    code, transport, _ = fly(wrong, 40.0, expected={"A": 1.0}, params={"A": 2.0})
    assert transport.sent == [], "ayarlar uyumsuzken komut gönderildi"
    assert code == 3

    right = FakeHelicopter()
    code, transport, _ = fly(right, 400.0, expected={"A": 1.0}, params={"A": 1.0})
    assert code == 0 and right.armed is False


def test_mission_does_not_start_when_the_settings_cannot_be_read() -> None:
    heli = FakeHelicopter()
    code, transport, _ = fly(heli, 40.0, expected={"A": 1.0}, params={})
    assert transport.sent == []
    assert code == 3


def test_first_ctrl_c_cancels_the_mission_and_the_second_one_exits() -> None:
    heli = FakeHelicopter()
    interrupts: list[float] = []

    def make_sleep(clock: Clock) -> Callable[[float], None]:
        interrupts.extend([clock.now + 15.0, clock.now + 25.0])

        def sleep(seconds: float) -> None:
            clock.sleep(seconds)
            if interrupts and clock.now >= interrupts[0]:
                interrupts.pop(0)
                raise KeyboardInterrupt

        return sleep

    code, transport, _ = fly(heli, 400.0, sleep=make_sleep)

    assert code == 3
    assert interrupts == [], "iki kesme de kullanılmadı: görev bitmiş olabilir"
    assert transport.sent[-1] == SetMode(FlightMode.LOITER)
    assert heli.mode == "LOITER"
    last_target = max(
        number for number, c in enumerate(transport.sent) if isinstance(c, PositionTarget)
    )
    assert last_target < len(transport.sent) - 1, "iptalden sonra hedef gönderildi"


def test_exit_code_is_three_when_the_mission_fails() -> None:
    heli = FakeHelicopter()
    heli.ignored_modes = {"GUIDED"}
    code, transport, _ = fly(heli, 60.0)

    assert code == 3
    assert all(c == SetMode(FlightMode.GUIDED) for c in transport.sent)


def test_program_keeps_running_after_the_mission_unless_told_to_exit() -> None:
    heli = FakeHelicopter()
    code, transport, clock = fly(heli, 200.0, exit_when_done=False)

    assert code == 0
    assert clock.now - 100.0 >= 199.0, "görev bitince program çıktı: heartbeat kesilirdi"
    assert transport.heartbeats > 0


def test_status_line_shows_the_mission_phase() -> None:
    snapshot = Snapshot(None, None, None, None, None, None)
    assert "görev: kalkış" in format_status(LinkState.CONNECTED, snapshot, Phase.TAKEOFF)
    assert "görev" not in format_status(LinkState.CONNECTED, snapshot)


# --- komut satırı -----------------------------------------------------------------------------


def test_unknown_route_exits_with_two() -> None:
    assert main(["--config", str(ROOT / "config.yaml"), "--gorev", "yok"]) == 2


def test_exit_when_done_without_a_route_exits_with_two() -> None:
    assert main(["--config", str(ROOT / "config.yaml"), "--bitince-cik"]) == 2


def test_plan_that_breaks_the_safety_limits_exits_with_two(tmp_path: Path) -> None:
    config = tmp_path / "config.yaml"
    parm = ROOT / "sitl" / "suyla-guvenlik.parm"
    config.write_text(
        f"safety:\n  param_file: {parm.as_posix()}\nmission:\n  takeoff_altitude_m: 26.0\n",
        encoding="utf-8",
    )
    assert main(["--config", str(config), "--gorev", "tek-nokta"]) == 2


def test_fence_radius_limit_keeps_a_margin_inside_the_fence() -> None:
    expected = {"FENCE_ENABLE": 1.0, "FENCE_RADIUS": 80.0, "FENCE_MARGIN": 2.0}
    assert fence_radius_limit(expected) == pytest.approx(73.0)
    assert fence_radius_limit({"FENCE_ENABLE": 0.0, "FENCE_RADIUS": 80.0}) == float("inf")
    assert fence_radius_limit({}) == float("inf")


def test_settings_are_verified_again_after_the_link_is_re_established() -> None:
    heli = FakeHelicopter()
    first, second = HelicopterTransport(heli), HelicopterTransport(heli)
    first.params = {"A": 1.0}  # ilk bağlantıda ayar doğru
    second.params = {}  # kart yeniden açılınca ayarlar okunamıyor (10 sn beklenir)
    clock = Clock()

    def sleep(seconds: float) -> None:
        clock.sleep(seconds)
        if clock.now >= 102.0:  # görev başlamadan (3 sn hazırlık) bağlantı kopar
            first.error = "koptu"

    code = run(CONFIG, 60.0, Factory(first, second), clock, sleep, {"A": 1.0}, ROUTE, True)

    assert code == 3
    assert first.sent == [] and second.sent == [], "yanlış ayarlı kartla görev başladı"


def test_mission_flies_even_if_the_landed_state_arrives_a_second_late() -> None:
    heli = FakeHelicopter()
    clock = Clock()
    transport = HelicopterTransport(heli)
    transport.landed_after_polls = 20  # 1 sn (poll başına 0,05 sn)

    code = run(CONFIG, 400.0, Factory(transport), clock, clock.sleep, None, ROUTE, True)

    assert code == 0, "kapı arm edilmiş araca bağlanınca erken kilitlendi"
    assert heli.armed is False


def test_unreadable_or_out_of_fence_scan_is_rejected_before_connecting(tmp_path: Path) -> None:
    config = str(ROOT / "config.yaml")
    far = tmp_path / "uzak.yaml"
    far.write_text(
        "gorus_genisligi_m: 10\nkoseler: [[60, 0], [60, 40], [100, 40], [100, 0]]\n", "utf-8"
    )

    assert main(["--config", config, "--tarama", str(tmp_path / "yok.yaml")]) == 2
    assert main(["--config", config, "--tarama", str(far)]) == 2


def test_scan_and_named_route_cannot_be_combined() -> None:
    with pytest.raises(SystemExit):
        main(["--gorev", "kare", "--tarama", "a.yaml"])


def test_map_area_is_planned_at_takeoff_and_rejected_if_too_far() -> None:
    config = load_config(ROOT / "config.yaml")
    expected = load_expected_params(Path(config.safety.param_file))
    source = load_source(ROOT / "gorevler" / "alanim.yaml")
    prepare = map_scan(source, "alanim", config, expected)

    route = prepare(Position(-35.363261, 149.165230, 0.0))

    assert (route.arrival_radius_m, route.speed_m_s) == (3.0, 4.0) and len(route.waypoints) > 4
    with pytest.raises(PlanError, match="uzakta"):
        prepare(Position(-35.3650, 149.165230, 0.0))  # ~190 m güneyden kalkış


def test_log_file_option_copies_the_screen_output(tmp_path: Path) -> None:
    log = tmp_path / "alt" / "gunluk.txt"

    config = str(ROOT / "config.yaml")
    assert main(["--config", config, "--gorev", "yok", "--gunluk", str(log)]) == 2

    assert "Yapılandırma hatası" in log.read_text("utf-8")
    for handler in list(logging.getLogger().handlers):
        if isinstance(handler, logging.FileHandler):
            handler.close()
            logging.getLogger().removeHandler(handler)
