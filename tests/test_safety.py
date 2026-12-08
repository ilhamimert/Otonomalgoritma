"""Güvenlik kapısı: tazelik, pilot üstünlüğü, sınırlar ve ayar denetimi."""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any

import pytest
from fakes import EKF_GOOD

from suyla_autonomy.commands import (
    ChangeSpeed,
    Command,
    FlightMode,
    PositionTarget,
    SetMode,
    Takeoff,
)
from suyla_autonomy.config import ConfigError, SafetyConfig
from suyla_autonomy.link import LinkError
from suyla_autonomy.safety import (
    SafetyGate,
    check_consistency,
    check_params,
    load_expected_params,
    unverified_params,
)
from suyla_autonomy.vehicle import Battery, Flight, Gps, Position, Snapshot

GUIDED = SetMode(FlightMode.GUIDED)
TARGET = PositionTarget(-35.36, 149.16, 10.0)


class FakeLink:
    def __init__(self) -> None:
        self.sent: list[Command] = []
        self.fail = False

    def send_command(self, command: Command) -> None:
        if self.fail:
            raise LinkError("koptu")
        self.sent.append(command)


def snap(
    mode: str = "LOITER",
    armed: bool = True,
    landed: str | None = "havada",
    voltage: float | None = 8.0,
    **overrides: Any,
) -> Snapshot:
    values: dict[str, Any] = {
        "flight": Flight(mode, armed),
        "position": Position(-35.36, 149.16, 10.0),
        "battery": Battery(voltage, 5.0, 80),
        "gps": Gps(3, 10),
        "ekf_flags": EKF_GOOD,
        "landed": landed,
    }
    values.update(overrides)
    return Snapshot(**values)


def gate_with(first: Snapshot) -> tuple[SafetyGate, FakeLink]:
    link = FakeLink()
    gate = SafetyGate(SafetyConfig(), link)
    gate.observe(first, True)
    return gate, link


def guided_gate(landed: str = "yerde") -> tuple[SafetyGate, FakeLink]:
    """Pilot yerde arm etti, biz GUIDED istedik ve araç GUIDED'a geçti."""
    gate, link = gate_with(snap(landed="yerde"))
    assert gate.request(GUIDED, snap(landed="yerde")).allowed
    gate.observe(snap("GUIDED", landed=landed), True)
    return gate, link


def test_normal_sequence_is_allowed() -> None:
    gate, link = guided_gate()

    assert gate.request(Takeoff(10), snap("GUIDED", landed="yerde")).allowed
    gate.observe(snap("GUIDED"), True)
    assert gate.request(ChangeSpeed(2), snap("GUIDED")).allowed
    assert gate.request(TARGET, snap("GUIDED")).allowed
    assert gate.request(SetMode(FlightMode.LAND), snap("GUIDED")).allowed

    assert [type(c).__name__ for c in link.sent] == [
        "SetMode",
        "Takeoff",
        "ChangeSpeed",
        "PositionTarget",
        "SetMode",
    ]


@pytest.mark.parametrize(
    "stale",
    [{"flight": None}, {"position": None}, {"battery": None}],
)
def test_stale_telemetry_blocks_every_command(stale: dict[str, Any]) -> None:
    gate, link = guided_gate()

    decision = gate.request(SetMode(FlightMode.LAND), snap("GUIDED", **stale))

    assert not decision.allowed and "eski" in decision.reason
    assert len(link.sent) == 1


def test_nothing_is_sent_without_a_connection() -> None:
    link = FakeLink()
    gate = SafetyGate(SafetyConfig(), link)

    assert not gate.request(GUIDED, snap()).allowed
    assert link.sent == []


def test_disarmed_vehicle_gets_no_command() -> None:
    gate, link = gate_with(snap(armed=False, landed="yerde"))

    assert not gate.request(GUIDED, snap(armed=False, landed="yerde")).allowed
    assert link.sent == []


def test_pilot_mode_change_locks_the_gate(caplog: pytest.LogCaptureFixture) -> None:
    gate, link = guided_gate("havada")

    gate.observe(snap("STABILIZE"), True)

    assert gate.locked_reason is not None and "STABILIZE" in gate.locked_reason
    assert "Güvenlik kilidi" in caplog.text
    for command in (GUIDED, SetMode(FlightMode.LAND), TARGET):
        assert not gate.request(command, snap("STABILIZE")).allowed
    assert len(link.sent) == 1  # geri almaya çalışılmadı


def test_failsafe_landing_that_we_did_not_ask_for_locks_the_gate() -> None:
    gate, _ = guided_gate("havada")

    gate.observe(snap("LAND"), True)

    assert gate.locked_reason is not None


def test_pilot_change_before_confirmation_also_locks() -> None:
    gate, _ = gate_with(snap("LOITER", landed="yerde"))
    gate.request(GUIDED, snap("LOITER", landed="yerde"))
    gate.observe(snap("LOITER", landed="yerde"), True)  # henüz onay yok: kilit yok
    assert gate.locked_reason is None

    gate.observe(snap("STABILIZE", landed="yerde"), True)

    assert gate.locked_reason is not None


def test_pilot_changes_do_not_lock_before_we_ever_take_control() -> None:
    gate, _ = gate_with(snap("STABILIZE", landed="yerde"))

    gate.observe(snap("LOITER", landed="yerde"), True)

    assert gate.locked_reason is None


def test_requested_mode_change_does_not_lock() -> None:
    gate, _ = guided_gate("havada")
    gate.request(SetMode(FlightMode.LAND), snap("GUIDED"))

    gate.observe(snap("GUIDED"), True)  # araç henüz geçmedi
    gate.observe(snap("LAND"), True)  # geçti

    assert gate.locked_reason is None


def test_starting_while_airborne_is_locked() -> None:
    gate, link = gate_with(snap("GUIDED", landed="havada"))

    assert gate.locked_reason is not None
    assert not gate.request(GUIDED, snap("GUIDED")).allowed
    assert link.sent == []


def test_connection_loss_while_in_control_locks() -> None:
    gate, _ = guided_gate("havada")

    gate.observe(snap("GUIDED", flight=None), False)
    gate.observe(snap("GUIDED"), True)

    assert gate.locked_reason is not None and "koptu" in gate.locked_reason


def test_release_needs_disarmed_and_on_ground() -> None:
    gate, _ = guided_gate("havada")
    gate.observe(snap("STABILIZE"), True)

    assert not gate.release(snap("STABILIZE")).allowed
    assert not gate.release(snap(armed=False, landed="havada")).allowed
    assert not gate.release(snap(armed=False, landed=None)).allowed
    assert gate.locked_reason is not None
    assert gate.release(snap(armed=False, landed="yerde")).allowed
    assert gate.locked_reason is None


def armed_unknown_landing() -> Snapshot:
    """Arm edilmiş araca yeni bağlanıldı; "yerde/havada" bilgisi henüz gelmedi."""
    return snap("LOITER", armed=True, landed=None)


def test_connecting_to_an_armed_vehicle_waits_for_the_landed_state_before_locking() -> None:
    gate = SafetyGate(SafetyConfig(), FakeLink())
    gate.observe(armed_unknown_landing(), True, now=10.0)
    gate.observe(armed_unknown_landing(), True, now=11.0)
    assert gate.locked_reason is None

    gate.observe(snap("LOITER", armed=True, landed="yerde"), True, now=11.5)
    assert gate.locked_reason is None
    gate.observe(armed_unknown_landing(), True, now=20.0)  # sonradan bilgi eskirse de kilit yok
    assert gate.locked_reason is None


def test_connecting_to_an_armed_vehicle_that_is_in_the_air_locks() -> None:
    gate = SafetyGate(SafetyConfig(), FakeLink())
    gate.observe(armed_unknown_landing(), True, now=10.0)
    gate.observe(snap("LOITER", armed=True, landed="havada"), True, now=10.5)
    assert gate.locked_reason is not None and "arm edilmiş" in gate.locked_reason


def test_landed_state_that_never_arrives_locks_after_the_grace_period() -> None:
    gate = SafetyGate(SafetyConfig(), FakeLink())
    gate.observe(armed_unknown_landing(), True, now=10.0)
    gate.observe(armed_unknown_landing(), True, now=12.9)
    assert gate.locked_reason is None
    gate.observe(armed_unknown_landing(), True, now=13.1)
    assert gate.locked_reason is not None


def test_grace_period_restarts_after_the_link_is_re_established() -> None:
    gate = SafetyGate(SafetyConfig(), FakeLink())
    gate.observe(armed_unknown_landing(), True, now=10.0)
    gate.observe(snap(), False, now=11.0)  # bağlantı koptu
    gate.observe(armed_unknown_landing(), True, now=20.0)  # yeniden bağlandı
    gate.observe(armed_unknown_landing(), True, now=21.0)
    assert gate.locked_reason is None, "bekleme yeni bağlantıda sıfırlanmadı"


def test_without_a_clock_an_unknown_landed_state_locks_at_once() -> None:
    gate = SafetyGate(SafetyConfig(), FakeLink())
    gate.observe(armed_unknown_landing(), True)
    assert gate.locked_reason is not None


def test_commands_are_refused_while_waiting_for_the_landed_state() -> None:
    link = FakeLink()
    gate = SafetyGate(SafetyConfig(), link)
    gate.observe(armed_unknown_landing(), True, now=10.0)

    decision = gate.request(GUIDED, armed_unknown_landing())
    assert not decision.allowed and "doğrulanmadı" in decision.reason
    assert link.sent == []

    gate.observe(snap("LOITER", armed=True, landed="yerde"), True, now=10.5)
    assert gate.request(GUIDED, snap("LOITER", armed=True, landed="yerde")).allowed
    assert link.sent == [GUIDED]


@pytest.mark.parametrize(
    ("command", "state", "reason"),
    [
        (Takeoff(26), snap("GUIDED", landed="yerde"), "irtifa"),
        (Takeoff(10), snap("GUIDED", landed="havada"), "yerden"),
        (Takeoff(10), snap("GUIDED", landed="yerde", gps=Gps(1, 3)), "konum"),
        (PositionTarget(-35, 149, 26), snap("GUIDED"), "irtifa"),
        (TARGET, snap("GUIDED", landed="yerde"), "havadayken"),
        (TARGET, snap("GUIDED", voltage=6.7), "batarya"),
        (TARGET, snap("GUIDED", voltage=None), "batarya"),
        (ChangeSpeed(6), snap("GUIDED"), "hız"),
        (TARGET, snap("LOITER"), "GUIDED"),
    ],
)
def test_limits_are_enforced(command: Command, state: Snapshot, reason: str) -> None:
    gate, link = guided_gate(state.landed or "havada")

    decision = gate.request(command, state)

    assert not decision.allowed
    assert reason in decision.reason
    assert len(link.sent) == 1


def test_guided_chosen_by_the_pilot_does_not_unlock_targets() -> None:
    gate, link = gate_with(snap("GUIDED", landed="yerde", armed=True))

    assert not gate.request(TARGET, snap("GUIDED")).allowed
    assert link.sent == []


@pytest.mark.parametrize("command", ["arm", 400, SetMode(0)])  # type: ignore[arg-type]
def test_forbidden_commands_are_refused_and_logged(
    command: Any, caplog: pytest.LogCaptureFixture
) -> None:
    gate, link = guided_gate()

    with caplog.at_level(logging.WARNING):
        decision = gate.request(command, snap("GUIDED", landed="yerde"))

    assert not decision.allowed
    assert "reddedildi" in caplog.text
    assert len(link.sent) == 1


def test_send_failure_is_reported_not_raised() -> None:
    gate, link = guided_gate("havada")
    link.fail = True

    assert not gate.request(TARGET, snap("GUIDED")).allowed


def test_preflight_lists_every_problem() -> None:
    gate = SafetyGate(SafetyConfig(), FakeLink())

    problems = gate.preflight(snap("STABILIZE", armed=False, voltage=6.0, gps=Gps(1, 0)))

    text = " ".join(problems)
    for part in ("bağlantı", "arm", "STABILIZE", "konum", "batarya"):
        assert part in text


def test_preflight_is_empty_when_everything_is_fine() -> None:
    gate, _ = gate_with(snap("LOITER", landed="yerde"))

    assert gate.preflight(snap("LOITER", landed="yerde")) == []


# --- ayar dosyası ----------------------------------------------------------------------------


def write(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "x.parm"
    path.write_text(text, encoding="utf-8")
    return path


def test_parm_file_is_read(tmp_path: Path) -> None:
    path = write(tmp_path, "# açıklama\n\nFS_OPTIONS 0\nBATT_LOW_VOLT 6.6\n")

    assert load_expected_params(path) == {"FS_OPTIONS": 0.0, "BATT_LOW_VOLT": 6.6}


@pytest.mark.parametrize(
    "text",
    ["A\n", "A x\n", "A 1 2\n", "A 1\nA 2\n", "ADI_COK_UZUN_PARAMETRE 1\n", "A nan\n", "# x\n"],
)
def test_broken_parm_files_are_rejected(tmp_path: Path, text: str) -> None:
    with pytest.raises(ConfigError):
        load_expected_params(write(tmp_path, text))


def test_missing_parm_file_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(ConfigError):
        load_expected_params(tmp_path / "yok.parm")


def test_differences_and_missing_values_are_listed() -> None:
    problems = check_params({"A": 1, "B": 6.6, "C": 3}, {"A": 1, "B": 6.2})

    assert problems == ["B: 6.2 (beklenen 6.6)", "C: okunamadı (beklenen 3)"]


GOOD = {
    "MAV_GCS_SYSID": 245,
    "FENCE_ALT_MAX": 30,
    "FENCE_MARGIN": 2,
    "BATT_LOW_VOLT": 6.6,
    "WP_SPD": 3,
}


def test_consistent_settings_pass() -> None:
    assert check_consistency(SafetyConfig(), 245, GOOD) == []


@pytest.mark.parametrize(
    ("config", "source", "word"),
    [
        (SafetyConfig(), 244, "MAV_GCS_SYSID"),
        (SafetyConfig(max_altitude_m=29), 245, "max_altitude_m"),
        (SafetyConfig(min_voltage_v=6.0), 245, "min_voltage_v"),
    ],
)
def test_inconsistent_settings_are_reported(config: SafetyConfig, source: int, word: str) -> None:
    assert word in " ".join(check_consistency(config, source, GOOD))


def test_board_only_setting_may_be_absent_but_not_wrong() -> None:
    expected = {"SERIAL8_PROTOCOL": -1, "FS_OPTIONS": 0}

    assert check_params(expected, {"FS_OPTIONS": 0}) == []
    assert unverified_params(expected, {"FS_OPTIONS": 0}) == ["SERIAL8_PROTOCOL"]
    wrong = check_params(expected, {"FS_OPTIONS": 0, "SERIAL8_PROTOCOL": 2})
    assert wrong == ["SERIAL8_PROTOCOL: 2 (beklenen -1)"]
    assert unverified_params(expected, {"SERIAL8_PROTOCOL": -1}) == []


def test_other_settings_may_never_be_absent() -> None:
    assert check_params({"FS_OPTIONS": 0}, {}) == ["FS_OPTIONS: okunamadı (beklenen 0)"]


# --- GPS'siz sürüş (Aşama 7) ---------------------------------------------------------------------

FLOW_FLAGS = 367  # SITL'de akışla görülen: göreli yatay konum var, mutlak yok
GPS_FLAGS = 895


@pytest.mark.parametrize("fix", [0, 1])
def test_in_flight_target_is_allowed_on_relative_position_after_gps_loss(fix: int) -> None:
    gate, _ = guided_gate(landed="havada")
    no_gps = snap("GUIDED", gps=Gps(fix, 0), ekf_flags=FLOW_FLAGS)

    assert gate.request(TARGET, no_gps).allowed
    assert gate.request(ChangeSpeed(3), no_gps).allowed


def test_takeoff_still_needs_gps() -> None:
    gate, _ = guided_gate()
    on_ground_no_gps = snap("GUIDED", landed="yerde", gps=Gps(0, 0), ekf_flags=FLOW_FLAGS)

    decision = gate.request(Takeoff(10), on_ground_no_gps)

    assert not decision.allowed and "konum hazır değil" in decision.reason


@pytest.mark.parametrize(
    "flags",
    [
        FLOW_FLAGS & ~8,  # göreli yatay konum yok
        FLOW_FLAGS & ~2,  # yatay hız yok
        FLOW_FLAGS & ~32,  # dikey konum yok
        FLOW_FLAGS | 128,  # sabit konum modu
        FLOW_FLAGS | 1024,  # EKF başlamamış
    ],
)
def test_target_is_refused_when_the_estimate_is_not_good_enough(flags: int) -> None:
    gate, _ = guided_gate(landed="havada")

    decision = gate.request(TARGET, snap("GUIDED", gps=Gps(0, 0), ekf_flags=flags))

    assert not decision.allowed and "konum hazır değil" in decision.reason


def test_preflight_still_needs_gps() -> None:
    gate, _ = gate_with(snap(landed="yerde"))

    problems = gate.preflight(snap(landed="yerde", gps=Gps(0, 0), ekf_flags=FLOW_FLAGS))

    assert "konum hazır değil" in problems
