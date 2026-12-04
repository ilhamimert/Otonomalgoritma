"""Güvenlik ayar dosyası ve kaynak kod kuralları."""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from suyla_autonomy.config import load_config
from suyla_autonomy.safety import check_consistency, load_expected_params

ROOT = Path(__file__).resolve().parent.parent
CONFIG = load_config(ROOT / "config.yaml")
PARAMS = load_expected_params(ROOT / "sitl" / "suyla-guvenlik.parm")
SOURCES = sorted((ROOT / "src").rglob("*.py"))

LAND_FOR_THR, LAND_FOR_GCS, ALWAYS_LAND_FENCE, LAND_FOR_BATTERY = 3, 5, 2, 1


def test_config_points_to_the_safety_file_and_is_consistent() -> None:
    assert Path(CONFIG.safety.param_file) == ROOT / "sitl" / "suyla-guvenlik.parm"
    assert check_consistency(CONFIG.safety, CONFIG.connection.source_system, PARAMS) == []
    assert CONFIG.connection.source_system == 245


@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("FS_THR_ENABLE", LAND_FOR_THR),
        ("FS_GCS_ENABLE", LAND_FOR_GCS),
        ("FENCE_ACTION", ALWAYS_LAND_FENCE),
        ("BATT_FS_LOW_ACT", LAND_FOR_BATTERY),
        ("BATT_FS_CRT_ACT", LAND_FOR_BATTERY),
        ("FS_OPTIONS", 0),
        ("FENCE_ENABLE", 1),
        ("RC9_OPTION", 0),  # ayrı acil durdurma interlock ile çakışır
        ("RC8_OPTION", 32),
        ("ARMING_RUDDER", 2),
        ("ARMING_SKIPCHK", 0),
        ("SERIAL8_PROTOCOL", -1),
    ],
)
def test_failsafes_land_and_pilot_controls_are_kept(name: str, value: float) -> None:
    assert PARAMS[name] == value


def test_radio_loss_is_detected_well_within_five_seconds() -> None:
    assert PARAMS["RC_FS_TIMEOUT"] <= 4


def test_battery_thresholds_are_ordered() -> None:
    assert PARAMS["BATT_ARM_VOLT"] > PARAMS["BATT_LOW_VOLT"] > PARAMS["BATT_CRT_VOLT"]


def test_mavlink_rc_override_is_ignored_by_the_vehicle() -> None:
    assert int(PARAMS["RC_OPTIONS"]) & 2


def test_safety_file_has_no_simulator_only_settings() -> None:
    assert not any(name.startswith("SIM_") for name in PARAMS)
    assert set(load_expected_params(ROOT / "sitl" / "sitl-2s.parm")) == {"SIM_BATT_VOLTAGE"}


# --- kaynak kod kuralları ---------------------------------------------------------------------

FORBIDDEN = (
    "rc_channels_override",
    "param_set_send",
    "manual_control",
    "DO_SET_SERVO",
    "DO_MOTOR_TEST",
    "FLIGHTTERMINATION",
    "COMPONENT_ARM_DISARM",
    "21196",  # zorlamalı arm/disarm anahtarı
    "sanal_kumanda",
)


@pytest.mark.parametrize("word", FORBIDDEN)
def test_mission_software_never_mentions_forbidden_actions(word: str) -> None:
    found = [p.name for p in SOURCES if word in p.read_text(encoding="utf-8")]

    assert found == []


def test_only_the_link_talks_to_mavlink_send_functions() -> None:
    senders = {
        p.name
        for p in SOURCES
        if re.search(r"\.mav\.\w+_send|getattr\(self\._connection\.mav", p.read_text("utf-8"))
    }

    assert senders == {"link.py"}


def test_only_the_safety_gate_asks_the_link_to_send_commands() -> None:
    callers = {
        p.name
        for p in SOURCES
        if re.search(r"(?<!def )\bsend_command\(command\)", p.read_text("utf-8"))
    }

    assert callers == {"link.py", "safety.py"}


def test_sources_were_actually_scanned() -> None:
    assert {"link.py", "safety.py", "commands.py"} <= {p.name for p in SOURCES}


@pytest.mark.parametrize("value", [None, 0.0, 10.0])
def test_vehicle_default_speed_must_stay_within_the_software_limit(value: float | None) -> None:
    params = {k: v for k, v in PARAMS.items() if k != "WP_SPD"}
    if value is not None:
        params["WP_SPD"] = value

    problems = check_consistency(CONFIG.safety, CONFIG.connection.source_system, params)

    assert any("WP_SPD" in p for p in problems)
