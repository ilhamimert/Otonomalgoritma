"""Beyaz liste: yalnız izinli komutlar MAVLink'e çevrilir."""

from __future__ import annotations

import math
from dataclasses import dataclass

import pytest

from suyla_autonomy.commands import (
    ALLOWED_METHODS,
    ChangeSpeed,
    FlightMode,
    ForbiddenCommand,
    PositionTarget,
    SetMode,
    Takeoff,
    encode,
)


def test_modes_are_exactly_guided_loiter_rtl_land() -> None:
    assert {m.name: int(m) for m in FlightMode} == {"GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}


def test_set_mode_is_do_set_mode_with_custom_flag() -> None:
    call = encode(SetMode(FlightMode.LAND), 1)

    assert call.method == "command_long_send"
    assert call.args == (1, 1, 176, 0, 1, 9, 0, 0, 0, 0, 0)


def test_takeoff_puts_altitude_in_the_seventh_parameter() -> None:
    call = encode(Takeoff(10.0), 1)

    assert call.args[2] == 22
    assert call.args[-1] == 10.0


def test_change_speed_is_ground_speed_and_keeps_throttle() -> None:
    call = encode(ChangeSpeed(3.0), 1)

    assert call.args[2:7] == (178, 0, 1, 3.0, -1)


def test_position_target_uses_relative_altitude_and_position_only() -> None:
    call = encode(PositionTarget(-35.363261, 149.16523, 12.0), 1)

    assert call.method == "set_position_target_global_int_send"
    assert call.args[3] == 6  # göreli irtifa
    assert call.args[4] == 3576  # yalnız konum
    assert call.args[5:8] == (-353632610, 1491652300, 12.0)
    assert call.args[8:] == (0,) * 8


def test_every_allowed_command_uses_an_allowed_method() -> None:
    commands = [SetMode(FlightMode.GUIDED), Takeoff(5), ChangeSpeed(1), PositionTarget(0, 0, 5)]

    assert {encode(c, 1).method for c in commands} <= ALLOWED_METHODS


@dataclass(frozen=True)
class Servo:
    channel: int
    pwm: int


class SneakyTakeoff(Takeoff):
    """Alt sınıf beyaz listeye sızmamalı."""


@pytest.mark.parametrize(
    "command",
    [
        None,
        "arm",
        400,
        Servo(1, 1500),
        SneakyTakeoff(5),
        SetMode(0),  # type: ignore[arg-type]  # STABILIZE: enum dışı
        SetMode(3),  # type: ignore[arg-type]  # AUTO
    ],
)
def test_anything_else_is_forbidden(command: object) -> None:
    with pytest.raises(ForbiddenCommand):
        encode(command, 1)


@pytest.mark.parametrize(
    "command",
    [
        Takeoff(0),
        Takeoff(-1),
        Takeoff(math.nan),
        ChangeSpeed(0),
        ChangeSpeed(math.inf),
        PositionTarget(91, 0, 5),
        PositionTarget(0, 181, 5),
        PositionTarget(0, 0, 0),
        PositionTarget(math.nan, 0, 5),
    ],
)
def test_invalid_values_are_forbidden(command: object) -> None:
    with pytest.raises(ForbiddenCommand):
        encode(command, 1)
