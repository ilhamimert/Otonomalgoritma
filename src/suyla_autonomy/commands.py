"""İzinli uçuş komutlarının **tek** tanımı (CLAUDE.md kural 2: beyaz liste).

Burada olmayan hiçbir komut gönderilemez: `encode` yalnız bu türleri MAVLink çağrısına çevirir,
geri kalan her şey `ForbiddenCommand` olur. Motor, servo, rotor çıkışı, arm/disarm, RC override ve
parametre yazma bu listede **yoktur** ve eklenmez.

Bu modül komut göndermez; göndermek yalnız `safety.SafetyGate` üzerinden olur.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum

DO_SET_MODE = 176  # MAV_CMD_DO_SET_MODE
NAV_TAKEOFF = 22  # MAV_CMD_NAV_TAKEOFF
DO_CHANGE_SPEED = 178  # MAV_CMD_DO_CHANGE_SPEED
CUSTOM_MODE_FLAG = 1  # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
GROUND_SPEED = 1  # DO_CHANGE_SPEED hız türü: yer hızı
KEEP_THROTTLE = -1
FRAME_RELATIVE_ALT_INT = 6  # MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
# Yalnız konum: hız (8,16,32), ivme (64,128,256), yaw (1024) ve yaw hızı (2048) yok sayılır.
POSITION_ONLY_MASK = 8 | 16 | 32 | 64 | 128 | 256 | 1024 | 2048
DEGE7 = 1e7
AUTOPILOT_COMPONENT = 1
MAX_LATITUDE = 90.0
MAX_LONGITUDE = 180.0


class FlightMode(IntEnum):
    """Görev yazılımının isteyebildiği modlar (ArduCopter/Heli numaraları)."""

    GUIDED = 4
    LOITER = 5
    RTL = 6
    LAND = 9


class ForbiddenCommand(ValueError):
    """Komut beyaz listede yok ya da değeri geçersiz."""


@dataclass(frozen=True)
class SetMode:
    mode: FlightMode


@dataclass(frozen=True)
class Takeoff:
    altitude_m: float


@dataclass(frozen=True)
class ChangeSpeed:
    speed_m_s: float


@dataclass(frozen=True)
class PositionTarget:
    """Hedef nokta; irtifa kalkış noktasına göredir."""

    lat: float
    lon: float
    altitude_m: float


Command = SetMode | Takeoff | ChangeSpeed | PositionTarget


@dataclass(frozen=True)
class MavCall:
    """pymavlink gönderim yöntemi ve argümanları."""

    method: str
    args: tuple[float | int, ...]


# `encode` yalnız bu yöntemleri üretir; bağlantı katmanı da yalnız bunları gönderir.
ALLOWED_METHODS = frozenset({"command_long_send", "set_position_target_global_int_send"})


def _finite(name: str, *values: float) -> None:
    if not all(math.isfinite(value) for value in values):
        raise ForbiddenCommand(f"{name} sonlu değil: {values}")


def _command_long(target: int, command: int, *params: float) -> MavCall:
    padded = (*params, 0, 0, 0, 0, 0, 0, 0)[:7]
    return MavCall("command_long_send", (target, AUTOPILOT_COMPONENT, command, 0, *padded))


def encode(command: object, target_system: int) -> MavCall:
    """Beyaz listedeki komutu MAVLink çağrısına çevirir.

    Raises:
        ForbiddenCommand: Tür listede yok ya da değerler geçersiz.
    """
    if type(command) is SetMode:
        if not isinstance(command.mode, FlightMode):
            raise ForbiddenCommand(f"İzinli olmayan mod: {command.mode!r}")
        return _command_long(target_system, DO_SET_MODE, CUSTOM_MODE_FLAG, int(command.mode))
    if type(command) is Takeoff:
        _finite("kalkış irtifası", command.altitude_m)
        if command.altitude_m <= 0:
            raise ForbiddenCommand(f"Kalkış irtifası sıfırdan büyük olmalı: {command.altitude_m}")
        return _command_long(target_system, NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, command.altitude_m)
    if type(command) is ChangeSpeed:
        _finite("hız", command.speed_m_s)
        if command.speed_m_s <= 0:
            raise ForbiddenCommand(f"Hız sıfırdan büyük olmalı: {command.speed_m_s}")
        return _command_long(
            target_system, DO_CHANGE_SPEED, GROUND_SPEED, command.speed_m_s, KEEP_THROTTLE
        )
    if type(command) is PositionTarget:
        _finite("hedef", command.lat, command.lon, command.altitude_m)
        if (
            abs(command.lat) > MAX_LATITUDE
            or abs(command.lon) > MAX_LONGITUDE
            or command.altitude_m <= 0
        ):
            raise ForbiddenCommand(f"Geçersiz hedef: {command}")
        return MavCall(
            "set_position_target_global_int_send",
            (
                0,  # time_boot_ms
                target_system,
                AUTOPILOT_COMPONENT,
                FRAME_RELATIVE_ALT_INT,
                POSITION_ONLY_MASK,
                round(command.lat * DEGE7),
                round(command.lon * DEGE7),
                command.altitude_m,
                *(0,) * 8,  # hız, ivme, yaw, yaw hızı
            ),
        )
    raise ForbiddenCommand(f"Beyaz listede olmayan komut: {type(command).__name__}")
