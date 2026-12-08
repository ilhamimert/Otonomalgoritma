"""Araç durumu: telemetriden toplanır; her bilginin yaşı izlenir.

Güvenlik (CLAUDE.md kural 6): `stale_after_s` süresinden eski bilgi "bilinmiyor" (None) sayılır.
Bağlantı kopunca bütün bilgi silinir.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from suyla_autonomy.link import Message

# ArduCopter/Heli uçuş modları (HEARTBEAT.custom_mode).
MODES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    7: "CIRCLE",
    9: "LAND",
    11: "DRIFT",
    13: "SPORT",
    16: "POSHOLD",
    17: "BRAKE",
    21: "SMART_RTL",
}
ARMED_FLAG = 128  # MAV_MODE_FLAG_SAFETY_ARMED
GCS_TYPE = 6
LANDED = {1: "yerde", 2: "havada", 3: "kalkıyor", 4: "iniyor"}
GPS_3D_FIX = 3
# EKF_STATUS_REPORT bayrakları
EKF_ATTITUDE = 1
EKF_VELOCITY_HORIZ = 2
EKF_POS_HORIZ_REL = 8
EKF_POS_HORIZ_ABS = 16
EKF_POS_VERT_ABS = 32
EKF_CONST_POS_MODE = 128
EKF_UNINITIALIZED = 1024
EKF_REQUIRED = EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_POS_HORIZ_ABS | EKF_POS_VERT_ABS
EKF_BLOCKING = EKF_CONST_POS_MODE | EKF_UNINITIALIZED
# GPS'siz (optik akış, Aşama 7): EKF mutlak yatay konumu bırakır, göreli konumla sürer (SITL'de
# 08.12.2026 görüldü: GPS'li 895, akışla 367).
EKF_RELATIVE_REQUIRED = EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_POS_HORIZ_REL | EKF_POS_VERT_ABS
UNKNOWN_VOLTAGE = 65_535
MM_PER_M = 1000.0
MV_PER_V = 1000.0
CA_PER_A = 100.0
DEGE7 = 1e7


@dataclass(frozen=True)
class Flight:
    mode: str
    armed: bool


@dataclass(frozen=True)
class Position:
    lat: float
    lon: float
    altitude_m: float  # kalkış noktasına göre


@dataclass(frozen=True)
class Battery:
    voltage_v: float | None
    current_a: float | None
    remaining_pct: int | None


@dataclass(frozen=True)
class Gps:
    fix_type: int
    satellites: int | None

    @property
    def has_3d_fix(self) -> bool:
        return self.fix_type >= GPS_3D_FIX


@dataclass(frozen=True)
class Snapshot:
    """Belirli bir andaki durum; None: bilinmiyor ya da eski."""

    flight: Flight | None
    position: Position | None
    battery: Battery | None
    gps: Gps | None
    ekf_flags: int | None
    landed: str | None

    @property
    def position_ready(self) -> bool:
        """Konumlu uçuş için hazır: taze 3B GPS ve EKF mutlak konumu kullanıyor."""
        if self.gps is None or self.ekf_flags is None or self.position is None:
            return False
        flags = self.ekf_flags
        return (
            self.gps.has_3d_fix
            and flags & EKF_REQUIRED == EKF_REQUIRED
            and not flags & EKF_BLOCKING
        )

    @property
    def relative_navigation_ready(self) -> bool:
        """Havada GPS'siz sürüş için yeterli: EKF göreli konum, yatay hız, tutum ve dikey konumu
        geçerli sayıyor, sabit konum modunda değil. Kalkışa yetmez (`position_ready` gerekir)."""
        if self.ekf_flags is None or self.position is None:
            return False
        flags = self.ekf_flags
        return flags & EKF_RELATIVE_REQUIRED == EKF_RELATIVE_REQUIRED and not flags & EKF_BLOCKING


class VehicleState:
    """Mesajları alır; istenen anda tazelik süzgecinden geçmiş `Snapshot` verir."""

    def __init__(self, stale_after_s: float) -> None:
        self._stale_after_s = stale_after_s
        self._values: dict[str, tuple[float, Any]] = {}
        self.params: dict[str, float] = {}  # okunan ayarlar (zamanla eskimez)

    def update(self, message: Message, now: float) -> None:
        data = message.data
        if message.kind == "HEARTBEAT" and data["type"] != GCS_TYPE:
            number = int(data["custom_mode"])
            mode = MODES.get(number, f"MOD {number}")
            self._set("flight", Flight(mode, bool(data["base_mode"] & ARMED_FLAG)), now)
        elif message.kind == "GLOBAL_POSITION_INT":
            position = Position(
                data["lat"] / DEGE7, data["lon"] / DEGE7, data["relative_alt"] / MM_PER_M
            )
            self._set("position", position, now)
        elif message.kind == "SYS_STATUS":
            self._set("battery", _battery(data), now)
        elif message.kind == "GPS_RAW_INT":
            satellites = int(data["satellites_visible"])
            gps = Gps(int(data["fix_type"]), None if satellites == 255 else satellites)
            self._set("gps", gps, now)
        elif message.kind == "EKF_STATUS_REPORT":
            self._set("ekf_flags", int(data["flags"]), now)
        elif message.kind == "PARAM_VALUE":
            self.params[str(data["param_id"])] = float(data["param_value"])
        elif message.kind == "EXTENDED_SYS_STATE":
            self._set("landed", LANDED.get(int(data["landed_state"])), now)

    def clear(self) -> None:
        """Bağlantı koptuğunda bütün bilgi geçersizdir."""
        self._values.clear()
        self.params.clear()

    def snapshot(self, now: float) -> Snapshot:
        return Snapshot(
            flight=self._fresh("flight", now),
            position=self._fresh("position", now),
            battery=self._fresh("battery", now),
            gps=self._fresh("gps", now),
            ekf_flags=self._fresh("ekf_flags", now),
            landed=self._fresh("landed", now),
        )

    def _set(self, key: str, value: Any, now: float) -> None:
        self._values[key] = (now, value)

    def _fresh(self, key: str, now: float) -> Any:
        item = self._values.get(key)
        if item is None or now - item[0] > self._stale_after_s:
            return None
        return item[1]


def _battery(data: dict[str, Any]) -> Battery:
    voltage, current = int(data["voltage_battery"]), int(data["current_battery"])
    remaining = int(data["battery_remaining"])
    return Battery(
        None if voltage == UNKNOWN_VOLTAGE else voltage / MV_PER_V,
        None if current < 0 else current / CA_PER_A,
        None if remaining < 0 else remaining,
    )
