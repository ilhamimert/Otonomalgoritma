"""Sanal kumanda: yalnızca ArduPilot simülatöründe (SITL) pilotun kumandasını taklit eder.

Simülatöre kumanda bağlı olmadığı için helikopteri bu araç uçurur: stick ile arm, kumanda
anahtarıyla rotoru başlatma (motor interlock), gaz stick'iyle kalkış, LOITER'da bekleme, LAND ile
iniş. `--kare` verilirse beklemeden sonra stickle ileri, sağa, geri ve sola gidip bir kare çizer.
Kumanda sinyallerini simülatörün **kumanda alıcısı girişine** (UDP, 127.0.0.1:5501) gönderir;
MAVLink RC override kullanmaz (güvenlik ayarları onu yok sayar). Testler için yalnız `SIM_`
ayarlarını yazabilir (ör. kumanda sinyalini kesmek). Bunlar CLAUDE.md kural 1'in tek
istisnasıdır. Güvenlik:

- Yalnızca `tcp:127.0.0.1:<port>` adresine bağlanır; UDP de yalnız 127.0.0.1'e gider.
- `SIM_` ile başlamayan ayar yazamaz; simülatör doğrulanmadan hiçbir ayar yazamaz.
- Bağlanınca önce aracın simülatör olduğunu `SIM_` parametresiyle denetler. Değilse parametre
  sorgusu dışında hiçbir şey göndermeden çıkar.
- Görev yazılımı bu aracı kullanmaz.

    .venv\\Scripts\\python.exe tools\\sanal_kumanda.py                 # 10 m, 20 sn bekle, in
    .venv\\Scripts\\python.exe tools\\sanal_kumanda.py --tekrar 10     # Aşama 1 kabul denemesi
    .venv\\Scripts\\python.exe tools\\sanal_kumanda.py --kare 50       # 50 m kenarlı kare

Çıkış kodları: 0 bütün uçuşlar başarılı, 1 en az bir uçuş başarısız, 2 bağlantı/güvenlik reddi.
"""

from __future__ import annotations

import argparse
import io
import logging
import math
import re
import socket
import struct
import sys
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Any, Protocol

from suyla_autonomy.vehicle import EKF_BLOCKING, EKF_REQUIRED, GPS_3D_FIX

logger = logging.getLogger("sanal_kumanda")

DEFAULT_ADDRESS = "tcp:127.0.0.1:5760"
ADDRESS_PATTERN = re.compile(r"tcp:127\.0\.0\.1:(\d{1,5})")
MAX_PORT = 65_535
SIM_PARAM = "SIM_SPEEDUP"  # yalnızca simülatörde bulunan bir parametre
INTERLOCK_OPTION = 32  # RCx_OPTION: motor interlock
OPTION_CHANNELS = range(5, 17)
RC_CHANNEL_COUNT = 16  # simülatörün UDP kumanda paketi: 16 x uint16 (little endian)
RELEASE = 0  # bu kanalın değerini değiştirme
SIM_HOST = "127.0.0.1"
DEFAULT_RC_PORT = 5501  # SITL örnek 0
SIM_PREFIX = "SIM_"
PWM_LOW, PWM_MID, PWM_HIGH = 1000, 1500, 2000
CLIMB_PWM = 1750
TILT_PWM = 150  # kare uçuşunda roll/pitch stickinin ortadan sapması
LEG_TIMEOUT_S = 90.0  # bir kenar bu sürede bitmezse uçuş başarısız sayılır
BRAKE_S = 4.0  # kenar sonunda stickler ortada: LOITER frenlesin
MAX_SQUARE_M = 100.0
# Kenarlar (ad, roll yönü, pitch yönü). Pitch düşük = ileri, roll yüksek = sağ.
SQUARE_LEGS = (("ileri", 0, -1), ("sağ", 1, 0), ("geri", 0, 1), ("sol", -1, 0))
STICK_LOW_LIMIT, STICK_HIGH_LIMIT = 1100, 1900
TICK_S = 0.1
HEARTBEAT_PERIOD_S = 1.0
PARAM_TIMEOUT_S = 3.0
ARM_HOLD_S = 3.0  # ArduPilot stick ile arm için 2 sn ister
ARM_PAUSE_S = 1.0
RUNUP_MARGIN_S = 2.0
MODE_TIMEOUT_S = 15.0
MODE_RESEND_S = 1.0  # onaylanmayan mod komutu bu aralıkla yinelenir
READY_TIMEOUT_S = 150.0  # GPS ve konum tahmininin oturması için
LOITER, LAND = 5, 9  # ArduCopter/Heli custom_mode
ARMED_FLAG = 128  # MAV_MODE_FLAG_SAFETY_ARMED
GCS_TYPE = 6  # MAV_TYPE_GCS
ON_GROUND = 1  # MAV_LANDED_STATE_ON_GROUND
EARTH_RADIUS_M = 6_371_000.0
MM_PER_M = 1000.0
# Telemetri: ArduPilot ancak istenirse gönderir (mesaj numarası -> saniyede kaç kez).
# GLOBAL_POSITION_INT, EXTENDED_SYS_STATE, GPS_RAW_INT, EKF_STATUS_REPORT, SYS_STATUS (batarya)
TELEMETRY_RATES_HZ = {33: 5.0, 245: 2.0, 24: 2.0, 193: 2.0, 1: 2.0}
MV_PER_V = 1000.0
SET_MESSAGE_INTERVAL = 511  # MAV_CMD_SET_MESSAGE_INTERVAL
US_PER_S = 1_000_000
DEGE7 = 1e7

Message = tuple[str, dict[str, Any]]


class RefusedError(RuntimeError):
    """Bağlantı reddedildi: adres yerel değil ya da araç simülatör değil."""


class FlightError(RuntimeError):
    """Uçuş senaryosunun bir adımı zamanında tamamlanmadı."""


class Link(Protocol):
    """Simülatörle konuşan en küçük arayüz (testlerde sahte helikopter kullanılır)."""

    def request_param(self, name: str) -> None: ...

    def send_rc(self, channels: Sequence[int]) -> None: ...

    def set_mode(self, mode: int) -> None: ...

    def send_heartbeat(self) -> None: ...

    def set_param(self, name: str, value: float) -> None: ...

    def request_telemetry(self, message_id: int, rate_hz: float) -> None: ...

    def poll(self) -> list[Message]: ...


def check_address(address: str) -> str:
    """Yalnızca bu bilgisayardaki simülatör adresini kabul eder."""
    match = ADDRESS_PATTERN.fullmatch(address)
    if match is None or not 1 <= int(match.group(1)) <= MAX_PORT:
        raise RefusedError(f"Yalnızca tcp:127.0.0.1:<port> kabul edilir: {address!r}")
    return address


@dataclass
class VehicleState:
    """Telemetriden okunan durum."""

    armed: bool = False
    mode: int | None = None
    altitude_m: float | None = None
    lat: float | None = None
    lon: float | None = None
    landed_state: int | None = None
    gps_fix: int = 0
    ekf_flags: int = 0
    battery_v: float | None = None
    texts: list[str] = field(default_factory=list)  # ArduPilot iletileri
    params: dict[str, float] = field(default_factory=dict)

    def update(self, kind: str, data: dict[str, Any]) -> None:
        if kind == "HEARTBEAT" and data.get("type") != GCS_TYPE:
            self.armed = bool(data["base_mode"] & ARMED_FLAG)
            self.mode = int(data["custom_mode"])
        elif kind == "GLOBAL_POSITION_INT":
            self.altitude_m = data["relative_alt"] / MM_PER_M
            self.lat, self.lon = data["lat"] / DEGE7, data["lon"] / DEGE7
        elif kind == "GPS_RAW_INT":
            self.gps_fix = int(data["fix_type"])
        elif kind == "EKF_STATUS_REPORT":
            self.ekf_flags = int(data["flags"])
        elif kind == "SYS_STATUS":
            self.battery_v = data["voltage_battery"] / MV_PER_V
        elif kind == "EXTENDED_SYS_STATE":
            self.landed_state = int(data["landed_state"])
        elif kind == "PARAM_VALUE":
            self.params[str(data["param_id"])] = float(data["param_value"])
        elif kind == "STATUSTEXT":
            self.texts.append(str(data["text"]))
            logger.info("ArduPilot: %s", data["text"])

    @property
    def position_ready(self) -> bool:
        """3B GPS var ve EKF mutlak konumu kullanıyor (görev yazılımıyla aynı kural)."""
        flags = self.ekf_flags
        return (
            self.lat is not None
            and self.gps_fix >= GPS_3D_FIX
            and flags & EKF_REQUIRED == EKF_REQUIRED
            and not flags & EKF_BLOCKING
        )


def encode_rc(channels: Sequence[int]) -> bytes:
    """16 kanallık simülatör kumanda paketi."""
    if len(channels) != RC_CHANNEL_COUNT:
        raise ValueError(f"{RC_CHANNEL_COUNT} kanal bekleniyordu: {len(channels)}")
    return struct.pack(f"<{RC_CHANNEL_COUNT}H", *channels)


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Kısa mesafede yeterli düzlem yaklaşımı."""
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    y = math.radians(lat2 - lat1)
    return EARTH_RADIUS_M * math.hypot(x, y)


@dataclass(frozen=True)
class Plan:
    altitude_m: float
    hold_s: float
    square_m: float = 0.0  # 0: kare çizilmez


@dataclass
class Result:
    success: bool
    reason: str = ""
    climb_s: float | None = None
    max_altitude_m: float = 0.0
    drift_m: float = 0.0
    altitude_error_m: float = 0.0
    landing_s: float | None = None
    legs_m: list[float] = field(default_factory=list)
    return_error_m: float | None = None


class VirtualTransmitter:
    """Kumandanın sticklerini ve interlock anahtarını tutar; her adımda simülatöre gönderir."""

    def __init__(
        self,
        link: Link,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.link = link
        self.clock = clock
        self.sleep = sleep
        self.state = VehicleState()
        self.interlock_channel: int | None = None
        self.throttle = PWM_LOW
        self.yaw = PWM_MID
        self.interlock = False
        self.roll = PWM_MID
        self.pitch = PWM_MID
        self._simulator_verified = False
        self._last_heartbeat: float | None = None

    # --- güvenlik denetimleri (yalnızca parametre sorgusu gönderir) -----------------------

    def read_param(self, name: str) -> float | None:
        self.link.request_param(name)
        deadline = self.clock() + PARAM_TIMEOUT_S
        while self.clock() < deadline:
            self._receive()
            if name in self.state.params:
                return self.state.params[name]
            self.sleep(TICK_S)
        return None

    def verify_simulator(self) -> None:
        if self.read_param(SIM_PARAM) is None:
            raise RefusedError(
                f"Araçta {SIM_PARAM} parametresi yok: simülatör değil. Hiçbir komut gönderilmedi."
            )
        self._simulator_verified = True

    def set_sim_param(self, name: str, value: float) -> None:
        """Yalnız doğrulanmış simülatörde ve yalnız `SIM_` ayarı yazar (test için)."""
        if not self._simulator_verified:
            raise RefusedError("Simülatör doğrulanmadan ayar yazılamaz")
        if not name.startswith(SIM_PREFIX):
            raise RefusedError(f"Yalnız {SIM_PREFIX} ayarı yazılabilir: {name}")
        self.link.set_param(name, value)

    def find_interlock_channel(self) -> int:
        for channel in OPTION_CHANNELS:
            if self.read_param(f"RC{channel}_OPTION") == INTERLOCK_OPTION:
                self.interlock_channel = channel
                return channel
        raise RefusedError("Motor interlock kanalı bulunamadı (RCx_OPTION = 32)")

    # --- kumanda -----------------------------------------------------------------------

    def channels(self) -> list[int]:
        """Roll, pitch, gaz ve yaw stick'te; interlock anahtarı; diğerlerine dokunulmaz."""
        if self.interlock_channel is None:
            raise RuntimeError("Önce find_interlock_channel çağrılmalı")
        values = [RELEASE] * RC_CHANNEL_COUNT
        values[0], values[1] = self.roll, self.pitch
        values[2], values[3] = self.throttle, self.yaw
        values[self.interlock_channel - 1] = PWM_HIGH if self.interlock else PWM_LOW
        return values

    def set_sticks(self, throttle: int, yaw: int = PWM_MID, interlock: bool | None = None) -> None:
        self.throttle, self.yaw = throttle, yaw
        if interlock is not None:
            self.interlock = interlock

    def hold(self, seconds: float, until: Callable[[VehicleState], bool] | None = None) -> bool:
        """Stickleri tutar; koşul sağlanırsa True, süre dolarsa False döner."""
        deadline = self.clock() + seconds
        while self.clock() < deadline:
            self._step()
            if until is not None and until(self.state):
                return True
            self.sleep(TICK_S)
        return False

    def require(self, label: str, seconds: float, until: Callable[[VehicleState], bool]) -> None:
        if not self.hold(seconds, until):
            raise FlightError(f"{label}: {seconds:.0f} sn içinde olmadı")

    def change_mode(self, mode: int) -> None:
        """Mod komutunu gönderir; HEARTBEAT onaylayana kadar aralıklarla yineler."""
        deadline = self.clock() + MODE_TIMEOUT_S
        while self.clock() < deadline:
            self.link.set_mode(mode)
            if self.hold(MODE_RESEND_S, lambda s: s.mode == mode):
                return
        raise FlightError(f"mod {mode}: {MODE_TIMEOUT_S:.0f} sn içinde olmadı")

    def _step(self) -> None:
        now = self.clock()
        if self._last_heartbeat is None or now - self._last_heartbeat >= HEARTBEAT_PERIOD_S:
            self.link.send_heartbeat()
            self._last_heartbeat = now
        self.link.send_rc(self.channels())
        self._receive()

    def _receive(self) -> None:
        for kind, data in self.link.poll():
            self.state.update(kind, data)

    # --- senaryo ------------------------------------------------------------------------

    def arm(self, timeout_s: float) -> None:
        """Gaz altta, yaw sağda: ArduPilot ön kontrolleri geçene kadar aralıklarla dener."""
        deadline = self.clock() + timeout_s
        while self.clock() < deadline:
            self.set_sticks(PWM_LOW, PWM_HIGH, interlock=False)
            if self.hold(ARM_HOLD_S, lambda s: s.armed):
                self.set_sticks(PWM_LOW)
                return
            self.set_sticks(PWM_LOW)
            self.hold(ARM_PAUSE_S)
        raise FlightError(f"arm: {timeout_s:.0f} sn içinde olmadı (ön kontroller geçmedi)")

    def prepare(self, runup_s: float) -> None:
        """Pilotun işi: konum hazır olunca LOITER'da stick ile arm eder, rotoru tam devire çıkarır.

        Tırmanmaz; gaz stick'i altta kalır. Sonrasını (kalkış) görev yazılımı yapabilir.
        """
        self.set_sticks(PWM_LOW, interlock=False)
        logger.info("GPS ve konum tahmini bekleniyor")
        self.require("konum hazır", READY_TIMEOUT_S, lambda s: s.position_ready)
        self.change_mode(LOITER)
        self.arm(90)
        logger.info("Arm edildi; rotor başlatılıyor (%.0f sn)", runup_s)
        self.set_sticks(PWM_LOW, interlock=True)
        self.hold(runup_s + RUNUP_MARGIN_S)
        if not self.state.armed:
            raise FlightError("rotor hızlanırken disarm oldu")

    def take_off(self, plan: Plan, runup_s: float, result: Result) -> None:
        """Hazırlığı bekler, stick ile arm eder, rotoru başlatır ve `plan.altitude_m`'ye çıkar."""
        self.set_sticks(PWM_LOW, interlock=False)
        logger.info("GPS ve konum tahmini bekleniyor")
        self.require("konum hazır", READY_TIMEOUT_S, lambda s: s.position_ready)
        self.change_mode(LOITER)
        self.arm(90)
        logger.info("Arm edildi; rotor başlatılıyor (%.0f sn)", runup_s)
        self.set_sticks(PWM_LOW, interlock=True)
        self.hold(runup_s + RUNUP_MARGIN_S)
        if not self.state.armed:
            raise FlightError("rotor hızlanırken disarm oldu")

        started = self.clock()
        self.set_sticks(CLIMB_PWM, interlock=True)
        self.require(
            f"{plan.altitude_m:.0f} m'ye çıkış",
            60,
            lambda s: s.altitude_m is not None and s.altitude_m >= plan.altitude_m,
        )
        result.climb_s = self.clock() - started
        logger.info("%.1f m'ye %.1f sn'de çıkıldı; bekleniyor", plan.altitude_m, result.climb_s)
        self.set_sticks(PWM_MID, interlock=True)

    def fly(self, plan: Plan, runup_s: float) -> Result:
        result = Result(success=False)
        self.take_off(plan, runup_s, result)
        origin = (self.state.lat, self.state.lon)
        hold_start_alt = self.state.altitude_m or 0.0

        def track(state: VehicleState) -> bool:
            if not state.armed:
                raise FlightError("havada beklerken disarm oldu")
            if state.altitude_m is not None:
                result.max_altitude_m = max(result.max_altitude_m, state.altitude_m)
                error = abs(state.altitude_m - hold_start_alt)
                result.altitude_error_m = max(result.altitude_error_m, error)
            if None not in origin and state.lat is not None and state.lon is not None:
                lat0, lon0 = origin
                assert lat0 is not None and lon0 is not None
                drift = distance_m(lat0, lon0, state.lat, state.lon)
                result.drift_m = max(result.drift_m, drift)
            return False

        self.hold(plan.hold_s, track)
        if plan.square_m:
            self.fly_square(plan.square_m, result)
        self.land(result)
        result.success = True
        return result

    def fly_square(self, side_m: float, result: Result) -> None:
        """Burnun baktığı yöne göre ileri, sağ, geri, sol: her kenarda `side_m` gider."""
        start = self._here()
        for name, roll, pitch in SQUARE_LEGS:
            leg_start = self._here()
            logger.info("Kare: %s %.0f m", name, side_m)
            self.roll, self.pitch = PWM_MID + roll * TILT_PWM, PWM_MID + pitch * TILT_PWM

            def far_enough(state: VehicleState, origin: tuple[float, float] = leg_start) -> bool:
                if not state.armed:
                    raise FlightError("kare uçarken disarm oldu")
                if state.lat is None or state.lon is None:
                    return False
                return distance_m(*origin, state.lat, state.lon) >= side_m

            try:
                self.require(f"{name} kenarı", LEG_TIMEOUT_S, far_enough)
            finally:
                self.roll = self.pitch = PWM_MID
            self.hold(BRAKE_S)
            result.legs_m.append(distance_m(*leg_start, *self._here()))
        result.return_error_m = distance_m(*start, *self._here())
        logger.info(
            "Kare bitti: kenarlar %s m, başlangıca uzaklık %.1f m",
            ", ".join(f"{leg:.0f}" for leg in result.legs_m),
            result.return_error_m,
        )

    def _here(self) -> tuple[float, float]:
        if self.state.lat is None or self.state.lon is None:
            raise FlightError("konum bilgisi yok")
        return self.state.lat, self.state.lon

    def land(self, result: Result | None = None) -> None:
        """LAND moduna geçer, inip disarm olana kadar bekler; olmazsa stick ile disarm eder."""
        started = self.clock()
        self.roll = self.pitch = PWM_MID
        if not self.state.armed:  # yerde ve arm edilmemiş: rotor anahtarı açılmaz
            self.set_sticks(PWM_LOW, interlock=False)
            self.hold(ARM_PAUSE_S)
            return
        self.set_sticks(PWM_MID, interlock=True)
        self.change_mode(LAND)
        self.require("iniş", 120, lambda s: not s.armed or s.landed_state == ON_GROUND)
        if result is not None:
            result.landing_s = self.clock() - started
        self.set_sticks(PWM_LOW, PWM_LOW, interlock=False)
        self.require("disarm", 20, lambda s: not s.armed)
        self.set_sticks(PWM_LOW, interlock=False)
        self.hold(ARM_PAUSE_S)


class MavLink:
    """pymavlink bağlantısı ve UDP kumanda çıkışı. Yalnız bu bilgisayardaki simülatör."""

    def __init__(
        self, address: str, heartbeat_timeout_s: float = 30.0, rc_port: int = DEFAULT_RC_PORT
    ) -> None:
        from pymavlink import mavutil

        self._conn: Any = mavutil.mavlink_connection(
            check_address(address), source_system=255, source_component=190
        )
        if self._conn.wait_heartbeat(timeout=heartbeat_timeout_s) is None:
            raise RefusedError(f"{address} adresinden heartbeat gelmedi")
        self._rc_target = (SIM_HOST, rc_port)
        self._rc_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def _target(self) -> tuple[int, int]:
        return self._conn.target_system, self._conn.target_component

    def request_param(self, name: str) -> None:
        self._conn.mav.param_request_read_send(*self._target(), name.encode(), -1)

    def send_rc(self, channels: Sequence[int]) -> None:
        self._rc_socket.sendto(encode_rc(channels), self._rc_target)

    def set_param(self, name: str, value: float) -> None:
        # MAV_PARAM_TYPE_REAL32 = 9; ArduPilot türü kendi tanımından dönüştürür.
        self._conn.mav.param_set_send(*self._target(), name.encode("ascii"), value, 9)

    def set_mode(self, mode: int) -> None:
        self._conn.mav.set_mode_send(self._conn.target_system, 1, mode)

    def send_heartbeat(self) -> None:
        self._conn.mav.heartbeat_send(GCS_TYPE, 8, 0, 0, 0)

    def request_telemetry(self, message_id: int, rate_hz: float) -> None:
        interval_us = US_PER_S / rate_hz
        self._conn.mav.command_long_send(
            *self._target(), SET_MESSAGE_INTERVAL, 0, message_id, interval_us, 0, 0, 0, 0, 0
        )

    def poll(self) -> list[Message]:
        messages: list[Message] = []
        while (message := self._conn.recv_match(blocking=False)) is not None:
            kind = message.get_type()
            if kind != "BAD_DATA":
                messages.append((kind, message.to_dict()))
        return messages


def _setup(link: Link, tx: VirtualTransmitter) -> float:
    """Simülatörü doğrular, telemetriyi ister; rotor hızlanma süresini (sn) döndürür."""
    tx.verify_simulator()
    channel = tx.find_interlock_channel()
    for message_id, rate_hz in TELEMETRY_RATES_HZ.items():
        link.request_telemetry(message_id, rate_hz)
    runup = tx.read_param("H_RSC_RUNUP_TIME") or 10.0
    logger.info("Simülatör doğrulandı; interlock kanalı %d, rotor hızlanma %.0f sn", channel, runup)
    return runup


def hold_for_software(link: Link, transmitter: VirtualTransmitter | None = None) -> int:
    """Pilot rolü: arm eder, rotoru çalıştırır, kumandayı sürdürür; Ctrl+C ile iner.

    Görev yazılımı (`python -m suyla_autonomy --gorev ...`) bu sırada kalkışı ve uçuşu yapar.
    """
    tx = transmitter or VirtualTransmitter(link)
    runup = _setup(link, tx)
    try:
        tx.prepare(runup)
        logger.info("Rotor hazır. Görev yazılımını başlatın; çıkmak için Ctrl+C (araç iner)")
        while True:
            tx.hold(1.0)
    except KeyboardInterrupt:
        logger.info("Durduruldu; iniliyor")
        code = 0
    except FlightError as exc:
        logger.error("Hazırlık başarısız: %s; iniş deneniyor", exc)
        code = 1
    try:
        tx.land()
    except FlightError as exc:
        logger.error("İniş başarısız: %s", exc)
        return 1
    return code


def run(link: Link, plan: Plan, repeats: int, transmitter: VirtualTransmitter | None = None) -> int:
    tx = transmitter or VirtualTransmitter(link)
    runup = _setup(link, tx)
    successes = 0
    for number in range(1, repeats + 1):
        logger.info("--- Uçuş %d/%d ---", number, repeats)
        try:
            result = tx.fly(plan, runup)
        except FlightError as exc:
            result = Result(success=False, reason=str(exc))
            logger.error("Uçuş %d başarısız: %s; iniş deneniyor", number, exc)
            try:
                tx.land()
            except FlightError as land_exc:
                logger.error("Kurtarma inişi de başarısız: %s", land_exc)
                break
        if result.success:
            successes += 1
            logger.info(
                "Uçuş %d başarılı: çıkış %.1f sn, en yüksek %.1f m, bekleme sapması yatay %.1f m "
                "dikey %.1f m, iniş %.1f sn",
                number,
                result.climb_s or 0.0,
                result.max_altitude_m,
                result.drift_m,
                result.altitude_error_m,
                result.landing_s or 0.0,
            )
    logger.info("Sonuç: %d/%d uçuş başarılı", successes, repeats)
    return 0 if successes == repeats else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="sanal_kumanda", description=__doc__.splitlines()[0])
    parser.add_argument("--adres", default=DEFAULT_ADDRESS, help="yalnızca tcp:127.0.0.1:<port>")
    parser.add_argument("--irtifa", type=float, default=10.0, help="kalkış irtifası (m)")
    parser.add_argument("--bekle", type=float, default=20.0, help="havada bekleme (sn)")
    parser.add_argument("--tekrar", type=int, default=1, help="art arda uçuş sayısı")
    parser.add_argument("--kare", type=float, default=0.0, help="kare kenarı (m); 0: yok")
    parser.add_argument(
        "--hazirla",
        action="store_true",
        help="yalnız arm et ve rotoru çalıştır, kumandayı sürdür (yazılım uçurur); Ctrl+C iner",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if isinstance(stream, io.TextIOWrapper):
            stream.reconfigure(encoding="utf-8", errors="replace")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    args = build_parser().parse_args(argv)
    if not (
        0 < args.irtifa <= 100
        and 0 <= args.bekle <= 600
        and 1 <= args.tekrar <= 100
        and 0 <= args.kare <= MAX_SQUARE_M
    ):
        logger.error("Geçersiz değer: irtifa 0-100 m, bekle 0-600 sn, tekrar 1-100, kare 0-100 m")
        return 2
    try:
        link = MavLink(check_address(args.adres))
        if args.hazirla:
            return hold_for_software(link)
        return run(link, Plan(args.irtifa, args.bekle, args.kare), args.tekrar)
    except (RefusedError, OSError) as exc:
        logger.error("Bağlantı reddedildi: %s", exc)
        return 2


if __name__ == "__main__":
    sys.exit(main())
