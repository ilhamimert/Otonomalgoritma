"""Güvenlik kapısı: komutların araca giden **tek** yolu (CLAUDE.md bölüm 3).

- Eski bilgiyle komut yok (kural 6): bağlantı, mod, konum ve batarya taze olmalı.
- Pilot üstündür (kural 3): bizim istemediğimiz bir mod değişikliği (pilot ya da ArduPilot
  failsafe'i) kapıyı **kilitler**; yazılım geri almaya çalışmaz. Kilit yalnız araç yerde ve
  disarm iken operatörce açılır.
- Arm/disarm, motor kesme ve rotor başlatma burada yoktur: yalnız pilotun işidir.

Ayrıca güvenlik ayar dosyasını okur ve araçtaki değerlerle karşılaştırır.
"""

from __future__ import annotations

import logging
import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

from suyla_autonomy.commands import (
    ChangeSpeed,
    Command,
    FlightMode,
    ForbiddenCommand,
    PositionTarget,
    SetMode,
    Takeoff,
)
from suyla_autonomy.config import ConfigError, SafetyConfig
from suyla_autonomy.link import LinkError
from suyla_autonomy.vehicle import Snapshot

logger = logging.getLogger(__name__)

ON_GROUND = "yerde"
IN_AIR = "havada"
LANDED_GRACE_S = 3.0  # arm edilmiş araca bağlanınca "yerde/havada" bilgisi için bekleme
PARAM_TOLERANCE = 1e-3
MAX_PARAM_NAME = 16
PREFLIGHT_MODES = (FlightMode.LOITER.name, FlightMode.GUIDED.name)
# Simülatörde bulunmayan, yalnız gerçek kartta olan ayarlar (simülatörde SERIAL0-7 var).
# Gerçek araç desteği eklenirken bu istisna kaldırılmalıdır.
ABSENT_IN_SIMULATOR = frozenset({"SERIAL8_PROTOCOL"})


class CommandLink(Protocol):
    def send_command(self, command: Command) -> None: ...


@dataclass(frozen=True)
class Decision:
    allowed: bool
    reason: str = ""


class SafetyGate:
    """Komut isteklerini denetler; pilot üstünlüğünü izler."""

    def __init__(self, config: SafetyConfig, link: CommandLink) -> None:
        self._config = config
        self._link = link
        self.locked_reason: str | None = None
        self._requested: str | None = None  # bizim istediğimiz son mod
        self._confirmed = False
        self._last_mode: str | None = None
        self._connected = False
        self._seen_flight = False
        self._first_flight_at: float | None = None

    # --- gözlem ------------------------------------------------------------------------

    def observe(self, snapshot: Snapshot, connected: bool, now: float | None = None) -> None:
        """Her turda çağrılır: mod ve bağlantı değişimlerinden kilidi yönetir.

        Arm edilmiş araca bağlanılınca "yerde mi havada mı" bilgisi telemetriyle birkaç saniye
        sonra gelir; `now` verilirse bu bilgi `LANDED_GRACE_S` kadar beklenir (o sürede komut
        gönderilemez). Süre dolarsa ya da araç yerde değilse kapı kilitlenir.
        """
        if self._connected and not connected:
            if self._requested is not None:
                self._lock("bağlantı koptu")
            self._seen_flight = False
            self._first_flight_at = None
        self._connected = connected
        flight = snapshot.flight
        if not connected or flight is None:
            return
        if not self._seen_flight:
            if flight.armed and snapshot.landed is None and now is not None:
                if self._first_flight_at is None:
                    self._first_flight_at = now
                if now - self._first_flight_at < LANDED_GRACE_S:
                    return
            self._seen_flight = True
            if flight.armed and snapshot.landed != ON_GROUND:
                self._lock("araç arm edilmiş ve yerde olduğu bilinmiyorken bağlanıldı")
        mode = flight.mode
        if self._requested is not None:
            if mode == self._requested:
                self._confirmed = True
            elif self._confirmed or mode != self._last_mode:
                self._lock(f"mod bizim isteğimiz dışında değişti: {mode}")
        self._last_mode = mode

    def release(self, snapshot: Snapshot) -> Decision:
        """Kilidi açar; yalnız araç disarm ve yerdeyken."""
        flight = snapshot.flight
        if flight is None or flight.armed or snapshot.landed != ON_GROUND:
            return self._refuse("kilit yalnız araç disarm ve yerdeyken açılır")
        self.locked_reason = None
        self._requested, self._confirmed = None, False
        logger.info("Güvenlik kilidi açıldı")
        return Decision(True)

    # --- istek ---------------------------------------------------------------------------

    def request(self, command: Command, snapshot: Snapshot) -> Decision:
        """Kurallara uyuyorsa komutu gönderir; uymuyorsa nedenini döndürür ve loglar."""
        problem = self._check(command, snapshot)
        if problem is not None:
            return self._refuse(f"{command}: {problem}")
        try:
            self._link.send_command(command)
        except (LinkError, ForbiddenCommand) as exc:
            return self._refuse(f"{command}: gönderilemedi ({exc})")
        if isinstance(command, SetMode):
            self._requested, self._confirmed = command.mode.name, False
        logger.info("Komut gönderildi: %s", command)
        return Decision(True)

    def preflight(self, snapshot: Snapshot) -> list[str]:
        """Göreve başlamayı engelleyen durumlar (boş liste: hazır)."""
        problems = []
        if not self._connected:
            problems.append("bağlantı yok")
        if self.locked_reason is not None:
            problems.append(f"kilitli: {self.locked_reason}")
        if snapshot.flight is None:
            problems.append("mod bilgisi yok")
        else:
            if not snapshot.flight.armed:
                problems.append("pilot arm etmedi")
            if snapshot.flight.mode not in PREFLIGHT_MODES:
                problems.append(f"mod {snapshot.flight.mode}: LOITER ya da GUIDED olmalı")
        if not snapshot.position_ready:
            problems.append("konum hazır değil")
        problems.extend(self._battery_problem(snapshot))
        return problems

    def _check(self, command: object, snapshot: Snapshot) -> str | None:
        if not self._connected:
            return "bağlantı yok"
        flight = snapshot.flight
        if flight is None or snapshot.position is None or snapshot.battery is None:
            return "telemetri eksik ya da eski"
        if self.locked_reason is not None:
            return f"kapı kilitli ({self.locked_reason})"
        if not self._seen_flight:
            return "aracın yerde mi havada mı olduğu henüz doğrulanmadı"
        if not isinstance(command, SetMode | Takeoff | ChangeSpeed | PositionTarget):
            return "beyaz listede olmayan komut"
        if not flight.armed:
            return "araç arm edilmemiş (arm yalnız pilotun işi)"
        if isinstance(command, SetMode):
            if not isinstance(command.mode, FlightMode):
                return "izinli olmayan mod"
            return None
        guided = FlightMode.GUIDED.name
        if not (self._requested == guided and flight.mode == guided):
            return "yalnız bizim istediğimiz GUIDED modunda"
        if isinstance(command, ChangeSpeed):
            return self._range("hız", command.speed_m_s, self._config.max_speed_m_s)
        problem = self._range("irtifa", command.altitude_m, self._config.max_altitude_m)
        if problem is not None:
            return problem
        if isinstance(command, Takeoff):
            if not snapshot.position_ready:
                return "konum hazır değil"
            return None if snapshot.landed == ON_GROUND else "kalkış yalnız yerden"
        if snapshot.landed != IN_AIR:
            return "hedef yalnız havadayken"
        # Havada GPS kesilirse (Aşama 7, kullanıcı onayı 08.12) EKF'nin göreli konumu yeterli:
        # kaynağı kart üstü Lua betiği akışa geçirir. Kalkış yine 3B GPS ister.
        if not (snapshot.position_ready or snapshot.relative_navigation_ready):
            return "konum hazır değil (GPS'li ya da göreli konum tahmini yok)"
        battery = self._battery_problem(snapshot)
        return battery[0] if battery else None

    def _battery_problem(self, snapshot: Snapshot) -> list[str]:
        battery = snapshot.battery
        if battery is None or battery.voltage_v is None:
            return ["batarya gerilimi bilinmiyor"]
        if battery.voltage_v < self._config.min_voltage_v:
            return [f"batarya düşük: {battery.voltage_v:.2f} V < {self._config.min_voltage_v} V"]
        return []

    @staticmethod
    def _range(name: str, value: float, maximum: float) -> str | None:
        if not (math.isfinite(value) and 0 < value <= maximum):
            return f"{name} 0 ile {maximum:g} arasında olmalı: {value}"
        return None

    def _lock(self, reason: str) -> None:
        if self.locked_reason is None:
            self.locked_reason = reason
            logger.warning("Güvenlik kilidi: %s. Komut gönderimi durdu.", reason)

    @staticmethod
    def _refuse(reason: str) -> Decision:
        logger.warning("Komut reddedildi: %s", reason)
        return Decision(False, reason)


# --- güvenlik ayarları --------------------------------------------------------------------


def load_expected_params(path: Path) -> dict[str, float]:
    """`.parm` dosyasındaki `AD DEĞER` satırlarını okur.

    Raises:
        ConfigError: Dosya okunamadı ya da satır bozuk / yinelenen ad.
    """
    try:
        text = path.read_text(encoding="utf-8-sig")
    except (OSError, UnicodeDecodeError) as exc:
        raise ConfigError(f"Güvenlik ayar dosyası okunamadı: {path} ({exc})") from exc
    expected: dict[str, float] = {}
    for number, line in enumerate(text.splitlines(), start=1):
        if not line.strip() or line.startswith("#"):
            continue
        parts = line.split()
        try:
            name, value = parts[0], float(parts[1])
            if len(parts) != 2 or len(name) > MAX_PARAM_NAME or not math.isfinite(value):
                raise ValueError("biçim AD DEĞER olmalı")
        except (IndexError, ValueError) as exc:
            raise ConfigError(f"{path.name}:{number} bozuk satır: {line!r}") from exc
        if name in expected:
            raise ConfigError(f"{path.name}:{number} yinelenen ayar: {name}")
        expected[name] = value
    if not expected:
        raise ConfigError(f"Güvenlik ayar dosyası boş: {path}")
    return expected


def check_consistency(
    config: SafetyConfig, source_system: int, expected: Mapping[str, float]
) -> list[str]:
    """Yazılım ayarlarıyla ayar dosyasının birbiriyle uyumu (açılışta denetlenir)."""
    problems = []
    if expected.get("MAV_GCS_SYSID") != source_system:
        problems.append(
            f"MAV_GCS_SYSID ({expected.get('MAV_GCS_SYSID')}) connection.source_system "
            f"({source_system}) ile aynı olmalı: yoksa görev yazılımı ölünce failsafe çalışmaz"
        )
    ceiling = expected.get("FENCE_ALT_MAX", math.inf) - expected.get("FENCE_MARGIN", 0.0)
    if config.max_altitude_m > ceiling:
        problems.append(
            f"safety.max_altitude_m ({config.max_altitude_m:g}) uçuş alanı tavanının "
            f"altında olmalı (en çok {ceiling:g})"
        )
    if config.min_voltage_v < expected.get("BATT_LOW_VOLT", 0.0):
        problems.append("safety.min_voltage_v, BATT_LOW_VOLT değerinden küçük olamaz")
    if not 0 < expected.get("WP_SPD", math.inf) <= config.max_speed_m_s:
        problems.append(
            f"WP_SPD ({expected.get('WP_SPD')}) yazılmalı ve safety.max_speed_m_s "
            f"({config.max_speed_m_s:g}) değerini aşmamalı"
        )
    return problems


def check_params(expected: Mapping[str, float], actual: Mapping[str, float]) -> list[str]:
    """Araçtaki ayarlarla beklenenlerin farkları (okunamayanlar dahil).

    `ABSENT_IN_SIMULATOR` içindekiler okunamazsa fark sayılmaz (`unverified_params`); okunup
    yanlışsa yine farktır.
    """
    problems = []
    for name, value in expected.items():
        found = actual.get(name)
        if found is None and name in ABSENT_IN_SIMULATOR:
            continue
        if found is None:
            problems.append(f"{name}: okunamadı (beklenen {value:g})")
        elif not math.isclose(found, value, abs_tol=PARAM_TOLERANCE):
            problems.append(f"{name}: {found:g} (beklenen {value:g})")
    return problems


def unverified_params(expected: Mapping[str, float], actual: Mapping[str, float]) -> list[str]:
    """Simülatörde bulunmadığı için denetlenemeyen ayarlar."""
    return [name for name in expected if name in ABSENT_IN_SIMULATOR and name not in actual]
