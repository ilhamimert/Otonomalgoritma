"""Görev durum makinesi (Aşama 4): GUIDED'a geç, kalk, rotayı gez, eve dön, in.

`BEKLE → GUIDED → KALKIŞ → (GİDİŞ → BEKLEME)* → EVE DÖNÜŞ → İNİŞ → BİTTİ`

Tespit noktasına dönüş (Aşama 6, yalnız operatör `t` deyince `revisit` ile):
`GİDİŞ/BEKLEME → TESPİT NOKTASINA DÖNÜŞ → TESPİT NOKTASINDA BEKLEME → TARAMAYA DÖNÜŞ → GİDİŞ`.
Dönüş, operatörün istediği andaki konuma yapılır, sonra aynı rota noktasına devam edilir: şeritte
boşluk kalmaz. Helikopter yalnız daha önce bulunduğu bir noktaya, rota irtifasında gider; nesneye
yaklaşmaz (kural 7).

Bu modül kendi başına komut göndermez ve bağlantıya dokunmaz: her turda `step(snapshot, now)`
çağrılır, komutlar yalnızca `SafetyGate.request` üzerinden gider (CLAUDE.md kural 2). Arm ve rotoru
başlatmak yalnız pilotun işidir (kural 3): görev, pilot arm edip rotoru başlattıktan sonra başlar.

Güvenlik davranışı:

- Kapı kilitlenirse (pilot ya da ArduPilot modu değiştirdi) görev **durur** ve hiçbir şey göndermez,
  geri almaya çalışmaz (`PİLOTTA`).
- Bir adım zamanında bitmezse ya da kapı komutu uzun süre reddederse görev LAND ister (`İPTAL:
  İNİŞ`); GUIDED'a hiç geçilemediyse inmeye çalışmaz (hiçbir şey başlamadı).
- Operatör iptali hedef göndermeyi keser ve ayardaki moda geçer (LOITER ya da RTL).
"""

from __future__ import annotations

import logging
import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from enum import Enum
from typing import Protocol

from suyla_autonomy.commands import (
    ChangeSpeed,
    Command,
    FlightMode,
    PositionTarget,
    SetMode,
    Takeoff,
)
from suyla_autonomy.config import MissionConfig, SafetyConfig
from suyla_autonomy.routes import Route
from suyla_autonomy.safety import ON_GROUND, Decision
from suyla_autonomy.vehicle import Position, Snapshot

logger = logging.getLogger(__name__)

EARTH_RADIUS_M = 6_371_000.0
TAKEOFF_CLIMB_M = 0.5  # bunun altındaki irtifada araç henüz kalkmamış sayılır
TAKEOFF_RETRY_S = 5.0  # kalkış komutu kabul edildi ama araç kalkmadıysa bu süre sonra yinelenir
TARGET_RESEND_S = 3.0  # hedef komutu bu aralıkla yinelenir (GUIDED son hedefi tutar; ek güvence)
FENCE_PAD_M = 5.0  # rota noktaları uçuş alanı sınırından bu kadar içeride kalır


class Gate(Protocol):
    """`SafetyGate`in görevin kullandığı yüzü."""

    locked_reason: str | None

    def request(self, command: Command, snapshot: Snapshot) -> Decision: ...

    def preflight(self, snapshot: Snapshot) -> list[str]: ...


class Phase(Enum):
    WAITING = "hazırlık bekleniyor"
    GUIDED = "GUIDED isteniyor"
    TAKEOFF = "kalkış"
    GOTO = "noktaya gidiş"
    HOLD = "bekleme"
    REVISIT = "tespit noktasına dönüş"
    INSPECT = "tespit noktasında bekleme"
    REJOIN = "taramaya dönüş"
    RETURN = "eve dönüş"
    LANDING = "iniş"
    ABORTING = "iptal: iniş"
    DONE = "bitti"
    CANCELLED = "operatör iptal etti"
    PILOT = "pilotta"
    FAILED = "başarısız"
    ABORTED = "iptal edildi (indi)"


TERMINAL = frozenset({Phase.DONE, Phase.CANCELLED, Phase.PILOT, Phase.FAILED, Phase.ABORTED})
ROUTE_PHASES = frozenset({Phase.GOTO, Phase.HOLD})  # rota gezilirken
DETOUR_PHASES = frozenset({Phase.REVISIT, Phase.INSPECT, Phase.REJOIN})  # tespit noktası sapması


class PlanError(ValueError):
    """Kalkış noktası bilinince çıkarılan rota uçuşa uygun değil."""


Prepare = Callable[[Position], Route]  # kalkış noktasından rota; uygun değilse PlanError


@dataclass(frozen=True)
class Outcome:
    phase: Phase
    reason: str
    duration_s: float

    @property
    def success(self) -> bool:
        return self.phase is Phase.DONE


def offset_position(origin: Position, north_m: float, east_m: float) -> tuple[float, float]:
    """Başlangıçtan kuzey/doğu metre kadar ötedeki (enlem, boylam); kısa mesafe yaklaşımı."""
    lat = origin.lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = origin.lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(origin.lat))))
    return lat, lon


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """İki nokta arası yatay mesafe (kısa mesafede yeterli düzlem yaklaşımı)."""
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    y = math.radians(lat2 - lat1)
    return math.hypot(x, y) * EARTH_RADIUS_M


def fence_radius_limit(expected: Mapping[str, float]) -> float:
    """Rota noktalarının en çok ne kadar uzakta olabileceği: yarıçap - marjin - pay."""
    if not expected.get("FENCE_ENABLE", 0.0):
        return math.inf
    radius = expected.get("FENCE_RADIUS", math.inf)
    return radius - expected.get("FENCE_MARGIN", 0.0) - FENCE_PAD_M


def check_plan(
    route: Route, mission: MissionConfig, safety: SafetyConfig, max_radius_m: float
) -> list[str]:
    """Rota ve ayarların güvenlik sınırlarıyla uyumu (açılışta denetlenir; boş liste: uygun)."""
    problems = []
    if not route.waypoints:
        problems.append(f"rota '{route.name}' boş")
    if mission.takeoff_altitude_m > safety.max_altitude_m:
        problems.append(
            f"mission.takeoff_altitude_m ({mission.takeoff_altitude_m:g}) "
            f"safety.max_altitude_m ({safety.max_altitude_m:g}) değerini aşıyor"
        )
    for name, speed in (("mission.speed_m_s", mission.speed_m_s), ("rota hızı", route.speed_m_s)):
        if speed is not None and speed > safety.max_speed_m_s:
            problems.append(
                f"{name} ({speed:g}) safety.max_speed_m_s "
                f"({safety.max_speed_m_s:g}) değerini aşıyor"
            )
    for number, point in enumerate(route.waypoints, start=1):
        if not 0 < point.altitude_m <= safety.max_altitude_m:
            problems.append(
                f"{route.name} nokta {number}: irtifa {point.altitude_m:g} m, "
                f"0 ile {safety.max_altitude_m:g} arasında olmalı"
            )
        away = math.hypot(point.north_m, point.east_m)
        if away > max_radius_m:
            problems.append(
                f"{route.name} nokta {number}: kalkış noktasından {away:.0f} m uzakta, "
                f"en çok {max_radius_m:g} m olmalı"
            )
    return problems


class Mission:
    """Tek bir rotanın görev durum makinesi."""

    def __init__(
        self, route: Route, config: MissionConfig, gate: Gate, prepare: Prepare | None = None
    ) -> None:
        """`prepare` verilirse asıl rota, görev başlarken kalkış noktasından çıkarılır."""
        self.route = route
        self._prepare = prepare
        self._config = config
        self._gate = gate
        self.phase = Phase.WAITING
        self.outcome: Outcome | None = None
        self._home: Position | None = None
        self._index = 0  # sıradaki rota noktası
        self._started: float | None = None
        self._phase_since: float | None = None
        self._last_sent: float | None = None
        self._speed_due = False  # bu bacakta hız henüz istenmedi
        self._takeoff_accepted: float | None = None
        self._refused_since: float | None = None
        self._hold_until = 0.0
        self._abort_reason = ""
        self._last_problems = ""
        self._ready_since: float | None = None
        self._revisit: tuple[float, float] | None = None  # operatörün istediği tespit noktası
        self._rejoin: tuple[float, float] | None = None  # taramadan ayrılınan nokta
        self._inspect_until = 0.0
        self._handlers: dict[Phase, Callable[[Snapshot, float], None]] = {
            Phase.WAITING: self._waiting,
            Phase.GUIDED: self._guided,
            Phase.TAKEOFF: self._takeoff,
            Phase.GOTO: self._goto,
            Phase.HOLD: self._hold,
            Phase.REVISIT: self._revisiting,
            Phase.INSPECT: self._inspecting,
            Phase.REJOIN: self._rejoining,
            Phase.RETURN: self._return,
            Phase.LANDING: self._landing,
            Phase.ABORTING: self._landing,
        }

    @property
    def finished(self) -> bool:
        return self.outcome is not None

    @property
    def home(self) -> Position | None:
        return self._home

    # --- dış arayüz ----------------------------------------------------------------------

    def step(self, snapshot: Snapshot, now: float) -> None:
        """Her turda bir kez çağrılır."""
        if self.finished:
            return
        if self.phase is not Phase.WAITING and self._gate.locked_reason is not None:
            self._finish(
                Phase.PILOT, f"pilot ya da ArduPilot devraldı: {self._gate.locked_reason}", now
            )
            return
        if self._timed_out(now):
            return
        self._handlers[self.phase](snapshot, now)

    def cancel(self, snapshot: Snapshot, now: float) -> None:
        """Operatör iptali: hedef göndermeyi keser, ayardaki moda geçer."""
        if self.finished:
            return
        if self.phase is not Phase.WAITING:
            mode = FlightMode[self._config.cancel_mode]
            decision = self._gate.request(SetMode(mode), snapshot)
            if not decision.allowed:
                logger.warning("İptal modu istenemedi: %s", decision.reason)
        self._finish(Phase.CANCELLED, "operatör iptal etti", now)

    def revisit(self, lat: float, lon: float, snapshot: Snapshot, now: float) -> bool:
        """Operatör `t` dedi: (lat, lon) noktasına rota irtifasında dön ve orada bekle.

        Yalnız rota gezilirken (ya da zaten bir sapmadayken) kabul edilir; kabul edilmezse False.
        """
        if self.finished or self.phase not in ROUTE_PHASES | DETOUR_PHASES:
            logger.warning("Tespit noktasına dönülmedi: görev '%s' aşamasında", self.phase.value)
            return False
        position = snapshot.position
        if position is None:
            logger.warning("Tespit noktasına dönülmedi: konum bilinmiyor")
            return False
        if self.phase in ROUTE_PHASES:
            self._rejoin = (position.lat, position.lon)
        self._revisit = (lat, lon)
        logger.info("Tespit noktasına dönülüyor: %.7f, %.7f", lat, lon)
        self._set_phase(Phase.REVISIT, now)
        return True

    @property
    def target_index(self) -> int:
        """Gidilen (ya da beklenen) rota noktasının sırası."""
        return self._index

    def replace_route(self, route: Route, now: float) -> bool:
        """Rota gezilirken kalan rotayı değiştirir (Aşama 7: GPS kaybında yeniden plan).

        Yalnız rota aşamalarında kabul edilir; yeni rotanın ilk noktasına gidilerek devam edilir.
        """
        if self.finished or self.phase not in ROUTE_PHASES or not route.waypoints:
            return False
        logger.info("Rota değişti: %s", route.description)
        self.route = route
        self._index = 0
        self._set_phase(Phase.GOTO, now)
        return True

    def land(self, reason: str, snapshot: Snapshot, now: float) -> None:
        """Dışarıdan iniş isteği (ör. GPS'siz süre doldu): görev LAND ile biter."""
        if not self.finished:
            self._fail(reason, snapshot, now)

    def resume(self, now: float) -> bool:
        """Tespit noktası sapmasını bitirip taramaya döner; sapmada değilse False."""
        if self.finished or self.phase not in (Phase.REVISIT, Phase.INSPECT):
            return False
        logger.info("Taramaya dönülüyor")
        self._set_phase(Phase.REJOIN, now)
        return True

    # --- aşamalar ------------------------------------------------------------------------

    def _waiting(self, snapshot: Snapshot, now: float) -> None:
        problems = self._gate.preflight(snapshot)
        if snapshot.landed != ON_GROUND:
            problems.append("araç yerde değil")
        if problems:
            self._ready_since = None
            text = "; ".join(problems)
            if text != self._last_problems:
                logger.info("Görev başlamıyor: %s", text)
                self._last_problems = text
            return
        if self._ready_since is None:
            self._ready_since = now
            self._last_problems = ""
            logger.info(
                "Başlama koşulları sağlandı; %.0f sn kesintisiz sürerse başlanacak",
                self._config.ready_hold_s,
            )
        if now - self._ready_since < self._config.ready_hold_s or snapshot.position is None:
            return
        if self._prepare is not None:
            try:
                self.route = self._prepare(snapshot.position)
            except PlanError as exc:  # henüz hiçbir komut gönderilmedi
                self._finish(Phase.FAILED, f"rota uygun değil: {exc}", now)
                return
        self._home = snapshot.position
        self._started = now
        logger.info("Görev başlıyor: rota '%s' (%s)", self.route.name, self.route.description)
        self._set_phase(Phase.GUIDED, now)
        self._send(SetMode(FlightMode.GUIDED), snapshot, now)

    def _guided(self, snapshot: Snapshot, now: float) -> None:
        flight = snapshot.flight
        if flight is not None and flight.mode == FlightMode.GUIDED.name:
            self._set_phase(Phase.TAKEOFF, now)
            self._takeoff(snapshot, now)
            return
        if self._due(now):
            self._send(SetMode(FlightMode.GUIDED), snapshot, now)

    def _takeoff(self, snapshot: Snapshot, now: float) -> None:
        position = snapshot.position
        if position is None:
            return
        target = self._config.takeoff_altitude_m
        if position.altitude_m >= target - self._config.takeoff_tolerance_m:
            logger.info("Kalkış bitti: %.1f m", position.altitude_m)
            self._index = 0
            self._set_phase(Phase.GOTO, now)
            return
        if self._takeoff_accepted is None:
            if self._due(now) and self._send(Takeoff(target), snapshot, now):
                self._takeoff_accepted = now
        elif (
            position.altitude_m < TAKEOFF_CLIMB_M
            and now - self._takeoff_accepted >= TAKEOFF_RETRY_S
        ):
            logger.warning("Araç kalkmadı: kalkış komutu yineleniyor")
            if self._send(Takeoff(target), snapshot, now):
                self._takeoff_accepted = now

    def _goto(self, snapshot: Snapshot, now: float) -> None:
        point = self.route.waypoints[self._index]
        if self._home is None:
            return
        lat, lon = offset_position(self._home, point.north_m, point.east_m)
        radius = self.route.arrival_radius_m
        if self._fly(PositionTarget(lat, lon, point.altitude_m), snapshot, now, radius):
            hold_s = self._config.hold_s if self.route.hold_s is None else self.route.hold_s
            logger.info(
                "Nokta %d/%d'ye varıldı; %.0f sn beklenecek",
                self._index + 1,
                len(self.route.waypoints),
                hold_s,
            )
            self._hold_until = now + hold_s
            self._set_phase(Phase.HOLD, now)

    def _hold(self, snapshot: Snapshot, now: float) -> None:
        if now < self._hold_until:
            return
        self._index += 1
        if self._index < len(self.route.waypoints):
            self._set_phase(Phase.GOTO, now)
        else:
            self._set_phase(Phase.RETURN, now)

    def _detour_target(self, point: tuple[float, float] | None) -> PositionTarget | None:
        if point is None:
            return None
        return PositionTarget(point[0], point[1], self.route.waypoints[self._index].altitude_m)

    def _revisiting(self, snapshot: Snapshot, now: float) -> None:
        target = self._detour_target(self._revisit)
        if target is not None and self._fly(target, snapshot, now, self.route.arrival_radius_m):
            limit = self._config.inspect_timeout_s
            logger.info("Tespit noktasına varıldı; en çok %.0f sn beklenecek", limit)
            self._inspect_until = now + limit
            self._set_phase(Phase.INSPECT, now)

    def _inspecting(self, snapshot: Snapshot, now: float) -> None:
        if now >= self._inspect_until:
            logger.warning("Tespit noktasında bekleme süresi doldu; taramaya dönülüyor")
            self._set_phase(Phase.REJOIN, now)
            return
        target = self._detour_target(self._revisit)
        if target is not None:
            self._fly(target, snapshot, now, self.route.arrival_radius_m)  # konum tutma

    def _rejoining(self, snapshot: Snapshot, now: float) -> None:
        target = self._detour_target(self._rejoin)
        if target is None or self._fly(target, snapshot, now, self.route.arrival_radius_m):
            logger.info("Taramaya dönüldü; nokta %d'ye devam", self._index + 1)
            self._revisit = self._rejoin = None
            self._set_phase(Phase.GOTO, now)

    def _return(self, snapshot: Snapshot, now: float) -> None:
        home = self._home
        if home is None:
            return
        altitude = self.route.return_altitude_m
        if altitude is None:
            altitude = self._config.takeoff_altitude_m
        target = PositionTarget(home.lat, home.lon, altitude)
        if self._fly(target, snapshot, now):
            logger.info("Kalkış noktasına varıldı; iniliyor")
            self._set_phase(Phase.LANDING, now)
            self._send(SetMode(FlightMode.LAND), snapshot, now)

    def _landing(self, snapshot: Snapshot, now: float) -> None:
        flight = snapshot.flight
        if flight is not None and not flight.armed and snapshot.landed == ON_GROUND:
            if self.phase is Phase.ABORTING:
                self._finish(Phase.ABORTED, self._abort_reason, now)
            else:
                self._finish(Phase.DONE, "iniş tamamlandı", now)
            return
        if flight is not None and flight.mode != FlightMode.LAND.name and self._due(now):
            self._send(SetMode(FlightMode.LAND), snapshot, now)

    # --- ortak -----------------------------------------------------------------------------

    def _fly(
        self, target: PositionTarget, snapshot: Snapshot, now: float, radius_m: float | None = None
    ) -> bool:
        """Hedefi gönderir; vardıysa True. Hedef aralıklarla yinelenir.

        `radius_m` verilmezse ayardaki varış yarıçapı kullanılır.
        """
        position = snapshot.position
        if position is None:
            return False
        if self._last_sent is None or now - self._last_sent >= TARGET_RESEND_S:
            # Hız, hedef kabul edildikten **sonra** istenir: GUIDED ilk konum hedefinde hızı
            # ArduPilot'un varsayılanına döndürür; önce gönderilen hız komutu etkisiz kalır.
            accepted = self._send(target, snapshot, now)
            if accepted and self._speed_due:
                speed = ChangeSpeed(self._speed())
                self._speed_due = not self._send(speed, snapshot, now)
        close = distance_m(position.lat, position.lon, target.lat, target.lon)
        high = abs(position.altitude_m - target.altitude_m)
        radius = self._config.arrival_radius_m if radius_m is None else radius_m
        return close <= radius and high <= self._config.altitude_tolerance_m

    def _speed(self) -> float:
        """Rota noktalarına giderken rotanın hızı (tarama), eve dönüşte ve sapmada ayardaki hız."""
        if self.phase is Phase.GOTO and self.route.speed_m_s is not None:
            return self.route.speed_m_s
        return self._config.speed_m_s

    def _send(self, command: Command, snapshot: Snapshot, now: float) -> bool:
        """Komutu kapıdan geçirir; reddedilme uzun sürerse görevi bitirir."""
        self._last_sent = now
        decision = self._gate.request(command, snapshot)
        if decision.allowed:
            self._refused_since = None
            return True
        if self._refused_since is None:
            self._refused_since = now
        elif now - self._refused_since >= self._config.refusal_timeout_s:
            self._fail(f"komut uzun süre reddedildi: {decision.reason}", snapshot, now)
        return False

    def _due(self, now: float) -> bool:
        return self._last_sent is None or now - self._last_sent >= self._config.command_retry_s

    def _limit_s(self) -> float | None:
        config = self._config
        return {
            Phase.GUIDED: config.mode_timeout_s,
            Phase.TAKEOFF: config.takeoff_timeout_s,
            Phase.GOTO: config.leg_timeout_s,
            Phase.REVISIT: config.leg_timeout_s,
            Phase.REJOIN: config.leg_timeout_s,
            Phase.RETURN: config.leg_timeout_s,
            Phase.LANDING: config.landing_timeout_s,
            Phase.ABORTING: config.landing_timeout_s,
        }.get(self.phase)

    def _timed_out(self, now: float) -> bool:
        limit = self._limit_s()
        if limit is None or self._phase_since is None or now - self._phase_since < limit:
            return False
        reason = f"'{self.phase.value}' aşaması {limit:g} sn içinde bitmedi"
        if self.phase is Phase.GUIDED:
            self._finish(Phase.FAILED, reason + " (GUIDED'a geçilemedi)", now)
        elif self.phase is Phase.LANDING:
            self._finish(Phase.FAILED, reason, now)
        elif self.phase is Phase.ABORTING:
            self._finish(Phase.ABORTED, f"{self._abort_reason}; {reason}", now)
        else:
            self._fail(reason, None, now)
        return True

    def _fail(self, reason: str, snapshot: Snapshot | None, now: float) -> None:
        """Bir şey ters gitti: iniş iste (hiçbir şey başlamadıysa yalnız bitir)."""
        logger.error("Görev sorunu: %s", reason)
        if self.phase in (Phase.LANDING, Phase.ABORTING):
            return
        self._abort_reason = reason
        self._set_phase(Phase.ABORTING, now)
        if snapshot is not None:
            self._send(SetMode(FlightMode.LAND), snapshot, now)

    def _set_phase(self, phase: Phase, now: float) -> None:
        if phase is not self.phase:
            logger.info("Görev aşaması: %s", phase.value)
        self.phase = phase
        self._speed_due = phase in (Phase.GOTO, Phase.RETURN, Phase.REVISIT, Phase.REJOIN)
        self._phase_since = now
        self._last_sent = None
        self._refused_since = None

    def _finish(self, phase: Phase, reason: str, now: float) -> None:
        started = self._started if self._started is not None else now
        self.phase = phase
        self.outcome = Outcome(phase, reason, now - started)
        log = logger.info if self.outcome.success else logger.warning
        log("Görev bitti: %s (%s), %.1f sn", phase.value, reason, self.outcome.duration_s)
