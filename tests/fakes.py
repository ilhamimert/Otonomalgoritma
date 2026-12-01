"""Simülatörsüz testler için sahte saat, mesajlar ve bağlantı."""

from __future__ import annotations

import math
from typing import Any

from suyla_autonomy.commands import ChangeSpeed, Command, PositionTarget, SetMode, Takeoff
from suyla_autonomy.link import LinkError, Message
from suyla_autonomy.mission import distance_m
from suyla_autonomy.vehicle import Battery, Flight, Gps, Position, Snapshot


def param(name: str, value: float) -> Message:
    return Message("PARAM_VALUE", {"param_id": name, "param_value": value})


EKF_GOOD = 1 | 2 | 4 | 8 | 16 | 32
EKF_NO_GPS = 1 | 4 | 32 | 128  # sabit konum kipi


class Clock:
    def __init__(self, now: float = 100.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


def heartbeat(mode: int = 5, armed: bool = False, kind: int = 4, autopilot: int = 3) -> Message:
    data = {"type": kind, "autopilot": autopilot, "base_mode": 128 if armed else 0}
    return Message("HEARTBEAT", {**data, "custom_mode": mode})


def position(altitude_m: float = 10.0) -> Message:
    data = {"lat": -353632610, "lon": 1491652300, "relative_alt": int(altitude_m * 1000)}
    return Message("GLOBAL_POSITION_INT", data)


def battery(voltage_mv: int = 8200, current_ca: int = 500, remaining: int = 80) -> Message:
    data = {"voltage_battery": voltage_mv, "current_battery": current_ca}
    return Message("SYS_STATUS", {**data, "battery_remaining": remaining})


def gps(fix: int = 3, satellites: int = 10) -> Message:
    return Message("GPS_RAW_INT", {"fix_type": fix, "satellites_visible": satellites})


def ekf(flags: int = EKF_GOOD) -> Message:
    return Message("EKF_STATUS_REPORT", {"flags": flags})


def landed(state: int = 1) -> Message:
    return Message("EXTENDED_SYS_STATE", {"landed_state": state})


class FakeTransport:
    """Her `poll` çağrısında kuyruktaki mesajları (ve istenirse heartbeat) verir."""

    def __init__(self, alive: bool = True) -> None:
        self.alive = alive
        self.queue: list[Message] = []
        self.error: str | None = None
        self.heartbeats = 0
        self.requests: list[tuple[int, float]] = []
        self.param_requests: list[str] = []
        self.sent: list[Any] = []
        self.closed = False

    def send_heartbeat(self) -> None:
        self.heartbeats += 1

    def request_message(self, message_id: int, rate_hz: float) -> None:
        self.requests.append((message_id, rate_hz))

    def request_param(self, name: str) -> None:
        self.param_requests.append(name)

    def send_command(self, command: Any) -> None:
        self.sent.append(command)

    def poll(self) -> list[Message]:
        if self.error:
            raise LinkError(self.error)
        messages, self.queue = self.queue, []
        return ([heartbeat()] if self.alive else []) + messages

    def close(self) -> None:
        self.closed = True


class Factory:
    """Sırayla verilen bağlantıları döndürür; None ya da boş liste bağlanamama demektir."""

    def __init__(self, *transports: FakeTransport | None) -> None:
        self.items = list(transports)
        self.calls: list[Any] = []

    def __call__(self, config: Any) -> FakeTransport:
        self.calls.append(config.address)
        item = self.items.pop(0) if self.items else None
        if item is None:
            raise LinkError("açılamadı")
        return item


HOME = Position(-35.363261, 149.16523, 0.0)
CLIMB_M_S, DESCENT_M_S = 2.0, 1.0


class FakeHelicopter:
    """Komutları basit fizikle uygular; `send_command` güvenlik kapısının bağlantısıdır."""

    def __init__(self) -> None:
        self.mode = "LOITER"
        self.armed = True
        self.lat, self.lon, self.alt = HOME.lat, HOME.lon, 0.0
        self.voltage = 8.0
        self.speed = 3.0
        self.takeoff_target: float | None = None
        self.target: PositionTarget | None = None
        self.sent: list[Command] = []
        self.ignore_takeoff = False
        self.ignored_modes: set[str] = set()
        self.stuck = False

    def send_command(self, command: Command) -> None:
        self.sent.append(command)
        if isinstance(command, SetMode):
            if command.mode.name not in self.ignored_modes:
                self.mode = command.mode.name
        elif isinstance(command, Takeoff):
            if self.mode == "GUIDED" and not self.ignore_takeoff:
                self.takeoff_target = command.altitude_m
        elif isinstance(command, ChangeSpeed):
            self.speed = command.speed_m_s
        elif isinstance(command, PositionTarget) and self.mode == "GUIDED":
            self.target = command

    def tick(self, dt: float) -> None:
        if self.mode == "LAND":
            self.alt = max(0.0, self.alt - DESCENT_M_S * dt)
            if self.alt == 0.0:
                self.armed = False
            return
        if self.mode != "GUIDED" or self.stuck:
            return
        if self.target is not None:
            self._move_to(self.target, dt)
        elif self.takeoff_target is not None:
            self.alt = min(self.takeoff_target, self.alt + CLIMB_M_S * dt)

    def _move_to(self, target: PositionTarget, dt: float) -> None:
        away = distance_m(self.lat, self.lon, target.lat, target.lon)
        step = self.speed * dt
        if away <= step:
            self.lat, self.lon = target.lat, target.lon
        else:
            fraction = step / away
            self.lat += (target.lat - self.lat) * fraction
            self.lon += (target.lon - self.lon) * fraction
        change = target.altitude_m - self.alt
        self.alt += math.copysign(min(abs(change), CLIMB_M_S * dt), change)

    def snapshot(self) -> Snapshot:
        return Snapshot(
            flight=Flight(self.mode, self.armed),
            position=Position(self.lat, self.lon, self.alt),
            battery=Battery(self.voltage, 5.0, 80),
            gps=Gps(3, 10),
            ekf_flags=EKF_GOOD,
            landed="yerde" if self.alt < 0.2 else "havada",
        )


MODE_NUMBERS = {"STABILIZE": 0, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}


class HelicopterTransport(FakeTransport):
    """Sahte helikopteri gerçek `Link` arkasına koyar: telemetri üretir, komutları ona iletir.

    Her `poll` çağrısı `step_s` saniyelik benzetim ilerletir (`run` döngüsü tur başına bir kez
    çağırır).
    """

    def __init__(self, heli: FakeHelicopter, step_s: float = 0.05) -> None:
        super().__init__()
        self.heli = heli
        self.step_s = step_s
        self.params: dict[str, float] = {}
        self.landed_after_polls = 0  # bu kadar `poll`dan önce yerde/havada bilgisi verilmez
        self._polls = 0

    def request_param(self, name: str) -> None:
        super().request_param(name)
        if name in self.params:
            self.queue.append(param(name, self.params[name]))

    def send_command(self, command: Any) -> None:
        super().send_command(command)
        self.heli.send_command(command)

    def poll(self) -> list[Message]:
        self.heli.tick(self.step_s)
        self._polls += 1
        heli = self.heli
        self.queue += [
            heartbeat(MODE_NUMBERS[heli.mode], heli.armed),
            Message(
                "GLOBAL_POSITION_INT",
                {
                    "lat": round(heli.lat * 1e7),
                    "lon": round(heli.lon * 1e7),
                    "relative_alt": round(heli.alt * 1000),
                },
            ),
            battery(round(heli.voltage * 1000)),
            gps(),
            ekf(),
        ]
        if self._polls > self.landed_after_polls:
            self.queue.append(landed(1 if heli.alt < 0.2 else 2))
        return super().poll()
