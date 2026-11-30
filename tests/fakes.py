"""Simülatörsüz testler için sahte saat, mesajlar ve bağlantı."""

from __future__ import annotations

from typing import Any

from suyla_autonomy.link import LinkError, Message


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
