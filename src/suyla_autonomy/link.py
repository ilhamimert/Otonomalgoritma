"""MAVLink bağlantısı: heartbeat, kopma algılama ve yeniden bağlanma.

Bu modülün araca gönderebildiği **yalnızca iki şey** vardır (CLAUDE.md kural 2, okuma istekleri):

- `HEARTBEAT` ("yer yazılımı burada"),
- `MAV_CMD_SET_MESSAGE_INTERVAL` (yalnızca `TELEMETRY_MESSAGES` listesindeki mesajlar için).

Uçuş komutu, mod değişikliği, parametre yazma ya da RC override burada yoktur.
"""

from __future__ import annotations

import logging
from collections.abc import Callable
from dataclasses import dataclass
from enum import StrEnum
from typing import Any, Protocol

from suyla_autonomy.config import ConnectionConfig, TelemetryConfig

logger = logging.getLogger(__name__)

# İstenebilen telemetri mesajları (mesaj numarası -> ad).
TELEMETRY_MESSAGES = {
    1: "SYS_STATUS",
    24: "GPS_RAW_INT",
    33: "GLOBAL_POSITION_INT",
    193: "EKF_STATUS_REPORT",
    245: "EXTENDED_SYS_STATE",
}
SET_MESSAGE_INTERVAL = 511  # MAV_CMD_SET_MESSAGE_INTERVAL
US_PER_S = 1_000_000
HEARTBEAT_PERIOD_S = 1.0
AUTOPILOT_COMPONENT = 1
GCS_TYPE = 6  # MAV_TYPE_GCS
AUTOPILOT_INVALID = 8  # MAV_AUTOPILOT_INVALID
SOURCE_SYSTEM = 255
SOURCE_COMPONENT = 191  # MAV_COMP_ID_ONBOARD_COMPUTER (görev yazılımı)


class LinkError(RuntimeError):
    """Bağlantı kurulamadı ya da koptu."""


@dataclass(frozen=True)
class Message:
    """Araçtan gelen tek bir MAVLink mesajı."""

    kind: str
    data: dict[str, Any]


class Transport(Protocol):
    """Araca giden yol. Gönderebildikleri bilerek bu kadardır."""

    def send_heartbeat(self) -> None: ...

    def request_message(self, message_id: int, rate_hz: float) -> None: ...

    def poll(self) -> list[Message]: ...

    def close(self) -> None: ...


TransportFactory = Callable[[str], Transport]


class MavTransport:
    """pymavlink üzerinden TCP bağlantısı; yalnızca otopilot bileşeninin mesajlarını verir."""

    def __init__(self, address: str, connection: Any = None) -> None:
        if connection is None:
            try:
                from pymavlink import mavutil

                connection = mavutil.mavlink_connection(
                    address,
                    source_system=SOURCE_SYSTEM,
                    source_component=SOURCE_COMPONENT,
                    retries=1,  # kütüphane beklemesin: yeniden deneme `Link` işidir
                )
            except OSError as exc:
                raise LinkError(f"Bağlanılamadı: {exc}") from exc
        # Karşı taraf kapatınca kütüphane yalnızca ekrana yazıp sürer; hataya çevrilir.
        connection.handle_eof = self._closed_by_peer
        self._connection = connection

    @staticmethod
    def _closed_by_peer() -> None:
        raise ConnectionResetError("bağlantıyı karşı taraf kapattı")

    def send_heartbeat(self) -> None:
        try:
            self._connection.mav.heartbeat_send(GCS_TYPE, AUTOPILOT_INVALID, 0, 0, 0)
        except OSError as exc:
            raise LinkError(f"Heartbeat gönderilemedi: {exc}") from exc

    def request_message(self, message_id: int, rate_hz: float) -> None:
        if message_id not in TELEMETRY_MESSAGES:
            raise ValueError(f"İstenebilen telemetri listesinde yok: {message_id}")
        try:
            self._connection.mav.command_long_send(
                self._connection.target_system,
                AUTOPILOT_COMPONENT,
                SET_MESSAGE_INTERVAL,
                0,
                message_id,
                US_PER_S / rate_hz,
                0,
                0,
                0,
                0,
                0,
            )
        except OSError as exc:
            raise LinkError(f"Telemetri istenemedi: {exc}") from exc

    def poll(self) -> list[Message]:
        messages: list[Message] = []
        try:
            while (raw := self._connection.recv_match(blocking=False)) is not None:
                if raw.get_type() != "BAD_DATA" and raw.get_srcComponent() == AUTOPILOT_COMPONENT:
                    messages.append(Message(raw.get_type(), raw.to_dict()))
        except OSError as exc:
            raise LinkError(f"Bağlantı koptu: {exc}") from exc
        return messages

    def close(self) -> None:
        self._connection.close()


class LinkState(StrEnum):
    DISCONNECTED = "kopuk"
    WAITING = "heartbeat bekleniyor"
    CONNECTED = "bağlı"


class Link:
    """Bağlantının yaşam döngüsü. `step` ana döngüden sık sık çağrılır ve engellemez."""

    def __init__(
        self,
        connection: ConnectionConfig,
        telemetry: TelemetryConfig,
        factory: TransportFactory = MavTransport,
    ) -> None:
        self._config = connection
        self._rate_hz = telemetry.rate_hz
        self._factory = factory
        self._transport: Transport | None = None
        self.state = LinkState.DISCONNECTED
        self._next_attempt = 0.0
        self._opened_at = 0.0
        self._last_heartbeat: float | None = None
        self._last_sent: float | None = None
        self._last_request = 0.0
        self.connections = 0  # kaç kez bağlanıldı

    def heartbeat_age_s(self, now: float) -> float | None:
        return None if self._last_heartbeat is None else now - self._last_heartbeat

    def step(self, now: float) -> list[Message]:
        """Gerekirse bağlanır, heartbeat yollar, gelen mesajları döndürür."""
        if self._transport is None:
            if now >= self._next_attempt:
                self._open(now)
            return []
        try:
            if self._last_sent is None or now - self._last_sent >= HEARTBEAT_PERIOD_S:
                self._transport.send_heartbeat()
                self._last_sent = now
            messages = self._transport.poll()
            if any(self._is_vehicle_heartbeat(m) for m in messages):
                self._on_heartbeat(now)
            due = now - self._last_request >= self._config.request_interval_s
            if self.state is LinkState.CONNECTED and due:
                self._request_telemetry(now)
        except LinkError as exc:
            self._drop(now, str(exc))
            return []
        if self._timed_out(now):
            return []
        return messages

    def close(self) -> None:
        if self._transport is not None:
            self._transport.close()
            self._transport = None
        self.state = LinkState.DISCONNECTED

    @staticmethod
    def _is_vehicle_heartbeat(message: Message) -> bool:
        return (
            message.kind == "HEARTBEAT"
            and message.data.get("type") != GCS_TYPE
            and message.data.get("autopilot") != AUTOPILOT_INVALID
        )

    def _open(self, now: float) -> None:
        try:
            self._transport = self._factory(self._config.address)
        except LinkError as exc:
            logger.debug("%s", exc)
            self._next_attempt = now + self._config.reconnect_delay_s
            return
        self.state = LinkState.WAITING
        self._opened_at = now
        self._last_heartbeat = None
        self._last_sent = None

    def _on_heartbeat(self, now: float) -> None:
        self._last_heartbeat = now
        if self.state is not LinkState.CONNECTED:
            self.state = LinkState.CONNECTED
            self.connections += 1
            logger.info("Bağlandı: %s", self._config.address)
            self._request_telemetry(now)

    def _request_telemetry(self, now: float) -> None:
        assert self._transport is not None
        for message_id in TELEMETRY_MESSAGES:
            self._transport.request_message(message_id, self._rate_hz)
        self._last_request = now

    def _timed_out(self, now: float) -> bool:
        if self.state is LinkState.CONNECTED:
            age = self.heartbeat_age_s(now)
            if age is not None and age > self._config.heartbeat_timeout_s:
                self._drop(now, f"{age:.1f} sn'dir heartbeat yok")
                return True
        elif now - self._opened_at > self._config.connect_timeout_s:
            self._drop(now, "bağlantı açıldı ama heartbeat gelmedi")
            return True
        return False

    def _drop(self, now: float, reason: str) -> None:
        was_connected = self.state is LinkState.CONNECTED
        level = logging.WARNING if was_connected else logging.INFO
        logger.log(level, "Bağlantı kapatıldı: %s", reason)
        self.close()
        self._last_heartbeat = None
        self._next_attempt = now + self._config.reconnect_delay_s
