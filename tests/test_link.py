"""Bağlantı yaşam döngüsü ve "yalnızca okuma isteği gider" güvencesi."""

from __future__ import annotations

from typing import Any

import pytest
from fakes import Clock, Factory, FakeTransport, heartbeat, position

from suyla_autonomy.config import ConnectionConfig, TelemetryConfig
from suyla_autonomy.link import (
    TELEMETRY_MESSAGES,
    Link,
    LinkError,
    LinkState,
    MavTransport,
)

CONFIG = ConnectionConfig()
TELEMETRY = TelemetryConfig()


def state_of(link: Link) -> LinkState:
    """Tip denetleyicisi durumun adımlar arasında değiştiğini bilsin diye."""
    return link.state


def run(link: Link, clock: Clock, seconds: float, step: float = 0.1) -> None:
    for _ in range(round(seconds / step)):
        link.step(clock.now)
        clock.now += step


def test_connects_on_vehicle_heartbeat_and_requests_telemetry() -> None:
    clock, transport = Clock(), FakeTransport()
    link = Link(CONFIG, TELEMETRY, Factory(transport))

    run(link, clock, 0.5)

    assert link.state is LinkState.CONNECTED
    assert link.connections == 1
    assert {i for i, _ in transport.requests} == set(TELEMETRY_MESSAGES)
    assert all(rate == TELEMETRY.rate_hz for _, rate in transport.requests)


def test_sends_one_heartbeat_per_second() -> None:
    clock, transport = Clock(), FakeTransport()
    link = Link(CONFIG, TELEMETRY, Factory(transport))

    run(link, clock, 5.0)

    assert 4 <= transport.heartbeats <= 6


def test_telemetry_is_requested_again_periodically() -> None:
    clock, transport = Clock(), FakeTransport()
    link = Link(CONFIG, TELEMETRY, Factory(transport))

    run(link, clock, 21.0)

    assert len(transport.requests) == 3 * len(TELEMETRY_MESSAGES)


@pytest.mark.parametrize("message", [heartbeat(kind=6), heartbeat(autopilot=8), position()])
def test_other_senders_do_not_count_as_the_vehicle(message: Any) -> None:
    clock, transport = Clock(), FakeTransport(alive=False)
    transport.queue = [message]
    link = Link(CONFIG, TELEMETRY, Factory(transport))

    run(link, clock, 0.5)

    assert link.state is LinkState.WAITING
    assert transport.requests == []


def test_lost_heartbeat_is_detected_and_it_reconnects() -> None:
    clock = Clock()
    first, second = FakeTransport(), FakeTransport()
    link = Link(CONFIG, TELEMETRY, Factory(first, second))
    run(link, clock, 1.0)

    first.alive = False
    run(link, clock, CONFIG.heartbeat_timeout_s - 0.5)
    assert link.state is LinkState.CONNECTED
    run(link, clock, 1.0)

    assert state_of(link) is LinkState.DISCONNECTED
    assert first.closed
    run(link, clock, CONFIG.reconnect_delay_s + 0.5)
    assert state_of(link) is LinkState.CONNECTED
    assert link.connections == 2


def test_transport_error_drops_the_connection() -> None:
    clock, transport = Clock(), FakeTransport()
    link = Link(CONFIG, TELEMETRY, Factory(transport))
    run(link, clock, 0.5)

    transport.error = "karşı taraf kapattı"
    link.step(clock.now)

    assert state_of(link) is LinkState.DISCONNECTED
    assert transport.closed


def test_failed_attempts_wait_before_retrying() -> None:
    clock, factory = Clock(), Factory()
    link = Link(CONFIG, TELEMETRY, factory)

    run(link, clock, 4.5)

    assert len(factory.calls) == 3  # yaklaşık 0, 2 ve 4. saniye
    assert link.connections == 0


def test_open_connection_without_heartbeat_is_retried() -> None:
    clock = Clock()
    silent, good = FakeTransport(alive=False), FakeTransport()
    link = Link(CONFIG, TELEMETRY, Factory(silent, good))

    run(link, clock, CONFIG.connect_timeout_s + CONFIG.reconnect_delay_s + 1.0)

    assert silent.closed
    assert link.state is LinkState.CONNECTED


class Recorder:
    """`connection.mav` yerine geçer: hangi gönderim yönteminin çağrıldığını kaydeder."""

    def __init__(self) -> None:
        self.calls: list[tuple[str, tuple[Any, ...]]] = []

    def __getattr__(self, name: str) -> Any:
        return lambda *args: self.calls.append((name, args))


class FakeConnection:
    def __init__(self) -> None:
        self.mav = Recorder()
        self.target_system = 1
        self.closed = False

    def recv_match(self, blocking: bool) -> None:
        return None

    def close(self) -> None:
        self.closed = True


def test_only_heartbeat_and_message_requests_ever_leave() -> None:
    clock, connection = Clock(), FakeConnection()
    transport = MavTransport("tcp:127.0.0.1:5760", connection)
    link = Link(CONFIG, TELEMETRY, lambda _: transport)
    link.step(clock.now)
    link.state = LinkState.CONNECTED
    for _ in range(300):
        link.step(clock.now)
        clock.now += 0.1
        link._last_heartbeat = clock.now

    names = {name for name, _ in connection.mav.calls}
    assert names == {"heartbeat_send", "command_long_send"}
    commands = {args[2] for name, args in connection.mav.calls if name == "command_long_send"}
    assert commands == {511}  # yalnızca SET_MESSAGE_INTERVAL
    requested = {args[4] for name, args in connection.mav.calls if name == "command_long_send"}
    assert requested == set(TELEMETRY_MESSAGES)


@pytest.mark.parametrize("message_id", [0, 76, 400, 11])
def test_transport_refuses_to_request_unlisted_messages(message_id: int) -> None:
    transport = MavTransport("tcp:127.0.0.1:5760", FakeConnection())

    with pytest.raises(ValueError):
        transport.request_message(message_id, 4)


def test_peer_closing_the_socket_becomes_an_error() -> None:
    connection = FakeConnection()
    transport = MavTransport("tcp:127.0.0.1:5760", connection)

    def recv_match(blocking: bool) -> None:
        connection.handle_eof()  # type: ignore[attr-defined]

    connection.recv_match = recv_match  # type: ignore[method-assign]

    with pytest.raises(LinkError, match="koptu"):
        transport.poll()


def test_refused_connection_is_a_link_error() -> None:
    with pytest.raises(LinkError):
        MavTransport("tcp:127.0.0.1:1")
