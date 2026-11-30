"""Bağlantı yaşam döngüsü ve "yalnızca okuma isteği gider" güvencesi."""

from __future__ import annotations

from typing import Any

import pytest
from fakes import Clock, Factory, FakeTransport, heartbeat, param, position

from suyla_autonomy.commands import FlightMode, ForbiddenCommand, SetMode
from suyla_autonomy.config import ConnectionConfig, TelemetryConfig
from suyla_autonomy.link import (
    PARAM_BATCH,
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
    transport = MavTransport(CONFIG, connection)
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
    transport = MavTransport(CONFIG, FakeConnection())

    with pytest.raises(ValueError):
        transport.request_message(message_id, 4)


def test_peer_closing_the_socket_becomes_an_error() -> None:
    connection = FakeConnection()
    transport = MavTransport(CONFIG, connection)

    def recv_match(blocking: bool) -> None:
        connection.handle_eof()  # type: ignore[attr-defined]

    connection.recv_match = recv_match  # type: ignore[method-assign]

    with pytest.raises(LinkError, match="koptu"):
        transport.poll()


def test_refused_connection_is_a_link_error() -> None:
    with pytest.raises(LinkError):
        MavTransport(ConnectionConfig(address="tcp:127.0.0.1:1"))


def test_commands_are_refused_until_connected() -> None:
    link = Link(CONFIG, TELEMETRY, Factory())

    with pytest.raises(LinkError, match="bağlantı yok"):
        link.send_command(SetMode(FlightMode.LAND))


def test_command_reaches_the_vehicle_once_connected() -> None:
    clock, transport = Clock(), FakeTransport()
    link = Link(CONFIG, TELEMETRY, Factory(transport))
    run(link, clock, 0.5)

    link.send_command(SetMode(FlightMode.LAND))

    assert transport.sent == [SetMode(FlightMode.LAND)]


def test_transport_sends_only_whitelisted_commands_and_param_reads() -> None:
    connection = FakeConnection()
    transport = MavTransport(CONFIG, connection)

    transport.send_command(SetMode(FlightMode.LAND))
    transport.request_param("FS_OPTIONS")
    with pytest.raises(ForbiddenCommand):
        transport.send_command("arm")  # type: ignore[arg-type]

    names = [name for name, _ in connection.mav.calls]
    assert names == ["command_long_send", "param_request_read_send"]


def test_transport_uses_the_configured_system_id(monkeypatch: pytest.MonkeyPatch) -> None:
    from pymavlink import mavutil

    seen: dict[str, Any] = {}

    def connect(address: str, **kwargs: Any) -> FakeConnection:
        seen.update(kwargs)
        return FakeConnection()

    monkeypatch.setattr(mavutil, "mavlink_connection", connect)

    MavTransport(ConnectionConfig(source_system=245))

    assert seen["source_system"] == 245


def test_parameters_are_requested_in_small_batches_until_all_arrive() -> None:
    clock, transport = Clock(), FakeTransport()
    names = [f"P{i}" for i in range(20)]
    link = Link(CONFIG, TELEMETRY, Factory(transport), names)

    link.step(clock.now)  # bağlantıyı açar
    link.step(clock.now)  # heartbeat alınır, ilk grup istenir
    assert len(transport.param_requests) == PARAM_BATCH

    run(link, clock, 3.0)
    assert set(transport.param_requests) == set(names)  # hiçbiri atlanmadı
    assert not link.params_complete

    transport.queue = [param(name, 1.0) for name in names]
    run(link, clock, 0.2)
    count = len(transport.param_requests)
    run(link, clock, 3.0)

    assert link.params_complete
    assert len(transport.param_requests) == count  # tamamlanınca istek durur


def test_parameters_are_read_again_after_reconnecting() -> None:
    clock = Clock()
    first, second = FakeTransport(), FakeTransport()
    first.queue = [param("P0", 1.0)]
    link = Link(CONFIG, TELEMETRY, Factory(first, second), ["P0"])
    run(link, clock, 0.5)
    assert link.params_complete

    first.error = "koptu"
    run(link, clock, CONFIG.reconnect_delay_s + 0.5)

    assert second.param_requests[:1] == ["P0"]
    assert not link.params_complete
