"""Yapılandırma ve uçtan uca ana döngü (sahte bağlantıyla)."""

from __future__ import annotations

import logging
from pathlib import Path

import pytest
from fakes import Clock, Factory, FakeTransport, battery, ekf, gps, heartbeat, landed, position

from suyla_autonomy.__main__ import format_status, main, run
from suyla_autonomy.config import (
    AppConfig,
    ConfigError,
    ConnectionConfig,
    load_config,
    parse_config,
)
from suyla_autonomy.link import LinkState
from suyla_autonomy.vehicle import VehicleState

REPO_CONFIG = Path(__file__).resolve().parent.parent / "config.yaml"


def test_shipped_config_is_valid_and_local() -> None:
    config = load_config(REPO_CONFIG)

    assert config.connection.address == "tcp:127.0.0.1:5760"
    assert config.telemetry.rate_hz > 0


@pytest.mark.parametrize(
    "address",
    [
        "tcp:192.168.4.1:5760",
        "udp:0.0.0.0:14550",
        "COM3",
        "tcp:localhost:5760",
        "tcp:127.0.0.1:0",
        "tcp:127.0.0.1:70000",
    ],
)
def test_non_local_addresses_are_rejected(address: str) -> None:
    with pytest.raises(ConfigError, match="yalnızca"):
        ConnectionConfig(address=address)


@pytest.mark.parametrize(
    "raw",
    [
        {"connection": {"heartbeat_timeout_s": 0}},
        {"connection": {"reconnect_delay_s": float("nan")}},
        {"connection": {"bilinmeyen": 1}},
        {"connection": {"address": 5}},
        {"telemetry": {"rate_hz": 100}},
        {"telemetry": {"rate_hz": 0.2, "stale_after_s": 2}},
        {"display": {"interval_s": "bir"}},
        {"logging": {"level": "TRACE"}},
        {"mission": {}},
        [1],
    ],
)
def test_invalid_values_are_rejected(raw: object) -> None:
    with pytest.raises(ConfigError):
        parse_config(raw)


def test_status_line_shows_values_and_readiness() -> None:
    vehicle = VehicleState(2.0)
    for message in (heartbeat(armed=True), position(9.4), battery(), gps(), ekf(), landed(2)):
        vehicle.update(message, 1.0)

    line = format_status(LinkState.CONNECTED, vehicle.snapshot(1.0))

    for part in ("LOITER ARMED", "havada", "irtifa 9.4 m", "8.20 V 5.0 A", "GPS 3B (10 uydu)"):
        assert part in line
    assert line.endswith("konum HAZIR")


def test_status_line_uses_dashes_for_unknown_values() -> None:
    line = format_status(LinkState.CONNECTED, VehicleState(2.0).snapshot(1.0))

    assert "batarya -" in line and "GPS -" in line and "konum hazır değil" in line


def test_disconnected_status_shows_no_values() -> None:
    vehicle = VehicleState(2.0)
    vehicle.update(position(), 1.0)

    assert format_status(LinkState.DISCONNECTED, vehicle.snapshot(1.0)) == "kopuk"


def test_run_reports_readiness_and_exits_zero(caplog: pytest.LogCaptureFixture) -> None:
    clock, transport = Clock(), FakeTransport()
    transport.queue = [position(), gps(), ekf()]

    with caplog.at_level(logging.INFO, logger="suyla_autonomy"):
        code = run(AppConfig(), 1.0, Factory(transport), clock, clock.sleep)

    assert code == 0
    assert "Konum hazır" in caplog.text
    assert transport.closed


def test_run_forgets_data_when_the_link_drops(caplog: pytest.LogCaptureFixture) -> None:
    clock, transport = Clock(), FakeTransport()
    transport.queue = [position(), gps(), ekf()]

    def sleep(seconds: float) -> None:
        clock.now += seconds
        if clock.now > 101.0:
            transport.error = "koptu"

    with caplog.at_level(logging.INFO):
        run(AppConfig(), 3.0, Factory(transport), clock, sleep)

    assert "Konum artık hazır değil" in caplog.text
    assert "Bağlantı kapatıldı" in caplog.text
    assert "kopuk" in caplog.messages


def test_run_exits_one_when_never_connected() -> None:
    clock = Clock()

    assert run(AppConfig(), 1.0, Factory(), clock, clock.sleep) == 1


@pytest.mark.parametrize(
    "argv", [["--config", "yok.yaml"], ["--saniye", "-1"], ["--adres", "tcp:10.0.0.1:5760"]]
)
def test_bad_arguments_exit_two(argv: list[str], monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(REPO_CONFIG.parent)

    assert main(argv) == 2
