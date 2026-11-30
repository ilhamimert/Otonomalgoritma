"""Yapılandırma ve uçtan uca ana döngü (sahte bağlantıyla)."""

from __future__ import annotations

import logging
from pathlib import Path

import pytest
from fakes import (
    Clock,
    Factory,
    FakeTransport,
    battery,
    ekf,
    gps,
    heartbeat,
    landed,
    param,
    position,
)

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


def run_with_params(
    caplog: pytest.LogCaptureFixture, received: dict[str, float], seconds: float = 12.0
) -> FakeTransport:
    clock, transport = Clock(), FakeTransport()
    transport.queue = [param(name, value) for name, value in received.items()]
    with caplog.at_level(logging.INFO):
        run(AppConfig(), seconds, Factory(transport), clock, clock.sleep, {"A": 1.0, "B": 2.0})
    return transport


def test_safety_settings_are_requested_and_confirmed(caplog: pytest.LogCaptureFixture) -> None:
    transport = run_with_params(caplog, {"A": 1.0, "B": 2.0}, 1.0)

    assert transport.param_requests == ["A", "B"]
    assert "Güvenlik ayarları doğrulandı (2 ayar)" in caplog.text
    assert transport.sent == []  # komut gönderilmez


def test_wrong_and_missing_settings_are_reported(caplog: pytest.LogCaptureFixture) -> None:
    transport = run_with_params(caplog, {"A": 5.0})

    assert "UYUMSUZ (2)" in caplog.text
    assert "B: okunamadı" in caplog.text
    assert transport.param_requests.count("B") >= 2  # gelene kadar yinelenir
    assert transport.param_requests.count("A") == 1


def test_inconsistent_settings_stop_the_program(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "x.parm").write_text("MAV_GCS_SYSID 255\n", encoding="utf-8")
    config = tmp_path / "config.yaml"
    config.write_text("safety:\n  param_file: x.parm\n", encoding="utf-8")
    monkeypatch.chdir(tmp_path)

    assert main(["--config", str(config)]) == 2


@pytest.mark.parametrize(
    "raw",
    [
        {"connection": {"source_system": 255}},
        {"connection": {"source_system": 0}},
        {"safety": {"max_altitude_m": 0}},
        {"safety": {"param_file": " "}},
    ],
)
def test_invalid_safety_values_are_rejected(raw: object) -> None:
    with pytest.raises(ConfigError):
        parse_config(raw)
