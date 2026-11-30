"""Komut satırı girişi: `python -m suyla_autonomy`.

Aşama 3: araca bağlanır, durumunu yazar ve güvenlik ayarlarını denetler. Güvenlik kapısı yalnız
gözler; bu sürümde **uçuş komutu üreten kod yoktur**.
`Ctrl+C` ile çıkılır. Çıkış kodları: 0 en az bir kez bağlanıldı, 1 hiç bağlanılamadı,
2 yapılandırma/argüman hatası.
"""

from __future__ import annotations

import argparse
import io
import logging
import sys
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import replace
from pathlib import Path

from suyla_autonomy.config import AppConfig, ConfigError, load_config
from suyla_autonomy.link import Link, LinkState, MavTransport, TransportFactory
from suyla_autonomy.safety import (
    SafetyGate,
    check_consistency,
    check_params,
    load_expected_params,
    unverified_params,
)
from suyla_autonomy.vehicle import Snapshot, VehicleState

logger = logging.getLogger("suyla_autonomy")

LOOP_SLEEP_S = 0.05
DEFAULT_CONFIG = Path("config.yaml")
UNKNOWN = "-"
PARAM_TIMEOUT_S = 10.0  # ayarlar bu sürede okunamazsa eksikler bildirilir

Clock = Callable[[], float]


def format_status(link: LinkState, snapshot: Snapshot) -> str:
    """Tek satırlık durum özeti; bilinmeyen ya da eski bilgi `-`."""
    if link is not LinkState.CONNECTED:
        return f"{link.value}"
    parts = [link.value]
    flight = snapshot.flight
    parts.append(
        UNKNOWN if flight is None else f"{flight.mode} {'ARMED' if flight.armed else 'disarmed'}"
    )
    parts.append(snapshot.landed or UNKNOWN)
    position = snapshot.position
    if position is None:
        parts.append("irtifa - | konum -")
    else:
        parts.append(
            f"irtifa {position.altitude_m:.1f} m | konum {position.lat:.6f}, {position.lon:.6f}"
        )
    battery = snapshot.battery
    if battery is None or battery.voltage_v is None:
        parts.append("batarya -")
    else:
        current = "" if battery.current_a is None else f" {battery.current_a:.1f} A"
        parts.append(f"batarya {battery.voltage_v:.2f} V{current}")
    gps = snapshot.gps
    if gps is None:
        parts.append("GPS -")
    else:
        fix = "3B" if gps.has_3d_fix else "yok"
        satellites = UNKNOWN if gps.satellites is None else str(gps.satellites)
        parts.append(f"GPS {fix} ({satellites} uydu)")
    parts.append("konum HAZIR" if snapshot.position_ready else "konum hazır değil")
    return " | ".join(parts)


def run(
    config: AppConfig,
    seconds: float = 0.0,
    factory: TransportFactory = MavTransport,
    clock: Clock = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    expected: Mapping[str, float] | None = None,
) -> int:
    """`seconds` kadar (0: durdurulana kadar) bağlantıyı yürütür ve durumu yazar.

    `expected` verilirse her bağlantıda araçtaki güvenlik ayarları bununla karşılaştırılır.
    """
    expected = expected or {}
    link = Link(config.connection, config.telemetry, factory, tuple(expected))
    gate = SafetyGate(config.safety, link)
    checked_connection = 0  # ayarları denetlenmiş bağlantı numarası
    connected_since = 0.0
    seen_connection = 0
    vehicle = VehicleState(config.telemetry.stale_after_s)
    started = clock()
    next_report = started
    ready = False
    try:
        while not seconds or clock() - started < seconds:
            now = clock()
            messages = link.step(now)
            if link.state is not LinkState.CONNECTED:
                vehicle.clear()
            for message in messages:
                if message.kind == "STATUSTEXT":
                    logger.info("ArduPilot: %s", message.data["text"])
                vehicle.update(message, now)
            snapshot = vehicle.snapshot(now)
            gate.observe(snapshot, link.state is LinkState.CONNECTED)
            if link.connections != seen_connection:
                seen_connection, connected_since = link.connections, now
            if (
                expected
                and link.state is LinkState.CONNECTED
                and checked_connection != link.connections
                and (link.params_complete or now - connected_since >= PARAM_TIMEOUT_S)
            ):
                checked_connection = link.connections
                _report_params(expected, vehicle.params)
            if snapshot.position_ready != ready:
                ready = snapshot.position_ready
                logger.info("Konum %s", "hazır" if ready else "artık hazır değil")
            if now >= next_report:
                logger.info("%s", format_status(link.state, snapshot))
                next_report = now + config.display.interval_s
            sleep(LOOP_SLEEP_S)
    except KeyboardInterrupt:
        logger.info("Durduruldu")
    finally:
        link.close()
    return 0 if link.connections else 1


def _report_params(expected: Mapping[str, float], actual: Mapping[str, float]) -> None:
    problems = check_params(expected, actual)
    skipped = unverified_params(expected, actual)
    for name in skipped:
        logger.warning("%s simülatörde yok: gerçek kartta ayrıca denetlenmeli", name)
    if not problems:
        logger.info("Güvenlik ayarları doğrulandı (%d ayar)", len(expected) - len(skipped))
        return
    logger.error("Güvenlik ayarları UYUMSUZ (%d): araç uçuşa hazır sayılmaz", len(problems))
    for problem in problems:
        logger.error("  %s", problem)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="suyla_autonomy", description="SUYLA görev yazılımı")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--adres", help="connection.address yerine (yalnız tcp:127.0.0.1:<port>)")
    parser.add_argument(
        "--saniye", type=float, default=0.0, help="bu süreden sonra dur (0: sürekli)"
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if isinstance(stream, io.TextIOWrapper):
            stream.reconfigure(encoding="utf-8", errors="replace")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    args = build_parser().parse_args(argv)
    try:
        if args.saniye < 0:
            raise ConfigError("--saniye negatif olamaz")
        config = load_config(args.config)
        if args.adres is not None:
            config = replace(config, connection=replace(config.connection, address=args.adres))
        expected = load_expected_params(Path(config.safety.param_file))
        problems = check_consistency(config.safety, config.connection.source_system, expected)
        if problems:
            raise ConfigError("; ".join(problems))
    except ConfigError as exc:
        logger.error("Yapılandırma hatası: %s", exc)
        return 2
    logging.getLogger().setLevel(config.logging.numeric_level)
    return run(config, args.saniye, expected=expected)


if __name__ == "__main__":
    sys.exit(main())
