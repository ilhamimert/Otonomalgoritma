"""Komut satırı girişi: `python -m suyla_autonomy`.

Varsayılan: araca bağlanır, durumunu yazar ve güvenlik ayarlarını denetler; **komut göndermez**.

`--gorev <rota>` ya da `--tarama <dosya>` (Aşama 5, alan tarama) ile görev başlatılır:
pilot arm edip rotoru başlattıktan ve güvenlik
ayarları doğrulandıktan sonra yazılım GUIDED'a geçer, rotayı gezer, eve döner ve LAND ile iner.
Görev bitince program **çıkmaz** (çıkarsa heartbeat kesilir, yer istasyonu failsafe'i devreye
girer); `--bitince-cik` ile çıkar. Görev sırasında `Ctrl+C` görevi iptal eder (ayardaki moda
geçer), ikinci `Ctrl+C` çıkar.

`--tarama` görevinde görüntü işleme mesajları da dinlenir (Aşama 6, `operator_desk`): aranan
nesne bulununca helikopter durmaz, terminalde sorulur; tuşlar `t`, `d`, `y`, `i`. Sonuçlar
`logs/tespitler-*.jsonl` dosyasına yazılır.

Çıkış kodları: 0 en az bir kez bağlanıldı (görevde: başarıyla bitti), 1 hiç bağlanılamadı,
2 yapılandırma/argüman hatası, 3 görev başarıyla bitmedi.
"""

from __future__ import annotations

import argparse
import io
import logging
import sys
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import replace
from datetime import datetime
from pathlib import Path

from suyla_autonomy.config import AppConfig, ConfigError, load_config
from suyla_autonomy.detection_filter import DetectionFilter
from suyla_autonomy.gps_loss import GpsLossPolicy
from suyla_autonomy.link import Link, LinkState, MavTransport, TransportFactory
from suyla_autonomy.mission import (
    Mission,
    Phase,
    PlanError,
    Prepare,
    check_plan,
    fence_radius_limit,
)
from suyla_autonomy.operator_desk import DetectionLog, OperatorDesk, console_keys
from suyla_autonomy.planner import plan_scan
from suyla_autonomy.questions import Questions
from suyla_autonomy.routes import Route, RouteError, get_route
from suyla_autonomy.safety import (
    SafetyGate,
    check_consistency,
    check_params,
    load_expected_params,
    unverified_params,
)
from suyla_autonomy.scan_file import ScanArea, ScanFileError, ScanSource, load_source
from suyla_autonomy.scan_replan import ScanReplanner
from suyla_autonomy.vehicle import Position, Snapshot, VehicleState
from suyla_autonomy.vision_link import VisionLink, VisionReceiver, open_socket

logger = logging.getLogger("suyla_autonomy")

LOOP_SLEEP_S = 0.05
DEFAULT_CONFIG = Path("config.yaml")
UNKNOWN = "-"
PARAM_TIMEOUT_S = 10.0  # ayarlar bu sürede okunamazsa eksikler bildirilir
EXIT_MISSION_FAILED = 3
DETECTION_LOG_DIR = Path("logs")

Clock = Callable[[], float]


def format_status(link: LinkState, snapshot: Snapshot, mission: Phase | None = None) -> str:
    """Tek satırlık durum özeti; bilinmeyen ya da eski bilgi `-`."""
    if link is not LinkState.CONNECTED:
        return f"{link.value}"
    parts = [link.value]
    if mission is not None:
        parts.append(f"görev: {mission.value}")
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
    route: Route | None = None,
    exit_when_done: bool = False,
    prepare: Prepare | None = None,
    desk: OperatorDesk | None = None,
    gps_loss: GpsLossPolicy | None = None,
) -> int:
    """`seconds` kadar (0: durdurulana kadar) bağlantıyı yürütür ve durumu yazar.

    `expected` verilirse her bağlantıda araçtaki güvenlik ayarları bununla karşılaştırılır.
    `route` verilirse o rotanın görevi, araçtaki ayarlar doğrulandıktan sonra başlar.
    `desk` verilirse görev sırasında görüntü tespitleri operatöre sorulur.
    """
    expected = expected or {}
    link = Link(config.connection, config.telemetry, factory, tuple(expected))
    gate = SafetyGate(config.safety, link)
    mission = None if route is None else Mission(route, config.mission, gate, prepare)
    checked_connection = 0  # ayarları denetlenmiş bağlantı numarası
    params_ok = not expected  # bu bağlantıda güvenlik ayarları doğrulandı mı
    connected_since = 0.0
    seen_connection = 0
    vehicle = VehicleState(config.telemetry.stale_after_s)
    started = clock()
    next_report = started
    ready = False
    cancelled = False
    try:
        while not seconds or clock() - started < seconds:
            try:
                now = clock()
                messages = link.step(now)
                if link.state is not LinkState.CONNECTED:
                    vehicle.clear()
                for message in messages:
                    if message.kind == "STATUSTEXT":
                        logger.info("ArduPilot: %s", message.data["text"])
                    vehicle.update(message, now)
                snapshot = vehicle.snapshot(now)
                gate.observe(snapshot, link.state is LinkState.CONNECTED, now)
                if link.connections != seen_connection:
                    seen_connection, connected_since = link.connections, now
                    params_ok = not expected
                if (
                    expected
                    and link.state is LinkState.CONNECTED
                    and checked_connection != link.connections
                    and (link.params_complete or now - connected_since >= PARAM_TIMEOUT_S)
                ):
                    checked_connection = link.connections
                    params_ok = _report_params(expected, vehicle.params)
                if snapshot.position_ready != ready:
                    ready = snapshot.position_ready
                    logger.info("Konum %s", "hazır" if ready else "artık hazır değil")
                # Başlamadan önce ayarlar doğrulanmalı; başladıktan sonra kilit ve zaman aşımı
                # denetimleri her turda çalışmalıdır.
                if mission is not None and (params_ok or mission.phase is not Phase.WAITING):
                    mission.step(snapshot, now)
                if gps_loss is not None and mission is not None and not mission.finished:
                    gps_loss.step(mission, snapshot, now)
                if desk is not None and mission is not None:
                    if mission.finished:
                        desk.finish(now)
                    else:
                        desk.step(mission, snapshot, now)
                if now >= next_report:
                    phase = None if mission is None else mission.phase
                    logger.info("%s", format_status(link.state, snapshot, phase))
                    next_report = now + config.display.interval_s
                if mission is not None and mission.finished and exit_when_done and not cancelled:
                    break
                sleep(LOOP_SLEEP_S)
            except KeyboardInterrupt:
                if mission is None or mission.finished:
                    raise
                cancelled = True  # operatör iptalinden sonra yalnız ikinci Ctrl+C çıkarır
                mission.cancel(vehicle.snapshot(clock()), clock())
                logger.info(
                    "Görev iptal edildi. Çıkmak için Ctrl+C'ye tekrar basın "
                    "(çıkınca heartbeat kesilir; yer istasyonu failsafe'i inişi başlatır)"
                )
    except KeyboardInterrupt:
        logger.info("Durduruldu")
    finally:
        if desk is not None:
            desk.finish(clock())
        link.close()
    if not link.connections:
        return 1
    if mission is not None and not (mission.outcome and mission.outcome.success):
        return EXIT_MISSION_FAILED
    return 0


def _report_params(expected: Mapping[str, float], actual: Mapping[str, float]) -> bool:
    """Araçtaki ayarları denetler; hepsi doğruysa True (simülatörde olmayanlar sayılmaz)."""
    problems = check_params(expected, actual)
    skipped = unverified_params(expected, actual)
    for name in skipped:
        logger.warning("%s simülatörde yok: gerçek kartta ayrıca denetlenmeli", name)
    if not problems:
        logger.info("Güvenlik ayarları doğrulandı (%d ayar)", len(expected) - len(skipped))
        return True
    logger.error("Güvenlik ayarları UYUMSUZ (%d): araç uçuşa hazır sayılmaz", len(problems))
    for problem in problems:
        logger.error("  %s", problem)
    return False


def scan_route(
    area: ScanArea, name: str, config: AppConfig, replanner: ScanReplanner | None = None
) -> Route:
    if replanner is not None:
        return replanner.route(area)
    route = plan_scan(area).to_route(name)
    return replace(
        route,
        arrival_radius_m=config.mission.scan_arrival_radius_m,
        speed_m_s=config.mission.scan_speed_m_s,
    )


def map_scan(
    source: ScanSource,
    name: str,
    config: AppConfig,
    expected: Mapping[str, float],
    replanner: ScanReplanner | None = None,
) -> Prepare:
    """Haritadan çizilen alan: rota kalkış noktası bilinince çıkarılır ve sınırlarla denetlenir."""

    def prepare(home: Position) -> Route:
        try:
            route = scan_route(source.area((home.lat, home.lon)), name, config, replanner)
        except ScanFileError as exc:
            raise PlanError(str(exc)) from exc
        problems = check_plan(route, config.mission, config.safety, fence_radius_limit(expected))
        if problems:
            raise PlanError("; ".join(problems))
        logger.info("Haritadaki alan kalkış noktasına göre planlandı: %s", route.description)
        return route

    return prepare


def build_desk(config: AppConfig, targets: Sequence[str], log_path: Path) -> OperatorDesk:
    """Görüntü alıcısını açar (yalnız 127.0.0.1) ve operatör masasını kurar.

    Raises:
        OSError: Port açılamadı (ör. başka bir program kullanıyor).
    """
    receiver = VisionReceiver(VisionLink(config.vision), open_socket(config.vision.port))
    detections = DetectionFilter(targets, config.vision)
    logger.info(
        "Görüntü işleme dinleniyor: 127.0.0.1:%d; aranan: %s",
        config.vision.port,
        ", ".join(targets),
    )
    return OperatorDesk(
        receiver,
        detections,
        Questions(config.operator, detections),
        console_keys(),
        DetectionLog(log_path),
        lambda: time.time_ns() // 1_000_000,
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="suyla_autonomy", description="SUYLA görev yazılımı")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--adres", help="connection.address yerine (yalnız tcp:127.0.0.1:<port>)")
    parser.add_argument(
        "--saniye", type=float, default=0.0, help="bu süreden sonra dur (0: sürekli)"
    )
    task = parser.add_mutually_exclusive_group()
    task.add_argument(
        "--tarama",
        type=Path,
        metavar="DOSYA",
        help="alan tarama görevini başlatır; görev dosyası: gorevler/ornek-alan.yaml",
    )
    task.add_argument(
        "--gorev",
        metavar="ROTA",
        help="görevi başlatır (pilot arm edip rotoru başlatınca); rotalar: routes.py",
    )
    parser.add_argument(
        "--gunluk",
        type=Path,
        metavar="DOSYA",
        help="ekrana yazılanları ayrıca bu dosyaya da yaz (UTF-8)",
    )
    parser.add_argument(
        "--bitince-cik",
        action="store_true",
        help="görev bitince çık (varsayılan: çıkma, heartbeat sürsün)",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if isinstance(stream, io.TextIOWrapper):
            stream.reconfigure(encoding="utf-8", errors="replace")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    args = build_parser().parse_args(argv)
    if args.gunluk is not None:
        args.gunluk.parent.mkdir(parents=True, exist_ok=True)
        handler = logging.FileHandler(args.gunluk, encoding="utf-8")
        handler.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(message)s"))
        logging.getLogger().addHandler(handler)
    try:
        if args.saniye < 0:
            raise ConfigError("--saniye negatif olamaz")
        config = load_config(args.config)
        if args.adres is not None:
            config = replace(config, connection=replace(config.connection, address=args.adres))
        expected = load_expected_params(Path(config.safety.param_file))
        problems = check_consistency(config.safety, config.connection.source_system, expected)
        route = None
        prepare = None
        targets: tuple[str, ...] = ()
        replanner: ScanReplanner | None = None
        if args.gorev is not None:
            route = get_route(args.gorev)
        elif args.tarama is not None:
            source = load_source(args.tarama)
            targets = source.targets
            name = args.tarama.stem
            replanner = ScanReplanner(name, config)
            if source.polygon is None:
                route = scan_route(source.area(), name, config, replanner)
            else:  # rota kalkış noktası bilinince çıkar; şimdilik boş yer tutucu
                route = Route(name, "haritadan çizilen alanı tarama", ())
                prepare = map_scan(source, name, config, expected, replanner)
        elif args.bitince_cik:
            raise ConfigError("--bitince-cik yalnız --gorev ya da --tarama ile kullanılır")
        if route is not None and prepare is None:
            problems += check_plan(
                route, config.mission, config.safety, fence_radius_limit(expected)
            )
        if problems:
            raise ConfigError("; ".join(problems))
    except (ConfigError, RouteError, ScanFileError) as exc:
        logger.error("Yapılandırma hatası: %s", exc)
        return 2
    logging.getLogger().setLevel(config.logging.numeric_level)
    desk = None
    if targets:
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        try:
            desk = build_desk(config, targets, DETECTION_LOG_DIR / f"tespitler-{stamp}.jsonl")
        except OSError as exc:
            logger.error("Görüntü işleme portu açılamadı (%d): %s", config.vision.port, exc)
            return 2
    return run(
        config,
        args.saniye,
        expected=expected,
        route=route,
        exit_when_done=args.bitince_cik,
        prepare=prepare,
        desk=desk,
        gps_loss=None if replanner is None else GpsLossPolicy(config.gps_loss, replanner),
    )


if __name__ == "__main__":
    sys.exit(main())
