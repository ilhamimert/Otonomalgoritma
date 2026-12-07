"""Canlı simülasyon kamerası (yalnız simülasyon): SITL konumu -> Gazebo -> yerel MJPEG yayını.

Simülatördeki helikopterin konumunu okur, Gazebo sahnesindeki kamerayı (WSL, `gazebo_render.py`
canlı modu) o konuma taşır ve çizilen kareyi `http://127.0.0.1:<port>/kamera.mjpg` adresinden
yayınlar. Görüntü işleme bu adrese `--stream` ile bağlanır.

Güvenlik: yalnız `tcp:127.0.0.1` simülatörüne bağlanır ve aracın simülatör olduğunu (`SIM_`
parametresi) denetler; değilse hiçbir şey göndermeden çıkar. Araca gönderdikleri yalnız uçuşu
etkilemeyen okuma istekleridir: `HEARTBEAT`, bir parametre sorgusu ve konum mesajı için
`MAV_CMD_SET_MESSAGE_INTERVAL`. Yayın yalnız bu bilgisayardan açılır.

    .\\.venv\\Scripts\\python.exe tools\\canli_kamera.py --adres tcp:127.0.0.1:5763
"""

from __future__ import annotations

import argparse
import logging
import math
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import gazebo_sahne as scene
from sanal_kumanda import SIM_PARAM, RefusedError, check_address

logger = logging.getLogger("canli_kamera")

HOST = "127.0.0.1"
PATH = "/kamera.mjpg"
BOUNDARY = b"kare"
POSITION_MESSAGE = 33  # GLOBAL_POSITION_INT
POSITION_RATE_HZ = 20.0
SET_MESSAGE_INTERVAL = 511
US_PER_S = 1_000_000
HEADING_UNKNOWN = 65535
GCS_TYPE = 6
HEARTBEAT_PERIOD_S = 1.0
REQUEST_PERIOD_S = 10.0  # simülatör yeniden açılırsa konum isteği tekrarlanır
PARAM_TIMEOUT_S = 5.0
REPORT_PERIOD_S = 10.0
JPEG_QUALITY = 90
EARTH_RADIUS_M = 6_371_000.0


@dataclass(frozen=True)
class CameraPose:
    """Kalkış noktasına göre kamera konumu; yön kuzeyden saat yönünde derece."""

    north_m: float
    east_m: float
    altitude_m: float
    yaw_deg: float

    def line(self) -> str:
        return f"{self.north_m:.3f} {self.east_m:.3f} {self.altitude_m:.3f} {self.yaw_deg:.2f}\n"


class PoseTracker:
    """GLOBAL_POSITION_INT mesajlarından kamera pozu üretir; ilk konum kalkış noktasıdır."""

    def __init__(self, min_altitude_m: float) -> None:
        self._min_altitude_m = min_altitude_m
        self.home: tuple[float, float] | None = None
        self.pose: CameraPose | None = None
        self._yaw = 0.0

    def update(self, data: dict[str, Any]) -> None:
        if data["lat"] == 0 and data["lon"] == 0:
            return  # GPS oturmadan simülatör sıfır konum gönderir: kalkış noktası sanılmasın
        lat, lon = data["lat"] / 1e7, data["lon"] / 1e7
        if self.home is None:
            self.home = (lat, lon)
            logger.info("Kalkış noktası: %.7f, %.7f", lat, lon)
        if data.get("hdg", HEADING_UNKNOWN) != HEADING_UNKNOWN:
            self._yaw = data["hdg"] / 100.0
        home_lat, home_lon = self.home
        north = math.radians(lat - home_lat) * EARTH_RADIUS_M
        east = math.radians(lon - home_lon) * EARTH_RADIUS_M * math.cos(math.radians(home_lat))
        # Yerdeyken kamera zeminin içine girmesin.
        altitude = max(data["relative_alt"] / 1000.0, self._min_altitude_m)
        self.pose = CameraPose(north, east, altitude, self._yaw)


class LatestFrame:
    """Son JPEG kare; bekleyen yayın bağlantıları yeni kare gelince uyanır."""

    def __init__(self) -> None:
        self._changed = threading.Condition()
        self._frame: bytes | None = None
        self.number = 0

    def put(self, jpeg: bytes) -> None:
        with self._changed:
            self._frame = jpeg
            self.number += 1
            self._changed.notify_all()

    def newer_than(self, number: int, timeout_s: float) -> tuple[int, bytes] | None:
        with self._changed:
            self._changed.wait_for(lambda: self.number > number, timeout_s)
            if self.number <= number or self._frame is None:
                return None
            return self.number, self._frame


def mjpeg_part(jpeg: bytes) -> bytes:
    return (
        b"--" + BOUNDARY + b"\r\nContent-Type: image/jpeg\r\nContent-Length: "
        + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n"
    )  # fmt: skip


def make_server(frames: LatestFrame, port: int) -> ThreadingHTTPServer:
    """Yalnız bu bilgisayardan erişilen MJPEG yayını."""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002 - üst sınıf adı
            logger.debug(format, *args)

        def do_GET(self) -> None:  # noqa: N802 - http.server adı
            if self.path != PATH:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header(
                "Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY.decode()}"
            )
            self.end_headers()
            logger.info("Yayına bağlanıldı")
            seen = 0
            try:
                while True:
                    latest = frames.newer_than(seen, 5.0)
                    if latest is None:
                        continue
                    seen, jpeg = latest
                    self.wfile.write(mjpeg_part(jpeg))
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                logger.info("Yayın bağlantısı kapandı")

    server = ThreadingHTTPServer((HOST, port), Handler)
    server.daemon_threads = True
    return server


class SimLink:
    """Simülatöre okuma bağlantısı (pymavlink). Uçuşu etkileyen hiçbir şey göndermez."""

    def __init__(self, address: str) -> None:
        from pymavlink import mavutil

        self._conn: Any = mavutil.mavlink_connection(
            check_address(address), source_system=255, source_component=192
        )
        if self._conn.wait_heartbeat(timeout=30) is None:
            raise RefusedError(f"{address} adresinden heartbeat gelmedi")
        self._next_heartbeat = 0.0
        self._next_request = 0.0

    def verify_simulator(self) -> None:
        target = (self._conn.target_system, self._conn.target_component)
        self._conn.mav.param_request_read_send(*target, SIM_PARAM.encode(), -1)
        message = self._conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=PARAM_TIMEOUT_S)
        if message is None or message.param_id.rstrip("\x00") != SIM_PARAM:
            raise RefusedError(f"Araçta {SIM_PARAM} yok: simülatör değil. Hiçbir şey gönderilmedi.")

    def keep_alive(self, now: float) -> None:
        if now >= self._next_heartbeat:
            self._next_heartbeat = now + HEARTBEAT_PERIOD_S
            self._conn.mav.heartbeat_send(GCS_TYPE, 8, 0, 0, 0)
        if now >= self._next_request:
            self._next_request = now + REQUEST_PERIOD_S
            interval_us = US_PER_S / POSITION_RATE_HZ
            self._conn.mav.command_long_send(
                self._conn.target_system, self._conn.target_component,
                SET_MESSAGE_INTERVAL, 0, POSITION_MESSAGE, interval_us, 0, 0, 0, 0, 0,
            )  # fmt: skip

    def positions(self) -> list[dict[str, Any]]:
        found = []
        while (message := self._conn.recv_match(blocking=False)) is not None:
            if message.get_type() == "GLOBAL_POSITION_INT":
                found.append(message.to_dict())
        return found


def run(
    link: SimLink,
    tracker: PoseTracker,
    renderer: subprocess.Popen[bytes],
    frames: LatestFrame,
    fps: float,
    clock: Callable[[], float] = time.monotonic,
) -> int:
    """Kareleri en çok `fps` hızında çizer: gerçek kamera hızı; çok hızlı çizilen ardışık
    kareler neredeyse aynı olur ve görüntü işlemenin donma denetimini yanıltabilir."""
    import cv2
    import numpy as np

    assert renderer.stdin is not None and renderer.stdout is not None
    size = scene.WIDTH_PX * scene.HEIGHT_PX * 3
    count, report_at, report_count = 0, clock() + REPORT_PERIOD_S, 0
    next_frame = clock()
    while renderer.poll() is None:
        wait = next_frame - clock()
        if wait > 0:
            time.sleep(wait)
        now = clock()
        next_frame = max(next_frame + 1.0 / fps, now)
        link.keep_alive(now)
        for fix in link.positions():
            tracker.update(fix)
        if tracker.pose is None:
            time.sleep(0.05)
            continue
        renderer.stdin.write(tracker.pose.line().encode())
        renderer.stdin.flush()
        raw = renderer.stdout.read(size)
        if len(raw) != size:
            break
        rgb = np.frombuffer(raw, np.uint8).reshape(scene.HEIGHT_PX, scene.WIDTH_PX, 3)
        ok, jpeg = cv2.imencode(
            ".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
        )
        if ok:
            frames.put(jpeg.tobytes())
            count += 1
        if count == 1:
            logger.info("İlk kare yayında")
        if now >= report_at:
            pose = tracker.pose
            logger.info(
                "%.1f kare/sn | kamera %.1f m kuzey, %.1f m doğu, %.1f m, yön %.0f",
                (count - report_count) / REPORT_PERIOD_S,
                pose.north_m, pose.east_m, pose.altitude_m, pose.yaw_deg,
            )  # fmt: skip
            report_at, report_count = now + REPORT_PERIOD_S, count
    logger.info("Çizici kapandı; %d kare", count)
    return 0 if count else 1


def main(argv: Sequence[str] | None = None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    parser = argparse.ArgumentParser(prog="canli_kamera", description=__doc__.splitlines()[0])
    parser.add_argument("--adres", default="tcp:127.0.0.1:5763", help="yalnız tcp:127.0.0.1:<port>")
    parser.add_argument("--port", type=int, default=8090, help="yayın portu (yalnız 127.0.0.1)")
    parser.add_argument(
        "--en-az-irtifa", type=float, default=1.0, help="kamera en az bu yükseklikte"
    )
    parser.add_argument("--fps", type=float, default=30.0, help="en çok kare hızı (kamera gibi)")
    parser.add_argument("--yazilim", action="store_true", help="ekran kartı yerine işlemci")
    parser.add_argument("--dagitim", default="Ubuntu")
    args = parser.parse_args(argv)
    if not (1 <= args.port <= 65_535 and args.en_az_irtifa > 0 and 0 < args.fps <= 120):
        logger.error("Geçersiz değer: port 1-65535, en az irtifa > 0, fps 0-120")
        return 2
    try:
        link = SimLink(args.adres)
        link.verify_simulator()
    except (RefusedError, OSError) as exc:
        logger.error("%s", exc)
        return 2
    logger.info("Simülatör doğrulandı; Gazebo açılıyor (ilk kare birkaç dakika sürebilir)")
    frames = LatestFrame()
    server = make_server(frames, args.port)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    command = scene.render_command("-", args.yazilim)
    log_path = scene.ROOT / "logs" / "gazebo" / "canli.gazebo.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("wb") as errors:
        renderer = subprocess.Popen(
            ["wsl", "-d", args.dagitim, "--", "bash", "-c", command],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=errors,
        )  # fmt: skip
        try:
            return run(link, PoseTracker(args.en_az_irtifa), renderer, frames, args.fps)
        except KeyboardInterrupt:
            logger.info("Durduruldu")
            return 0
        finally:
            server.shutdown()
            if renderer.stdin is not None:
                renderer.stdin.close()  # çizici girişin kapandığını görüp Gazebo'yu kapatır
            try:
                renderer.wait(timeout=15)
            except subprocess.TimeoutExpired:
                renderer.kill()


if __name__ == "__main__":
    sys.exit(main())
