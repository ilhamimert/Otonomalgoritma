"""Sanal kamera (yalnız simülasyon): uçuş kaydından "kamera ne görürdü" videosu üretir.

Simülatörün `.BIN` kaydındaki konum, irtifa ve yöne göre, yukarıdan çekilmiş bir hava fotoğrafından
kare keser. Araca bağlanmaz ve komut göndermez.

VARSAYIMLAR (gerçek kamerayla ölçülmedi): kamera tam aşağı bakar ve yatış/yunuslamadan etkilenmez;
yerde görülen genişlik irtifayla orantılıdır (10 m irtifada `--genislik` metre); mercek bozulması,
analog parazit, titreşim ve bulanıklık yoktur.

Kullanım:
    python tools/sanal_kamera.py UCUS.BIN --foto FOTO.tif --piksel-m 0.011 --foto-kalkis 10800,20300
"""

from __future__ import annotations

import argparse
import csv
import logging
import math
import os
import sys
from bisect import bisect_left
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

log = logging.getLogger("sanal_kamera")

EARTH_RADIUS_M = 6_371_000.0
REFERENCE_ALTITUDE_M = 10.0
# Simülatörün başlangıç konumu (sitl/baslat.ps1).
SITL_HOME = (-35.363261, 149.165230)

Affine = tuple[tuple[float, float, float], tuple[float, float, float]]


@dataclass(frozen=True)
class Pose:
    """Kalkışa göre konum ve irtifa (metre), yön (kuzeyden saat yönünde, derece)."""

    time_s: float
    north_m: float
    east_m: float
    altitude_m: float
    yaw_deg: float


@dataclass(frozen=True)
class Camera:
    width_px: int
    height_px: int
    ground_width_m: float  # REFERENCE_ALTITUDE_M irtifada görülen genişlik

    def metres_per_pixel(self, altitude_m: float) -> float:
        return self.ground_width_m * altitude_m / REFERENCE_ALTITUDE_M / self.width_px


@dataclass(frozen=True)
class Ground:
    """Kuzeyi yukarıda olan fotoğrafın yere oturtulması."""

    metres_per_pixel: float
    home_x_px: float
    home_y_px: float

    def pixel(self, north_m: float, east_m: float) -> tuple[float, float]:
        return (
            self.home_x_px + east_m / self.metres_per_pixel,
            self.home_y_px - north_m / self.metres_per_pixel,
        )


def frame_to_photo(pose: Pose, camera: Camera, ground: Ground) -> Affine:
    """Kamera pikselini (u, v) fotoğraf pikseline götüren dönüşüm. Görüntünün üstü burundur."""
    scale = camera.metres_per_pixel(pose.altitude_m) / ground.metres_per_pixel
    cos = math.cos(math.radians(pose.yaw_deg)) * scale
    sin = math.sin(math.radians(pose.yaw_deg)) * scale
    centre_x, centre_y = ground.pixel(pose.north_m, pose.east_m)
    half_w, half_h = camera.width_px / 2, camera.height_px / 2
    return (
        (cos, -sin, centre_x - cos * half_w + sin * half_h),
        (sin, cos, centre_y - sin * half_w - cos * half_h),
    )


def interpolate(poses: Sequence[Pose], time_s: float) -> Pose:
    """Kayıt anları arasında doğrusal ara değer; yön en kısa taraftan döner."""
    times = [p.time_s for p in poses]
    after = min(max(bisect_left(times, time_s), 1), len(poses) - 1)
    a, b = poses[after - 1], poses[after]
    span = b.time_s - a.time_s
    t = 0.0 if span <= 0 else min(max((time_s - a.time_s) / span, 0.0), 1.0)
    turn = (b.yaw_deg - a.yaw_deg + 180.0) % 360.0 - 180.0
    return Pose(
        time_s,
        a.north_m + (b.north_m - a.north_m) * t,
        a.east_m + (b.east_m - a.east_m) * t,
        a.altitude_m + (b.altitude_m - a.altitude_m) * t,
        (a.yaw_deg + turn * t) % 360.0,
    )


def read_flight(path: Path, home: tuple[float, float]) -> list[Pose]:
    """`.BIN` kaydındaki POS ve ATT mesajlarından poz listesi."""
    from pymavlink import mavutil

    connection: Any = mavutil.mavlink_connection(str(path))
    poses: list[Pose] = []
    yaw: float | None = None
    while (message := connection.recv_match(type=["POS", "ATT"])) is not None:
        if message.get_type() == "ATT":
            yaw = float(message.Yaw)
        elif yaw is not None:
            north = math.radians(message.Lat - home[0]) * EARTH_RADIUS_M
            east = math.radians(message.Lng - home[1]) * EARTH_RADIUS_M
            east *= math.cos(math.radians(home[0]))
            poses.append(Pose(message.TimeUS / 1e6, north, east, float(message.RelHomeAlt), yaw))
    return poses


def render(
    poses: Sequence[Pose],
    photo: Path,
    ground: Ground,
    camera: Camera,
    fps: float,
    min_altitude_m: float,
    output: Path,
) -> int:
    """Videoyu ve yanına her karenin pozunu yazan CSV'yi üretir. Dönüş: kare sayısı."""
    os.environ.setdefault("OPENCV_IO_MAX_IMAGE_PIXELS", str(2**40))
    import cv2
    import numpy as np

    high = [i for i, p in enumerate(poses) if p.altitude_m >= min_altitude_m]
    if len(high) < 2:
        raise ValueError(f"kayıtta {min_altitude_m} m üstünde uçuş yok")
    flight = poses[high[0] : high[-1] + 1]
    image = cv2.imread(str(photo), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"fotoğraf okunamadı: {photo}")

    # Uçulan bölgeyi kes ve kamera çözünürlüğüne yakın ölçeğe indir (kırılma olmasın).
    top_altitude = max(p.altitude_m for p in flight)
    reach = camera.metres_per_pixel(top_altitude) * math.hypot(camera.width_px, camera.height_px)
    xs, ys = zip(*(ground.pixel(p.north_m, p.east_m) for p in flight), strict=True)
    margin = reach / ground.metres_per_pixel
    left, right = int(min(xs) - margin), int(max(xs) + margin)
    top, bottom = int(min(ys) - margin), int(max(ys) + margin)
    if left < 0 or top < 0 or right > image.shape[1] or bottom > image.shape[0]:
        raise ValueError("uçuş fotoğrafın dışına taşıyor; --foto-kalkis değiştirin")
    shrink = min(ground.metres_per_pixel / camera.metres_per_pixel(REFERENCE_ALTITUDE_M), 1.0)
    region = cv2.resize(
        image[top:bottom, left:right], None, fx=shrink, fy=shrink, interpolation=cv2.INTER_AREA
    )
    del image
    local = Ground(
        ground.metres_per_pixel / shrink,
        (ground.home_x_px - left) * shrink,
        (ground.home_y_px - top) * shrink,
    )

    output.parent.mkdir(parents=True, exist_ok=True)
    size = (camera.width_px, camera.height_px)
    writer = cv2.VideoWriter(str(output), cv2.VideoWriter.fourcc(*"mp4v"), fps, size)
    if not writer.isOpened():
        raise ValueError(f"video yazılamadı: {output}")
    count = int((flight[-1].time_s - flight[0].time_s) * fps) + 1
    try:
        with output.with_suffix(".csv").open("w", newline="", encoding="utf-8") as handle:
            table = csv.writer(handle)
            table.writerow(["kare", "zaman_s", "kuzey_m", "dogu_m", "irtifa_m", "yon_derece"])
            for index in range(count):
                pose = interpolate(flight, flight[0].time_s + index / fps)
                matrix = np.array(frame_to_photo(pose, camera, local), dtype=np.float64)
                writer.write(
                    cv2.warpAffine(
                        region, matrix, size, flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP
                    )
                )
                table.writerow(
                    [
                        index,
                        f"{index / fps:.3f}",
                        f"{pose.north_m:.3f}",
                        f"{pose.east_m:.3f}",
                        f"{pose.altitude_m:.3f}",
                        f"{pose.yaw_deg:.2f}",
                    ]
                )
    finally:
        writer.release()
    return count


def _pair(text: str) -> tuple[float, float]:
    first, second = text.split(",")
    return float(first), float(second)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Uçuş kaydından sanal kamera videosu üretir.")
    parser.add_argument("kayit", type=Path, help="simülatörün .BIN uçuş kaydı")
    parser.add_argument("--foto", type=Path, required=True, help="kuzeyi yukarıda hava fotoğrafı")
    parser.add_argument(
        "--piksel-m", type=float, required=True, help="fotoğrafta bir piksel, metre"
    )
    parser.add_argument(
        "--foto-kalkis", type=_pair, required=True, help="kalkış noktası pikseli x,y"
    )
    parser.add_argument("--kalkis", type=_pair, default=SITL_HOME, help="kalkış enlem,boylam")
    parser.add_argument(
        "--genislik", type=float, default=10.0, help="10 m irtifada görülen genişlik"
    )
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--en-az-irtifa", type=float, default=8.0)
    parser.add_argument("--cikti", type=Path, default=Path("logs/sanal-kamera.mp4"))
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if min(args.piksel_m, args.genislik, args.fps) <= 0:
        parser.error("--piksel-m, --genislik ve --fps sıfırdan büyük olmalı")

    try:
        count = render(
            read_flight(args.kayit, args.kalkis),
            args.foto,
            Ground(args.piksel_m, *args.foto_kalkis),
            Camera(640, 480, args.genislik),
            args.fps,
            args.en_az_irtifa,
            args.cikti,
        )
    except (OSError, ValueError) as error:
        log.error("%s", error)
        return 2
    log.info("%d kare yazıldı: %s", count, args.cikti)
    return 0


if __name__ == "__main__":
    sys.exit(main())
