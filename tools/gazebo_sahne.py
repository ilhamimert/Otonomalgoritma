"""Gazebo 3 boyutlu sahne (yalnız simülasyon): sahneyi kurar ve uçuşu o sahnede kameraya çektirir.

    kur   : hava fotoğrafından zemin dokusu ve hedeflerin yerleştirildiği dünya dosyası
    video : `sanal_kamera.py`nin yazdığı poz CSV'sindeki uçuşu WSL'deki Gazebo'da çeker

Araca bağlanmaz ve komut göndermez. Zemin düz bir fotoğraftır: fotoğraftaki ağaç ve evler
yükseklik taşımaz; yalnız eklenen insan ve araç modelleri üç boyutludur.
"""

from __future__ import annotations

import argparse
import csv
import logging
import math
import os
import subprocess
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import yaml

log = logging.getLogger("gazebo_sahne")

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "sim-veri" / "gazebo-sahne"
MODELS = ROOT / "sim-veri" / "gazebo-modeller"
TARGETS = Path(__file__).with_name("gazebo_hedefler.yaml")
WIDTH_PX, HEIGHT_PX = 640, 480
GROUND_WIDTH_M, REFERENCE_ALTITUDE_M = 10.0, 10.0  # sanal_kamera.py ile aynı varsayım
STEP_MS = 10.0


@dataclass(frozen=True)
class Area:
    """Zeminin kapladığı dikdörtgen, kalkışa göre metre."""

    west: float = -50.0
    east: float = 60.0
    south: float = -30.0
    north: float = 85.0


@dataclass(frozen=True)
class Target:
    name: str
    label: str
    model: str
    north: float
    east: float
    yaw_deg: float


def load_targets(path: Path) -> list[Target]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    targets = [
        Target(
            str(item["ad"]),
            str(item["sinif"]),
            str(item["model"]),
            float(item["kuzey"]),
            float(item["dogu"]),
            float(item["yon"]),
        )
        for item in raw["hedefler"]
    ]
    if len({t.name for t in targets}) != len(targets):
        raise ValueError("hedef adları farklı olmalı")
    return targets


def horizontal_fov() -> float:
    return 2 * math.atan(GROUND_WIDTH_M / 2 / REFERENCE_ALTITUDE_M)


def world_sdf(area: Area, texture: Path, targets: Sequence[Target], texture_uri: str) -> str:
    """Dünya dosyası. Gazebo'da x doğu, y kuzeydir."""
    width, height = area.east - area.west, area.north - area.south
    centre = f"{(area.east + area.west) / 2} {(area.north + area.south) / 2}"
    includes = "\n".join(
        f"    <include><name>{t.name}</name><uri>model://{t.model}</uri><static>true</static>"
        f"<pose>{t.east} {t.north} 0 0 0 {math.radians(90 - t.yaw_deg):.4f}</pose></include>"
        for t in targets
        if t.model != "foto"
    )
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="suyla">
    <physics name="adim" type="ignored">
      <max_step_size>{STEP_MS / 1000}</max_step_size><real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene><ambient>0.75 0.75 0.75 1</ambient><background>0.6 0.7 0.8 1</background></scene>
    <light type="directional" name="gunes">
      <cast_shadows>true</cast_shadows><direction>-0.35 0.25 -0.9</direction>
      <diffuse>0.65 0.64 0.6 1</diffuse>
    </light>
    <model name="zemin"><static>true</static><pose>{centre} 0 0 0 0</pose><link name="l">
      <visual name="v"><cast_shadows>false</cast_shadows>
        <geometry><plane><normal>0 0 1</normal><size>{width} {height}</size></plane></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal><albedo_map>{texture_uri}</albedo_map>
            <roughness>1.0</roughness><metalness>0.0</metalness></metal></pbr>
        </material>
      </visual></link></model>
    <model name="kamera"><static>true</static><pose>0 0 10 0 1.5708 1.5708</pose><link name="l">
      <sensor name="cam" type="camera"><always_on>1</always_on>
        <update_rate>{1000 / STEP_MS:.0f}</update_rate><topic>kamera</topic>
        <camera><horizontal_fov>{horizontal_fov():.6f}</horizontal_fov>
          <image><width>{WIDTH_PX}</width><height>{HEIGHT_PX}</height><format>R8G8B8</format></image>
          <clip><near>0.2</near><far>200</far></clip></camera>
      </sensor></link></model>
{includes}
  </world>
</sdf>
"""


def build(args: argparse.Namespace) -> int:
    os.environ.setdefault("OPENCV_IO_MAX_IMAGE_PIXELS", str(2**40))
    import cv2

    area = Area()
    image = cv2.imread(str(args.foto), cv2.IMREAD_COLOR)
    if image is None:
        log.error("fotoğraf okunamadı: %s", args.foto)
        return 2
    home_x, home_y = (float(v) for v in args.foto_kalkis.split(","))
    left = round(home_x + area.west / args.piksel_m)
    right = round(home_x + area.east / args.piksel_m)
    top = round(home_y - area.north / args.piksel_m)
    bottom = round(home_y - area.south / args.piksel_m)
    if left < 0 or top < 0 or right > image.shape[1] or bottom > image.shape[0]:
        log.error("sahne fotoğrafın dışına taşıyor")
        return 2
    size = (
        round((area.east - area.west) / args.doku_m),
        round((area.north - area.south) / args.doku_m),
    )
    ground = cv2.resize(image[top:bottom, left:right], size, interpolation=cv2.INTER_AREA)
    SCENE.mkdir(parents=True, exist_ok=True)
    texture = SCENE / "zemin.png"
    cv2.imwrite(str(texture), ground)
    targets = load_targets(args.hedefler)
    (SCENE / "dunya.sdf").write_text(
        world_sdf(area, texture, targets, "zemin.png"), encoding="utf-8"
    )
    log.info("Sahne hazır: %s (%d hedef, doku %dx%d)", SCENE, len(targets), *size)
    return 0


def wsl_path(path: Path) -> str:
    resolved = path.resolve()
    drive = resolved.drive.rstrip(":").lower()
    return f"/mnt/{drive}" + resolved.as_posix()[len(resolved.drive) :]


def render_command(poses: str, software: bool) -> str:
    """WSL'de çiziciyi başlatan bash komutu; `poses` WSL yolu ya da canlı mod için `-`."""
    driver = "llvmpipe" if software else "d3d12"
    renderer = wsl_path(Path(__file__).with_name("gazebo_render.py"))
    target = "-" if poses == "-" else f"'{poses}'"
    return (
        f"export GALLIUM_DRIVER={driver} MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA "
        f"LIBGL_ALWAYS_SOFTWARE={int(software)} "
        f"GZ_SIM_RESOURCE_PATH='{wsl_path(MODELS)}' GZ_PARTITION=suyla; "
        f"cd '{wsl_path(SCENE)}' && exec python3 '{renderer}' "
        f"'{wsl_path(SCENE / 'dunya.sdf')}' {target} --step-ms {STEP_MS}"
    )


def select_rows(rows: Sequence[dict[str, str]], every: int, limit: int) -> list[dict[str, str]]:
    chosen = list(rows[::every])
    return chosen[:limit] if limit else chosen


def video(args: argparse.Namespace) -> int:
    import cv2
    import numpy as np

    with args.pozlar.open(newline="", encoding="utf-8") as handle:
        rows = select_rows(list(csv.DictReader(handle)), args.her, args.en_cok)
    if not rows:
        log.error("poz yok: %s", args.pozlar)
        return 2
    args.cikti.parent.mkdir(parents=True, exist_ok=True)
    chosen = args.cikti.with_suffix(".csv")
    with chosen.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows([{**row, "kare": str(i)} for i, row in enumerate(rows)])
    command = render_command(wsl_path(chosen), args.yazilim)
    fps = args.fps / args.her
    out = cv2.VideoWriter(
        str(args.cikti), cv2.VideoWriter.fourcc(*"mp4v"), fps, (WIDTH_PX, HEIGHT_PX)
    )
    log_file = args.cikti.with_suffix(".gazebo.log")
    frame_bytes = WIDTH_PX * HEIGHT_PX * 3
    count = 0
    with log_file.open("wb") as errors:
        process = subprocess.Popen(
            ["wsl", "-d", args.dagitim, "--", "bash", "-c", command],
            stdout=subprocess.PIPE,
            stderr=errors,
        )
        assert process.stdout is not None
        while len(data := process.stdout.read(frame_bytes)) == frame_bytes:
            rgb = np.frombuffer(data, np.uint8).reshape(HEIGHT_PX, WIDTH_PX, 3)
            out.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            count += 1
        code = process.wait()
    out.release()
    if code != 0 or count != len(rows):
        log.error("eksik video: %d/%d kare, çıkış %d; ayrıntı %s", count, len(rows), code, log_file)
        return 1
    log.info("%d kare yazıldı: %s", count, args.cikti)
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    parser = argparse.ArgumentParser(description="Gazebo sahnesi (yalnız simülasyon)")
    commands = parser.add_subparsers(dest="komut", required=True)
    first = commands.add_parser("kur")
    first.add_argument("--foto", type=Path, required=True)
    first.add_argument("--piksel-m", type=float, required=True)
    first.add_argument("--foto-kalkis", required=True, help="kalkış noktası pikseli x,y")
    first.add_argument("--doku-m", type=float, default=0.02, help="zemin dokusunda bir piksel, m")
    first.add_argument("--hedefler", type=Path, default=TARGETS)
    second = commands.add_parser("video")
    second.add_argument("pozlar", type=Path, help="sanal_kamera.py'nin yazdığı .csv")
    second.add_argument("--cikti", type=Path, default=ROOT / "logs" / "gazebo" / "ucus.mp4")
    second.add_argument("--fps", type=float, default=30.0, help="poz dosyasının kare hızı")
    second.add_argument("--her", type=int, default=1, help="kaç pozda bir kare")
    second.add_argument("--en-cok", type=int, default=0, help="en çok kare (0: hepsi)")
    second.add_argument("--yazilim", action="store_true", help="ekran kartı yerine işlemci")
    second.add_argument("--dagitim", default="Ubuntu")
    args = parser.parse_args(argv)
    return build(args) if args.komut == "kur" else video(args)


if __name__ == "__main__":
    sys.exit(main())
