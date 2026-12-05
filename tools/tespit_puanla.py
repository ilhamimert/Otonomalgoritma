"""Sanal kamera denemesinin puanı (yalnız simülasyon): bilinen hedeflerin kaçı bulundu.

Girdiler: videonun poz CSV'si, görüntü işlemenin yayınladığı UDP iletileri (satır satır JSON) ve
hedef dosyası. Görüntü işleme koduna dokunmaz; yalnız yayınlanan (doğrulanmış) tespitleri sayar.
"""

from __future__ import annotations

import argparse
import csv
import json
import logging
import math
import sys
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))

import sanal_kamera as cam
from gazebo_sahne import HEIGHT_PX, TARGETS, WIDTH_PX, Target, load_targets

log = logging.getLogger("tespit_puanla")

CAMERA = cam.Camera(WIDTH_PX, HEIGHT_PX, 10.0)
MID_HEIGHT_M = {"person": 0.9, "car": 0.7}  # kutu merkezine karşılık gelen yükseklik
ACCEPTED = {"person": {"person"}, "car": {"car", "truck", "bus"}}
EDGE_PX = 15  # merkezi görüntü kenarına bundan yakın hedef "görünüyor" sayılmaz
SLACK_PX = 20  # hedef noktası kutunun bu kadar dışında olabilir


def project(target: Target, pose: cam.Pose, camera: cam.Camera = CAMERA) -> tuple[float, float]:
    """Hedefin kutu merkezinin görüntüdeki yeri (yükseklikten gelen kayma dahil)."""
    height = max(pose.altitude_m - MID_HEIGHT_M[target.label], 0.1)
    scale = camera.metres_per_pixel(height)
    north, east = target.north - pose.north_m, target.east - pose.east_m
    yaw = math.radians(pose.yaw_deg)
    forward = north * math.cos(yaw) + east * math.sin(yaw)
    right = -north * math.sin(yaw) + east * math.cos(yaw)
    return camera.width_px / 2 + right / scale, camera.height_px / 2 - forward / scale


def visible(point: tuple[float, float], camera: cam.Camera = CAMERA) -> bool:
    return (
        EDGE_PX <= point[0] <= camera.width_px - EDGE_PX
        and EDGE_PX <= point[1] <= camera.height_px - EDGE_PX
    )


def matches(target: Target, point: tuple[float, float], found: Mapping[str, Any]) -> bool:
    box = found["bbox"]
    return found["class"] in ACCEPTED[target.label] and (
        box["x"] - SLACK_PX <= point[0] <= box["x"] + box["w"] + SLACK_PX
        and box["y"] - SLACK_PX <= point[1] <= box["y"] + box["h"] + SLACK_PX
    )


@dataclass(frozen=True)
class Score:
    seen_frames: dict[str, int]
    found_frames: dict[str, int]
    true_tracks: set[int]
    other_tracks: dict[int, str]  # hiçbir hedefle eşleşmeyen takipler ve sınıfları


def score(
    targets: Sequence[Target],
    poses: Sequence[cam.Pose],
    messages: Iterable[Mapping[str, Any]],
    first_frame_id: int,
) -> Score:
    detections: dict[int, list[Mapping[str, Any]]] = {}
    for message in messages:
        if message["type"] == "detections":
            detections[message["frame"]["id"] - first_frame_id] = message["objects"]
    seen = {t.name: 0 for t in targets}
    hit = dict(seen)
    true_tracks: set[int] = set()
    classes: dict[int, str] = {}
    for index, pose in enumerate(poses):
        found = detections.get(index, [])
        for item in found:
            classes[item["track_id"]] = item["class"]
        for target in targets:
            point = project(target, pose)
            if not visible(point):
                continue
            seen[target.name] += 1
            matched = [item["track_id"] for item in found if matches(target, point, item)]
            hit[target.name] += bool(matched)
            true_tracks.update(matched)
    others = {track: name for track, name in classes.items() if track not in true_tracks}
    return Score(seen, hit, true_tracks, others)


def read_poses(path: Path) -> list[cam.Pose]:
    with path.open(newline="", encoding="utf-8") as handle:
        return [
            cam.Pose(
                float(r["zaman_s"]),
                float(r["kuzey_m"]),
                float(r["dogu_m"]),
                float(r["irtifa_m"]),
                float(r["yon_derece"]),
            )
            for r in csv.DictReader(handle)
        ]


def main(argv: Sequence[str] | None = None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    parser = argparse.ArgumentParser(description="Bilinen hedeflere göre bulma oranı")
    parser.add_argument("pozlar", type=Path)
    parser.add_argument("tespitler", type=Path, help="UDP iletileri, satır satır JSON")
    parser.add_argument("--hedefler", type=Path, default=TARGETS)
    parser.add_argument("--ilk-kare", type=int, default=0, help="görüntü işlemedeki ilk kare no")
    args = parser.parse_args(argv)
    targets = load_targets(args.hedefler)
    messages = [json.loads(line) for line in args.tespitler.read_text("utf-8").splitlines()]
    result = score(targets, read_poses(args.pozlar), messages, args.ilk_kare)
    for target in targets:
        seen, hit = result.seen_frames[target.name], result.found_frames[target.name]
        state = "görünmedi" if not seen else ("BULUNDU" if hit else "KAÇTI")
        log.info(
            "%-16s %-7s görünen %4d kare, bulunan %4d: %s",
            target.name,
            target.label,
            seen,
            hit,
            state,
        )
    for label in ("person", "car"):
        group = [t for t in targets if t.label == label and result.seen_frames[t.name]]
        found = sum(result.found_frames[t.name] > 0 for t in group)
        seen = sum(result.seen_frames[t.name] for t in group)
        hit = sum(result.found_frames[t.name] for t in group)
        log.info(
            "%s: %d/%d hedef en az bir kez bulundu; görünen karelerin %%%.0f'inde",
            label,
            found,
            len(group),
            100 * hit / seen if seen else 0,
        )
    by_class: dict[str, int] = {}
    for name in result.other_tracks.values():
        by_class[name] = by_class.get(name, 0) + 1
    log.info("hedefle eşleşmeyen takip: %d %s", len(result.other_tracks), by_class)
    return 0


if __name__ == "__main__":
    sys.exit(main())
