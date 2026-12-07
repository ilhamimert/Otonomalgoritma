"""WSL içinde çalışır (yalnız simülasyon): Gazebo'daki kamerayı verilen pozlara taşıyıp kare üretir.

`tools/gazebo_sahne.py video` tarafından çağrılır. Her satır için ham RGB kareyi standart çıktıya
yazar; bütün iletiler standart hataya gider. Yalnız yereldeki Gazebo ile konuşur.

Canlı mod (`tools/canli_kamera.py`): poz dosyası yerine `-` verilir. Pozlar standart girişten
satır satır gelir (`kuzey dogu irtifa yon`), her satırın karesi hemen yazılıp gönderilir; giriş
kapanınca program biter.
"""

# Gazebo'nun Python bağlantıları yalnız WSL'deki sistem Python'unda bulunur.
# mypy: ignore-errors
from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import threading

from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.image_pb2 import Image
from gz.msgs.pose_pb2 import Pose
from gz.msgs.world_control_pb2 import WorldControl
from gz.transport import Node

SERVICE_TIMEOUT_MS = 20000
IMAGE_TIMEOUT_S = 60.0
STEPS_PER_FRAME = 2  # poz ilk adımda uygulanır; ikinci adımın görüntüsü alınır


def say(text: str) -> None:
    print(text, file=sys.stderr, flush=True)


class Camera:
    def __init__(self, node: Node, topic: str) -> None:
        self._arrived = threading.Condition()
        self._latest: tuple[float, bytes] | None = None
        if not node.subscribe(Image, topic, self._receive):
            raise RuntimeError(f"konuya abone olunamadı: {topic}")

    def _receive(self, message: Image) -> None:
        stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        with self._arrived:
            self._latest = (stamp, bytes(message.data))
            self._arrived.notify_all()

    def after(self, stamp: float, timeout: float) -> tuple[float, bytes]:
        with self._arrived:
            ready = self._arrived.wait_for(
                lambda: self._latest is not None and self._latest[0] >= stamp - 1e-6, timeout
            )
            if not ready:
                raise TimeoutError(f"{stamp:.3f} sn görüntüsü gelmedi")
            return self._latest


def call(node: Node, service: str, request, request_type) -> None:
    done, reply = node.request(service, request, request_type, Boolean, SERVICE_TIMEOUT_MS)
    if not done or not reply.data:
        raise RuntimeError(f"Gazebo isteği başarısız: {service}")


def pose_message(north: float, east: float, altitude: float, yaw_deg: float) -> Pose:
    """Gazebo: x doğu, y kuzey, z yukarı. Kamera tam aşağı bakar, görüntünün üstü burundur."""
    yaw = math.radians(90.0 - yaw_deg)
    cp, sp = math.cos(math.pi / 4), math.sin(math.pi / 4)  # yunuslama +90 derece
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    message = Pose()
    message.name = "kamera"
    message.position.x, message.position.y, message.position.z = east, north, altitude
    message.orientation.w, message.orientation.x = cy * cp, -sy * sp
    message.orientation.y, message.orientation.z = cy * sp, sy * cp
    return message


def csv_poses(path: str):
    with open(path, newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    say(f"{len(rows)} poz")
    for row in rows:
        yield tuple(float(row[k]) for k in ("kuzey_m", "dogu_m", "irtifa_m", "yon_derece"))


def stdin_poses():
    for line in sys.stdin:
        parts = line.split()
        if len(parts) != 4:
            say(f"bozuk poz satırı atlandı: {line.strip()!r}")
            continue
        yield tuple(float(v) for v in parts)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("world")
    parser.add_argument("poses")
    parser.add_argument("--step-ms", type=float, default=10.0)
    args = parser.parse_args()
    live = args.poses == "-"
    poses = stdin_poses() if live else csv_poses(args.poses)
    server = subprocess.Popen(
        ["gz", "sim", "-s", "-v", "1", args.world],
        stdout=sys.stderr,
        stderr=sys.stderr,
        start_new_session=True,  # yalnız bu sunucunun süreçleri kapatılır
    )
    try:
        node = Node()
        camera = Camera(node, "/kamera")
        control = WorldControl()
        control.pause = True
        control.multi_step = STEPS_PER_FRAME
        for attempt in range(60):
            done, _ = node.request("/world/suyla/control", control, WorldControl, Boolean, 2000)
            if done:
                break
            if server.poll() is not None or attempt == 59:
                raise RuntimeError("Gazebo açılmadı")
        sim_time = STEPS_PER_FRAME * args.step_ms / 1000
        camera.after(0.0, 300.0)  # ilk görüntü: modeller ve doku yüklenir
        say("hazır")
        out = sys.stdout.buffer
        for number, (north, east, altitude, yaw) in enumerate(poses):
            call(node, "/world/suyla/set_pose", pose_message(north, east, altitude, yaw), Pose)
            call(node, "/world/suyla/control", control, WorldControl)
            sim_time += STEPS_PER_FRAME * args.step_ms / 1000
            stamp, data = camera.after(sim_time, IMAGE_TIMEOUT_S)
            sim_time = max(sim_time, stamp)
            try:
                out.write(data)
                if live:
                    out.flush()  # köprü bir sonraki pozu ancak bu kare gelince gönderir
            except BrokenPipeError:
                say("çıktı kapandı")
                break
            if number % 200 == 0:
                say(f"kare {number}")
        out.flush()
    finally:
        # gz sim düzgün kapanırken çöküyor (04.12.2026'da görüldü): süreç grubu öldürülür.
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGKILL)
    return 0


if __name__ == "__main__":
    sys.exit(main())
