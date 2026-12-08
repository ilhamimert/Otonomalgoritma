"""GPS'siz uçuş ölçümü (yalnız simülasyon): tahmin edilen konum ile simülatörün gerçek konumu.

Simülatöre ikinci bir bağlantıdan (varsayılan `tcp:127.0.0.1:5762`) yalnız okuyarak bağlanır ve
şunları CSV'ye yazar: EKF'nin konumu (`GLOBAL_POSITION_INT`), simülatörün gerçek konumu
(`SIMSTATE`), GPS durumu, optik akış kalitesi, lidar mesafesi ve EKF bayrakları. Sapma, iki konum
arasındaki yatay farktır.

Gönderdikleri yalnız uçuşu etkilemeyen okuma istekleridir: `HEARTBEAT` ve listedeki mesajlar için
`MAV_CMD_SET_MESSAGE_INTERVAL`. Yalnız `127.0.0.1` simülatörüne bağlanır ve simülatör olduğunu
(`SIM_` parametresi) denetler.

    .\\.venv\\Scripts\\python.exe tools\\akis_olc.py --saniye 120 --cikti logs\\akis\\olcum.csv
"""

from __future__ import annotations

import argparse
import csv
import logging
import math
import sys
import time
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

from sanal_kumanda import SIM_PARAM, RefusedError, check_address

logger = logging.getLogger("akis_olc")

EARTH_RADIUS_M = 6_371_000.0
RATE_HZ = 5.0
MESSAGES = {
    33: "GLOBAL_POSITION_INT",
    24: "GPS_RAW_INT",
    100: "OPTICAL_FLOW",
    132: "DISTANCE_SENSOR",
    164: "SIMSTATE",
    193: "EKF_STATUS_REPORT",
}
SET_MESSAGE_INTERVAL = 511
US_PER_S = 1_000_000
GCS_TYPE = 6
HEARTBEAT_PERIOD_S = 1.0
REQUEST_PERIOD_S = 10.0
EKF_POS_HORIZ_ABS = 16  # EKF_POS_HORIZ_ABS bayrağı: mutlak yatay konum kullanılabilir


def horizontal_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    return math.hypot(x, math.radians(lat2 - lat1)) * EARTH_RADIUS_M


@dataclass
class Sample:
    """Bir andaki ölçüm; bilinmeyen değerler None."""

    time_s: float
    est_lat: float | None = None
    est_lon: float | None = None
    altitude_m: float | None = None
    true_lat: float | None = None
    true_lon: float | None = None
    gps_fix: int | None = None
    flow_quality: int | None = None
    range_m: float | None = None
    ekf_flags: int | None = None

    @property
    def error_m(self) -> float | None:
        values = (self.est_lat, self.est_lon, self.true_lat, self.true_lon)
        if any(v is None for v in values):
            return None
        return horizontal_m(*values)  # type: ignore[arg-type]

    def row(self) -> dict[str, Any]:
        data = {f.name: getattr(self, f.name) for f in fields(self)}
        data["error_m"] = self.error_m
        return data


class Recorder:
    """Mesajları son değerler olarak tutar; her `sample` çağrısında bir satır üretir."""

    def __init__(self) -> None:
        self.current = Sample(0.0)

    def update(self, kind: str, data: Mapping[str, Any]) -> None:
        current = self.current
        if kind == "GLOBAL_POSITION_INT":
            current.est_lat, current.est_lon = data["lat"] / 1e7, data["lon"] / 1e7
            current.altitude_m = data["relative_alt"] / 1000.0
        elif kind == "SIMSTATE":
            current.true_lat, current.true_lon = data["lat"] / 1e7, data["lng"] / 1e7
        elif kind == "GPS_RAW_INT":
            current.gps_fix = data["fix_type"]
        elif kind == "OPTICAL_FLOW":
            current.flow_quality = data["quality"]
        elif kind == "DISTANCE_SENSOR":
            current.range_m = data["current_distance"] / 100.0
        elif kind == "EKF_STATUS_REPORT":
            current.ekf_flags = data["flags"]

    def sample(self, time_s: float) -> Sample:
        values = {f.name: getattr(self.current, f.name) for f in fields(self.current)}
        return Sample(**{**values, "time_s": time_s})


def summarize(samples: Iterable[Sample]) -> dict[str, float | int | None]:
    """GPS'li ve GPS'siz bölümlerde en büyük ve son sapma.

    İlk 3B GPS konumundan önceki örnekler sayılmaz (açılışta tahmin henüz 0,0'dır).
    """
    samples = list(samples)
    first_fix = next((i for i, s in enumerate(samples) if (s.gps_fix or 0) >= 3), len(samples))
    samples = samples[first_fix:]
    with_gps = [s.error_m for s in samples if s.gps_fix is not None and s.gps_fix >= 3]
    without = [
        s for s in samples if s.gps_fix is not None and s.gps_fix < 3 and s.error_m is not None
    ]
    errors = [s.error_m for s in without if s.error_m is not None]
    return {
        "gpsli_en_buyuk_m": max((e for e in with_gps if e is not None), default=None),
        "gpssiz_sure_s": (without[-1].time_s - without[0].time_s) if without else 0.0,
        "gpssiz_en_buyuk_m": max(errors, default=None),
        "gpssiz_son_m": errors[-1] if errors else None,
    }


class SimReader:
    """Simülatöre okuma bağlantısı (pymavlink)."""

    def __init__(self, address: str) -> None:
        from pymavlink import mavutil

        self._conn: Any = mavutil.mavlink_connection(
            check_address(address), source_system=255, source_component=193
        )
        if self._conn.wait_heartbeat(timeout=30) is None:
            raise RefusedError(f"{address} adresinden heartbeat gelmedi")
        self._next_heartbeat = 0.0
        self._next_request = 0.0

    def verify_simulator(self) -> None:
        target = (self._conn.target_system, self._conn.target_component)
        self._conn.mav.param_request_read_send(*target, SIM_PARAM.encode(), -1)
        message = self._conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
        if message is None or message.param_id.rstrip("\x00") != SIM_PARAM:
            raise RefusedError(f"Araçta {SIM_PARAM} yok: simülatör değil. Hiçbir şey gönderilmedi.")

    def keep_alive(self, now: float) -> None:
        if now >= self._next_heartbeat:
            self._next_heartbeat = now + HEARTBEAT_PERIOD_S
            self._conn.mav.heartbeat_send(GCS_TYPE, 8, 0, 0, 0)
        if now >= self._next_request:
            self._next_request = now + REQUEST_PERIOD_S
            for message_id in MESSAGES:
                self._conn.mav.command_long_send(
                    self._conn.target_system, self._conn.target_component,
                    SET_MESSAGE_INTERVAL, 0, message_id, US_PER_S / RATE_HZ, 0, 0, 0, 0, 0,
                )  # fmt: skip

    def messages(self) -> list[tuple[str, dict[str, Any]]]:
        found = []
        while (message := self._conn.recv_match(blocking=False)) is not None:
            kind = message.get_type()
            if kind in MESSAGES.values():
                found.append((kind, message.to_dict()))
        return found


def record(
    reader: SimReader,
    seconds: float,
    out: Path,
    clock: Callable[[], float] = time.monotonic,
) -> list[Sample]:
    recorder = Recorder()
    samples: list[Sample] = []
    out.parent.mkdir(parents=True, exist_ok=True)
    started = clock()
    next_sample = started
    with out.open("w", newline="", encoding="utf-8") as handle:
        writer: csv.DictWriter[str] | None = None
        while (now := clock()) - started < seconds:
            reader.keep_alive(now)
            for kind, data in reader.messages():
                recorder.update(kind, data)
            if now >= next_sample:
                next_sample += 1.0 / RATE_HZ
                sample = recorder.sample(now - started)
                samples.append(sample)
                if writer is None:
                    writer = csv.DictWriter(handle, fieldnames=list(sample.row()))
                    writer.writeheader()
                writer.writerow(sample.row())
                handle.flush()
            time.sleep(0.02)
    return samples


def main(argv: Sequence[str] | None = None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    parser = argparse.ArgumentParser(prog="akis_olc", description=__doc__.splitlines()[0])
    parser.add_argument("--adres", default="tcp:127.0.0.1:5762", help="yalnız tcp:127.0.0.1:<port>")
    parser.add_argument("--saniye", type=float, default=120.0)
    parser.add_argument("--cikti", type=Path, default=Path("logs") / "akis" / "olcum.csv")
    args = parser.parse_args(argv)
    if args.saniye <= 0:
        logger.error("--saniye sıfırdan büyük olmalı")
        return 2
    try:
        reader = SimReader(args.adres)
        reader.verify_simulator()
    except (RefusedError, OSError) as exc:
        logger.error("%s", exc)
        return 2
    logger.info("Ölçüm başladı: %.0f sn, %s", args.saniye, args.cikti)
    samples = record(reader, args.saniye, args.cikti)
    logger.info("Özet: %s", summarize(samples))
    return 0


if __name__ == "__main__":
    sys.exit(main())
