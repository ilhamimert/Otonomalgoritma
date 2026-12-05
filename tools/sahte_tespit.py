"""Sahte görüntü işleme (yalnız simülasyon): görev yazılımına şema v1 mesajları gönderir.

Görüntü işlemenin yerine geçer: saniyede bir `ok` durum mesajı, saniyede 30 boş tespit mesajı ve
zaman çizelgesindeki anlarda (başlangıçtan saniye) bir "insan". Geçersiz mesaj türleri, görev
yazılımının bunları **yok saydığını** göstermek içindir:

- `--insan`: geçerli insan tespiti (soru üretmeli),
- `--bayat`: zaman damgası 5 sn eski insan (yok sayılmalı),
- `--donmus`: durum `frozen` iken insan (yok sayılmalı),
- `--baska-oturum`: başka oturumdan insan (yok sayılmalı).

`--kayit DOSYA` ise kaydedilmiş gerçek görüntü işleme mesajlarını (JSON satırları) kendi
temposunda yeniden oynatır; zaman damgaları şimdiye kaydırılır, başka hiçbir alan değişmez.

Yalnız `127.0.0.1`'e gönderir; araca hiçbir şey göndermez.

    .\\.venv\\Scripts\\python.exe tools\\sahte_tespit.py --insan 20 --bayat 40 --insan 80
"""

from __future__ import annotations

import argparse
import json
import logging
import socket
import sys
import time
import uuid
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

logger = logging.getLogger("sahte_tespit")

HOST = "127.0.0.1"
FRAME_HZ = 30.0
STATUS_PERIOD_S = 1.0
STALE_MS = 5000  # görev yazılımının sınırı 1 sn
FROZEN_EXTRA_S = 2.0  # donma, insanın görünmesinden bu kadar uzun sürer
WIDTH, HEIGHT = 640, 480
KINDS = ("insan", "bayat", "donmus", "baska-oturum")


@dataclass(frozen=True)
class Event:
    kind: str
    start_s: float
    duration_s: float

    def active(self, elapsed_s: float) -> bool:
        return self.start_s <= elapsed_s < self.start_s + self.duration_s

    def frozen(self, elapsed_s: float) -> bool:
        end = self.start_s + self.duration_s + FROZEN_EXTRA_S
        return self.kind == "donmus" and self.start_s <= elapsed_s < end


def _next(previous: float | None, now: float, period: float) -> float:
    """Sabit aralıklı sıradaki an: kaymaz, geride kalınca biriktirip patlatmaz."""
    if previous is None:
        return now + period
    return max(previous + period, now)


class FakeVision:
    """Mesaj üretir; `step(elapsed_s, wall_ms)` o anda gönderilecek datagramları döndürür."""

    def __init__(self, events: Sequence[Event], session_id: str | None = None) -> None:
        self.events = sorted(events, key=lambda e: e.start_s)
        self.session_id = session_id or str(uuid.uuid4())
        self._other_session = str(uuid.uuid4())
        self._sequence = 0
        self._other_sequence = 0
        self._frame = 0
        self._next_status: float | None = None
        self._next_frame = 0.0
        self._tracks: dict[int, int] = {}  # olay sırası -> takip numarası
        self._next_track = 1
        self._announced: set[int] = set()

    def step(self, elapsed_s: float, wall_ms: int) -> list[bytes]:
        datagrams: list[bytes] = []
        frozen = any(e.frozen(elapsed_s) for e in self.events)
        state = "frozen" if frozen else "ok"
        if self._next_status is None or elapsed_s >= self._next_status:
            self._next_status = _next(self._next_status, elapsed_s, STATUS_PERIOD_S)
            datagrams.append(self._status(state, wall_ms))
        if elapsed_s < self._next_frame:
            return datagrams
        self._next_frame = _next(self._next_frame, elapsed_s, 1.0 / FRAME_HZ)
        self._frame += 1
        objects: list[dict[str, Any]] = []
        timestamp = wall_ms
        for index, event in enumerate(self.events):
            if not event.active(elapsed_s):
                continue
            if index not in self._announced:
                self._announced.add(index)
                logger.info("%s başladı (%.0f. sn, %.0f sn sürecek)", event.kind,
                            elapsed_s, event.duration_s)  # fmt: skip
            person = self._person(index)
            if event.kind == "baska-oturum":
                datagrams.append(self._detections(wall_ms, [person], other=True))
                continue
            if event.kind == "bayat":
                timestamp = wall_ms - STALE_MS
            objects.append(person)
        datagrams.append(self._detections(timestamp, objects))
        return datagrams

    def _person(self, index: int) -> dict[str, Any]:
        if index not in self._tracks:
            self._tracks[index] = self._next_track
            self._next_track += 1
        return {"track_id": self._tracks[index], "class": "person", "confidence": 0.9,
                "bbox": {"x": 300, "y": 220, "w": 24, "h": 48}}  # fmt: skip

    def _header(self, kind: str, timestamp_ms: int, other: bool = False) -> dict[str, Any]:
        if other:
            self._other_sequence += 1
            session, sequence = self._other_session, self._other_sequence
        else:
            self._sequence += 1
            session, sequence = self.session_id, self._sequence
        return {"schema_version": 1, "type": kind, "session_id": session,
                "sequence": sequence, "timestamp_ms": timestamp_ms}  # fmt: skip

    def _status(self, state: str, wall_ms: int) -> bytes:
        message = self._header("status", wall_ms) | {"state": state, "fps": FRAME_HZ}
        return json.dumps(message).encode()

    def _detections(self, timestamp_ms: int, objects: list[Any], other: bool = False) -> bytes:
        frame = {"id": self._frame, "width": WIDTH, "height": HEIGHT}
        message = self._header("detections", timestamp_ms, other)
        return json.dumps(message | {"frame": frame, "objects": objects}).encode()


class Replay:
    """Kayıtlı mesajları kayıttaki aralıklarla, zaman damgası şimdiye kaydırılmış olarak verir."""

    def __init__(self, lines: Sequence[str]) -> None:
        self.messages = [json.loads(line) for line in lines if line.strip()]
        if not self.messages:
            raise ValueError("kayıt boş")
        self._first: int = min(m["timestamp_ms"] for m in self.messages)
        self._index = 0

    @property
    def duration_s(self) -> float:
        last: int = max(m["timestamp_ms"] for m in self.messages)
        return (last - self._first) / 1000

    def step(self, elapsed_s: float, wall_ms: int) -> list[bytes]:
        datagrams = []
        while self._index < len(self.messages):
            message = self.messages[self._index]
            offset_ms = message["timestamp_ms"] - self._first
            if offset_ms > elapsed_s * 1000:
                break
            # Kayıt anındaki gecikme korunur: tespit damgası kare anıdır (gönderimden biraz önce).
            shifted = message | {"timestamp_ms": wall_ms - round(elapsed_s * 1000) + offset_ms}
            datagrams.append(json.dumps(shifted).encode())
            self._index += 1
        return datagrams


def parse_events(args: argparse.Namespace) -> list[Event]:
    events = []
    for kind in KINDS:
        for start in getattr(args, kind.replace("-", "_")) or ():
            events.append(Event(kind, start, args.sure))
    return events


def run(
    vision: FakeVision | Replay,
    seconds: float,
    send: Callable[[bytes], None],
    clock: Callable[[], float] = time.monotonic,
    wall_ms: Callable[[], int] = lambda: time.time_ns() // 1_000_000,
    sleep: Callable[[float], None] = time.sleep,
) -> int:
    started = clock()
    sent = 0
    while (elapsed := clock() - started) < seconds:
        for datagram in vision.step(elapsed, wall_ms()):
            send(datagram)
            sent += 1
        sleep(0.005)
    return sent


def main(argv: Sequence[str] | None = None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    parser = argparse.ArgumentParser(prog="sahte_tespit", description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=5006, help="görev yazılımının portu")
    parser.add_argument("--saniye", type=float, default=600.0, help="toplam süre")
    parser.add_argument("--sure", type=float, default=2.0, help="her olayın süresi (sn)")
    for kind in KINDS:
        parser.add_argument(f"--{kind}", type=float, action="append", metavar="SN")
    parser.add_argument("--kayit", type=Path, help="kaydedilmiş görüntü mesajlarını oynat (JSONL)")
    args = parser.parse_args(argv)
    if not (1 <= args.port <= 65_535 and args.saniye > 0 and args.sure > 0):
        logger.error("Geçersiz değer: port 1-65535, saniye ve sure sıfırdan büyük")
        return 2
    vision: FakeVision | Replay
    if args.kayit is not None:
        try:
            vision = Replay(args.kayit.read_text("utf-8").splitlines())
        except (OSError, ValueError, KeyError) as exc:
            logger.error("Kayıt okunamadı: %s (%s)", args.kayit, exc)
            return 2
        logger.info(
            "Kayıt oynatılıyor: %s:%d, %d mesaj, %.0f sn",
            HOST, args.port, len(vision.messages), vision.duration_s,
        )  # fmt: skip
    else:
        vision = FakeVision(parse_events(args))
        logger.info(
            "Sahte görüntü işleme: %s:%d, oturum %s, olaylar: %s",
            HOST,
            args.port,
            vision.session_id,
            ", ".join(f"{e.kind}@{e.start_s:g}" for e in vision.events) or "yok",
        )
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(datagram: bytes) -> None:
        try:
            udp.sendto(datagram, (HOST, args.port))
        except OSError as exc:  # alıcı yoksa Windows bir sonraki gönderimde hata verebilir
            logger.debug("gönderilemedi: %s", exc)

    try:
        sent = run(vision, args.saniye, send)
    except KeyboardInterrupt:
        logger.info("Durduruldu")
        return 0
    finally:
        udp.close()
    logger.info("Bitti: %d mesaj gönderildi", sent)
    return 0


if __name__ == "__main__":
    sys.exit(main())
