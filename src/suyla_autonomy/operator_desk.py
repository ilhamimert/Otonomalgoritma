"""Operatör masası (Aşama 6): görüntü tespitlerini görevle ve operatörle buluşturur.

Her turda bir kez `step` çağrılır:

1. görüntü işleme mesajları okunur ve elenir (`vision_link`),
2. rota gezilirken aranan nesneler süzülür (`detection_filter`) ve soru sırasına girer,
3. sırası gelen soru terminale yazılır, operatörün tuşu okunur (`questions`),
4. her sonuç `logs/tespitler-*.jsonl` dosyasına bir satır olarak yazılır.

Helikopter soru için durmaz. Uçuşu etkileyen tek şeyler operatörün kendi tuşlarıdır: `t` (tespit
noktasına dön), sapmadayken `d` (taramaya dön) ve `i` (görev iptali). Hepsi `Mission` üzerinden ve
güvenlik kapısından geçer; bu modül araca doğrudan hiçbir şey göndermez.
"""

from __future__ import annotations

import json
import logging
import os
import sys
from collections import Counter
from collections.abc import Callable
from dataclasses import asdict
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, Protocol

from suyla_autonomy.detection_filter import Candidate, DetectionFilter
from suyla_autonomy.mission import DETOUR_PHASES, ROUTE_PHASES, Phase
from suyla_autonomy.questions import Answer, Event, Question, Questions
from suyla_autonomy.scan_file import to_metres
from suyla_autonomy.vehicle import Position, Snapshot
from suyla_autonomy.vision_link import VisionReceiver

logger = logging.getLogger(__name__)

HEALTH_REPORT_S = 1.0
KEYS_HELP = "t = geri dön ve orada dur   d = gördüm, devam   y = yanlış alarm   i = görevi iptal et"
MS_PER_S = 1000
BELL = "\a"  # soru gelince terminal ses çıkarır (operatör ekrana bakmıyor olabilir); kayda girmez


class Keys(Protocol):
    def poll(self) -> list[str]: ...


class MissionControl(Protocol):
    """`Mission`ın masanın kullandığı yüzü."""

    phase: Phase

    @property
    def home(self) -> Position | None: ...

    def revisit(self, lat: float, lon: float, snapshot: Snapshot, now: float) -> bool: ...

    def resume(self, now: float) -> bool: ...

    def cancel(self, snapshot: Snapshot, now: float) -> None: ...


class WindowsKeys:
    """Windows terminali: tek tuş, Enter gerekmez, beklemez."""

    def __init__(self) -> None:
        import msvcrt

        self._msvcrt = msvcrt

    def poll(self) -> list[str]:
        keys = []
        while self._msvcrt.kbhit():
            keys.append(self._msvcrt.getwch())
        return keys


def _waiting_bytes(fd: int) -> int:
    """Girişte bekleyen bayt sayısı; hiç beklemez. Okunamayan giriş (kapalı, NUL) 0 döner.

    Ayrı iş parçacığında bekleyen okuma kullanılmaz: Windows'ta boru hattından okumayı bekleyen bir
    iş parçacığı, ana iş parçacığının kütüphane yüklemesini boru kapanana kadar kilitledi (05.12,
    simülatörde görev 20 dakika bağlanamadı).
    """
    if sys.platform == "win32":
        import ctypes
        import msvcrt

        available = ctypes.c_ulong(0)
        try:
            handle = msvcrt.get_osfhandle(fd)
        except OSError:
            return 0
        peek = ctypes.windll.kernel32.PeekNamedPipe
        if not peek(handle, None, 0, None, ctypes.byref(available), None):
            return 0
        return int(available.value)
    import select

    if fd < 0:
        return 0
    ready, _, _ = select.select([fd], [], [], 0)
    return 1 if ready else 0


class LineKeys:
    """Terminal yoksa (yönlendirilmiş giriş): her satırın ilk harfi bir tuştur. Hiç beklemez."""

    def __init__(self, fd: int) -> None:
        self._fd = fd
        self._partial = b""

    def poll(self) -> list[str]:
        count = _waiting_bytes(self._fd)
        if count <= 0:
            return []
        try:
            data = os.read(self._fd, count)
        except OSError:
            return []
        lines = (self._partial + data).split(b"\n")
        self._partial = lines.pop()
        keys = []
        for line in lines:
            text = line.decode("utf-8", errors="replace").strip()
            if text:
                keys.append(text[0])
        return keys


def console_keys() -> Keys:
    if sys.stdin is None:
        return LineKeys(-1)
    if sys.platform == "win32" and sys.stdin.isatty():
        return WindowsKeys()
    return LineKeys(sys.stdin.fileno())


def event_record(event: Event, decided_wall_ms: int) -> dict[str, Any]:
    """Tespit kaydının bir satırı (JSON). Zamanlar UTC, ISO biçiminde."""
    candidate = event.candidate

    def iso(ms: int) -> str:
        return datetime.fromtimestamp(ms / MS_PER_S, UTC).isoformat(timespec="milliseconds")

    return {
        "numara": event.number,
        "sonuc": event.outcome,
        "tespit_zamani": iso(candidate.timestamp_ms),
        "karar_zamani": iso(decided_wall_ms),
        "sinif": candidate.class_name,
        "guven": round(candidate.confidence, 3),
        "takip": candidate.track_id,
        "oturum": candidate.session_id,
        "kare": candidate.frame_id,
        "kare_boyutu": [candidate.frame_width, candidate.frame_height],
        "kutu": asdict(candidate.bbox),
        "helikopter": {
            "enlem": candidate.latitude,
            "boylam": candidate.longitude,
            "irtifa_m": round(candidate.altitude_m, 2),
        },
    }


class DetectionLog:
    """Her sonucu bir JSON satırı olarak hemen yazar (program çökse de kayıt kalır)."""

    def __init__(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._file = path.open("a", encoding="utf-8")

    def write(self, record: dict[str, Any]) -> None:
        self._file.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._file.flush()

    def close(self) -> None:
        self._file.close()


def describe(question: Question, home: Position | None) -> str:
    candidate = question.candidate
    where = f"{candidate.latitude:.6f}, {candidate.longitude:.6f}"
    if home is not None:
        north, east = to_metres((home.lat, home.lon), (candidate.latitude, candidate.longitude))
        where = f"kalkıştan {north:.0f} m kuzey, {east:.0f} m doğu"
    return (
        f"TESPİT {question.number}: {candidate.class_name} %{candidate.confidence * 100:.0f}, "
        f"{where}, irtifa {candidate.altitude_m:.0f} m\n    {KEYS_HELP}"
    )


class OperatorDesk:
    def __init__(
        self,
        receiver: VisionReceiver,
        detections: DetectionFilter,
        questions: Questions,
        keys: Keys,
        log: DetectionLog,
        wall_ms: Callable[[], int],
    ) -> None:
        self._receiver = receiver
        self._filter = detections
        self.questions = questions
        self._keys = keys
        self._log = log
        self._wall_ms = wall_ms
        self._written = 0
        self._healthy: bool | None = None
        self._rejected_seen: Counter[str] = Counter()
        self._next_health = 0.0
        self._closed = False

    def step(self, mission: MissionControl, snapshot: Snapshot, now: float) -> None:
        """Görev başlamadan da çağrılır: mesajlar soket tamponunda birikmez, sağlık bildirilir."""
        frames = self._receiver.poll(self._wall_ms(), now)
        self._report_health(now)
        if mission.phase in ROUTE_PHASES:
            for frame in frames:
                candidate = self._filter.offer(frame, snapshot.position)
                if candidate is not None:
                    self._announce(candidate)
                    self.questions.offer(candidate, now)
        # Tespit noktasındayken yeni soru gösterilmez: operatörün `d`si taramaya döndürsün.
        shown = self.questions.tick(now, show_next=mission.phase not in DETOUR_PHASES)
        if shown is not None:
            sys.stderr.write(BELL)
            logger.warning("%s", describe(shown, mission.home))
        for key in self._keys.poll():
            self._handle(key, mission, snapshot, now)
        self._flush()

    def finish(self, now: float) -> None:
        """Görev bitti: açık sorular kayda geçer, dosya kapanır."""
        if self._closed:
            return
        self._closed = True
        self.questions.close_all(now)
        self._flush()
        self._log.close()
        self._receiver.close()
        logger.info("Tespit kaydı: %s (%d satır)", self._log.path, self._written)

    def _announce(self, candidate: Candidate) -> None:
        logger.info(
            "Tespit adayı: %s %%%.0f (takip %d)",
            candidate.class_name,
            candidate.confidence * 100,
            candidate.track_id,
        )

    def _handle(self, key: str, mission: MissionControl, snapshot: Snapshot, now: float) -> None:
        if self.questions.current is not None:
            result = self.questions.answer(key, now)
            if result is None:
                logger.warning("Geçersiz tuş %r. %s", key, KEYS_HELP)
                return
            answer, candidate = result
            logger.info("Tespit cevabı: %s", answer.name)
            if answer is Answer.REVISIT:
                mission.revisit(candidate.latitude, candidate.longitude, snapshot, now)
            elif answer is Answer.CANCEL:
                mission.cancel(snapshot, now)
            return
        choice = key.strip().lower()
        if choice == Answer.CONTINUE and mission.phase in DETOUR_PHASES:
            mission.resume(now)
        elif choice == Answer.CANCEL:
            mission.cancel(snapshot, now)
        else:
            logger.info("Şu an bekleyen soru yok (tuş %r)", key)

    def _report_health(self, now: float) -> None:
        if now < self._next_health:
            return
        self._next_health = now + HEALTH_REPORT_S
        rejected = self._receiver.link.rejected
        new = rejected - self._rejected_seen
        if new:
            text = ", ".join(f"{reason} {count}" for reason, count in sorted(new.items()))
            logger.warning("Görüntü mesajı yok sayıldı: %s", text)
            self._rejected_seen = rejected.copy()
        healthy = self._receiver.link.healthy(now)
        if healthy != self._healthy:
            if healthy:
                logger.info("Görüntü işleme mesajları geliyor")
            else:
                logger.warning("Görüntü işlemeden geçerli mesaj yok: tespit sorulamaz")
            self._healthy = healthy

    def _flush(self) -> None:
        events = self.questions.events
        while self._written < len(events):
            self._log.write(event_record(events[self._written], self._wall_ms()))
            self._written += 1
