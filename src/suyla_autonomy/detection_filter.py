"""Tespit süzgeci: kabul edilmiş görüntü mesajlarından operatöre sorulacak olanı seçer (Aşama 6).

Görüntü işleme bütün sınıfları bulmaya devam eder; burada yalnız **görevin aradığı** sınıflar
soru üretir. Bir nesnenin sorulması için:

- sınıfı görev dosyasındaki `aranan` listesinde,
- güveni `vision.min_confidence` ve üstünde,
- aynı takip numarası en az `vision.confirm_frames` kabul edilmiş karede görülmüş,
- o takip daha önce sorulmamış,
- aynı sınıf için daha önce sorulan bir yerin yakınında değil: `vision.dedup_radius_m`, operatör
  "yanlış alarm" dediyse yalnız `vision.false_alarm_radius_m` (gerçek bir insan gizlenmesin).

Nesnenin yerdeki konumu bilinmiyor (kamera açısı ölçülmedi); "yer" helikopterin tespit anındaki
konumudur. Süzgeç hiçbir şey göndermez; yalnız aday döndürür.
"""

from __future__ import annotations

import logging
from collections import Counter
from collections.abc import Collection
from dataclasses import dataclass

from suyla_autonomy.config import VisionConfig
from suyla_autonomy.mission import distance_m
from suyla_autonomy.vehicle import Position
from suyla_autonomy.vision_link import BoundingBox, VisionFrame

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class Candidate:
    """Operatöre sorulabilecek tespit ve helikopterin o anki konumu."""

    session_id: str
    track_id: int
    class_name: str
    confidence: float
    bbox: BoundingBox
    timestamp_ms: int
    frame_id: int
    frame_width: int
    frame_height: int
    latitude: float
    longitude: float
    altitude_m: float  # kalkış noktasına göre


class DetectionFilter:
    def __init__(self, targets: Collection[str], config: VisionConfig) -> None:
        self._targets = frozenset(targets)
        self._config = config
        self._session: str | None = None
        self._seen: Counter[int] = Counter()
        self._asked_tracks: set[int] = set()
        # (oturum, takip) -> (sınıf, enlem, boylam, yarıçap)
        self._asked_places: dict[tuple[str, int], tuple[str, float, float, float]] = {}

    def offer(self, frame: VisionFrame, position: Position | None) -> Candidate | None:
        """Kareyi sayar; sorulmaya hazır en güvenli adayı döndürür (yoksa None).

        `position` helikopterin konumu; bilinmiyorsa aday üretilmez.
        """
        if frame.session_id != self._session:
            # Yeni oturumda takip numaraları baştan verilir (protocol.md, alıcı kuralı 3).
            self._session = frame.session_id
            self._seen.clear()
            self._asked_tracks.clear()
        ready = []
        for item in frame.objects:
            if item.class_name not in self._targets:
                continue
            if item.confidence < self._config.min_confidence:
                continue
            self._seen[item.track_id] += 1
            if self._seen[item.track_id] >= self._config.confirm_frames:
                ready.append(item)
        if position is None:
            return None
        for item in sorted(ready, key=lambda o: o.confidence, reverse=True):
            place = (position.lat, position.lon)
            if item.track_id in self._asked_tracks or self._near_asked(item.class_name, place):
                continue
            return Candidate(
                frame.session_id,
                item.track_id,
                item.class_name,
                item.confidence,
                item.bbox,
                frame.timestamp_ms,
                frame.frame_id,
                frame.width,
                frame.height,
                position.lat,
                position.lon,
                position.altitude_m,
            )
        return None

    def mark_asked(self, candidate: Candidate) -> None:
        """Operatöre soruldu: aynı takip ve aynı yer yeniden sorulmaz."""
        self._remember(candidate, self._config.dedup_radius_m)

    def mark_false_alarm(self, candidate: Candidate) -> None:
        """Operatör "yanlış alarm" dedi: yer yalnız küçük yarıçapta hatırlanır."""
        self._remember(candidate, self._config.false_alarm_radius_m)

    def _remember(self, candidate: Candidate, radius_m: float) -> None:
        if candidate.session_id == self._session:
            self._asked_tracks.add(candidate.track_id)
        key = (candidate.session_id, candidate.track_id)
        place = (candidate.class_name, candidate.latitude, candidate.longitude, radius_m)
        self._asked_places[key] = place

    def _near_asked(self, class_name: str, position: tuple[float, float]) -> bool:
        return any(
            name == class_name and distance_m(lat, lon, *position) <= radius
            for name, lat, lon, radius in self._asked_places.values()
        )
