"""Görüntü işleme mesajlarını okur (UDP JSON, şema v1) ve güvenilmeyenleri eler.

Şema: `goruntu-isleme\\...\\suyla-vision\\docs\\protocol.md`. Bu kanal yalnız **bilgidir**: buradan
hiçbir şey gönderilmez, araca da komut gitmez (CLAUDE.md kural 6 ve 7).

Bir `detections` mesajı yalnızca şu durumda kabul edilir:

- şema sürümü 1 ve alanlar geçerli,
- geçerli oturumdan geliyor (oturumu `status` mesajı belirler; bırakılan oturuma dönülmez),
- sıra numarası o oturumda son kabul edilenden büyük,
- zaman damgası taze (bu bilgisayarın saatine göre),
- son `status` mesajı `ok` ve yakın zamanda alınmış.
"""

from __future__ import annotations

import json
import logging
import math
import socket
from collections import Counter
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Protocol

from suyla_autonomy.config import VisionConfig

logger = logging.getLogger(__name__)

SCHEMA_VERSION = 1
LISTEN_HOST = "127.0.0.1"  # yalnız bu bilgisayardaki görüntü işleme
MAX_DATAGRAM = 65_535
MS_PER_S = 1000
STATES = ("ok", "no_frame", "frozen", "degraded", "error")


@dataclass(frozen=True)
class BoundingBox:
    """Orijinal karenin pikselleri; `x, y` sol üst köşe."""

    x: int
    y: int
    w: int
    h: int


@dataclass(frozen=True)
class VisionObject:
    track_id: int
    class_name: str
    confidence: float
    bbox: BoundingBox


@dataclass(frozen=True)
class VisionFrame:
    """Kabul edilmiş bir `detections` mesajı."""

    session_id: str
    sequence: int
    timestamp_ms: int
    frame_id: int
    width: int
    height: int
    objects: tuple[VisionObject, ...]


class MessageError(ValueError):
    """Mesaj şemaya uymuyor."""


def _integer(data: Mapping[str, Any], key: str, minimum: int) -> int:
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise MessageError(f"{key} en az {minimum} olan tam sayı olmalı: {value!r}")
    return value


def _text(data: Mapping[str, Any], key: str) -> str:
    value = data.get(key)
    if not isinstance(value, str) or not value:
        raise MessageError(f"{key} boş olmayan metin olmalı")
    return value


def _mapping(data: Mapping[str, Any], key: str) -> Mapping[str, Any]:
    value = data.get(key)
    if not isinstance(value, dict):
        raise MessageError(f"{key} nesne olmalı")
    return value


def _object(raw: Any, width: int, height: int) -> VisionObject:
    if not isinstance(raw, dict):
        raise MessageError("objects öğesi nesne olmalı")
    value = raw.get("confidence")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise MessageError(f"confidence sayı olmalı: {value!r}")
    confidence = float(value)
    if not (math.isfinite(confidence) and 0.0 <= confidence <= 1.0):
        raise MessageError(f"confidence 0-1 arası olmalı: {value!r}")
    box = _mapping(raw, "bbox")
    bbox = BoundingBox(
        _integer(box, "x", 0), _integer(box, "y", 0), _integer(box, "w", 1), _integer(box, "h", 1)
    )
    if bbox.x + bbox.w > width or bbox.y + bbox.h > height:
        raise MessageError("bbox kare dışına taşıyor")
    return VisionObject(_integer(raw, "track_id", 1), _text(raw, "class"), confidence, bbox)


@dataclass(frozen=True)
class _Header:
    kind: str
    session_id: str
    sequence: int
    timestamp_ms: int
    data: Mapping[str, Any]


def _header(datagram: bytes) -> _Header:
    try:
        data = json.loads(datagram.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise MessageError("JSON okunamadı") from exc
    if not isinstance(data, dict):
        raise MessageError("kök nesne olmalı")
    version = data.get("schema_version")
    if isinstance(version, bool) or version != SCHEMA_VERSION:
        raise MessageError(f"desteklenmeyen şema sürümü: {version!r}")
    kind = data.get("type")
    if kind not in ("detections", "status"):
        raise MessageError(f"bilinmeyen tür: {kind!r}")
    return _Header(
        kind, _text(data, "session_id"), _integer(data, "sequence", 0),
        _integer(data, "timestamp_ms", 0), data,
    )  # fmt: skip


def _frame(header: _Header) -> VisionFrame:
    frame = _mapping(header.data, "frame")
    width, height = _integer(frame, "width", 1), _integer(frame, "height", 1)
    objects = header.data.get("objects")
    if not isinstance(objects, list):
        raise MessageError("objects liste olmalı")
    return VisionFrame(
        header.session_id,
        header.sequence,
        header.timestamp_ms,
        _integer(frame, "id", 0),
        width,
        height,
        tuple(_object(item, width, height) for item in objects),
    )


class VisionLink:
    """Mesajları sırayla değerlendirir; kabul edilen tespitleri döndürür.

    `wall_ms` bu bilgisayarın Unix saati (görüntü işlemeyle aynı saat), `mono_s` tekdüze saattir.
    Reddedilenler `rejected` sayacında nedenine göre tutulur.
    """

    def __init__(self, config: VisionConfig) -> None:
        self._config = config
        self.session_id: str | None = None
        self._retired: set[str] = set()
        self._last_sequence = -1
        self._state: str | None = None
        self._status_at: float | None = None
        self.rejected: Counter[str] = Counter()

    def healthy(self, mono_s: float) -> bool:
        """Son durum `ok` ve yakın zamanda alındıysa True."""
        return (
            self._state == "ok"
            and self._status_at is not None
            and mono_s - self._status_at <= self._config.status_timeout_s
        )

    def accept(self, datagram: bytes, wall_ms: int, mono_s: float) -> VisionFrame | None:
        try:
            header = _header(datagram)
        except MessageError as exc:
            return self._reject("bozuk", str(exc))
        age_ms = wall_ms - header.timestamp_ms
        if not -self._config.max_age_s * MS_PER_S <= age_ms <= self._config.max_age_s * MS_PER_S:
            return self._reject("bayat", f"yaş {age_ms} ms")
        if header.session_id in self._retired:
            return self._reject("eski oturum", header.session_id)
        if header.session_id != self.session_id:
            if header.kind != "status":
                reason = "oturum yok" if self.session_id is None else "başka oturum"
                return self._reject(reason, header.session_id)
            self._switch(header.session_id)
        if header.sequence <= self._last_sequence:
            return self._reject("sıra", f"{header.sequence} <= {self._last_sequence}")
        if header.kind == "status":
            return self._status(header, mono_s)
        if not self.healthy(mono_s):
            return self._reject("durum ok değil", str(self._state))
        try:
            frame = _frame(header)
        except MessageError as exc:
            return self._reject("bozuk", str(exc))
        self._last_sequence = header.sequence
        return frame

    def _status(self, header: _Header, mono_s: float) -> VisionFrame | None:
        state = header.data.get("state")
        if state not in STATES:
            return self._reject("bozuk", f"bilinmeyen durum: {state!r}")
        self._last_sequence = header.sequence
        if state != self._state:
            logger.info("Görüntü işleme durumu: %s", state)
        self._state, self._status_at = state, mono_s
        return None

    def _switch(self, session_id: str) -> None:
        if self.session_id is not None:
            self._retired.add(self.session_id)
            logger.warning("Görüntü işleme oturumu değişti: %s -> %s", self.session_id, session_id)
        else:
            logger.info("Görüntü işleme oturumu: %s", session_id)
        self.session_id, self._last_sequence = session_id, -1
        self._state, self._status_at = None, None

    def _reject(self, reason: str, detail: str) -> VisionFrame | None:
        self.rejected[reason] += 1
        logger.debug("Görüntü mesajı reddedildi (%s): %s", reason, detail)
        return None


class DatagramSocket(Protocol):
    def recv(self, size: int, /) -> bytes: ...

    def close(self) -> None: ...


def open_socket(port: int) -> DatagramSocket:
    """Yalnız bu bilgisayardan gelenleri dinleyen, bekletmeyen UDP soketi."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_HOST, port))
    sock.setblocking(False)
    return sock


class VisionReceiver:
    """Soketteki bütün mesajları okuyup `VisionLink`ten geçirir; hiç beklemez."""

    def __init__(self, link: VisionLink, sock: DatagramSocket) -> None:
        self.link = link
        self._socket = sock

    def poll(self, wall_ms: int, mono_s: float) -> list[VisionFrame]:
        frames: list[VisionFrame] = []
        while True:
            try:
                datagram = self._socket.recv(MAX_DATAGRAM)
            except (BlockingIOError, InterruptedError):
                return frames
            except ConnectionResetError:  # Windows: önceki bir gönderimin ICMP hatası
                continue
            frame = self.link.accept(datagram, wall_ms, mono_s)
            if frame is not None:
                frames.append(frame)

    def close(self) -> None:
        self._socket.close()
