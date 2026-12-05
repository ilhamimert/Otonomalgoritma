"""Görüntü işleme mesajları: yalnız geçerli, taze, `ok` ve aynı oturumdan olanlar kabul edilir."""

from __future__ import annotations

import json
from typing import Any

import pytest

from suyla_autonomy.config import ConfigError, VisionConfig, parse_config
from suyla_autonomy.vision_link import BoundingBox, VisionLink, VisionReceiver

NOW_MS = 1_800_000_000_000
A, B = "oturum-a", "oturum-b"


def status(session: str, sequence: int, state: str = "ok", age_ms: int = 0) -> bytes:
    message = {
        "schema_version": 1, "type": "status", "session_id": session, "sequence": sequence,
        "timestamp_ms": NOW_MS - age_ms, "state": state, "fps": 30.0,
    }  # fmt: skip
    return json.dumps(message).encode()


def person(**changes: Any) -> dict[str, Any]:
    item = {"track_id": 3, "class": "person", "confidence": 0.82,
            "bbox": {"x": 312, "y": 140, "w": 28, "h": 66}}  # fmt: skip
    item.update(changes)
    return item


def detections(
    session: str, sequence: int, objects: list[Any] | None = None, age_ms: int = 0, **top: Any
) -> bytes:
    message = {
        "schema_version": 1, "type": "detections", "session_id": session, "sequence": sequence,
        "timestamp_ms": NOW_MS - age_ms, "frame": {"id": 9812, "width": 720, "height": 576},
        "objects": [person()] if objects is None else objects,
    }  # fmt: skip
    message.update(top)
    return json.dumps(message).encode()


def ready_link() -> VisionLink:
    link = VisionLink(VisionConfig())
    assert link.accept(status(A, 1), NOW_MS, 0.0) is None
    return link


def test_detection_after_ok_status_is_accepted() -> None:
    frame = ready_link().accept(detections(A, 2), NOW_MS, 0.5)

    assert frame is not None
    assert (frame.session_id, frame.sequence, frame.frame_id) == (A, 2, 9812)
    assert (frame.width, frame.height) == (720, 576)
    (item,) = frame.objects
    assert (item.track_id, item.class_name, item.confidence) == (3, "person", 0.82)
    assert item.bbox == BoundingBox(312, 140, 28, 66)


def test_empty_object_list_is_a_valid_frame() -> None:
    frame = ready_link().accept(detections(A, 2, objects=[]), NOW_MS, 0.5)

    assert frame is not None and frame.objects == ()


def test_detection_before_any_status_is_ignored() -> None:
    link = VisionLink(VisionConfig())

    assert link.accept(detections(A, 1), NOW_MS, 0.0) is None
    assert link.rejected["oturum yok"] == 1


@pytest.mark.parametrize("state", ["no_frame", "frozen", "degraded", "error"])
def test_detection_is_ignored_while_state_is_not_ok(state: str) -> None:
    link = ready_link()
    link.accept(status(A, 2, state), NOW_MS, 0.1)

    assert link.accept(detections(A, 3), NOW_MS, 0.2) is None
    assert link.rejected["durum ok değil"] == 1
    link.accept(status(A, 4), NOW_MS, 0.3)
    assert link.accept(detections(A, 5), NOW_MS, 0.4) is not None


def test_detection_is_ignored_when_status_stops_arriving() -> None:
    link = ready_link()

    assert link.healthy(2.5)
    assert not link.healthy(2.6)
    assert link.accept(detections(A, 2), NOW_MS, 2.6) is None
    assert link.rejected["durum ok değil"] == 1


@pytest.mark.parametrize("age_ms", [1001, -1001])
def test_stale_or_future_message_is_ignored(age_ms: int) -> None:
    link = ready_link()

    assert link.accept(detections(A, 2, age_ms=age_ms), NOW_MS, 0.5) is None
    assert link.accept(detections(A, 3, age_ms=1000), NOW_MS, 0.5) is not None
    assert link.rejected["bayat"] == 1


def test_stale_status_does_not_count_as_ok() -> None:
    link = VisionLink(VisionConfig())
    link.accept(status(A, 1, age_ms=5000), NOW_MS, 0.0)

    assert not link.healthy(0.0)
    assert link.accept(detections(A, 2), NOW_MS, 0.1) is None


def test_old_or_repeated_sequence_is_ignored() -> None:
    link = ready_link()
    assert link.accept(detections(A, 5), NOW_MS, 0.1) is not None

    assert link.accept(detections(A, 5), NOW_MS, 0.2) is None
    assert link.accept(detections(A, 4), NOW_MS, 0.2) is None
    assert link.accept(status(A, 3), NOW_MS, 0.2) is None
    assert link.rejected["sıra"] == 3


def test_other_session_is_ignored_until_its_status_and_old_session_never_returns() -> None:
    link = ready_link()

    assert link.accept(detections(B, 10), NOW_MS, 0.1) is None
    assert link.rejected["başka oturum"] == 1
    link.accept(status(B, 1), NOW_MS, 0.2)  # görüntü işleme yeniden başladı
    assert link.session_id == B
    assert link.accept(detections(B, 2), NOW_MS, 0.3) is not None
    # Eski oturumun geciken mesajları, durum mesajı dahil, atılır ve oturum geri dönmez.
    assert link.accept(status(A, 50), NOW_MS, 0.4) is None
    assert link.accept(detections(A, 51), NOW_MS, 0.4) is None
    assert link.session_id == B
    assert link.rejected["eski oturum"] == 2


def test_new_session_must_report_ok_before_its_detections_count() -> None:
    link = ready_link()
    link.accept(status(B, 1, "frozen"), NOW_MS, 0.1)

    assert link.accept(detections(B, 2), NOW_MS, 0.2) is None
    assert link.rejected["durum ok değil"] == 1


@pytest.mark.parametrize(
    "datagram",
    [
        b"{bozuk",
        b"\xff\xfe",
        b"[1, 2]",
        detections(A, 2, schema_version=2),
        detections(A, 2, schema_version=True),
        detections(A, 2, type="komut"),
        detections(A, -1),
        detections(A, 2, session_id=""),
        detections(A, 2, objects=[person(confidence=1.5)]),
        detections(A, 2, objects=[person(confidence=True)]),
        detections(A, 2, objects=[person(track_id=0)]),
        detections(A, 2, objects=[person(**{"class": ""})]),
        detections(A, 2, objects=[person(bbox={"x": 700, "y": 0, "w": 30, "h": 10})]),
        detections(A, 2, objects=[person(bbox={"x": 0, "y": 0, "w": 0, "h": 10})]),
        detections(A, 2, objects=["person"]),
        detections(A, 2).replace(b'"objects"', b'"nesneler"'),
        detections(A, 2, frame={"id": 1, "width": 0, "height": 576}),
        status(A, 2, state="iyi"),
    ],
)
def test_malformed_message_is_ignored_and_does_not_advance_sequence(datagram: bytes) -> None:
    link = ready_link()

    assert link.accept(datagram, NOW_MS, 0.1) is None
    assert link.rejected["bozuk"] == 1
    assert link.accept(detections(A, 2), NOW_MS, 0.2) is not None


class FakeSocket:
    def __init__(self, *items: bytes | type[Exception]) -> None:
        self.items = list(items)
        self.closed = False

    def recv(self, size: int, /) -> bytes:
        if not self.items:
            raise BlockingIOError
        item = self.items.pop(0)
        if isinstance(item, type):
            raise item
        return item

    def close(self) -> None:
        self.closed = True


def test_receiver_drains_every_waiting_datagram_without_blocking() -> None:
    sock = FakeSocket(status(A, 1), detections(A, 2), ConnectionResetError, b"{", detections(A, 3))
    receiver = VisionReceiver(VisionLink(VisionConfig()), sock)

    frames = receiver.poll(NOW_MS, 0.0)

    assert [f.sequence for f in frames] == [2, 3]
    assert receiver.poll(NOW_MS, 0.1) == []
    receiver.close()
    assert sock.closed


def test_vision_config_defaults_and_validation() -> None:
    assert parse_config({}).vision == VisionConfig(5006, 1.0, 2.5)
    assert parse_config({"vision": {"port": 6000}}).vision.port == 6000
    for raw in ({"port": 0}, {"port": 70000}, {"max_age_s": 0}, {"status_timeout_s": -1}):
        with pytest.raises(ConfigError, match="vision"):
            parse_config({"vision": raw})
    with pytest.raises(ConfigError, match="bilinmeyen"):
        parse_config({"vision": {"adres": "0.0.0.0"}})


def test_filter_settings_are_validated() -> None:
    config = parse_config({"vision": {"min_confidence": 0.6, "confirm_frames": 2}}).vision
    assert (config.min_confidence, config.confirm_frames, config.dedup_radius_m) == (0.6, 2, 10.0)
    for raw in ({"min_confidence": 0}, {"min_confidence": 1.1}, {"confirm_frames": 0},
                {"dedup_radius_m": -1}):  # fmt: skip
        with pytest.raises(ConfigError, match="vision"):
            parse_config({"vision": raw})
