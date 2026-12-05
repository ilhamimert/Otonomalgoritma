"""Tespit süzgeci: yalnız aranan, güvenli, tekrar görülen ve daha önce sorulmamış nesne."""

from __future__ import annotations

from dataclasses import replace

import pytest

from suyla_autonomy.config import VisionConfig
from suyla_autonomy.detection_filter import Candidate, DetectionFilter
from suyla_autonomy.mission import offset_position
from suyla_autonomy.vehicle import Position
from suyla_autonomy.vision_link import BoundingBox, VisionFrame, VisionObject

HOME = Position(-35.3632, 149.1652, 0.0)
HERE = Position(HOME.lat, HOME.lon, 10.0)
CONFIG = VisionConfig(min_confidence=0.5, confirm_frames=3, dedup_radius_m=10.0)


def item(track: int, name: str = "person", confidence: float = 0.8) -> VisionObject:
    return VisionObject(track, name, confidence, BoundingBox(10, 20, 30, 40))


def frame(*objects: VisionObject, session: str = "a", sequence: int = 1) -> VisionFrame:
    return VisionFrame(session, sequence, 1_000 + sequence, sequence, 720, 576, objects)


def feed(
    detector: DetectionFilter,
    *objects: VisionObject,
    times: int,
    position: Position | None = HERE,
    session: str = "a",
) -> list[Candidate | None]:
    return [
        detector.offer(frame(*objects, session=session, sequence=i), position)
        for i in range(1, times + 1)
    ]


def at(north_m: float, east_m: float) -> Position:
    return Position(*offset_position(HOME, north_m, east_m), 10.0)


def test_target_is_offered_after_confirm_frames_with_frame_and_position() -> None:
    results = feed(DetectionFilter(["person"], CONFIG), item(3), times=3)

    assert results[:2] == [None, None]
    candidate = results[2]
    assert candidate is not None
    assert (candidate.track_id, candidate.class_name, candidate.confidence) == (3, "person", 0.8)
    assert (candidate.frame_id, candidate.timestamp_ms, candidate.frame_width) == (3, 1_003, 720)
    assert (candidate.latitude, candidate.longitude, candidate.altitude_m) == (
        HOME.lat,
        HOME.lon,
        10,
    )
    assert candidate.bbox == BoundingBox(10, 20, 30, 40)


@pytest.mark.parametrize("other", ["bird", "drone", "car", "airplane"])
def test_classes_not_searched_for_never_produce_a_question(other: str) -> None:
    detector = DetectionFilter(["person"], CONFIG)

    assert feed(detector, item(1, other, 0.99), times=20) == [None] * 20


def test_low_confidence_frames_do_not_count() -> None:
    detector = DetectionFilter(["person"], CONFIG)
    feed(detector, item(3, confidence=0.49), times=10)

    assert feed(detector, item(3), times=3)[-1] is not None


def test_asked_track_is_not_asked_again() -> None:
    detector = DetectionFilter(["person"], CONFIG)
    candidate = feed(detector, item(3), times=3)[-1]
    assert candidate is not None
    detector.mark_asked(candidate)

    assert feed(detector, item(3), times=5, position=at(50, 0)) == [None] * 5


def test_new_track_near_an_asked_place_is_not_asked_but_far_one_is() -> None:
    detector = DetectionFilter(["person"], CONFIG)
    first = feed(detector, item(3), times=3)[-1]
    assert first is not None
    detector.mark_asked(first)

    assert feed(detector, item(7), times=4, position=at(9, 0))[-1] is None  # aynı kişi, yeni numara
    assert feed(detector, item(8), times=4, position=at(11, 0))[-1] is not None


def test_place_memory_is_per_class() -> None:
    detector = DetectionFilter(["person", "car"], CONFIG)
    first = feed(detector, item(3), times=3)[-1]
    assert first is not None
    detector.mark_asked(first)

    candidate = feed(detector, item(4, "car"), times=3)[-1]
    assert candidate is not None and candidate.class_name == "car"


def test_most_confident_ready_object_is_offered_first() -> None:
    detector = DetectionFilter(["person"], CONFIG)

    candidate = feed(detector, item(1, confidence=0.6), item(2, confidence=0.9), times=3)[-1]

    assert candidate is not None and candidate.track_id == 2


def test_unknown_position_produces_no_candidate_but_frames_still_count() -> None:
    detector = DetectionFilter(["person"], CONFIG)

    assert feed(detector, item(3), times=3, position=None) == [None] * 3
    assert detector.offer(frame(item(3), sequence=4), HERE) is not None


def test_new_session_resets_track_numbers_but_keeps_asked_places() -> None:
    detector = DetectionFilter(["person"], CONFIG)
    first = feed(detector, item(3), times=3)[-1]
    assert first is not None
    detector.mark_asked(first)

    # Görüntü işleme yeniden başladı: 3 numarası artık başka bir nesne olabilir.
    assert feed(detector, item(3), times=3, position=at(30, 0), session="b")[-1] is not None
    assert feed(detector, item(5), times=3, position=at(2, 0), session="b")[-1] is None


def test_unasked_candidate_is_offered_again() -> None:
    """Operatöre sorulmadıysa (ör. başka soru beklerken) aday kaybolmaz."""
    detector = DetectionFilter(["person"], CONFIG)
    first = feed(detector, item(3), times=3)[-1]
    assert first is not None

    assert detector.offer(frame(item(3), sequence=4), HERE) == replace(
        first, frame_id=4, timestamp_ms=1_004
    )


def test_false_alarm_place_hides_only_the_close_surroundings() -> None:
    detector = DetectionFilter(["person"], CONFIG)
    first = feed(detector, item(3), times=3)[-1]
    assert first is not None
    detector.mark_asked(first)
    detector.mark_false_alarm(first)  # operatör "yanlış alarm" dedi

    assert feed(detector, item(7), times=4, position=at(2, 0))[-1] is None
    assert feed(detector, item(8), times=4, position=at(5, 0))[-1] is not None
