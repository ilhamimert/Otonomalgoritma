"""Soru masası: sıra, aralık, sınır, cevapsızlık ve cevapların süzgece etkisi."""

from __future__ import annotations

import pytest

from suyla_autonomy.config import ConfigError, OperatorConfig, VisionConfig, parse_config
from suyla_autonomy.detection_filter import Candidate, DetectionFilter
from suyla_autonomy.questions import LEFT_OPEN, OVER_LIMIT, UNANSWERED, Answer, Questions
from suyla_autonomy.vision_link import BoundingBox

CONFIG = OperatorConfig(question_interval_s=5.0, max_questions=3, answer_timeout_s=60.0)


def candidate(track: int, lat: float = -35.0, lon: float = 149.0) -> Candidate:
    return Candidate(
        "a", track, "person", 0.9, BoundingBox(1, 2, 3, 4), 0, track, 720, 576, lat, lon, 10.0
    )


def desk(config: OperatorConfig = CONFIG) -> Questions:
    return Questions(config, DetectionFilter(["person"], VisionConfig()))


def test_question_is_shown_once_and_answered() -> None:
    questions = desk()
    questions.offer(candidate(1), 10.0)

    shown = questions.tick(10.0)
    assert shown is not None and shown.number == 1
    assert questions.tick(11.0) is None  # aynı soru yeniden gösterilmez
    assert questions.answer("D", 12.0) == (Answer.CONTINUE, candidate(1))
    (event,) = questions.events
    assert (event.number, event.outcome, event.detected_at, event.decided_at) == (
        1,
        "d",
        10.0,
        12.0,
    )
    assert questions.current is None


def test_waiting_questions_are_shown_in_order_with_the_minimum_interval() -> None:
    questions = desk()
    for track in (1, 2):
        questions.offer(candidate(track), 0.0)
    questions.tick(0.0)
    questions.answer("d", 1.0)

    assert questions.tick(4.9) is None
    shown = questions.tick(5.0)
    assert shown is not None and shown.candidate.track_id == 2


def test_unanswered_question_is_recorded_and_the_next_one_follows() -> None:
    questions = desk()
    for track in (1, 2):
        questions.offer(candidate(track), 0.0)
    questions.tick(0.0)

    shown = questions.tick(60.0)

    assert [e.outcome for e in questions.events] == [UNANSWERED]
    assert shown is not None and shown.candidate.track_id == 2


def test_questions_over_the_limit_are_only_recorded() -> None:
    questions = desk()
    for track in range(1, 6):
        questions.offer(candidate(track), float(track))

    assert [(e.number, e.outcome) for e in questions.events] == [(4, OVER_LIMIT), (5, OVER_LIMIT)]
    asked = []
    now = 10.0
    while (shown := questions.tick(now)) is not None or questions.current is not None:
        if shown is not None:
            asked.append(shown.number)
            questions.answer("d", now)
        now += 5.0
    assert asked == [1, 2, 3]


def test_zero_limit_means_record_only() -> None:
    questions = desk(OperatorConfig(max_questions=0))
    questions.offer(candidate(1), 0.0)

    assert questions.tick(0.0) is None
    assert questions.events[0].outcome == OVER_LIMIT


@pytest.mark.parametrize("key", ["x", "", "dd", "q"])
def test_unknown_key_changes_nothing(key: str) -> None:
    questions = desk()
    questions.offer(candidate(1), 0.0)
    questions.tick(0.0)

    assert questions.answer(key, 1.0) is None
    assert questions.current is not None and questions.events == []


def test_answer_without_a_question_does_nothing() -> None:
    assert desk().answer("t", 0.0) is None


@pytest.mark.parametrize(("key", "answer"), [("t", Answer.REVISIT), ("i", Answer.CANCEL)])
def test_revisit_and_cancel_are_returned_to_the_caller(key: str, answer: Answer) -> None:
    questions = desk()
    questions.offer(candidate(1), 0.0)
    questions.tick(0.0)

    assert questions.answer(key, 1.0) == (answer, candidate(1))


def test_false_alarm_shrinks_the_remembered_place() -> None:
    detections = DetectionFilter(["person"], VisionConfig())
    questions = Questions(CONFIG, detections)
    questions.offer(candidate(1), 0.0)
    questions.tick(0.0)
    assert detections._near_asked("person", (-35.0 + 5e-5, 149.0))  # ~5,6 m: 10 m içinde

    questions.answer("y", 1.0)

    assert not detections._near_asked("person", (-35.0 + 5e-5, 149.0))
    assert detections._near_asked("person", (-35.0 + 1e-5, 149.0))  # ~1,1 m


def test_closing_records_every_open_question() -> None:
    questions = desk()
    for track in (1, 2):
        questions.offer(candidate(track), 0.0)
    questions.tick(0.0)

    questions.close_all(30.0)

    assert [(e.number, e.outcome) for e in questions.events] == [(1, LEFT_OPEN), (2, LEFT_OPEN)]
    assert questions.current is None and questions.tick(100.0) is None


def test_operator_and_new_settings_are_validated() -> None:
    config = parse_config({"operator": {"max_questions": 10}})
    assert config.operator == OperatorConfig(5.0, 10, 60.0)
    assert config.mission.inspect_timeout_s == 120.0 and config.vision.false_alarm_radius_m == 3.0
    for section, raw in (
        ("operator", {"answer_timeout_s": 0}),
        ("operator", {"max_questions": -1}),
        ("operator", {"question_interval_s": -1}),
        ("mission", {"inspect_timeout_s": 0}),
        ("vision", {"false_alarm_radius_m": 20}),
    ):
        with pytest.raises(ConfigError, match=section):
            parse_config({section: raw})


def test_new_question_waits_while_showing_is_paused_but_timeout_still_runs() -> None:
    questions = desk()
    for track in (1, 2):
        questions.offer(candidate(track), 0.0)
    questions.tick(0.0)

    assert questions.tick(60.0, show_next=False) is None  # 1. soru cevapsız kapandı
    assert [e.outcome for e in questions.events] == [UNANSWERED]
    assert questions.current is None
    shown = questions.tick(61.0)
    assert shown is not None and shown.candidate.track_id == 2
