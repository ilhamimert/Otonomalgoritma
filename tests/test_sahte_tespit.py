"""Sahte görüntü işleme: yalnız geçerli insan soru üretir; geçersizler doğru nedenle atılır."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import sahte_tespit as st

from suyla_autonomy.config import VisionConfig
from suyla_autonomy.detection_filter import DetectionFilter
from suyla_autonomy.vehicle import Position
from suyla_autonomy.vision_link import VisionLink

WALL_MS = 1_800_000_000_000
HERE = Position(-35.36, 149.16, 10.0)


def play(events: list[st.Event], seconds: float) -> tuple[list[float], VisionLink, list[bytes]]:
    """Mesajları gerçek okuyucu ve süzgeçten geçirir; aday çıkan anları döndürür."""
    vision = st.FakeVision(events, session_id="sahte")
    link = VisionLink(VisionConfig())
    detections = DetectionFilter(["person"], VisionConfig())
    found: list[float] = []
    sent: list[bytes] = []
    elapsed = 0.0
    while elapsed < seconds:
        wall = WALL_MS + round(elapsed * 1000)
        for datagram in vision.step(elapsed, wall):
            sent.append(datagram)
            frame = link.accept(datagram, wall, elapsed)
            if frame is not None:
                candidate = detections.offer(frame, HERE)
                if candidate is not None:
                    detections.mark_asked(candidate)
                    found.append(round(elapsed, 1))
        elapsed += 0.01
    return found, link, sent


def test_valid_person_produces_one_question_soon_after_it_appears() -> None:
    found, link, _ = play([st.Event("insan", 3.0, 2.0)], 8.0)

    assert len(found) == 1 and 3.0 <= found[0] <= 3.5
    assert sum(link.rejected.values()) == 0


@pytest.mark.parametrize(
    ("kind", "reason"),
    [("bayat", "bayat"), ("donmus", "durum ok değil"), ("baska-oturum", "başka oturum")],
)
def test_invalid_person_is_ignored_for_the_right_reason(kind: str, reason: str) -> None:
    found, link, _ = play([st.Event(kind, 3.0, 2.0)], 8.0)

    assert found == []
    assert link.rejected[reason] > 30  # 2 sn boyunca her kare


def test_frozen_state_lasts_longer_than_the_person_and_then_recovers() -> None:
    found, link, _ = play([st.Event("donmus", 1.0, 2.0), st.Event("insan", 6.0, 2.0)], 9.0)

    assert len(found) == 1 and found[0] >= 6.0  # donma bitince gerçek insan yine sorulur


def test_messages_follow_the_schema_and_sequence_grows() -> None:
    _, _, sent = play([st.Event("insan", 0.5, 1.0)], 2.0)
    messages = [json.loads(d) for d in sent]

    own = [m for m in messages if m["session_id"] == "sahte"]
    assert [m["sequence"] for m in own] == list(range(1, len(own) + 1))
    assert {m["type"] for m in own} == {"status", "detections"}
    assert sum(m["type"] == "status" for m in own) == 2  # saniyede bir
    assert 55 <= sum(m["type"] == "detections" for m in own) <= 62  # saniyede 30


def test_each_person_event_gets_its_own_track() -> None:
    vision = st.FakeVision([st.Event("insan", 0, 1), st.Event("insan", 2, 1)])
    tracks: set[int] = set()
    for step in range(300):
        for datagram in vision.step(step / 100, WALL_MS):
            message = json.loads(datagram)
            tracks.update(o["track_id"] for o in message.get("objects", []))

    assert tracks == {1, 2}


def test_command_line_rejects_bad_values_and_sends_only_to_this_computer() -> None:
    assert st.main(["--port", "0"]) == 2
    assert st.HOST == "127.0.0.1"


def test_run_sends_for_the_requested_time() -> None:
    now = [0.0]
    sent: list[bytes] = []

    count = st.run(
        st.FakeVision([]),
        1.0,
        sent.append,
        clock=lambda: now[0],
        wall_ms=lambda: WALL_MS,
        sleep=lambda s: now.__setitem__(0, now[0] + 0.01),
    )

    assert count == len(sent) and 28 <= count <= 33


def test_recording_is_replayed_at_its_own_pace_with_fresh_timestamps() -> None:
    lines = [
        json.dumps({"type": "status", "timestamp_ms": 5_000, "sequence": 1}),
        json.dumps({"type": "detections", "timestamp_ms": 5_100, "sequence": 2}),
        json.dumps({"type": "status", "timestamp_ms": 6_000, "sequence": 3}),
    ]
    replay = st.Replay(lines)

    assert replay.duration_s == 1.0
    first = [json.loads(d) for d in replay.step(0.0, WALL_MS)]
    assert [m["sequence"] for m in first] == [1]
    assert first[0]["timestamp_ms"] == WALL_MS
    second = [json.loads(d) for d in replay.step(0.5, WALL_MS + 500)]
    assert [(m["sequence"], m["timestamp_ms"]) for m in second] == [(2, WALL_MS + 100)]
    assert [json.loads(d)["sequence"] for d in replay.step(1.0, WALL_MS + 1000)] == [3]
    assert replay.step(2.0, WALL_MS + 2000) == []


def test_replayed_real_recording_passes_the_reader() -> None:
    """Gerçek uygulamanın biçimindeki kayıt, oynatılınca okuyucudan geçer."""
    vision = st.FakeVision([st.Event("insan", 0.2, 1.0)], session_id="kayit")
    lines = []
    for step in range(200):
        lines += [d.decode() for d in vision.step(step / 100, WALL_MS + step * 10)]
    replay = st.Replay(lines)
    link = VisionLink(VisionConfig())
    accepted = 0
    for step in range(250):
        wall = 1_900_000_000_000 + step * 10
        for datagram in replay.step(step / 100, wall):
            accepted += link.accept(datagram, wall, step / 100) is not None

    assert accepted > 50 and sum(link.rejected.values()) <= 1  # ilk durumdan önceki kare


def test_empty_recording_is_refused(tmp_path: Path) -> None:
    empty = tmp_path / "bos.jsonl"
    empty.write_text("", encoding="utf-8")

    assert st.main(["--kayit", str(empty)]) == 2
