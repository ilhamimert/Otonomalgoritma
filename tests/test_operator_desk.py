"""Operatör masası: tespit sorulur, tuşlar göreve iletilir, her sonuç kayda yazılır."""

from __future__ import annotations

import json
import logging
import os
import time
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest
from fakes import HOME, Clock, Factory, FakeHelicopter, HelicopterTransport

from suyla_autonomy.__main__ import run
from suyla_autonomy.commands import PositionTarget
from suyla_autonomy.config import AppConfig, MissionConfig, OperatorConfig, VisionConfig
from suyla_autonomy.detection_filter import DetectionFilter
from suyla_autonomy.mission import Phase, distance_m
from suyla_autonomy.operator_desk import DetectionLog, LineKeys, OperatorDesk, event_record
from suyla_autonomy.questions import LEFT_OPEN, Questions
from suyla_autonomy.routes import get_route
from suyla_autonomy.vehicle import Position, Snapshot
from suyla_autonomy.vision_link import VisionLink, VisionReceiver

SESSION = "oturum"


class VisionFeed:
    """Sahte görüntü işleme: her yeni saat anında `ok` durumu; `visible()` iken bir insan."""

    def __init__(self, clock: Clock, visible: Callable[[], bool], healthy: bool = True) -> None:
        self.clock, self.visible, self.healthy = clock, visible, healthy
        self.sequence = 0
        self.items: list[bytes] = []
        self.last: float | None = None
        self.closed = False

    def _message(self, **fields: Any) -> bytes:
        self.sequence += 1
        header = {"schema_version": 1, "session_id": SESSION, "sequence": self.sequence,
                  "timestamp_ms": round(self.clock.now * 1000)}  # fmt: skip
        return json.dumps(header | fields).encode()

    def recv(self, size: int, /) -> bytes:
        if not self.items and self.clock.now != self.last:
            self.last = self.clock.now
            if self.healthy:
                self.items.append(self._message(type="status", state="ok", fps=30.0))
            if self.healthy and self.visible():
                person = {"track_id": 7, "class": "person", "confidence": 0.9,
                          "bbox": {"x": 300, "y": 200, "w": 20, "h": 40}}  # fmt: skip
                frame = {"id": self.sequence, "width": 720, "height": 576}
                self.items.append(self._message(type="detections", frame=frame, objects=[person]))
        if not self.items:
            raise BlockingIOError
        return self.items.pop(0)

    def close(self) -> None:
        self.closed = True


class ScriptedKeys:
    def __init__(self) -> None:
        self.script: Callable[[], list[str]] = list

    def poll(self) -> list[str]:
        return self.script()


def make_desk(
    clock: Clock, feed: VisionFeed, keys: ScriptedKeys, log_path: Path, **operator: Any
) -> OperatorDesk:
    vision = VisionConfig(confirm_frames=3)
    detections = DetectionFilter(["person"], vision)
    return OperatorDesk(
        VisionReceiver(VisionLink(vision), feed),
        detections,
        Questions(OperatorConfig(**operator), detections),
        keys,
        DetectionLog(log_path),
        lambda: round(clock.now * 1000),
    )


def records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text("utf-8").splitlines()]


# --- tam döngü: sahte helikopter, gerçek Link, güvenlik kapısı ve görev ----------------------


def test_detection_is_asked_and_revisit_then_continue_finishes_the_mission(
    tmp_path: Path,
) -> None:
    heli, clock = FakeHelicopter(), Clock()
    transport = HelicopterTransport(heli)

    def north_m() -> float:
        return distance_m(HOME.lat, HOME.lon, heli.lat, HOME.lon)

    feed = VisionFeed(clock, lambda: heli.alt > 9 and 10 <= north_m() <= 14)
    keys = ScriptedKeys()
    log_path = tmp_path / "tespitler.jsonl"
    desk = make_desk(clock, feed, keys, log_path)
    state: dict[str, Any] = {"shown": None, "answered": False, "inspect": None, "resumed": False}

    def script() -> list[str]:
        """Operatör soruyu 3 sn düşünüp `t` der; tespit noktasında 3 sn bakıp `d` der."""
        if desk.questions.current is not None and state["shown"] is None:
            state["shown"] = clock.now
        if not state["answered"] and state["shown"] is not None and clock.now - state["shown"] >= 3:
            state["answered"] = True
            return ["t"]
        if mission_phase() is Phase.INSPECT and state["inspect"] is None:
            state["inspect"] = clock.now
        waited = state["inspect"] is not None and clock.now - state["inspect"] >= 3.0
        if waited and not state["resumed"]:
            state["resumed"] = True
            return ["d"]
        return []

    phases: list[Phase] = []

    def mission_phase() -> Phase | None:
        return phases[-1] if phases else None

    keys.script = script
    original_step = desk.step

    def recording_step(mission: Any, snapshot: Snapshot, now: float) -> None:
        if not phases or phases[-1] is not mission.phase:
            phases.append(mission.phase)
        original_step(mission, snapshot, now)

    desk.step = recording_step  # type: ignore[method-assign]
    code = run(
        AppConfig(mission=MissionConfig(hold_s=1.0)),
        600.0,
        Factory(transport),
        clock,
        clock.sleep,
        route=get_route("tek-nokta"),
        exit_when_done=True,
        desk=desk,
    )

    assert code == 0
    assert heli.armed is False and heli.alt == 0.0
    detour = [p for p in phases if p in (Phase.REVISIT, Phase.INSPECT, Phase.REJOIN)]
    assert detour == [Phase.REVISIT, Phase.INSPECT, Phase.REJOIN]
    assert state["resumed"]
    (record,) = records(log_path)
    assert record["sonuc"] == "t" and record["sinif"] == "person" and record["takip"] == 7
    revisit = PositionTarget(record["helikopter"]["enlem"], record["helikopter"]["boylam"], 10.0)
    assert revisit in transport.sent  # tespit noktasına, rota irtifasında dönüldü
    assert 10 <= distance_m(HOME.lat, HOME.lon, revisit.lat, HOME.lon) <= 14
    assert feed.closed


def test_unhealthy_vision_produces_no_question_and_the_mission_flies_normally(
    tmp_path: Path, caplog: pytest.LogCaptureFixture
) -> None:
    heli, clock = FakeHelicopter(), Clock()
    feed = VisionFeed(clock, lambda: True, healthy=False)
    desk = make_desk(clock, feed, ScriptedKeys(), tmp_path / "t.jsonl")

    with caplog.at_level(logging.WARNING):
        code = run(
            AppConfig(mission=MissionConfig(hold_s=1.0)),
            400.0,
            Factory(HelicopterTransport(heli)),
            clock,
            clock.sleep,
            route=get_route("tek-nokta"),
            exit_when_done=True,
            desk=desk,
        )

    assert code == 0
    assert records(tmp_path / "t.jsonl") == []
    assert "Görüntü işlemeden geçerli mesaj yok" in caplog.text


# --- masa tek başına: sahte görev ------------------------------------------------------------


class FakeMission:
    def __init__(self, phase: Phase = Phase.GOTO) -> None:
        self.phase = phase
        self.home: Position | None = HOME
        self.calls: list[str] = []

    def revisit(self, lat: float, lon: float, snapshot: Snapshot, now: float) -> bool:
        self.calls.append("revisit")
        return True

    def resume(self, now: float) -> bool:
        self.calls.append("resume")
        return True

    def cancel(self, snapshot: Snapshot, now: float) -> None:
        self.calls.append("cancel")


SNAPSHOT = Snapshot(None, Position(HOME.lat, HOME.lon, 10.0), None, None, None, None)


def desk_with_question(tmp_path: Path, keys: ScriptedKeys) -> tuple[OperatorDesk, Clock]:
    clock = Clock()
    desk = make_desk(clock, VisionFeed(clock, lambda: True), keys, tmp_path / "t.jsonl")
    mission = FakeMission()
    for _ in range(4):
        desk.step(mission, SNAPSHOT, clock.now)
        clock.sleep(0.05)
    assert desk.questions.current is not None
    return desk, clock


@pytest.mark.parametrize(("key", "call"), [("t", "revisit"), ("i", "cancel"), ("d", None)])
def test_answer_key_is_passed_to_the_mission(tmp_path: Path, key: str, call: str | None) -> None:
    keys = ScriptedKeys()
    desk, clock = desk_with_question(tmp_path, keys)
    mission = FakeMission()
    keys.script = lambda: [key]

    desk.step(mission, SNAPSHOT, clock.now)

    assert mission.calls == ([] if call is None else [call])
    assert desk.questions.current is None


def test_invalid_key_keeps_the_question(tmp_path: Path) -> None:
    keys = ScriptedKeys()
    desk, clock = desk_with_question(tmp_path, keys)
    keys.script = lambda: ["x"]
    mission = FakeMission()

    desk.step(mission, SNAPSHOT, clock.now)

    assert desk.questions.current is not None and mission.calls == []


@pytest.mark.parametrize(
    ("phase", "key", "calls"),
    [
        (Phase.INSPECT, "d", ["resume"]),
        (Phase.REVISIT, "d", ["resume"]),
        (Phase.GOTO, "d", []),
        (Phase.GOTO, "i", ["cancel"]),
        (Phase.INSPECT, "t", []),
    ],
)
def test_keys_without_a_question(tmp_path: Path, phase: Phase, key: str, calls: list[str]) -> None:
    clock = Clock()
    keys = ScriptedKeys()
    keys.script = lambda: [key]
    desk = make_desk(clock, VisionFeed(clock, lambda: False), keys, tmp_path / "t.jsonl")
    mission = FakeMission(phase)

    desk.step(mission, SNAPSHOT, clock.now)

    assert mission.calls == calls


@pytest.mark.parametrize("phase", [Phase.TAKEOFF, Phase.REVISIT, Phase.INSPECT, Phase.RETURN])
def test_detections_are_not_asked_outside_the_scan(tmp_path: Path, phase: Phase) -> None:
    clock = Clock()
    desk = make_desk(clock, VisionFeed(clock, lambda: True), ScriptedKeys(), tmp_path / "t.jsonl")
    for _ in range(10):
        desk.step(FakeMission(phase), SNAPSHOT, clock.now)
        clock.sleep(0.05)

    assert desk.questions.current is None and desk.questions.events == []


def test_finish_records_open_questions_once_and_closes_everything(tmp_path: Path) -> None:
    desk, clock = desk_with_question(tmp_path, ScriptedKeys())

    desk.finish(clock.now)
    desk.finish(clock.now)

    (record,) = records(tmp_path / "t.jsonl")
    assert record["sonuc"] == LEFT_OPEN


def test_record_has_times_detection_and_helicopter_position(tmp_path: Path) -> None:
    desk, clock = desk_with_question(tmp_path, ScriptedKeys())
    event = desk.questions.events  # henüz boş
    assert event == []
    desk.finish(clock.now)
    record = event_record(desk.questions.events[0], 1_800_000_000_000)

    assert record["karar_zamani"] == "2027-01-15T08:00:00.000+00:00"
    assert record["tespit_zamani"].startswith("1970-01-01T00:01:40.1")  # sahte saat (100 sn)
    assert record["kutu"] == {"x": 300, "y": 200, "w": 20, "h": 40}
    assert record["kare_boyutu"] == [720, 576] and record["oturum"] == SESSION
    assert record["helikopter"] == {"enlem": HOME.lat, "boylam": HOME.lon, "irtifa_m": 10.0}


def test_line_keys_take_the_first_letter_of_each_line_without_waiting() -> None:
    read_fd, write_fd = os.pipe()
    keys = LineKeys(read_fd)
    try:
        started = time.monotonic()
        assert keys.poll() == []  # boş boru: beklemeden döner
        assert time.monotonic() - started < 0.5
        os.write(write_fd, b"t\n\n  devam\ny")
        assert keys.poll() == ["t", "d"]  # yarım satır ("y") henüz tuş değil
        os.write(write_fd, b"\n")
        assert keys.poll() == ["y"]
    finally:
        os.close(write_fd)
    assert keys.poll() == []  # kapanan boru hata vermez
    os.close(read_fd)


def test_unreadable_input_gives_no_keys() -> None:
    assert LineKeys(-1).poll() == []


def test_ignored_messages_are_reported_with_their_reason(
    tmp_path: Path, caplog: pytest.LogCaptureFixture
) -> None:
    clock = Clock()
    feed = VisionFeed(clock, lambda: False)
    desk = make_desk(clock, feed, ScriptedKeys(), tmp_path / "t.jsonl")
    stale = json.dumps({"schema_version": 1, "type": "detections", "session_id": SESSION,
                        "sequence": 999, "timestamp_ms": 0, "frame": {"id": 1, "width": 9,
                        "height": 9}, "objects": []}).encode()  # fmt: skip
    feed.items.append(stale)

    with caplog.at_level(logging.WARNING):
        desk.step(FakeMission(), SNAPSHOT, clock.now)
        clock.sleep(0.5)
        desk.step(FakeMission(), SNAPSHOT, clock.now)  # aynı sayı yeniden yazılmaz

    assert caplog.text.count("Görüntü mesajı yok sayıldı: bayat 1") == 1


def test_no_new_question_is_shown_while_holding_at_a_detection(tmp_path: Path) -> None:
    keys = ScriptedKeys()
    desk, clock = desk_with_question(tmp_path, keys)
    waiting = replace(desk.questions.current.candidate, track_id=99)  # type: ignore[union-attr]
    desk.questions.offer(waiting, clock.now)
    keys.script = lambda: ["t"]
    desk.step(FakeMission(), SNAPSHOT, clock.now)  # 1. soru: t
    keys.script = list
    holding = FakeMission(Phase.INSPECT)
    clock.sleep(10.0)  # aralık doldu ama helikopter tespit noktasında

    desk.step(holding, SNAPSHOT, clock.now)
    assert desk.questions.current is None  # 2. soru bekliyor
    keys.script = lambda: ["d"]
    desk.step(holding, SNAPSHOT, clock.now)
    assert holding.calls == ["resume"]  # tek d taramaya döndürdü
    keys.script = list
    desk.step(FakeMission(Phase.GOTO), SNAPSHOT, clock.now)
    assert desk.questions.current is not None  # taramada sıradaki soru gelir


def test_messages_are_read_before_the_mission_starts(tmp_path: Path) -> None:
    clock = Clock()
    feed = VisionFeed(clock, lambda: True)
    desk = make_desk(clock, feed, ScriptedKeys(), tmp_path / "t.jsonl")
    for _ in range(5):
        desk.step(FakeMission(Phase.WAITING), SNAPSHOT, clock.now)
        clock.sleep(0.05)

    assert feed.items == []  # okundu, birikmedi
    assert desk.questions.current is None and desk.questions.events == []  # soru yok
