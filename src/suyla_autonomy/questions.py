"""Operatöre tespit sorma (Aşama 6): sıra, aralık, sınır ve cevapsızlık.

Helikopter soru için **durmaz**. Süzgeçten gelen her aday sıraya girer; sorular en az
`operator.question_interval_s` arayla, birer birer gösterilir. Cevaplar:

- `t`: tespit noktasına dön ve bekle (görev `Mission.revisit` ile yapar),
- `d`: gördüm, devam (yer `vision.dedup_radius_m` kadar hatırlanır),
- `y`: yanlış alarm (yer yalnız `vision.false_alarm_radius_m` kadar hatırlanır),
- `i`: görev iptali.

Görev başına en çok `operator.max_questions` soru sorulur, sonrası yalnız kaydedilir. Cevaplanmayan
soru `operator.answer_timeout_s` sonra "cevapsız" diye kaydedilip geçilir. Bu modül hiçbir şey
göndermez; ne yapılacağını döndürür, kaydı `events` listesinde tutar.
"""

from __future__ import annotations

import logging
from collections import deque
from dataclasses import dataclass
from enum import StrEnum

from suyla_autonomy.config import OperatorConfig
from suyla_autonomy.detection_filter import Candidate, DetectionFilter

logger = logging.getLogger(__name__)


class Answer(StrEnum):
    REVISIT = "t"
    CONTINUE = "d"
    FALSE_ALARM = "y"
    CANCEL = "i"


UNANSWERED = "cevapsız"
OVER_LIMIT = "sorulmadı: soru sınırı doldu"
LEFT_OPEN = "sorulmadı: görev bitti"


@dataclass(frozen=True)
class Question:
    number: int
    candidate: Candidate


@dataclass(frozen=True)
class Event:
    """Tespit kaydı: bir aday ve sonucu (cevap ya da neden sorulmadığı)."""

    number: int
    candidate: Candidate
    outcome: str
    detected_at: float
    decided_at: float


class Questions:
    def __init__(self, config: OperatorConfig, detections: DetectionFilter) -> None:
        self._config = config
        self._filter = detections
        self._waiting: deque[tuple[Question, float]] = deque()
        self.current: Question | None = None
        self._shown_at: float | None = None
        self._detected_at = 0.0
        self._last_shown: float | None = None
        self._count = 0
        self.events: list[Event] = []

    def offer(self, candidate: Candidate, now: float) -> None:
        """Süzgeçten gelen adayı alır: sıraya koyar ya da sınır dolduysa yalnız kaydeder."""
        self._filter.mark_asked(candidate)
        self._count += 1
        question = Question(self._count, candidate)
        if self._count > self._config.max_questions:
            logger.warning("Tespit %d kaydedildi, sorulmadı: soru sınırı doldu", self._count)
            self.events.append(Event(self._count, candidate, OVER_LIMIT, now, now))
            return
        self._waiting.append((question, now))

    def tick(self, now: float, show_next: bool = True) -> Question | None:
        """Cevapsızlığı işler; sırası gelen soruyu gösterir ve döndürür (yoksa None).

        `show_next` False ise yeni soru gösterilmez (ör. operatör tespit noktasına bakarken);
        bekleyenler sırada kalır.
        """
        shown_at = self._shown_at
        if self.current is not None and shown_at is not None:
            expired = now - shown_at >= self._config.answer_timeout_s
            if expired:
                logger.warning("Tespit %d cevaplanmadı", self.current.number)
                self._close(UNANSWERED, now)
        if self.current is not None or not self._waiting or not show_next:
            return None
        last = self._last_shown
        if last is not None and now - last < self._config.question_interval_s:
            return None
        self.current, self._detected_at = self._waiting.popleft()
        self._shown_at = self._last_shown = now
        return self.current

    def answer(self, key: str, now: float) -> tuple[Answer, Candidate] | None:
        """Gösterilen soruyu cevaplar; soru yoksa ya da tuş geçersizse None."""
        if self.current is None:
            return None
        try:
            answer = Answer(key.strip().lower())
        except ValueError:
            return None
        candidate = self.current.candidate
        if answer is Answer.FALSE_ALARM:
            self._filter.mark_false_alarm(candidate)
        self._close(answer.value, now)
        return answer, candidate

    def close_all(self, now: float) -> None:
        """Görev bitti: açık kalan sorular kayda geçer."""
        if self.current is not None:
            self._close(LEFT_OPEN, now)
        while self._waiting:
            question, detected = self._waiting.popleft()
            self.events.append(Event(question.number, question.candidate, LEFT_OPEN, detected, now))

    def _close(self, outcome: str, now: float) -> None:
        assert self.current is not None
        event = Event(self.current.number, self.current.candidate, outcome, self._detected_at, now)
        self.events.append(event)
        self.current, self._shown_at = None, None
