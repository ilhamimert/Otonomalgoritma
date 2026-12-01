"""Uçuş sınırı (geofence, S9, S9b, S10): sınır önce engellenir, aşılırsa iniş, eve dönüş yok.

Sınırlar `sitl/suyla-guvenlik.parm` dosyasından: tavan 30 m, yarıçap 80 m, marjin 2 m (simülatör
değerleri; gerçek sınır yasal sınırların ve ölçülen güvenli menzilin altında seçilecek).

İki ayrı koruma vardır ve ayrı sınanır:

- **Engelleme (S9, S10):** LOITER'da pilot sınıra zorlasa bile ArduPilot uçağı sınırdan marjin kadar
  önce durdurur; sınır hiç aşılmaz, mod değişmez.
- **Aşım eylemi (S9b):** engellemenin olmadığı modda (STABILIZE) tavan aşılırsa `FENCE_ACTION` ile
  LAND'e geçer. Yatay sınırın aşım eylemi ayrıca sınanmadı: eylem ayarı tavanla ortaktır, ama
  yatay aşımda STABILIZE'da irtifa elle tutulması gerekir.

Gerçek GPS hatası ve rüzgâr burada yoktur.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import pytest
import sanal_kumanda as sk

pytestmark = pytest.mark.sitl

RTL, STABILIZE = 6, 0
ALT_MAX_M, RADIUS_M, MARGIN_M = 30.0, 80.0, 2.0  # sitl/suyla-guvenlik.parm
MAX_ALT_OVERSHOOT_M = 8.0
PUSH_S = 60.0  # sınıra zorlama süresi (sınıra ulaşıp bir süre daha zorlanır)
BREACH_LIMIT_S = 120.0
FENCE_TEXT = "fence"

Record = Callable[[str, dict[str, Any]], None]
Pilot = tuple[sk.VirtualTransmitter, float]


def airborne(pilot: Pilot) -> tuple[sk.VirtualTransmitter, tuple[float, float]]:
    tx, runup = pilot
    tx.take_off(sk.Plan(10, 0), runup, sk.Result(success=False))
    tx.hold(3)
    assert tx.state.mode == sk.LOITER
    assert tx.state.lat is not None and tx.state.lon is not None
    return tx, (tx.state.lat, tx.state.lon)


def finish_landing(tx: sk.VirtualTransmitter, seen: set[int | None]) -> None:
    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return not state.armed

    tx.roll = tx.pitch = sk.PWM_MID
    tx.set_sticks(sk.PWM_MID, interlock=True)
    if tx.state.mode != sk.LAND:
        tx.land()
        return
    tx.require("iniş ve disarm", 120, watch)
    assert RTL not in seen, "eve dönüş (RTL) görüldü"


def test_s9_ceiling_is_not_crossed_in_loiter(pilot: Pilot, record: Record) -> None:
    tx, _ = airborne(pilot)
    tx.state.texts.clear()
    seen: set[int | None] = set()
    max_alt = 0.0

    def watch(state: sk.VehicleState) -> bool:
        nonlocal max_alt
        seen.add(state.mode)
        max_alt = max(max_alt, state.altitude_m or 0.0)
        return False

    tx.set_sticks(sk.CLIMB_PWM, interlock=True)
    tx.hold(PUSH_S, watch)

    record(
        "S9 tavan, LOITER'da engelleme",
        {"en_yuksek_m": round(max_alt, 1), "modlar": sorted(m for m in seen if m is not None)},
    )
    assert ALT_MAX_M - MARGIN_M - 3 <= max_alt <= ALT_MAX_M, max_alt
    assert seen == {sk.LOITER}, seen
    finish_landing(tx, seen)


def test_s9b_ceiling_breach_without_avoidance_lands(pilot: Pilot, record: Record) -> None:
    tx, _ = airborne(pilot)
    tx.change_mode(STABILIZE)
    tx.state.texts.clear()
    seen: set[int | None] = set()
    max_alt = 0.0

    def watch(state: sk.VehicleState) -> bool:
        nonlocal max_alt
        seen.add(state.mode)
        max_alt = max(max_alt, state.altitude_m or 0.0)
        return state.mode == sk.LAND

    tx.set_sticks(sk.CLIMB_PWM, interlock=True)
    assert tx.hold(BREACH_LIMIT_S, watch), (
        f"tavan aşıldı ama iniş başlamadı (en çok {max_alt:.1f} m)"
    )

    record(
        "S9b tavan aşımı, STABILIZE",
        {"en_yuksek_m": round(max_alt, 1), "iletiler": tx.state.texts[-4:]},
    )
    assert any(FENCE_TEXT in text.lower() for text in tx.state.texts), tx.state.texts
    # Telemetri irtifası ile geofence'in tahmini arasında küçük fark olabilir (~0,3 m görüldü).
    assert ALT_MAX_M - 1 <= max_alt <= ALT_MAX_M + MAX_ALT_OVERSHOOT_M, max_alt
    finish_landing(tx, seen)


def test_s10_radius_is_not_crossed_in_loiter(pilot: Pilot, record: Record) -> None:
    tx, home = airborne(pilot)
    tx.state.texts.clear()
    seen: set[int | None] = set()
    max_dist = 0.0

    def watch(state: sk.VehicleState) -> bool:
        nonlocal max_dist
        seen.add(state.mode)
        if state.lat is not None and state.lon is not None:
            max_dist = max(max_dist, sk.distance_m(*home, state.lat, state.lon))
        return False

    tx.roll, tx.pitch = sk.PWM_MID, sk.PWM_MID - sk.TILT_PWM  # ileri
    tx.hold(PUSH_S + 30, watch)
    tx.roll = tx.pitch = sk.PWM_MID

    record(
        "S10 yarıçap, LOITER'da engelleme",
        {"en_uzak_m": round(max_dist, 1), "modlar": sorted(m for m in seen if m is not None)},
    )
    assert RADIUS_M - MARGIN_M - 6 <= max_dist <= RADIUS_M, max_dist
    assert seen == {sk.LOITER}, seen
    finish_landing(tx, seen)
