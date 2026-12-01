"""Batarya failsafe'i (S7, S7b, S8): düşük ve kritik gerilimde iniş, eve dönüş yok, yerde arm reddi.

Gerilim, simülatörde `SIM_BATT_VOLTAGE` ile düşürülür. Simülatörün ölçülen gerilimi yük altında bu
değerden biraz düşüktür; bu yüzden testler ayarı değil telemetrideki (SYS_STATUS) **ölçülen**
gerilimi ve ArduPilot'un iletisini (low/critical) esas alır. Gerçek 2S Li-ion davranışı
(voltaj düşmesi, yük altında çökme) burada **sınanmaz**.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import pytest
import sanal_kumanda as sk

pytestmark = pytest.mark.sitl

RTL = 6
LOW_V, CRITICAL_V = 6.6, 6.2  # sitl/suyla-guvenlik.parm
ARM_V = 7.4
LOW_TIMER_S = 10.0
SETTLE_S = 4.0
MAX_LAND_START_S = LOW_TIMER_S + 10.0

Record = Callable[[str, dict[str, Any]], None]
Pilot = tuple[sk.VirtualTransmitter, float]


def airborne(pilot: Pilot) -> sk.VirtualTransmitter:
    tx, runup = pilot
    tx.take_off(sk.Plan(10, 0), runup, sk.Result(success=False))
    tx.hold(3)
    assert tx.state.mode == sk.LOITER
    return tx


def drain(tx: sk.VirtualTransmitter, sim_voltage: float) -> tuple[float, set[int | None], float]:
    """Gerilimi düşürür; LAND'e geçişi bekler. (geçen süre, görülen modlar, ölçülen gerilim)."""
    seen: set[int | None] = set()

    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return state.mode == sk.LAND

    started = tx.clock()
    tx.set_sim_param("SIM_BATT_VOLTAGE", sim_voltage)
    assert tx.hold(MAX_LAND_START_S * 2, watch), (
        f"gerilim düştü ama iniş başlamadı (ölçülen {tx.state.battery_v} V)"
    )
    return tx.clock() - started, seen, tx.state.battery_v or 0.0


def finish_landing(tx: sk.VirtualTransmitter, seen: set[int | None]) -> None:
    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return not state.armed

    tx.require("iniş ve disarm", 120, watch)
    assert RTL not in seen, "eve dönüş (RTL) görüldü"


def test_s7_low_battery_lands(pilot: Pilot, record: Record) -> None:
    tx = airborne(pilot)
    tx.state.texts.clear()

    elapsed, seen, measured = drain(tx, 6.8)

    texts = [t.lower() for t in tx.state.texts]
    record(
        "S7 düşük batarya",
        {"land_sn": round(elapsed, 2), "olculen_v": measured, "iletiler": tx.state.texts[-4:]},
    )
    assert any("is low" in t for t in texts), tx.state.texts
    assert not any("critical" in t for t in texts), "kritik eşik görülmemeliydi"
    assert CRITICAL_V < measured < LOW_V, measured
    assert LOW_TIMER_S - 1 <= elapsed <= MAX_LAND_START_S, elapsed
    finish_landing(tx, seen)


def test_s8_critical_battery_lands(pilot: Pilot, record: Record) -> None:
    tx = airborne(pilot)
    tx.state.texts.clear()

    elapsed, seen, measured = drain(tx, 6.0)

    texts = [t.lower() for t in tx.state.texts]
    record(
        "S8 kritik batarya",
        {"land_sn": round(elapsed, 2), "olculen_v": measured, "iletiler": tx.state.texts[-4:]},
    )
    assert any("critical" in t for t in texts), tx.state.texts
    assert measured < CRITICAL_V
    assert LOW_TIMER_S - 1 <= elapsed <= MAX_LAND_START_S, elapsed
    finish_landing(tx, seen)


def test_s7b_arming_refused_with_low_battery(pilot: Pilot, record: Record) -> None:
    tx, _ = pilot
    tx.set_sticks(sk.PWM_LOW, interlock=False)
    tx.require("konum hazır", sk.READY_TIMEOUT_S, lambda s: s.position_ready)
    tx.change_mode(sk.LOITER)
    tx.state.texts.clear()
    tx.set_sim_param("SIM_BATT_VOLTAGE", 7.0)
    tx.hold(SETTLE_S)
    assert (tx.state.battery_v or 99) < ARM_V, tx.state.battery_v

    with pytest.raises(sk.FlightError):
        tx.arm(15)

    record(
        "S7b düşük bataryada arm",
        {"olculen_v": tx.state.battery_v, "arm": tx.state.armed, "iletiler": tx.state.texts[-4:]},
    )
    assert not tx.state.armed
