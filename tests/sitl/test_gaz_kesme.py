"""Gaz kesme (S12): hakem komutu kumandadaki motor interlock anahtarıyla verilir.

Anahtar kapatılınca helikopterin motoru durmalı. Simülatörde rotor devri okunmaz; tepki irtifa,
arm durumu ve ArduPilot iletilerinden izlenir. **Havada gaz kesmek helikopteri düşürür**: bu test
yalnız hakem kararının işe yaradığını gösterir, güvenli bir iniş değildir. Gerçek anahtarın ve
rotorun tepkisi yer testiyle doğrulanacaktır.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import pytest
import sanal_kumanda as sk

pytestmark = pytest.mark.sitl

OBSERVE_S = 25.0
LOW_ALTITUDE_M = 1.0
LOW_LIMIT_S = 15.0  # 10 m'den 1 m altına; simülatörde 8,8 sn görüldü

Record = Callable[[str, dict[str, Any]], None]
Pilot = tuple[sk.VirtualTransmitter, float]


def test_s12_interlock_off_in_flight_cuts_the_motor(pilot: Pilot, record: Record) -> None:
    tx, runup = pilot
    tx.take_off(sk.Plan(10, 0), runup, sk.Result(success=False))
    tx.hold(3)
    assert tx.state.armed
    tx.state.texts.clear()
    samples: list[tuple[float, float | None, bool, int | None]] = []

    def watch(state: sk.VehicleState) -> bool:
        samples.append((round(tx.clock() - started, 1), state.altitude_m, state.armed, state.mode))
        return False

    started = tx.clock()
    tx.set_sticks(sk.PWM_MID, interlock=False)
    tx.hold(OBSERVE_S, watch)

    first_low = next(
        (t for t, alt, _, _ in samples if alt is not None and alt < LOW_ALTITUDE_M), None
    )
    first_disarm = next((t for t, _, armed, _ in samples if not armed), None)
    record(
        "S12 havada interlock kapatıldı",
        {
            "alcak_irtifa_sn": first_low,
            "disarm_sn": first_disarm,
            "son_irtifa_m": samples[-1][1],
            "modlar": sorted({m for *_, m in samples if m is not None}),
            "iletiler": tx.state.texts[-6:],
        },
    )
    assert first_low is not None, f"motor kesildi ama irtifa düşmedi: {samples[-5:]}"
    assert first_low <= LOW_LIMIT_S, first_low
    assert any("interlock" in text.lower() for text in tx.state.texts), tx.state.texts
    tx.set_sticks(sk.PWM_LOW, interlock=False)
    tx.hold(sk.ARM_PAUSE_S)
