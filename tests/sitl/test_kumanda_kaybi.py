"""Kumanda kaybı (S1-S3): sinyal kesilince en geç 5 sn'de iniş, eve dönüş yok.

Kayıp, simülatörde `SIM_RC_FAIL=1` ("kumanda darbesi yok") ile verilir. Süre, ayarın gönderildiği
andan LAND modunun (ya da yerdeyken disarm'ın) görüldüğü ana kadardır: üst sınırdır (gönderim ve
telemetri gecikmesi dahil). Gerçek alıcının (RP2/ELRS) kopunca ne yaptığı burada **sınanmaz**.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import pytest
import sanal_kumanda as sk

pytestmark = pytest.mark.sitl

LIMIT_S = 5.0  # yarışma şartı (CLAUDE.md bölüm 3a)
GUIDED, RTL = 4, 6
RC_FAIL, RC_OK = 1, 0
FAILSAFE_TEXT = "Radio Failsafe"
RECOVERY_S = 6.0

Record = Callable[[str, dict[str, Any]], None]


def cut_radio(
    tx: sk.VirtualTransmitter, done: Callable[[sk.VehicleState], bool]
) -> tuple[float, set[int | None]]:
    """Sinyali keser; `done` olana kadar geçen süreyi ve görülen modları döndürür."""
    seen: set[int | None] = set()

    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return done(state)

    started = tx.clock()
    tx.set_sim_param("SIM_RC_FAIL", RC_FAIL)
    assert tx.hold(LIMIT_S * 3, watch), "sinyal kesildi ama beklenen tepki gelmedi"
    return tx.clock() - started, seen


def land_and_recover(tx: sk.VirtualTransmitter, seen: set[int | None]) -> None:
    """İnişin bitmesini bekler (eve dönüş görülmemeli), sonra sinyali geri verir."""

    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return not state.armed

    tx.require("iniş ve disarm", 120, watch)
    assert RTL not in seen, "eve dönüş (RTL) görüldü"
    tx.set_sim_param("SIM_RC_FAIL", RC_OK)
    tx.set_sticks(sk.PWM_LOW, interlock=False)
    tx.hold(RECOVERY_S)


@pytest.mark.parametrize("repeats", [5])
def test_s1_radio_loss_while_hovering_lands_within_five_seconds(
    pilot: tuple[sk.VirtualTransmitter, float], record: Record, repeats: int
) -> None:
    tx, runup = pilot
    times = []
    for number in range(1, repeats + 1):
        tx.state.texts.clear()
        tx.take_off(sk.Plan(10, 0), runup, sk.Result(success=False))
        tx.hold(3)
        assert tx.state.mode == sk.LOITER

        elapsed, seen = cut_radio(tx, lambda s: s.mode == sk.LAND)

        times.append(round(elapsed, 2))
        assert any(FAILSAFE_TEXT in text for text in tx.state.texts), tx.state.texts
        land_and_recover(tx, seen)
        record("S1 havada, LOITER", {"koşu": number, "land_sn": times[-1]})
    assert max(times) <= LIMIT_S, times


def test_s2_radio_loss_in_guided_also_lands(
    pilot: tuple[sk.VirtualTransmitter, float], record: Record
) -> None:
    tx, runup = pilot
    tx.take_off(sk.Plan(10, 0), runup, sk.Result(success=False))
    tx.change_mode(GUIDED)
    tx.hold(3)

    elapsed, seen = cut_radio(tx, lambda s: s.mode == sk.LAND)

    land_and_recover(tx, seen)
    record("S2 havada, GUIDED", {"land_sn": round(elapsed, 2)})
    assert elapsed <= LIMIT_S


def test_s3_radio_loss_on_the_ground_disarms(
    pilot: tuple[sk.VirtualTransmitter, float], record: Record
) -> None:
    tx, runup = pilot
    tx.set_sticks(sk.PWM_LOW, interlock=False)
    tx.require("konum hazır", sk.READY_TIMEOUT_S, lambda s: s.position_ready)
    tx.change_mode(sk.LOITER)
    tx.arm(90)
    tx.set_sticks(sk.PWM_LOW, interlock=True)
    tx.hold(runup + sk.RUNUP_MARGIN_S)
    assert tx.state.armed

    elapsed, seen = cut_radio(tx, lambda s: not s.armed)

    record("S3 yerde, arm edilmiş", {"disarm_sn": round(elapsed, 2)})
    assert RTL not in seen
    assert elapsed <= LIMIT_S
