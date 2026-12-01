"""Yer istasyonu (görev yazılımı) kaybı, S4-S6.

Gerçek görev yazılımı ayrı süreç olarak 5762'ye bağlanır; sanal kumanda (sistem kimliği 255)
5760'ta pilot olarak kalır. Yalnız kimliği 245 olan görev yazılımı yer istasyonu sayıldığı için
o susunca ArduPilot `FS_GCS_TIMEOUT` (5 sn) sonra LAND'e geçmelidir.

Süre, sürecin öldürüldüğü (ya da kendiliğinden kapandığı) andan LAND'in görüldüğü ana kadardır.
Son heartbeat bundan en çok 1 sn önce gitmiş olabilir; bu yüzden alt sınır 5'ten küçüktür.
Gerçek telemetri (WiFi-Link) kesintisi burada **sınanmaz**.
"""

from __future__ import annotations

import subprocess
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import sanal_kumanda as sk

pytestmark = pytest.mark.sitl

RTL = 6
MIN_S, MAX_S = 3.8, 7.0  # FS_GCS_TIMEOUT 5 sn, heartbeat 1 sn aralıklı
FAILSAFE_TEXT = "GCS Failsafe"
CONNECT_S = 12.0  # bağlanıp güvenlik ayarlarını okuması için
SILENT_CHECK_S = 30.0

Record = Callable[[str, dict[str, Any]], None]
Pilot = tuple[sk.VirtualTransmitter, float]
Mission = Callable[..., tuple["subprocess.Popen[bytes]", Path]]


def airborne(pilot: Pilot) -> sk.VirtualTransmitter:
    tx, runup = pilot
    tx.take_off(sk.Plan(10, 0), runup, sk.Result(success=False))
    tx.hold(2)
    assert tx.state.mode == sk.LOITER
    return tx


def connected(tx: sk.VirtualTransmitter, process: subprocess.Popen[bytes], log: Path) -> None:
    tx.hold(CONNECT_S)
    text = log.read_text(encoding="utf-8", errors="replace")
    assert process.poll() is None, text
    assert "Bağlandı" in text and "Güvenlik ayarları doğrulandı" in text, text
    assert tx.state.mode == sk.LOITER, "görev yazılımı çalışırken failsafe tetiklenmemeli"


def landing_after(tx: sk.VirtualTransmitter) -> float:
    """Görev yazılımı sustuktan sonra LAND'e geçiş süresi; sonra iniş beklenir."""
    seen: set[int | None] = set()

    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return state.mode == sk.LAND

    started = tx.clock()
    assert tx.hold(MAX_S * 3, watch), "görev yazılımı sustu ama iniş başlamadı"
    elapsed = tx.clock() - started

    def landed(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return not state.armed

    tx.require("iniş ve disarm", 120, landed)
    assert RTL not in seen, "eve dönüş (RTL) görüldü"
    assert any(FAILSAFE_TEXT in text for text in tx.state.texts), tx.state.texts
    return elapsed


def test_s4_killing_the_mission_software_lands(
    pilot: Pilot, mission: Mission, record: Record
) -> None:
    tx = airborne(pilot)
    process, log = mission()
    connected(tx, process, log)

    process.kill()
    elapsed = landing_after(tx)

    record("S4 görev yazılımı öldürüldü", {"land_sn": round(elapsed, 2)})
    assert MIN_S <= elapsed <= MAX_S


def test_s5_mission_software_closing_normally_lands(
    pilot: Pilot, mission: Mission, record: Record
) -> None:
    tx = airborne(pilot)
    process, log = mission(seconds=CONNECT_S + 3)
    connected(tx, process, log)
    assert tx.hold(15, lambda _: process.poll() is not None), "görev yazılımı kapanmadı"
    assert process.returncode == 0

    elapsed = landing_after(tx)

    record("S5 görev yazılımı normal kapandı", {"land_sn": round(elapsed, 2)})
    assert elapsed <= MAX_S


def test_s6_without_mission_software_nothing_happens(pilot: Pilot, record: Record) -> None:
    tx = airborne(pilot)
    seen: set[int | None] = set()

    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return False

    tx.hold(SILENT_CHECK_S, watch)

    record(
        "S6 görev yazılımı hiç bağlanmadı", {"bekleme_sn": SILENT_CHECK_S, "modlar": sorted(seen)}
    )
    assert seen == {sk.LOITER}
    assert not any(FAILSAFE_TEXT in text for text in tx.state.texts)
    tx.land()
