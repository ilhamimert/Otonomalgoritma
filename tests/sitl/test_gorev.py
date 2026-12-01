"""Temel otonom uçuş (Aşama 4): görev yazılımı GUIDED'da kalkar, rotayı gezer, eve döner ve iner.

Sanal kumanda (sistem kimliği 255) pilot kalır: arm eder, rotoru tam devire çıkarır ve kumanda
sinyalini sürdürür. Sonra gerçek görev yazılımı ayrı süreç olarak (kimlik 245, port 5762)
`--gorev` ile başlatılır; operatörün "devral" işareti budur. Uçuşu yazılım yapar, pilot yalnız
izler. Simülatördeki helikopter bizimki değildir: süreler ve hatalar gerçeğe taşınmaz.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import sanal_kumanda as sk

from suyla_autonomy.routes import ROUTES

pytestmark = pytest.mark.sitl

ROOT = Path(__file__).resolve().parent.parent.parent

TAKEOFF_ALTITUDE_M = 10.0
FLIGHT_LIMIT_S = 600.0
GUIDED, LOITER, LAND = 4, 5, 9
DIST_BELOW_M, DIST_ABOVE_M = 2.0, 6.0  # varış hatası ve frenleme taşması payı
ALT_BELOW_M, ALT_ABOVE_M = 1.0, 3.0
LOG_TAIL = 25

Record = Callable[[str, dict[str, Any]], None]
Pilot = tuple[sk.VirtualTransmitter, float]
Mission = Callable[..., tuple["subprocess.Popen[bytes]", Path]]


def rotor_ready(pilot: Pilot) -> sk.VirtualTransmitter:
    """Pilot arm eder, rotoru tam devire çıkarır ve LOITER'da bekler (gaz stick'i altta)."""
    tx, runup = pilot
    tx.prepare(runup)
    return tx


def tail(log: Path) -> str:
    """Hata iletisi için: uyarı ve hata satırları ile günlüğün sonu."""
    lines = log.read_text(encoding="utf-8", errors="replace").splitlines()
    notes = [line for line in lines if " WARNING " in line or " ERROR " in line or "Görev" in line]
    return "\n".join([*notes[:LOG_TAIL], "...", *lines[-5:]])


@pytest.mark.parametrize("attempt", [1, 2])
@pytest.mark.parametrize("route_name", list(ROUTES))
def test_route_is_flown_by_the_software_and_the_vehicle_lands(
    pilot: Pilot, mission: Mission, record: Record, route_name: str, attempt: int
) -> None:
    route = ROUTES[route_name]
    expected_dist = max(math.hypot(point.north_m, point.east_m) for point in route.waypoints)
    expected_alt = max(TAKEOFF_ALTITUDE_M, *(point.altitude_m for point in route.waypoints))
    tx = rotor_ready(pilot)
    assert tx.state.lat is not None and tx.state.lon is not None
    home = (tx.state.lat, tx.state.lon)
    process, log = mission(extra=("--gorev", route_name, "--bitince-cik"))
    started = tx.clock()
    max_alt, max_dist = 0.0, 0.0
    seen: set[int | None] = set()

    def watch(state: sk.VehicleState) -> bool:
        nonlocal max_alt, max_dist
        seen.add(state.mode)
        max_alt = max(max_alt, state.altitude_m or 0.0)
        if state.lat is not None and state.lon is not None:
            max_dist = max(max_dist, sk.distance_m(*home, state.lat, state.lon))
        return process.poll() is not None

    finished = tx.hold(FLIGHT_LIMIT_S, watch)
    elapsed = tx.clock() - started

    record(
        f"A4 {route_name} #{attempt}",
        {
            "bitti": finished,
            "cikis_kodu": process.returncode,
            "sure_sn": round(elapsed, 1),
            "en_yuksek_m": round(max_alt, 1),
            "beklenen_yuksek_m": expected_alt,
            "en_uzak_m": round(max_dist, 1),
            "beklenen_uzak_m": round(expected_dist, 1),
            "modlar": sorted(m for m in seen if m is not None),
        },
    )
    assert finished, f"görev {FLIGHT_LIMIT_S:.0f} sn içinde bitmedi:\n{tail(log)}"
    assert process.returncode == 0, f"görev başarısız (kod {process.returncode}):\n{tail(log)}"
    assert "Görev bitti: bitti" in log.read_text(encoding="utf-8", errors="replace"), tail(log)
    assert not tx.state.armed
    assert seen <= {GUIDED, LOITER, LAND}, f"beklenmeyen mod görüldü: {seen}"
    assert expected_dist - DIST_BELOW_M <= max_dist <= expected_dist + DIST_ABOVE_M, max_dist
    assert expected_alt - ALT_BELOW_M <= max_alt <= expected_alt + ALT_ABOVE_M, max_alt
    tx.set_sticks(sk.PWM_LOW, interlock=False)
    tx.hold(sk.ARM_PAUSE_S)


AIRBORNE_M = 8.0
TAKEOVER_OBSERVE_S = 25.0
MAX_DRIFT_M = 6.0
MAX_SINK_M = 3.0
SENT = "Komut gönderildi"


def sent_count(log: Path) -> int:
    return log.read_text(encoding="utf-8", errors="replace").count(SENT)


def test_pilot_taking_over_stops_the_software_and_it_does_not_take_control_back(
    pilot: Pilot, mission: Mission, record: Record
) -> None:
    tx = rotor_ready(pilot)
    process, log = mission(extra=("--gorev", "kare"))  # çıkmaz: heartbeat sürsün
    tx.require(
        "yazılım havada",
        FLIGHT_LIMIT_S,
        lambda s: s.mode == GUIDED and (s.altitude_m or 0.0) > AIRBORNE_M,
    )

    # Pilot devralır: gazı ortaya alır (irtifayı tutar) ve LOITER'a geçer.
    tx.set_sticks(sk.PWM_MID, interlock=True)
    tx.change_mode(sk.LOITER)
    assert tx.hold(15, lambda _: "Görev bitti" in log.read_text(encoding="utf-8", errors="replace"))
    sent_at_takeover = sent_count(log)
    assert tx.state.lat is not None and tx.state.lon is not None
    spot = (tx.state.lat, tx.state.lon, tx.state.altitude_m or 0.0)
    seen: set[int | None] = set()
    drift = sink = 0.0

    def watch(state: sk.VehicleState) -> bool:
        nonlocal drift, sink
        seen.add(state.mode)
        if state.lat is not None and state.lon is not None:
            drift = max(drift, sk.distance_m(spot[0], spot[1], state.lat, state.lon))
        sink = max(sink, spot[2] - (state.altitude_m or 0.0))
        return False

    tx.hold(TAKEOVER_OBSERVE_S, watch)
    text = log.read_text(encoding="utf-8", errors="replace")

    record(
        "A4 pilot devraldı",
        {
            "modlar": sorted(m for m in seen if m is not None),
            "kayma_m": round(drift, 1),
            "alcalma_m": round(sink, 1),
            "devir_sonrasi_komut": sent_count(log) - sent_at_takeover,
            "yazilim_calisiyor": process.poll() is None,
        },
    )
    assert "Görev bitti: pilotta" in text, tail(log)
    assert sent_count(log) == sent_at_takeover, "pilot devraldıktan sonra komut gönderildi"
    assert seen == {sk.LOITER}, f"mod geri alındı ya da değişti: {seen}"
    assert process.poll() is None, "yazılım çıktı: heartbeat kesilir, failsafe inişi başlatırdı"
    assert drift <= MAX_DRIFT_M and sink <= MAX_SINK_M, (drift, sink)

    tx.land()
    assert not tx.state.armed


RC_FAIL, RC_OK = 1, 0
FAILSAFE_LAND_LIMIT_S = 5.0


def test_radio_loss_during_the_mission_lands_and_the_software_does_not_interfere(
    pilot: Pilot, mission: Mission, record: Record
) -> None:
    tx = rotor_ready(pilot)
    process, log = mission(extra=("--gorev", "kare"))
    tx.require(
        "yazılım havada",
        FLIGHT_LIMIT_S,
        lambda s: s.mode == GUIDED and (s.altitude_m or 0.0) > AIRBORNE_M,
    )
    seen: set[int | None] = set()

    def watch(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return state.mode == sk.LAND

    started = tx.clock()
    tx.set_sim_param("SIM_RC_FAIL", RC_FAIL)
    landing_started = tx.hold(FAILSAFE_LAND_LIMIT_S * 3, watch)
    elapsed = tx.clock() - started
    assert landing_started, "kumanda kesildi ama iniş başlamadı"
    assert tx.hold(15, lambda _: "Görev bitti" in log.read_text(encoding="utf-8", errors="replace"))
    sent_at_failsafe = sent_count(log)

    def landed(state: sk.VehicleState) -> bool:
        seen.add(state.mode)
        return not state.armed

    tx.require("iniş ve disarm", 120, landed)
    tx.set_sim_param("SIM_RC_FAIL", RC_OK)
    text = log.read_text(encoding="utf-8", errors="replace")

    record(
        "A4 görev sırasında kumanda kaybı",
        {
            "land_sn": round(elapsed, 2),
            "modlar": sorted(m for m in seen if m is not None),
            "kayip_sonrasi_komut": sent_count(log) - sent_at_failsafe,
        },
    )
    assert elapsed <= FAILSAFE_LAND_LIMIT_S
    assert "Görev bitti: pilotta" in text, tail(log)
    assert sent_count(log) == sent_at_failsafe, "failsafe'ten sonra komut gönderildi"
    assert 6 not in seen, "eve dönüş (RTL) görüldü"
    assert seen <= {GUIDED, LAND}, f"beklenmeyen mod: {seen}"


PILOT_START_TRIES = 6
PILOT_READY_TIMEOUT_S = 240.0
MISSION_WAIT_S = 300.0


def test_command_line_tools_fly_the_route_as_the_readme_describes(
    simulator: None, mission: Mission, tmp_path: Path, record: Record
) -> None:
    """README'deki üç terminal akışı: `--hazirla` pilotu, sonra `--gorev` yazılımı."""
    pilot_log = tmp_path / "pilot.log"
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    command = [sys.executable, str(ROOT / "tools" / "sanal_kumanda.py"), "--hazirla"]
    pilot: subprocess.Popen[bytes] | None = None
    try:
        for _ in range(PILOT_START_TRIES):  # simülatör birkaç saniyede bağlantı kabul eder
            time.sleep(5)
            with pilot_log.open("wb") as handle:
                pilot = subprocess.Popen(
                    command, cwd=ROOT, env=env, stdout=handle, stderr=subprocess.STDOUT
                )
            time.sleep(3)
            if pilot.poll() is None:
                break
        assert pilot is not None and pilot.poll() is None, pilot_log.read_text(errors="replace")
        deadline = time.monotonic() + PILOT_READY_TIMEOUT_S
        while "Rotor hazır" not in pilot_log.read_text(encoding="utf-8", errors="replace"):
            assert pilot.poll() is None, pilot_log.read_text(encoding="utf-8", errors="replace")
            assert time.monotonic() < deadline, "pilot rotoru hazırlayamadı"
            time.sleep(2)

        started = time.monotonic()
        process, log = mission(extra=("--gorev", "tek-nokta", "--bitince-cik"))
        code = process.wait(timeout=MISSION_WAIT_S)
        elapsed = time.monotonic() - started
    finally:
        if pilot is not None:
            pilot.kill()
            pilot.wait()

    record("A4 komut satırı akışı", {"cikis_kodu": code, "sure_sn": round(elapsed, 1)})
    assert code == 0, tail(log)
    assert "Görev bitti: bitti" in log.read_text(encoding="utf-8", errors="replace"), tail(log)
