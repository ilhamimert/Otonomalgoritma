"""GPS kaybı (Aşama 7): Lua betiği akışa geçer, helikopter inmeden konum tutar; sapma ölçülür.

GPS simülatörde `SIM_GPS1_ENABLE=0` ile kesilir. Sapma, EKF'nin konumu ile simülatörün gerçek
konumu (`SIMSTATE`) arasındaki yatay farktır; ölçüm ayrı bir okuma bağlantısından
(`tools/akis_olc.py`, 5762) yapılır. Simülatördeki akış sensörü ve zemin gerçeği temsil etmez.

İrtifalar 5 ve 6 m (görevin GPS'siz irtifası): 07.12'de 10 m de denendi, lidar menzil dışı
(`RNGFND1_MAX 7`) olduğundan EKF failsafe her iki testte de indirdi; bu yüzden GPS'siz uçuş 6 m'de.
"""

from __future__ import annotations

import subprocess
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import akis_olc as ao
import kapsama as kp
import pytest
import sanal_kumanda as sk

from suyla_autonomy.scan_file import load_source, to_metres

pytestmark = pytest.mark.sitl

GPS_OFF, GPS_ON = 0, 1
SWITCH_LIMIT_S = 5.0  # betik 1 sn kötü GPS'ten sonra geçer
BACK_LIMIT_S = 40.0  # GPS 10 sn iyi kalınca dönülür; GPS'in yeniden oturması da sürer
HOVER_S = 60.0
FLOW_TEXT = "kaynak optik akis"
GPS_TEXT = "kaynak GPS"
MEASURE_ADDRESS = "tcp:127.0.0.1:5762"

Record = Callable[[str, dict[str, Any]], None]


class Probe:
    """Sanal kumandanın beklemelerinde ölçüm bağlantısını da okur; GPS'siz örnekleri biriktirir."""

    def __init__(self, address: str = MEASURE_ADDRESS) -> None:
        self.reader = ao.SimReader(address)
        self.reader.verify_simulator()
        self.recorder = ao.Recorder()
        self.samples: list[ao.Sample] = []
        self.modes: set[int | None] = set()
        self._next = 0.0
        self._started = time.monotonic()

    def __call__(self, state: sk.VehicleState) -> bool:
        now = time.monotonic()
        self.reader.keep_alive(now)
        for kind, data in self.reader.messages():
            self.recorder.update(kind, data)
        if now >= self._next:
            self._next = now + 1.0 / ao.RATE_HZ
            self.samples.append(self.recorder.sample(now - self._started))
        self.modes.add(state.mode)
        return False

    def errors_since(self, index: int) -> list[float]:
        return [s.error_m for s in self.samples[index:] if s.error_m is not None]

    def ekf_flags_since(self, index: int) -> list[int]:
        """GPS'siz bölümde görülen EKF bayrak değerleri (kapının neye güvenebileceği için)."""
        return sorted({s.ekf_flags for s in self.samples[index:] if s.ekf_flags is not None})


def wait_text(tx: sk.VirtualTransmitter, probe: Probe, text: str, limit_s: float) -> float:
    started = tx.clock()
    found = tx.hold(limit_s, lambda s: probe(s) or any(text in t for t in s.texts))
    assert found, f"'{text}' iletisi {limit_s:.0f} sn içinde gelmedi: {tx.state.texts[-5:]}"
    return tx.clock() - started


@pytest.mark.parametrize("altitude_m", [5.0, 6.0])
def test_s20_gps_loss_while_hovering_switches_to_flow_and_holds_position(
    flow_pilot: tuple[sk.VirtualTransmitter, float], record: Record, altitude_m: float
) -> None:
    tx, runup = flow_pilot
    probe = Probe()
    tx.take_off(sk.Plan(altitude_m, 0), runup, sk.Result(success=False))
    tx.hold(5, probe)
    assert tx.state.mode == sk.LOITER
    assert any("kaynak gecisi betigi" in t for t in tx.state.texts), "Lua betiği çalışmıyor"

    tx.set_sim_param("SIM_GPS1_ENABLE", GPS_OFF)
    switch_s = wait_text(tx, probe, FLOW_TEXT, SWITCH_LIMIT_S * 3)
    start = len(probe.samples)
    probe.modes.clear()
    tx.hold(HOVER_S, probe)
    errors = probe.errors_since(start)
    landed_by_failsafe = sk.LAND in probe.modes

    tx.set_sim_param("SIM_GPS1_ENABLE", GPS_ON)
    back_s = wait_text(tx, probe, GPS_TEXT, BACK_LIMIT_S) if not landed_by_failsafe else None
    tx.land()

    record(
        "S20 GPS kaybı, LOITER",
        {
            "irtifa_m": altitude_m,
            "akisa_gecis_sn": round(switch_s, 1),
            "gpssiz_sn": HOVER_S,
            "sapma_en_buyuk_m": round(max(errors), 2) if errors else None,
            "sapma_son_m": round(errors[-1], 2) if errors else None,
            "gpse_donus_sn": None if back_s is None else round(back_s, 1),
            "ekf_failsafe_indirdi": landed_by_failsafe,
            "ekf_bayraklari": probe.ekf_flags_since(start),
        },
    )
    assert switch_s <= SWITCH_LIMIT_S, switch_s
    assert not landed_by_failsafe, "GPS kesilince EKF failsafe indirdi: akış konum tutamadı"
    assert errors, "GPS'siz bölümde ölçüm yok"


@pytest.mark.parametrize("altitude_m", [5.0, 6.0])
def test_s21_gps_loss_while_flying_a_square_measures_drift_along_the_path(
    flow_pilot: tuple[sk.VirtualTransmitter, float], record: Record, altitude_m: float
) -> None:
    tx, runup = flow_pilot
    probe = Probe()
    tx.take_off(sk.Plan(altitude_m, 0), runup, sk.Result(success=False))
    tx.hold(5, probe)

    tx.set_sim_param("SIM_GPS1_ENABLE", GPS_OFF)
    wait_text(tx, probe, FLOW_TEXT, SWITCH_LIMIT_S * 3)
    start = len(probe.samples)
    probe.modes.clear()
    original_hold = tx.hold

    def hold_and_measure(seconds: float, until: Any = None) -> bool:
        return original_hold(seconds, lambda s: probe(s) or bool(until and until(s)))

    tx.hold = hold_and_measure  # type: ignore[method-assign]
    result = sk.Result(success=False)
    try:
        tx.fly_square(20.0, result)
    finally:
        tx.hold = original_hold  # type: ignore[method-assign]
    errors = probe.errors_since(start)
    landed_by_failsafe = sk.LAND in probe.modes

    tx.set_sim_param("SIM_GPS1_ENABLE", GPS_ON)
    if not landed_by_failsafe:
        wait_text(tx, probe, GPS_TEXT, BACK_LIMIT_S)
    tx.land()

    record(
        "S21 GPS kaybı, 20 m kare",
        {
            "irtifa_m": altitude_m,
            "yol_m": round(sum(result.legs_m), 1),
            "sapma_en_buyuk_m": round(max(errors), 2) if errors else None,
            "sapma_son_m": round(errors[-1], 2) if errors else None,
            "ekf_failsafe_indirdi": landed_by_failsafe,
        },
    )
    assert not landed_by_failsafe, "GPS kesilince EKF failsafe indirdi"
    assert errors, "GPS'siz bölümde ölçüm yok"


ROOT = Path(__file__).resolve().parent.parent.parent
SCAN = ROOT / "gorevler" / "alanim.yaml"
CUT_AFTER_S = 40.0  # taramaya girdikten sonra GPS kesilir (birkaç şerit uçulmuş olur)
GPSLESS_ALTITUDE_M = 6.0
REPLAN_TEXT = "GPS yok:"
SCAN_LIMIT_S = 900.0
MissionStarter = Callable[..., tuple["subprocess.Popen[bytes]", Path]]


def scan_track(
    samples: list[ao.Sample], home: tuple[float, float]
) -> list[tuple[float, float, float]]:
    """Gerçek iz (simülatör konumu), evden metre olarak; irtifa EKF'nin göreli irtifası."""
    return [
        (*to_metres(home, (s.true_lat, s.true_lon)), s.altitude_m)
        for s in samples
        if s.true_lat is not None and s.true_lon is not None and s.altitude_m is not None
    ]


def early_failsafe(log: str) -> bool:
    """EKF failsafe görevin kendi inişinden önce mi geldi? Yere birkaç santim kala akış ve lidar
    ölçemez; görevin başlattığı inişin sonundaki failsafe iletisi zararsızdır."""
    failsafe = log.find("EKF Failsafe")
    landing = log.find("Görev aşaması: iniş")
    return failsafe != -1 and (landing == -1 or failsafe < landing)


def test_s22_gps_loss_during_the_scan_descends_replans_and_lands_safely(
    flow_pilot: tuple[sk.VirtualTransmitter, float], mission: MissionStarter, record: Record
) -> None:
    """Görev yazılımı kendi karar verir: alçalır, kalan alanı yeniden planlar, güvenle iner."""
    tx, runup = flow_pilot
    tx.prepare(runup)
    probe = Probe("tcp:127.0.0.1:5763")  # görev yazılımı 5762'de
    process, log = mission(extra=("--tarama", str(SCAN), "--bitince-cik"))

    def scanning(state: sk.VehicleState) -> bool:
        probe(state)
        return "noktaya gidiş" in log.read_text(encoding="utf-8", errors="replace")

    assert tx.hold(240, scanning), log.read_text(encoding="utf-8", errors="replace")[-2000:]
    tx.hold(CUT_AFTER_S, probe)
    tx.set_sim_param("SIM_GPS1_ENABLE", GPS_OFF)
    start = len(probe.samples)
    probe.modes.clear()
    cut_at = tx.clock()

    def finished(state: sk.VehicleState) -> bool:
        probe(state)
        return process.poll() is not None

    done = tx.hold(SCAN_LIMIT_S, finished)
    text = log.read_text(encoding="utf-8", errors="replace")
    errors = probe.errors_since(start)
    low = [s.altitude_m for s in probe.samples[start:] if s.altitude_m is not None]
    tx.set_sim_param("SIM_GPS1_ENABLE", GPS_ON)
    home = next(
        (x.true_lat, x.true_lon)
        for x in probe.samples
        if x.true_lat is not None and x.true_lon is not None
    )
    corners = list(load_source(SCAN).area(home).corners)
    whole = scan_track(probe.samples, home)
    gpsless = scan_track(probe.samples[start:], home)

    record(
        "S22 tarama sırasında GPS kaybı",
        {
            "bitti": done,
            "cikis_kodu": process.returncode,
            "yeniden_planlandi": REPLAN_TEXT in text,
            "gpssiz_sn": round(tx.clock() - cut_at, 1),
            "gps_suresi_doldu": "GPS " in text and "sınır" in text,
            "en_alcak_m": round(min(low), 2) if low else None,
            "sapma_en_buyuk_m": round(max(errors), 2) if errors else None,
            "sapma_son_m": round(errors[-1], 2) if errors else None,
            "ekf_failsafe_inisten_once": early_failsafe(text),
            "kapsama_yuzde": round(kp.coverage_percent(whole, corners), 1),
            "tasma_tumu_m": round(kp.overshoot_m(whole, corners), 2),
            "tasma_gpssiz_m": round(kp.overshoot_m(gpsless, corners), 2),
        },
    )
    assert done, text[-3000:]
    assert REPLAN_TEXT in text, "GPS kaybında yeniden plan yapılmadı"
    assert any(abs(a - GPSLESS_ALTITUDE_M) <= 1.0 for a in low), "6 m'ye alçalınmadı"
    assert not tx.state.armed, "iniş tamamlanmadı"
    timed_out = "sınır" in text
    assert process.returncode == 0 or timed_out, "görev ne bitti ne de GPS'siz süre sınırıyla indi"
    assert not early_failsafe(text) or timed_out, "EKF failsafe görevi kendi inişinden önce kesti"
