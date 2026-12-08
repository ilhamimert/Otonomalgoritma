"""Taramada gerçek yer hızı: istenen tarama hızı aşılmamalı, güvenlik sınırı geçilmemeli.

Güvenlik kapısı yalnız **gönderilen** hız değerini denetler; bu test aracın gerçekten ne kadar
hızlı gittiğini konumundan ölçer. Uzun bacaklı bir rota gerekir: kısa bacakta araç hızlanamaz.
"""

from __future__ import annotations

import subprocess
from collections import deque
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import sanal_kumanda as sk

from suyla_autonomy.config import load_config

pytestmark = pytest.mark.sitl

ROOT = Path(__file__).resolve().parent.parent.parent
CONFIG = load_config(ROOT / "config.yaml")
SCAN = ROOT / "gorevler" / "ornek-alan.yaml"  # 60 m'lik şeritler

FLIGHT_LIMIT_S = 600.0
WINDOW_S = 2.0  # hız bu süredeki yer değiştirmeden hesaplanır (konum gürültüsü bastırılır)
# Şerit dönüşlerinde 2 sn'den kısa ~0,9 m/sn'lik kontrol aşımı ölçüldü (04.12); sürekli hız dardır.
PEAK_MARGIN_M_S = 1.2
CRUISE_MARGIN_M_S = 0.3
MIN_CRUISE_M_S = 2.0  # hız yanlışlıkla çok düşük kalmasın
GUIDED = 4

Record = Callable[[str, dict[str, Any]], None]
Pilot = tuple[sk.VirtualTransmitter, float]
Mission = Callable[..., tuple["subprocess.Popen[bytes]", Path]]


def test_scan_flies_at_the_requested_speed(pilot: Pilot, mission: Mission, record: Record) -> None:
    tx, runup = pilot
    tx.prepare(runup)
    process, log = mission(extra=("--tarama", str(SCAN), "--bitince-cik"))
    samples: deque[tuple[float, float, float]] = deque()
    speeds: list[float] = []

    def watch(state: sk.VehicleState) -> bool:
        if state.mode == GUIDED and state.lat is not None and state.lon is not None:
            now = tx.clock()
            samples.append((now, state.lat, state.lon))
            while len(samples) > 1 and now - samples[1][0] >= WINDOW_S:
                samples.popleft()
            then, lat, lon = samples[0]
            if now - then >= WINDOW_S:
                speeds.append(sk.distance_m(lat, lon, state.lat, state.lon) / (now - then))
        else:
            samples.clear()
        return process.poll() is not None

    finished = tx.hold(FLIGHT_LIMIT_S, watch)
    ordered = sorted(speeds)
    top = ordered[-1] if ordered else 0.0
    typical = ordered[int(len(ordered) * 0.75)] if ordered else 0.0
    record(
        "A5 tarama hızı",
        {
            "bitti": finished,
            "cikis_kodu": process.returncode,
            "istenen_m_s": CONFIG.mission.scan_speed_m_s,
            "en_yuksek_m_s": round(top, 2),
            "ust_ceyrek_m_s": round(typical, 2),
        },
    )
    text = log.read_text(encoding="utf-8", errors="replace")
    assert finished and process.returncode == 0, text[-3000:]
    assert top <= CONFIG.mission.scan_speed_m_s + PEAK_MARGIN_M_S, f"en yüksek hız {top:.2f} m/sn"
    assert top <= CONFIG.safety.max_speed_m_s
    limit = CONFIG.mission.scan_speed_m_s + CRUISE_MARGIN_M_S
    assert typical <= limit, f"sürekli hız {typical:.2f}"
    assert typical >= MIN_CRUISE_M_S, f"araç beklenenden yavaş: {typical:.2f} m/sn"
