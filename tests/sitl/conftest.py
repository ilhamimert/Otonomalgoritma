"""Simülatör testleri için ortak kurulum (elle: `python -m pytest -m sitl`).

Her test temiz bir simülatörle (güvenlik ayarları yüklü) başlar; sanal kumanda pilot olur.
Simülatör 5760 portunda çalışır: test sırasında başka simülatör açık olmamalıdır.
"""

from __future__ import annotations

import json
import os
import shutil
import socket
import subprocess
import sys
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import pytest
import sanal_kumanda as sk

from suyla_autonomy.safety import check_params, load_expected_params

ROOT = Path(__file__).resolve().parent.parent.parent
BIN = ROOT / "sitl" / "ardupilot-bin"
SAFETY_FILE = ROOT / "sitl" / "suyla-guvenlik.parm"
HOME = "-35.363261,149.165230,584,353"
ADDRESS = "tcp:127.0.0.1:5760"
# 5762 ancak 5760'a (pilot) bağlanıldıktan sonra açılır.
MISSION_ADDRESS = "tcp:127.0.0.1:5762"
HEARTBEAT_ID, HEARTBEAT_HZ = 0, 5.0  # mod değişimi gecikmesiz görülsün
CONNECT_TIMEOUT_S = 20.0


def _port_free(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.settimeout(0.5)
        return probe.connect_ex(("127.0.0.1", port)) != 0


def _start_simulator(tmp_path: Path, flow: bool) -> subprocess.Popen[bytes]:
    """Temiz simülatör; `flow` ise optik akış, lidar ve kart üstü Lua betiği de (Aşama 7)."""
    elf = BIN / "ArduHeli.elf"
    if not elf.is_file():
        pytest.skip("Simülatör yok: sitl\\indir.ps1")
    if not _port_free(5760):
        pytest.fail("5760 portu dolu: açık simülatörü kapatın")
    files = [BIN / "copter-heli.parm", SAFETY_FILE, ROOT / "sitl" / "sitl-2s.parm"]
    if flow:
        files.append(ROOT / "sitl" / "sitl-akis.parm")
        scripts = tmp_path / "scripts"
        scripts.mkdir()
        for script in (ROOT / "lua").glob("*.lua"):
            shutil.copy(script, scripts / script.name)
    return subprocess.Popen(
        [str(elf), "-M", "heli", "--home", HOME, "--defaults", ",".join(map(str, files)), "-I0"],
        cwd=tmp_path,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


@pytest.fixture
def simulator(tmp_path: Path) -> Iterator[None]:
    process = _start_simulator(tmp_path, flow=False)
    try:
        yield
    finally:
        process.kill()
        process.wait()


@pytest.fixture
def flow_simulator(tmp_path: Path) -> Iterator[None]:
    process = _start_simulator(tmp_path, flow=True)
    try:
        yield
    finally:
        process.kill()
        process.wait()


def _connect() -> sk.MavLink:
    deadline = time.monotonic() + CONNECT_TIMEOUT_S
    while True:
        try:
            return sk.MavLink(ADDRESS)
        except (sk.RefusedError, OSError):
            if time.monotonic() > deadline:
                raise
            time.sleep(1.0)


@pytest.fixture
def pilot(simulator: None) -> tuple[sk.VirtualTransmitter, float]:
    """(sanal kumanda, rotor hızlanma süresi). Güvenlik ayarlarının yüklendiğini denetler."""
    return _pilot()


@pytest.fixture
def flow_pilot(flow_simulator: None) -> tuple[sk.VirtualTransmitter, float]:
    """Akışlı simülatörde (Aşama 7) sanal kumanda; güvenlik ayarları da denetlenir."""
    return _pilot()


def _pilot() -> tuple[sk.VirtualTransmitter, float]:
    link = _connect()
    tx = sk.VirtualTransmitter(link)
    tx.verify_simulator()
    tx.find_interlock_channel()
    for message_id, rate in {**sk.TELEMETRY_RATES_HZ, HEARTBEAT_ID: HEARTBEAT_HZ}.items():
        link.request_telemetry(message_id, rate)
    expected = load_expected_params(SAFETY_FILE)
    actual = {name: value for name in expected if (value := tx.read_param(name)) is not None}
    problems = check_params(expected, actual)
    assert problems == [], f"Simülatörde güvenlik ayarları yanlış: {problems}"
    return tx, tx.read_param("H_RSC_RUNUP_TIME") or 10.0


@pytest.fixture
def record() -> Callable[[str, dict[str, Any]], None]:
    """Ölçümleri `logs/sitl-sonuclari.jsonl` dosyasına ekler."""
    path = ROOT / "logs" / "sitl-sonuclari.jsonl"

    def write(name: str, values: dict[str, Any]) -> None:
        path.parent.mkdir(exist_ok=True)
        entry = {"zaman": time.strftime("%Y-%m-%d %H:%M:%S"), "test": name, **values}
        with path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(entry, ensure_ascii=False) + "\n")

    return write


@pytest.fixture
def mission(tmp_path: Path) -> Iterator[Callable[..., tuple[subprocess.Popen[bytes], Path]]]:
    """Gerçek görev yazılımını ayrı süreç olarak başlatır; test sonunda kapatır."""
    started: list[subprocess.Popen[bytes]] = []

    def start(
        seconds: float = 0.0, extra: tuple[str, ...] = ()
    ) -> tuple[subprocess.Popen[bytes], Path]:
        log = tmp_path / f"gorev-{len(started)}.log"
        command = [sys.executable, "-m", "suyla_autonomy", "--adres", MISSION_ADDRESS, *extra]
        if seconds:
            command += ["--saniye", str(seconds)]
        with log.open("wb") as handle:
            process = subprocess.Popen(
                command,
                cwd=ROOT,
                env={**os.environ, "PYTHONIOENCODING": "utf-8"},
                stdout=handle,
                stderr=subprocess.STDOUT,
            )
        started.append(process)
        return process, log

    yield start
    for process in started:
        if process.poll() is None:
            process.kill()
        process.wait()
