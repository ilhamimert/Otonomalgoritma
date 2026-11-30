"""Araç durumu: okuma, tazelik ve "konum hazır" kuralı."""

from __future__ import annotations

import pytest
from fakes import EKF_GOOD, EKF_NO_GPS, battery, ekf, gps, heartbeat, landed, position

from suyla_autonomy.link import Message
from suyla_autonomy.vehicle import VehicleState


def state(*messages: Message, now: float = 10.0) -> VehicleState:
    vehicle = VehicleState(stale_after_s=2.0)
    for message in messages:
        vehicle.update(message, now)
    return vehicle


def test_values_are_read_with_units() -> None:
    snapshot = state(
        heartbeat(mode=9, armed=True), position(12.5), battery(), gps(), ekf(), landed(2)
    ).snapshot(10.5)

    assert snapshot.flight is not None and (snapshot.flight.mode, snapshot.flight.armed) == (
        "LAND",
        True,
    )
    assert snapshot.position is not None
    assert snapshot.position.altitude_m == 12.5
    assert snapshot.position.lat == pytest.approx(-35.363261)
    assert snapshot.battery is not None
    assert (snapshot.battery.voltage_v, snapshot.battery.current_a) == (8.2, 5.0)
    assert snapshot.landed == "havada"


def test_unknown_mode_keeps_its_number() -> None:
    snapshot = state(heartbeat(mode=99)).snapshot(10.0)

    assert snapshot.flight is not None and snapshot.flight.mode == "MOD 99"


def test_unknown_battery_values_stay_unknown() -> None:
    snapshot = state(battery(65_535, -1, -1)).snapshot(10.0)

    assert snapshot.battery is not None
    assert snapshot.battery.voltage_v is None
    assert snapshot.battery.current_a is None
    assert snapshot.battery.remaining_pct is None


def test_old_values_become_unknown() -> None:
    vehicle = state(heartbeat(), position(), battery(), gps(), ekf())

    snapshot = vehicle.snapshot(12.1)

    assert (snapshot.flight, snapshot.position, snapshot.battery, snapshot.gps) == (None,) * 4
    assert not snapshot.position_ready


def test_clear_forgets_everything() -> None:
    vehicle = state(heartbeat(), position())
    vehicle.clear()

    assert vehicle.snapshot(10.0).flight is None


def test_ground_station_heartbeat_is_ignored() -> None:
    assert state(heartbeat(kind=6)).snapshot(10.0).flight is None


def test_position_is_ready_with_3d_gps_and_ekf_position() -> None:
    assert state(position(), gps(), ekf(EKF_GOOD)).snapshot(10.0).position_ready


@pytest.mark.parametrize(
    "messages",
    [
        (position(), gps(fix=1), ekf(EKF_GOOD)),  # GPS 3B değil
        (position(), gps(), ekf(EKF_NO_GPS)),  # EKF sabit konum kipinde
        (position(), gps(), ekf(EKF_GOOD | 128)),
        (position(), gps(), ekf(EKF_GOOD | 1024)),
        (position(), gps(), ekf(EKF_GOOD & ~16)),  # mutlak yatay konum yok
        (position(), gps(), ekf(EKF_GOOD & ~2)),  # yatay hız yok
        (position(), gps()),  # EKF bilgisi yok
        (position(), ekf(EKF_GOOD)),  # GPS bilgisi yok
        (gps(), ekf(EKF_GOOD)),  # konum yok
    ],
)
def test_position_is_not_ready_when_anything_is_missing(messages: tuple[Message, ...]) -> None:
    assert not state(*messages).snapshot(10.0).position_ready


def test_stale_gps_alone_makes_position_not_ready() -> None:
    vehicle = state(gps(), now=10.0)
    vehicle.update(position(), 13.0)
    vehicle.update(ekf(), 13.0)

    assert not vehicle.snapshot(13.0).position_ready
