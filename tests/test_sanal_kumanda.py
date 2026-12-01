"""Sanal kumanda: sahte helikopterle (simülatörsüz) senaryo ve güvenlik denetimleri."""

from __future__ import annotations

import math
import struct
from collections.abc import Sequence
from typing import Any

import pytest
import sanal_kumanda as sk


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


LAT, LON = -353632610, 1491652300
M_PER_DEG = 111_195.0
LON_SCALE = math.cos(math.radians(LAT / 1e7))


class FakeHeli:
    """Çok basit helikopter: stick ile arm, interlock, LOITER'da gazla tırmanma, LAND."""

    def __init__(
        self,
        clock: FakeClock,
        simulator: bool = True,
        position: bool = True,
        disarm_during_runup: bool = False,
        ready_after_s: float = 0.0,
        ignored_mode_commands: int = 0,
    ) -> None:
        self.clock = clock
        self.params: dict[str, float] = {"RC8_OPTION": 32, "H_RSC_RUNUP_TIME": 10}
        if simulator:
            self.params["SIM_SPEEDUP"] = 1
        self.position = position
        self.disarm_during_runup = disarm_during_runup
        self.ready_after_s = ready_after_s
        self.ignored_mode_commands = ignored_mode_commands
        self.sent: list[tuple[str, Any]] = []
        self.pending: list[sk.Message] = []
        self.armed = False
        self.mode = 0
        self.altitude = 0.0
        self.north_m = 0.0
        self.east_m = 0.0
        self.track: list[tuple[float, float]] = []
        self.rotor = 0.0
        self.arm_stick_s = 0.0
        self.disarm_stick_s = 0.0
        self.landed_for_s = 0.0
        self.rc: list[int] = []
        self.last = 0.0

    def request_param(self, name: str) -> None:
        self.sent.append(("param", name))
        if name in self.params:
            self.pending.append(
                ("PARAM_VALUE", {"param_id": name, "param_value": self.params[name]})
            )

    def send_rc(self, channels: Sequence[int]) -> None:
        self.sent.append(("rc", list(channels)))
        self.rc = list(channels)

    def set_mode(self, mode: int) -> None:
        self.sent.append(("mode", mode))
        if self.ignored_mode_commands:
            self.ignored_mode_commands -= 1
            return
        self.mode = mode

    def send_heartbeat(self) -> None:
        self.sent.append(("heartbeat", None))

    def set_param(self, name: str, value: float) -> None:
        self.sent.append(("set_param", (name, value)))

    def request_telemetry(self, message_id: int, rate_hz: float) -> None:
        self.sent.append(("telemetry", message_id))

    def poll(self) -> list[sk.Message]:
        self._physics()
        messages = self.pending + [
            (
                "HEARTBEAT",
                {"type": 4, "base_mode": 128 if self.armed else 0, "custom_mode": self.mode},
            ),
            ("EXTENDED_SYS_STATE", {"landed_state": 1 if self.altitude <= 0 else 2}),
        ]
        ready = self.position and self.clock.now >= self.ready_after_s
        messages.append(("GPS_RAW_INT", {"fix_type": 3 if ready else 0}))
        messages.append(("EKF_STATUS_REPORT", {"flags": 51 if ready else 165}))
        if self.position:
            messages.append(
                (
                    "GLOBAL_POSITION_INT",
                    {
                        "relative_alt": self.altitude * 1000,
                        "lat": LAT + self.north_m / M_PER_DEG * 1e7,
                        "lon": LON + self.east_m / (M_PER_DEG * LON_SCALE) * 1e7,
                    },
                )
            )
        self.pending = []
        return messages

    def _physics(self) -> None:
        dt = self.clock.now - self.last
        self.last = self.clock.now
        if not self.rc:
            return
        throttle, yaw, interlock = self.rc[2], self.rc[3], self.rc[7] > 1500
        if not self.armed:
            ready = self.position and throttle <= 1100 and not interlock
            self.arm_stick_s = self.arm_stick_s + dt if ready and yaw >= 1900 else 0.0
            if self.arm_stick_s >= 2.0:
                self.armed, self.rotor = True, 0.0
            return
        self.rotor = min(1.0, self.rotor + dt / 10) if interlock else 0.0
        if self.disarm_during_runup and 0 < self.rotor < 1:
            self.armed = False
        if self.mode == sk.LAND:
            self.altitude = max(0.0, self.altitude - 1.0 * dt)
        elif self.mode == sk.LOITER and self.rotor >= 1.0:
            rate = 2.0 if throttle > 1600 else (-1.0 if throttle < 1400 else 0.0)
            self.altitude = max(0.0, self.altitude + rate * dt)
            if self.altitude > 0:  # 150 PWM sapma 3 m/sn; pitch düşük = kuzey (ileri)
                self.north_m += (1500 - self.rc[1]) / 50 * dt
                self.east_m += (self.rc[0] - 1500) / 50 * dt
                self.track.append((self.north_m, self.east_m))
        self.landed_for_s = self.landed_for_s + dt if self.altitude <= 0 else 0.0
        if self.mode == sk.LAND and self.landed_for_s >= 1.0:
            self.armed = False
        if throttle <= 1100 and yaw <= 1100 and self.altitude <= 0:
            self.disarm_stick_s += dt
            if self.disarm_stick_s >= 2.0:
                self.armed = False


def make(heli_kwargs: dict[str, Any] | None = None) -> tuple[FakeHeli, sk.VirtualTransmitter]:
    clock = FakeClock()
    heli = FakeHeli(clock, **(heli_kwargs or {}))
    return heli, sk.VirtualTransmitter(heli, clock=clock, sleep=clock.sleep)


@pytest.mark.parametrize("address", ["tcp:127.0.0.1:5760", "tcp:127.0.0.1:5762"])
def test_local_simulator_address_is_accepted(address: str) -> None:
    assert sk.check_address(address) == address


@pytest.mark.parametrize(
    "address",
    [
        "tcp:192.168.1.10:5760",
        "udp:127.0.0.1:14550",
        "tcp:localhost:5760",
        "COM3",
        "tcp:127.0.0.1:0",
        "tcp:127.0.0.1:99999",
        "tcp:127.0.0.1:5760 ",
    ],
)
def test_other_addresses_are_refused(address: str) -> None:
    with pytest.raises(sk.RefusedError):
        sk.check_address(address)


def test_real_vehicle_is_refused_and_only_a_parameter_is_asked() -> None:
    heli, tx = make({"simulator": False})

    with pytest.raises(sk.RefusedError, match="simülatör değil"):
        sk.run(heli, sk.Plan(10, 5), 1, tx)

    assert heli.sent == [("param", "SIM_SPEEDUP")]


def test_battery_voltage_is_read_from_sys_status_in_volts() -> None:
    state = sk.VehicleState()
    assert state.battery_v is None
    state.update("SYS_STATUS", {"voltage_battery": 8080})
    assert state.battery_v == pytest.approx(8.08)


def test_battery_status_is_requested_with_the_other_telemetry() -> None:
    assert 1 in sk.TELEMETRY_RATES_HZ  # SYS_STATUS


def test_interlock_channel_is_found_from_parameters() -> None:
    heli, tx = make()
    heli.params = {"SIM_SPEEDUP": 1, "RC6_OPTION": 0, "RC7_OPTION": 32}

    assert tx.find_interlock_channel() == 7


def test_missing_interlock_channel_is_refused() -> None:
    heli, tx = make()
    del heli.params["RC8_OPTION"]

    with pytest.raises(sk.RefusedError, match="interlock"):
        tx.find_interlock_channel()


def test_channels_move_only_sticks_and_interlock() -> None:
    _, tx = make()
    tx.interlock_channel = 8
    tx.set_sticks(1200, 1900, interlock=True)

    channels = tx.channels()

    assert len(channels) == 16
    assert channels[:4] == [1500, 1500, 1200, 1900]
    assert channels[7] == 2000  # interlock
    assert channels[4] == channels[5] == channels[6] == sk.RELEASE == 0
    assert all(value == sk.RELEASE for value in channels[8:])


def test_full_flight_takes_off_holds_and_lands() -> None:
    heli, tx = make()

    code = sk.run(heli, sk.Plan(10, 20), 1, tx)

    assert code == 0
    assert not heli.armed
    assert heli.altitude == 0
    assert heli.rc[7] == 1000  # interlock kapalı bitti
    assert ("mode", sk.LOITER) in heli.sent and ("mode", sk.LAND) in heli.sent
    assert ("telemetry", 33) in heli.sent  # konum akışı istendi


def test_rotor_is_started_only_after_arming_with_the_stick() -> None:
    heli, tx = make()

    sk.run(heli, sk.Plan(5, 1), 1, tx)

    rc = [value for kind, value in heli.sent if kind == "rc"]
    first_interlock = next(i for i, ch in enumerate(rc) if ch[7] == 2000)
    assert all(ch[2] == 1000 for ch in rc[:first_interlock])  # gaz altta
    assert any(ch[3] == 2000 for ch in rc[:first_interlock])  # yaw sağda (arm)


def test_repeated_flights_are_all_counted() -> None:
    heli, tx = make()

    assert sk.run(heli, sk.Plan(5, 2), 3, tx) == 0
    assert [value for kind, value in heli.sent if kind == "mode"].count(sk.LAND) == 3  # onaylı


def test_nothing_is_attempted_until_gps_and_estimate_are_ready() -> None:
    heli, tx = make({"ready_after_s": 40.0})
    first_command: list[float] = []
    original = heli.set_mode

    def set_mode(mode: int) -> None:
        first_command.append(heli.clock.now)
        original(mode)

    heli.set_mode = set_mode  # type: ignore[method-assign]

    assert sk.run(heli, sk.Plan(5, 1), 1, tx) == 0
    assert first_command[0] >= 40.0


def test_unconfirmed_mode_command_is_repeated() -> None:
    heli, tx = make({"ignored_mode_commands": 3})

    assert sk.run(heli, sk.Plan(5, 1), 1, tx) == 0
    assert [v for k, v in heli.sent if k == "mode"].count(sk.LOITER) == 4


def test_square_goes_forward_right_back_left_and_returns() -> None:
    heli, tx = make()

    code = sk.run(heli, sk.Plan(5, 1, square_m=20), 1, tx)

    assert code == 0
    north = max(n for n, _ in heli.track)
    east = max(e for _, e in heli.track)
    assert 20 <= north < 23 and 20 <= east < 23
    assert math.hypot(heli.north_m, heli.east_m) < 3  # başlangıca döndü
    assert not heli.armed


def test_sticks_are_centred_again_after_the_square() -> None:
    heli, tx = make()

    sk.run(heli, sk.Plan(5, 1, square_m=10), 1, tx)

    assert heli.rc[:2] == [1500, 1500]


def test_without_square_the_helicopter_does_not_move_sideways() -> None:
    heli, tx = make()

    sk.run(heli, sk.Plan(5, 2), 1, tx)

    assert (heli.north_m, heli.east_m) == (0.0, 0.0)


def test_leg_that_never_finishes_fails_and_lands() -> None:
    heli, tx = make()
    original = heli.send_rc

    def stuck(channels: Sequence[int]) -> None:
        original([1500, 1500, *channels[2:]])  # yatay stickler etkisiz

    heli.send_rc = stuck  # type: ignore[method-assign]

    assert sk.run(heli, sk.Plan(5, 1, square_m=20), 1, tx) == 1
    assert not heli.armed and heli.altitude == 0


def test_disarm_during_runup_fails_and_recovers() -> None:
    heli, tx = make({"disarm_during_runup": True})

    assert sk.run(heli, sk.Plan(5, 2), 1, tx) == 1
    assert not heli.armed


def test_without_position_the_flight_fails_without_arming() -> None:
    heli, tx = make({"position": False})

    assert sk.run(heli, sk.Plan(5, 2), 1, tx) == 1
    assert not any(kind == "rc" and value[7] == 2000 for kind, value in heli.sent)


@pytest.mark.parametrize(
    "args",
    [["--irtifa", "0"], ["--tekrar", "0"], ["--bekle", "-1"], ["--kare", "-1"], ["--kare", "101"]],
)
def test_invalid_arguments_exit_two(args: list[str]) -> None:
    assert sk.main(args) == 2


def test_non_local_address_exits_two_without_connecting() -> None:
    assert sk.main(["--adres", "tcp:10.0.0.5:5760"]) == 2


def test_distance_is_about_one_metre_for_a_small_step() -> None:
    assert sk.distance_m(-35.0, 149.0, -35.0 + 1 / 111_195, 149.0) == pytest.approx(1.0, rel=0.01)


def test_rc_packet_is_sixteen_little_endian_words() -> None:
    channels = [1500, 1500, 1000, 2000, 0, 0, 0, 1000, 1000, 0, 0, 0, 0, 0, 0, 0]

    packet = sk.encode_rc(channels)

    assert len(packet) == 32
    assert packet[:4] == bytes([0xDC, 0x05, 0xDC, 0x05])
    assert struct.unpack("<16H", packet) == tuple(channels)


@pytest.mark.parametrize("count", [8, 18])
def test_rc_packet_needs_sixteen_channels(count: int) -> None:
    with pytest.raises(ValueError):
        sk.encode_rc([1500] * count)


def test_only_sim_settings_can_be_written_and_only_after_verification() -> None:
    heli, tx = make()

    with pytest.raises(sk.RefusedError, match="doğrulanmadan"):
        tx.set_sim_param("SIM_RC_FAIL", 1)
    tx.verify_simulator()
    with pytest.raises(sk.RefusedError, match="SIM_"):
        tx.set_sim_param("FS_THR_ENABLE", 0)
    tx.set_sim_param("SIM_RC_FAIL", 1)

    written = [value for kind, value in heli.sent if kind == "set_param"]
    assert written == [("SIM_RC_FAIL", 1)]


def test_real_vehicle_never_gets_a_parameter_write() -> None:
    heli, tx = make({"simulator": False})

    with pytest.raises(sk.RefusedError):
        tx.verify_simulator()
    with pytest.raises(sk.RefusedError):
        tx.set_sim_param("SIM_RC_FAIL", 1)

    assert not any(kind in ("set_param", "rc") for kind, _ in heli.sent)


def test_prepare_arms_and_starts_the_rotor_without_climbing() -> None:
    heli, tx = make()
    tx.interlock_channel = 8

    tx.prepare(10.0)

    assert heli.armed and heli.rotor >= 1.0
    assert heli.altitude == 0.0
    assert heli.mode == sk.LOITER
    assert heli.rc[7] == 2000  # interlock açık
    throttles = [value[2] for kind, value in heli.sent if kind == "rc"]
    assert max(throttles) == 1000, "prepare gazı kaldırdı"


def test_hold_for_software_keeps_the_rotor_running_and_lands_on_ctrl_c() -> None:
    clock = FakeClock()
    heli = FakeHeli(clock)

    interrupted = False

    def sleep(seconds: float) -> None:
        nonlocal interrupted
        clock.sleep(seconds)
        if clock.now >= 200.0 and not interrupted:
            interrupted = True
            raise KeyboardInterrupt

    tx = sk.VirtualTransmitter(heli, clock=clock, sleep=sleep)

    assert sk.hold_for_software(heli, tx) == 0

    assert interrupted
    assert clock.now >= 200.0, "Ctrl+C gelmeden bitti"
    assert heli.rc[7] == 1000  # iniş sonunda interlock kapalı
    assert not heli.armed and heli.altitude == 0.0
    assert ("mode", sk.LAND) in heli.sent, "Ctrl+C'den sonra iniş istenmedi"
    last_land = max(
        i for i, (kind, value) in enumerate(heli.sent) if (kind, value) == ("mode", sk.LAND)
    )
    interlock_before = [v[7] for k, v in heli.sent[:last_land] if k == "rc"]
    assert interlock_before and set(interlock_before) == {1000, 2000}


def test_hold_for_software_reports_a_failed_preparation() -> None:
    clock = FakeClock()
    heli = FakeHeli(clock, disarm_during_runup=True)
    tx = sk.VirtualTransmitter(heli, clock=clock, sleep=clock.sleep)

    assert sk.hold_for_software(heli, tx) == 1
