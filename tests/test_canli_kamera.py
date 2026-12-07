"""Canlı simülasyon kamerası: konum çevirme, son kare tamponu, yayın biçimi, çizici komutu."""

from __future__ import annotations

import threading
import urllib.error
import urllib.request
from typing import Any

import canli_kamera as ck
import gazebo_sahne as scene
import pytest

HOME_LAT, HOME_LON = -35.3632610, 149.1652300


def position(
    north_m: float = 0.0, east_m: float = 0.0, alt_m: float = 10.0, hdg: int = 9000
) -> dict[str, Any]:
    import math

    lat = HOME_LAT + math.degrees(north_m / ck.EARTH_RADIUS_M)
    lon = HOME_LON + math.degrees(east_m / (ck.EARTH_RADIUS_M * math.cos(math.radians(HOME_LAT))))
    return {"lat": round(lat * 1e7), "lon": round(lon * 1e7), "relative_alt": alt_m * 1000,
            "hdg": hdg}  # fmt: skip


def test_first_fix_is_home_and_later_fixes_are_relative_to_it() -> None:
    tracker = ck.PoseTracker(min_altitude_m=1.0)
    tracker.update(position(alt_m=0.0))
    tracker.update(position(20.0, -5.0, 10.0, 18000))

    assert tracker.pose is not None
    assert tracker.pose.north_m == pytest.approx(20.0, abs=0.05)
    assert tracker.pose.east_m == pytest.approx(-5.0, abs=0.05)
    assert (tracker.pose.altitude_m, tracker.pose.yaw_deg) == (10.0, 180.0)


def test_camera_stays_above_ground_and_unknown_heading_keeps_the_last_one() -> None:
    tracker = ck.PoseTracker(min_altitude_m=1.0)
    tracker.update(position(alt_m=0.2, hdg=4500))
    tracker.update(position(alt_m=0.0, hdg=ck.HEADING_UNKNOWN))

    assert tracker.pose is not None
    assert (tracker.pose.altitude_m, tracker.pose.yaw_deg) == (1.0, 45.0)


def test_pose_line_matches_the_renderer_format() -> None:
    line = ck.CameraPose(1.25, -3.5, 10.0, 90.0).line()

    assert line == "1.250 -3.500 10.000 90.00\n" and len(line.split()) == 4


def test_latest_frame_wakes_waiters_and_skips_old_frames() -> None:
    frames = ck.LatestFrame()
    assert frames.newer_than(0, 0.01) is None
    frames.put(b"bir")
    frames.put(b"iki")

    assert frames.newer_than(0, 0.01) == (2, b"iki")
    assert frames.newer_than(2, 0.01) is None
    threading.Timer(0.05, frames.put, args=(b"uc",)).start()
    assert frames.newer_than(2, 2.0) == (3, b"uc")


def test_mjpeg_part_has_boundary_type_and_length() -> None:
    part = ck.mjpeg_part(b"\xff\xd8abc")

    assert part.startswith(b"--kare\r\nContent-Type: image/jpeg\r\nContent-Length: 5\r\n\r\n")
    assert part.endswith(b"\xff\xd8abc\r\n")


def test_stream_serves_frames_only_on_its_path() -> None:
    frames = ck.LatestFrame()
    server = ck.make_server(frames, 0)
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        assert server.server_address[0] == "127.0.0.1"
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(f"http://127.0.0.1:{port}/baska", timeout=2)
        frames.put(b"JPEG1")
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{ck.PATH}", timeout=2) as reply:
            assert "multipart/x-mixed-replace" in reply.headers["Content-Type"]
            assert reply.read(len(ck.mjpeg_part(b"JPEG1"))) == ck.mjpeg_part(b"JPEG1")
    finally:
        server.shutdown()
        server.server_close()


def test_live_render_command_reads_poses_from_standard_input() -> None:
    command = scene.render_command("-", software=False)

    assert "dunya.sdf' - --step-ms" in command and "GALLIUM_DRIVER=d3d12" in command
    assert "'/mnt/c/poz.csv'" in scene.render_command("/mnt/c/poz.csv", software=True)
    assert "LIBGL_ALWAYS_SOFTWARE=1" in scene.render_command("/mnt/c/poz.csv", software=True)


def test_only_the_local_simulator_is_accepted() -> None:
    assert ck.main(["--adres", "tcp:192.168.1.5:5763"]) == 2
    assert ck.main(["--port", "0"]) == 2
    assert ck.main(["--fps", "0"]) == 2


def test_zero_position_before_gps_fix_is_ignored() -> None:
    tracker = ck.PoseTracker(min_altitude_m=1.0)
    tracker.update({"lat": 0, "lon": 0, "relative_alt": 0, "hdg": 0})

    assert tracker.home is None and tracker.pose is None
    tracker.update(position(alt_m=0.0))
    assert tracker.home == pytest.approx((HOME_LAT, HOME_LON), abs=1e-7)
