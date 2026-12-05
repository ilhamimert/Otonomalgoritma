"""Sanal kameranın geometrisi: görüntüdeki piksel yerde doğru noktaya düşüyor mu."""

from __future__ import annotations

import pytest
import sanal_kamera as cam

CAMERA = cam.Camera(640, 480, 10.0)
GROUND = cam.Ground(0.01, 5000.0, 8000.0)


def photo_pixel(pose: cam.Pose, u: float, v: float) -> tuple[float, float]:
    (a, b, c), (d, e, f) = cam.frame_to_photo(pose, CAMERA, GROUND)
    return a * u + b * v + c, d * u + e * v + f


def pose(yaw: float = 0.0, altitude: float = 10.0) -> cam.Pose:
    return cam.Pose(0.0, 20.0, -5.0, altitude, yaw)


def test_image_centre_looks_straight_down() -> None:
    assert photo_pixel(pose(yaw=137.0), 320, 240) == pytest.approx(GROUND.pixel(20.0, -5.0))


@pytest.mark.parametrize(
    ("yaw", "north", "east"),
    [(0.0, 23.75, -5.0), (90.0, 20.0, -1.25), (180.0, 16.25, -5.0), (270.0, 20.0, -8.75)],
)
def test_top_of_the_image_is_where_the_nose_points(yaw: float, north: float, east: float) -> None:
    # 10 m irtifada görüntü 10 x 7,5 m: üst orta nokta 3,75 m ileridedir
    assert photo_pixel(pose(yaw), 320, 0) == pytest.approx(GROUND.pixel(north, east))


def test_right_of_the_image_is_right_of_the_helicopter() -> None:
    assert photo_pixel(pose(), 640, 240) == pytest.approx(GROUND.pixel(20.0, 0.0))


def test_ground_width_grows_with_altitude() -> None:
    assert photo_pixel(pose(altitude=20.0), 640, 240) == pytest.approx(GROUND.pixel(20.0, 5.0))


def test_interpolation_turns_the_short_way() -> None:
    track = [cam.Pose(0.0, 0.0, 0.0, 10.0, 350.0), cam.Pose(1.0, 2.0, 4.0, 12.0, 10.0)]

    middle = cam.interpolate(track, 0.5)

    assert (middle.north_m, middle.east_m, middle.altitude_m) == (1.0, 2.0, 11.0)
    assert middle.yaw_deg == pytest.approx(0.0)
    assert cam.interpolate(track, 9.0).north_m == 2.0
