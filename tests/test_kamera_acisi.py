"""Kamera açısı hesabının geometrisi."""

from __future__ import annotations

import math

import kamera_acisi as ka
import pytest

PAL = (720, 576)
FOUR_THREE = (640, 480)  # sensörle aynı en-boy oranı: geometri birebir karşılaştırılabilir


def test_fisheye_diagonal_reaches_the_given_field_of_view() -> None:
    camera = ka.Camera.from_diagonal_fov("x", 165, *PAL)

    assert camera.off_axis_deg(math.hypot(*PAL) / 2) == pytest.approx(82.5)


def test_rectilinear_focal_length_matches_sensor_geometry() -> None:
    camera = ka.Camera.from_focal_mm("x", 1.8, *FOUR_THREE)
    half_h, half_v = camera.half_fov_deg

    # 1/3" sensör 4,8 x 3,6 mm: yatay yarım açı atan(2,4 / 1,8)
    assert half_h == pytest.approx(math.degrees(math.atan(2.4 / 1.8)), abs=0.1)
    assert half_v == pytest.approx(math.degrees(math.atan(1.8 / 1.8)), abs=0.1)


def test_straight_down_strip_is_symmetric_around_the_helicopter() -> None:
    camera = ka.Camera.from_focal_mm("x", 1.8, *FOUR_THREE)
    s = ka.strip(camera, 10, 90, 0.5, 1)

    assert s.near_m == pytest.approx(-s.far_m)
    assert s.far_m == pytest.approx(10 * math.tan(math.radians(45)), abs=0.05)
    assert s.centre_range_m == pytest.approx(10)


def test_shallow_tilt_shows_the_horizon() -> None:
    camera = ka.Camera.from_diagonal_fov("x", 165, *PAL)

    assert math.isinf(ka.strip(camera, 20, 30, 0.5, 16).far_m)


def test_centre_pixels_shrink_with_distance() -> None:
    camera = ka.Camera.from_diagonal_fov("x", 165, *PAL)
    near, far = ka.strip(camera, 10, 90, 0.5, 16), ka.strip(camera, 20, 90, 0.5, 16)

    assert near.centre_px == pytest.approx(2 * (far.centre_px or 0))


def test_target_beyond_reach_is_not_detectable() -> None:
    camera = ka.Camera.from_diagonal_fov("x", 165, *PAL)
    reach = camera.max_range_m(0.5, 16)

    assert ka.strip(camera, reach * 1.1, 90, 0.5, 16).detect_near_m is None
    assert ka.strip(camera, reach * 0.5, 90, 0.5, 16).detect_near_m is not None


def test_narrower_lens_sees_further() -> None:
    wide = ka.Camera.from_diagonal_fov("x", 165, *PAL)
    narrow = ka.Camera.from_focal_mm("y", 3.6, *PAL)

    assert narrow.max_range_m(0.5, 16) > wide.max_range_m(0.5, 16)


def test_main_prints_both_tables(capsys: pytest.CaptureFixture[str]) -> None:
    assert ka.main(["--irtifa", "10", "--egim", "90"]) == 0
    out = capsys.readouterr().out
    assert "## Lensler" in out and "## Eğim ve irtifa" in out


def test_invalid_values_exit_two() -> None:
    assert ka.main(["--min-piksel", "0"]) == 2
