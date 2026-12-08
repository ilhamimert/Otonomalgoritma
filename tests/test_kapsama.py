"""Kapsama ve taşma ölçümü: bilinen izlerde doğru yüzde ve uzaklık."""

from __future__ import annotations

import kapsama as kp
import pytest

SQUARE = [(0.0, 0.0), (0.0, 10.0), (10.0, 10.0), (10.0, 0.0)]


def test_inside_and_distance_outside() -> None:
    assert kp.inside((5, 5), SQUARE) and not kp.inside((12, 5), SQUARE)
    assert kp.outside_m((5, 5), SQUARE) == 0.0
    assert kp.outside_m((12, 5), SQUARE) == pytest.approx(2.0)
    assert kp.outside_m((13, 14), SQUARE) == pytest.approx(5.0)  # köşeye


def test_two_passes_at_ten_metres_cover_the_square() -> None:
    track = [(n, e, 10.0) for e in (2.5, 7.5) for n in range(0, 11)]

    assert kp.coverage_percent(track, SQUARE) == pytest.approx(100.0)


def test_a_single_low_pass_leaves_the_sides_unseen() -> None:
    track = [(float(n), 5.0, 2.0) for n in range(0, 11)]  # 2 m'de yerde 1 m'lik yarıçap

    assert 15 < kp.coverage_percent(track, SQUARE) < 30


def test_take_off_and_landing_points_do_not_count_as_seeing() -> None:
    assert kp.coverage_percent([(5.0, 5.0, 1.0)], SQUARE) == 0.0


def test_overshoot_ignores_the_way_in_and_out() -> None:
    track = [
        (-20.0, -20.0, 10.0),
        (5.0, 5.0, 10.0),
        (11.5, 5.0, 10.0),
        (5.0, 9.0, 10.0),
        (40, 40, 10),
    ]

    assert kp.overshoot_m(track, SQUARE) == pytest.approx(1.5)
    assert kp.overshoot_m([(-5.0, -5.0, 10.0)], SQUARE) == 0.0
