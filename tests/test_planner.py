"""Tarama planlayıcısı: kapsama ve alan içinde kalma, örnek ve rastgele dışbükey alanlarda."""

from __future__ import annotations

import math
import random

import pytest

from suyla_autonomy.config import MissionConfig, SafetyConfig
from suyla_autonomy.mission import check_plan
from suyla_autonomy.planner import ScanPlan, longest_edge_angle, plan_remaining, plan_scan
from suyla_autonomy.scan_file import Point, ScanArea

RECTANGLE: tuple[Point, ...] = ((10, -30), (10, 30), (50, 30), (50, -30))
TRIANGLE: tuple[Point, ...] = ((10, -25), (10, 25), (55, 0))
THIN: tuple[Point, ...] = ((20, -20), (20, 20), (24, 20), (24, -20))
SLANTED: tuple[Point, ...] = ((5, -10), (20, 35), (45, 30), (40, -25))


def inside(point: Point, corners: tuple[Point, ...], slack: float = 1e-6) -> bool:
    sides = []
    for a, b in zip(corners, corners[1:] + corners[:1], strict=True):
        cross = (b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0])
        sides.append(cross / math.dist(a, b))
    return all(s >= -slack for s in sides) or all(s <= slack for s in sides)


def to_segment(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = (
        0.0
        if length == 0
        else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    )
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def worst_gap(area: ScanArea, plan: ScanPlan, step: float = 0.5) -> float:
    """Alandaki örnek noktaların tarama yoluna (eve gidiş-dönüş hariç) en büyük uzaklığı."""
    norths = [c[0] for c in area.corners]
    easts = [c[1] for c in area.corners]
    segments = list(zip(plan.points, plan.points[1:], strict=False))
    samples = [
        (min(norths) + i * step, min(easts) + j * step)
        for i in range(int((max(norths) - min(norths)) / step) + 1)
        for j in range(int((max(easts) - min(easts)) / step) + 1)
    ]
    samples = [s for s in samples if inside(s, area.corners)] + list(area.corners)
    return max(min(to_segment(s, a, b) for a, b in segments) for s in samples)


def assert_good(area: ScanArea, step: float = 0.5) -> ScanPlan:
    plan = plan_scan(area)
    assert all(inside(p, area.corners, 1e-4) for p in plan.points)
    # Sapma payı kadar yoldan kayılsa da görülsün.
    assert worst_gap(area, plan, step) <= area.view_width_m / 2 - area.edge_margin_m + 1e-4
    assert plan.spacing_m <= area.view_width_m * (1 - area.overlap) + 1e-6
    return plan


@pytest.mark.parametrize("corners", [RECTANGLE, TRIANGLE, THIN, SLANTED])
@pytest.mark.parametrize("angle", [None, 0.0, 33.0, 90.0, 140.0])
def test_whole_area_is_seen_without_leaving_it(
    corners: tuple[Point, ...], angle: float | None
) -> None:
    assert_good(ScanArea(corners, view_width_m=10, angle_deg=angle))


def test_random_convex_areas_are_covered() -> None:
    rng = random.Random(7)
    for _ in range(60):
        angles = sorted(rng.uniform(0, math.tau) for _ in range(rng.randint(3, 8)))
        radius_n, radius_e = rng.uniform(8, 30), rng.uniform(8, 30)
        corners = tuple((radius_n * math.cos(a), radius_e * math.sin(a)) for a in angles)
        try:
            area = ScanArea(
                corners,
                view_width_m=rng.uniform(4, 15),
                overlap=rng.uniform(0, 0.5),
                angle_deg=rng.choice([None, rng.uniform(0, 360)]),
            )
        except ValueError:  # rastgele köşeler birbirine çok yakın ya da alan çok küçük
            continue
        assert_good(area, step=0.8)


def test_automatic_direction_follows_longest_edge_and_rectangle_needs_no_lap() -> None:
    plan = assert_good(ScanArea(RECTANGLE, view_width_m=10, overlap=0.2))

    assert longest_edge_angle(RECTANGLE) == pytest.approx(90)
    assert plan.angle_deg == pytest.approx(90)
    assert plan.strip_count == 6  # 40 m: 10 m görüş, 1,5 m pay, en çok 7 m aralık
    assert plan.spacing_m == pytest.approx(6.6)
    assert not plan.perimeter_lap
    assert len(plan.points) == 12


def test_given_angle_is_used() -> None:
    plan = plan_scan(ScanArea(RECTANGLE, view_width_m=10, angle_deg=180))

    assert plan.angle_deg == 0
    assert plan.strip_count == 9  # şeritler artık kısa kenar yönünde


def test_slanted_edges_add_a_perimeter_lap() -> None:
    plan = assert_good(ScanArea(TRIANGLE, view_width_m=10))

    assert plan.perimeter_lap
    assert all(corner in plan.points for corner in TRIANGLE)


def test_narrow_area_is_a_single_strip() -> None:
    plan = assert_good(ScanArea(THIN, view_width_m=10))

    assert plan.strip_count == 1 and plan.spacing_m == 0


def test_scan_starts_at_the_end_nearest_home() -> None:
    plan = plan_scan(ScanArea(RECTANGLE, view_width_m=10))

    assert plan.points[0][0] == pytest.approx(13.5)  # eve yakın şerit


def test_route_keeps_altitude_and_passes_flight_limit_check() -> None:
    route = plan_scan(ScanArea(RECTANGLE, view_width_m=10, altitude_m=12)).to_route("tarama")

    assert route.hold_s == 0
    assert {w.altitude_m for w in route.waypoints} == {12}
    assert check_plan(route, MissionConfig(), SafetyConfig(), 73.0) == []


def test_area_beyond_the_fence_or_ceiling_is_reported() -> None:
    far = tuple((n + 60, e) for n, e in RECTANGLE)
    route = plan_scan(ScanArea(far, view_width_m=10, altitude_m=30)).to_route("tarama")

    problems = check_plan(route, MissionConfig(), SafetyConfig(), 73.0)

    assert any("uzakta" in p for p in problems) and any("irtifa" in p for p in problems)


def test_without_margin_the_outer_strips_sit_half_a_view_from_the_edge() -> None:
    plan = assert_good(ScanArea(RECTANGLE, view_width_m=10, edge_margin_m=0))

    assert plan.strip_count == 5 and plan.points[0][0] == pytest.approx(15)


# --- GPS kaybında kalan alan (Aşama 7) -----------------------------------------------------------


def _segment_distance(
    q: tuple[float, float], a: tuple[float, float], b: tuple[float, float]
) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = (
        0.0
        if length == 0
        else max(0.0, min(1.0, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / length))
    )
    return math.hypot(q[0] - a[0] - t * dx, q[1] - a[1] - t * dy)


def _inside(q: tuple[float, float], corners: tuple[tuple[float, float], ...]) -> bool:
    hit = False
    for (n1, e1), (n2, e2) in zip(corners, corners[1:] + corners[:1], strict=True):
        if (e1 > q[1]) != (e2 > q[1]) and q[0] < n1 + (n2 - n1) * (q[1] - e1) / (e2 - e1):
            hit = not hit
    return hit


@pytest.mark.parametrize("corners", [RECTANGLE, TRIANGLE])
@pytest.mark.parametrize("strip", [1, 2, 4])
def test_flown_strips_and_the_replanned_rest_see_the_whole_area(
    corners: tuple[tuple[float, float], ...], strip: int
) -> None:
    area = ScanArea(corners, view_width_m=10)
    plan = plan_scan(area)
    target = 2 * strip + 1  # bu şeridin ikinci ucuna gidiliyor
    here = plan.points[target - 1]

    rest = plan_remaining(area, plan, target, altitude_m=6, view_width_m=6, start=here)

    assert rest is not None and rest.altitude_m == 6 and rest.spacing_m < plan.spacing_m
    flown = list(plan.points[: target - 1])  # yeniden taranan şerit sayılmaz
    old, new = area.view_width_m / 2 - area.edge_margin_m, 6 / 2 - area.edge_margin_m
    ns, es = [c[0] for c in corners], [c[1] for c in corners]
    for i in range(41):
        for j in range(41):
            q = (min(ns) + (max(ns) - min(ns)) * i / 40, min(es) + (max(es) - min(es)) * j / 40)
            if not _inside(q, corners):
                continue
            seen_before = any(
                _segment_distance(q, a, b) <= old + 1e-6
                for a, b in zip(flown, flown[1:], strict=False)
            )
            seen_after = any(
                _segment_distance(q, a, b) <= new + 1e-6
                for a, b in zip(rest.points, rest.points[1:], strict=False)
            )
            assert seen_before or seen_after, f"görülmeyen nokta {q}"


def test_nothing_is_replanned_during_the_perimeter_lap_or_after_the_strips() -> None:
    area = ScanArea(TRIANGLE, view_width_m=10)
    plan = plan_scan(area)
    assert plan.perimeter_lap

    assert plan_remaining(area, plan, 2 * plan.strip_count, 6, 6, plan.points[-1]) is None


def test_start_point_decides_which_end_is_flown_first() -> None:
    area = ScanArea(RECTANGLE, view_width_m=10)
    from_home = plan_scan(area)
    far_corner = max(RECTANGLE, key=lambda c: math.dist(c, (0.0, 0.0)))

    from_far = plan_scan(area, far_corner)

    assert math.dist(far_corner, from_far.points[0]) < math.dist(far_corner, from_home.points[0])
