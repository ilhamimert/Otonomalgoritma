"""Gazebo sahnesi ve puanlama: hedefler doğru yere konuyor, doğru yerde aranıyor."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import gazebo_sahne as scene
import pytest
import sanal_kamera as cam
import tespit_puanla as judge

PERSON = scene.Target("insan", "person", "person_standing", 20.0, -5.0, 0.0)


def test_target_file_is_valid_and_world_places_models_east_north() -> None:
    targets = scene.load_targets(scene.TARGETS)
    root = ET.fromstring(scene.world_sdf(scene.Area(), Path("z.png"), targets, "z.png"))

    includes = {i.findtext("name"): i.findtext("pose") for i in root.iter("include")}

    assert "fotodaki_araba" not in includes  # fotoğraftaki nesneye model eklenmez
    assert includes["insan1"] is not None
    assert includes["insan1"].split()[:2] == ["0.0", "48.0"]  # x = doğu, y = kuzey


def test_camera_sees_the_assumed_ground_width() -> None:
    assert scene.horizontal_fov() == pytest.approx(0.927295, abs=1e-5)


def test_target_below_the_camera_projects_to_the_centre() -> None:
    pose = cam.Pose(0.0, 20.0, -5.0, 10.0, 137.0)

    assert judge.project(PERSON, pose) == pytest.approx((320.0, 240.0))


def test_target_ahead_is_up_and_height_moves_it_outwards() -> None:
    pose = cam.Pose(0.0, 18.0, -5.0, 10.0, 0.0)

    u, v = judge.project(PERSON, pose)

    assert u == pytest.approx(320.0)
    assert v == pytest.approx(240.0 - 2.0 / (9.1 / 640), abs=0.01)


def test_score_counts_hits_and_unmatched_tracks() -> None:
    pose = cam.Pose(0.0, 20.0, -5.0, 10.0, 0.0)
    far = cam.Pose(0.1, 80.0, 40.0, 10.0, 0.0)
    box = {"x": 305, "y": 225, "w": 30, "h": 30}
    messages = [
        {
            "type": "detections",
            "frame": {"id": 1},
            "objects": [
                {"track_id": 7, "class": "person", "bbox": box},
                {"track_id": 8, "class": "bird", "bbox": box},
            ],
        },
        {
            "type": "detections",
            "frame": {"id": 2},
            "objects": [
                {"track_id": 9, "class": "person", "bbox": box},
            ],
        },
    ]

    result = judge.score([PERSON], [pose, far], messages, first_frame_id=1)

    assert (result.seen_frames["insan"], result.found_frames["insan"]) == (1, 1)
    assert result.true_tracks == {7}
    assert result.other_tracks == {8: "bird", 9: "person"}


def test_wsl_path() -> None:
    assert scene.wsl_path(Path("C:/a/b c.csv")) == "/mnt/c/a/b c.csv"
