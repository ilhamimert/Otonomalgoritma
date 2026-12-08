"""GPS'siz uçuş ölçümü: mesajlar örneğe dönüşür, sapma doğru hesaplanır, özet açılışı saymaz."""

from __future__ import annotations

import akis_olc as ao
import pytest

LAT, LON = -35.363261, 149.165230


def test_messages_fill_one_sample_and_error_is_the_horizontal_distance() -> None:
    recorder = ao.Recorder()
    recorder.update("GLOBAL_POSITION_INT", {"lat": round(LAT * 1e7), "lon": round(LON * 1e7),
                                            "relative_alt": 10_500})  # fmt: skip
    recorder.update("SIMSTATE", {"lat": round((LAT + 0.0001) * 1e7), "lng": round(LON * 1e7)})
    recorder.update("GPS_RAW_INT", {"fix_type": 3})
    recorder.update("OPTICAL_FLOW", {"quality": 200})
    recorder.update("DISTANCE_SENSOR", {"current_distance": 845})
    recorder.update("EKF_STATUS_REPORT", {"flags": 831})

    sample = recorder.sample(2.5)

    assert (sample.time_s, sample.altitude_m, sample.range_m) == (2.5, 10.5, 8.45)
    assert (sample.gps_fix, sample.flow_quality, sample.ekf_flags) == (3, 200, 831)
    assert sample.error_m == pytest.approx(11.12, abs=0.05)  # 0,0001 derece enlem
    assert sample.row()["error_m"] == sample.error_m


def test_error_is_unknown_until_both_positions_arrive() -> None:
    assert ao.Sample(0.0, est_lat=LAT, est_lon=LON).error_m is None


def sample(time_s: float, fix: int, error_deg: float) -> ao.Sample:
    return ao.Sample(time_s, LAT + error_deg, LON, 10.0, LAT, LON, fix)


def test_summary_separates_gps_and_no_gps_and_ignores_start_up() -> None:
    samples = [
        ao.Sample(0.0, 0.0, 0.0, 0.0, LAT, LON, 0),  # açılış: tahmin 0,0
        sample(1.0, 3, 0.0),
        sample(2.0, 3, 0.00001),
        sample(3.0, 0, 0.00002),
        sample(13.0, 1, 0.00005),
    ]

    summary = ao.summarize(samples)

    assert summary["gpsli_en_buyuk_m"] == pytest.approx(1.11, abs=0.01)
    assert summary["gpssiz_sure_s"] == 10.0
    assert summary["gpssiz_en_buyuk_m"] == pytest.approx(5.56, abs=0.01)
    assert summary["gpssiz_son_m"] == summary["gpssiz_en_buyuk_m"]


def test_only_the_local_simulator_is_accepted() -> None:
    assert ao.main(["--adres", "tcp:10.0.0.2:5762", "--saniye", "1"]) == 2
    assert ao.main(["--saniye", "0"]) == 2
