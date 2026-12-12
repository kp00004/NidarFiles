"""Map panel flown-path history (GET /api/track): every radio SLAM pose kept,
decimated and capped, and restarted by a new mission START -- display data
only, never anything sent to the drone."""
from __future__ import annotations

from fastapi.testclient import TestClient

from app.config import Settings
from app.flight_track import FlightTrack, run_key_for
from app.main import create_app
from app.radio_telemetry import RadioTelemetryClient

from .fakes import FakeRadioLink, FakeRosBridgeClient
from .test_radio_telemetry import Clock, _feed, slam_pose


def test_skips_points_closer_than_the_spacing():
    t = FlightTrack(min_spacing=0.1)
    assert t.append(0.0, 0.0)
    assert not t.append(0.05, 0.05)  # hovering adds nothing
    assert t.append(0.1, 0.0)
    assert not t.append(float("nan"), 1.0)
    assert t.snapshot()["points"] == [[0.0, 0.0], [0.1, 0.0]]


def test_thins_past_the_cap_but_keeps_start_and_newest():
    t = FlightTrack(min_spacing=0.1, max_points=10)
    for i in range(25):
        t.append(i * 0.5, 0.0)
    pts = t.snapshot()["points"]
    assert len(pts) <= 10
    assert pts[0] == [0.0, 0.0]
    assert pts[-1] == [12.0, 0.0]
    xs = [p[0] for p in pts]
    assert xs == sorted(xs)  # still in flight order


def test_reset_only_for_a_new_run():
    t = FlightTrack()
    t.reset("start:1")
    t.append(1.0, 1.0)
    t.reset("start:1")  # same START seen again: keep the track
    assert len(t.snapshot()["points"]) == 1
    t.reset("start:2")
    assert t.snapshot() == {"run_key": "start:2", "points": [], "min_spacing_m": 0.1}


def test_run_key_matches_the_frontend_rule():
    assert run_key_for("start", 42, True) == "start:42"
    assert run_key_for("start", 42, False) is None  # never acknowledged
    assert run_key_for("abort", 42, True) is None
    assert run_key_for("start", None, True) is None
    # an accepted map reset = a new SLAM frame: a new track; refused = none
    assert run_key_for("reset_map", 42, True, True) == "reset_map:42"
    assert run_key_for("reset_map", 42, True, False) is None
    assert run_key_for("reset_map", 42, False, False) is None


def test_clear_keeps_the_run():
    t = FlightTrack(min_spacing=0.1)
    t.reset("start:1")
    t.append(1.0, 1.0)
    t.clear()
    assert t.snapshot()["run_key"] == "start:1" and t.snapshot()["points"] == []


def test_radio_slam_poses_are_recorded():
    client = RadioTelemetryClient(clock=Clock())
    _feed(client, slam_pose(0, 0, 0), slam_pose(3, 2, 0), slam_pose(50, -20, 9000), slam_pose(120, -20, 0))
    assert client.flight_track()["points"] == [[0.0, 0.0], [0.5, -0.2], [1.2, -0.2]]


def _app(client, radio=None):
    return create_app(client=client, settings=Settings(radio_enabled=False), radio=radio or FakeRadioLink())


def test_api_track_returns_the_whole_flight():
    client = RadioTelemetryClient(clock=Clock())
    _feed(client, slam_pose(0, 0, 0), slam_pose(100, 0, 0), slam_pose(100, 150, 0))
    with TestClient(_app(client)) as http:
        body = http.get("/api/track").json()
    assert body["available"] is True
    assert body["points"] == [[0.0, 0.0], [1.0, 0.0], [1.0, 1.5]]
    assert body["run_key"] is None
    assert body["min_spacing_m"] == 0.1


def test_a_new_start_restarts_the_track_and_abort_does_not():
    client = RadioTelemetryClient(clock=Clock())
    radio = FakeRadioLink()
    _feed(client, slam_pose(0, 0, 0), slam_pose(100, 0, 0))  # e.g. carried on the ground before START
    with TestClient(_app(client, radio)) as http:
        assert http.post("/api/mission/start", json={"mission": _mission_id(http)}).status_code == 200
        body = http.get("/api/track").json()
        assert body == {"available": True, "run_key": "start:1234", "points": [], "min_spacing_m": 0.1}
        _feed(client, slam_pose(0, 0, 0), slam_pose(40, 0, 0))
        assert http.post("/api/command/abort").status_code == 200
        assert http.get("/api/track").json()["points"] == [[0.0, 0.0], [0.4, 0.0]]
    assert radio.sent[-1][0] == "abort"


def test_an_unacknowledged_start_keeps_the_track():
    client = RadioTelemetryClient(clock=Clock())
    radio = FakeRadioLink()
    radio.acked = False
    _feed(client, slam_pose(0, 0, 0), slam_pose(100, 0, 0))
    with TestClient(_app(client, radio)) as http:
        assert http.post("/api/mission/start", json={"mission": _mission_id(http)}).status_code == 504
        assert len(http.get("/api/track").json()["points"]) == 2


def test_api_track_unavailable_without_radio_telemetry():
    with TestClient(_app(FakeRosBridgeClient())) as http:
        assert http.get("/api/track").json() == {
            "available": False, "run_key": None, "points": [], "min_spacing_m": None,
        }


def test_track_is_read_only():
    with TestClient(_app(RadioTelemetryClient(clock=Clock()))) as http:
        assert http.post("/api/track").status_code == 405
        assert http.delete("/api/track").status_code == 405


def _mission_id(http) -> str:
    return http.get("/api/missions").json()[0]["id"]
