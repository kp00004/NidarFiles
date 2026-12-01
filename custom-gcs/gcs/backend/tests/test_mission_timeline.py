"""Timeline panel (GET /api/mission/timeline): phase changes, what the
mission is doing and why, from the radio telemetry that already arrives --
display data only, never anything sent to the drone."""
from __future__ import annotations

import pytest
from fastapi.testclient import TestClient

from app.config import Settings
from app.main import create_app
from app.mission_timeline import MissionTimeline, classify_detail
from app.radio_telemetry import RadioTelemetryClient

from .fakes import FakeRadioLink, FakeRosBridgeClient
from .test_radio_telemetry import JETSON, Clock, _feed, fcu_heartbeat, jetson_heartbeat, named

# radio_protocol.MISSION_STATE_NAMES codes
PREFLIGHT, ARMING, TAKING_OFF, LANDING, COMPLETE, FAILED, EXPLORING, RETURNING = 1, 3, 4, 6, 7, 9, 12, 13
SIM = 4  # main_mission_sim


def detail(text):
    return JETSON, JETSON.statustext_encode(6, text.encode(), 0, 0)


def _levels(snap):
    return [(e["level"], e["text"]) for e in snap["events"]]


class TestClassify:
    def test_goal_lines_become_one_rolling_plain_english_event(self):
        info = classify_detail("exploring: goal (4.8, 14.1), 4.9 m, 14 frontier(s), via grid")
        assert info["key"] == "goal" and info["level"] == "info"
        assert info["doing"] == "Flying to goal (4.8, 14.1) -- 4.9 m away, 14 frontiers left (via grid)"

    def test_turn_back_keeps_the_reason(self):
        info = classify_detail("time to turn back: 310 s of flight left, ~140 s home -- returning to the entry")
        assert info["level"] == "turn"
        assert info["turn_reason"] == "time to turn back: 310 s of flight left, ~140 s home"

    @pytest.mark.parametrize("text, source", [
        ("map complete -- home through the 1 m arena grid (drift-corrected)", "arena grid"),
        ("home through the arena grid is stuck -- the map's way home for a while", "map"),
        ("no path on the map -- home along the map + the flown track", "map + flown track"),
        ("no path on the map -- flying the flown track back to the entry", "flown track"),
    ])
    def test_way_home_source(self, text, source):
        assert classify_detail(text)["return_source"] == source

    @pytest.mark.parametrize("text, level", [
        ("SLAM pose/map lost -- holding position", "failsafe"),
        ("FCU switched to LAND (failsafe?) -- following it", "failsafe"),
        ("no path back to the entry -- landing where it is", "failsafe"),
        ("return blocked at (3.0, 4.0) -- another route via the map, 12.0 m", "warn"),
        ("no progress -- trying another way", "warn"),
        ("return over its expected time (240 s) -- still flying to the entry", "warn"),
        ("back at the entry (map complete) -- landing", "good"),
        ("requesting GUIDED", "info"),
    ])
    def test_levels(self, text, level):
        assert classify_detail(text)["level"] == level

    def test_idle_line_is_not_an_event(self):
        assert classify_detail("waiting for START") is None

    def test_explore_mode_from_the_entry_line(self):
        info = classify_detail("at 0.98 m -- entry recorded, exploring (grid mode)")
        assert info["explore_mode"] == "grid"


class TestTimeline:
    def _run(self):
        tl = MissionTimeline(wall=lambda: 1_700_000_000.0)
        tl.on_state(0.0, "idle", "main_mission_sim")
        tl.reset(10.0, "start:1")
        tl.on_state(10.5, "preflight")
        tl.on_state(11.0, "arming")
        tl.on_fcu(11.0, False, "GUIDED")
        tl.on_fcu(12.0, True, "GUIDED")
        tl.on_state(12.0, "taking_off")
        tl.on_state(20.0, "exploring")
        tl.on_detail(20.0, "at 0.98 m -- entry recorded, exploring (grid mode)")
        return tl

    def test_phases_and_events_in_order(self):
        tl = self._run()
        snap = tl.snapshot(25.0)
        assert snap["active"] and snap["run_key"] == "start:1"
        assert [p["phase"] for p in snap["phases"]] == ["preflight", "takeoff", "explore"]
        assert snap["phases"][1] == {"phase": "takeoff", "start_s": 2.0, "end_s": 10.0}
        assert snap["phases"][-1]["end_s"] is None
        assert snap["elapsed_s"] == 15.0 and snap["budget_s"] == 900.0
        assert snap["explore_mode"] == "grid"
        assert snap["events"][0]["text"] == "START sent -- mission run begins"
        assert ("info", "Motors armed") in _levels(snap)
        assert snap["doing"] == "Starting to explore (grid mode)"

    def test_goal_lines_merge_into_one_event(self):
        tl = self._run()
        for i in range(5):
            tl.on_detail(30.0 + i, f"exploring: goal ({i}.0, 1.0), 2.0 m, {9 - i} frontier(s)")
        snap = tl.snapshot(40.0)
        goals = [e for e in snap["events"] if e["text"].startswith("Exploring: goal")]
        assert len(goals) == 1
        assert goals[0]["count"] == 5 and goals[0]["t_s"] == 20.0 and goals[0]["last_t_s"] == 24.0
        assert "(4.0, 1.0)" in goals[0]["text"]
        assert snap["doing"].startswith("Flying to goal (4.0, 1.0)")

    def test_turn_back_return_and_end(self):
        tl = self._run()
        tl.on_value(30.0, "turnback_at_s", 610.0)
        assert tl.snapshot(31.0)["turnback_at_s"] == 610.0
        tl.on_detail(600.0, "time to turn back: 300 s of flight left, ~100 s home -- returning to the entry")
        tl.on_state(600.5, "returning")
        tl.on_detail(601.0, "time to turn back -- home through the 1 m arena grid (drift-corrected)")
        snap = tl.snapshot(602.0)
        assert snap["turned_back_at_s"] == 590.0
        assert snap["turn_reason"].startswith("time to turn back: 300 s")
        assert snap["return_source"] == "arena grid"
        assert snap["turnback_at_s"] is None  # not exploring any more
        tl.on_state(700.0, "landing")
        tl.on_state(710.0, "complete")
        tl.on_fcu(711.0, False, "LAND")
        tl.on_state(712.0, "idle")  # after the end: no new events
        snap = tl.snapshot(800.0)
        assert not snap["active"] and snap["elapsed_s"] == 700.0
        assert [p["phase"] for p in snap["phases"]] == ["preflight", "takeoff", "explore", "return", "land"]
        assert snap["phases"][-1]["end_s"] == 700.0
        assert ("good", "Phase: Mission complete") in _levels(snap)
        assert ("good", "Disarmed (on the ground)") in _levels(snap)
        assert snap["events"][-1]["text"] == "Disarmed (on the ground)"
        assert snap["doing"] == "Mission complete"

    def test_mission_clock_replaces_the_backend_clock(self):
        tl = self._run()  # backend: exploring at t=10
        # the sim runs slower than real time: the mission says 6 s, not 15
        tl.on_value(25.0, "mission_elapsed_s", 6.0)
        snap = tl.snapshot(25.0)
        assert snap["mission_clock"] and snap["elapsed_s"] == 6.0
        assert snap["phases"][-1]["start_s"] == 1.0  # shifted by -9 s
        assert tl.snapshot(26.0)["elapsed_s"] == 7.0  # extrapolated between packets

    def test_joining_a_run_in_progress(self):
        tl = MissionTimeline()
        tl.on_state(100.0, "exploring", "main_mission_sim")
        tl.on_value(100.0, "mission_elapsed_s", 300.0)
        snap = tl.snapshot(101.0)
        assert snap["joined_mid_run"] and snap["elapsed_s"] == 301.0
        assert snap["phases"] == [{"phase": "explore", "start_s": 300.0, "end_s": None}]

    def test_a_new_start_clears_the_old_run_but_the_same_start_does_not(self):
        tl = self._run()
        tl.reset(30.0, "start:1")
        assert len(tl.snapshot(30.0)["events"]) > 3
        tl.reset(40.0, "start:2")
        assert [e["text"] for e in tl.snapshot(40.0)["events"]] == ["START sent -- mission run begins"]

    def test_a_run_started_elsewhere_starts_a_new_timeline(self):
        tl = self._run()
        tl.on_state(100.0, "failed")
        tl.on_state(200.0, "preflight")  # nobody pressed START here (e.g. a second GCS)
        snap = tl.snapshot(201.0)
        assert snap["active"] and snap["run_key"] is None and not snap["joined_mid_run"]
        assert snap["phases"] == [{"phase": "preflight", "start_s": 0.0, "end_s": None}]

    def test_event_log_is_capped(self):
        tl = MissionTimeline(max_events=5)
        tl.reset(0.0, "start:1")
        for i in range(20):
            tl.on_detail(float(i), f"requesting thing {i}")
        events = tl.snapshot(30.0)["events"]
        assert len(events) == 5 and events[-1]["text"] == "Requesting thing 19"


class TestOverTheRadio:
    def test_heartbeat_detail_values_and_fcu_feed_the_timeline(self):
        clock = Clock()
        client = RadioTelemetryClient(clock=clock)
        client.reset_timeline("start:7")
        _feed(client, jetson_heartbeat(PREFLIGHT, SIM), fcu_heartbeat(armed=False, guided=True, mode=4))
        clock.t += 2
        _feed(client, jetson_heartbeat(TAKING_OFF, SIM), fcu_heartbeat(armed=True, guided=True, mode=4))
        clock.t += 5
        _feed(client, jetson_heartbeat(EXPLORING, SIM),
              detail("exploring: goal (1.0, 2.0), 3.0 m, 4 frontier(s)"),
              named("mm_elap", 6.5), named("mm_turn", 612.0))
        snap = client.mission_timeline()
        assert snap["mission"] == "main_mission_sim" and snap["state"] == "exploring"
        assert [p["phase"] for p in snap["phases"]] == ["preflight", "takeoff", "explore"]
        assert snap["elapsed_s"] == 6.5 and snap["turnback_at_s"] == 612.0
        assert snap["doing"].startswith("Flying to goal (1.0, 2.0)")
        assert ("info", "Motors armed") in _levels(snap)


def _app(client, radio=None):
    return create_app(client=client, settings=Settings(radio_enabled=False), radio=radio or FakeRadioLink())


def _mission_id(http) -> str:
    return http.get("/api/missions").json()[0]["id"]


class TestApi:
    def test_timeline_route_and_start_resets_it(self):
        client = RadioTelemetryClient(clock=Clock())
        with TestClient(_app(client)) as http:
            body = http.get("/api/mission/timeline").json()
            assert body["available"] is True and body["events"] == [] and body["elapsed_s"] is None
            assert http.post("/api/mission/start", json={"mission": _mission_id(http)}).status_code == 200
            body = http.get("/api/mission/timeline").json()
            assert body["run_key"] == "start:1234" and body["active"] is True
            assert body["events"][0]["text"] == "START sent -- mission run begins"

    def test_a_refused_start_keeps_the_running_timeline(self):
        client = RadioTelemetryClient(clock=Clock())
        radio = FakeRadioLink()
        radio.result = 1  # rejected (e.g. mission busy)
        radio.reason = "MISSION_BUSY"
        _feed(client, jetson_heartbeat(EXPLORING, SIM))
        with TestClient(_app(client, radio)) as http:
            assert http.post("/api/mission/start", json={"mission": _mission_id(http)}).status_code == 409
            body = http.get("/api/mission/timeline").json()
            assert body["joined_mid_run"] is True and body["run_key"] is None

    def test_unavailable_without_radio_telemetry_and_read_only(self):
        with TestClient(_app(FakeRosBridgeClient())) as http:
            body = http.get("/api/mission/timeline").json()
            assert body["available"] is False and body["events"] == []
            assert http.post("/api/mission/timeline").status_code == 405


class TestExploreModeChoice:
    """Mission Control's Grid / Frontier dropdown: POST /api/mission/start
    explore_mode -> radio START param5 (None = the Jetson's default)."""

    def _mission(self, http, wanted):
        return next(m["id"] for m in http.get("/api/missions").json() if m["id"] == wanted)

    def test_explore_mode_goes_to_the_radio_and_into_the_timeline(self):
        client = RadioTelemetryClient(clock=Clock())
        radio = FakeRadioLink()
        with TestClient(_app(client, radio)) as http:
            mid = self._mission(http, "main_mission_sim")
            res = http.post("/api/mission/start", json={"mission": mid, "explore_mode": "grid"})
            assert res.status_code == 200 and res.json()["explore_mode"] == "grid"
            assert radio.explore_modes == ["grid"]
            body = http.get("/api/mission/timeline").json()
            assert body["explore_mode"] == "grid"
            assert body["events"][0]["text"] == "START sent -- mission run begins (explore: grid)"

    def test_no_explore_mode_is_the_jetsons_default(self):
        radio = FakeRadioLink()
        with TestClient(_app(RadioTelemetryClient(clock=Clock()), radio)) as http:
            mid = self._mission(http, "main_mission_sim")
            res = http.post("/api/mission/start", json={"mission": mid})
            assert res.status_code == 200 and res.json()["explore_mode"] is None
            assert radio.explore_modes == [None]

    def test_bad_mode_and_non_exploring_mission_are_refused_before_the_radio(self):
        radio = FakeRadioLink()
        with TestClient(_app(RadioTelemetryClient(clock=Clock()), radio)) as http:
            sim = self._mission(http, "main_mission_sim")
            assert http.post("/api/mission/start", json={"mission": sim, "explore_mode": "spiral"}).status_code == 422
            hover = self._mission(http, "hover")
            res = http.post("/api/mission/start", json={"mission": hover, "explore_mode": "grid"})
            assert res.status_code == 400 and "main mission" in res.json()["detail"]
        assert radio.sent == []

    def test_jetson_default_from_its_idle_line(self):
        client = RadioTelemetryClient(clock=Clock())
        _feed(client, jetson_heartbeat(0, SIM), detail("waiting for START (default explore: grid)"))
        snap = client.mission_timeline()
        assert snap["jetson_explore_default"] == "grid" and snap["events"] == []



class TestEkfSource:
    """Optional EKF-SLAM mode: the Jetson's idle line names the EKF source."""

    def test_ekf_source_from_the_idle_line(self):
        client = RadioTelemetryClient(clock=Clock())
        text = b"waiting for START (default explore: grid, ekf: slam)"  # > 50: two STATUSTEXT chunks
        _feed(client, jetson_heartbeat(0, SIM),
              (JETSON, JETSON.statustext_encode(6, text[:50], 7, 0)),
              (JETSON, JETSON.statustext_encode(6, text[50:], 7, 1)))
        snap = client.mission_timeline()
        assert snap["ekf_source"] == "slam" and snap["jetson_explore_default"] == "grid"

    def test_older_jetson_line_leaves_it_unknown(self):
        client = RadioTelemetryClient(clock=Clock())
        _feed(client, jetson_heartbeat(0, SIM), detail("waiting for START (default explore: grid)"))
        assert client.mission_timeline()["ekf_source"] is None
