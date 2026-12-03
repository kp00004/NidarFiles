"""Mission watchdog: LAND only when a flying mission goes silent in GUIDED."""
from nidar_autonomy.mission_watchdog_logic import MissionWatchdog

MAIN = "/main_mission/status"
HOVER = "/flight_test/status"


def test_silent_flying_mission_in_guided_lands():
    dog = MissionWatchdog(stale_s=2.5)
    dog.status(0.0, MAIN, "exploring")
    assert not dog.check(2.0, True, "GUIDED")
    assert dog.check(3.0, True, "GUIDED")
    assert MAIN in dog.reason


def test_a_live_mission_is_left_alone():
    dog = MissionWatchdog(stale_s=2.5)
    for t in range(20):
        dog.status(t * 0.5, MAIN, "exploring")
        assert not dog.check(t * 0.5 + 0.1, True, "GUIDED")


def test_idle_or_finished_missions_never_trigger():
    dog = MissionWatchdog(stale_s=2.5)
    dog.status(0.0, HOVER, "idle")
    dog.status(0.0, MAIN, "complete")
    assert not dog.check(100.0, True, "GUIDED")


def test_nothing_on_the_ground_or_outside_guided():
    dog = MissionWatchdog(stale_s=2.5)
    dog.status(0.0, MAIN, "returning")
    assert not dog.check(10.0, False, "GUIDED")
    assert not dog.check(10.0, True, "LAND")  # already landing
    assert not dog.check(10.0, True, "STABILIZE")  # a pilot has it
    assert not dog.check(10.0, None, None)  # FCU unknown


def test_land_is_repeated_but_not_every_tick():
    dog = MissionWatchdog(stale_s=2.5, retry_s=2.0)
    dog.status(0.0, MAIN, "exploring")
    assert dog.check(3.0, True, "GUIDED")
    assert not dog.check(3.5, True, "GUIDED")
    assert dog.check(5.1, True, "GUIDED")


def test_a_mission_that_comes_back_clears_it():
    dog = MissionWatchdog(stale_s=2.5)
    dog.status(0.0, MAIN, "exploring")
    assert dog.check(3.0, True, "GUIDED")
    dog.status(3.2, MAIN, "exploring")
    assert not dog.check(3.6, True, "GUIDED")
