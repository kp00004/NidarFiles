from nidar_autonomy.map_reset_logic import DONE, TIMEOUT, WAITING, MapResetWait


def test_nothing_pending():
    w = MapResetWait()
    assert not w.active
    assert w.poll(0.0, 100.0, False, None, None) is None


def test_done_after_flag_gone_new_map_tf_and_settle():
    w = MapResetWait(settle_s=1.0)
    w.begin(0.0, payload="start")
    assert w.poll(0.5, 100.5, True, 99.0, 99.0) == WAITING  # old Cartographer still up
    assert w.poll(1.0, 101.0, False, 100.8, 100.9) == WAITING  # stamps from BEFORE the stop
    assert w.poll(3.0, 103.0, False, 102.5, None) == WAITING  # map, no TF yet
    assert w.poll(3.2, 103.2, False, 102.5, 103.1) == WAITING  # both: settling
    assert w.poll(4.3, 104.3, False, 103.5, 104.2) == DONE
    assert w.finish() == "start"
    assert not w.active


def test_old_map_after_flag_seen_is_not_taken_as_new():
    w = MapResetWait(settle_s=0.0)
    w.begin(0.0)
    assert w.poll(0.3, 100.3, False, 100.29, 100.29) == WAITING  # stamped before stop time
    assert w.poll(2.0, 102.0, False, 101.0, 101.5) == DONE


def test_timeout_when_no_loop_consumes_the_flag():
    w = MapResetWait(stop_timeout_s=5.0)
    w.begin(0.0, payload="start")
    assert w.poll(4.9, 104.9, True, None, None) == WAITING
    assert w.poll(5.1, 105.1, True, None, None) == TIMEOUT
    assert "restart" in w.why
    assert w.finish() == "start"


def test_timeout_when_no_new_map_after_restart():
    w = MapResetWait(restart_timeout_s=10.0)
    w.begin(0.0)
    assert w.poll(1.0, 101.0, False, None, None) == WAITING
    assert w.poll(11.5, 111.5, False, 100.0, None) == TIMEOUT
    assert "no new map" in w.why


def test_begin_replaces_and_cancel_clears():
    w = MapResetWait()
    w.begin(0.0, payload="a")
    w.begin(1.0, payload="b")
    assert w.payload == "b"
    assert w.cancel() == "b"
    assert not w.active
