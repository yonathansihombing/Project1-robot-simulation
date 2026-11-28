from project1_sim.core.led_logic import FAILSAFE, HOLD, OFF, ON, LedLogic, LedParams


def feed(l, t, blue, ok=True):
    l.on_detection(t, blue, ok)
    return l.evaluate(t)


def test_off_until_blue_then_on():
    l = LedLogic(LedParams(off_delay=1.0, input_timeout=1.0))
    assert l.evaluate(0.0) == (False, FAILSAFE)         # belum ada data -> aman
    assert feed(l, 0.1, False) == (False, OFF)
    assert feed(l, 0.2, True) == (True, ON)


def test_off_after_tolerance():
    l = LedLogic(LedParams(off_delay=1.0))
    feed(l, 0.0, True)
    assert feed(l, 0.5, False) == (True, HOLD)          # masih dalam toleransi
    assert feed(l, 0.99, False)[0] is True
    assert feed(l, 1.2, False) == (False, OFF)          # toleransi habis


def test_green_only_never_lights_led():
    l = LedLogic()
    for k in range(50):
        led, st = feed(l, 0.1 * k, False)               # hanya hijau => blue_confirmed False
        assert led is False and st == OFF


def test_camera_failure_forces_off_and_recovers():
    l = LedLogic(LedParams(off_delay=5.0))
    feed(l, 0.0, True)
    assert feed(l, 0.1, True, ok=False) == (False, FAILSAFE)    # deteksi gagal -> LED mati walau toleransi panjang
    assert feed(l, 0.2, True) == (True, ON)


def test_stale_detection_stream_forces_off():
    l = LedLogic(LedParams(off_delay=5.0, input_timeout=1.0))
    feed(l, 0.0, True)
    assert l.evaluate(0.5)[0] is True
    assert l.evaluate(2.0) == (False, FAILSAFE)                 # tidak ada pesan deteksi -> kondisi aman
