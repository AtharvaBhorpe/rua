"""Reading NormaCore Station's servo state. The entry is built with Station's own generated message classes."""
from rua_agent import station_link as sl


def test_decode_gives_each_bus_its_servo_dumps():
    st = sl.st3215
    dump = bytes(range(0x47))
    entry = st.InferenceState(buses=[st.InferenceState_BusState(
        bus=st.ST3215Bus(serial_number="5B91029197"),
        motors=[st.InferenceState_MotorState(id=1, state=dump), st.InferenceState_MotorState(id=2, state=b"")])]).encode()
    assert sl.decode(bytes(entry)) == {"5B91029197": {1: dump}}


def test_decode_tells_how_long_each_servo_has_gone_unread():
    st = sl.st3215
    dump = bytes(range(0x47))
    m = lambda i, s: st.InferenceState_MotorState(id=i, state=dump, monotonic_stamp_ns=s)   # noqa: E731
    entry = st.InferenceState(buses=[st.InferenceState_BusState(bus=st.ST3215Bus(serial_number="5B8E113741"), monotonic_stamp_ns=20_000_000_000,
                                                                 motors=[m(1, 10_000_000_000), m(4, 19_980_000_000)])]).encode()
    lags = {}
    sl.decode(bytes(entry), lags)
    assert lags[("5B8E113741", 1)] == 10.0 and abs(lags[("5B8E113741", 4)] - 0.02) < 1e-9
    link = sl.StationLink()
    link._lags = lags
    assert link.lag("5B8E113741", [1, 4]) == 10.0 and link.lag("5B8E113741", [4]) < 0.05 and link.lag("other", [1]) == 0.0
