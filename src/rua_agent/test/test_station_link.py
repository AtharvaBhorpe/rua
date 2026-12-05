"""Reading NormaCore Station's servo state. The entry is built with Station's own generated message classes."""
from rua_agent import station_link as sl


def test_decode_gives_each_bus_its_servo_dumps():
    st = sl.st3215
    dump = bytes(range(0x47))
    entry = st.InferenceState(buses=[st.InferenceState_BusState(
        bus=st.ST3215Bus(serial_number="5B91029197"),
        motors=[st.InferenceState_MotorState(id=1, state=dump), st.InferenceState_MotorState(id=2, state=b"")])]).encode()
    assert sl.decode(bytes(entry)) == {"5B91029197": {1: dump}}
