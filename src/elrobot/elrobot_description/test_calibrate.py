import importlib.util, pathlib
spec = importlib.util.spec_from_file_location("cal", pathlib.Path(__file__).parent / "scripts" / "elrobot_calibrate.py")
cal = importlib.util.module_from_spec(spec); spec.loader.exec_module(cal)
names = list(cal.JOINTS) + ["gripper"]
T = cal.RAD_PER_TICK


def drv(lo=900, hi=3300, g=(1000, 2400), closed=1000, homing=100):
    return cal.to_driver({n: homing for n in names}, {**{n: lo for n in names}, "gripper": g[0]}, {**{n: hi for n in names}, "gripper": g[1]}, closed)


def test_zero_comes_from_the_midpoint_of_the_stops():
    d = drv()  # stops at 900 and 3300: midpoint 2100, so everything shifts by 52 ticks
    assert d["joint_1"]["homing_offset"] == 152 and d["joint_1"]["center_tick"] == 2048   # symmetric URDF limits
    assert d["joint_1"]["range_max"] == 2048 + int(1.5509 / T) - cal.MARGIN_TICKS         # URDF tighter than the stops
    j5 = d["joint_5"]  # URDF -2.62 .. 3.252 rad: 0 rad is 0.316 rad below the midpoint
    assert abs((cal.CENTER - j5["center_tick"]) * T - 0.316) < 0.002
    assert j5["range_min"] == 848 + cal.MARGIN_TICKS and j5["range_max"] == 3248 - cal.MARGIN_TICKS  # the stops themselves
    assert 0 <= j5["range_min"] < j5["range_max"] <= 4095


def test_gripper_zero_is_the_closed_end_either_way():
    d = drv(closed=1005)["gripper"]
    assert d["direction"] == 1 and d["center_tick"] == d["range_min"] and d["range_max"] - d["range_min"] <= int(2.2028 / T)
    d = drv(closed=2390)["gripper"]
    assert d["direction"] == -1 and d["center_tick"] == d["range_max"]


def test_yaml_and_wrapped_offset():
    d = drv(homing=2040)
    assert abs(d["joint_1"]["homing_offset"]) <= 2047
    assert "homing_offset" in cal.yaml_text(d, True) and "homing_offset" not in cal.yaml_text(d, False)
    assert "direction: -1, center_tick: 2048" in cal.yaml_text(d, False)
