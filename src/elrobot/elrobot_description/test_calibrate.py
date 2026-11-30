import importlib.util, math, pathlib
spec = importlib.util.spec_from_file_location("cal", pathlib.Path(__file__).parent / "scripts" / "elrobot_calibrate.py")
cal = importlib.util.module_from_spec(spec); spec.loader.exec_module(cal)

def test_mapping():
    names = list(cal.JOINTS) + ["gripper"]
    homing = {n: 100 for n in names}
    mins = {n: 500 for n in names}; maxes = {n: 3600 for n in names}
    mins["gripper"], maxes["gripper"] = 2040, 3500
    d = cal.to_driver(homing, mins, maxes)
    assert d["joint_1"]["homing_offset"] == 99 and d["joint_1"]["center_tick"] == 2048
    # joint_1's URDF limit (+-1.5509 rad = +-1011 ticks) is tighter than the measured stops
    assert d["joint_1"]["range_max"] == 2048 + math.floor(1.5509 / cal.RAD_PER_TICK) - cal.MARGIN_TICKS
    assert d["gripper"]["range_min"] == 2048 and d["gripper"]["direction"] == 1
    assert d["gripper"]["range_max"] - 2048 <= int(2.2028 / cal.RAD_PER_TICK)
    assert "homing_offset" in cal.yaml_text(d, True) and "homing_offset" not in cal.yaml_text(d, False)

def test_gripper_reversed():
    names = list(cal.JOINTS) + ["gripper"]
    d = cal.to_driver({n: 0 for n in names}, {**{n: 500 for n in names}, "gripper": 700}, {**{n: 3600 for n in names}, "gripper": 2050})
    assert d["gripper"]["direction"] == -1 and d["gripper"]["range_max"] == 2048
