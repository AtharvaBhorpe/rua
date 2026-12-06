from rua_agent.ros_client import slower


def test_the_rest_of_a_path_runs_slower_from_now():
    pts = [(0.0, [0.0], [0.0]), (1.0, [1.0], [1.0]), (2.0, [2.0], [0.0])]
    rest = slower(pts, 0.5, 0.5)   # half way through the first segment, at half the speed
    assert [t for t, _, _ in rest] == [1.0, 3.0]   # what was 0.5 s and 1.5 s ahead now takes twice as long
    assert [q for _, q, _ in rest] == [[1.0], [2.0]] and rest[0][2] == [0.5]
    assert slower(pts, 2.0, 0.5) == []   # nothing left: the motion ends as it was
