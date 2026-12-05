"""The gate (gate.py), offline: a fake harness behind the real rpc server, two teammates and an admin over TCP."""

import socket
import time

import numpy as np
import pytest

from rua_agent import gate, rpc
from rua_agent.rpc import HarnessError


class FakeHarness:
    def __init__(self):
        self.stops, self.moves = 0, 0

    def observe(self):
        return {"tcp": {"pos": [0, 0, 0]}}

    def stop(self):
        self.stops += 1
        return "stopped"

    def execute(self, plan):
        self.moves += 1
        return {"ok": True}

    def preview(self, plan_id, path=None):
        f = self.dir / "plan_1.png"
        f.write_bytes(b"png")
        return str(f)

    def calibrate_scene(self):
        return "calibrated"


def _port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_leases_turns_and_admin_limits():
    t = [0.0]
    L = gate.Leases(300, clock=lambda: t[0])
    assert L.take("ann")["left_s"] == 300
    with pytest.raises(HarnessError, match="busy: held by ann"):
        L.take("bob")
    L.extend(-200)                    # an admin shortens ann's turn
    t[0] = 101
    assert L.expired() == "ann" and L.holder is None
    with pytest.raises(HarnessError, match="your turn ended"):
        L.take("ann")                 # ann waits one limit, so bob gets his turn
    L.take("bob")
    L.extend(60)
    assert L.status() == {"holder": "bob", "left_s": 360, "limit_s": 300}


def test_gate_over_tcp(monkeypatch, tmp_path):
    monkeypatch.setenv("RUA_AUTHKEY", "test-key")
    monkeypatch.setenv("RUA_WORKDIR", str(tmp_path))
    h, server = FakeHarness(), ("127.0.0.1", _port())
    h.dir = tmp_path / "server"
    h.dir.mkdir()
    rpc.serve(h, server)
    users = {"ann": {"token": "a" * 16, "role": "member"}, "bob": {"token": "b" * 16, "role": "member"}, "boss": {"token": "c" * 16, "role": "admin"}}
    g = gate.Gate(users, limit_s=1.0, upstream=server)
    port = g.serve(("127.0.0.1", _port())).address[1]
    monkeypatch.setenv("RUA_HOST", f"127.0.0.1:{port}")

    def client(name, token=None):
        monkeypatch.setenv("RUA_TOKEN", f"{name}:{token or users[name]['token']}")
        return rpc.Remote()

    with pytest.raises(HarnessError, match="refused"):
        client("ann", "x" * 16)
    ann, bob, boss = client("ann"), client("bob"), client("boss")
    assert bob.observe()["tcp"]                       # looking and stopping need no lease
    with pytest.raises(HarnessError, match="do not hold"):
        bob.execute({})
    ann.call("gate.take")
    assert ann.execute({"q": np.arange(3.0)}) == {"ok": True}     # numpy crosses; arbitrary classes do not
    with pytest.raises(HarnessError, match="cannot cross"):
        ann.execute(FakeHarness())
    monkeypatch.setenv("RUA_WORKDIR", str(tmp_path / "teammate"))
    assert open(ann.preview(1), "rb").read() == b"png"           # the picture comes back as a file on the teammate's side
    with pytest.raises(HarnessError, match="path="):
        ann.preview(1, path="/etc/x")
    with pytest.raises(HarnessError, match="busy: held by ann"):
        bob.call("gate.take")
    with pytest.raises(HarnessError, match="admins"):
        bob.call("gate.extend", 60)
    with pytest.raises(HarnessError, match="an admin only"):
        ann.calibrate_scene()
    assert boss.call("gate.extend", 1)["left_s"] >= 1
    stops = h.stops
    time.sleep(2.5)                                   # 1 s + 1 s extension, then the gate stops the arm
    assert h.stops == stops + 1
    with pytest.raises(HarnessError, match="do not hold"):
        ann.execute({})
    bob.call("gate.take")
    boss.call("gate.revoke")
    assert h.stops == stops + 2 and boss.call("gate.status")["holder"] is None
