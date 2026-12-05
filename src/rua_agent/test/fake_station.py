"""A stand-in for station_link.StationLink in tests: servos that hold a step, and a record of every write."""


class FakeLink:
    def __init__(self, buses, offsets=None):   # {bus serial: {servo id: step}}, {(serial, servo): stored homing offset}
        self.steps = {s: dict(m) for s, m in buses.items()}
        self.offsets = dict(offsets or {})
        self.raw_offsets = {}    # (serial, servo) -> the offset register as stored, when it is not this fake's own encoding
        self.shift_on_offset = {}  # (serial, servo) -> steps the reading moves when the offset register is written (a different offset)
        self.goals = {}          # (serial, servo) -> the goal position register, as the writes left it
        self.torque = {}         # (serial, servo) -> the torque register, as the writes left it
        self.fail = set()        # bus serials whose writes raise, as a lost connection does
        self.speeds = {}         # (serial, servo) -> raw speed register
        self.calls = []          # ("write", serial, servo, register, value) | ("sync", serial, register, {servo: value})
        self.lags = {}           # (serial, servo) -> how much older that servo's newest reading is than the message (s)
        self.stamp = self.now = 100.0

    def clock(self):
        return self.now

    def set_step(self, serial, servo, step):
        self.steps[serial][servo] = step

    def set_speed(self, serial, servo, raw):
        self.speeds[serial, servo] = raw

    def set_age(self, seconds):
        self.now = self.stamp + seconds

    def _dump(self, serial, servo, step):
        d = bytearray(0x47)
        h = self.offsets.get((serial, servo), 0)
        d[31:33] = self.raw_offsets.get((serial, servo), abs(h) | (0x800 if h < 0 else 0)).to_bytes(2, "little")
        d[40] = self.torque.get((serial, servo), 0)
        d[42:44] = self.goals.get((serial, servo), 0).to_bytes(2, "little")
        d[56:58] = step.to_bytes(2, "little")
        d[58:60] = self.speeds.get((serial, servo), 0).to_bytes(2, "little")
        return bytes(d)

    def lag(self, serial, ids):
        return max([self.lags.get((serial, i), 0.0) for i in ids], default=0.0)

    def latest(self):
        return {s: {i: self._dump(s, i, t) for i, t in m.items()} for s, m in self.steps.items()}, self.stamp

    def _sent(self, serial, register, values):
        if serial in self.fail:
            raise ConnectionError("not connected to Station")
        if register == 41:
            self.goals.update({(serial, i): int.from_bytes(v[1:3], "little") for i, v in values.items()})
        if register == 40:
            self.torque.update({(serial, i): v[0] for i, v in values.items()})
        if register == 31:   # a new offset: the servo reports its position on the new scale
            for i in values:
                self.steps[serial][i] += self.shift_on_offset.pop((serial, i), 0)
                self.raw_offsets.pop((serial, i), None)
        self.stamp = self.now = self.now + 0.001   # Station's next reading comes after the write

    def write(self, serial, servo, register, value):
        self._sent(serial, register, {servo: value})
        self.calls.append(("write", serial, servo, register, value))

    def sync_write(self, serial, register, values):
        self._sent(serial, register, values)
        self.calls.append(("sync", serial, register, dict(values)))
