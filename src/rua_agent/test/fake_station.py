"""A stand-in for station_link.StationLink in tests: servos that hold a step, and a record of every write."""


class FakeLink:
    def __init__(self, buses):   # {bus serial: {servo id: step}}
        self.steps = {s: dict(m) for s, m in buses.items()}
        self.speeds = {}         # (serial, servo) -> raw speed register
        self.calls = []          # ("write", serial, servo, register, value) | ("sync", serial, register, {servo: value})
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
        d[56:58] = step.to_bytes(2, "little")
        d[58:60] = self.speeds.get((serial, servo), 0).to_bytes(2, "little")
        return bytes(d)

    def latest(self):
        return {s: {i: self._dump(s, i, t) for i, t in m.items()} for s, m in self.steps.items()}, self.stamp

    def write(self, serial, servo, register, value):
        self.calls.append(("write", serial, servo, register, value))

    def sync_write(self, serial, register, values):
        self.calls.append(("sync", serial, register, dict(values)))
