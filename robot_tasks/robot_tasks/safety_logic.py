"""When may the arm move, and how fast. No ROS in here, time comes in as an argument [s]."""

OK, PAUSED, ESTOP = 'OK', 'PAUSED', 'ESTOP'


class SafetyLogic:
    def __init__(self, curtains, clear_time, ramp_time, curtain_timeout):
        self.clear_time, self.ramp_time, self.timeout = clear_time, ramp_time, curtain_timeout
        self.news = {c: None for c in curtains}         # (time, broken); None: never heard of it
        self.estop = self.latched = False
        self.blocked_at = None                          # last time that something was broken
        self.scaling = 0.0 if curtains else 1.0
        self.last = None

    def curtain(self, name, broken, now):
        self.news[name] = (now, broken)

    def set_estop(self, pressed):
        self.estop = pressed
        self.latched = self.latched or pressed

    def reset(self):
        """Leave the E-stop. Only works once the button is released."""
        if not self.estop:
            self.latched = False
        return not self.latched

    def broken(self, now):
        """Names of the light curtains that are broken or silent."""
        return [c for c, n in self.news.items()
                if n is None or n[1] or now - n[0] > self.timeout]

    def step(self, now):
        """State and speed scaling (0 to 1) for this moment."""
        dt = 0.0 if self.last is None else now - self.last
        self.last = now
        if self.broken(now) or self.latched:
            self.blocked_at = now
        if self.latched:
            self.scaling = 0.0
            return ESTOP, 0.0
        if self.blocked_at is not None and (
                self.blocked_at == now or now - self.blocked_at < self.clear_time):
            self.scaling = 0.0
            return PAUSED, 0.0
        self.scaling = min(1.0, self.scaling + (dt / self.ramp_time if self.ramp_time > 0 else 1.0))
        return OK, self.scaling
