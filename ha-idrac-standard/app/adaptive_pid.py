import math
import time


class AdaptiveFanController:
    """Self-tuning fan controller.

    Learns the server's thermal resistance R(u) = a + b * u**-gamma (K per watt, u = fan fraction)
    from steady-state samples, uses its inverse as feedforward for the target temperature, and
    trims the remainder with a small leaky integral plus a proportional term scaled by the
    learned sensitivity.
    """

    GAMMA = 0.8
    DEFAULT_POWER_W = 200.0
    DEFAULT_INLET_C = 25.0
    WINDOW_SECONDS = 150.0
    TEMP_TAU_SECONDS = 43.3
    INLET_TAU_SECONDS = 184.6
    COOL_MARGIN = 2.0
    FAST_DOWN_FACTOR = 2.0
    TREND_SECONDS = 90.0
    TREND_RISE = 0.5
    COOL_EXIT_MARGIN = 0.5
    MISMATCH_C = 4.0
    MISMATCH_SECONDS = 600.0
    B_MIN = 0.004
    B_PRIOR = 0.01

    def __init__(self, setpoint, min_speed=15, max_speed=95, deadband=0.75,
                 ti_seconds=300.0, slew_down_per_min=4.0, emergency_margin=8.0, critical_temp=None):
        self.setpoint = float(setpoint)
        self.min_speed = float(min_speed)
        self.max_speed = float(max_speed)
        self.deadband = float(deadband)
        self.ti = float(ti_seconds)
        self.slew_down_per_s = slew_down_per_min / 60.0
        self.emergency_margin = float(emergency_margin)
        self.critical = None if critical_temp is None else float(critical_temp)
        self.hot_polls = 0
        self.power_floor = {}
        self.fan_power_k = 0.0
        self.theta = [0.09, 0.02]
        self.cov = [[1.0, 0.0], [0.0, 1.0]]
        self.forgetting = 0.995
        self.trim = 0.0
        self.trim_limit = 6.0
        self.trim_leak_per_poll = 0.97
        self.temp_filtered = None
        self.window = []
        self.trend = []
        self.last_feedforward = None
        self.overcooled = False
        self.mismatch_since = None
        self.reanchors = 0
        self.residual = 0.0
        self.inlet_filtered = None
        self.power_filtered = None
        self.speed = float(min_speed)
        self.last_time = None
        self.samples = 0

    def set_gains(self, setpoint=None, min_speed=None, max_speed=None, deadband=None, ti_seconds=None, ramp_down_per_min=None, critical_temp=None):
        if setpoint is not None:
            self.setpoint = float(setpoint)
        if min_speed is not None:
            self.min_speed = float(min_speed)
        if max_speed is not None:
            self.max_speed = float(max_speed)
        if deadband is not None:
            self.deadband = float(deadband)
        if ti_seconds is not None:
            self.ti = float(ti_seconds)
        if critical_temp is not None:
            self.critical = float(critical_temp)
        if ramp_down_per_min is not None:
            self.slew_down_per_s = max(0.1, float(ramp_down_per_min)) / 60.0

    def emergency_limit(self):
        if self.critical is None or self.critical <= self.setpoint + 4.0:
            return self.setpoint + self.emergency_margin
        return self.setpoint + max(self.emergency_margin, 0.5 * (self.critical - self.setpoint))

    def _track_power_floor(self, power, speed, dt):
        bucket = int(speed // 10)
        floor, count = self.power_floor.get(bucket, (power, 0))
        floor = min(power, floor + 0.002 * dt)
        self.power_floor[bucket] = (floor, min(count + 1, 100000))
        usable = sorted(b for b, (_, n) in self.power_floor.items() if n >= 20)
        if len(usable) >= 2 and (usable[-1] - usable[0]) >= 4:
            lo, hi = usable[0], usable[-1]
            u_lo, u_hi = (lo * 10 + 5) / 100.0, (hi * 10 + 5) / 100.0
            k = (self.power_floor[hi][0] - self.power_floor[lo][0]) / (u_hi ** 3 - u_lo ** 3)
            self.fan_power_k = min(200.0, max(0.0, k))
        else:
            self.fan_power_k = 0.0

    def _load_power(self, power, speed):
        compensated = power - self.fan_power_k * (max(speed, 0.0) / 100.0) ** 3
        return max(compensated, 0.5 * power)

    def resistance(self, speed):
        return self.theta[0] + self.theta[1] * (max(speed, 5.0) / 100.0) ** -self.GAMMA

    def _learn(self, temp, inlet, power, speed, now):
        self.window.append((now, temp, speed, inlet, power))
        self.window = [w for w in self.window if now - w[0] <= self.WINDOW_SECONDS + 60.0]
        if now - self.window[0][0] < self.WINDOW_SECONDS:
            return
        temps = [w[1] for w in self.window]
        speeds = [w[2] for w in self.window]
        inlets = [w[3] for w in self.window]
        powers = [w[4] for w in self.window]
        mean_power = sum(powers) / len(powers)
        if (max(temps) - min(temps) > 1.2 or max(speeds) - min(speeds) > 3.0
                or max(inlets) - min(inlets) > 2.0 or max(powers) - min(powers) > 0.15 * mean_power
                or mean_power < 20.0):
            return
        mean_temp = sum(temps) / len(temps)
        mean_speed = sum(speeds) / len(speeds)
        mean_inlet = sum(inlets) / len(inlets)
        self.window = []
        y = (mean_temp - mean_inlet) / mean_power
        x = [1.0, (mean_speed / 100.0) ** -self.GAMMA]
        px = [self.cov[0][0] * x[0] + self.cov[0][1] * x[1],
              self.cov[1][0] * x[0] + self.cov[1][1] * x[1]]
        den = self.forgetting + x[0] * px[0] + x[1] * px[1]
        gain = [px[0] / den, px[1] / den]
        err = y - (self.theta[0] * x[0] + self.theta[1] * x[1])
        self.theta[0] = min(0.5, max(0.0, self.theta[0] + gain[0] * err))
        self.theta[1] = min(0.3, max(self.B_MIN, self.theta[1] + gain[1] * err))
        for i in range(2):
            for j in range(2):
                self.cov[i][j] = (self.cov[i][j] - gain[i] * px[j]) / self.forgetting
        trace = self.cov[0][0] + self.cov[1][1]
        if trace > 10.0:
            scale = 10.0 / trace
            self.cov = [[c * scale for c in row] for row in self.cov]
        self.samples += 1

    def _check_model(self, temp, inlet, power, now):
        predicted = inlet + power * self.resistance(self.speed)
        self.residual = predicted - temp
        if abs(self.residual) <= self.MISMATCH_C:
            self.mismatch_since = None
            return
        if self.mismatch_since is None:
            self.mismatch_since = now
            return
        if now - self.mismatch_since < self.MISMATCH_SECONDS or power < 20.0:
            return
        x2 = (max(self.speed, 5.0) / 100.0) ** -self.GAMMA
        y = (temp - inlet) / power
        b = self.theta[1] if self.theta[1] >= 1.5 * self.B_MIN else self.B_PRIOR
        a = y - b * x2
        if a < 0.0:
            a = 0.0
            b = min(0.3, max(self.B_MIN, y / x2))
        self.theta = [min(0.5, a), b]
        self.cov = [[0.5, 0.0], [0.0, 0.5]]
        self.window = []
        self.mismatch_since = None
        self.reanchors += 1

    def _feedforward(self, inlet, power):
        target_r = (self.setpoint - inlet) / max(power, 20.0)
        a, b = self.theta
        if target_r <= a + b * (self.max_speed / 100.0) ** -self.GAMMA:
            return self.max_speed
        speed = (b / (target_r - a)) ** (1.0 / self.GAMMA) * 100.0
        return min(self.max_speed, max(self.min_speed, speed))

    def update(self, current_temp, inlet_temp=None, power_w=None, now=None):
        now = time.time() if now is None else now
        dt = 30.0 if self.last_time is None else max(1.0, now - self.last_time)
        self.last_time = now
        raw_inlet = self.DEFAULT_INLET_C if inlet_temp is None else float(inlet_temp)
        raw_power = self.DEFAULT_POWER_W if power_w is None else float(power_w)
        if self.inlet_filtered is None:
            self.inlet_filtered, self.power_filtered = raw_inlet, raw_power
        else:
            self.inlet_filtered += (1.0 - math.exp(-dt / self.INLET_TAU_SECONDS)) * (raw_inlet - self.inlet_filtered)
            self.power_filtered = raw_power
        inlet = self.inlet_filtered
        self._track_power_floor(self.power_filtered, self.speed, dt)
        power = self._load_power(self.power_filtered, self.speed)

        if self.temp_filtered is None:
            self.temp_filtered = float(current_temp)
        else:
            self.temp_filtered += (1.0 - math.exp(-dt / self.TEMP_TAU_SECONDS)) * (float(current_temp) - self.temp_filtered)
        temp = self.temp_filtered

        self._learn(temp, inlet, power, self.speed, now)
        self._check_model(temp, inlet, power, now)

        limit = self.emergency_limit()
        hard_limit = (self.critical - 5.0) if self.critical is not None else limit
        self.hot_polls = self.hot_polls + 1 if current_temp >= limit else 0
        if current_temp >= min(limit, hard_limit) and (self.hot_polls >= 2 or current_temp >= hard_limit):
            self.speed = self.max_speed
            return int(round(self.speed))

        feed = self._feedforward(inlet, power)
        error = temp - self.setpoint
        self.trend.append((now, temp))
        self.trend = [p for p in self.trend if now - p[0] <= self.TREND_SECONDS]
        rising = temp - self.trend[0][1] > self.TREND_RISE
        if self.overcooled:
            overcooled = error < -self.COOL_EXIT_MARGIN and not rising
        else:
            overcooled = error < -self.COOL_MARGIN and not rising
        if overcooled:
            feed = min(feed, self.speed)
        self.overcooled = overcooled
        self.last_feedforward = feed
        self.trim *= self.trim_leak_per_poll ** (dt / 30.0)
        at_floor = self.speed <= self.min_speed and error < 0
        at_ceiling = self.speed >= self.max_speed and error > 0
        outside = abs(error) > self.deadband
        excess = error - math.copysign(self.deadband, error) if outside else 0.0
        if outside and not at_floor and not at_ceiling:
            self.trim += excess * dt / self.ti
        self.trim = max(-self.trim_limit, min(self.trim_limit, self.trim))

        slope = power * self.theta[1] * self.GAMMA * (max(self.speed, 5.0) / 100.0) ** (-self.GAMMA - 1.0) / 100.0
        kp = 0.5 / max(slope, 0.05)
        target = feed + self.trim + 0.5 * kp * excess
        target = max(self.min_speed, min(self.max_speed, target))
        if target < self.speed:
            rate = self.slew_down_per_s * (self.FAST_DOWN_FACTOR if overcooled else 1.0)
            target = max(target, self.speed - rate * dt)
        self.speed = target
        return int(round(self.speed))

    def reset_model(self):
        """Reset learned model and filter history to defaults without changing settings,
        starting at a conservative fan speed.
        """
        prev_speed = self.speed
        self.theta = [0.09, 0.02]
        self.cov = [[1.0, 0.0], [0.0, 1.0]]
        self.samples = 0
        self.power_floor = {}
        self.fan_power_k = 0.0
        self.trim = 0.0
        self.hot_polls = 0
        self.temp_filtered = None
        self.inlet_filtered = None
        self.power_filtered = None
        self.window = []
        self.trend = []
        self.last_feedforward = None
        self.overcooled = False
        self.mismatch_since = None
        self.reanchors = 0
        self.residual = 0.0
        self.last_time = None
        midpoint = 0.5 * (self.min_speed + self.max_speed)
        self.speed = min(self.max_speed, max(self.min_speed, prev_speed, midpoint))

    def get_state(self):
        return {"theta": list(self.theta), "cov": [list(r) for r in self.cov], "trim": self.trim,
                "speed": self.speed, "samples": self.samples,
                "power_floor": {str(b): [f, n] for b, (f, n) in self.power_floor.items()}}

    def load_state(self, state):
        if not isinstance(state, dict) or "theta" not in state:
            return
        try:
            theta = [float(state["theta"][0]), float(state["theta"][1])]
            cov = [[float(v) for v in row] for row in state["cov"]]
            if not (0.0 <= theta[0] <= 0.5 and 0.002 <= theta[1] <= 0.3):
                return
            self.theta, self.cov = theta, cov
            self.trim = max(-self.trim_limit, min(self.trim_limit, float(state.get("trim", 0.0))))
            self.speed = max(self.min_speed, min(self.max_speed, float(state.get("speed", self.min_speed))))
            self.samples = int(state.get("samples", 0))
            for key, value in (state.get("power_floor") or {}).items():
                self.power_floor[int(key)] = (float(value[0]), int(value[1]))
        except (KeyError, TypeError, ValueError, IndexError):
            return
