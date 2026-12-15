import math
import random
import pytest
from conftest import load_module

mod = load_module("adaptive_pid", "ha-idrac-controller-dev/app/adaptive_pid.py")
Ctl = mod.AdaptiveFanController


def plant_step(state, speed, power, inlet, r0, r1, tau, dt=30.0):
    resistance = r0 + r1 * (max(speed, 5) / 100.0) ** -0.8
    steady = inlet + power * resistance
    if state["t"] is None:
        state["t"] = steady
    state["t"] += (steady - state["t"]) * (1 - math.exp(-dt / tau))
    return state["t"]


def simulate(ctl, power_fn, r0=0.07, r1=0.03, tau=60.0, inlet=22.0, steps=480, seed=1):
    rnd = random.Random(seed)
    state = {"t": None}
    speed = 25
    log = []
    for k in range(steps):
        t = k * 30.0
        power = power_fn(t)
        temp = plant_step(state, speed, power, inlet, r0, r1, tau)
        speed = ctl.update(round(temp + rnd.gauss(0, 0.1)), inlet, power, now=t)
        log.append((t, temp, speed))
    return log


def test_learns_true_thermal_resistance():
    ctl = Ctl(65)
    simulate(ctl, lambda t: 182 if t < 1000 else 350 if t < 3600 else 220)
    for speed in (15, 20, 25):
        true_r = 0.07 + 0.03 * (speed / 100.0) ** -0.8
        assert ctl.resistance(speed) == pytest.approx(true_r, rel=0.06)


def test_holds_target_under_steady_load():
    ctl = Ctl(65)
    log = simulate(ctl, lambda t: 350, steps=240)
    tail = [temp for _, temp, _ in log[-40:]]
    assert max(abs(temp - 65) for temp in tail) < 2.5


def test_idle_stays_at_minimum_speed():
    ctl = Ctl(65, min_speed=15)
    log = simulate(ctl, lambda t: 100, steps=120)
    assert all(speed == 15 for _, _, speed in log[-20:])


def test_speed_stays_within_limits_and_is_int():
    ctl = Ctl(50, min_speed=20, max_speed=80)
    log = simulate(ctl, lambda t: 500, steps=120)
    assert all(20 <= speed <= 80 and isinstance(speed, int) for _, _, speed in log)


def test_emergency_jumps_to_max():
    ctl = Ctl(50, max_speed=90)
    assert ctl.update(60, 20, 200, now=0) == 90


def test_slew_down_is_limited():
    ctl = Ctl(65)
    ctl.speed = 80.0
    ctl.last_time = 0.0
    ctl.temp_filtered = 64.0
    speed = ctl.update(64, 20, 100, now=30.0)
    assert 78 <= speed <= 80


def test_works_without_inlet_or_power():
    ctl = Ctl(55)
    speeds = [ctl.update(50 + (k % 3), None, None, now=k * 30.0) for k in range(50)]
    assert all(15 <= s <= 95 for s in speeds)


def test_state_roundtrip_and_bad_state_ignored():
    ctl = Ctl(65)
    simulate(ctl, lambda t: 350, steps=200)
    other = Ctl(65)
    other.load_state(ctl.get_state())
    assert other.theta == pytest.approx(ctl.theta)
    clean = Ctl(65)
    clean.load_state({"integral": 12.0})
    clean.load_state({"theta": [9, 9], "cov": [[1, 0], [0, 1]]})
    assert clean.theta == [0.09, 0.02]


def test_learns_while_speed_drifts_slowly():
    ctl = Ctl(37)
    state = {"t": None}
    speed = 30
    for k in range(120):
        temp = plant_step(state, speed, 182, 11, 0.07, 0.03, 90.0)
        speed = ctl.update(round(temp), 11, 182, now=k * 30.0)
    assert ctl.samples >= 3
    assert ctl.theta != [0.09, 0.02]


def test_feedforward_does_not_raise_speed_when_already_cool():
    ctl = Ctl(37)
    ctl.theta = [0.1105, 0.0078]
    ctl.speed = 20.0
    for k in range(10):
        speed = ctl.update(33, 11, 400, now=k * 30.0)
        assert speed <= 20


def test_inlet_quantisation_does_not_make_fans_chatter():
    ctl = Ctl(37)
    ctl.theta = [0.1105, 0.0078]
    ctl.speed = 17.0
    speeds = [ctl.update(37, 10 + (k % 2), 182, now=k * 30.0) for k in range(60)]
    assert max(speeds[20:]) - min(speeds[20:]) <= 1


@pytest.mark.parametrize("poll", [5, 10, 15, 30])
def test_holds_target_at_any_poll_interval(poll):
    ctl = Ctl(65)
    state = {"t": None}
    speed = 25
    temps = []
    for k in range(int(7200 / poll)):
        temp = plant_step(state, speed, 350, 22.0, 0.07, 0.03, 60.0, dt=poll)
        speed = ctl.update(round(temp), 22.0, 350, now=k * float(poll))
        temps.append(temp)
    assert max(abs(x - 65) for x in temps[-int(1200 / poll):]) < 3.0


def test_ramp_down_setting_controls_speed():
    slow, fast = Ctl(65), Ctl(65)
    slow.set_gains(ramp_down_per_min=2)
    fast.set_gains(ramp_down_per_min=20)
    for ctl in (slow, fast):
        ctl.speed = 90.0
        ctl.last_time = 0.0
        ctl.temp_filtered = 64.0
    s = slow.update(64, 20, 100, now=60.0)
    f = fast.update(64, 20, 100, now=60.0)
    assert 87 <= s <= 90
    assert f < s - 10


def test_exposes_applied_feedforward_and_overcooled_flag():
    ctl = Ctl(37)
    ctl.theta = [0.1005, 0.0098]
    ctl.speed = 20.0
    ctl.update(33, 11, 400, now=0.0)
    ctl.update(33, 11, 400, now=30.0)
    assert ctl.overcooled is True
    assert ctl.last_feedforward <= 20.0


def test_single_brief_spike_does_not_trigger_emergency_when_critical_is_far():
    ctl = Ctl(37, max_speed=95, critical_temp=65)
    ctl.theta = [0.1005, 0.0098]
    ctl.speed = 18.0
    speed = ctl.update(47, 11, 196, now=0.0)
    assert speed < 95


def test_sustained_high_temperature_triggers_emergency():
    ctl = Ctl(37, max_speed=95, critical_temp=65)
    ctl.theta = [0.1005, 0.0098]
    ctl.speed = 18.0
    ctl.update(52, 11, 196, now=0.0)
    assert ctl.update(52, 11, 196, now=10.0) == 95


def test_near_critical_triggers_immediately():
    ctl = Ctl(37, max_speed=95, critical_temp=65)
    ctl.speed = 18.0
    assert ctl.update(61, 11, 196, now=0.0) == 95


def test_emergency_limit_scales_with_critical_threshold():
    assert Ctl(37, critical_temp=65).emergency_limit() == pytest.approx(51.0)
    assert Ctl(37).emergency_limit() == pytest.approx(45.0)
    assert Ctl(37, critical_temp=40).emergency_limit() == pytest.approx(45.0)


def test_learns_fan_power_from_power_floor():
    ctl = Ctl(50)
    for _ in range(25):
        for speed in (15, 25, 45, 65, 85):
            ctl._track_power_floor(190 + 80 * (speed / 100.0) ** 3, speed, 10.0)
    assert ctl.fan_power_k == pytest.approx(80.0, abs=15.0)


def test_no_compensation_until_enough_speed_range_seen():
    ctl = Ctl(50)
    for _ in range(40):
        ctl._track_power_floor(190, 18, 10.0)
    assert ctl.fan_power_k == 0.0
    assert ctl._load_power(250, 90) == 250


def test_compensated_power_never_drops_below_half():
    ctl = Ctl(50)
    ctl.fan_power_k = 200.0
    assert ctl._load_power(100, 95) == pytest.approx(50.0)


def test_power_floor_survives_state_roundtrip():
    ctl = Ctl(50)
    for _ in range(25):
        for speed in (15, 85):
            ctl._track_power_floor(190 + 80 * (speed / 100.0) ** 3, speed, 10.0)
    other = Ctl(50)
    ctl.theta = [0.1, 0.01]
    other.load_state(ctl.get_state())
    other._track_power_floor(190 + 80 * 0.15 ** 3, 15, 10.0)
    assert other.fan_power_k == pytest.approx(ctl.fan_power_k, rel=0.2)


_NEED_SELF_CHECK = pytest.mark.skipif(
    not hasattr(Ctl, "B_MIN"),
    reason="PID model self-check is Dev-only and not yet synced to this ADDON_DIR",
)


def run_plant(ctl, hours=2.0, poll=10.0, r0=0.075, r1=0.0098, tin=11.0, tau=90.0, base_load=224.0 - 80.0 * 0.6 ** 3, seed=1, burst=None):
    rnd = random.Random(seed)
    speed, temp, t = 60.0, 33.0, 0.0
    speeds = []
    while t < hours * 3600:
        u = speed / 100.0
        load = base_load + (burst(t) if burst else 0.0)
        power = round((load + 80.0 * u ** 3) / 14.0) * 14.0
        steady = tin + load * (r0 + r1 * u ** -0.8)
        temp += (steady - temp) * (1 - math.exp(-poll / tau))
        speed = float(ctl.update(round(temp + rnd.uniform(-0.5, 0.5)), round(tin), power, now=t))
        speeds.append(speed)
        t += poll
    return speeds


def make_stale(setpoint=35.0):
    ctl = Ctl(setpoint=setpoint, min_speed=15, max_speed=95, ti_seconds=300, slew_down_per_min=4.0, critical_temp=55)
    ctl.theta = [0.1849, 0.002]
    ctl.trim = -6.0
    ctl.samples = 8991
    return ctl


@_NEED_SELF_CHECK
def test_stale_model_is_reanchored_and_fans_stop_sawtoothing():
    ctl = make_stale()
    speeds = run_plant(ctl)
    assert ctl.reanchors >= 1
    assert ctl.theta[1] >= ctl.B_MIN
    jumps = [b - a for a, b in zip(speeds, speeds[1:])]
    assert sum(1 for j in jumps if j > 5) <= 4
    last_hour = speeds[len(speeds) // 2:]
    assert max(last_hour) - min(last_hour) <= 8


@_NEED_SELF_CHECK
def test_healthy_model_never_reanchors():
    ctl = Ctl(setpoint=35.0, min_speed=15, max_speed=95, ti_seconds=300, slew_down_per_min=4.0, critical_temp=55)
    ctl.theta = [0.075, 0.0098]
    run_plant(ctl)
    assert ctl.reanchors == 0


@_NEED_SELF_CHECK
def test_short_burst_does_not_reanchor_a_healthy_model():
    ctl = Ctl(setpoint=35.0, min_speed=15, max_speed=95, ti_seconds=300, slew_down_per_min=4.0, critical_temp=55)
    ctl.theta = [0.075, 0.0098]
    run_plant(ctl, burst=lambda t: 28.0 if 1800 <= t < 1875 else 0.0)
    assert ctl.reanchors == 0


@_NEED_SELF_CHECK
def test_overcooled_flag_has_hysteresis():
    ctl = Ctl(setpoint=35.0)
    ctl.temp_filtered = 32.0
    ctl.update(32.0, 20.0, 200.0, now=0.0)
    assert ctl.overcooled is True
    ctl.temp_filtered = 33.8
    ctl.update(33.8, 20.0, 200.0, now=120.0)
    assert ctl.overcooled is True
    ctl.temp_filtered = 34.8
    ctl.update(34.8, 20.0, 200.0, now=240.0)
    assert ctl.overcooled is False


@_NEED_SELF_CHECK
def test_learned_slope_never_goes_below_floor():
    ctl = Ctl(setpoint=35.0)
    ctl.theta = [0.1, 0.004]
    ctl.window = []
    for k in range(400):
        ctl.update(40.0, 10.0, 100.0, now=k * 10.0)
    assert ctl.theta[1] >= ctl.B_MIN

