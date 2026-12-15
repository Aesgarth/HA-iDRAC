# Target Temperature Controller Internals

This document explains how `AdaptiveFanController` (`app/adaptive_pid.py`) works, verified strictly against the implementation in `ha-idrac-standard/app/adaptive_pid.py` and `ha-idrac-controller-dev/app/adaptive_pid.py`.

---

## 1. The Thermal Model

The controller models steady-state CPU temperature rise above chassis inlet temperature as proportional to server load power multiplied by a fan-speed-dependent thermal resistance $R(u)$ (in K/W):

$$T - T_{\text{inlet}} = P \cdot R(u), \qquad R(u) = a + b \cdot u^{-\gamma}$$

* $u = \max(\text{speed}, 5.0) / 100.0$ is the fan speed fraction.
* $\gamma = 0.8$ (`GAMMA = 0.8`).
* $\theta = [a, b]$ are the two learned server parameters:
  * $a \in [0.0, 0.5]$ represents the fixed (airflow-independent) thermal resistance.
  * $b \in [0.004, 0.3]$ (`B_MIN = 0.004` during learning in Dev; `load_state` accepts `0.002..0.3` so older saved states can load and self-heal) represents the airflow-dependent thermal resistance.
* Before any samples are learned, $\theta$ starts at `[0.09, 0.02]` with covariance `[[1.0, 0.0], [0.0, 1.0]]`.

## 2. Time-Based Smoothing Filters

All filters use elapsed wall-clock time `dt = max(1.0, now - last_time)` (or `30.0` s on the very first poll), so filter behavior stays consistent at any poll interval:

* **CPU temperature:** Exponential filter with time constant $\tau = 43.3\text{ s}$ (`TEMP_TAU_SECONDS = 43.3`): $\alpha = 1 - e^{-\Delta t / 43.3}$.
* **Inlet temperature:** Slower exponential filter with time constant $\tau = 184.6\text{ s}$ (`INLET_TAU_SECONDS = 184.6`) to prevent whole-degree quantization on the inlet sensor from making fans chatter.
* **Power:** **Not** smoothed (`power_filtered = raw_power`), so sudden CPU load steps show up immediately in feedforward.
* If either optional sensor is missing, fallback constants are used (`DEFAULT_INLET_C = 25.0`, `DEFAULT_POWER_W = 200.0`).

## 3. Fan Power Compensation

Total wall/system power reported by iDRAC includes the fans' own power draw, which scales roughly with $u^3$. Without compensation, spinning fans up raises reported watts and tricks the feedforward into asking for even more fan speed.

* `_track_power_floor` groups fan speeds into 10% buckets (`int(speed // 10)`) and tracks `(floor, count)` per bucket. Each bucket's floor drifts upward very slowly (`floor = min(power, floor + 0.002 * dt)`) and `count` caps at `100000`.
* Once at least two buckets have `count >= 20` and span at least 4 buckets (`hi - lo >= 4`, i.e., a $\ge 40\%$ speed range), the controller fits the cubic fan power coefficient $k$ (`fan_power_k`) from the lowest and highest usable bucket midpoints `(b * 10 + 5) / 100.0`, clamped to `[0.0, 200.0]` W.
* `_load_power` subtracts `fan_power_k * (max(speed, 0.0) / 100.0) ** 3` from total power, clamped so compensated power never drops below `0.5 * power`.

## 4. Steady-State Sample Gathering and Learning

`_learn` updates $\theta = [a, b]$ using 2-parameter recursive least squares (RLS) with forgetting factor `0.995` (and covariance trace capped at `10.0`):

* Readings `(now, temp, speed, inlet, power)` are retained for up to `WINDOW_SECONDS + 60.0` (`210.0` s).
* Once the buffered window spans at least `WINDOW_SECONDS = 150.0` s, it is checked against five steady-state gates:
  1. `max(temps) - min(temps) <= 1.2` °C
  2. `max(speeds) - min(speeds) <= 3.0` %
  3. `max(inlets) - min(inlets) <= 2.0` °C
  4. `max(powers) - min(powers) <= 0.15 * mean_power` (within 15%)
  5. `mean_power >= 20.0` W
* If all gates pass, the window averages compute $y = (\bar{T} - \bar{T}_{\text{inlet}}) / \bar{P}$, update $\theta$ (clamping $a \in [0.0, 0.5]$ and $b \in [0.004, 0.3]$) and `cov`, clear the window, and increment `samples`.

### Model Self-Check and Re-Anchoring (`_check_model`, Dev)

In plain terms, every poll checks whether the learned thermal curve still agrees with reality:

* The controller predicts what the steady CPU temperature *should* be at the current fan speed (`predicted = inlet + power * R(speed)`) and records `residual = predicted - temp`.
* Whenever `abs(residual) <= 4.0` °C (`MISMATCH_C = 4.0`), the mismatch timer clears (`mismatch_since = None`)—so brief load bursts or normal thermal lag never trigger a correction.
* If the prediction and the real temperature disagree by more than `4.0` °C continuously for **10 minutes** (`MISMATCH_SECONDS = 600.0` s) while `power >= 20.0` W, the model re-anchors itself through the current operating point:
  * It keeps the current slope $b$ if $b \ge 1.5 \times \text{B\_MIN}$ (`0.006`), or replaces a collapsed slope with `B_PRIOR = 0.01`, and solves for $a = y - b \cdot u^{-0.8}$ (clamping $a \ge 0.0$ and adjusting $b$ into `[0.004, 0.3]` if $a$ would be negative).
  * It resets `cov` to `[[0.5, 0.0], [0.0, 0.5]]`, clears `window` and `mismatch_since`, and increments `reanchors` so normal RLS learning can refine the curve from there without a manual reset.

## 5. Feedforward, Leaky Integral Trim, and Proportional Term

Each `update()` computes a target fan speed in three parts:

1. **Model-inverse feedforward (`_feedforward`):** Solves $R(u) = (\text{setpoint} - T_{\text{inlet}}) / \max(P, 20.0)$ for $u$:
   $$\text{speed} = \left(\frac{b}{R_{\text{target}} - a}\right)^{1/0.8} \times 100$$
   clamped to `[min_speed, max_speed]` (returning `max_speed` immediately if $R_{\text{target}}$ is below the resistance at `max_speed`).
   * **Overcooled guard (with hysteresis in Dev):** Tracks temperature change over `TREND_SECONDS = 90.0` s (`rising = temp - trend[0] > 0.5` °C, `TREND_RISE = 0.5`). `overcooled` turns **on** when `error < -2.0` °C (`COOL_MARGIN = 2.0`) and not rising, and stays on until `error >= -0.5` °C (`COOL_EXIT_MARGIN = 0.5`) or temperature starts rising—preventing fans from sawtoothing when temperature hovers near `setpoint - 2.0` °C. While `overcooled` is `True`, feedforward is capped at current `speed` (`min(feed, self.speed)`).
2. **Leaky integral `trim`:** Decays every poll by `0.97 ** (dt / 30.0)` (`trim_leak_per_poll = 0.97`) and is bounded to `[-6.0, +6.0]` % (`trim_limit = 6.0`). Outside `deadband` (default `0.75` °C) and when not saturated at `min_speed`/`max_speed`, `trim` integrates `excess * dt / ti` (default `ti_seconds = 300.0` s).
3. **Sensitivity-scaled proportional term:** Computes the local cooling slope $\text{slope} = P \cdot b \cdot \gamma \cdot u^{-\gamma - 1} / 100$, sets $k_p = 0.5 / \max(\text{slope}, 0.05)$, and sums:
   $$\text{target} = \text{clamp}(\text{feed} + \text{trim} + 0.5 \cdot k_p \cdot \text{excess},\ \text{min\_speed},\ \text{max\_speed})$$

## 6. Asymmetric Slew Rate

* **Ramping up:** Immediate—no upward slew limit (fans respond immediately to load steps).
* **Ramping down:** Limited to `slew_down_per_min` (default `4.0` %/min, configurable via `ramp_down_percent_per_min` in `1–50` %/min; `set_gains` clamps the lower bound to `0.1` %/min). When `overcooled` is `True`, the ramp-down rate is multiplied by `FAST_DOWN_FACTOR = 2.0`.

## 7. Scaled Emergency Rule

Before feedforward/trim runs, the controller checks the raw (unfiltered) `current_temp` against two limits:

* **`emergency_limit()`:** `setpoint + max(8.0, 0.5 * (critical - setpoint))` (`emergency_margin = 8.0`; falls back to `setpoint + 8.0` when `critical` is unset or `<= setpoint + 4.0`).
* **`hard_limit`:** `critical - 5.0` (when `critical` is set, otherwise `emergency_limit()`).
* If `current_temp` reaches `emergency_limit()`, `hot_polls` increments; fans jump straight to `max_speed` once **`hot_polls >= 2`** (two consecutive hot polls), or **immediately on the first poll** if `current_temp >= hard_limit` (within `5.0` °C of `critical`).
* Separately, `main.py` hands fans completely back to Dell auto at `critical_temp_threshold` (with `2.0` °C hysteresis via `SimpleFanState`).

## 8. Persistence (`/data/pid_states.json`)

`get_state()` / `load_state()` persist six fields per server alias in `/data/pid_states.json` (saved atomically on worker cleanup and loaded on startup):

* `theta` (`[a, b]`), `cov` (2×2 covariance matrix), `trim`, `speed`, `samples`, and `power_floor` (`{bucket: [floor_w, count]}`).
* Live UI edits apply via `set_gains(...)` without resetting any learned fields. Corrupt or out-of-range states are ignored safely on load.

## 9. What to Expect in the First Hours

* A brand-new server starts with default `theta = [0.09, 0.02]`, `samples = 0`, and `fan_power_k = 0.0` W.
* While `samples < 5`, the Web UI displays **`Learning (N samples)`** (switching to **`Adapted`** at 5 samples). Early feedforward can be conservative and run fans higher than needed until enough steady-state 150 s windows are collected.
* Fan-power compensation stays at `0.0` W until at least two 10% speed buckets spanning $\ge 40\%$ each record 20 polls. Polling every `10 s` (recommended; `main.py` logs a warning above `30 s`) gathers those samples much faster and reduces burst overshoot.
* Set `log_level: debug` on the Home Assistant Configuration tab (and restart) to inspect `feedforward`, `trim`, `theta`, `samples`, `overcooled`, `fan_power`, `residual`, and `reanchors` on every cycle.

## Glossary

* **`theta` (`[a, b]`):** Learned fixed and airflow-dependent thermal resistance coefficients (K/W).
* **`samples`:** Count of accepted 150 s steady-state RLS learning windows.
* **`feedforward`:** Baseline fan speed (%) computed by inverting $R(u)$ for the current inlet temperature and load power (capped by current speed when `overcooled`).
* **`trim`:** Leaky integral correction (`±6.0%` max) that removes small steady-state offset outside `deadband`.
* **`deadband`:** Tolerance band around `setpoint` (default `0.75` °C) where integral `trim` and proportional error pause.
* **`power_floor` / `fan_power_k`:** Per-speed-band minimum observed power used to estimate and subtract fan electrical draw (`0–200` W at 100% fan speed).
* **`overcooled`:** Hysteresis flag that turns on when filtered temperature is more than `2.0` °C below `setpoint` and not rising (`<= 0.5` °C over `90.0` s), and clears once within `0.5` °C of `setpoint` or rising; caps feedforward and doubles ramp-down speed.
* **`residual`:** Model prediction error (`predicted - temp`, in °C) at the current fan speed, inlet temperature, and compensated load power.
* **`reanchors`:** Number of times `_check_model` has automatically re-anchored a stale model after `abs(residual) > 4.0` °C persisted continuously for `600.0` s.
