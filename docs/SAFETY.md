# HA-iDRAC Safety Model

This document describes the fan-control safety mechanisms implemented in **HA iDRAC Controller Standard** (`ha-idrac-standard/`) and **HA iDRAC Controller BETA / Dev** (`ha-idrac-controller-dev/`), verified directly against `app/main.py`, `app/watchdog.py`, `app/fan_logic.py`, `app/adaptive_pid.py`, `app/fan_health.py`, `app/ipmi_manager.py`, and `run.sh`.

> **Core rule:** Whenever the add-on cannot read CPU temperatures reliably, detects a hardware fault, or stops running cleanly, it hands fan control back to Dell's built-in automatic profile (`ipmitool ... raw 0x30 0x30 0x01 0x01`).

---

## 1. Clean Shutdown Hand-Back

* `run.sh` traps `SIGTERM` and `SIGINT`, forwards `SIGTERM` to `app.main`, waits for it to finish exiting, and only then sends `SIGTERM` to `app/watchdog.py`.
* On shutdown (`graceful_shutdown`), `app/main.py` sets `running = False`, stops every `ServerWorker`, and joins worker threads up to a **50 s** shutdown deadline (matching `timeout: 60` in `config.yaml`).
* Each worker's `finally:` block runs `cleanup()`, which calls `ipmi.apply_dell_fan_control_profile()` (retrying once after 0.5 s on transient IPMI errors), clears manual-control state in the watchdog heartbeat, restores Dell's third-party PCIe cooling response if the add-on had disabled it, and saves persistent PID state.
* Stopping, disabling, removing, or changing credentials for a server live via `ServerManager` likewise hands that server back to Dell auto before stopping the worker.

## 2. Unreachable iDRAC Recovery

In `ServerWorker._step_once_locked` (`app/main.py`):

1. If `retrieve_temperatures_raw()` returns `None` for **3 consecutive cycles**, the server is marked unreachable (`binary_sensor.idrac_<server>_idrac_reachable` turns `OFF`, while the add-on's MQTT availability stays `online` so the connectivity state remains visible).
2. While unreachable, the worker calls `apply_dell_fan_control_profile()` **every 60 s** until iDRAC responds again.
3. On the first successful read after an unreachable period, the worker sends `apply_dell_fan_control_profile(force=True)` **first**, clears `in_manual_control`, and resets controller slew/threshold state (`pid.speed = float(pid.min_speed)`, `pid.last_time = None`, `fan_state.in_auto = False`, `fan_state.bucket = None`) before resuming normal fan control.

## 3. Separate Watchdog Process (Controller Hang or Crash)

* `run.sh` starts `app/watchdog.py` as an independent process inside the container before `app.main`.
* `app/main.py` atomically writes `/tmp/idrac_heartbeat.json` (permissions `0600`) listing every server currently under manual fan control:
  * on every poll cycle,
  * immediately whenever a server enters or leaves manual control, and
  * at least every **60 s** while sleeping between polls.
* `watchdog.py` checks the heartbeat every **30 s** (`CHECK_SECONDS = 30`). If the timestamp is older than **180 s** (`STALE_SECONDS = 180`), it runs `ipmitool ... raw 0x30 0x30 0x01 0x01` (passing `IPMI_PASSWORD` via environment variable, 20 s timeout) for each listed server, retrying every 30 s and clearing the heartbeat only once every server succeeds.
* Separately, Home Assistant Supervisor polls `/health` (`watchdog: "http://[HOST]:[PORT:8099]/health"` in `config.yaml`), which returns `503` if all configured worker threads have exited.

## 4. Fan Failure Detection and Policies

`FanMonitor` (`app/fan_health.py`) detects stopped, missing, or slow fans from tachometer RPM readings:

* Each fan is compared against the median RPM of spinning fans relative to its learned baseline ratio (`low_ratio = 0.65`). Slow-fan checks are paused for `60 s` (`settle_seconds`) whenever median RPM shifts by more than 10%.
* A fault must persist for `max(3, round(90 / poll_seconds))` consecutive polls (~90 s) to confirm and clears after `5` consecutive healthy polls. With fewer than 3 spinning fans, only stopped (`<= 0 RPM`) or missing fans are flagged.
* The per-server **`On fan fault`** policy in `_apply_fan_policy` (`app/main.py`) controls the response:
  * **`dell_auto` (default):** Immediately calls `apply_dell_fan_control_profile(force=True)`, clears manual control, and **latches Dell auto for 10 minutes (`600 s`)** after the last fault reading before manual control can resume.
  * **`raise_fans`:** Clamps manual fan speed to at least **80%** while a fault is active.
  * **`alert_only`:** Logs the fault and sets `binary_sensor.idrac_<server>_fan_fault` to `ON` without altering fan speed.

## 5. Critical Temperature and PID Emergency Behaviour

* **Critical threshold (`SimpleFanState.should_use_auto` in `app/fan_logic.py`):** Applies to **all** fan modes. When the hottest CPU reaches `critical_temp_threshold`, fans revert to Dell auto and stay in Dell auto until temperature drops at least **2 °C** below critical (`DEFAULT_HYSTERESIS_C = 2.0`), preventing rapid mode flapping.
* **PID emergency rule (`AdaptiveFanController` in `app/adaptive_pid.py`):**
  * The scaled emergency threshold is `setpoint + max(8.0, 0.5 * (critical - setpoint))` (or `setpoint + 8.0` if `critical` is unset or within `4 °C` of setpoint).
  * Exceeding the emergency threshold requires **2 consecutive hot polls** (`hot_polls >= 2`) before jumping immediately to `max_speed`, avoiding overcooling from brief single-poll spikes.
  * If CPU temperature comes within **5 °C** of `critical` (`hard_limit = critical - 5.0`), fans jump to `max_speed` immediately on the first poll.
* **Partial command failure & missing sensors:** In `app/ipmi_manager.py`, if entering manual mode (`0x30 0x30 0x01 0x00`) succeeds but setting the speed (`0x30 0x30 0x02 0xff <pct>`) fails, `apply_dell_fan_control_profile(force=True)` is called immediately. If no CPU temperature sensor is parsed (`hottest_cpu is None`), fans are handed back to Dell auto.

## 6. Minimum Safe Fan Speed and Hard Speed Floor

* Both `app/fan_logic.py` and `app/ipmi_manager.py` enforce an absolute hard floor of **`5%`** (`MIN_FAN_PERCENT = 5`), so `0%` can never be commanded.
* Each server has a **`Minimum safe fan speed`** setting (`min_safe_fan_speed`, default **`20%`**, range `5–100%`, with a Web UI warning below `15%`). It is enforced as a floor on both `AdaptiveFanController.min_speed` and every manual speed applied by `_apply_fan_policy`.

## 7. Honest Limit: If the Home Assistant Host Dies

**Dell IPMI manual fan mode has no built-in timeout.** If the entire Home Assistant host crashes, hangs at the OS level, loses power, or is permanently disconnected from the network, neither `app.main` nor `watchdog.py` can reach the iDRAC to restore Dell auto.

In that failure mode:
1. Server fans remain pinned at their last commanded manual speed.
2. **Minimum safe fan speed** guarantees that last speed was never lower than your configured floor.
3. The server's own **iDRAC hardware thermal protection** is the final backstop.

Set **Minimum safe fan speed** high enough to keep your server thermally safe under worst-case sustained load if Home Assistant goes offline unexpectedly.
