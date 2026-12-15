## 0.1.0-dev.44 - 2026-12-10

* PID: model self-check and re-anchoring, slope floor, overcooled hysteresis (fixes fan sawtooth)

## 0.1.0-dev.43 - 2026-12-12

* Add "Reset learned fan model" button on each server's Edit page

## 0.1.0-dev.42 - 2026-12-08

* Omit iDRAC passwords from the watchdog heartbeat file and redact secrets from SNMP/IPMI/MQTT error logs and outputs

## 0.1.0-dev.41 - 2026-11-26

* Add dashboard generator and how-to; screenshot tidy-up

## 0.1.0-dev.40 - 2026-11-25

* Fix disk monitoring not starting after saving SNMP settings in the UI
* Add dashboard screenshots to documentation

## 0.1.0-dev.39 - 2026-11-24

* Server config export and import (without secrets)
* Add screenshots to documentation

## 0.1.0-dev.38 - 2026-11-20

* Repo cleanup: remove stray data file, ignore runtime data

## 0.1.0-dev.37 - 2026-11-17

* Last successful poll diagnostic sensor

## 0.1.0-dev.36 - 2026-11-16

* PSU and fan redundancy sensors
* Add automation examples

## 0.1.0-dev.35 - 2026-11-16

* PSU input voltage and current sensors

## 0.1.0-dev.34 - 2026-11-15

* Unique MQTT client ID per add-on

## 0.1.0-dev.33 - 2026-11-14

* PSU: failed supply no longer treated as absent; README path fix

## 0.1.0-dev.32 - 2026-11-13

* Restore PSU sensors on 12G (entity-based parsing)

## 0.1.0-dev.31 - 2026-11-13

* Rename changelog to CHANGELOG.md so Home Assistant shows it

## 0.1.0-dev.30 - 2026-11-13

* Remove duplicate Fan status / Disks summary sensors (merged into Fan fault / Disks problem attributes). Existing installs: the old entities are removed automatically; update any automations that used them.
* Update documentation (`README.md`) to reflect all current features, entities, safety limits, and live settings.

## 0.1.0-dev.29 - 2026-11-13

* Apply UI settings live

## 0.1.0-dev.28 - 2026-11-13

* Watchdog process, unreachable-iDRAC hand-back

## 0.1.0-dev.27 - 2026-11-13

* Fan failure detection

## 0.1.0-dev.26 - 2026-11-13

* PID v3: scaled emergency, fan power compensation

## 0.1.0-dev.25 - 2026-11-13

* Serve UI with waitress; quieter logs

## 0.1.0-dev.24 - 2026-11-12

* 🛡️ **Disk Monitoring Staleness Safety Net**:
  * Track per-server metrics: `last_success` timestamp, `consecutive_failures`, `last_error`, and `had_problem`.
  * Independent freshness check outside the poller thread in the 60s periodic loop: marks disk data stale when `now - last_success > max(3 * disk_poll_minutes, 30 minutes)` or when `consecutive_failures >= 3`.
  * Automatically detects hung or dead poller threads, restarts them once, and logs a warning.
  * When stale and previously healthy: marks per-disk health sensors and Disks summary sensor unavailable (`offline` via dedicated per-entity availability topic with `availability_mode: "all"`), preventing stale cached "OK" republishing.
  * When stale and previously had a problem: retains problem state and keeps `binary_sensor.disks_problem` ON with `stale=True` and `last_success` attributes so critical disk problems are never masked.
  * Added diagnostic entities: `binary_sensor.disk_monitoring_failing` (device_class: problem, entity_category: diagnostic) and `sensor.disks_last_checked` (device_class: timestamp, entity_category: diagnostic).
  * Smooth recovery: immediately restores availability, clears failure counters, and publishes fresh states upon successful poll.

## 0.1.0-dev.23 - 2026-11-11

* 🐛 **Fix**: Renamed disk attribute keys to `raid_state` and `component_status` so the RAID controller status no longer collides with or overwrites the MQTT sensor's `state` value (preventing sensors showing "online" instead of "OK").

## 0.1.0-dev.22 - 2026-11-11

* 🔄 **MQTT Disk State Reliability**: Publish disk states with `retain=True`, republish cached states ~3s after discovery/reconnect to avoid race conditions, and republish cached states every 60s from the poller thread to eliminate persistent "Unknown" states in Home Assistant.

## 0.1.0-dev.21 - 2026-11-11

* 💾 **Disk Health Monitoring**: Monitor physical disk health, states, and SMART predictive-failure alerts over SNMP (`IDRAC-MIB::physicalDiskTable`) on a dedicated background thread without interfering with fan control.
* 📡 **MQTT Discovery**: Automatically publish per-disk health sensors (`sensor.idrac_<alias>_disk_<bay>_health`), a summary sensor (`sensor.idrac_<alias>_disks_summary`), and a problem binary sensor (`binary_sensor.idrac_<alias>_disks_problem`), with automatic cleanup for removed disks.
* 🩺 **Diagnostics**: Added a "Test disk SNMP" button and raw SNMP output viewer on the Edit Server page for instant validation and troubleshooting across server generations.
* 📊 **Dashboard**: Added a Physical Disks status table to the web UI dashboard with highlighted warning and problem states.

## 0.1.0-dev.20 - 2026-11-10

* ⚙️ **Settings**: Added per-server ramp-down rate setting (`ramp_down_percent_per_min`, 1–50%/min, default 4) to control how quickly fans slow down after load bursts.
* ⏱️ **Polling**: Added optional per-server poll interval (`poll_interval_seconds`, min 5s) with monotonic scheduling against deadlines and one-time cycle overrun warning.
* 🧠 **PID Filters**: Made temperature and inlet smoothing filters time-based (`TEMP_TAU_SECONDS`, `INLET_TAU_SECONDS`) for invariant filter behavior across poll rates.
* 📊 **Logging**: Clearer PID debug log displaying the actual applied feedforward speed and overcooled status.

## 0.1.0-dev.19 - 2026-11-09

* ⚡ **PID**: Smooth inlet reading; stop feedforward ramping up when the CPU is already below target and not rising (fan power feedback).

## 0.1.0-dev.18 - 2026-11-08

* 🐛 **PID**: Fixed the learner never taking samples when fan speed drifted slowly.
**<font color="red">⚠️ Known issue: When first started and learning, PID mode can and probably will ramp fans up to near their highest configured speed. There is a very good chance your server will be LOUD ⚠️</font>**

## 0.1.0-dev.17 - 2026-11-08

* 🧠 **Adaptive Fan Controller**: Replaced fixed Kp/Ki/Kd PID controller with self-tuning `AdaptiveFanController` that learns server thermal resistance and uses feedforward with leaky integral trim.
* ⚙️ **Settings**: Added target temperature (20–90°C), min/max fan speed (5–100%), and collapsible advanced settings (deadband, Ti integral time constant); removed Kp, Ki, and Kd fields.
* 🐛 **Bug Fix**: Fixed zero-value handling in form parsing and template defaults so numeric 0/0.0 values are not overwritten by default fallbacks.
* 📊 **Dashboard & State**: Added PID status display ("Learning" / "Adapted") under Target Fan Speed on the dashboard; learned parameters (`theta`, `cov`, `samples`) persist across restarts and are pruned upon server deletion.

## 0.1.0-dev.16 - 2026-11-08

* 🛑 **Shutdown**: Server worker threads are joined against a shared 50-second deadline on shutdown so fan-revert cleanup completes before exit; configured add-on stop timeout to 60s.
* 🔒 **Concurrency**: Protected PID state file read-modify-write with a mutex and atomic writes; atomic writes for status file to prevent race conditions during concurrent worker shutdown.
* 🔗 **Repository**: Restored repository and issue links to Aesgarth/HA-iDRAC and added credits and acknowledgements for contributions.

## 0.1.0-dev.15 - 2026-10-18

* 🙏 **Credits**: Additional hardening, PCIe cooling response, and diagnostics contributed by @sam2kb.
* 🐛 **Bug Fix**: Inlet/exhaust sensors are matched at the start of the sensor
  name, so `PSU1 Inlet Temp` can no longer replace the chassis inlet reading
  (same failure mode reported upstream in tigerblue77's controller).
* 🐛 **Bug Fix**: If the manual-mode command lands but the fan-speed command
  fails, the fans are handed straight back to Dell auto instead of being left
  pinned at the previous manual speed.
* 🐛 **Bug Fix**: Temperature readings outside -20..125 °C are ignored.
* 🛡 **Safety**: A server that refuses fan control with completion code
  0xc1/0xd4/0xd5 (iDRAC 9/10, or an account below Administrator) is detected
  once, fan control is disabled, and monitoring continues without repeating the
  failing command every cycle.
* ✨ **New option**: per-server "Third-party PCIe cooling" to disable Dell's
  default cooling response for non-Dell cards using the 12G/13G OEM command
  (`0x30 0xce ... 0x01 0x00 0x00`); restored to Dell default on shutdown.
* ✨ **Diagnostics**: iDRAC firmware version and server serial number are read
  at startup and published as the MQTT device's `sw_version`/`serial_number`.
* 🔧 **Validation**: contradictory thresholds (critical <= low, high < base)
  are corrected with a warning instead of silently degrading the profile.
* 🩺 **Health**: Supervisor watchdog now probes `/health`, which fails only when
  every server worker has died — an unreachable iDRAC or MQTT broker does not
  trigger restart loops.
* ✅ **Tests**: 25 tests now cover the new refusal, cooling-response, firmware,
  serial and validation paths.

## 0.1.0-dev.14 - 2026-10-18

* 🙏 **Credits**: 13G/T430 support and hardening work contributed by @sam2kb.
* 🐛 **Bug Fix (13G/iDRAC 8)**: CPU temperatures are now detected by IPMI
  processor entity (`3.x`), so `CPU1 Temp`/`CPU2 Temp` on T430/R630/R730 are
  found. Previously only a sensor literally named `Temp` (12G) matched and fan
  control never engaged on 13G servers.
* 🐛 **Bug Fix (13G/iDRAC 8)**: PSU status now uses `PSn Status` presence and
  `PSn PG Fail` instead of a `Voltage n` sensor that iDRAC 8 does not expose.
* 🐛 **Bug Fix**: 2 °C hysteresis on the base/high and critical thresholds; the
  fans no longer flip between manual and Dell auto every cycle.
* 🐛 **Bug Fix**: Fan speeds below 5 % are clamped to 5 %.
* 🐛 **Bug Fix**: MQTT connection failures no longer stop a server worker
  permanently; reconnects re-subscribe and re-publish discovery.
* 🔒 **Security**: iDRAC password is passed via `ipmitool -E`/`IPMI_PASSWORD`
  instead of the command line.
* 🔧 **Change**: Removed the unused `master_encryption_key` option and the
  unused `temperature_unit` option (the add-on reports °C).
* 🔧 **Change**: Enabled the Supervisor watchdog.
* ✅ **Tests**: Added pytest coverage for SDR parsing (12G/13G), fan RPM,
  power, PSU status and the hysteresis logic, plus a GitHub Actions workflow.

## 0.1.0-dev.13 - 2025-09-24

* ✨ **New Feature**: Added a "monitor-only" mode to disable fan control on a per-server basis.
* 🐛 **Bug Fix**: The addon now correctly parses power consumption from older iDRAC 6 servers using the "System Level" sensor.
* 🎨 **UI Improvement**: Added a "Fan Control" dropdown to the Add and Edit Server pages.

## 0.1.0-dev.12 - 2025-09-20

* Previous updated release.
