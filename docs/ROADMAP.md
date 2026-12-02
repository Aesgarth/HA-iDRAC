# HA-iDRAC Roadmap

> **Note:** Everything under **Planned** and **Ideas** below is a plan or exploratory idea—not a promise or commitment to a specific release date. Features are tried and tested in the Dev add-on (`ha-idrac-controller-dev`) before being synced to Standard (`ha-idrac-standard`).

## Done Recently

Pulled from the last 10 entries of [ha-idrac-controller-dev/CHANGELOG.md](../ha-idrac-controller-dev/CHANGELOG.md):

* **`0.1.0-dev.41` (2026-11-26):** Dashboard generator (`tools/make_dashboard.py`), how-to guide (`docs/DASHBOARD.md`), and screenshot tidy-up.
* **`0.1.0-dev.40` (2026-11-25):** Fixed disk monitoring not starting after saving SNMP settings in the UI; added dashboard screenshots to documentation (also released in Standard `0.3.1`).
* **`0.1.0-dev.39` (2026-11-24):** Server config export and import (without secrets); added documentation screenshots.
* **`0.1.0-dev.38` (2026-11-20):** Repo cleanup: removed stray data file and ignored runtime data.
* **`0.1.0-dev.37` (2026-11-17):** Last successful poll diagnostic sensor.
* **`0.1.0-dev.36` (2026-11-16):** PSU and fan redundancy binary sensors; Home Assistant automation examples (`AUTOMATIONS.md`).
* **`0.1.0-dev.35` (2026-11-16):** PSU input voltage and current sensors.
* **`0.1.0-dev.34` (2026-11-15):** Unique MQTT client ID per add-on (`ADDON_ID`).
* **`0.1.0-dev.33` (2026-11-14):** Failed PSU no longer treated as absent; README path fix.
* **`0.1.0-dev.32` (2026-11-13):** Restored PSU sensors on 12G servers via entity-based (`10.N`) parsing.

## Planned *(plans, not promises)*

* **Reset learned model button *(planned)*:** A per-server UI action to clear saved PID thermal/fan-power parameters in `/data/pid_states.json` without editing files or deleting the server (useful after hardware/cooling changes).
* **Optional Basic single-server add-on *(planned)*:** A simpler single-server replacement for the frozen legacy `0.1.2` add-on, built on the hardened 12G/13G parser and safety foundations.
* **Diagnostics download *(planned)*:** One-click redacted diagnostics bundle from the Web UI (add-on version, sanitized server config, recent logs, and latest SDR/SNMP snapshot) to simplify bug reports.
* **Redfish provider for iDRAC 9 *(planned)*:** Explore a Redfish backend for 14G+ servers whose iDRAC 9/10 firmware refuses the legacy 12G/13G IPMI OEM raw fan commands.

## Ideas *(exploratory ideas, not promises)*

* **Energy sensor *(idea)*:** Optional built-in cumulative kWh sensor (today achievable in Home Assistant via an Integral helper on `sensor.idrac_<server>_power`).
* **SNMPv3 *(idea)*:** Encrypted/authenticated SNMPv3 support for physical disk monitoring in addition to SNMPv2c.
