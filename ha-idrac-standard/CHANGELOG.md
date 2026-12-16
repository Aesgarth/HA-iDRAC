## 0.4.0 - 2026-12-16

* PID: model self-check and re-anchoring (fixes fan sawtooth), slope floor (`0.004`), and overcooled hysteresis
* Add "Reset learned fan model" button on each server's Edit page
* Add "Download diagnostics" button on the Dashboard (`GET /diagnostics`) with secrets, IPs, and serial numbers redacted
* Dashboard generator options: `--title`, `--hours`, and `--cpu-yellow`/`--cpu-red`, `--inlet-yellow`/`--inlet-red`, `--exhaust-yellow`/`--exhaust-red` gauge threshold flags

## 0.3.2 - 2026-12-08

* Add dashboard generator and server config export/import (without secrets)
* Omit iDRAC passwords from the watchdog heartbeat file and redact secrets from SNMP/IPMI/MQTT error logs and outputs

## 0.3.1 - 2026-11-25

* Fix disk monitoring not starting after saving SNMP settings in the UI

## 0.3.0 - 2026-11-19

* PSU input voltage and current sensors
* PSU and fan redundancy sensors
* Last successful poll diagnostic sensor
* Automation examples

## 0.2.0: First Standard release, created from dev 0.1.0-dev.32. See the dev changelog for earlier history.
