# Collecting Data for Bug Reports

Good diagnostic data makes sensor parsing, fan control, and SNMP disk issues quick to fix and lets us add your hardware's output as a permanent unit-test fixture.

## 1. Enable Debug Logging in Home Assistant

1. Open **Settings > Add-ons > HA iDRAC Controller Standard** (or **BETA**) > **Configuration**.
2. Set `log_level` to `debug` and click **SAVE**.
3. Restart the add-on so Supervisor applies the new log level.
4. Wait for 2–3 poll cycles (or reproduce the problem), open the **Log** tab, and copy the relevant log lines—including startup lines (server model, iDRAC firmware version, fan profile) and the failing cycle(s).
5. Set `log_level` back to `info` when done.

## 2. Redact Secrets Before Posting

Before pasting any log excerpt or command output into a GitHub issue, remove or replace:

* **iDRAC passwords** and **MQTT passwords**
* **SNMP community strings**
* **Real server service tags / serial numbers** and **disk serial numbers** (replace with placeholders such as `SERIAL123` if you prefer)
* **IP addresses** (optional—you may replace them with `192.168.x.x`)

## 3. Capture IPMI Sensor Output (`sdr elist`)

For missing, misnamed, or misread CPU/inlet/exhaust temperatures, fan RPMs, power consumption, PSU status/voltage/current, or redundancy sensors, run `ipmitool` from a machine that can reach the iDRAC over UDP 623.

**Always pass the password via the `IPMI_PASSWORD` environment variable (`-E`), never with `-P` on the command line:**

Linux / macOS (`bash` / `zsh`):
```bash
export IPMI_PASSWORD='your-idrac-password'
ipmitool -I lanplus -H <iDRAC IP> -U <user> -E sdr elist > sdr_elist.txt
unset IPMI_PASSWORD
```

Windows (PowerShell):
```powershell
$env:IPMI_PASSWORD = 'your-idrac-password'
ipmitool -I lanplus -H <iDRAC IP> -U <user> -E sdr elist > sdr_elist.txt
Remove-Item Env:IPMI_PASSWORD
```

If fan control itself is failing or refused, note any IPMI error code shown in the debug log (such as `0xc1`, `0xd4`, or `0xd5`).

## 4. Capture SNMP Output for Disk Health Issues

The add-on queries `IDRAC-MIB::physicalDiskTable` at OID `1.3.6.1.4.1.674.10892.5.5.1.20.130.4.1`.

You can capture the raw walk in either of two ways:

* **From the add-on Web UI (easiest):** Open **Manage Servers > Edit** for the server, click **Test disk SNMP**, and click **Copy raw SNMP output**.
* **From the command line:**
  ```bash
  snmpwalk -v2c -c <community> -On -t 3 -r 1 <iDRAC IP>:161 1.3.6.1.4.1.674.10892.5.5.1.20.130.4.1 > snmp_disks.txt
  ```
  *(Remember to strip your community string if you also copy the command line itself, and redact disk serial numbers if desired.)*

## 5. What to Attach to Your Bug Report

Open an issue using the [Bug Report template](https://github.com/Aesgarth/HA-iDRAC/issues/new?template=bug_report.yml) and include:

> **Shortcut (BETA / Dev add-on):** On the Web UI Dashboard, click **Download diagnostics** (`GET /diagnostics`) to download a ready-to-attach `ha-idrac-diagnostics.json` containing the add-on name and version, per-server model, iDRAC firmware, fan mode, SNMP enabled status, sensor counts (CPUs, fans, PSUs, disks), last successful poll time, and the last 50 log lines with passwords, SNMP community strings, iDRAC IP addresses, and serial numbers automatically omitted or redacted.

1. **Add-on name and version** (e.g., Standard `0.3.2` or Dev `0.1.0-dev.43`).
2. **Server model, iDRAC generation, and firmware version** (e.g., PowerEdge R720, iDRAC 7, firmware `2.41`).
3. **Relevant redacted debug log excerpt** showing startup and the issue.
4. **Redacted `sdr_elist.txt`** (for temperature, fan, power, PSU, or redundancy issues) and/or **redacted `snmp_disks.txt`** (for physical disk monitoring issues).
5. **Fan control mode and settings** (or a redacted export from **Manage Servers > Export settings**, which automatically strips passwords and SNMP community strings) if the issue involves fan speed behavior.
