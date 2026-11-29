# Security Policy

## Supported Versions

Only the **Standard** and **Development (BETA)** add-ons are actively maintained and receive security updates. The legacy single-server add-on (`ha-idrac-controller` `0.1.2`) is not supported.

| Add-on | Folder / Slug | Version | Supported |
|---|---|---|---|
| **HA iDRAC Controller Standard** | `ha-idrac-standard/` (`ha_idrac_controller_standard`) | `0.3.x` | Yes |
| **HA iDRAC Controller BETA (Dev)** | `ha-idrac-controller-dev/` (`ha_idrac_controller_development`) | `0.1.0-dev.x` | Yes |
| **HA iDRAC Controller (Legacy)** | `ha-idrac-controller/` (`ha_idrac_controller`) | `0.1.2` | No |

## How the Add-on Handles Secrets

In **HA iDRAC Controller Standard** and **HA iDRAC Controller BETA (Dev)**:

* **Storage:** Per-server iDRAC credentials and SNMP community strings are stored in `/data/servers_config.json` inside the add-on's private `/data` container volume on the Home Assistant host. Do not reuse a high-value password from other systems for the iDRAC IPMI account.
* **`ipmitool` execution:** Both `app/ipmi_manager.py` and `app/watchdog.py` invoke `ipmitool` with `-E` and pass the iDRAC password via the `IPMI_PASSWORD` environment variable to the child process—never via `-P` on the command line—so the password does not appear in process listings (`ps`).
* **Watchdog heartbeat:** The in-container watchdog heartbeat file (`/tmp/idrac_heartbeat.json`) is written atomically with mode `0600` (`os.chmod(tmp, 0o600)`) inside the container's `/tmp` directory.
* **Settings export and import:** The `GET /servers/export` route (`app/web_server.py`) recursively strips any key containing `pass`, `community`, `secret`, or `token` and replaces its value with `null`. Imported server files (`POST /servers/import`) always load servers with `enabled: false` and blank passwords/community strings.
* **Web UI access:** The Web UI is served behind Home Assistant Ingress (`ingress: true` in `config.yaml`) and does not expose an unauthenticated host port by default.
* **Network protocols:** IPMI over LAN (`lanplus`, UDP 623) authenticates and encrypts the session with the iDRAC BMC. Optional disk health monitoring uses SNMPv2c (UDP 161), which transmits the SNMP community string unencrypted on the local network between Home Assistant and the iDRAC.

*(Note: The unsupported legacy `ha-idrac-controller` `0.1.2` add-on passed `-P` on the `ipmitool` command line; upgrade to **HA iDRAC Controller Standard**.)*

## Reporting a Vulnerability

Please **do not** post exploit details, credentials, or unredacted vulnerability reports in a public GitHub issue:

1. If **Report a vulnerability** (GitHub Private Vulnerability Reporting) is available under the repository's [**Security > Advisories**](https://github.com/Aesgarth/HA-iDRAC/security/advisories) tab, use it to submit your report privately.
2. If private vulnerability reporting is not enabled on the repository, open a [minimal GitHub issue](https://github.com/Aesgarth/HA-iDRAC/issues/new/choose) stating only that you would like to report a security issue privately and asking the maintainer for a direct contact channel, without describing the vulnerability in the public issue.
