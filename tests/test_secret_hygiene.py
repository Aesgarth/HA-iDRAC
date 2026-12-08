"""Secret-hygiene tests across main worker, IPMI, SNMP, MQTT, web UI, and JSON files."""
import json
import logging
import subprocess
import sys
import types
from unittest.mock import MagicMock

import pytest

pytest.importorskip("flask")
for _mod in ("paho", "paho.mqtt", "paho.mqtt.client"):
    try:
        __import__(_mod)
    except ModuleNotFoundError:
        sys.modules.setdefault(_mod, MagicMock())

import conftest  # noqa: F401, E402
from conftest import resolve_addon_path  # noqa: E402
from app import disk_health, ipmi_manager, main, watchdog, web_server  # noqa: E402

IDRAC_SECRET = "S3cretPassw0rd"
SNMP_SECRET = "s3cretCommunity"
MQTT_SECRET = "MqtTS3cret99"
ALL_SECRETS = (IDRAC_SECRET, SNMP_SECRET, MQTT_SECRET)

_SAMPLE_FRU = "\n".join([
    " Board Mfg             : Dell Inc.",
    " Product Name          : PowerEdge R720",
    " Product Serial        : ABC1234",
])
_SAMPLE_MC_INFO = "\n".join([
    "Device ID                 : 32",
    "Firmware Revision         : 2.65",
    "Aux Firmware Rev Info     : ",
    "    0x37",
    "    0x37",
    "    0x02",
    "    0x00",
])
_SAMPLE_TEMP_SDR = "\n".join([
    "Inlet Temp       | 04h | ok  |  7.1 | 23 degrees C",
    "Exhaust Temp     | 01h | ok  |  7.1 | 34 degrees C",
    "CPU1 Temp        | 0Eh | ok  |  3.1 | 52 degrees C",
    "CPU2 Temp        | 0Fh | ok  |  3.2 | 50 degrees C",
])
_SAMPLE_FAN_SDR = "\n".join([
    "Fan1A Tach       | 30h | ok  |  7.1 | 3600 RPM",
    "Fan2A Tach       | 31h | ok  |  7.1 | 3580 RPM",
    "Fan3A Tach       | 32h | ok  |  7.1 | 3620 RPM",
])
_SAMPLE_POWER_SDR = "\n".join([
    "Pwr Consumption  | 77h | ok  | 10.1 | 182 Watts",
    "PS1 Status       | 0Ah | ok  | 10.1 | Presence detected",
    "PS2 Status       | 0Bh | ok  | 10.2 | Presence detected",
    "Voltage 1        | 60h | ok  | 10.1 | 230 Volts",
    "Current 1        | 61h | ok  | 10.1 | 0.8 Amps",
    "PS Redundancy    | 74h | ok  |  7.1 | Fully Redundant",
    "Fan Redundancy   | 75h | ok  |  7.1 | Fully Redundant",
])

_SNMP_BASE = "iso.3.6.1.4.1.674.10892.5.5.1.20.130.4.1"
_SAMPLE_SNMP_WALK = "\n".join([
    f'{_SNMP_BASE}.2.1 = STRING: "Physical Disk 0:1:0"',
    f'{_SNMP_BASE}.3.1 = STRING: "DELL"',
    f"{_SNMP_BASE}.4.1 = INTEGER: 3",
    f'{_SNMP_BASE}.6.1 = STRING: "ST1000NM0033"',
    f'{_SNMP_BASE}.7.1 = STRING: "Z1W2ABCD"',
    f'{_SNMP_BASE}.8.1 = STRING: "GA6C"',
    f"{_SNMP_BASE}.11.1 = INTEGER: 953869",
    f"{_SNMP_BASE}.24.1 = INTEGER: 3",
    f"{_SNMP_BASE}.31.1 = INTEGER: 0",
    f'{_SNMP_BASE}.33.1 = STRING: "18"',
    f'{_SNMP_BASE}.34.1 = STRING: "2021"',
    f"{_SNMP_BASE}.35.1 = INTEGER: 1",
    f"{_SNMP_BASE}.49.1 = INTEGER: 255",
    f'{_SNMP_BASE}.54.1 = STRING: "Disk.Bay.0:Enclosure.Internal.0-1:RAID.Integrated.1-1"',
    f'{_SNMP_BASE}.55.1 = STRING: "Disk 0 in Backplane 1"',
]) + "\n"


def _assert_no_secrets(text, context):
    haystack = str(text)
    for secret in ALL_SECRETS:
        assert secret not in haystack, f"Secret {secret!r} leaked in {context}!"


class FakePahoClient:
    """In-memory stand-in for paho.mqtt.client.Client that records publications."""

    def __init__(self, owner_mqtt):
        self._owner = owner_mqtt
        self.published = []
        self.subscribed = []
        self.will = None
        self.auth = None

    def reconnect_delay_set(self, *args, **kwargs):
        pass

    def username_pw_set(self, username, password=None):
        self.auth = (username, password)

    def will_set(self, topic, payload=None, qos=0, retain=False):
        self.will = (topic, payload, qos, retain)

    def connect(self, host, port=1883, keepalive=60):
        self._owner.on_connect(self, None, None, 0)
        return 0

    def loop_start(self):
        pass

    def loop_stop(self):
        pass

    def disconnect(self):
        self._owner.on_disconnect(self, None, 0)

    def subscribe(self, topic):
        self.subscribed.append(topic)

    def publish(self, topic, payload=None, qos=0, retain=False):
        self.published.append((str(topic), "" if payload is None else str(payload), qos, retain))
        return types.SimpleNamespace(rc=0)


def _server_config(alias="r720-main", ip="10.0.0.42"):
    return {
        "alias": alias,
        "idrac_ip": ip,
        "idrac_username": "root",
        "idrac_password": IDRAC_SECRET,
        "enabled": True,
        "fan_control_enabled": True,
        "disable_pcie_cooling_response": True,
        "on_fan_fault": "dell_auto",
        "min_safe_fan_speed": 20,
        "snmp_enabled": True,
        "snmp_community": SNMP_SECRET,
        "snmp_port": 161,
        "disk_poll_minutes": 10,
        "fan_mode": "target",
        "base_fan_speed_percent": 20,
        "low_temp_threshold": 45,
        "high_temp_fan_speed_percent": 50,
        "critical_temp_threshold": 75,
        "poll_interval_seconds": 10,
        "pid_config": {
            "target_temp": 48,
            "min_speed": 20,
            "max_speed": 90,
            "deadband": 0.75,
            "ti_seconds": 300.0,
            "ramp_down_percent_per_min": 4,
        },
        "fan_curve": [{"temp": 40, "speed": 25}, {"temp": 65, "speed": 75}],
    }


@pytest.mark.parametrize("log_level", ["debug", "trace"])
def test_secrets_never_appear_in_logs_mqtt_web_or_json_outputs(
    tmp_path, monkeypatch, capsys, caplog, log_level
):
    caplog.set_level(logging.DEBUG)

    cfg_file = tmp_path / "servers_config.json"
    pid_file = tmp_path / "pid_states.json"
    status_file = tmp_path / "current_status.json"
    hb_file = tmp_path / "idrac_heartbeat.json"

    srv_cfg = _server_config()
    cfg_file.write_text(json.dumps([srv_cfg], indent=2), encoding="utf-8")

    monkeypatch.setattr(watchdog, "HEARTBEAT_FILE", str(hb_file))
    monkeypatch.setattr(watchdog, "SERVERS_CONFIG_FILE", str(cfg_file))
    monkeypatch.setattr(main, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(main, "STATUS_FILE", str(status_file))
    monkeypatch.setattr(main, "ALL_SERVERS_STATUS", {})
    monkeypatch.setattr(web_server, "SERVERS_CONFIG_FILE", str(cfg_file))
    monkeypatch.setattr(web_server, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(web_server, "STATUS_FILE", str(status_file))
    monkeypatch.setattr(web_server, "status_lock", main.status_lock)
    web_server.app.template_folder = str(
        resolve_addon_path("ha-idrac-controller-dev/app/templates")
    )
    web_server.app.config["TESTING"] = True

    ipmi_fail_mode = [False]
    snmp_fail_mode = [False]
    recorded_ipmi_cmds = []
    recorded_ipmi_envs = []

    def fake_subprocess_run(cmd, env=None, capture_output=True, text=True, timeout=15, **kwargs):
        exe = cmd[0]
        if exe == "ipmitool":
            recorded_ipmi_cmds.append(list(cmd))
            recorded_ipmi_envs.append(dict(env) if env is not None else {})
            lower = [c.lower() for c in cmd]
            if ipmi_fail_mode[0] and "sdr" in lower and "temperature" in lower:
                # Even if an external wrapper echoed IPMI_PASSWORD on stderr, it must be redacted.
                return types.SimpleNamespace(
                    returncode=1,
                    stdout="",
                    stderr=f"Error: session auth failed for password={IDRAC_SECRET}",
                )
            if "fru" in lower:
                return types.SimpleNamespace(returncode=0, stdout=_SAMPLE_FRU, stderr="")
            if "mc" in lower and "info" in lower:
                return types.SimpleNamespace(returncode=0, stdout=_SAMPLE_MC_INFO, stderr="")
            if "sdr" in lower and "temperature" in lower:
                return types.SimpleNamespace(returncode=0, stdout=_SAMPLE_TEMP_SDR, stderr="")
            if "sdr" in lower and "fan" in lower:
                return types.SimpleNamespace(returncode=0, stdout=_SAMPLE_FAN_SDR, stderr="")
            if "sdr" in lower:
                return types.SimpleNamespace(returncode=0, stdout=_SAMPLE_POWER_SDR, stderr="")
            if "raw" in lower:
                return types.SimpleNamespace(returncode=0, stdout="", stderr="")
            return types.SimpleNamespace(returncode=0, stdout="", stderr="")

        if exe == "snmpwalk":
            if snmp_fail_mode[0]:
                # Simulate snmpwalk or wrapper echoing the -c community flag in stderr.
                return types.SimpleNamespace(
                    returncode=1,
                    stdout="",
                    stderr=f"Timeout: No Response from 10.0.0.42 (community {SNMP_SECRET})",
                )
            return types.SimpleNamespace(returncode=0, stdout=_SAMPLE_SNMP_WALK, stderr="")

        raise AssertionError(f"Unexpected subprocess command: {cmd}")

    monkeypatch.setattr(ipmi_manager.subprocess, "run", fake_subprocess_run)
    monkeypatch.setattr(disk_health.subprocess, "run", fake_subprocess_run)
    monkeypatch.setattr(web_server.subprocess, "run", fake_subprocess_run)

    global_opts = {
        "log_level": log_level,
        "check_interval_seconds": 10,
        "mqtt_host": "127.0.0.1",
        "mqtt_port": 1883,
        "mqtt_username": "mqtt_user",
        "mqtt_password": MQTT_SECRET,
        "base_fan_speed_percent": 20,
        "low_temp_threshold": 45,
        "high_temp_fan_speed_percent": 50,
        "critical_temp_threshold": 75,
    }
    monkeypatch.setattr(web_server, "global_config", global_opts)

    worker = main.ServerWorker(dict(srv_cfg), global_opts)
    fake_paho = FakePahoClient(worker.mqtt)
    worker.mqtt.client = fake_paho
    # Build disk poller without spawning its background sleep loop; drive it deterministically below.
    poller = worker.build_disk_poller(srv_cfg, start=False)
    worker.disk_poller = poller
    monkeypatch.setattr(main, "worker_instances", [worker])

    mgr = main.ServerManager(
        global_opts,
        config_file=str(cfg_file),
        config_lock=web_server.config_lock,
        workers=[worker],
        threads_list=[],
    )
    monkeypatch.setattr(web_server, "server_manager", mgr)

    # 1. Initialize worker (FRU, firmware, PCIe cooling, MQTT connect + discovery).
    assert worker._initialize() is True

    # 2. Normal poll cycle -> enters manual fan control, writes heartbeat + status + MQTT states.
    assert worker.step_once() is None
    assert worker.in_manual_control is True
    main.save_pid_state(worker.alias, worker.pid.get_state(), filepath=str(pid_file))

    # 3. SNMP disk poller: one successful walk, then 3 consecutive failing walks echoing community.
    disks = disk_health.walk_physical_disks(poller.host, poller.community, port=poller.port)
    poller._handle_success(disks)

    snmp_fail_mode[0] = True
    for _ in range(3):
        with pytest.raises(disk_health.DiskPollError) as exc_info:
            disk_health.walk_physical_disks(poller.host, poller.community, port=poller.port)
        _assert_no_secrets(str(exc_info.value), "DiskPollError message")
        poller._handle_failure(exc_info.value)

    # 4. Write status JSON snapshot exactly as main's loop does while server & disk data are present.
    with main.status_lock:
        status_file.write_text(
            json.dumps(list(main.ALL_SERVERS_STATUS.values()), indent=2),
            encoding="utf-8",
        )

    # 5. Check heartbeat JSON while in manual control, and verify watchdog hand_back resolves password
    #    from servers_config.json into env["IPMI_PASSWORD"] without storing it in hb.json or argv.
    assert hb_file.exists()
    hb_raw = hb_file.read_text(encoding="utf-8")
    _assert_no_secrets(hb_raw, "watchdog heartbeat JSON")
    hb_parsed = json.loads(hb_raw)
    assert len(hb_parsed["servers"]) == 1
    assert "password" not in hb_parsed["servers"][0]

    watchdog_calls = []

    def fake_watchdog_runner(cmd, env=None, capture_output=True, timeout=20):
        watchdog_calls.append((list(cmd), dict(env or {})))
        return types.SimpleNamespace(returncode=0)

    # Age heartbeat past STALE_SECONDS and run one watchdog pass.
    watchdog.write_heartbeat(hb_parsed["servers"], path=str(hb_file), now=0.0)
    watchdog.run_forever(path=str(hb_file), runner=fake_watchdog_runner, once=True)
    assert len(watchdog_calls) == 1
    wd_cmd, wd_env = watchdog_calls[0]
    _assert_no_secrets(" ".join(wd_cmd), "watchdog ipmitool argv")
    assert wd_env["IPMI_PASSWORD"] == IDRAC_SECRET

    # 6. Exercise web UI routes: Dashboard, Manage Servers, Edit Server, Export, and Test SNMP.
    client = web_server.app.test_client()

    for path in (
        "/",
        "/servers",
        f"/servers/edit/{worker.alias}",
        "/servers/export",
        "/servers/export?include_learned=true",
    ):
        resp = client.get(path)
        assert resp.status_code == 200, f"GET {path} returned {resp.status_code}"
        _assert_no_secrets(resp.get_data(as_text=True), f"GET {path} body")
        _assert_no_secrets(dict(resp.headers), f"GET {path} headers")

    # Test SNMP endpoint both on failure (stderr echoes community) and on success.
    snmp_fail_mode[0] = True
    resp_fail = client.post(f"/servers/test_snmp/{worker.alias}", json={})
    assert resp_fail.status_code == 200
    _assert_no_secrets(resp_fail.get_data(as_text=True), "POST /servers/test_snmp (failure)")

    snmp_fail_mode[0] = False
    resp_ok = client.post(f"/servers/test_snmp/{worker.alias}", json={})
    assert resp_ok.status_code == 200
    assert resp_ok.get_json()["success"] is True
    _assert_no_secrets(resp_ok.get_data(as_text=True), "POST /servers/test_snmp (success)")

    # Update server via POST (keep snmp_enabled=True with identical settings so no background thread spawns)
    resp_upd = client.post(
        f"/servers/update/{worker.alias}",
        data={
            "idrac_ip": srv_cfg["idrac_ip"],
            "idrac_username": srv_cfg["idrac_username"],
            "idrac_password": IDRAC_SECRET,
            "enabled": "true",
            "fan_control_enabled": "true",
            "disable_pcie_cooling_response": "true",
            "on_fan_fault": "dell_auto",
            "min_safe_fan_speed": "20",
            "snmp_enabled": "true",
            "snmp_community": SNMP_SECRET,
            "snmp_port": "161",
            "disk_poll_minutes": "10",
            "fan_mode": "target",
            "target_temp": "48",
            "min_speed": "20",
            "max_speed": "90",
        },
    )
    assert resp_upd.status_code in (302, 303)
    _assert_no_secrets(resp_upd.get_data(as_text=True), "POST /servers/update body")
    _assert_no_secrets(dict(resp_upd.headers), "POST /servers/update headers")
    resp_after_upd = client.get("/servers")
    assert resp_after_upd.status_code == 200
    _assert_no_secrets(resp_after_upd.get_data(as_text=True), "GET /servers after update")

    # 7. Exercise IPMI failure & reconnect path (with stderr echoing IDRAC_SECRET) + worker cleanup.
    ipmi_fail_mode[0] = True
    for _ in range(3):
        assert worker.step_once() == 60
    ipmi_fail_mode[0] = False
    assert worker.step_once() is None
    worker.cleanup()

    # 8. Assert no ipmitool argv ever carried a secret (passwords go via IPMI_PASSWORD env only).
    assert recorded_ipmi_cmds, "Expected ipmitool commands to be executed"
    for cmd in recorded_ipmi_cmds:
        assert "-P" not in cmd
        _assert_no_secrets(" ".join(cmd), "ipmitool command argv")
    assert any(env.get("IPMI_PASSWORD") == IDRAC_SECRET for env in recorded_ipmi_envs)

    # 9. Assert no MQTT topic, payload, or LWT ever carried a secret.
    assert fake_paho.published, "Expected MQTT messages to be published"
    for topic, payload, _qos, _retain in fake_paho.published:
        _assert_no_secrets(topic, "MQTT topic")
        _assert_no_secrets(payload, f"MQTT payload on {topic}")
    if fake_paho.will is not None:
        _assert_no_secrets(fake_paho.will[0], "MQTT will topic")
        _assert_no_secrets(fake_paho.will[1], "MQTT will payload")

    # 10. Assert status JSON, PID state JSON, and final heartbeat JSON contain no secrets.
    _assert_no_secrets(status_file.read_text(encoding="utf-8"), "status JSON")
    _assert_no_secrets(pid_file.read_text(encoding="utf-8"), "pid_states JSON")
    _assert_no_secrets(hb_file.read_text(encoding="utf-8"), "final heartbeat JSON")

    # 11. Assert captured stdout, stderr, and Python logging records contain no secrets.
    captured = capsys.readouterr()
    _assert_no_secrets(captured.out, f"captured stdout (log_level={log_level})")
    _assert_no_secrets(captured.err, f"captured stderr (log_level={log_level})")
    _assert_no_secrets(caplog.text, f"Python logging caplog (log_level={log_level})")
    for record in caplog.records:
        _assert_no_secrets(record.getMessage(), f"LogRecord message (log_level={log_level})")


def test_logger_redaction_defense_in_depth(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(main, "PID_STATE_FILE", str(tmp_path / "pid_states.json"))
    srv_cfg = _server_config()
    global_opts = {
        "log_level": "trace",
        "check_interval_seconds": 10,
        "mqtt_host": "127.0.0.1",
        "mqtt_port": 1883,
        "mqtt_username": "u",
        "mqtt_password": MQTT_SECRET,
    }
    worker = main.ServerWorker(srv_cfg, global_opts)
    worker.mqtt.configure_broker("127.0.0.1", 1883, "u", MQTT_SECRET, log_level="trace")

    worker._log("debug", f"boom {IDRAC_SECRET} {SNMP_SECRET} {MQTT_SECRET}")
    worker.ipmi._log("trace", f"ipmi err {IDRAC_SECRET}")
    worker.mqtt._log("trace", f"mqtt err {MQTT_SECRET}")

    captured = capsys.readouterr()
    _assert_no_secrets(captured.out, "redacted stdout")
    _assert_no_secrets(captured.err, "redacted stderr")
    assert "<redacted>" in captured.out

