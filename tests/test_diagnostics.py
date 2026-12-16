"""Tests for GET /diagnostics and Dashboard 'Download diagnostics' button."""
import copy
import json
import sys
from unittest.mock import MagicMock
from urllib.parse import urljoin

import pytest

pytest.importorskip("flask")
for _mod in ("paho", "paho.mqtt", "paho.mqtt.client"):
    try:
        __import__(_mod)
    except ModuleNotFoundError:
        sys.modules.setdefault(_mod, MagicMock())

import conftest  # noqa: F401, E402
from conftest import resolve_addon_path  # noqa: E402
from app import main, watchdog, web_server  # noqa: E402

_HAS_DIAG_ROUTE = any(rule.rule == "/diagnostics" for rule in web_server.app.url_map.iter_rules())
if not _HAS_DIAG_ROUTE:
    pytest.skip(
        "/diagnostics route is Dev-only and not yet synced to this ADDON_DIR",
        allow_module_level=True,
    )

from app import log_buffer  # noqa: E402

INGRESS_BASE = "https://x.ui.nabu.casa/api/hassio_ingress/TOKEN//"


@pytest.fixture
def diag_env(tmp_path, monkeypatch):
    cfg_file = tmp_path / "servers_config.json"
    status_file = tmp_path / "current_status.json"
    pid_file = tmp_path / "pid_states.json"
    hb_file = tmp_path / "hb.json"

    cfg_file.write_text("[]", encoding="utf-8")
    status_file.write_text("[]", encoding="utf-8")

    monkeypatch.setattr(watchdog, "HEARTBEAT_FILE", str(hb_file))
    monkeypatch.setattr(main, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(main, "STATUS_FILE", str(status_file))
    monkeypatch.setattr(main, "ALL_SERVERS_STATUS", {})
    monkeypatch.setattr(web_server, "SERVERS_CONFIG_FILE", str(cfg_file))
    monkeypatch.setattr(web_server, "STATUS_FILE", str(status_file))
    monkeypatch.setattr(web_server, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(web_server, "global_config", {})
    monkeypatch.setattr(web_server, "server_manager", None)

    web_server.app.template_folder = str(
        resolve_addon_path("ha-idrac-controller-dev/app/templates")
    )
    web_server.app.config["TESTING"] = True

    log_buffer.clear_logs()
    yield web_server.app.test_client(), cfg_file, status_file
    log_buffer.clear_logs()


def test_diagnostics_works_with_zero_servers_and_dashboard_renders_button(diag_env):
    client, _cfg_file, _status_file = diag_env

    # Dashboard renders Download diagnostics button with relative ingress-safe URL even with 0 servers
    dash_res = client.get("/")
    assert dash_res.status_code == 200
    dash_html = dash_res.get_data(as_text=True)
    assert "Download diagnostics" in dash_html
    assert 'action="diagnostics"' in dash_html
    assert urljoin(INGRESS_BASE, "diagnostics") == "https://x.ui.nabu.casa/api/hassio_ingress/TOKEN/diagnostics"

    log_buffer.record_log("[MAIN] Add-on started cleanly")

    res = client.get("/diagnostics")
    assert res.status_code == 200
    assert res.mimetype == "application/json"
    assert "attachment" in res.headers.get("Content-Disposition", "")

    raw_text = res.get_data(as_text=True)
    data = json.loads(raw_text)
    assert isinstance(data["addon"]["name"], str) and data["addon"]["name"]
    assert isinstance(data["addon"]["version"], str) and data["addon"]["version"]
    assert data["servers"] == []
    assert data["logs"] == ["[MAIN] Add-on started cleanly"]


def test_diagnostics_returns_counts_caps_at_50_logs_and_strips_all_secrets_ips_and_serials(
    diag_env, monkeypatch
):
    client, cfg_file, _status_file = diag_env

    idrac_pw = "Idr4cSup3rS3cret!"
    snmp_comm = "SnmpPr1vComm99"
    mqtt_pw = "MqttBr0kerPass!"
    idrac_ip_1 = "192.168.77.88"
    idrac_host_2 = "idrac-r630-rack4.internal"
    stray_ipv4 = "10.22.33.44"
    stray_ipv6 = "2001:db8:85a3::8a2e:370:7334"
    chassis_serial = "SVCTAG9988"
    disk_serial = "DSKSER776655"
    inline_cli_pw = "InlineCliPass123"
    inline_cli_comm = "InlineComm456"
    inline_kv_pw = "InlineKvPass789"

    srv1 = {
        "alias": "r720-prod",
        "idrac_ip": idrac_ip_1,
        "idrac_username": "root",
        "idrac_password": idrac_pw,
        "enabled": True,
        "fan_control_enabled": True,
        "snmp_enabled": True,
        "snmp_community": snmp_comm,
        "snmp_port": 161,
        "disk_poll_minutes": 10,
        "fan_mode": "target",
        "pid_config": {"target_temp": 48, "min_speed": 20, "max_speed": 85},
    }
    srv2 = {
        "alias": "r630-lab",
        "idrac_ip": idrac_host_2,
        "idrac_username": "admin",
        "idrac_password": idrac_pw,
        "enabled": False,
        "fan_control_enabled": False,
        "snmp_enabled": False,
        "snmp_community": "",
        "fan_mode": "simple",
    }
    cfg_file.write_text(json.dumps([srv1, srv2], indent=2), encoding="utf-8")

    global_opts = {
        "log_level": "debug",
        "check_interval_seconds": 10,
        "mqtt_host": stray_ipv4,
        "mqtt_port": 1883,
        "mqtt_username": "ha_mqtt",
        "mqtt_password": mqtt_pw,
    }
    monkeypatch.setattr(web_server, "global_config", global_opts)

    w1 = main.ServerWorker(copy.deepcopy(srv1), global_opts)
    w1.server_info = {
        "manufacturer": "Dell Inc.",
        "model": "PowerEdge R720",
        "serial": chassis_serial,
        "firmware": "2.65.65.65",
    }
    w1._last_successful_poll_iso = "2026-12-14T05:55:00+00:00"
    w1.disk_poller = w1.build_disk_poller(srv1, start=False)
    w1.disk_poller.last_disks = {
        1: {"index": 1, "model": "ST1000NM0033", "serial": disk_serial, "health": "ok"},
        2: {"index": 2, "model": "ST1000NM0033", "serial": "DSKSER000002", "health": "ok"},
        3: {"index": 3, "model": "ST1000NM0033", "serial": "DSKSER000003", "health": "ok"},
        4: {"index": 4, "model": "ST1000NM0033", "serial": "DSKSER000004", "health": "ok"},
    }

    monkeypatch.setattr(
        main,
        "ALL_SERVERS_STATUS",
        {
            "r720-prod": {
                "alias": "r720-prod",
                "ip": idrac_ip_1,
                "model": "PowerEdge R720",
                "firmware": "2.65.65.65",
                "last_successful_poll": "2026-12-14T05:55:00+00:00",
                "cpu_temps_c": [46.0, 48.0],
                "actual_fan_rpms": [
                    {"name": f"Fan{i}", "rpm": 3600} for i in range(1, 7)
                ],
                "psu_statuses": {"psu1": True, "psu2": True},
                "disks": [
                    {"bay": i, "model": "ST1000NM0033", "health": "ok"}
                    for i in range(4)
                ],
            }
        },
    )

    mgr = main.ServerManager(
        global_opts,
        config_file=str(cfg_file),
        config_lock=web_server.config_lock,
        workers=[w1],
        threads_list=[],
    )
    monkeypatch.setattr(web_server, "server_manager", mgr)

    # Record 65 log lines (so oldest 15 must drop and latest 50 must be kept & redacted)
    for idx in range(60):
        log_buffer.record_log(f"[DEBUG] [r720-prod] heartbeat cycle {idx} at 2026-12-14T05:55:00Z")
    log_buffer.record_log(
        f"[INFO] IPMI ({idrac_ip_1}): host={idrac_host_2} broker={stray_ipv4} ipv6=[{stray_ipv6}]"
    )
    log_buffer.record_log(
        f"[ERROR] raw leak test pw={idrac_pw} comm={snmp_comm} mqtt={mqtt_pw}"
    )
    log_buffer.record_log(
        f"[DEBUG] Product Serial : {chassis_serial} | disk serial={disk_serial}"
    )
    log_buffer.record_log(
        f"[DEBUG] ipmitool -H {stray_ipv4} -P {inline_cli_pw} snmpwalk -c {inline_cli_comm} password={inline_kv_pw}"
    )
    log_buffer.record_log("[INFO] [r720-prod] iDRAC firmware version: 2.65.65.65")

    res = client.get("/diagnostics")
    assert res.status_code == 200
    raw_body = res.get_data(as_text=True)
    data = json.loads(raw_body)

    # 1. Structure & counts
    expected_name = (
        "HA iDRAC Controller Standard"
        if conftest.ADDON_DIR == "ha-idrac-standard"
        else "HA iDRAC Controller BETA"
    )
    assert data["addon"]["name"] == expected_name
    assert len(data["servers"]) == 2

    s1_out = next(s for s in data["servers"] if s["alias"] == "r720-prod")
    assert s1_out == {
        "alias": "r720-prod",
        "model": "PowerEdge R720",
        "idrac_firmware": "2.65.65.65",
        "fan_mode": "target",
        "snmp_enabled": True,
        "sensor_counts": {
            "cpus": 2,
            "fans": 6,
            "psus": 2,
            "disks": 4,
        },
        "last_successful_poll": "2026-12-14T05:55:00+00:00",
    }

    s2_out = next(s for s in data["servers"] if s["alias"] == "r630-lab")
    assert s2_out["fan_mode"] == "simple"
    assert s2_out["snmp_enabled"] is False
    assert s2_out["sensor_counts"] == {"cpus": 0, "fans": 0, "psus": 0, "disks": 0}
    assert s2_out["last_successful_poll"] is None

    # 2. Capped at last 50 log lines, timestamps & firmware preserved
    assert len(data["logs"]) == 50
    assert "heartbeat cycle 0 " not in "\n".join(data["logs"])
    assert any("2026-12-14T05:55:00Z" in line for line in data["logs"])
    assert data["logs"][-1] == "[INFO] [r720-prod] iDRAC firmware version: 2.65.65.65"

    # 3. NEVER includes any password, community string, IP address, configured iDRAC host, or serial number
    forbidden = (
        idrac_pw,
        snmp_comm,
        mqtt_pw,
        idrac_ip_1,
        idrac_host_2,
        stray_ipv4,
        stray_ipv6,
        chassis_serial,
        disk_serial,
        "DSKSER000002",
        "DSKSER000003",
        "DSKSER000004",
        inline_cli_pw,
        inline_cli_comm,
        inline_kv_pw,
    )
    for secret_or_pii in forbidden:
        assert secret_or_pii not in raw_body, f"Forbidden value {secret_or_pii!r} leaked in /diagnostics!"
