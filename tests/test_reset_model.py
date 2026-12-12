"""Tests for ServerManager.reset_learned_model and POST /servers/reset_model/<alias>."""
import copy
import json
import sys
import time
import types
from unittest.mock import MagicMock
from urllib.parse import urljoin

import pytest

for _mod in ("paho", "paho.mqtt", "paho.mqtt.client"):
    try:
        __import__(_mod)
    except ModuleNotFoundError:
        sys.modules.setdefault(_mod, MagicMock())

import conftest  # noqa: F401, E402
from conftest import resolve_addon_path  # noqa: E402
from app import ipmi_manager, main, watchdog  # noqa: E402

if not hasattr(main.ServerManager, "reset_learned_model"):
    pytest.skip(
        "reset_learned_model is Dev-only and not yet synced to this ADDON_DIR",
        allow_module_level=True,
    )

INGRESS_BASE = "https://x.ui.nabu.casa/api/hassio_ingress/TOKEN//"

_TEMP_SDR = "\n".join([
    "Inlet Temp       | 04h | ok  |  7.1 | 22 degrees C",
    "Exhaust Temp     | 01h | ok  |  7.1 | 32 degrees C",
    "CPU1 Temp        | 0Eh | ok  |  3.1 | 44 degrees C",
])
_FAN_SDR = "Fan1A Tach       | 30h | ok  |  7.1 | 3600 RPM"
_PWR_SDR = "Pwr Consumption  | 77h | ok  | 10.1 | 160 Watts"


def _server_conf(alias="r720", ip="10.0.0.10", enabled=True):
    return {
        "alias": alias,
        "idrac_ip": ip,
        "idrac_username": "root",
        "idrac_password": "pw",
        "enabled": enabled,
        "fan_control_enabled": True,
        "disable_pcie_cooling_response": False,
        "on_fan_fault": "dell_auto",
        "min_safe_fan_speed": 20,
        "snmp_enabled": False,
        "snmp_community": "",
        "snmp_port": 161,
        "disk_poll_minutes": 10,
        "fan_mode": "target",
        "base_fan_speed_percent": 20,
        "low_temp_threshold": 45,
        "high_temp_fan_speed_percent": 50,
        "critical_temp_threshold": 72,
        "poll_interval_seconds": 10,
        "pid_config": {
            "target_temp": 46,
            "min_speed": 20,
            "max_speed": 80,
            "deadband": 1.25,
            "ti_seconds": 240.0,
            "ramp_down_percent_per_min": 6,
        },
        "fan_curve": [],
    }


def _learned_state(theta0=0.18, theta1=0.045, samples=27, speed=22.0, trim=3.5):
    return {
        "theta": [theta0, theta1],
        "cov": [[0.4, 0.05], [0.05, 0.3]],
        "trim": trim,
        "speed": speed,
        "samples": samples,
        "power_floor": {"2": [180.0, 30], "7": [230.0, 30]},
    }


def _fake_ipmi_run(cmd, env=None, capture_output=True, text=True, timeout=15, **kwargs):
    lower = [c.lower() for c in cmd]
    if "sdr" in lower and "temperature" in lower:
        return types.SimpleNamespace(returncode=0, stdout=_TEMP_SDR, stderr="")
    if "sdr" in lower and "fan" in lower:
        return types.SimpleNamespace(returncode=0, stdout=_FAN_SDR, stderr="")
    if "sdr" in lower:
        return types.SimpleNamespace(returncode=0, stdout=_PWR_SDR, stderr="")
    return types.SimpleNamespace(returncode=0, stdout="", stderr="")


def test_reset_learned_model_clears_disk_and_memory_preserves_settings_and_other_servers(
    tmp_path, monkeypatch
):
    cfg_file = tmp_path / "servers_config.json"
    pid_file = tmp_path / "pid_states.json"
    hb_file = tmp_path / "hb.json"

    monkeypatch.setattr(watchdog, "HEARTBEAT_FILE", str(hb_file))
    monkeypatch.setattr(main, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(main, "ALL_SERVERS_STATUS", {
        "r720": {"alias": "r720", "pid_status": "Adapted"},
        "t430": {"alias": "t430", "pid_status": "Adapted"},
    })

    c1 = _server_conf("r720", "10.0.0.10")
    c2 = _server_conf("t430", "10.0.0.11")
    cfg_file.write_text(json.dumps([c1, c2], indent=2), encoding="utf-8")

    s1 = _learned_state(0.18, 0.045, samples=27, speed=22.0, trim=3.5)
    s2 = _learned_state(0.12, 0.031, samples=14, speed=38.0, trim=-1.5)
    main.save_pid_state("r720", s1, filepath=str(pid_file))
    main.save_pid_state("t430", s2, filepath=str(pid_file))

    global_opts = {"log_level": "warning", "check_interval_seconds": 10, "mqtt_host": ""}
    w1 = main.ServerWorker(copy.deepcopy(c1), global_opts)
    w2 = main.ServerWorker(copy.deepcopy(c2), global_opts)

    # Populate runtime filter/history fields on w1 to confirm they are wiped too
    w1.pid.fan_power_k = 65.0
    w1.pid.temp_filtered = 47.2
    w1.pid.inlet_filtered = 22.4
    w1.pid.power_filtered = 195.0
    w1.pid.window = [(100.0, 47.0, 22.0, 22.0, 195.0)]
    w1.pid.trend = [(100.0, 47.0)]
    w1.pid.last_feedforward = 31.0
    w1.pid.overcooled = True
    w1.pid.hot_polls = 1
    w1.pid.last_time = 100.0

    w2_before = copy.deepcopy(w2.pid.get_state())
    cfg_bytes_before = cfg_file.read_bytes()

    mgr = main.ServerManager(
        global_opts,
        config_file=str(cfg_file),
        workers=[w1, w2],
        threads_list=[],
    )

    mgr.reset_learned_model("r720")

    # 1. Disk pid_states.json: r720 removed, t430 untouched; servers_config.json untouched
    saved_after = json.loads(pid_file.read_text(encoding="utf-8"))
    assert "r720" not in saved_after
    assert saved_after["t430"] == s2
    assert cfg_file.read_bytes() == cfg_bytes_before

    # 2. In-memory w1 model reset to defaults + conservative starting speed
    assert w1.pid.theta == [0.09, 0.02]
    assert w1.pid.cov == [[1.0, 0.0], [0.0, 1.0]]
    assert w1.pid.samples == 0
    assert w1.pid.trim == 0.0
    assert w1.pid.power_floor == {}
    assert w1.pid.fan_power_k == 0.0
    assert w1.pid.temp_filtered is None
    assert w1.pid.inlet_filtered is None
    assert w1.pid.power_filtered is None
    assert w1.pid.window == []
    assert w1.pid.trend == []
    assert w1.pid.last_feedforward is None
    assert w1.pid.overcooled is False
    assert w1.pid.hot_polls == 0
    assert w1.pid.last_time is None
    # Midpoint of [20, 80] is 50% (conservative start > min_speed 20% and > prev 22%)
    assert w1.pid.speed == pytest.approx(50.0)

    # If already running above midpoint (e.g. 68%), conservative reset does not drop speed
    w1.pid.speed = 68.0
    w1.pid.reset_model()
    assert w1.pid.speed == pytest.approx(68.0)

    # 3. Configured settings/gains on w1 preserved
    assert w1.pid.setpoint == 46.0
    assert w1.pid.min_speed == 20.0
    assert w1.pid.max_speed == 80.0
    assert w1.pid.deadband == 1.25
    assert w1.pid.ti == 240.0
    assert w1.pid.slew_down_per_s == pytest.approx(6.0 / 60.0)
    assert w1.pid.critical == 72.0
    assert w1.config == c1

    # 4. Status reflects Learning (0 samples) for r720 while t430 stays Adapted
    assert main.ALL_SERVERS_STATUS["r720"]["pid_status"] == "Learning (0 samples)"
    assert main.ALL_SERVERS_STATUS["t430"]["pid_status"] == "Adapted"

    # 5. Other server w2 in-memory state untouched
    assert w2.pid.get_state() == w2_before


def test_reset_learned_model_keeps_running_worker_alive_without_restart(tmp_path, monkeypatch):
    cfg_file = tmp_path / "servers_config.json"
    pid_file = tmp_path / "pid_states.json"
    hb_file = tmp_path / "hb.json"

    monkeypatch.setattr(watchdog, "HEARTBEAT_FILE", str(hb_file))
    monkeypatch.setattr(main, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(main, "ALL_SERVERS_STATUS", {})
    monkeypatch.setattr(main, "running", True)
    monkeypatch.setattr(ipmi_manager.subprocess, "run", _fake_ipmi_run)
    monkeypatch.setattr(main, "walk_physical_disks", lambda *a, **kw: {})

    cfg_file.write_text("[]", encoding="utf-8")
    global_opts = {
        "log_level": "warning",
        "check_interval_seconds": 60,
        "mqtt_host": "",
        "mqtt_port": 1883,
        "mqtt_username": "",
        "mqtt_password": "",
    }
    workers = []
    threads = []
    mgr = main.ServerManager(
        global_opts,
        config_file=str(cfg_file),
        workers=workers,
        threads_list=threads,
    )

    try:
        mgr.add_server(_server_conf("r720", "10.0.0.10"), pid_state=_learned_state(samples=19, speed=24.0))
        worker = mgr.get_worker("r720")
        thread = mgr._worker_threads["r720"]
        assert worker is not None
        assert thread.is_alive()

        # Wait briefly for initial poll cycle to complete
        deadline = time.time() + 5.0
        while "r720" not in main.ALL_SERVERS_STATUS and time.time() < deadline:
            time.sleep(0.05)
        assert "r720" in main.ALL_SERVERS_STATUS

        mgr.reset_learned_model("r720")

        # Same worker instance & thread, still alive and running
        assert mgr.get_worker("r720") is worker
        assert mgr._worker_threads["r720"] is thread
        assert thread.is_alive()
        assert worker.running is True
        assert worker.alive is True
        assert worker.pid.samples == 0
        assert worker.pid.theta == [0.09, 0.02]
        assert "r720" not in main.load_all_pid_states(str(pid_file))

        # Controller continues polling normally on subsequent cycles
        assert worker.step_once() is None
        assert main.ALL_SERVERS_STATUS["r720"]["pid_status"] == "Learning (0 samples)"
        assert isinstance(main.ALL_SERVERS_STATUS["r720"]["target_fan_speed_percent"], int)
        assert main.ALL_SERVERS_STATUS["r720"]["target_fan_speed_percent"] >= 45
    finally:
        mgr.remove_server("r720")


def test_reset_learned_model_unknown_alias_and_disabled_server(tmp_path, monkeypatch):
    cfg_file = tmp_path / "servers_config.json"
    pid_file = tmp_path / "pid_states.json"
    monkeypatch.setattr(main, "PID_STATE_FILE", str(pid_file))

    disabled_cfg = _server_conf("sleeping-srv", "10.0.0.99", enabled=False)
    other_cfg = _server_conf("active-srv", "10.0.0.98", enabled=False)
    cfg_file.write_text(json.dumps([disabled_cfg, other_cfg], indent=2), encoding="utf-8")

    main.save_pid_state("sleeping-srv", _learned_state(samples=9), filepath=str(pid_file))
    main.save_pid_state("active-srv", _learned_state(samples=11), filepath=str(pid_file))

    mgr = main.ServerManager(
        {"log_level": "warning", "check_interval_seconds": 30, "mqtt_host": ""},
        config_file=str(cfg_file),
        workers=[],
        threads_list=[],
    )

    # Unknown alias raises ValueError and touches nothing
    with pytest.raises(ValueError, match="not found"):
        mgr.reset_learned_model("unknown-alias")
    assert set(main.load_all_pid_states(str(pid_file)).keys()) == {"sleeping-srv", "active-srv"}

    # Disabled server clears disk state cleanly without starting a worker
    mgr.reset_learned_model("sleeping-srv")
    assert mgr.workers == []
    assert set(main.load_all_pid_states(str(pid_file)).keys()) == {"active-srv"}


def test_post_reset_model_route_ingress_redirect_and_flash(tmp_path, monkeypatch):
    pytest.importorskip("flask")
    from app import web_server

    cfg_file = tmp_path / "servers_config.json"
    pid_file = tmp_path / "pid_states.json"
    hb_file = tmp_path / "hb.json"

    monkeypatch.setattr(watchdog, "HEARTBEAT_FILE", str(hb_file))
    monkeypatch.setattr(main, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(web_server, "SERVERS_CONFIG_FILE", str(cfg_file))
    monkeypatch.setattr(web_server, "PID_STATE_FILE", str(pid_file))
    monkeypatch.setattr(
        web_server,
        "global_config",
        {
            "base_fan_speed_percent": 20,
            "low_temp_threshold": 45,
            "high_temp_fan_speed_percent": 50,
            "critical_temp_threshold": 65,
        },
    )
    web_server.app.template_folder = str(
        resolve_addon_path("ha-idrac-controller-dev/app/templates")
    )
    web_server.app.config["TESTING"] = True

    c1 = _server_conf("r720", "10.0.0.10")
    c2 = _server_conf("t430", "10.0.0.11")
    cfg_file.write_text(json.dumps([c1, c2], indent=2), encoding="utf-8")

    main.save_pid_state("r720", _learned_state(samples=22, speed=23.0), filepath=str(pid_file))
    main.save_pid_state("t430", _learned_state(samples=15, speed=35.0), filepath=str(pid_file))

    global_opts = {"log_level": "warning", "check_interval_seconds": 10, "mqtt_host": ""}
    w1 = main.ServerWorker(copy.deepcopy(c1), global_opts)
    w2 = main.ServerWorker(copy.deepcopy(c2), global_opts)
    mgr = main.ServerManager(
        global_opts,
        config_file=str(cfg_file),
        config_lock=web_server.config_lock,
        workers=[w1, w2],
        threads_list=[],
    )
    monkeypatch.setattr(web_server, "server_manager", mgr)

    client = web_server.app.test_client()

    # 1. Valid alias POST: ingress-safe relative redirect to Manage Servers + flash message
    req_path = "servers/reset_model/r720"
    res = client.post(f"/{req_path}")
    assert res.status_code == 302
    loc = res.headers["Location"]
    assert not loc.startswith("/")
    assert urljoin(urljoin(INGRESS_BASE, req_path), loc) == urljoin(INGRESS_BASE, "servers")

    page = client.get("/servers").get_data(as_text=True)
    assert "Reset learned fan model" in page
    assert "r720" in page

    assert "r720" not in main.load_all_pid_states(str(pid_file))
    assert "t430" in main.load_all_pid_states(str(pid_file))
    assert w1.pid.samples == 0
    assert w1.pid.speed == pytest.approx(50.0)
    assert w2.pid.samples == 15

    # 2. Unknown alias POST: ingress-safe relative redirect + error flash, t430 untouched
    unk_path = "servers/reset_model/ghost_srv"
    res_unk = client.post(f"/{unk_path}")
    assert res_unk.status_code == 302
    loc_unk = res_unk.headers["Location"]
    assert not loc_unk.startswith("/")
    assert urljoin(urljoin(INGRESS_BASE, unk_path), loc_unk) == urljoin(INGRESS_BASE, "servers")

    page_unk = client.get("/servers").get_data(as_text=True)
    assert "not found" in page_unk
    assert "t430" in main.load_all_pid_states(str(pid_file))
    assert w2.pid.samples == 15


def test_edit_page_renders_reset_button_for_pid_server_and_escapes_text(tmp_path, monkeypatch):
    pytest.importorskip("flask")
    import re
    from urllib.parse import quote
    from app import web_server

    cfg_file = tmp_path / "servers_config.json"
    monkeypatch.setattr(web_server, "SERVERS_CONFIG_FILE", str(cfg_file))
    web_server.app.template_folder = str(
        resolve_addon_path("ha-idrac-controller-dev/app/templates")
    )
    web_server.app.config["TESTING"] = True

    pid_srv = _server_conf("r720-pid", "10.0.0.10")
    xss_alias = "srv<script>&\"'1"
    xss_srv = _server_conf(xss_alias, "10.0.0.12")
    xss_srv["idrac_username"] = 'admin"<tag>'
    cfg_file.write_text(json.dumps([pid_srv, xss_srv], indent=2), encoding="utf-8")

    client = web_server.app.test_client()

    # 1. PID server Edit page renders the button, confirm message, and relative POST action
    res = client.get("/servers/edit/r720-pid")
    assert res.status_code == 200
    html = res.get_data(as_text=True)

    assert "Reset learned fan model" in html
    assert (
        "confirm('This makes the fans conservative for a few hours while the model is learned again.')"
        in html
    )
    form_match = re.search(
        r'<form[^>]+id="reset-model-form"[^>]+action="([^"]+)"[^>]+method="POST"',
        html,
    )
    assert form_match is not None
    action_url = form_match.group(1)
    assert not action_url.startswith("/")
    assert action_url == "../reset_model/r720-pid"
    assert urljoin(
        urljoin(INGRESS_BASE, "servers/edit/r720-pid"),
        action_url,
    ) == urljoin(INGRESS_BASE, "servers/reset_model/r720-pid")
    assert 'id="target-mode" class="fan-mode-section"' in html
    assert 'form="reset-model-form"' in html

    # 2. All dynamic text & URLs in edit_server.html are escaped (no raw <script> or unescaped tags)
    res_xss = client.get(f"/servers/edit/{quote(xss_alias, safe='')}")
    assert res_xss.status_code == 200
    xss_html = res_xss.get_data(as_text=True)
    assert "<script>&" not in xss_html
    assert "<tag>" not in xss_html
    assert "&lt;script&gt;" in xss_html
    assert "&lt;tag&gt;" in xss_html

